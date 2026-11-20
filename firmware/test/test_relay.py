"""relay.py against a fake robot on a pseudo-terminal and a real HTTP server on 127.0.0.1; no hardware required."""

import binascii
import contextlib
import http.client
import importlib.util
import io
import json
import os
from pathlib import Path
import pty
import select
import socket
import termios
import threading
import time
import unittest
from unittest import mock

TOOL = Path(__file__).resolve().parents[1] / "tools" / "relay.py"
SPEC = importlib.util.spec_from_file_location("deskdozer_relay", TOOL)
relay_tool = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(relay_tool)

TOKEN = "test-relay-token"
JSON_WITH_TOKEN = {"Content-Type": "application/json", "X-Relay-Token": TOKEN}
WEB_ORIGIN = "http://localhost:8081"


def packet(sequence, x=200, y=300, target_x=400, target_y=500):
    """A packet with a correct CRC, built independently of relay.py."""
    body = f"TASK,1,{sequence},{x},{y},{target_x},{target_y}"
    return f"@{body}*{binascii.crc_hqx(body.encode('ascii'), 0xFFFF):04X}"


class FakeRobot(threading.Thread):
    """The robot's end of the serial port. Answers each packet line like the firmware, unless a test changes `answer`."""

    def __init__(self):
        super().__init__(daemon=True)
        self.master, self.slave = pty.openpty()
        self.path = os.ttyname(self.slave)
        self.received = []  # every complete line the relay sent
        self.pending = b""  # bytes read but not yet handled
        self.answer = self.ack
        self.stop = threading.Event()
        self.unplugged = False

    def send(self, data):
        os.write(self.master, data if isinstance(data, bytes) else data.encode("ascii"))

    def ack(self, line):
        sequence = int(line.split(",")[2])
        self.send(f"ACK,{sequence}\nO,{sequence},200,300,400,500\n")

    def run(self):
        while not self.stop.is_set():
            if not select.select([self.master], [], [], 0.01)[0]:
                continue
            try:
                self.pending += os.read(self.master, 1024)
            except OSError:
                return
            while b"\n" in self.pending:
                line, _, self.pending = self.pending.partition(b"\n")
                text = line.decode("ascii")
                self.received.append(text)
                if self.answer:
                    self.answer(text)

    def unplug(self):
        """Close the robot's end, as when the USB cable is pulled."""
        self.stop.set()
        self.join(timeout=2)
        os.close(self.master)
        self.unplugged = True

    def close(self):
        self.stop.set()
        self.join(timeout=2)
        if not self.unplugged:
            os.close(self.master)
        os.close(self.slave)


class RelayTests(unittest.TestCase):
    def setUp(self):
        self.robot = FakeRobot()
        self.robot.start()
        self.addCleanup(self.robot.close)
        self.settings_before = termios.tcgetattr(self.robot.slave)
        self.out = io.StringIO()  # what the robot printed, as echoed by the relay
        self.log = io.StringIO()  # the relay's own messages
        self.relay = relay_tool.Relay(self.robot.path, 2.0, out=self.out, log=self.log)
        self.addCleanup(self.relay.close)
        self.port = self.start_server()

    def start_server(self, web_origin=None):
        """Serve the relay on a free port of 127.0.0.1 and return the port."""
        server = relay_tool.RelayServer(("127.0.0.1", 0), self.relay, TOKEN, web_origin)
        self.addCleanup(server.server_close)
        threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True).start()
        self.addCleanup(server.shutdown)
        return server.server_address[1]

    def request(self, method, path, body=None, headers=None, port=None):
        connection = http.client.HTTPConnection("127.0.0.1", port or self.port, timeout=10)
        try:
            connection.request(method, path, body=body, headers=headers or {})
            response = connection.getresponse()
            data = response.read()
            return response.status, {name.lower(): value for name, value in response.getheaders()}, data
        finally:
            connection.close()

    def post_task(self, text):
        status, _, data = self.request("POST", "/task", json.dumps({"packet": text}), JSON_WITH_TOKEN)
        return status, json.loads(data)

    def wait_for_output(self, text, timeout=2.0):
        deadline = time.monotonic() + timeout
        while text not in self.out.getvalue():
            if time.monotonic() > deadline:
                self.fail(f"{text!r} never appeared in the relay output {self.out.getvalue()!r}")
            time.sleep(0.01)

    def test_packet_helper_matches_the_protocol_reference(self):
        self.assertEqual(packet(1), "@TASK,1,1,200,300,400,500*6CF8")

    def test_ack_returns_the_sequence(self):
        status, body = self.post_task(packet(7))
        self.assertEqual((status, body), (200, {"result": "ACK", "sequence": 7}))
        self.assertEqual(self.robot.received, [packet(7)])  # one line, exactly the packet
        self.wait_for_output("O,7,200,300,400,500")  # the robot's report after the ACK is echoed too
        self.assertIn("ACK,7\n", self.out.getvalue())

    def test_nak(self):
        self.robot.answer = lambda line: self.robot.send("NAK\n")
        self.assertEqual(self.post_task(packet(8)), (200, {"result": "NAK"}))

    def test_timeout(self):
        self.relay.timeout = 0.3
        self.robot.answer = None
        start = time.monotonic()
        self.assertEqual(self.post_task(packet(9)), (200, {"result": "TIMEOUT"}))
        elapsed = time.monotonic() - start
        self.assertGreaterEqual(elapsed, 0.3)
        self.assertLess(elapsed, 3.0)
        self.assertEqual(self.robot.received, [packet(9)])

    def test_reply_split_across_reads_among_telemetry(self):
        chunks = [
            b"D,1000,10000,0,0,0,0,0,0,0,0,0\nD,1010,100",
            b"00,0,0,0,0,0,0,0,0,0\n# note\nAC",
            b"K,1",  # "ACK,1" is not a reply yet: the line has not ended
            b"1\r",
            b"\nO,11,200,300,400,500\n",
        ]

        def answer(line):
            for chunk in chunks:
                self.robot.send(chunk)
                time.sleep(0.02)  # each chunk arrives in a read of its own

        self.robot.answer = answer
        self.assertEqual(self.post_task(packet(11)), (200, {"result": "ACK", "sequence": 11}))
        self.wait_for_output("O,11,200,300,400,500")
        self.assertEqual(
            self.out.getvalue().splitlines(),
            ["D,1000,10000,0,0,0,0,0,0,0,0,0", "D,1010,10000,0,0,0,0,0,0,0,0,0", "# note", "ACK,11", "O,11,200,300,400,500"],
        )

    def test_an_ack_for_another_packet_is_not_the_reply(self):
        def answer(line):
            self.robot.send("ACK,6\n")  # a late reply to an older packet
            time.sleep(0.05)
            self.robot.send("ACK,10\n")

        self.robot.answer = answer
        self.assertEqual(self.post_task(packet(10)), (200, {"result": "ACK", "sequence": 10}))
        self.assertIn("ACK,6\nACK,10\n", self.out.getvalue())

    def test_output_while_idle_is_echoed_and_never_taken_as_a_reply(self):
        self.robot.send("# DeskDozer ready, motors locked\nD,10,10000,0,0,0,0,0,0,0,0,0\nNAK\n")
        self.wait_for_output("NAK\n")
        self.assertEqual(self.out.getvalue(), "# DeskDozer ready, motors locked\nD,10,10000,0,0,0,0,0,0,0,0,0\nNAK\n")
        # The NAK above arrived while no packet was in flight, so the next packet waits for its own reply.
        self.assertEqual(self.post_task(packet(12)), (200, {"result": "ACK", "sequence": 12}))

    def test_bad_crc_never_reaches_the_robot(self):
        good = packet(13)
        bad = good[:-1] + ("0" if good[-1] != "0" else "1")
        status, body = self.post_task(bad)
        self.assertEqual(status, 400)
        self.assertIn("CRC", body["error"])
        time.sleep(0.1)
        self.assertEqual(self.robot.received, [])

    def test_bad_layout_or_range_never_reaches_the_robot(self):
        cases = [
            "TASK,1,1,200,300,400,500*6CF8",  # no @
            packet(1) + "\n",  # the line ending is the relay's job
            " " + packet(1),
            "@TASK,2,1,200,300,400,500*6CF8",
            "@TASK,1,1,200,300,400*6CF8",
            "@TASK,1,1,200,300,400,500,6*6CF8",
            "@TASK,1,1,-200,300,400,500*6CF8",
            "@TASK,1,1,200,300,400,500*6CF",
            "@TASK,1,123456,200,300,400,500*6CF8",
            "@TASK,1,1,２00,300,400,500*6CF8",  # a full-width digit
            packet(65536),
            packet(1, x=1017),
            packet(1, y=763),
            packet(1, target_x=1017),
            packet(1, target_y=763),
        ]
        for text in cases:
            with self.subTest(packet=text):
                status, body = self.post_task(text)
                self.assertEqual(status, 400)
                self.assertIsInstance(body.get("error"), str)
        time.sleep(0.1)
        self.assertEqual(self.robot.received, [])

    def test_bad_json(self):
        for body in (b"not json", b"[1, 2]", b'{"packet": 5}', b"{}", b'{"packet": "@TASK', b"\xff\xfe", b""):
            with self.subTest(body=body):
                status, _, data = self.request("POST", "/task", body, JSON_WITH_TOKEN)
                self.assertEqual(status, 400)
                self.assertIsInstance(json.loads(data)["error"], str)
        self.assertEqual(self.robot.received, [])

    def test_oversized_body(self):
        status, _, data = self.request("POST", "/task", b"{" + b" " * 2000 + b"}", JSON_WITH_TOKEN)
        self.assertEqual(status, 413)
        self.assertIn("error", json.loads(data))

    def test_status(self):
        status, headers, data = self.request("GET", "/status")
        self.assertEqual(status, 200)
        self.assertEqual(json.loads(data), {"ok": True, "serial": self.robot.path})
        self.assertEqual(headers["content-type"], "application/json")

    def test_unknown_paths(self):
        for method, path in (("GET", "/"), ("GET", "/task"), ("POST", "/status")):
            with self.subTest(method=method, path=path):
                status, _, data = self.request(method, path, b"{}" if method == "POST" else None)
                self.assertEqual(status, 404)
                self.assertIn("error", json.loads(data))

    def test_the_request_log_escapes_control_characters(self):
        # The request line comes from the network. It must not reach the relay's terminal with escape sequences intact.
        with socket.create_connection(("127.0.0.1", self.port), timeout=10) as client:
            client.sendall(b"GET /status\x1b[2J\x07\x9b HTTP/1.0\r\n\r\n")  # ESC, BEL and the 8-bit CSI
            self.assertTrue(client.recv(4096).startswith(b"HTTP/1.0 404"))
        logged = self.log.getvalue()  # written before the answer is sent, so it is complete here
        for control in ("\x1b", "\x07", "\x9b"):
            self.assertNotIn(control, logged)
        self.assertIn("/status\\x1b[2J\\x07\\x9b", logged)

    def test_a_post_without_the_right_token_is_refused(self):
        body = json.dumps({"packet": packet(16)})
        for token in (None, "", "wrong", TOKEN[:-1], TOKEN + "x", TOKEN.upper(), "tést"):
            with self.subTest(token=token):
                headers = {"Content-Type": "application/json"}
                if token is not None:
                    headers["X-Relay-Token"] = token
                status, _, data = self.request("POST", "/task", body, headers)
                self.assertEqual(status, 401)
                self.assertIn("X-Relay-Token", json.loads(data)["error"])
        time.sleep(0.1)
        self.assertEqual(self.robot.received, [])
        self.assertEqual(self.post_task(packet(16)), (200, {"result": "ACK", "sequence": 16}))

    def test_an_empty_token_is_not_allowed(self):
        with self.assertRaises(ValueError):
            relay_tool.RelayServer(("127.0.0.1", 0), self.relay, "")

    def test_no_cors_without_a_web_origin(self):
        preflight = {"Origin": WEB_ORIGIN, "Access-Control-Request-Method": "POST", "Access-Control-Request-Headers": "content-type, x-relay-token"}
        status, headers, _ = self.request("OPTIONS", "/task", headers=preflight)
        self.assertEqual(status, 204)
        self.assertFalse([name for name in headers if name.startswith("access-control-")])
        for method, body in (("POST", json.dumps({"packet": packet(14)})), ("GET", None)):
            with self.subTest(method=method):
                path = "/task" if method == "POST" else "/status"
                _, headers, _ = self.request(method, path, body, {**JSON_WITH_TOKEN, "Origin": WEB_ORIGIN})
                self.assertNotIn("access-control-allow-origin", headers)

    def test_cors_allows_only_the_web_origin(self):
        port = self.start_server(WEB_ORIGIN)
        preflight = {"Origin": WEB_ORIGIN, "Access-Control-Request-Method": "POST", "Access-Control-Request-Headers": "content-type, x-relay-token"}
        status, headers, data = self.request("OPTIONS", "/task", headers=preflight, port=port)
        self.assertEqual(status, 204)
        self.assertEqual(data, b"")
        self.assertEqual(headers["access-control-allow-origin"], WEB_ORIGIN)
        self.assertIn("POST", headers["access-control-allow-methods"])
        allowed = [name.strip().lower() for name in headers["access-control-allow-headers"].split(",")]
        self.assertIn("content-type", allowed)
        self.assertIn("x-relay-token", allowed)
        # Every answer carries the header, errors included, or a browser would hide the answer from the page.
        cases = (
            ("POST", "/task", json.dumps({"packet": packet(14)}), JSON_WITH_TOKEN),
            ("POST", "/task", "not json", JSON_WITH_TOKEN),
            ("POST", "/task", "{}", {"Content-Type": "application/json"}),  # 401
            ("GET", "/status", None, {}),
        )
        for method, path, body, headers in cases:
            with self.subTest(method=method, body=body):
                _, response_headers, _ = self.request(method, path, body, {**headers, "Origin": "http://evil.example"}, port=port)
                self.assertEqual(response_headers["access-control-allow-origin"], WEB_ORIGIN)

    def test_one_request_at_a_time(self):
        overlaps = []

        def answer(line):
            time.sleep(0.1)  # a slow robot
            # One request at a time means the second packet cannot have been written before this ACK.
            overlaps.append(bool(self.robot.pending) or bool(select.select([self.robot.master], [], [], 0)[0]))
            self.robot.ack(line)

        self.robot.answer = answer
        barrier = threading.Barrier(2)
        results = {}

        def post(sequence):
            barrier.wait()
            results[sequence] = self.post_task(packet(sequence))

        threads = [threading.Thread(target=post, args=(sequence,)) for sequence in (20, 21)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join(timeout=10)
        self.assertEqual(results, {20: (200, {"result": "ACK", "sequence": 20}), 21: (200, {"result": "ACK", "sequence": 21})})
        self.assertEqual(sorted(self.robot.received), [packet(20), packet(21)])
        self.assertEqual(overlaps, [False, False])

    def test_a_lost_serial_port_answers_503(self):
        self.robot.unplug()
        deadline = time.monotonic() + 2
        while self.relay.status() is None and time.monotonic() < deadline:
            time.sleep(0.01)
        status, _, data = self.request("GET", "/status")
        self.assertEqual(status, 503)
        body = json.loads(data)
        self.assertEqual((body["ok"], body["serial"]), (False, self.robot.path))
        status, body = self.post_task(packet(15))
        self.assertEqual(status, 503)
        self.assertIn("serial port", body["error"])

    def test_close_restores_the_terminal_settings(self):
        def settings():
            current = termios.tcgetattr(self.robot.slave)
            # The kernel itself sets PENDIN when a terminal goes back to line mode, so it is not compared.
            current[3] &= ~termios.PENDIN
            return current

        self.assertNotEqual(settings(), self.settings_before)  # raw mode while open
        self.relay.close()
        self.assertEqual(settings(), self.settings_before)


class CheckPacketTests(unittest.TestCase):
    def test_reference_packet(self):
        self.assertEqual(relay_tool.check_packet("@TASK,1,1,200,300,400,500*6CF8"), 1)

    def test_lowercase_crc_is_accepted_like_the_firmware(self):
        self.assertEqual(relay_tool.check_packet("@TASK,1,1,200,300,400,500*6cf8"), 1)

    def test_limits(self):
        self.assertEqual(relay_tool.check_packet(packet(65535, 1016, 762, 1016, 762)), 65535)
        self.assertEqual(relay_tool.check_packet(packet(0, 0, 0, 0, 0)), 0)
        for args in ((65536,), (1, 1017), (1, 0, 763), (1, 0, 0, 1017), (1, 0, 0, 0, 763)):
            with self.subTest(args=args), self.assertRaisesRegex(ValueError, "outside"):
                relay_tool.check_packet(packet(*args))

    def test_corrupted_crc(self):
        with self.assertRaisesRegex(ValueError, "CRC is 6CF9 but the packet body gives 6CF8"):
            relay_tool.check_packet("@TASK,1,1,200,300,400,500*6CF9")


class CommandLineTests(unittest.TestCase):
    def run_main(self, *argv):
        return self.run_main_with_env({"RELAY_TOKEN": TOKEN}, *argv)

    def run_main_with_env(self, environment, *argv):
        sink = io.StringIO()
        with mock.patch.dict(os.environ, environment), contextlib.redirect_stdout(sink), contextlib.redirect_stderr(sink):
            try:
                code = relay_tool.main(list(argv))
            except SystemExit as stop:
                code = stop.code
        return code, sink.getvalue()

    def test_a_missing_port_is_an_error(self):
        code, output = self.run_main("--serial", "/dev/deskdozer-no-such-port")
        self.assertEqual(code, 1)
        self.assertIn("cannot open /dev/deskdozer-no-such-port", output)

    def test_bad_arguments(self):
        for argv in ((), ("--serial", "x", "--timeout", "0"), ("--serial", "x", "--port", "70000")):
            with self.subTest(argv=argv):
                code, _ = self.run_main(*argv)
                self.assertEqual(code, 2)

    def test_the_token_is_required(self):
        for value in ("", "   "):
            with self.subTest(value=value):
                code, output = self.run_main_with_env({"RELAY_TOKEN": value}, "--serial", "/dev/deskdozer-no-such-port")
                self.assertEqual(code, 2)
                self.assertIn("RELAY_TOKEN", output)
        with mock.patch.dict(os.environ):
            os.environ.pop("RELAY_TOKEN", None)
            code, output = self.run_main_with_env({}, "--serial", "/dev/deskdozer-no-such-port")
        self.assertEqual(code, 2)
        self.assertIn("RELAY_TOKEN", output)

    def test_web_origin(self):
        self.assertEqual(relay_tool.web_origin("http://localhost:8081"), "http://localhost:8081")
        self.assertEqual(relay_tool.web_origin("https://example.com/"), "https://example.com")
        for text in ("*", "localhost:8081", "ftp://example.com", "http://example.com/app", "http://example.com?x=1", "http://"):
            with self.subTest(text=text), self.assertRaises(relay_tool.argparse.ArgumentTypeError):
                relay_tool.web_origin(text)
        code, _ = self.run_main("--serial", "x", "--web-origin", "*")
        self.assertEqual(code, 2)


if __name__ == "__main__":
    unittest.main()

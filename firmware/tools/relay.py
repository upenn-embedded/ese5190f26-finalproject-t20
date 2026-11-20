#!/usr/bin/env python3
"""Relay task packets from the phone app to the robot's USB serial port.

Uses only Python's standard library (macOS and Linux). The relay opens the
Curiosity Nano's virtual COM port once at 115200 8N1, raw, with DTR asserted
(the debugger on the Nano passes no data without it), keeps it open, and
serves a small HTTP API for the app:

  POST /task    {"packet": "@TASK,1,...*CCCC"}
                -> {"result": "ACK", "sequence": n}, {"result": "NAK"} or {"result": "TIMEOUT"}
  GET  /status  -> {"ok": true, "serial": "/dev/cu.usbmodem..."}

The packet's layout, ranges and CRC are checked before anything reaches the
robot (HTTP 400 with {"error": ...} if one is wrong). A good packet is written
with a trailing LF, and the relay waits for ACK,<sequence> or NAK among the
robot's other output. A POST must carry the value of the RELAY_TOKEN
environment variable in an X-Relay-Token header, or it gets HTTP 401. One
request is handled at a time. Everything the robot prints is copied to stdout,
so the relay doubles as a serial monitor, and the relay's own messages go to
stderr. Receiving a packet never makes the robot move. See firmware/PROTOCOL.md.

  RELAY_TOKEN=... python3 tools/relay.py --serial /dev/cu.usbmodemXXXX [--port 8765] [--host ADDRESS]
      [--timeout 2] [--web-origin http://localhost:8081]

--host defaults to the laptop's LAN address (127.0.0.1 if there is none), so the phone can reach the relay but
it is not exposed on every interface. Browsers get a CORS header only for the --web-origin given.
"""

import argparse
import binascii
import fcntl
import hmac
import json
import os
import re
import select
import socket
import struct
import sys
import termios
import threading
import time
import tty
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

# The one-object packet from PROTOCOL.md. [0-9] and not \d, which would also match non-ASCII digits.
PACKET_RE = re.compile(r"@(TASK,1,([0-9]{1,5}),([0-9]{1,5}),([0-9]{1,5}),([0-9]{1,5}),([0-9]{1,5}))\*([0-9A-Fa-f]{4})")
FIELDS = (("sequence", 65535), ("x", 1016), ("y", 762), ("target x", 1016), ("target y", 762))
MAX_BODY = 1024  # bytes. A task request is about 60.
MAX_PENDING = 4096  # a robot "line" this long without a LF is noise, so it is dropped
TOKEN_HEADER = "X-Relay-Token"
TOKEN_ENV = "RELAY_TOKEN"


def check_packet(packet):
    """Return the sequence number of a valid task packet, or raise ValueError saying what is wrong.

    This accepts exactly what the firmware accepts, so a packet the relay passes on can only be refused by the robot
    if it was damaged on the wire.
    """
    match = PACKET_RE.fullmatch(packet)
    if not match:
        raise ValueError("the packet must look like @TASK,1,<sequence>,<x>,<y>,<target x>,<target y>*CCCC")
    body, *numbers, crc_text = match.groups()
    for (name, limit), text in zip(FIELDS, numbers):
        if int(text) > limit:
            raise ValueError(f"{name} {int(text)} is outside 0..{limit}")
    expected = binascii.crc_hqx(body.encode("ascii"), 0xFFFF)  # CRC-16/CCITT-FALSE
    if int(crc_text, 16) != expected:
        raise ValueError(f"the CRC is {crc_text.upper()} but the packet body gives {expected:04X}")
    return int(numbers[0])


def printable(text):
    """text with its control characters written as escapes, so it cannot drive the terminal it is printed on."""
    return "".join(c if c.isprintable() else c.encode("unicode_escape").decode("ascii") for c in text)


def open_serial(path, log):
    """Open the port raw at 115200 8N1 with DTR asserted, as send_task.py does. Returns (fd, original settings)."""
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        original = termios.tcgetattr(fd)
        tty.setraw(fd, termios.TCSANOW)
        settings = termios.tcgetattr(fd)
        settings[2] |= termios.CLOCAL | termios.CREAD
        settings[4] = termios.B115200
        settings[5] = termios.B115200
        termios.tcsetattr(fd, termios.TCSANOW, settings)
        try:
            fcntl.ioctl(fd, termios.TIOCMBIS, struct.pack("I", termios.TIOCM_DTR))
        except OSError:
            # Not a real serial device (a pseudo-terminal in a test, for example). capture.py does the same.
            log("note: could not assert DTR on this port; a Curiosity Nano will not pass data without it")
        termios.tcflush(fd, termios.TCIFLUSH)
    except BaseException:
        os.close(fd)
        raise
    return fd, original


class SerialError(Exception):
    """The serial port stopped working. The relay answers 503 until it is restarted."""


class Relay:
    """Owns the serial port. A reader thread copies every robot line to `out` and picks out the reply to the packet
    in flight. `log` gets the relay's own messages."""

    def __init__(self, path, timeout, out=None, log=None):
        self.path = path
        self.timeout = timeout
        self._out = out if out is not None else sys.stdout
        self._log = log if log is not None else sys.stderr
        self._print_lock = threading.Lock()
        self._request_lock = threading.Lock()  # one packet in flight at a time
        self._state = threading.Condition()  # guards the three fields below
        self._expected = None  # sequence of the packet in flight, or None while idle
        self._reply = None  # its reply once it arrives
        self._error = None  # why the serial port stopped working, or None
        self._stop = threading.Event()
        self._closed = False
        self._fd, self._original = open_serial(path, self.log)
        self._reader = threading.Thread(target=self._read_loop, name="relay-serial", daemon=True)
        self._reader.start()

    def log(self, message):
        self._print(self._log, f"relay: {message}")

    def status(self):
        """None while the port works, otherwise why it stopped."""
        with self._state:
            return self._error

    def send(self, packet, sequence):
        """Write one checked packet and wait for the robot's reply. Raises SerialError when the port is gone."""
        with self._request_lock:
            with self._state:
                if self._error is not None:
                    raise SerialError(self._error)
                # Arm the reply slot before writing, so even an instant reply is caught. Anything that arrived
                # while idle (a late reply to an earlier packet, for example) was only echoed and is not used.
                self._expected = sequence
                self._reply = None
            try:
                return self._exchange(packet, sequence)
            finally:
                with self._state:
                    self._expected = None
                    self._reply = None

    def close(self):
        """Stop the reader, restore the terminal settings and close the port."""
        if self._closed:
            return
        self._closed = True
        self._stop.set()
        self._reader.join(timeout=2)
        try:
            termios.tcsetattr(self._fd, termios.TCSANOW, self._original)
        except (OSError, termios.error):
            pass  # the device is already gone
        finally:
            os.close(self._fd)

    def _exchange(self, packet, sequence):
        deadline = time.monotonic() + self.timeout
        self.log(f"sending {packet}")
        try:
            self._write_all((packet + "\n").encode("ascii"), deadline)
        except TimeoutError:
            self.log("serial write timed out")
            return {"result": "TIMEOUT"}
        except OSError as error:
            raise SerialError(f"serial port write failed ({error})") from error
        with self._state:
            while self._reply is None and self._error is None:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self._state.wait(remaining)
            reply, error = self._reply, self._error
        if reply is not None:
            return reply
        if error is not None:
            raise SerialError(error)
        self.log(f"no reply to sequence {sequence} within {self.timeout:g} s")
        return {"result": "TIMEOUT"}

    def _write_all(self, data, deadline):
        remaining = memoryview(data)
        while remaining:
            wait = deadline - time.monotonic()
            if wait <= 0 or not select.select([], [self._fd], [], wait)[1]:
                raise TimeoutError("serial write timed out")
            try:
                remaining = remaining[os.write(self._fd, remaining) :]
            except BlockingIOError:
                continue

    def _read_loop(self):
        try:
            self._read_lines()
        except Exception as error:  # a bug in here must show up as a 503, not as silent timeouts
            self._fail(f"serial reader stopped ({error!r})")

    def _read_lines(self):
        pending = bytearray()
        while not self._stop.is_set():
            try:
                if not select.select([self._fd], [], [], 0.1)[0]:
                    continue
                data = os.read(self._fd, 1024)
            except BlockingIOError:
                continue
            except OSError as error:
                self._fail(f"serial port read failed ({error})")
                return
            if not data:
                self._fail("serial port closed")
                return
            pending.extend(data)
            # Only complete lines count, so a reply split across reads is put back together first.
            while b"\n" in pending:
                line, _, pending = pending.partition(b"\n")
                self._line(line.rstrip(b"\r").decode("ascii", errors="replace"))
            if len(pending) > MAX_PENDING:
                pending.clear()

    def _line(self, line):
        self._print(self._out, line)
        with self._state:
            if self._expected is None or self._reply is not None:
                return
            if line == "NAK":
                self._reply = {"result": "NAK"}
            elif line == f"ACK,{self._expected}":
                self._reply = {"result": "ACK", "sequence": self._expected}
            else:
                return  # telemetry, or an ACK for some other packet
            self._state.notify_all()

    def _fail(self, reason):
        message = f"{reason}; reconnect the robot and restart the relay"
        with self._state:
            self._error = message
            self._state.notify_all()
        self.log(message)

    def _print(self, stream, line):
        with self._print_lock:
            try:
                stream.write(line + "\n")
                stream.flush()
            except (OSError, ValueError):
                pass  # a closed or broken stdout must not stop the relay


class Handler(BaseHTTPRequestHandler):
    server_version = "DeskDozerRelay/1"
    timeout = 10  # seconds a client gets to send its whole request

    def do_OPTIONS(self):
        # The CORS preflight a browser sends before the POST (the Expo web build).
        self.send_response(204)
        if self._send_cors_origin():
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", f"Content-Type, {TOKEN_HEADER}")
            self.send_header("Access-Control-Max-Age", "600")
        self.send_header("Content-Length", "0")
        self.end_headers()

    def do_GET(self):
        if urlsplit(self.path).path != "/status":
            return self._json(404, {"error": "not found"})
        relay = self.server.relay
        error = relay.status()
        if error is not None:
            return self._json(503, {"ok": False, "serial": relay.path, "error": error})
        return self._json(200, {"ok": True, "serial": relay.path})

    def do_POST(self):
        if urlsplit(self.path).path != "/task":
            return self._json(404, {"error": "not found"})
        if not self.server.token_matches(self.headers.get(TOKEN_HEADER)):
            return self._json(401, {"error": f"a valid {TOKEN_HEADER} header is required"})
        try:
            length = int(self.headers.get("Content-Length", ""))
        except ValueError:
            length = -1
        if length < 0:
            return self._json(411, {"error": "a Content-Length header is required"})
        if length > MAX_BODY:
            return self._json(413, {"error": f"the body may be at most {MAX_BODY} bytes"})
        try:
            body = json.loads(self.rfile.read(length).decode("utf-8"))
        except ValueError:  # also covers bytes that are not UTF-8
            return self._json(400, {"error": "the body is not valid JSON"})
        packet = body.get("packet") if isinstance(body, dict) else None
        if not isinstance(packet, str):
            return self._json(400, {"error": 'expected a JSON object like {"packet": "@TASK,1,...*CCCC"}'})
        relay = self.server.relay
        try:
            sequence = check_packet(packet)
        except ValueError as error:
            relay.log(f"refused {packet!r}: {error}")
            return self._json(400, {"error": str(error)})
        try:
            reply = relay.send(packet, sequence)
        except SerialError as error:
            return self._json(503, {"error": str(error)})
        relay.log(f"result {json.dumps(reply)}")
        return self._json(200, reply)

    def _json(self, status, payload):
        data = json.dumps(payload).encode("utf-8")
        self.send_response(status)
        # Every answer, errors included, carries the CORS header, or the browser would hide it from the page.
        self._send_cors_origin()
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def _send_cors_origin(self):
        """Allow the configured web origin, if any. Returns whether CORS is enabled."""
        origin = self.server.web_origin
        if origin is not None:
            self.send_header("Access-Control-Allow-Origin", origin)
        return origin is not None

    def log_message(self, fmt, *args):
        # The request line comes from the network. The standard handler escapes its control characters, and this
        # override must too, or a request could send terminal escape sequences to the window the relay runs in.
        self.server.relay.log(f"{self.address_string()} {printable(fmt % args)}")


class RelayServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, address, relay, token, web_origin=None):
        if not token:
            raise ValueError("the relay token must not be empty")
        self.relay = relay
        self._token = token.encode("utf-8", "surrogateescape")
        self.web_origin = web_origin
        super().__init__(address, Handler)

    def token_matches(self, supplied):
        """Whether a request's X-Relay-Token equals the relay's token, compared in constant time."""
        # http.server decodes header values as Latin-1, so encoding them back cannot fail.
        return supplied is not None and hmac.compare_digest(supplied.encode("latin-1"), self._token)


def lan_address():
    """The laptop's address on the local network, for the app's EXPO_PUBLIC_RELAY_URL, or None."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.connect(("192.0.2.1", 9))  # a documentation address. Connecting a UDP socket sends nothing.
            return probe.getsockname()[0]
    except OSError:
        return None


def web_origin(text):
    """argparse type for --web-origin: scheme://host[:port] with nothing after it, as browsers send in Origin."""
    parts = urlsplit(text)
    if parts.scheme not in ("http", "https") or not parts.netloc or parts.path not in ("", "/") or parts.query or parts.fragment:
        raise argparse.ArgumentTypeError(f"{text!r} is not an origin like http://localhost:8081")
    return f"{parts.scheme}://{parts.netloc}"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--serial", required=True, metavar="DEVICE", help="the Nano's serial port, for example /dev/cu.usbmodem1102")
    parser.add_argument("--port", type=int, default=8765, help="HTTP port (default 8765)")
    parser.add_argument("--host", help="address to listen on (default: the LAN address, else 127.0.0.1)")
    parser.add_argument("--timeout", type=float, default=2.0, help="seconds to wait for the robot's reply (default 2)")
    parser.add_argument(
        "--web-origin", type=web_origin, metavar="ORIGIN", help="the one web page origin allowed by CORS, for example http://localhost:8081"
    )
    args = parser.parse_args(argv)
    token = os.environ.get(TOKEN_ENV, "")
    if not token.strip():
        parser.error(f"set the {TOKEN_ENV} environment variable to a secret, and the same value as EXPO_PUBLIC_RELAY_TOKEN in app/.env.local")
    if not args.timeout > 0:
        parser.error("--timeout must be positive")
    if not 1 <= args.port <= 65535:
        parser.error("--port must be from 1 to 65535")
    host = args.host if args.host is not None else lan_address() or "127.0.0.1"
    try:
        relay = Relay(args.serial, args.timeout)
    except (OSError, termios.error) as error:
        parser.exit(1, f"error: cannot open {args.serial}: {error}\n")
    try:
        server = RelayServer((host, args.port), relay, token, args.web_origin)
    except OSError as error:
        relay.close()
        parser.exit(1, f"error: cannot listen on {host}:{args.port}: {error}\n")
    address = (lan_address() or "LAPTOP_IP") if host in ("", "0.0.0.0") else host
    relay.log(
        f"serving {args.serial} on {host}:{args.port}. In app/.env.local set EXPO_PUBLIC_RELAY_URL=http://{address}:{args.port}"
        f" and EXPO_PUBLIC_RELAY_TOKEN to the value of {TOKEN_ENV}"
    )
    relay.log("robot output follows. Press Ctrl-C to stop.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        relay.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())

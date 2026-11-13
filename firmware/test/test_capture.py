"""capture.py against a fake robot on a pseudo-terminal; no hardware required."""

import contextlib
import importlib.util
import io
import os
from pathlib import Path
import pty
import select
import sys
import tempfile
import threading
import unittest
import unittest.mock

TOOL = Path(__file__).resolve().parents[1] / "tools" / "capture.py"
SPEC = importlib.util.spec_from_file_location("deskdozer_capture", TOOL)
capture = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = capture
SPEC.loader.exec_module(capture)

STEP_LINES = ["D,1000,10000,3,0,0,0,0,0,0,0,0"] + [f"D,{1010 + 10 * n},10000,3,600,600,600,600,500,500,{n},{n}" for n in range(120)] + ["# step done: 60.0 mm/s"]


class FakeRobot(threading.Thread):
    """Answers a few commands the way the firmware does."""

    def __init__(self):
        super().__init__(daemon=True)
        self.master, slave = pty.openpty()
        self.path = os.ttyname(slave)
        self.slave = slave
        self.received = []
        self.logging = False
        self.ms = 0
        self.unlock_ok = True
        self.stop = threading.Event()

    def send(self, text):
        os.write(self.master, (text + "\n").encode("ascii"))

    def handle(self, command):
        self.received.append(command)
        if command == "i":
            self.send("C,38148,2800,1200,100")
            self.send("U,0,0,0,0")
        elif command == "t":
            self.send("T,6100,9995,10004,10000,0,0,380,0")
        elif command == "l 1":
            self.logging = True
        elif command == "l 0":
            self.logging = False
        elif command == "s 60":
            for line in STEP_LINES:
                self.send(line)
        elif command == "v 60 60":
            self.send("# STALL left wheel: motors stopped")
        elif command == "c":
            self.send("# unlocked; waiting for a motion command" if self.unlock_ok else "# locked: release SW0 and check all four cliff sensors (a)")
            self.unlock_ok = True  # the second try succeeds
        elif command == "w":
            self.send("W,120,0,0")
            self.send("F,350,121,9")
            self.send("# sweep: suggested gains, apply with: g 374 4675 0 0")

    def run(self):
        pending = b""
        while not self.stop.is_set():
            if select.select([self.master], [], [], 0.01)[0]:
                pending += os.read(self.master, 1024)
            if self.logging:
                self.ms += 10
                self.send(f"D,{self.ms},10000,0,0,0,0,0,0,0,0,0")
            while b"\n" in pending:
                line, _, pending = pending.partition(b"\n")
                self.handle(line.decode("ascii").strip())

    def close(self):
        self.stop.set()
        self.join(timeout=2)
        os.close(self.master)
        os.close(self.slave)


class CaptureTests(unittest.TestCase):
    def setUp(self):
        self.robot = FakeRobot()
        self.robot.start()
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.addCleanup(self.robot.close)

    def run_tool(self, *argv):
        sink = io.StringIO()
        with contextlib.redirect_stdout(sink), contextlib.redirect_stderr(sink):
            try:
                code = capture.main(["--port", self.robot.path, *argv])
            except SystemExit as stop:
                code = stop.code
        return code, sink.getvalue()

    def log_path(self, name):
        return os.path.join(self.folder.name, "sub", name)

    def test_run_records_until_the_command_finishes(self):
        path = self.log_path("step.log")
        code, _ = self.run_tool("run", "s 60", "--log", path, "--timeout", "5")
        self.assertEqual(code, 0)
        lines = Path(path).read_text().splitlines()
        self.assertEqual(lines[0], "C,38148,2800,1200,100")  # the build's configuration comes first
        self.assertEqual(lines[2:], STEP_LINES)  # every telemetry line, in order, nothing after the end
        self.assertEqual(self.robot.received, ["i", "s 60"])

    def test_a_stall_ends_the_capture_as_a_failure(self):
        code, output = self.run_tool("run", "v 60 60", "--timeout", "5")
        self.assertEqual(code, 1)
        self.assertIn("aborted", output)

    def test_no_reply_times_out_as_a_failure(self):
        code, output = self.run_tool("run", "r 500", "--timeout", "0.5")
        self.assertEqual(code, 1)
        self.assertIn("timeout", output)

    def test_an_existing_log_is_never_overwritten(self):
        path = self.log_path("keep.log")
        os.makedirs(os.path.dirname(path))
        Path(path).write_text("evidence\n")
        code, output = self.run_tool("run", "s 60", "--log", path)
        self.assertNotEqual(code, 0)
        self.assertEqual(Path(path).read_text(), "evidence\n")
        self.assertEqual(self.robot.received, [])  # refused before touching the robot

    def test_timing_brackets_the_telemetry_with_reports(self):
        path = self.log_path("timing.log")
        code, _ = self.run_tool("timing", "--seconds", "0.5", "--log", path, "--during", "v 100 100 30000")
        self.assertEqual(code, 0)
        self.assertEqual(self.robot.received, ["i", "t", "l 1", "v 100 100 30000", "x", "l 0", "t"])
        lines = Path(path).read_text().splitlines()
        timing_rows = [n for n, line in enumerate(lines) if line.startswith("T,")]
        data_rows = [n for n, line in enumerate(lines) if line.startswith("D,")]
        # Only the closing report is logged. The first one covers the time before the capture.
        self.assertEqual(len(timing_rows), 1)
        self.assertGreater(len(data_rows), 20)
        self.assertGreater(timing_rows[0], data_rows[-1])

    def test_sweep_log_includes_the_suggested_gains(self):
        path = self.log_path("sweep.log")
        code, _ = self.run_tool("run", "w", "--log", path, "--timeout", "5")
        self.assertEqual(code, 0)
        self.assertEqual(Path(path).read_text().splitlines()[-1], "# sweep: suggested gains, apply with: g 374 4675 0 0")

    def test_steps_unlock_before_each_step_and_retry_while_locked(self):
        prefix = self.log_path("step")
        self.robot.unlock_ok = False  # the first unlock is refused, as after lifting the robot
        answers = iter(["", "", ""])
        with unittest.mock.patch("builtins.input", lambda prompt: next(answers)):
            code, output = self.run_tool("steps", "60", "--count", "2", "--log-prefix", prefix)
        self.assertEqual(code, 0)
        self.assertIn("still locked", output)
        self.assertEqual(self.robot.received, ["c", "c", "i", "s 60", "c", "i", "s 60"])
        for n in (1, 2):
            self.assertEqual(Path(f"{prefix}_{n}.log").read_text().splitlines()[-1], "# step done: 60.0 mm/s")


if __name__ == "__main__":
    unittest.main()

#!/usr/bin/env python3
"""Talk to the DeskDozer debug UART and record what it sends.

Uses only Python's standard library (macOS and Linux). It opens the Curiosity
Nano's virtual COM port at 115200 8N1 and asserts DTR, which the on-board
debugger needs before it passes any data.

  capture.py term                      interactive terminal: type commands, see replies
  capture.py run "s 60" --log F        send one command, record until it finishes
  capture.py timing --seconds 60 --log F   60 s of telemetry for SRS-01
  capture.py steps 100 --count 5 --log-prefix cruise   five step tests, one file each

A recorded log is the raw text from the robot. Check it with tools/analyze.py
and plot it with tools/plot.py. Recording a log does not validate a
requirement: see firmware/README.md for what each test needs.
"""

import argparse
import fcntl
import glob
import os
import re
import select
import struct
import sys
import termios
import time
import tty

BAUD = termios.B115200

# The line that tells us a command has finished, by command letter.
DONE = {
    "s": r"^# step done",
    "r": r"^R,",
    "w": r"^# sweep: (suggested gains|no usable data)",
    "d": r"^# done",
    "v": r"^# done",
    "t": r"^T,",
    "e": r"^E,",
    "i": r"^U,",
    "g": r"^G,",
    "a": r"^K,3,",
    "c": r"^# (unlocked|locked)",
}
# Lines that mean the command ended early. The recording stops and says why.
ABORT = re.compile(r"^# (STALL|LOCKED|STOP button|err|UART input lost|run TIMEOUT)")


def find_port():
    ports = sorted(glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/ttyACM*"))
    if len(ports) == 1:
        return ports[0]
    if not ports:
        raise SystemExit("error: no /dev/cu.usbmodem* port found. Is the board plugged in? Pass --port to choose one.")
    raise SystemExit("error: several ports found, pass --port: " + ", ".join(ports))


class Port:
    """A raw serial port. Restores the terminal settings when closed."""

    def __init__(self, path):
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self.original = termios.tcgetattr(self.fd)
        tty.setraw(self.fd, termios.TCSANOW)
        settings = termios.tcgetattr(self.fd)
        settings[2] |= termios.CLOCAL | termios.CREAD
        settings[4] = BAUD
        settings[5] = BAUD
        termios.tcsetattr(self.fd, termios.TCSANOW, settings)
        try:
            fcntl.ioctl(self.fd, termios.TIOCMBIS, struct.pack("I", termios.TIOCM_DTR))
        except OSError:
            # Not a real serial device (a pseudo-terminal in a test, for example).
            print("note: could not assert DTR on this port; a Curiosity Nano will not pass data without it", file=sys.stderr)
        self.pending = b""

    def close(self):
        try:
            termios.tcsetattr(self.fd, termios.TCSANOW, self.original)
        finally:
            os.close(self.fd)

    def flush_input(self, quiet_s=0.2):
        """Throw away whatever is already queued, such as a half-sent line."""
        deadline = time.monotonic() + quiet_s
        while time.monotonic() < deadline:
            if select.select([self.fd], [], [], 0.05)[0]:
                os.read(self.fd, 4096)
        self.pending = b""

    def send(self, text):
        data = memoryview((text.rstrip("\r\n") + "\n").encode("ascii"))
        while data:
            if not select.select([], [self.fd], [], 2.0)[1]:
                raise TimeoutError("serial write timed out")
            data = data[os.write(self.fd, data):]

    def lines(self, timeout):
        """Yield complete lines as they arrive, for up to `timeout` seconds."""
        deadline = time.monotonic() + timeout
        while True:
            while b"\n" in self.pending:
                line, _, self.pending = self.pending.partition(b"\n")
                yield line.rstrip(b"\r").decode("ascii", errors="replace")
            wait = deadline - time.monotonic()
            if wait <= 0:
                return
            if select.select([self.fd], [], [], min(wait, 0.25))[0]:
                self.pending += os.read(self.fd, 4096)


def open_log(path):
    if path is None:
        return None
    folder = os.path.dirname(path)
    if folder:
        os.makedirs(folder, exist_ok=True)
    if os.path.exists(path):
        raise SystemExit(f"error: {path} already exists. Raw captures are evidence, so they are never overwritten.")
    return open(path, "w", encoding="ascii", errors="replace")


def record(port, log, timeout, done=None, show=True):
    """Copy lines to the screen and the log until `done` matches, an abort line arrives, or time runs out.

    Returns "done", "aborted" or "timeout".
    """
    done_re = re.compile(done) if done else None
    shown_data = 0
    for line in port.lines(timeout):
        if log:
            log.write(line + "\n")
        # A step test sends 280 telemetry lines. Show progress, not every line.
        if line.startswith("D,") or line.startswith("I,"):
            shown_data += 1
            if show and shown_data % 50 == 1:
                print(f"  ... {line}")
        elif show:
            print(f"  {line}")
        if ABORT.search(line):
            return "aborted"
        if done_re and done_re.search(line):
            return "done"
    return "timeout"


def cmd_term(args):
    port = Port(args.port or find_port())
    log = open_log(args.log)
    print("Connected. Type a command and press Enter (? for help, an empty line stops the motors). Ctrl-D or Ctrl-C to quit.")
    try:
        while True:
            ready = select.select([port.fd, sys.stdin], [], [], 0.25)[0]
            if port.fd in ready:
                port.pending += os.read(port.fd, 4096)
                while b"\n" in port.pending:
                    line, _, port.pending = port.pending.partition(b"\n")
                    text = line.rstrip(b"\r").decode("ascii", errors="replace")
                    print(text)
                    if log:
                        log.write(text + "\n")
            if sys.stdin in ready:
                typed = sys.stdin.readline()
                if typed == "":
                    break
                port.send(typed)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            port.send("x")  # leave the robot stopped
        except OSError:
            pass
        port.close()
        if log:
            log.close()
    return 0


def run_one(port, command, log_path, timeout, until):
    letter = command.strip()[:1]
    done = until or DONE.get(letter)
    log = open_log(log_path)
    try:
        port.flush_input()
        # The configuration line goes first, so the log says which build made it.
        port.send("i")
        record(port, log, 2.0, DONE["i"], show=False)
        port.send(command)
        outcome = record(port, log, timeout, done)
    finally:
        if log:
            log.close()
    if outcome != "done":
        print(f"  -> {outcome}: '{command}' did not finish normally", file=sys.stderr)
    return outcome


def cmd_run(args):
    port = Port(args.port or find_port())
    try:
        outcome = run_one(port, args.command, args.log, args.timeout, args.until)
    except KeyboardInterrupt:
        port.send("x")
        outcome = "aborted"
    finally:
        port.close()
    if args.log:
        print(f"saved {args.log}")
    return 0 if outcome == "done" else 1


def cmd_timing(args):
    """SRS-01 support capture: telemetry for N seconds, bracketed by timing reports."""
    port = Port(args.port or find_port())
    log = open_log(args.log)
    try:
        port.flush_input()
        port.send("i")
        record(port, log, 2.0, DONE["i"], show=False)
        # Reset the firmware's own counters. This first reply covers everything since
        # boot, which is not part of this capture, so it is not written to the log.
        port.send("t")
        record(port, None, 2.0, DONE["t"], show=False)
        port.send("l 1")
        if args.during:
            port.send(args.during)  # for example "v 100 100 30000", so the loop is timed while it works
        print(f"  recording {args.seconds} s of telemetry ...")
        # One extra second so the firmware's own window is at least as long as asked.
        outcome = record(port, log, args.seconds + 1.0, None)
        if args.during:
            port.send("x")
        port.send("l 0")
        record(port, log, 0.5, None, show=False)
        port.send("t")
        final = record(port, log, 2.0, DONE["t"])
    except KeyboardInterrupt:
        port.send("x")
        port.send("l 0")
        outcome = "aborted"
        final = "aborted"
    finally:
        port.close()
        if log:
            log.close()
    if args.log:
        print(f"saved {args.log}")
    return 0 if outcome == "timeout" and final == "done" else 1


def cmd_steps(args):
    """Several step tests in a row, pausing so the robot can be put back at its start."""
    port = Port(args.port or find_port())
    failures = 0
    try:
        for n in range(1, args.count + 1):
            path = f"{args.log_prefix}_{n}.log"
            # Lifting the robot trips the cliff sensors and locks the motors, so
            # unlock after each placement. The firmware still refuses unless
            # every cliff sensor reads safe.
            while True:
                input(f"Step {n} of {args.count} at {args.speed} mm/s. Place the robot, then press Enter (Ctrl-C to quit) ")
                port.flush_input()
                port.send("c")
                unlocked = False
                for line in port.lines(2.0):
                    if line.startswith("# unlocked"):
                        unlocked = True
                        break
                    if line.startswith("# locked"):
                        print(f"  {line}")
                        break
                if unlocked:
                    break
                print("  The motors are still locked. Check the cliff sensors with the a command, then try again.")
            outcome = run_one(port, f"s {args.speed}", path, 8.0, None)
            print(f"saved {path}")
            failures += outcome != "done"
    except KeyboardInterrupt:
        port.send("x")
        failures += 1
    finally:
        port.close()
    return 1 if failures else 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", help="serial device (default: the only /dev/cu.usbmodem* present)")
    sub = parser.add_subparsers(dest="mode", required=True)

    term = sub.add_parser("term", help="interactive terminal")
    term.add_argument("--log", help="also save everything received to this file")
    term.set_defaults(func=cmd_term)

    run = sub.add_parser("run", help="send one command and record until it finishes")
    run.add_argument("command", help='for example "s 60", "r 500" or "w"')
    run.add_argument("--log", help="file for the raw capture")
    run.add_argument("--timeout", type=float, default=30.0, help="seconds to wait (default 30)")
    run.add_argument("--until", help="regular expression for the line that ends the capture")
    run.set_defaults(func=cmd_run)

    timing = sub.add_parser("timing", help="record telemetry for SRS-01")
    timing.add_argument("--seconds", type=float, default=60.0)
    timing.add_argument("--log", help="file for the raw capture")
    timing.add_argument("--during", metavar="COMMAND", help='motion command to run while recording, for example "v 100 100 30000"')
    timing.set_defaults(func=cmd_timing)

    steps = sub.add_parser("steps", help="several SRS-02 step tests, one log each")
    steps.add_argument("speed", type=int, help="mm/s, for example 100 (cruise) or 60 (push)")
    steps.add_argument("--count", type=int, default=5)
    steps.add_argument("--log-prefix", required=True, help="files are named PREFIX_1.log, PREFIX_2.log, ...")
    steps.set_defaults(func=cmd_steps)

    args = parser.parse_args(argv)
    try:
        return args.func(args)
    except (OSError, TimeoutError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())

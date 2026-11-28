#!/usr/bin/env python3
"""Stands in for the robot's ESP32 so the app can be tried without hardware."""

import argparse
import binascii
import json
import math
import struct
import time
from bisect import bisect_right
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

CRUISE_CM_S, PUSH_CM_S, TURN_RAD_S = 10, 6, math.pi / 4
PATH, OBJECT, DESTINATION = range(3)
FLT_MAX = (2 - 2**-23) * 2.0**127

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--port", type=int, default=8080)
parser.add_argument("--legacy", action="store_true", help="behave like the sketch without ack, status and stop")
parser.add_argument("--speed", type=float, default=1, help="multiple of the real driving speed")
parser.add_argument("--block", type=int, action="append", default=[], metavar="N", help="object N gets blocked")
parser.add_argument("--nak", action="store_true", help="refuse every route as if its checksum were wrong")
parser.add_argument("--drop-after", type=float, metavar="SECONDS", help="go silent this long after a route")
parser.add_argument(
    "--stale", type=float, default=0, metavar="SECONDS", help="keep reporting the last run this long after a route"
)
options = parser.parse_args()
IDLE = {"state": "IDLE", "point": 0, "placed": 0, "blocked": []}


def valid(point):
    try:
        numbers = [point[key] for key in ("xCm", "yCm", "headingRad", "type")]
    except (KeyError, TypeError):
        return False
    return (
        all(type(n) in (int, float) and abs(n) <= FLT_MAX for n in numbers)
        and numbers[3] in (PATH, OBJECT, DESTINATION)
    )


def uart_packet(points):
    return struct.pack("<H", len(points)) + b"".join(
        struct.pack("<fffB", p["xCm"], p["yCm"], p["headingRad"], int(p["type"])) for p in points
    )


class Run:
    def __init__(self, points):
        self.points, self.started, self.stopped = points, time.monotonic() + options.stale, None
        self.times, speed = [0.0], CRUISE_CM_S
        for a, b in zip(points, points[1:]):
            speed = {OBJECT: PUSH_CM_S, DESTINATION: CRUISE_CM_S}.get(a["type"], speed)
            turn = abs(math.remainder(b["headingRad"] - a["headingRad"], math.tau))
            drive = math.hypot(b["xCm"] - a["xCm"], b["yCm"] - a["yCm"])
            self.times.append(self.times[-1] + drive / speed + turn / TURN_RAD_S)

    def status(self):
        elapsed = ((self.stopped or time.monotonic()) - self.started) * options.speed
        point = bisect_right(self.times, elapsed) - 1
        types = [p["type"] for p in self.points[: point + 1]]
        reached, released = types.count(OBJECT), types.count(DESTINATION)
        blocked = [i for i in range(reached) if i in options.block]
        state = "PUSH" if reached > released else "NAVIGATE"
        if state == "PUSH" and reached - 1 in blocked:
            state = "BLOCKED"
        if point == len(self.points) - 1:
            state = "COMPLETE"
        elif self.stopped:
            state = "STOPPED"
        placed = released - sum(i < released for i in blocked)
        return {"state": state, "point": point, "placed": placed, "blocked": blocked}


class Robot(BaseHTTPRequestHandler):
    run = None
    earlier = dict(IDLE, state="COMPLETE") if options.stale else IDLE

    def do_GET(self):
        self.answer()

    def do_POST(self):
        self.answer()

    def answer(self):
        body = self.rfile.read(int(self.headers.get("Content-Length", 0)))
        run = Robot.run
        if run and options.drop_after is not None and time.monotonic() - run.started > options.drop_after:
            time.sleep(60)
            return
        route = (self.command, self.path)
        if self.path == "/":
            self.reply(200, "hello from esp32!")
        elif route == ("POST", "/waypoints"):
            self.waypoints(body)
        elif route == ("GET", "/status") and not options.legacy:
            self.reply(200, self.report())
        elif route == ("POST", "/stop") and not options.legacy:
            if run and not run.stopped:
                run.stopped = max(time.monotonic(), run.started)
            self.reply(200, {"stopped": True})
        else:
            self.reply(404, f"File Not Found\n\nURI: {self.path}\nMethod: {self.command}\nArguments: 0\n")

    def waypoints(self, body):
        try:
            document = json.loads(body)
            points = document["points"]
        except (ValueError, KeyError, TypeError):
            points = None
        if not isinstance(points, list):
            return self.reply(400, "Expected a JSON object with a points array.")
        if not 1 <= len(points) <= 500:
            return self.reply(400, "Point count must be between 1 and 500.")
        if not all(map(valid, points)):
            return self.reply(400, "Each point needs finite xCm, yCm, headingRad, and type 0, 1, or 2.")
        result = {"forwarded": len(points)}
        ack = True
        if not options.legacy:
            crc = binascii.crc_hqx(uart_packet(points), 0xFFFF)
            ack = result["ack"] = not options.nak and document.get("crc16", crc) == crc
        if ack:
            Robot.earlier, Robot.run = self.report(), Run(points)
        start = points[0]
        at_home = max(abs(start[key]) for key in ("xCm", "yCm", "headingRad")) < 0.01
        print(f"route of {len(points)} points, {'stored' if ack else 'refused'}", flush=True)
        if not at_home:
            print("warning: the first point is not HOME at (0, 0) facing 0", flush=True)
        self.reply(200, result)

    def report(self):
        """A stale robot starts as if a run just ended and keeps reporting it until a new route starts."""
        run = Robot.run
        return run.status() if run and time.monotonic() >= run.started else Robot.earlier

    def reply(self, code, content):
        text = isinstance(content, str)
        data = (content if text else json.dumps(content)).encode()
        self.send_response(code)
        self.send_header("Content-Type", "text/plain" if text else "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, *_):
        pass


print(f"mock robot on port {options.port}", flush=True)
ThreadingHTTPServer(("", options.port), Robot).serve_forever()

#!/usr/bin/env python3
"""Requirement checks that run on a laptop on the same Wi-Fi as the robot.

Uses only the ESP32 bridge endpoints (GET /pose and POST /commands) and the Python standard library.

  python3 bridge_checks.py IP status             print the latest pose once
  python3 bridge_checks.py IP gaps --seconds 120 SRS-13: largest gap between pose packets while the robot moves
  python3 bridge_checks.py IP deliver --count 100 HRS-08: routes accepted by the ESP32 and answered by the AVR
  python3 bridge_checks.py IP drive --cm 50      SRS-03: drive straight ahead, then measure with a ruler
  python3 bridge_checks.py IP turn --deg 90      SRS-03: turn toward a point to the side, then check the heading

IP is the address the ESP32 prints on its USB serial port at boot.
"""

import argparse
import json
import math
import time
import urllib.error
import urllib.request

WAITING = 0
OPERATIONS = {0: "WAITING", 1: "SEEKING", 2: "PUSHING"}


def get_pose(ip, timeout=2.0):
    with urllib.request.urlopen(f"http://{ip}/pose", timeout=timeout) as reply:
        return json.load(reply)


def send_route(ip, points, timeout=15.0):
    body = json.dumps({"commands": [{"xCm": x, "yCm": y, "eventType": 0} for x, y in points]}).encode()
    request = urllib.request.Request(
        f"http://{ip}/commands", data=body, headers={"Content-Type": "application/json"}, method="POST"
    )
    with urllib.request.urlopen(request, timeout=timeout) as reply:
        return reply.status, json.load(reply)


# main.c sends 4 pose packets for a valid one point route (route read, seek start, seek end, back in
# WAITING) but only 2 when it rejects the route, so 4 new packets mean the route arrived intact.
VALID_ROUTE_PACKETS = 4


def wait_for_waiting(ip, after_sequence, timeout_s):
    """Wait until the AVR is back in WAITING after a route it accepted. Returns the pose or None."""
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        try:
            pose = get_pose(ip)
            newer = (pose["sequence"] - after_sequence) % 65536
            if VALID_ROUTE_PACKETS <= newer < 30000 and pose["operation"] == WAITING:
                return pose
        except (urllib.error.URLError, OSError, ValueError):
            pass
        time.sleep(0.05)
    return None


def status(args):
    pose = get_pose(args.ip)
    print(json.dumps(pose, indent=1))


def gaps(args):
    """Polls /pose and turns ageMs into packet arrival times on the ESP32 clock.

    A skipped sequence number means two packets arrived between polls. The gap is then measured
    across both, so the result can only overstate the real largest gap.
    """
    print(f"Recording for {args.seconds} s. Start a route from the app now.")
    arrivals = []
    last_sequence = None
    end = time.monotonic() + args.seconds
    while time.monotonic() < end:
        try:
            pose = get_pose(args.ip)
        except (urllib.error.URLError, OSError, ValueError):
            time.sleep(0.02)
            continue
        if pose["sequence"] != last_sequence:
            arrivals.append((time.monotonic() - pose["ageMs"] / 1000.0, pose["operation"], pose["sequence"]))
            last_sequence = pose["sequence"]
        time.sleep(0.02)
    moving = []
    for (t0, op0, _), (t1, op1, _) in zip(arrivals, arrivals[1:]):
        if op0 != WAITING and op1 != WAITING:
            moving.append(t1 - t0)
    if not moving:
        print("No packets while the robot was moving. Did a route run during the recording?")
        return
    worst = max(moving)
    print(f"Packets while moving: {len(moving) + 1}")
    print(f"Largest gap: {worst * 1000:.0f} ms, mean gap: {sum(moving) / len(moving) * 1000:.0f} ms")
    print("SRS-13 PASS" if worst <= 0.5 else "SRS-13 FAIL")


def deliver(args):
    """Sends one GO_TO at the robot's own position each time, so it barely moves.

    The ESP32 must accept the route, and the AVR must then report a newer pose in WAITING,
    which it only does after it has read a whole valid route.
    """
    accepted = answered = 0
    for index in range(args.count):
        try:
            pose = get_pose(args.ip)
            status_code, reply = send_route(args.ip, [(pose["xCm"], pose["yCm"])])
            ok = status_code == 200 and reply.get("forwarded") == 1
        except (urllib.error.URLError, OSError, ValueError) as error:
            print(f"{index + 1}: send failed ({error})")
            continue
        accepted += ok
        if ok and wait_for_waiting(args.ip, pose["sequence"], args.wait):
            answered += 1
        else:
            print(f"{index + 1}: no answer from the AVR")
        time.sleep(args.delay)
    print(f"Accepted by the ESP32: {accepted}/{args.count}")
    print(f"Answered by the AVR:   {answered}/{args.count}")
    print("HRS-08 PASS" if answered >= math.ceil(args.count * 0.99) else "HRS-08 FAIL")


def drive_to(ip, distance_cm, turn_deg):
    start = get_pose(ip)
    heading = start["headingRad"] + math.radians(turn_deg)
    target = (start["xCm"] + distance_cm * math.cos(heading), start["yCm"] + distance_cm * math.sin(heading))
    print(f"Start  x={start['xCm']:.1f} y={start['yCm']:.1f} cm heading={math.degrees(start['headingRad']):.1f} deg")
    print(f"Target x={target[0]:.1f} y={target[1]:.1f} cm")
    send_route(ip, [target])
    end = wait_for_waiting(ip, start["sequence"], 120)
    if not end:
        print("The robot did not report back within 120 s.")
        return
    turned = math.degrees(math.atan2(math.sin(end["headingRad"] - start["headingRad"]),
                                     math.cos(end["headingRad"] - start["headingRad"])))
    print(f"End    x={end['xCm']:.1f} y={end['yCm']:.1f} cm, the robot thinks it turned {turned:.1f} deg")
    print("Now measure the real position and heading on the floor. The robot's own estimate is not the result.")


def drive(args):
    drive_to(args.ip, args.cm, 0.0)


def turn(args):
    # The firmware has no turn only command, so the robot turns toward a point to its side and then
    # drives a short way. Check the heading against a printed line after it stops.
    drive_to(args.ip, args.cm, args.deg)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("ip")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("status").set_defaults(run=status)
    p = commands.add_parser("gaps")
    p.add_argument("--seconds", type=float, default=120)
    p.set_defaults(run=gaps)
    p = commands.add_parser("deliver")
    p.add_argument("--count", type=int, default=100)
    p.add_argument("--delay", type=float, default=0.5, help="pause between routes in seconds")
    p.add_argument("--wait", type=float, default=5.0, help="seconds to wait for the AVR each time")
    p.set_defaults(run=deliver)
    p = commands.add_parser("drive")
    p.add_argument("--cm", type=float, default=50)
    p.set_defaults(run=drive)
    p = commands.add_parser("turn")
    p.add_argument("--deg", type=float, default=90, help="positive turns clockwise as seen from above")
    p.add_argument("--cm", type=float, default=15)
    p.set_defaults(run=turn)
    args = parser.parse_args()
    args.run(args)


if __name__ == "__main__":
    main()

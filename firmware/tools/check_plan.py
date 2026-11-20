#!/usr/bin/env python3
"""Check recorded DeskDozer planning requests (SRS-05) without external Python dependencies.

For every planning request the firmware prints a Q line, then for the same request id the keep-out
disks (L), the occupancy grid one row per line (Y) and the route (V). This script checks each request
on its own: the answer time, the route against the disks, the edge band and the grid, and every NO
PATH with an independent search over the same model (the rules in firmware/src/control/astar.h).

It checks firmware-reported evidence only. Whether the disks match the real objects on the mat, and
whether the robot can drive the route, are separate measurements. Malformed, missing and orphaned
lines are failures, never crashes.
"""

import argparse
from dataclasses import dataclass, field
import heapq
import math
from pathlib import Path
import re
import sys

BOARD_X_MM = 1016
BOARD_Y_MM = 762
CELL_MM = 50
COLS = (BOARD_X_MM + CELL_MM - 1) // CELL_MM  # 21
ROWS = (BOARD_Y_MM + CELL_MM - 1) // CELL_MM  # 16
TIMEOUT_MS = 2000  # SRS-05: every request is answered within 2 s
STRAIGHT_COST = CELL_MM
DIAGONAL_COST = 71  # 50 * sqrt(2) rounded up, rule 4

FOUND, NO_PATH, BAD_START, BAD_GOAL, TIMEOUT = 0, 1, 2, 3, 4
STATUS_NAMES = {FOUND: "found", NO_PATH: "no path", BAD_START: "bad start", BAD_GOAL: "bad goal", TIMEOUT: "timeout"}
FIELDS = {"Q": 10, "L": 5, "Y": 3, "V": 4}  # integer fields after the letter
INTEGER = re.compile(r"-?[0-9]{1,10}\Z")
NEIGHBORS = ((1, 0), (0, 1), (-1, 0), (0, -1), (1, 1), (-1, 1), (-1, -1), (1, -1))


@dataclass
class Request:
    line: int
    ident: int
    status: int
    expanded: int
    ms: int
    waypoints: int
    edge: int
    start: tuple
    goal: tuple
    disks: dict = field(default_factory=dict)  # index -> (x, y, r)
    rows: dict = field(default_factory=dict)  # row -> mask
    route: dict = field(default_factory=dict)  # index -> (x, y)
    problems: list = field(default_factory=list)


@dataclass
class Result:
    request: object  # None for a problem that belongs to no request
    status: str
    detail: str


def segment_clear(a, b, disk):
    """Every point of a-b is at least r from the disk center. Exact, like geom_segment_clear_of_disk()."""
    cx, cy, r = disk
    abx, aby = b[0] - a[0], b[1] - a[1]
    apx, apy = cx - a[0], cy - a[1]
    len2 = abx * abx + aby * aby
    dot = abx * apx + aby * apy
    r2 = r * r
    if len2 == 0 or dot <= 0:
        return apx * apx + apy * apy >= r2
    if dot >= len2:
        bx, by = cx - b[0], cy - b[1]
        return bx * bx + by * by >= r2
    cross = abx * apy - aby * apx
    return cross * cross >= r2 * len2  # Python integers do not overflow, so nothing is rounded


def center(col, row):
    return (col * CELL_MM + CELL_MM // 2, row * CELL_MM + CELL_MM // 2)


def ceil_sqrt(n):
    root = math.isqrt(n)
    return root if root * root == n else root + 1


class Model:
    """The planner's world rebuilt from a request's L lines and edge margin (astar.h, rules 1 to 4)."""

    def __init__(self, edge, disks):
        self.edge = edge
        self.disks = disks

    def inside_band(self, p):
        return self.edge <= p[0] <= BOARD_X_MM - self.edge and self.edge <= p[1] <= BOARD_Y_MM - self.edge

    def blocking_disk(self, p):
        """Index of a disk p lies strictly inside, or None."""
        for index, (x, y, r) in enumerate(self.disks):
            if (p[0] - x) ** 2 + (p[1] - y) ** 2 < r * r:
                return index
        return None

    def point_free(self, p):
        return self.inside_band(p) and self.blocking_disk(p) is None

    def segment_free(self, a, b):
        # The band shrunk by the margin is convex, so the ends decide.
        return self.inside_band(a) and self.inside_band(b) and all(segment_clear(a, b, d) for d in self.disks)

    def cell_free(self, col, row):
        return 0 <= col < COLS and 0 <= row < ROWS and self.point_free(center(col, row))

    def row_mask(self, row):
        return sum(1 << col for col in range(COLS) if not self.cell_free(col, row))

    def links(self, p):
        """Cells around point p (its own and the 8 neighbors) that rule 3 links p to, with the link cost."""
        col, row = p[0] // CELL_MM, p[1] // CELL_MM
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                c, r = col + dc, row + dr
                if self.cell_free(c, r) and self.segment_free(p, center(c, r)):
                    q = center(c, r)
                    yield (c, r), ceil_sqrt((q[0] - p[0]) ** 2 + (q[1] - p[1]) ** 2)

    def moves(self, col, row):
        """Rule 3 moves from a free cell, with their cost."""
        for dc, dr in NEIGHBORS:
            c, r = col + dc, row + dr
            if not self.cell_free(c, r):
                continue
            if dc and dr and not (self.cell_free(c, row) and self.cell_free(col, r)):
                continue  # no corner cutting
            if self.segment_free(center(col, row), center(c, r)):
                yield (c, r), DIAGONAL_COST if dc and dr else STRAIGHT_COST

    def route_cost(self, start, goal):
        """Cost of the cheapest route under rules 2 to 4, or None if the graph has no route."""
        if not (self.point_free(start) and self.point_free(goal)):
            return None
        if self.segment_free(start, goal):
            return ceil_sqrt((goal[0] - start[0]) ** 2 + (goal[1] - start[1]) ** 2)
        goal_links = dict(self.links(goal))
        best = {}
        heap = []
        for cell, cost in self.links(start):
            if cost < best.get(cell, math.inf):
                best[cell] = cost
                heapq.heappush(heap, (cost, cell))
        done = set()
        answer = None
        while heap:
            cost, cell = heapq.heappop(heap)
            if cell in done:
                continue
            if answer is not None and cost >= answer:
                break
            done.add(cell)
            if cell in goal_links:
                answer = min(math.inf if answer is None else answer, cost + goal_links[cell])
            for nxt, step in self.moves(*cell):
                if nxt not in done and cost + step < best.get(nxt, math.inf):
                    best[nxt] = cost + step
                    heapq.heappush(heap, (cost + step, nxt))
        return answer


def parse_lines(lines):
    """Group Q, L, Y and V lines by request. Other lines, and comments, are allowed and ignored."""
    requests = []
    open_requests = {}
    stray = []
    for number, raw in enumerate(lines, 1):
        text = raw.strip()
        kind = text.split(",", 1)[0]
        if kind not in FIELDS:
            continue
        parts = text.split(",")[1:]
        ident = int(parts[0]) if parts and INTEGER.fullmatch(parts[0]) else None
        if len(parts) != FIELDS[kind] or not all(INTEGER.fullmatch(p) for p in parts):
            message = f"line {number}: malformed {kind} line"
            if kind == "Q":
                stray.append(message)
                open_requests.pop(ident, None)  # what follows cannot be trusted to belong anywhere
            elif ident in open_requests:
                open_requests[ident].problems.append(message)
            else:
                stray.append(message)
            continue
        values = [int(p) for p in parts]
        if kind == "Q":
            request = Request(number, ident, values[1], values[2], values[3], values[4], values[5], (values[6], values[7]), (values[8], values[9]))
            if values[2] < 0 or values[3] < 0 or values[4] < 0 or values[5] < 0:
                request.problems.append(f"line {number}: negative count, time or edge margin")
            requests.append(request)
            open_requests[ident] = request
            continue
        request = open_requests.get(ident)
        if request is None:
            stray.append(f"line {number}: {kind} line for request {ident}, which has no Q line before it")
            continue
        index = values[1]
        table = {"L": request.disks, "Y": request.rows, "V": request.route}[kind]
        if index in table:
            request.problems.append(f"line {number}: second {kind} line with index {index}")
            continue
        if kind == "L":
            if values[4] < 0:
                request.problems.append(f"line {number}: negative disk radius")
                continue
            table[index] = tuple(values[2:5])
        elif kind == "Y":
            if not (0 <= index < ROWS and 0 <= values[2] < (1 << COLS)):
                request.problems.append(f"line {number}: grid row or mask out of range")
                continue
            table[index] = values[2]
        else:
            table[index] = tuple(values[2:4])
    return requests, stray


def numbered(table, name):
    """The entries of an L or V table in index order, or a problem if the indices are not 0 to n-1."""
    if sorted(table) != list(range(len(table))):
        return None, f"{name} lines are not numbered 0 to {len(table) - 1}"
    return [table[i] for i in range(len(table))], None


def check_grid(request, model, problems):
    missing = [row for row in range(ROWS) if row not in request.rows]
    if missing:
        problems.append(f"no Y line for grid row(s) {', '.join(map(str, missing))}")
        return
    wrong = [row for row in range(ROWS) if request.rows[row] != model.row_mask(row)]
    if wrong:
        problems.append(f"grid row(s) {', '.join(map(str, wrong))} do not match the disks and the edge band")


def check_route(request, model, problems):
    points, problem = numbered(request.route, "V")
    if problem:
        problems.append(problem)
        return
    if len(points) != request.waypoints:
        problems.append(f"the Q line gives {request.waypoints} waypoints but there are {len(points)} V lines")
    if len(points) < 2:
        problems.append("a route needs at least two waypoints")
        return
    if points[0] != request.start:
        problems.append(f"waypoint 0 {points[0]} is not the start {request.start}")
    if points[-1] != request.goal:
        problems.append(f"the last waypoint {points[-1]} is not the goal {request.goal}")
    for i, p in enumerate(points):
        if not model.inside_band(p):
            problems.append(f"waypoint {i} {p} is less than {request.edge} mm from a board edge")
    for i, (a, b) in enumerate(zip(points, points[1:])):
        for k, disk in enumerate(model.disks):
            if not segment_clear(a, b, disk):
                problems.append(f"segment {i} {a}-{b} comes closer than {disk[2]} mm to disk {k} at {disk[:2]}")
    for i, p in enumerate(points[1:-1], 1):
        col, row = p[0] // CELL_MM, p[1] // CELL_MM
        if p[0] < 0 or p[1] < 0 or center(col, row) != p:
            problems.append(f"waypoint {i} {p} is not the center of a grid cell")
        elif col >= COLS or row >= ROWS:
            problems.append(f"waypoint {i} {p} is outside the grid")
        elif row in request.rows and (request.rows[row] >> col) & 1:
            problems.append(f"waypoint {i} {p} is in blocked cell ({col}, {row})")


def check_request(request):
    problems = list(request.problems)
    status = request.status
    if status not in STATUS_NAMES:
        return problems + [f"unknown status {status}"], "unknown"
    name = STATUS_NAMES[status]
    if request.ms > TIMEOUT_MS:
        problems.append(f"answered after {request.ms} ms, more than {TIMEOUT_MS} ms")
    if request.expanded > COLS * ROWS:
        problems.append(f"{request.expanded} cells expanded, but the grid has only {COLS * ROWS}")
    disks, problem = numbered(request.disks, "L")
    if problem:
        return problems + [problem], name
    model = Model(max(request.edge, 0), disks)

    if status == TIMEOUT:
        problems.append(f"no answer within {TIMEOUT_MS} ms")
    elif status == BAD_START:
        if model.point_free(request.start):
            problems.append(f"the start {request.start} is a free point")
    elif status == BAD_GOAL:
        if not model.point_free(request.start):
            problems.append(f"the start {request.start} is not free either, so the answer should be bad start")
        if model.point_free(request.goal):
            problems.append(f"the goal {request.goal} is a free point")
    else:
        check_grid(request, model, problems)
        for label, p in (("start", request.start), ("goal", request.goal)):
            if not model.point_free(p):
                problems.append(f"the {label} {p} is not a free point")
        if status == FOUND:
            check_route(request, model, problems)
        else:
            if request.route:
                problems.append("V lines for a request that found no route")
            if not problems:
                cost = model.route_cost(request.start, request.goal)
                if cost is not None:
                    problems.append(f"planner missed a route: an independent search finds one of cost {cost} mm")
    return problems, name


def check(lines):
    requests, stray = parse_lines(lines)
    results = [Result(None, "FAIL", message) for message in stray]
    counts = {name: 0 for name in STATUS_NAMES.values()}
    for request in requests:
        problems, name = check_request(request)
        counts[name] = counts.get(name, 0) + 1
        label = f"request {request.ident} (line {request.line}): {name}, {request.ms} ms"
        if problems:
            results.append(Result(request, "FAIL", f"{label}: " + "; ".join(problems)))
        elif request.status == FOUND:
            results.append(Result(request, "PASS", f"{label}: {request.waypoints} waypoints, clear of {len(request.disks)} disks"))
        elif request.status == NO_PATH:
            results.append(Result(request, "PASS", f"{label}: an independent search confirms there is no route"))
        else:
            results.append(Result(request, "PASS", f"{label}: confirmed"))
    return results, counts, len(requests)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Check DeskDozer Q/L/Y/V planning records for SRS-05 evidence.",
        epilog=(
            "PASS covers firmware-reported data only. The SRS-05 validation needs ten layouts of four "
            "objects (40 requests): 38 routes and 2 NO PATH, so run with --expect-found 38 "
            "--expect-no-path 2. Exit: 0 every request passes and every expected count matches, "
            "1 a failure or a count mismatch, 2 input error."
        ),
    )
    parser.add_argument("log", type=Path, help="raw UTF-8 serial capture containing Q/L/Y/V records")
    parser.add_argument("--expect-found", type=int, metavar="N", help="number of requests that must have found a route")
    parser.add_argument("--expect-no-path", type=int, metavar="N", help="number of requests that must have answered NO PATH")
    args = parser.parse_args(argv)
    try:
        # A stray byte from the serial line must not abort the check. It turns
        # into a malformed line, which is then reported like any other bad line.
        with args.log.open(encoding="utf-8", errors="replace") as stream:
            results, counts, total = check(stream)
    except (OSError, UnicodeError) as exc:
        parser.error(str(exc))

    for result in results:
        print(f"{result.status}: {result.detail}")
    ok = all(result.status == "PASS" for result in results)
    if total == 0:
        print("FAIL: no planning requests (Q lines) in the log")
        ok = False
    for option, name in ((args.expect_found, "found"), (args.expect_no_path, "no path")):
        if option is not None and counts[name] != option:
            print(f"FAIL: expected {option} requests with {name}, the log has {counts[name]}")
            ok = False
    summary = ", ".join(f"{counts[name]} {name}" for name in STATUS_NAMES.values())
    failed = sum(1 for result in results if result.status != "PASS")
    print(f"{total} requests: {summary}; {len(results) - failed} PASS, {failed} FAIL")
    print("Firmware planning evidence only; the object positions on the mat and the driven routes are separate checks.")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

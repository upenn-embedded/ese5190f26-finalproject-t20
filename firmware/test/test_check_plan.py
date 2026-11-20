"""Behavioral checks for tools/check_plan.py with synthetic planning logs; no hardware required."""

import importlib.util
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

TOOL = Path(__file__).resolve().parents[1] / "tools" / "check_plan.py"
SPEC = importlib.util.spec_from_file_location("deskdozer_check_plan", TOOL)
checker = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = checker
SPEC.loader.exec_module(checker)

EDGE = 160  # EDGE_CLEARANCE_MM
RADIUS = 190  # OBSTACLE_RADIUS_MM

# One block in the middle of the band, and a route over the top of it through the 31 mm gap.
BLOCK = [(508, 381, RADIUS)]
START = (200, 381)
GOAL = (816, 381)
AROUND = [START, (375, 575), (675, 575), GOAL]  # the middle points are centers of cells (7, 11) and (13, 11)

# Two blocks stacked across the whole band: nothing gets from the right half to the left half.
WALL = [(450, 260, RADIUS), (450, 500, RADIUS)]


def grid_rows(edge, disks):
    """The Y masks written out independently of the tool: a cell is blocked unless its center is free."""
    rows = []
    for row in range(16):
        mask = 0
        for col in range(21):
            x, y = col * 50 + 25, row * 50 + 25
            inside = edge <= x <= 1016 - edge and edge <= y <= 762 - edge
            clear = all((x - dx) ** 2 + (y - dy) ** 2 >= r * r for dx, dy, r in disks)
            if not (inside and clear):
                mask |= 1 << col
        rows.append(mask)
    return rows


def request(ident, status, route=(), disks=BLOCK, start=START, goal=GOAL, ms=120, edge=EDGE, rows=None, waypoints=None):
    count = len(route) if waypoints is None else waypoints
    lines = [f"Q,{ident},{status},37,{ms},{count},{edge},{start[0]},{start[1]},{goal[0]},{goal[1]}\n"]
    lines += [f"L,{ident},{i},{x},{y},{r}\n" for i, (x, y, r) in enumerate(disks)]
    masks = grid_rows(edge, disks) if rows is None else rows
    lines += [f"Y,{ident},{row},{mask}\n" for row, mask in enumerate(masks)]
    lines += [f"V,{ident},{i},{x},{y}\n" for i, (x, y) in enumerate(route)]
    return lines


class CheckPlanTests(unittest.TestCase):
    def outcome(self, lines, *options):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "plan.log"
            path.write_text("".join(lines))
            result = subprocess.run([sys.executable, str(TOOL), str(path), *options], capture_output=True, text=True)
        return result.returncode, result.stdout

    def statuses(self, lines):
        results, _, _ = checker.check(lines)
        return [result.status for result in results]

    def details(self, lines):
        results, _, _ = checker.check(lines)
        return " | ".join(result.detail for result in results)

    def test_route_around_a_block_passes(self):
        self.assertEqual(self.statuses(request(1, 0, AROUND)), ["PASS"])

    def test_straight_route_and_other_lines_pass(self):
        lines = ["# DeskDozer ready\n", "D,1,10000,0,0,0,0,0,0,0,0,0\n"] + request(1, 0, [START, (300, 200)], disks=[], goal=(300, 200))
        self.assertEqual(self.statuses(lines), ["PASS"])

    def test_segment_that_clips_a_disk_fails(self):
        clipped = [(508, 390, RADIUS)]  # 185 mm from the top segment
        self.assertEqual(self.statuses(request(1, 0, AROUND, disks=clipped)), ["FAIL"])
        self.assertIn("segment 1", self.details(request(1, 0, AROUND, disks=clipped)))

    def test_touching_a_disk_is_clear(self):
        touching = [(508, 385, RADIUS)]  # the top segment at y = 575 is exactly 190 mm away
        self.assertEqual(self.statuses(request(1, 0, AROUND, disks=touching)), ["PASS"])

    def test_waypoint_in_a_blocked_cell_fails(self):
        rows = grid_rows(EDGE, BLOCK)
        rows[11] |= 1 << 7
        lines = request(1, 0, AROUND, rows=rows)
        self.assertEqual(self.statuses(lines), ["FAIL"])
        self.assertIn("blocked cell (7, 11)", self.details(lines))

    def test_waypoint_off_the_cell_centers_or_near_the_edge_fails(self):
        self.assertIn("not the center", self.details(request(1, 0, [START, (376, 575), (675, 575), GOAL])))
        self.assertIn("from a board edge", self.details(request(1, 0, [START, (375, 625), (675, 575), GOAL])))

    def test_route_must_start_and_end_at_the_request(self):
        self.assertIn("not the start", self.details(request(1, 0, [(210, 381)] + AROUND[1:])))
        self.assertIn("not the goal", self.details(request(1, 0, AROUND[:-1] + [(806, 381)])))
        self.assertIn("at least two", self.details(request(1, 0, [START], disks=[])))

    def test_slow_plan_fails_and_two_seconds_is_allowed(self):
        self.assertEqual(self.statuses(request(1, 0, AROUND, ms=2000)), ["PASS"])
        self.assertEqual(self.statuses(request(1, 0, AROUND, ms=2001)), ["FAIL"])

    def test_genuine_no_path_passes(self):
        lines = request(4, 1, disks=WALL, start=(800, 381), goal=(200, 381))
        self.assertEqual(self.statuses(lines), ["PASS"])
        self.assertIn("confirms", self.details(lines))

    def test_bogus_no_path_fails(self):
        lines = request(4, 1, disks=BLOCK)
        self.assertEqual(self.statuses(lines), ["FAIL"])
        self.assertIn("planner missed a route", self.details(lines))
        # A straight line counts too (rule 2).
        self.assertIn("planner missed a route", self.details(request(5, 1, disks=[], start=(200, 200), goal=(800, 500))))

    def test_bad_start_bad_goal_and_timeout(self):
        self.assertEqual(self.statuses(request(1, 2, start=(100, 100))), ["PASS"])
        self.assertEqual(self.statuses(request(1, 2, start=(508, 300))), ["PASS"])  # inside the block's circle
        self.assertEqual(self.statuses(request(1, 2)), ["FAIL"])  # the start is free
        self.assertEqual(self.statuses(request(1, 3, goal=(900, 381))), ["PASS"])
        self.assertEqual(self.statuses(request(1, 3)), ["FAIL"])
        self.assertEqual(self.statuses(request(1, 3, start=(100, 100), goal=(900, 381))), ["FAIL"])  # should be bad start
        self.assertEqual(self.statuses(request(1, 4, ms=2000)), ["FAIL"])
        self.assertEqual(self.statuses(request(1, 9)), ["FAIL"])

    def test_grid_that_does_not_match_the_disks_fails(self):
        rows = grid_rows(EDGE, BLOCK)
        rows[5] ^= 1 << 3
        self.assertIn("do not match", self.details(request(1, 0, AROUND, rows=rows)))

    def test_malformed_and_missing_lines_fail_without_a_crash(self):
        good = request(1, 0, AROUND)
        cases = {
            "garbled Q": ["Q,2,0,garbled\n"] + good,
            "garbled V": good[:-1] + ["V,1,3,816\n"],
            "missing V": good[:-1],
            "missing Y": [line for line in good if not line.startswith("Y,1,4,")],
            "duplicate V": good + [good[-1]],
            "orphan V": good + ["V,7,0,200,381\n"],
            "orphan after a garbled Q": ["Q,3,0,x\n", "V,3,0,200,381\n"] + good,
            "huge number": good[:-1] + ["V,1,3,99999999999,381\n"],
            "mask out of range": good + ["Y,1,99,0\n"],
            "negative radius": good + ["L,1,1,500,500,-5\n"],
            "too many expansions": [good[0].replace(",37,", ",400,")] + good[1:],
            "L lines with a gap": request(1, 0, AROUND, disks=[]) + ["L,1,1,508,381,190\n"],
        }
        for name, lines in cases.items():
            with self.subTest(case=name):
                self.assertIn("FAIL", self.statuses(lines))

    def test_requests_are_grouped_by_id_and_a_repeated_id_starts_a_new_request(self):
        first = request(1, 0, AROUND)
        second = request(2, 1, disks=WALL, start=(800, 381), goal=(200, 381))
        interleaved = [line for pair in zip(first, second) for line in pair] + first[len(second):] + second[len(first):]
        self.assertEqual(self.statuses(interleaved), ["PASS", "PASS"])
        again = request(1, 0, AROUND) + request(1, 1, disks=WALL, start=(800, 381), goal=(200, 381))
        self.assertEqual(self.statuses(again), ["PASS", "PASS"])

    def test_expected_counts(self):
        lines = request(1, 0, AROUND) + request(2, 1, disks=WALL, start=(800, 381), goal=(200, 381))
        self.assertEqual(self.outcome(lines, "--expect-found", "1", "--expect-no-path", "1")[0], 0)
        code, out = self.outcome(lines, "--expect-found", "2")
        self.assertEqual(code, 1)
        self.assertIn("expected 2 requests with found", out)
        self.assertEqual(self.outcome(lines, "--expect-no-path", "0")[0], 1)
        self.assertEqual(self.outcome(request(1, 0, AROUND, ms=2500), "--expect-found", "1")[0], 1)

    def test_empty_log_fails(self):
        code, out = self.outcome(["# nothing here\n"])
        self.assertEqual(code, 1)
        self.assertIn("no planning requests", out)

    def test_cli_output_and_a_stray_byte(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "plan.log"
            path.write_bytes(b"\xff\n" + "".join(request(1, 0, AROUND)).encode("ascii"))
            result = subprocess.run([sys.executable, str(TOOL), str(path)], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0)
        self.assertIn("PASS: request 1", result.stdout)
        self.assertIn("1 requests: 1 found", result.stdout)

    def test_cli_help_and_missing_file(self):
        result = subprocess.run([sys.executable, str(TOOL), "--help"], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0)
        self.assertIn("--expect-no-path", result.stdout)
        result = subprocess.run([sys.executable, str(TOOL), "/nonexistent/plan.log"], capture_output=True, text=True)
        self.assertEqual(result.returncode, 2)

    def test_segment_clear_matches_the_firmware_cases(self):
        disk = (100, 100, 50)
        self.assertTrue(checker.segment_clear((0, 50), (200, 50), disk))
        self.assertFalse(checker.segment_clear((0, 51), (200, 51), disk))
        self.assertTrue(checker.segment_clear((0, 0), (20, 20), disk))
        self.assertFalse(checker.segment_clear((0, 0), (200, 200), disk))
        self.assertTrue(checker.segment_clear((150, 100), (150, 100), disk))
        self.assertFalse(checker.segment_clear((149, 100), (149, 100), disk))


if __name__ == "__main__":
    unittest.main()

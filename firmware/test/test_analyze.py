"""Behavioral checks for captured timing/step evidence; no hardware required."""

import importlib.util
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

TOOL = Path(__file__).resolve().parents[1] / "tools" / "analyze.py"
SPEC = importlib.util.spec_from_file_location("deskdozer_analyze", TOOL)
analyzer = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = analyzer
SPEC.loader.exec_module(analyzer)


def row(ms, *, mode=3, target=600, left=600, right=600, period=10000):
    duty = 0 if target == 0 else 400
    return f"D,{ms},{period},{mode},{target},{target},{left},{right},{duty},{duty},0,0\n"


def step_log(target=600, base=0):
    rows = [row(base, target=0, left=0, right=0)]
    for t in range(0, 2500, 10):
        speed = 0 if t < 200 else target
        rows.append(row(base + t + 10, target=target, left=speed, right=speed))
    rows.append(row(base + 2510, target=0, left=0, right=0))
    return rows


class AnalyzerTests(unittest.TestCase):
    def statuses(self, rows, check="steps"):
        return [result.status for result in analyzer.analyze(rows, check)]

    def test_complete_steps_both_directions(self):
        for speed in (600, 1000, -600, -1000):
            with self.subTest(speed=speed):
                self.assertEqual(self.statuses(step_log(speed)), ["PASS"])

    def test_right_wheel_failure_is_not_hidden_by_left(self):
        rows = step_log()
        rows[80] = row(800, left=600, right=539)
        self.assertEqual(self.statuses(rows), ["FAIL"])

    def test_slow_settling_fails(self):
        rows = step_log()
        for index in range(1, 33):
            rows[index] = row(index * 10, left=0, right=0)
        self.assertEqual(self.statuses(rows), ["FAIL"])

    def test_exact_band_boundary_passes(self):
        rows = step_log()
        for index in range(21, 251):
            rows[index] = row(index * 10, left=540, right=660)
        self.assertEqual(self.statuses(rows), ["PASS"])

    def test_truncated_before_required_hold_is_insufficient(self):
        self.assertEqual(self.statuses(step_log()[:231]), ["INSUFFICIENT"])

    def test_captured_2300_ms_is_sufficient(self):
        self.assertEqual(self.statuses(step_log()[:232]), ["PASS"])

    def test_missing_onset_cannot_pass(self):
        self.assertEqual(self.statuses(step_log()[1:]), ["INSUFFICIENT"])

    def test_not_at_rest_cannot_pass(self):
        rows = step_log()
        rows[0] = row(0, target=0, left=100, right=0)
        self.assertEqual(self.statuses(rows), ["INSUFFICIENT"])

    def test_one_dropped_sample_inside_hold_is_insufficient(self):
        rows = step_log()
        del rows[100]
        self.assertEqual(self.statuses(rows), ["INSUFFICIENT"])

    def test_reported_tx_drops_prevent_pass(self):
        rows = step_log() + ["T,6000,10000,10000,10000,0,0,200,1\n"]
        self.assertEqual(self.statuses(rows, "all"), ["INSUFFICIENT", "INSUFFICIENT"])

    def test_malformed_and_out_of_range_rows_prevent_pass(self):
        for invalid in ("D,123,garbled\n", "T,6000,10000\n", "D,1,10000,3,600,600,9999999,600,100,100,0,0\n"):
            with self.subTest(invalid=invalid):
                rows = step_log()
                rows.insert(50, invalid)
                self.assertEqual(self.statuses(rows), ["INSUFFICIENT"])

    def test_separate_trials_may_have_idle_logging_gap(self):
        rows = step_log() + step_log(1000, base=10000)
        self.assertEqual(self.statuses(rows), ["PASS", "PASS"])
        self.assertEqual(self.statuses(rows, "timing"), ["INSUFFICIENT"])

    def test_step_target_change_cannot_fake_two_complete_steps(self):
        rows = step_log()[:101] + step_log(1000, base=1000)[1:]
        self.assertEqual(self.statuses(rows), ["INSUFFICIENT", "INSUFFICIENT"])

    def test_empty_log_is_insufficient(self):
        self.assertEqual(self.statuses([], "all"), ["INSUFFICIENT", "INSUFFICIENT"])

    def test_short_clean_timing_is_insufficient(self):
        self.assertEqual(self.statuses(["T,10,10000,10000,10000,0,0,500,0\n"], "timing"), ["INSUFFICIENT"])

    def test_complete_t_aggregate_is_firmware_evidence(self):
        self.assertEqual(self.statuses(["T,6000,9500,10500,10000,0,0,500,0\n"], "timing"), ["PASS"])

    def test_timing_violations_fail(self):
        for timing in (
            "T,6000,8000,12000,10000,2,0,500,0\n",
            "T,6000,10000,10000,10000,0,1,500,0\n",
        ):
            with self.subTest(timing=timing):
                self.assertEqual(self.statuses([timing], "timing"), ["FAIL"])

    def test_contiguous_minute_and_gap(self):
        rows = [row(t, mode=0, target=0, left=0, right=0) for t in range(0, 60001, 10)]
        self.assertEqual(self.statuses(rows, "timing"), ["PASS"])
        del rows[3000]
        self.assertEqual(self.statuses(rows, "timing"), ["INSUFFICIENT"])

    def test_timestamp_reset_and_duplicate_are_not_wraps(self):
        for timestamp in (0, 990):
            rows = step_log()
            rows[100] = row(timestamp)
            self.assertEqual(self.statuses(rows), ["INSUFFICIENT"])

    def test_true_uint32_timestamp_wrap(self):
        rows = step_log(base=0xFFFFFF00)
        wrapped = []
        for text in rows:
            fields = text.strip().split(",")
            fields[1] = str(int(fields[1]) & 0xFFFFFFFF)
            wrapped.append(",".join(fields) + "\n")
        self.assertEqual(self.statuses(wrapped), ["PASS"])

    def test_a_stray_byte_in_the_log_does_not_abort_the_analysis(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "step.log"
            path.write_bytes(b"\xff\n" + "".join(step_log()).encode("ascii"))
            result = subprocess.run([sys.executable, str(TOOL), "--check", "steps", str(path)], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0)
        self.assertIn("PASS", result.stdout)

    def test_cli_help(self):
        result = subprocess.run([sys.executable, str(TOOL), "--help"], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0)
        self.assertIn("--check", result.stdout)
        self.assertIn("GPIO", result.stdout)


if __name__ == "__main__":
    unittest.main()

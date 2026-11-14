"""Checks for tools/plot.py on small made-up logs; no hardware required."""

import contextlib
import importlib.util
import io
from pathlib import Path
import sys
import tempfile
import unittest

TOOL = Path(__file__).resolve().parents[1] / "tools" / "plot.py"

try:
    import matplotlib  # noqa: F401  (plot.py exits at import time without it)
except ImportError:
    matplotlib = None

if matplotlib is not None:
    SPEC = importlib.util.spec_from_file_location("deskdozer_plot", TOOL)
    plot = importlib.util.module_from_spec(SPEC)
    sys.modules[SPEC.name] = plot
    SPEC.loader.exec_module(plot)


def row(ms, mode, target=0, speed=0, duty=0, pos=0):
    return f"D,{ms},10000,{mode},{target},{target},{speed},{speed},{duty},{duty},{pos},{pos}"


def step_rows(start_ms=1000, target=600):
    rows = [row(start_ms + 10 * n, 3) for n in range(20)]
    rows += [row(start_ms + 200 + 10 * n, 3, target, target if n > 15 else 0, 500, n) for n in range(100)]
    rows += [row(start_ms + 1200 + 10 * n, 3) for n in range(30)]
    return rows


@unittest.skipIf(matplotlib is None, "matplotlib is not installed")
class PlotTests(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.dir = Path(self.folder.name)

    def write(self, name, lines):
        path = self.dir / name
        path.write_text("\n".join(lines) + "\n")
        return path

    def run_tool(self, *paths):
        sink = io.StringIO()
        with contextlib.redirect_stdout(sink), contextlib.redirect_stderr(sink):
            code = plot.main([str(p) for p in paths] + ["--out", str(self.dir / "out")])
        return code, sink.getvalue()

    def pictures(self):
        out = self.dir / "out"
        return sorted(p.name for p in out.glob("*.png")) if out.exists() else []

    def test_parse_reads_each_kind_of_line(self):
        path = self.write("mixed.log", [
            "# SIMULATED by test/sim_log.c from a motor model. Not a measurement.",
            "C,76296,1400,1200,100",
            row(1000, 3, 600, 590, 500, 12),
            "W,120,0,0",
            "W,240,168,160",
            "F,350,121,9",
            "R,500.7,499.9,5420",
            "# step done: 60.0 mm/s",
        ])
        log = plot.parse(path)
        self.assertEqual(log["nm_per_count"], 76296)  # the 1:50 motor, taken from the C line
        self.assertEqual(log["d"], [[1000, 10000, 3, 600, 600, 590, 590, 500, 500, 12, 12]])
        self.assertEqual(log["w"], [[120, 0, 0], [240, 168, 160]])
        self.assertEqual(log["fit"], [350, 121, 9])
        self.assertEqual(log["run"], (500.7, 499.9, 5420))
        self.assertTrue(log["simulated"])

    def test_parse_skips_damaged_lines(self):
        path = self.write("damaged.log", [
            row(1000, 3),
            "D,1010,10000,3,600",  # cut short
            "D,1020,10000,3,x,600,0,0,0,0,0,0",  # not a number
            "W,120,abc,0",
            "R,1.0,2.0",
            "garbage \xff\xfe",
            row(1030, 3),
        ])
        log = plot.parse(path)
        self.assertEqual([r[0] for r in log["d"]], [1000, 1030])
        self.assertEqual(log["w"], [])
        self.assertIsNone(log["run"])
        self.assertFalse(log["simulated"])
        self.assertEqual(log["nm_per_count"], plot.DEFAULT_NM_PER_COUNT)

    def test_segments_split_on_mode_and_on_gaps_in_time(self):
        rows = [[1000 + 10 * n, 10000, 3] + [0] * 8 for n in range(5)]
        rows += [[2000, 10000, 0] + [0] * 8]  # idle in between
        rows += [[3000 + 10 * n, 10000, 3] + [0] * 8 for n in range(4)]
        rows += [[9000 + 10 * n, 10000, 3] + [0] * 8 for n in range(3)]  # same mode, but six seconds later
        found = plot.segments(rows, 3)
        self.assertEqual([len(seg) for seg in found], [5, 4, 3])
        self.assertEqual(plot.segments(rows, 4), [])

    def test_one_picture_per_step(self):
        path = self.write("steps.log", step_rows(1000) + [row(5000, 0)] + step_rows(6000, -1000))
        code, _ = self.run_tool(path)
        self.assertEqual(code, 0)
        self.assertEqual(self.pictures(), ["steps.log.step1.png", "steps.log.step2.png"])
        for name in self.pictures():
            self.assertGreater((self.dir / "out" / name).stat().st_size, 5000)

    def test_run_sweep_and_timing_logs(self):
        run = self.write("run.log", [row(1000 + 10 * n, 4, 1000, 990, 800, 26 * n) for n in range(120)] + ["R,119.0,119.1,1190"])
        sweep = self.write("sweep.log", [row(1000 + 10 * n, 5, 0, 300, 400, n) for n in range(60)] + ["W,120,0,0", "W,240,168,160", "W,360,336,317", "F,350,121,3"])
        timing = self.write("timing.log", [f"D,{1000 + 10 * n},{10000 + n % 7 - 3},0,0,0,0,0,0,0,0,0" for n in range(200)])
        code, _ = self.run_tool(run, sweep, timing)
        self.assertEqual(code, 0)
        # A sweep log gets the sweep picture only. Its telemetry rows are not mistaken for a timing capture.
        self.assertEqual(self.pictures(), ["run.log.run.png", "sweep.log.sweep.png", "timing.log.timing.png"])

    def test_a_step_log_without_a_step_gives_no_picture(self):
        # Only the rest phase was captured: there is no moment of the step to plot from.
        path = self.write("rest.log", [row(1000 + 10 * n, 3) for n in range(20)])
        code, output = self.run_tool(path)
        self.assertEqual(code, 1)
        self.assertIn("nothing to plot", output)
        self.assertEqual(self.pictures(), [])

    def test_empty_and_missing_logs(self):
        code, output = self.run_tool(self.write("empty.log", []))
        self.assertEqual(code, 1)
        self.assertIn("nothing to plot", output)
        code, output = self.run_tool(self.dir / "no_such_file.log")
        self.assertEqual(code, 2)
        # Too few periods to say anything about timing.
        code, _ = self.run_tool(self.write("short.log", [row(1000 + 10 * n, 0) for n in range(10)]))
        self.assertEqual(code, 1)

    def test_simulated_logs_are_labelled_in_the_picture(self):
        captured = {}
        real_finish = plot.finish

        def spy(fig, ax, title, detail, simulated, path):
            captured["simulated"] = simulated
            return real_finish(fig, ax, title, detail, simulated, path)

        plot.finish = spy
        self.addCleanup(setattr, plot, "finish", real_finish)
        path = self.write("sim.log", ["# SIMULATED by test/sim_log.c from a motor model. Not a measurement."] + step_rows())
        code, _ = self.run_tool(path)
        self.assertEqual(code, 0)
        self.assertTrue(captured["simulated"])


if __name__ == "__main__":
    unittest.main()

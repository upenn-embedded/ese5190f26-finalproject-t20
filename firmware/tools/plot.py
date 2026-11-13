#!/usr/bin/env python3
"""Plot a DeskDozer capture: step response, straight run, duty sweep, loop timing.

  plot.py LOG [LOG ...] [--out DIR]

Each log is the raw text recorded by tools/capture.py. The script looks at
what the log holds and writes one PNG per test it finds, next to the log or
in --out:

  LOG.step1.png    wheel speed against the +/-10 % band of SRS-02
  LOG.run.png      distance of each wheel against the commanded distance
  LOG.sweep.png    speed against duty, with the fitted line
  LOG.timing.png   histogram of the control period against 10 ms +/- 1 ms

A plot shows what the firmware reported. Pass or fail comes from
tools/analyze.py and from the procedures in firmware/README.md.
Needs matplotlib (pip install matplotlib).
"""

import argparse
import os
import sys
import textwrap

try:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError:
    sys.exit("error: plot.py needs matplotlib. Install it with: python3 -m pip install matplotlib")

# Colors: two categorical hues checked for color-blind separation, the rest neutral ink.
LEFT = "#2a78d6"
RIGHT = "#eb6834"
INK = "#0b0b0b"
INK_2 = "#52514e"
GRID = "#e4e3df"
BAND = "#ecebe7"
SURFACE = "#fcfcfb"

MODE_STEP, MODE_RUN, MODE_SWEEP = 3, 4, 5
DEFAULT_NM_PER_COUNT = 38148


def parse(path):
    """Return the D rows, sweep points, fit, run result and config found in a log."""
    log = {"d": [], "w": [], "fit": None, "run": None, "nm_per_count": DEFAULT_NM_PER_COUNT, "simulated": False}
    with open(path, encoding="ascii", errors="replace") as stream:
        for raw in stream:
            text = raw.strip()
            if "SIMULATED" in text:
                log["simulated"] = True
            kind, _, rest = text.partition(",")
            try:
                if kind == "D":
                    values = [int(v) for v in rest.split(",")]
                    if len(values) == 11:
                        log["d"].append(values)
                elif kind == "W":
                    values = [int(v) for v in rest.split(",")]
                    if len(values) == 3:
                        log["w"].append(values)
                elif kind == "F":
                    log["fit"] = [int(v) for v in rest.split(",")]
                elif kind == "R":
                    left, right, ms = rest.split(",")
                    log["run"] = (float(left), float(right), int(ms))
                elif kind == "C":
                    log["nm_per_count"] = int(rest.split(",")[0])
            except ValueError:
                continue  # a damaged line: analyze.py reports those, a plot just skips them
    return log


def segments(rows, mode):
    """Runs of consecutive rows in one mode, split where the timeline jumps."""
    out, current = [], []
    for row in rows:
        if row[2] == mode and (not current or 0 < row[0] - current[-1][0] <= 100):
            current.append(row)
        else:
            if current:
                out.append(current)
            current = [row] if row[2] == mode else []
    if current:
        out.append(current)
    return out


def new_axes(rows=1, height=3.6):
    fig, axes = plt.subplots(rows, 1, figsize=(8.0, height * rows), sharex=rows > 1, squeeze=False)
    fig.patch.set_facecolor(SURFACE)
    for ax in axes[:, 0]:
        ax.set_facecolor(SURFACE)
        ax.grid(True, color=GRID, linewidth=0.8)
        ax.set_axisbelow(True)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        for side in ("left", "bottom"):
            ax.spines[side].set_color(GRID)
        ax.tick_params(colors=INK_2, labelsize=9)
    return fig, list(axes[:, 0])


def finish(fig, ax, title, detail, simulated, path):
    """Title on the first line, the numbers on a second quieter line."""
    if simulated:
        detail = "SIMULATED from a motor model, not a measurement. " + detail
    lines = textwrap.wrap(detail, 105)
    ax.set_title(title, loc="left", color=INK, fontsize=11, fontweight="bold", pad=10 + 13 * len(lines))
    note = ax.text(0.0, 1.02, "\n".join(lines), transform=ax.transAxes, color=INK_2, fontsize=9, va="bottom", linespacing=1.3)
    note.set_in_layout(False)  # the title's padding already reserves the room
    fig.tight_layout()
    fig.savefig(path, dpi=150, facecolor=SURFACE)
    plt.close(fig)
    print(f"wrote {path}")


def legend(ax, **kwargs):
    ax.legend(frameon=False, fontsize=9, labelcolor=INK_2, **kwargs)


def plot_step(seg, simulated, path):
    onset = next((i for i, r in enumerate(seg) if r[3] != 0), None)
    if onset is None:
        return False
    t0 = seg[onset][0]
    t = [r[0] - t0 for r in seg]
    target = seg[onset][3] / 10.0
    fig, (top, bottom) = new_axes(2, 3.0)

    lo, hi = sorted((0.9 * target, 1.1 * target))
    top.axhspan(lo, hi, color=BAND, zorder=0, label="±10 % band (SRS-02)")
    top.axvline(300, color=INK_2, linewidth=1, linestyle=":")
    top.text(300, hi, " 300 ms", color=INK_2, fontsize=8, va="bottom")
    top.step(t, [r[3] / 10.0 for r in seg], where="post", color=INK_2, linewidth=1.2, linestyle="--", label="commanded")
    top.plot(t, [r[5] / 10.0 for r in seg], color=LEFT, linewidth=2, label="left wheel")
    top.plot(t, [r[6] / 10.0 for r in seg], color=RIGHT, linewidth=2, label="right wheel")
    top.set_ylabel("wheel speed, 100 ms average (mm/s)", color=INK_2, fontsize=9)
    legend(top, loc="lower center" if target > 0 else "upper center", bbox_to_anchor=(0.45, 0.03) if target > 0 else (0.45, 0.97), ncols=4)

    bottom.plot(t, [r[7] / 12.0 for r in seg], color=LEFT, linewidth=2, label="left duty")
    bottom.plot(t, [r[8] / 12.0 for r in seg], color=RIGHT, linewidth=2, label="right duty")
    bottom.set_ylabel("PWM duty (%)", color=INK_2, fontsize=9)
    bottom.set_xlabel("time since the step (ms)", color=INK_2, fontsize=9)
    legend(bottom, loc="upper right")

    finish(fig, top, f"Step from rest to {target:g} mm/s", "Wheel speed is the 100 ms average the firmware logs at 100 Hz.", simulated, path)
    return True


def plot_run(seg, log, path):
    mm = log["nm_per_count"] / 1e6
    t = [(r[0] - seg[0][0]) / 1000.0 for r in seg]
    left = [(r[9] - seg[0][9]) * mm for r in seg]
    right = [(r[10] - seg[0][10]) * mm for r in seg]
    fig, (top, bottom) = new_axes(2, 3.0)

    top.plot(t, left, color=LEFT, linewidth=2, label="left wheel")
    top.plot(t, right, color=RIGHT, linewidth=2, label="right wheel")
    top.set_ylabel("distance by encoder (mm)", color=INK_2, fontsize=9)
    legend(top, loc="lower right")
    bottom.plot(t, [r[5] / 10.0 for r in seg], color=LEFT, linewidth=2, label="left wheel")
    bottom.plot(t, [r[6] / 10.0 for r in seg], color=RIGHT, linewidth=2, label="right wheel")
    bottom.set_ylabel("wheel speed (mm/s)", color=INK_2, fontsize=9)
    bottom.set_xlabel("time (s)", color=INK_2, fontsize=9)
    legend(bottom, loc="upper right")

    detail = "Distance is what the encoders report. Measure the real distance with a ruler."
    if log["run"]:
        detail = f"Encoders report {log['run'][0]:.1f} mm left and {log['run'][1]:.1f} mm right in {log['run'][2] / 1000:.2f} s. Measure the real distance with a ruler."
    finish(fig, top, "Straight run", detail, log["simulated"], path)


def plot_sweep(log, path):
    duty = [w[0] / 12.0 for w in log["w"]]
    fig, (ax,) = new_axes(1, 4.0)
    ax.plot(duty, [w[1] / 10.0 for w in log["w"]], "o", color=LEFT, markersize=7, label="left wheel")
    ax.plot(duty, [w[2] / 10.0 for w in log["w"]], "s", color=RIGHT, markersize=7, label="right wheel")
    detail = "No fit: too few points where the wheels turned."
    if log["fit"]:
        k_q8, deadband, _ = log["fit"]
        k = k_q8 / 256.0  # 0.1 mm/s per duty count
        xs = [deadband / 12.0, 100.0]
        ax.plot(xs, [0.0, k * (1200 - deadband) / 10.0], color=INK_2, linewidth=1.2, linestyle="--", label="fit to the mean of both wheels")
        detail = f"Fit: {k * 1.2:.2f} mm/s per % duty above a {deadband / 12.0:.0f} % deadband."
    ax.set_xlabel("PWM duty (%)", color=INK_2, fontsize=9)
    ax.set_ylabel("wheel speed after 0.6 s (mm/s)", color=INK_2, fontsize=9)
    legend(ax, loc="upper left")
    finish(fig, ax, "Open-loop duty sweep", detail, log["simulated"], path)


def plot_timing(rows, simulated, path):
    periods = [r[1] / 1000.0 for r in rows if r[1] != 0]
    if len(periods) < 50:
        return False
    fig, (ax,) = new_axes(1, 3.8)
    ax.axvspan(9.0, 11.0, color=BAND, zorder=0, label="allowed: 10 ms ± 1 ms (SRS-01)")
    lo, hi = min(min(periods), 8.9), max(max(periods), 11.1)
    ax.hist(periods, bins=110, range=(lo, hi), color=LEFT, edgecolor=SURFACE, linewidth=0.5, label="control periods reported by the firmware")
    ax.set_xlabel("time between control-task starts (ms)", color=INK_2, fontsize=9)
    ax.set_ylabel("number of periods", color=INK_2, fontsize=9)
    legend(ax, loc="upper right")
    outside = sum(1 for p in periods if not 9.0 <= p <= 11.0)
    detail = f"{len(periods)} periods from {min(periods):.3f} to {max(periods):.3f} ms, {outside} outside the band. The logic-analyzer capture is the SRS-01 evidence."
    finish(fig, ax, "Control-task period", detail, simulated, path)
    return True


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("logs", nargs="+")
    parser.add_argument("--out", help="folder for the PNG files (default: next to each log)")
    args = parser.parse_args(argv)

    made = 0
    for path in args.logs:
        try:
            log = parse(path)
        except OSError as error:
            print(f"error: {error}", file=sys.stderr)
            return 2
        base = os.path.join(args.out, os.path.basename(path)) if args.out else path
        if args.out:
            os.makedirs(args.out, exist_ok=True)

        for n, seg in enumerate(segments(log["d"], MODE_STEP), 1):
            made += plot_step(seg, log["simulated"], f"{base}.step{n}.png")
        for seg in segments(log["d"], MODE_RUN)[:1]:
            plot_run(seg, log, f"{base}.run.png")
            made += 1
        if len(log["w"]) >= 3:
            plot_sweep(log, f"{base}.sweep.png")
            made += 1
        if not log["w"] and not any(r[2] in (MODE_STEP, MODE_RUN, MODE_SWEEP) for r in log["d"]):
            made += plot_timing(log["d"], log["simulated"], f"{base}.timing.png")
    if made == 0:
        print("nothing to plot: no step, run, sweep or timing data found", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())

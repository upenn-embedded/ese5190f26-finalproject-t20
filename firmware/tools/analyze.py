#!/usr/bin/env python3
"""Check recorded DeskDozer D/T rows without external Python dependencies.

This checks firmware-reported evidence. It cannot validate the GPIO timing
capture, wheel calibration, physical load, or the fifteen-trial SRS-02 protocol.
Keep raw captures: malformed, missing and dropped records prevent a pass.
"""

import argparse
from dataclasses import dataclass, field
from pathlib import Path
import re
import sys

DRIVE_STEP = 3
PERIOD_MIN_US = 9000
PERIOD_MAX_US = 11000
TIMING_PERIODS = 6000
TIMING_SPAN_MS = 60000
STEP_DEADLINE_MS = 300
STEP_END_MS = 2300
REST_TOLERANCE_X10 = 10  # The logged 100 ms wheel average must be <= 1 mm/s.
INTEGER = re.compile(r"-?[0-9]{1,10}\Z")


@dataclass
class Sample:
    line: int
    ms: int
    period_us: int
    mode: int
    set_l: int
    set_r: int
    speed_l: int
    speed_r: int
    duty_l: int
    duty_r: int
    pos_l: int
    pos_r: int


@dataclass
class Timing:
    line: int
    count: int
    minimum: int
    maximum: int
    average: int
    outside: int
    overruns: int
    execution: int
    dropped: int


@dataclass
class Capture:
    samples: list = field(default_factory=list)
    timing: list = field(default_factory=list)
    errors: list = field(default_factory=list)


@dataclass
class Result:
    label: str
    status: str
    detail: str


def parse_lines(lines):
    """Parse only D/T records; other firmware rows and comments are allowed."""
    capture = Capture()
    for number, raw in enumerate(lines, 1):
        text = raw.strip()
        kind = text.split(",", 1)[0]
        if kind not in ("D", "T"):
            continue
        parts = text.split(",")[1:]
        count = 11 if kind == "D" else 8
        if len(parts) != count or not all(INTEGER.fullmatch(p) for p in parts):
            capture.errors.append(f"line {number}: malformed {kind} record")
            continue
        values = [int(p) for p in parts]
        if kind == "D":
            valid = (
                0 <= values[0] <= 0xFFFFFFFF
                and 0 <= values[1] <= 0xFFFF
                and 0 <= values[2] <= 5
                and all(-32768 <= n <= 32767 for n in values[3:9])
                and all(-0x80000000 <= n <= 0x7FFFFFFF for n in values[9:])
            )
            if valid:
                capture.samples.append(Sample(number, *values))
        else:
            valid = (
                all(0 <= n <= 0xFFFFFFFF for n in values)
                and all(values[i] <= 0xFFFF for i in (1, 2, 4, 5, 6, 7))
                and (values[0] == 0 or values[1] <= values[3] <= values[2])
                and values[4] <= values[0]
            )
            if valid:
                capture.timing.append(Timing(number, *values))
        if not valid:
            capture.errors.append(f"line {number}: out-of-range/inconsistent {kind} record")
    return capture


def elapsed(before, after):
    """Unsigned firmware millisecond subtraction, including a genuine wrap."""
    return (after.ms - before.ms) & 0xFFFFFFFF


def continuous(before, after):
    delta = elapsed(before, after)
    return (
        9 <= delta <= 11
        and PERIOD_MIN_US <= after.period_us <= PERIOD_MAX_US
        and abs(delta * 1000 - after.period_us) <= 1000
    )


def integrity_issues(capture):
    issues = list(capture.errors)
    for timing in capture.timing:
        if timing.dropped:
            issues.append(f"line {timing.line}: firmware reports {timing.dropped} dropped lines")
    return issues


def check_timing(capture):
    label = "SRS-01 firmware timing evidence"
    issues = integrity_issues(capture)
    samples = capture.samples
    violations = [
        f"line {s.line}: period {s.period_us} us"
        for s in samples
        if s.period_us != 0 and not PERIOD_MIN_US <= s.period_us <= PERIOD_MAX_US
    ]
    for row in capture.timing:
        if row.outside or row.overruns or (
            row.count and (row.minimum < PERIOD_MIN_US or row.maximum > PERIOD_MAX_US)
        ):
            violations.append(
                f"line {row.line}: min/max {row.minimum}/{row.maximum} us, "
                f"outside={row.outside}, overruns={row.overruns}"
            )
    if violations:
        return Result(label, "FAIL", "; ".join(violations[:3]))

    for before, after in zip(samples, samples[1:]):
        if not continuous(before, after):
            issues.append(f"line {after.line}: missing/reset/inconsistent timeline after line {before.line}")
    if issues:
        return Result(label, "INSUFFICIENT", "; ".join(issues[:3]))

    span = sum(elapsed(a, b) for a, b in zip(samples, samples[1:]))
    periods = max(0, len(samples) - 1)
    if periods >= TIMING_PERIODS and span >= TIMING_SPAN_MS:
        return Result(label, "PASS", f"{periods} contiguous periods over {span / 1000:.3f} s, all 9..11 ms")

    # Each T row covers a separate reporting window. Do not add overlapping
    # windows or assume several short windows form one uninterrupted capture.
    complete = [
        t for t in capture.timing
        if t.count >= TIMING_PERIODS and t.count * t.average >= TIMING_SPAN_MS * 1000
    ]
    if complete:
        t = complete[-1]
        return Result(
            label, "PASS",
            f"T line {t.line}: {t.count} reported periods, min/max "
            f"{t.minimum}/{t.maximum} us; firmware aggregate only",
        )
    return Result(
        label, "INSUFFICIENT",
        f"need 6000 periods spanning 60 s; captured {periods} contiguous D periods "
        f"over {span / 1000:.3f} s and no complete T window",
    )


def in_band(sample):
    return (
        abs(sample.speed_l - sample.set_l) * 10 <= abs(sample.set_l)
        and abs(sample.speed_r - sample.set_r) * 10 <= abs(sample.set_r)
    )


def check_step(capture, start, end, number):
    samples = capture.samples
    first = samples[start]
    label = f"SRS-02 step {number} (line {first.line}, {first.set_l / 10:g}/{first.set_r / 10:g} mm/s)"
    problems = integrity_issues(capture)
    if first.set_l != first.set_r or abs(first.set_l) not in (600, 1000):
        problems.append("requires equal push/cruise targets (60 or 100 mm/s; signed reverse accepted)")
    if start == 0:
        problems.append("step onset/rest sample is missing")
    else:
        rest = samples[start - 1]
        if not (
            rest.mode == DRIVE_STEP
            and rest.set_l == rest.set_r == rest.duty_l == rest.duty_r == 0
            and abs(rest.speed_l) <= REST_TOLERANCE_X10
            and abs(rest.speed_r) <= REST_TOLERANCE_X10
        ):
            problems.append("no preceding STEP rest sample with both wheels <= 1 mm/s")
        if not continuous(rest, first):
            problems.append("missing/reset/inconsistent sample at step onset")

    window = [first]
    times = [0]
    for sample in samples[start + 1:end]:
        previous = window[-1]
        if not continuous(previous, sample):
            problems.append(f"line {sample.line}: missing/reset/inconsistent sample inside step")
        times.append(times[-1] + elapsed(previous, sample))
        window.append(sample)
        if times[-1] >= STEP_END_MS:
            break

    if problems:
        return Result(label, "INSUFFICIENT", "; ".join(problems[:3]))
    if times[-1] < STEP_END_MS:
        return Result(label, "INSUFFICIENT", f"step ends at {times[-1]} ms; need coverage through 2300 ms")

    last_outside = max((i for i, s in enumerate(window) if not in_band(s)), default=-1)
    settled = last_outside + 1
    if settled >= len(times) or times[settled] > STEP_DEADLINE_MS:
        bad = window[last_outside]
        return Result(
            label, "FAIL",
            f"both wheels did not settle by 300 ms and stay within +/-10% through 2300 ms; "
            f"last outside sample at {times[last_outside]} ms: "
            f"{bad.speed_l / 10:g}/{bad.speed_r / 10:g} mm/s",
        )
    return Result(label, "PASS", f"both wheels settled by {times[settled]} ms; complete +/-10% coverage through 2300 ms")


def check_steps(capture):
    results = []
    samples = capture.samples
    index = 0
    while index < len(samples):
        sample = samples[index]
        if sample.mode != DRIVE_STEP or (sample.set_l == 0 and sample.set_r == 0):
            index += 1
            continue
        end = index + 1
        while end < len(samples):
            next_sample = samples[end]
            if next_sample.mode != DRIVE_STEP or (next_sample.set_l, next_sample.set_r) != (sample.set_l, sample.set_r):
                break
            end += 1
        results.append(check_step(capture, index, end, len(results) + 1))
        index = end
    if not results:
        detail = "; ".join(integrity_issues(capture)[:3]) or "no DRIVE_STEP rest-to-nonzero transitions captured"
        results.append(Result("SRS-02 steps", "INSUFFICIENT", detail))
    return results


def analyze(lines, check="all"):
    capture = parse_lines(lines)
    results = []
    if check in ("all", "timing"):
        results.append(check_timing(capture))
    if check in ("all", "steps"):
        results.extend(check_steps(capture))
    return results


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Evaluate DeskDozer recorded D/T telemetry for SRS-01/02 evidence.",
        epilog=(
            "PASS covers firmware-reported samples only. SRS-01 still needs the 60 s GPIO logic-analyzer "
            "capture under full workload; SRS-02 still needs fifteen documented hardware trials with "
            "calibrated encoders and the prescribed loads. Step rest tolerance is 1 mm/s. "
            "Exit: 0 all selected checks pass, 1 failure/insufficient evidence, 2 input error."
        ),
    )
    parser.add_argument("log", type=Path, help="raw UTF-8 serial capture containing D/T records")
    parser.add_argument("--check", choices=("all", "timing", "steps"), default="all", help="selected checks (default: all); steps alone needs >=2.3 s after each onset")
    args = parser.parse_args(argv)
    try:
        # A stray byte from the serial line must not abort the analysis. It turns
        # into a malformed row, which is then reported like any other bad row.
        with args.log.open(encoding="utf-8", errors="replace") as stream:
            results = analyze(stream, args.check)
    except (OSError, UnicodeError) as exc:
        parser.error(str(exc))
    for result in results:
        print(f"{result.status}: {result.label}: {result.detail}")
    print("Firmware telemetry evidence only; physical timing, calibration, load and trial-count validation remain separate.")
    return 0 if all(r.status == "PASS" for r in results) else 1


if __name__ == "__main__":
    sys.exit(main())

"""Checks the logic of tools/fsr_viewer.html with Node; no browser, board or network.

The viewer keeps everything that does not touch the page (line parsing, the
force calibration, the contact detector, the HRS-05 separation check and the
file formats) in one <script id="fsr-core"> block. This test cuts that block
out of the HTML and runs assertions against it. It is skipped when Node is
not installed.
"""

import re
import shutil
import subprocess
from pathlib import Path
import unittest

VIEWER = Path(__file__).resolve().parents[1] / "tools" / "fsr_viewer.html"

CHECKS = r"""
const assert = require('node:assert/strict');
const C = FsrCore;
const near = (a, b, tol, what) => assert.ok(Math.abs(a - b) <= tol, `${what}: ${a} vs ${b}`);

// A lines: the fifth number is PD4, the last one says whether the motors are locked.
let r = C.parseLine('A,4095,4095,4095,4095,1234,15,15,0,1,42,1\r');
assert.equal(r.kind, 'A');
assert.equal(r.fsr, 1234);
assert.deepEqual(r.raw, [4095, 4095, 4095, 4095, 1234]);
assert.equal(r.locked, true);
assert.equal(C.parseLine('A,1,2,3,4,5,6,7,8,9,10').kind, 'bad');        // a field short
assert.equal(C.parseLine('A,1,2,3,4,x,6,7,8,9,10,0').kind, 'bad');      // not a number
// N lines from the Sprint 2 firmware.
r = C.parseLine('N,12345,1100,1090,537,1,0,800,98,4980');
assert.equal(r.kind, 'N');
assert.equal(r.ms, 12345);
assert.equal(r.fsr, 1100);
assert.equal(r.forceMn, 537);
assert.equal(r.contact, true);
assert.equal(r.overload, false);
assert.equal(r.irMm, 98);
assert.equal(C.parseLine('N,1,2,3').kind, 'bad');
assert.equal(C.parseLine('# STOP button').kind, 'other');
assert.equal(C.parseLine('K,0,3000,2800').kind, 'other');

// The default table is the firmware's FSR_CAL_RAW / FSR_CAL_MN.
const D = C.DEFAULT_CAL;
assert.deepEqual(D.raw, [0, 1024, 2048, 2730, 3413]);
assert.deepEqual(D.mn, [0, 500, 1000, 2000, 5000]);
assert.ok(C.validCal(D));
assert.ok(!C.validCal({ raw: [0, 5, 5], mn: [0, 1, 2] }));
assert.ok(!C.validCal({ raw: [0, 5], mn: [0] }));
D.raw.forEach((raw, i) => assert.equal(C.forceMn(raw, D), D.mn[i]));    // exact at the points
let prev = -1;
for (let raw = 0; raw <= 4095; raw++) {                                  // never falls
  const f = C.forceMn(raw, D);
  assert.ok(f >= prev, `monotonic at ${raw}`);
  prev = f;
}
near(C.forceMn(512, D), 250, 1e-9, 'halfway to the first point');
near(C.forceMn(4096, D), 5000 + 3000 * 683 / 683, 1e-6, 'last slope past the end');
for (let mn = 0; mn <= 6000; mn += 37) {                                 // the inverse
  near(C.forceMn(C.rawForMn(mn, D), D), mn, 1e-6, `round trip ${mn}`);
}
const cal = { raw: [40, 900, 1700, 2600, 3300], mn: [0, 500, 1000, 2000, 5000] };
assert.equal(C.forceMn(20, cal), 0);                                     // below a zero-load point is zero
near(C.forceMn(C.rawForMn(750, cal), cal), 750, 1e-6, 'custom round trip');

// The divider: 10 k to GND, so half scale means the FSR is about 10 k too.
near(C.fsrOhms(2048, 10000), 10000 * 2047 / 2048, 1e-9, 'half scale');
assert.equal(C.fsrOhms(0, 10000), Infinity);
assert.equal(C.fsrOhms(4095, 10000), 0);
near(C.volts(4095), 3.3, 1e-12, 'full scale volts');

// Contact at 0.5 N, released at 0.4 N; overload at 2.0 N, cleared at 1.8 N.
const det = C.makeDetector();
assert.deepEqual(C.detect(det, 499), []);
assert.deepEqual(C.detect(det, 500), ['contact']);
assert.deepEqual(C.detect(det, 450), []);                                // inside the hysteresis band
assert.deepEqual(C.detect(det, 2100), ['overload']);
assert.deepEqual(C.detect(det, 1900), []);
assert.deepEqual(C.detect(det, 1700), ['overload cleared']);
assert.deepEqual(C.detect(det, 400), ['release']);
assert.equal(det.contact, false);

// HRS-05: separated, overlapping and unfinished captures.
const loads = (lists) => C.LOADS_MN.map((mn, i) => ({ mn, readings: lists[i] || [] }));
let sep = C.separation(loads([[30, 32, 28, 31, 29], [900, 910, 905, 899, 902], [1700, 1710, 1690, 1705, 1699], [2600, 2610, 2590, 2605, 2599], [3300, 3290, 3310, 3305, 3295]]));
assert.equal(sep.pass, true);
assert.equal(sep.overlap, false);
assert.equal(sep.pairs.length, 4);
assert.equal(sep.pairs[0].gap, 899 - 32);
sep = C.separation(loads([[30, 32, 28, 31, 29], [900, 910, 905, 899, 902], [1700, 1710, 1690, 1705, 1699], [2600, 2610, 2590, 2605, 1710], [3300, 3290, 3310, 3305, 3295]]));
assert.equal(sep.pass, false);
assert.equal(sep.overlap, true);
assert.equal(sep.pairs[2].state, 'overlap');                             // 1710 at 2 N is not above 1710 at 1 N
sep = C.separation(loads([[30], [900]]));
assert.equal(sep.pass, false);
assert.equal(sep.complete, false);
assert.equal(sep.pairs[0].state, 'ok');
assert.equal(sep.pairs[1].state, 'pending');

// A calibration from the captures, and the lines for config.h.
let res = C.calFromLoads(loads([[30, 34], [900, 910], [1700], [2600], [3300]]));
assert.deepEqual(res.cal.raw, [32, 905, 1700, 2600, 3300]);
assert.deepEqual(res.cal.mn, C.LOADS_MN);
assert.ok(C.calFromLoads(loads([[30]])).error);
assert.ok(C.calFromLoads(loads([[30], [20]])).error);                    // falling readings
const lines = C.configLines(D).split('\n');
assert.ok(lines.includes('#define FSR_CAL_POINTS 5u'));
assert.ok(lines.includes('#define FSR_CAL_RAW    {0u, 1024u, 2048u, 2730u, 3413u}'));
assert.ok(lines.includes('#define FSR_CAL_MN     {0, 500, 1000, 2000, 5000}'));
assert.ok(lines.some((l) => /^#define BLADE_CONTACT_RAW +1024u$/.test(l)));
assert.ok(lines.some((l) => /^#define BLADE_CONTACT_OFF_RAW +819u$/.test(l)));
assert.ok(lines.some((l) => /^#define BLADE_OVERLOAD_RAW +2730u$/.test(l)));
assert.ok(lines.some((l) => /^#define BLADE_OVERLOAD_OFF_RAW +2594u$/.test(l)));

// Files: the viewer's CSV reads back, and raw logs with A or N lines replay.
const samples = [{ t: 0, raw: 100, mn: 48.8, contact: false, overload: false, src: 'A' }, { t: 0.04, raw: 1500, mn: 732, contact: true, overload: false, src: 'A' }];
const csv = C.toCsv(samples);
assert.ok(csv.startsWith('time_s,raw_counts,volts,force_n,contact,overload,source\n'));
let back = C.parseLog(csv);
assert.equal(back.samples.length, 2);
assert.equal(back.samples[1].raw, 1500);
near(back.samples[1].t, 0.04, 1e-9, 'csv time');
back = C.parseLog('# boot\nA,1,1,1,1,10,0,0,0,0,1,1\nK,0,3000,2800\nA,1,1,1,1,20,0,0,0,0,2,1\n');
assert.equal(back.samples.length, 2);
near(back.samples[1].t, 0.04, 1e-9, 'A spacing');
assert.match(back.note, /40 ms/);
back = C.parseLog('N,1000,10,10,5,0,0,0,-1,5000\nN,1010,700,690,340,0,0,0,-1,5000\n');
near(back.samples[1].t, 0.01, 1e-9, 'N time');
assert.equal(back.samples[0].fwContact, false);
const caps = C.capturesCsv(loads([[30], [900]])).split('\n');
assert.equal(caps[0], 'load_n,load_g,application,raw_counts,volts');
assert.equal(caps[2], '0.500,51.0,1,900,0.7253');

// Axis steps.
assert.equal(C.niceStep(10, 5), 2);
assert.equal(C.niceStep(2.5, 5), 0.5);
assert.equal(C.niceStep(4095, 5), 1000);
assert.equal(C.niceStep(12, 5), 2.5);
console.log('fsr viewer core: all checks passed');
"""


@unittest.skipUnless(shutil.which("node"), "Node is not installed")
class FsrViewerCoreTests(unittest.TestCase):
    def test_core_logic(self):
        html = VIEWER.read_text(encoding="utf-8")
        match = re.search(r'<script id="fsr-core">(.*?)</script>', html, re.S)
        self.assertIsNotNone(match, "the fsr-core script block is missing")
        program = match.group(1) + "\n" + CHECKS
        done = subprocess.run(["node", "-e", program], capture_output=True, text=True, timeout=60)
        self.assertEqual(done.returncode, 0, done.stderr or done.stdout)
        self.assertIn("all checks passed", done.stdout)

    def test_page_has_no_external_resources(self):
        # The demo laptop may be offline, so the page must not load anything from the network.
        html = VIEWER.read_text(encoding="utf-8")
        self.assertNotRegex(html, r'<(script|link|img)[^>]+(src|href)="https?://')


if __name__ == "__main__":
    unittest.main()

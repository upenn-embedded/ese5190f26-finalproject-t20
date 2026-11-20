// Checks for src/board.ts: the photo to board homography, the task packet and the destination checks.
// Run from app/ with `npm test`. Node strips the TypeScript types of board.ts itself, so nothing needs building.
import assert from 'node:assert/strict';
import test from 'node:test';
import {
  applyHomography,
  BLOCK_EDGE_MARGIN_MM,
  BOARD_CORNERS,
  BOARD_X_MM,
  BOARD_Y_MM,
  boardGridLines,
  boardToImage,
  crc16ccitt,
  destinationProblem,
  homography,
  imageToBoard,
  imageToBoardMap,
  insideBoard,
  invertHomography,
  makeTaskPacket,
  objectTask,
  polygonCentroid,
  PUSH_MIN_MM,
  quadProblem,
} from '../src/board.ts';

// A camera in front of the mat, looking down at it: the back edge (large y) comes out smaller and higher in the photo,
// and the mat is turned a little. Maps board millimeters to normalized photo coordinates. Written out by hand so the
// solver in board.ts is checked against a map it did not produce.
const KNOWN = [0.0008, 0.0001, 0.08, 0.00002, -0.0006, 0.85, 0.00001, 0.00035, 1];
const project = (h, p) => {
  const w = h[6] * p.x + h[7] * p.y + h[8];
  return { x: (h[0] * p.x + h[1] * p.y + h[2]) / w, y: (h[3] * p.x + h[4] * p.y + h[5]) / w };
};
const KNOWN_QUAD = BOARD_CORNERS.map((corner) => project(KNOWN, corner));
// The whole photo, seen straight from above with the front of the mat at the bottom.
const FULL_QUAD = [{ x: 0, y: 1 }, { x: 1, y: 1 }, { x: 1, y: 0 }, { x: 0, y: 0 }];
// The starting outline in App.tsx.
const INITIAL_QUAD = [{ x: 0.09, y: 0.82 }, { x: 0.91, y: 0.82 }, { x: 0.91, y: 0.18 }, { x: 0.09, y: 0.18 }];

const near = (actual, expected, tolerance, label) => {
  assert.ok(Math.abs(actual.x - expected.x) <= tolerance && Math.abs(actual.y - expected.y) <= tolerance, `${label}: (${actual.x}, ${actual.y}) is not within ${tolerance} of (${expected.x}, ${expected.y})`);
};
const boardGrid = (step) => {
  const points = [];
  for (let x = 0; x <= BOARD_X_MM; x += step) for (let y = 0; y <= BOARD_Y_MM; y += step) points.push({ x, y });
  return points;
};

test('CRC-16/CCITT-FALSE reference vectors', () => {
  assert.equal(crc16ccitt('123456789'), 0x29b1);
  assert.equal(crc16ccitt(''), 0xffff);
  assert.equal(crc16ccitt('A'), 0xb915);
  assert.equal(crc16ccitt('TASK,1,1,200,300,400,500'), 0x6cf8);
  assert.throws(() => crc16ccitt('TASK,1,1,200,300,400,50°'), RangeError);
});

test('task packet matches the firmware reference and send_task.py', () => {
  assert.equal(makeTaskPacket(1, 200, 300, 400, 500), '@TASK,1,1,200,300,400,500*6CF8');
  assert.equal(makeTaskPacket(0, 0, 0, 0, 0), '@TASK,1,0,0,0,0,0*833E');
  assert.equal(makeTaskPacket(65535, 1016, 762, 1016, 762), '@TASK,1,65535,1016,762,1016,762*EC70');
});

test('task packet rounds coordinates to whole millimeters', () => {
  assert.equal(makeTaskPacket(1, 199.6, 300.4, 399.5, 500.49), '@TASK,1,1,200,300,400,500*6CF8');
  // Rounding stays inside the board, so it is not clamping. -0.4 rounds to 0, never to "-0".
  assert.equal(makeTaskPacket(0, -0.4, 0.2, 1016.4, 762.3), makeTaskPacket(0, 0, 0, 1016, 762));
});

test('task packet refuses anything out of range instead of clamping it', () => {
  const cases = [
    [[65536, 0, 0, 0, 0], /sequence/],
    [[-1, 0, 0, 0, 0], /sequence/],
    [[1.5, 0, 0, 0, 0], /sequence/],
    [[1, 1016.5, 0, 0, 0], /x coordinate 1017 mm/],
    [[1, -0.6, 0, 0, 0], /x coordinate -1 mm/],
    [[1, 0, 763, 0, 0], /y coordinate 763 mm/],
    [[1, 0, 0, 2000, 0], /target x coordinate 2000 mm/],
    [[1, 0, 0, 0, 762.5], /target y coordinate 763 mm/],
    [[1, Number.NaN, 0, 0, 0], /x coordinate is not a number/],
    [[1, 0, Number.POSITIVE_INFINITY, 0, 0], /y coordinate is not a number/],
  ];
  for (const [args, message] of cases) assert.throws(() => makeTaskPacket(...args), (error) => error instanceof RangeError && message.test(error.message), `makeTaskPacket(${args.join(', ')})`);
});

test('homography maps the four points exactly and agrees with a known perspective', () => {
  const h = homography(KNOWN_QUAD, BOARD_CORNERS);
  assert.ok(h);
  assert.equal(h[8], 1);
  KNOWN_QUAD.forEach((corner, index) => near(applyHomography(h, corner), BOARD_CORNERS[index], 1e-9, `corner ${index}`));
  // Inverting the known map by hand gives the same matrix up to scale.
  const expected = invertHomography(KNOWN);
  h.forEach((value, index) => assert.ok(Math.abs(value - expected[index]) <= 1e-9 * Math.max(1, Math.abs(expected[index])), `h[${index}] = ${value}, expected ${expected[index]}`));
});

test('board points come back within 0.5 mm through a known synthetic perspective', () => {
  let worst = 0;
  for (const board of boardGrid(50.8)) {
    const photo = project(KNOWN, board);
    const back = imageToBoard(KNOWN_QUAD, photo);
    near(back, board, 0.5, `board point (${board.x}, ${board.y})`);
    worst = Math.max(worst, Math.hypot(back.x - board.x, back.y - board.y));
    near(boardToImage(KNOWN_QUAD, board), photo, 1e-9, `photo of (${board.x}, ${board.y})`);
  }
  // The mapping is exact up to floating point rounding, far below the half millimeter the packet resolves.
  assert.ok(worst < 1e-6, `worst error ${worst} mm`);
});

test('photo -> board -> photo round trips', () => {
  for (const quad of [KNOWN_QUAD, FULL_QUAD, INITIAL_QUAD]) {
    // Points spread over the quad and a little outside it.
    for (let u = -0.1; u <= 1.1; u += 0.1) {
      for (let v = -0.1; v <= 1.1; v += 0.1) {
        const bottom = { x: quad[0].x + (quad[1].x - quad[0].x) * u, y: quad[0].y + (quad[1].y - quad[0].y) * u };
        const top = { x: quad[3].x + (quad[2].x - quad[3].x) * u, y: quad[3].y + (quad[2].y - quad[3].y) * u };
        const photo = { x: bottom.x + (top.x - bottom.x) * v, y: bottom.y + (top.y - bottom.y) * v };
        const board = imageToBoard(quad, photo);
        near(boardToImage(quad, board), photo, 1e-9, `round trip of (${photo.x}, ${photo.y})`);
      }
    }
  }
});

test('the full photo seen from above maps straight to millimeters', () => {
  near(imageToBoard(FULL_QUAD, { x: 0, y: 1 }), { x: 0, y: 0 }, 1e-9, 'FL');
  near(imageToBoard(FULL_QUAD, { x: 0.5, y: 0.5 }), { x: 508, y: 381 }, 1e-9, 'center');
  near(imageToBoard(FULL_QUAD, { x: 0.25, y: 0.1 }), { x: 254, y: 685.8 }, 1e-9, 'back left area');
});

test('a point beyond the horizon has no place on the board', () => {
  // The back edge of the board vanishes about 1.7 photo heights above the top of this photo.
  assert.equal(imageToBoard(KNOWN_QUAD, { x: 0.5, y: -3 }), null);
  // On this side of the horizon a point far above the photo is just a long way behind the board.
  const behind = imageToBoard(KNOWN_QUAD, { x: 0.5, y: -1.5 });
  assert.ok(behind && behind.y > BOARD_Y_MM);
  assert.equal(insideBoard(behind), false);
});

test('degenerate input has no homography', () => {
  const square = [{ x: 0, y: 0 }, { x: 1, y: 0 }, { x: 1, y: 1 }, { x: 0, y: 1 }];
  assert.equal(homography([{ x: 0, y: 0 }, { x: 0, y: 0 }, { x: 1, y: 1 }, { x: 0, y: 1 }], square), null, 'two points coincide');
  assert.equal(homography([{ x: 0, y: 0 }, { x: 0.5, y: 0 }, { x: 1, y: 0 }, { x: 0, y: 1 }], square), null, 'three source points on a line');
  assert.equal(homography(square, [{ x: 0, y: 0 }, { x: 1, y: 1 }, { x: 2, y: 2 }, { x: 0, y: 1 }]), null, 'three destination points on a line');
  assert.equal(homography(square.map(() => ({ x: 0.3, y: 0.3 })), square), null, 'all points coincide');
  assert.equal(homography(square.slice(0, 3), square.slice(0, 3)), null, 'only three points');
  assert.equal(homography([{ x: Number.NaN, y: 0 }, ...square.slice(1)], square), null, 'not a number');
  const flat = [{ x: 0.1, y: 0.8 }, { x: 0.5, y: 0.8 }, { x: 0.9, y: 0.8 }, { x: 0.1, y: 0.2 }];
  assert.equal(imageToBoard(flat, { x: 0.5, y: 0.5 }), null);
  assert.equal(boardToImage(flat, { x: 500, y: 300 }), null);
  assert.equal(imageToBoardMap(flat), null);
  assert.deepEqual(boardGridLines(flat), []);
  assert.equal(invertHomography([1, 2, 3, 2, 4, 6, 0, 0, 1]), null, 'singular matrix');
  assert.equal(applyHomography([1, 0, 0, 0, 1, 0, 1, 0, 0], { x: 0, y: 5 }), null, 'a point that maps to infinity');
});

test('invertHomography handles matrices of very different scales', () => {
  // Photo -> board maps have entries near 1000, board -> photo maps entries near 0.001. Both must invert.
  for (const h of [[1e6, 0, 0, 0, 1, 0, 0, 0, 1], [1e-3, 0, 0.1, 0, -1e-3, 0.9, 1e-6, 2e-6, 1], KNOWN]) {
    const inverse = invertHomography(h);
    assert.ok(inverse, `inverse of ${h}`);
    const p = { x: 0.3, y: 0.7 };
    near(applyHomography(inverse, applyHomography(h, p)), p, 1e-9, `round trip through ${h}`);
  }
});

test('quadProblem accepts outlines a photo of the mat can give', () => {
  assert.equal(quadProblem(INITIAL_QUAD, 4 / 3), null);
  assert.equal(quadProblem(INITIAL_QUAD, 3 / 4), null);
  assert.equal(quadProblem(KNOWN_QUAD, 4 / 3), null);
  assert.equal(quadProblem(FULL_QUAD), null);
  // The same mat photographed from its left side: the front edge runs up the right side of the photo.
  assert.equal(quadProblem([{ x: 0.85, y: 0.9 }, { x: 0.85, y: 0.1 }, { x: 0.15, y: 0.12 }, { x: 0.15, y: 0.88 }], 4 / 3), null);
});

test('quadProblem flags degenerate, crossed, concave and mirrored outlines', () => {
  const flagged = (quad, pattern) => {
    const problem = quadProblem(quad, 4 / 3);
    assert.ok(problem && pattern.test(problem), `expected ${pattern} for ${JSON.stringify(quad)}, got ${problem}`);
  };
  flagged([{ x: 0.1, y: 0.8 }, { x: 0.11, y: 0.8 }, { x: 0.9, y: 0.2 }, { x: 0.1, y: 0.2 }], /FL and FR are too close/);
  flagged([{ x: 0.1, y: 0.8 }, { x: 0.5, y: 0.8 }, { x: 0.9, y: 0.8 }, { x: 0.1, y: 0.2 }], /almost straight at FR/);
  flagged([{ x: 0.1, y: 0.8 }, { x: 0.9, y: 0.2 }, { x: 0.9, y: 0.8 }, { x: 0.1, y: 0.2 }], /crosses itself/);
  flagged([{ x: 0.1, y: 0.8 }, { x: 0.9, y: 0.8 }, { x: 0.45, y: 0.6 }, { x: 0.1, y: 0.2 }], /bends inward/);
  flagged([{ x: 0.91, y: 0.82 }, { x: 0.09, y: 0.82 }, { x: 0.09, y: 0.18 }, { x: 0.91, y: 0.18 }], /mirrored/);
  flagged([{ x: Number.NaN, y: 0.8 }, ...INITIAL_QUAD.slice(1)], /four corners/);
  // The sides at FL meet at about 14 degrees (measured with aspect 1).
  assert.match(quadProblem([{ x: 0.1, y: 0.5 }, { x: 0.9, y: 0.4 }, { x: 0.9, y: 0.6 }, { x: 0.5, y: 0.55 }], 1), /too sharp at FL|corner at FL is too sharp/);
});

test('objectTask sends the centroid and the dragged centroid through the homography', () => {
  const square = [{ x: 0.45, y: 0.45 }, { x: 0.55, y: 0.45 }, { x: 0.55, y: 0.55 }, { x: 0.45, y: 0.55 }];
  assert.deepEqual(objectTask(FULL_QUAD, square, 0.1, -0.2), { x: 508, y: 381, targetX: 610, targetY: 533 });
  // Under perspective: an object outlined around the photo of board point (300, 200), dragged to the photo of (700, 500).
  // The centroid of a square is its center, so the task is exact.
  const at = project(KNOWN, { x: 300, y: 200 });
  const to = project(KNOWN, { x: 700, y: 500 });
  const e = 0.01;
  const outline = [{ x: at.x - e, y: at.y - e }, { x: at.x + e, y: at.y - e }, { x: at.x + e, y: at.y + e }, { x: at.x - e, y: at.y + e }];
  assert.deepEqual(objectTask(KNOWN_QUAD, outline, to.x - at.x, to.y - at.y), { x: 300, y: 200, targetX: 700, targetY: 500 });
  assert.equal(objectTask(FULL_QUAD, [], 0, 0), null);
  assert.equal(objectTask(KNOWN_QUAD, square, 0, -3.5), null, 'a destination beyond the horizon');
});

test('polygonCentroid', () => {
  near(polygonCentroid([{ x: 0, y: 0 }, { x: 2, y: 0 }, { x: 2, y: 2 }, { x: 0, y: 2 }]), { x: 1, y: 1 }, 1e-12, 'square');
  near(polygonCentroid([{ x: 0, y: 0 }, { x: 3, y: 0 }, { x: 0, y: 3 }]), { x: 1, y: 1 }, 1e-12, 'triangle');
  near(polygonCentroid([{ x: 0, y: 0 }, { x: 1, y: 1 }, { x: 2, y: 2 }]), { x: 1, y: 1 }, 1e-12, 'no area');
});

test('destinationProblem: edge margin and shortest move', () => {
  const task = (targetX, targetY, x = 500, y = 400) => ({ x, y, targetX, targetY });
  assert.equal(BLOCK_EDGE_MARGIN_MM, 40);
  assert.equal(PUSH_MIN_MM, 10);
  assert.equal(destinationProblem(task(40, 400)), null);
  assert.equal(destinationProblem(task(BOARD_X_MM - 40, BOARD_Y_MM - 40)), null);
  assert.match(destinationProblem(task(39, 400)), /39 mm from the edge/);
  assert.match(destinationProblem(task(500, BOARD_Y_MM - 39)), /39 mm from the edge/);
  assert.match(destinationProblem(task(500, 20)), /20 mm from the edge/);
  assert.match(destinationProblem(task(-5, 400)), /off the board/);
  assert.match(destinationProblem(task(509, 400)), /moves only 9 mm/);
  assert.equal(destinationProblem(task(510, 400)), null);
  assert.equal(destinationProblem(task(506, 408)), null, 'a 10 mm diagonal move');
  assert.match(destinationProblem(task(Number.NaN, 400)), /off the board/);
});

test('board grid lines follow the perspective', () => {
  const lines = boardGridLines(KNOWN_QUAD, 10);
  assert.equal(lines.length, 18);
  // The first vertical line is x = 101.6 mm, from the front edge to the back edge.
  near(lines[0].start, project(KNOWN, { x: 101.6, y: 0 }), 1e-9, 'start');
  near(lines[0].end, project(KNOWN, { x: 101.6, y: BOARD_Y_MM }), 1e-9, 'end');
  for (const line of boardGridLines(FULL_QUAD, 4)) {
    for (const end of [line.start, line.end]) assert.ok(end.x >= -1e-9 && end.x <= 1 + 1e-9 && end.y >= -1e-9 && end.y <= 1 + 1e-9);
  }
});

test('insideBoard with a margin', () => {
  assert.equal(insideBoard({ x: 0, y: 0 }), true);
  assert.equal(insideBoard({ x: BOARD_X_MM, y: BOARD_Y_MM }), true);
  assert.equal(insideBoard({ x: -0.01, y: 10 }), false);
  assert.equal(insideBoard({ x: 39.9, y: 400 }, 40), false);
  assert.equal(insideBoard({ x: 40, y: 400 }, 40), true);
  assert.equal(insideBoard(null), false);
});

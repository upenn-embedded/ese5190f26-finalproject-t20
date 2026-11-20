/*
 * board.ts - from photo coordinates to board millimeters, and the task packet for the robot.
 *
 * The mat is 1016 x 762 mm with a marker at each corner. The user drags four handles onto the markers, and their
 * positions define the planar perspective map (a homography) between the photo and the board.
 *
 *   Board frame (README 5.1): origin at the front left corner, which is HOME's corner. x points right and y points
 *   toward the back, in millimeters.
 *   Photo points are normalized: 0..1 across the photo's width (x) and height (y, pointing down).
 *   Corner order: front left, front right, back right, back left. They map to (0, 0), (1016, 0), (1016, 762), (0, 762).
 *
 * The packet is the firmware's one-object upload (firmware/PROTOCOL.md):
 *
 *   @TASK,1,<sequence>,<x>,<y>,<target x>,<target y>*CCCC
 *
 * This file has no React Native imports and uses only erasable TypeScript, so Node runs it directly in
 * test/board.test.mjs. Keep it that way: no enums, no namespaces, and only `import type` from other files.
 */
import type { Point, QuadBoundary } from './types';

export const BOARD_X_MM = 1016;
export const BOARD_Y_MM = 762;
/** A pushed block's center must stay this far from every board edge (firmware config.h BLOCK_EDGE_MARGIN_MM). */
export const BLOCK_EDGE_MARGIN_MM = 40;
/** A shorter move is not worth a push (firmware config.h PUSH_MIN_MM). */
export const PUSH_MIN_MM = 10;
/** The board corners in the same order as a QuadBoundary. */
export const BOARD_CORNERS: readonly Point[] = [{ x: 0, y: 0 }, { x: BOARD_X_MM, y: 0 }, { x: BOARD_X_MM, y: BOARD_Y_MM }, { x: 0, y: BOARD_Y_MM }];
/** Handle labels in the same order as a QuadBoundary. FL is the origin and HOME's corner. */
export const CORNER_LABELS = ['FL', 'FR', 'BR', 'BL'] as const;

const SEQUENCE_MAX = 65535;

/** A 3x3 matrix in row-major order. Points are mapped as (x, y, 1) column vectors. */
export type Homography = number[];
/** A map between the photo and the board. It returns null for a point that has no place on the other plane. */
export type PlaneMap = (p: Point) => Point | null;
/** One object to push, in whole millimeters in the board frame. */
export type ObjectTask = { x: number; y: number; targetX: number; targetY: number };
export type Segment = { start: Point; end: Point };

// ---- Homography ------------------------------------------------------------------------------------------------

// After normalization the points are spread over a few units around the origin, so these tolerances only catch input
// that is degenerate to within rounding error. quadProblem() applies the stricter limits a person can see.
const COLLINEAR_TOLERANCE = 1e-9;
const PIVOT_TOLERANCE = 1e-10;

/**
 * The homography that maps src[i] onto dst[i] for each of the four point pairs, with h33 scaled to 1 where possible.
 * Returns null for degenerate input: a point that is not finite, points that coincide, or three points of either set
 * on one line. Then no invertible map exists.
 */
export function homography(src: readonly Point[], dst: readonly Point[]): Homography | null {
  if (src.length !== 4 || dst.length !== 4 || !src.every(isFinitePoint) || !dst.every(isFinitePoint)) return null;
  // Move each set to its centroid and scale it to unit size first (Hartley normalization). The 8x8 system is then well
  // conditioned and the tolerances above mean the same thing for every input. It also keeps h33 = 1 possible: the
  // origin is now the centroid of the source points, which lies inside a convex quad and so cannot map to infinity.
  const srcNorm = normalizer(src);
  const dstNorm = normalizer(dst);
  if (!srcNorm || !dstNorm) return null;
  const a = src.map((p) => normalize(srcNorm, p));
  const b = dst.map((p) => normalize(dstNorm, p));
  if (!generalPosition(a) || !generalPosition(b)) return null;

  // With h33 = 1, each pair gives two linear equations in h11..h32:
  //   u * (h31 x + h32 y + 1) = h11 x + h12 y + h13
  //   v * (h31 x + h32 y + 1) = h21 x + h22 y + h23
  const rows: number[][] = [];
  const rhs: number[] = [];
  for (let i = 0; i < 4; i++) {
    const { x, y } = a[i];
    const { x: u, y: v } = b[i];
    rows.push([x, y, 1, 0, 0, 0, -u * x, -u * y]);
    rhs.push(u);
    rows.push([0, 0, 0, x, y, 1, -v * x, -v * y]);
    rhs.push(v);
  }
  const h = solveLinear(rows, rhs);
  if (!h) return null;
  // Undo the normalization: H = inverse(dst normalizer) * Hn * (src normalizer).
  const normalized = [...h, 1];
  const result = multiply3(denormalizerMatrix(dstNorm), multiply3(normalized, normalizerMatrix(srcNorm)));
  return result.every(Number.isFinite) ? scaleToUnitH33(result) : null;
}

/** Maps p through h. Returns null when p maps to infinity (it lies on the horizon of h). */
export function applyHomography(h: Homography, p: Point): Point | null {
  const w = h[6] * p.x + h[7] * p.y + h[8];
  const x = (h[0] * p.x + h[1] * p.y + h[2]) / w;
  const y = (h[3] * p.x + h[4] * p.y + h[5]) / w;
  return Number.isFinite(x) && Number.isFinite(y) ? { x, y } : null;
}

/** The inverse map of h, or null when h is singular. */
export function invertHomography(h: Homography): Homography | null {
  if (h.length !== 9 || !h.every(Number.isFinite)) return null;
  const [m0, m1, m2, m3, m4, m5, m6, m7, m8] = h;
  // Cofactors of the first row, then the adjugate divided by the determinant.
  const c0 = m4 * m8 - m5 * m7;
  const c1 = m5 * m6 - m3 * m8;
  const c2 = m3 * m7 - m4 * m6;
  const det = m0 * c0 + m1 * c1 + m2 * c2;
  // |det| can be at most the product of the row lengths (Hadamard). Far below that, the matrix is singular to rounding.
  const rowLengths = Math.hypot(m0, m1, m2) * Math.hypot(m3, m4, m5) * Math.hypot(m6, m7, m8);
  if (!(Math.abs(det) > 1e-12 * rowLengths)) return null;
  const adjugate = [c0, m2 * m7 - m1 * m8, m1 * m5 - m2 * m4, c1, m0 * m8 - m2 * m6, m2 * m3 - m0 * m5, c2, m1 * m6 - m0 * m7, m0 * m4 - m1 * m3];
  return scaleToUnitH33(adjugate.map((value) => value / det));
}

// ---- Photo <-> board -------------------------------------------------------------------------------------------

/** Maps normalized photo points to board millimeters, or null when the quad is degenerate. */
export function imageToBoardMap(quad: QuadBoundary): PlaneMap | null {
  const h = homography(quad, BOARD_CORNERS);
  return h ? sideCheckedMap(h, average(quad)) : null;
}

/** Maps board millimeters to normalized photo points, or null when the quad is degenerate. */
export function boardToImageMap(quad: QuadBoundary): PlaneMap | null {
  const h = homography(quad, BOARD_CORNERS);
  const inverse = h ? invertHomography(h) : null;
  return inverse ? sideCheckedMap(inverse, { x: BOARD_X_MM / 2, y: BOARD_Y_MM / 2 }) : null;
}

/** One photo point in board millimeters. Build the map once with imageToBoardMap() to convert many points. */
export function imageToBoard(quad: QuadBoundary, p: Point): Point | null {
  const map = imageToBoardMap(quad);
  return map ? map(p) : null;
}

/** One board point in normalized photo coordinates. */
export function boardToImage(quad: QuadBoundary, p: Point): Point | null {
  const map = boardToImageMap(quad);
  return map ? map(p) : null;
}

/** True when p (board millimeters) lies on the board, at least marginMm inside every edge. */
export function insideBoard(p: Point | null, marginMm = 0): p is Point {
  return p !== null && p.x >= marginMm && p.x <= BOARD_X_MM - marginMm && p.y >= marginMm && p.y <= BOARD_Y_MM - marginMm;
}

/** Board grid lines every 1/divisions of each side, as straight segments in normalized photo coordinates. */
export function boardGridLines(quad: QuadBoundary, divisions = 10): Segment[] {
  const map = boardToImageMap(quad);
  if (!map) return [];
  const lines: Segment[] = [];
  // A homography maps straight lines to straight lines, so the two end points of each line are enough.
  const add = (from: Point, to: Point) => {
    const start = map(from);
    const end = map(to);
    if (start && end) lines.push({ start, end });
  };
  for (let index = 1; index < divisions; index++) {
    const x = (BOARD_X_MM * index) / divisions;
    const y = (BOARD_Y_MM * index) / divisions;
    add({ x, y: 0 }, { x, y: BOARD_Y_MM });
    add({ x: 0, y }, { x: BOARD_X_MM, y });
  }
  return lines;
}

// Limits for a quad a person placed on a photo of the mat. A photo from above keeps the corner angles far inside them.
const MIN_CORNER_GAP = 0.04; // fraction of the photo width
const MIN_CORNER_DEG = 15;

/**
 * Why the four corners cannot be used, or null when they can. aspect is the photo's height divided by its width, so
 * angles and distances are measured as they look in the photo. A usable quad is convex and goes FL, FR, BR, BL
 * counterclockwise as seen on screen (the way a photo from above shows the mat). The reverse order would mirror the
 * board, so it is refused too.
 */
export function quadProblem(quad: QuadBoundary, aspect = 1): string | null {
  if (!quad.every(isFinitePoint) || !(aspect > 0)) return 'The board outline needs four corners.';
  const p = quad.map((q) => ({ x: q.x, y: q.y * aspect }));
  for (let i = 0; i < 4; i++) {
    for (let j = i + 1; j < 4; j++) {
      if (Math.hypot(p[i].x - p[j].x, p[i].y - p[j].y) < MIN_CORNER_GAP) return `${CORNER_LABELS[i]} and ${CORNER_LABELS[j]} are too close together. Drag each corner onto its own marker.`;
    }
  }
  // The angle between the two sides that meet at each corner (0 to 180 degrees).
  for (let i = 0; i < 4; i++) {
    const toPrevious = sub(p[(i + 3) % 4], p[i]);
    const toNext = sub(p[(i + 1) % 4], p[i]);
    const degrees = (Math.atan2(Math.abs(cross(toPrevious, toNext)), dot(toPrevious, toNext)) * 180) / Math.PI;
    if (degrees < MIN_CORNER_DEG) return `The corner at ${CORNER_LABELS[i]} is too sharp. Drag each corner onto its marker.`;
    if (degrees > 180 - MIN_CORNER_DEG) return `The outline is almost straight at ${CORNER_LABELS[i]}. Drag each corner onto its marker.`;
  }
  // The turn at each corner. In screen coordinates (y down) a counterclockwise outline turns with a negative sign.
  const turns = p.map((corner, i) => cross(sub(corner, p[(i + 3) % 4]), sub(p[(i + 1) % 4], corner)));
  if (turns.every((turn) => turn > 0)) return 'The corners are mirrored. FL, FR, BR, BL must go around the mat counterclockwise on screen. Put each label on its own corner.';
  if (!turns.every((turn) => turn < 0)) return 'The outline crosses itself or bends inward. Drag FL, FR, BR and BL onto the front left, front right, back right and back left markers.';
  return homography(quad, BOARD_CORNERS) ? null : 'The board outline is degenerate. Drag each corner onto its marker.';
}

// ---- The task ---------------------------------------------------------------------------------------------------

/**
 * The centroid of a polygon (normalized photo points). An outline with no area falls back to the mean of its points.
 */
export function polygonCentroid(points: readonly Point[]): Point {
  let crossSum = 0;
  let xSum = 0;
  let ySum = 0;
  for (let index = 0; index < points.length; index++) {
    const point = points[index];
    const next = points[(index + 1) % points.length];
    const c = point.x * next.y - next.x * point.y;
    crossSum += c;
    xSum += (point.x + next.x) * c;
    ySum += (point.y + next.y) * c;
  }
  if (Math.abs(crossSum) < Number.EPSILON) return average(points);
  return { x: xSum / (3 * crossSum), y: ySum / (3 * crossSum) };
}

/**
 * The object's center and its destination on the board, rounded to whole millimeters like the packet. The center is the
 * polygon's centroid in the photo, and the destination is that centroid moved by the drag (dx, dy, normalized photo
 * units). Both go through the homography. Returns null when either point has no place on the board plane.
 */
export function objectTask(quad: QuadBoundary, polygon: readonly Point[], dx: number, dy: number): ObjectTask | null {
  const map = imageToBoardMap(quad);
  if (!map || polygon.length === 0) return null;
  const centroid = polygonCentroid(polygon);
  const from = map(centroid);
  const to = map({ x: centroid.x + dx, y: centroid.y + dy });
  if (!from || !to) return null;
  return { x: roundMm(from.x), y: roundMm(from.y), targetX: roundMm(to.x), targetY: roundMm(to.y) };
}

/**
 * A message when the destination is too close to an edge for the robot to push a block there, or the move is too short
 * to push, or null. These are early checks for the user. The firmware still decides whether the push is possible.
 */
export function destinationProblem(task: ObjectTask): string | null {
  const { x, y, targetX, targetY } = task;
  const edge = Math.min(targetX, BOARD_X_MM - targetX, targetY, BOARD_Y_MM - targetY);
  if (!(edge >= 0)) return 'The destination is off the board. Drag the object onto the board.';
  if (!(edge >= BLOCK_EDGE_MARGIN_MM)) return `The destination is ${Math.floor(edge)} mm from the edge of the board. Keep it at least ${BLOCK_EDGE_MARGIN_MM} mm from every edge.`;
  const move = Math.hypot(targetX - x, targetY - y);
  if (!(move >= PUSH_MIN_MM)) return `The object moves only ${Math.round(move)} mm. Drag it at least ${PUSH_MIN_MM} mm.`;
  return null;
}

/** CRC-16/CCITT-FALSE (polynomial 0x1021, start 0xFFFF, no reflection, no final XOR) over ASCII text. */
export function crc16ccitt(text: string): number {
  let crc = 0xffff;
  for (let index = 0; index < text.length; index++) {
    const byte = text.charCodeAt(index);
    if (byte > 0x7f) throw new RangeError('crc16ccitt() takes ASCII text only.');
    crc ^= byte << 8;
    for (let bit = 0; bit < 8; bit++) crc = crc & 0x8000 ? ((crc << 1) ^ 0x1021) & 0xffff : (crc << 1) & 0xffff;
  }
  return crc;
}

/**
 * The packet line for one object, without the line ending. Coordinates are rounded to whole millimeters. Anything that
 * then lies outside the board, and a sequence that is not a whole number from 0 to 65535, throws a RangeError. Nothing
 * is ever clamped.
 */
export function makeTaskPacket(sequence: number, x: number, y: number, targetX: number, targetY: number): string {
  if (!Number.isInteger(sequence) || sequence < 0 || sequence > SEQUENCE_MAX) throw new RangeError(`The sequence must be a whole number from 0 to ${SEQUENCE_MAX}, not ${sequence}.`);
  const fields = [packetMm('x', x, BOARD_X_MM), packetMm('y', y, BOARD_Y_MM), packetMm('target x', targetX, BOARD_X_MM), packetMm('target y', targetY, BOARD_Y_MM)];
  const body = `TASK,1,${sequence},${fields.join(',')}`;
  return `@${body}*${crc16ccitt(body).toString(16).toUpperCase().padStart(4, '0')}`;
}

// ---- Helpers ----------------------------------------------------------------------------------------------------

type Normalizer = { cx: number; cy: number; s: number };

function isFinitePoint(p: Point) {
  return Number.isFinite(p.x) && Number.isFinite(p.y);
}

function average(points: readonly Point[]): Point {
  const sum = points.reduce((total, p) => ({ x: total.x + p.x, y: total.y + p.y }), { x: 0, y: 0 });
  return { x: sum.x / points.length, y: sum.y / points.length };
}

function sub(a: Point, b: Point): Point {
  return { x: a.x - b.x, y: a.y - b.y };
}

function cross(a: Point, b: Point) {
  return a.x * b.y - a.y * b.x;
}

function dot(a: Point, b: Point) {
  return a.x * b.x + a.y * b.y;
}

// -0 becomes 0, so a packet never shows "-0".
function roundMm(value: number) {
  return Math.round(value) + 0;
}

function packetMm(name: string, value: number, limit: number) {
  if (!Number.isFinite(value)) throw new RangeError(`The ${name} coordinate is not a number (${value}).`);
  const mm = roundMm(value);
  if (mm < 0 || mm > limit) throw new RangeError(`The ${name} coordinate ${mm} mm is outside the board (0 to ${limit} mm).`);
  return mm;
}

/**
 * A homography sends a point on the far side of its horizon (where w = 0) to a mirrored place. Such a point is not on
 * the visible plane at all, so the map refuses it. `inside` is a point known to be on the right side.
 */
function sideCheckedMap(h: Homography, inside: Point): PlaneMap {
  const side = Math.sign(h[6] * inside.x + h[7] * inside.y + h[8]);
  return (p) => (Math.sign(h[6] * p.x + h[7] * p.y + h[8]) === side ? applyHomography(h, p) : null);
}

// Moves the centroid of the points to the origin and scales their mean distance from it to sqrt(2).
function normalizer(points: readonly Point[]): Normalizer | null {
  const { x: cx, y: cy } = average(points);
  const spread = points.reduce((total, p) => total + Math.hypot(p.x - cx, p.y - cy), 0) / points.length;
  return spread > 0 && Number.isFinite(spread) ? { cx, cy, s: Math.SQRT2 / spread } : null;
}

function normalize(n: Normalizer, p: Point): Point {
  return { x: (p.x - n.cx) * n.s, y: (p.y - n.cy) * n.s };
}

function normalizerMatrix(n: Normalizer): Homography {
  return [n.s, 0, -n.s * n.cx, 0, n.s, -n.s * n.cy, 0, 0, 1];
}

function denormalizerMatrix(n: Normalizer): Homography {
  return [1 / n.s, 0, n.cx, 0, 1 / n.s, n.cy, 0, 0, 1];
}

// No three of the four (normalized) points on one line. Coinciding points count as collinear.
function generalPosition(p: readonly Point[]) {
  for (let skip = 0; skip < 4; skip++) {
    const [a, b, c] = p.filter((_, index) => index !== skip);
    if (!(Math.abs(cross(sub(b, a), sub(c, a))) > COLLINEAR_TOLERANCE)) return false;
  }
  return true;
}

function multiply3(a: Homography, b: Homography): Homography {
  const out: number[] = [];
  for (let row = 0; row < 3; row++) {
    for (let col = 0; col < 3; col++) out.push(a[row * 3] * b[col] + a[row * 3 + 1] * b[3 + col] + a[row * 3 + 2] * b[6 + col]);
  }
  return out;
}

// A homography is only defined up to scale. Scale it so h33 = 1 unless h33 is too small to divide by.
function scaleToUnitH33(h: Homography): Homography {
  const largest = Math.max(...h.map(Math.abs));
  return Math.abs(h[8]) > 1e-9 * largest ? h.map((value) => value / h[8]) : h;
}

/** Solves a x = b by Gaussian elimination with partial pivoting. Returns null when a is singular. */
function solveLinear(a: readonly number[][], b: readonly number[]): number[] | null {
  const n = b.length;
  const m = a.map((row, index) => [...row, b[index]]);
  for (let col = 0; col < n; col++) {
    // Swap the row with the largest entry in this column to the top, which keeps rounding errors small.
    let pivot = col;
    for (let row = col + 1; row < n; row++) if (Math.abs(m[row][col]) > Math.abs(m[pivot][col])) pivot = row;
    if (!(Math.abs(m[pivot][col]) > PIVOT_TOLERANCE)) return null;
    [m[col], m[pivot]] = [m[pivot], m[col]];
    for (let row = col + 1; row < n; row++) {
      const factor = m[row][col] / m[col][col];
      for (let k = col; k <= n; k++) m[row][k] -= factor * m[col][k];
    }
  }
  const x: number[] = Array(n).fill(0);
  for (let row = n - 1; row >= 0; row--) {
    let sum = m[row][n];
    for (let k = row + 1; k < n; k++) sum -= m[row][k] * x[k];
    x[row] = sum / m[row][row];
  }
  return x.every(Number.isFinite) ? x : null;
}

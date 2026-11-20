import { Point } from './types';

// Photo <-> board conversions (the homography from the four corner markers) live in board.ts.

export function fitImage(imageWidth: number, imageHeight: number, boxWidth: number, boxHeight: number) {
  const scale = Math.min(boxWidth / imageWidth, boxHeight / imageHeight);
  const width = imageWidth * scale;
  const height = imageHeight * scale;
  return { x: (boxWidth - width) / 2, y: (boxHeight - height) / 2, width, height };
}

export function convexHull(points: Point[]): Point[] {
  if (points.length <= 3) return points;
  const sorted = [...points].sort((a, b) => a.x - b.x || a.y - b.y);
  const cross = (o: Point, a: Point, b: Point) => (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
  const lower: Point[] = [];
  for (const point of sorted) { while (lower.length >= 2 && cross(lower[lower.length - 2], lower[lower.length - 1], point) <= 0) lower.pop(); lower.push(point); }
  const upper: Point[] = [];
  for (let i = sorted.length - 1; i >= 0; i--) { const point = sorted[i]; while (upper.length >= 2 && cross(upper[upper.length - 2], upper[upper.length - 1], point) <= 0) upper.pop(); upper.push(point); }
  lower.pop(); upper.pop(); return lower.concat(upper);
}

export function polygonsOverlap(a: Point[], b: Point[], epsilon = 0.0005) {
  for (const polygon of [a, b]) for (let i = 0; i < polygon.length; i++) {
    const p1 = polygon[i], p2 = polygon[(i + 1) % polygon.length], nx = -(p2.y - p1.y), ny = p2.x - p1.x;
    let aMin = Infinity, aMax = -Infinity, bMin = Infinity, bMax = -Infinity;
    for (const p of a) { const v = p.x * nx + p.y * ny; aMin = Math.min(aMin, v); aMax = Math.max(aMax, v); }
    for (const p of b) { const v = p.x * nx + p.y * ny; bMin = Math.min(bMin, v); bMax = Math.max(bMax, v); }
    if (aMax <= bMin + epsilon || bMax <= aMin + epsilon) return false;
  }
  return true;
}

export const clamp = (value: number, min: number, max: number) => Math.max(min, Math.min(max, value));

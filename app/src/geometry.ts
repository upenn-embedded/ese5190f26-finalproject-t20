import { Point, RectBoundary } from './types';

export function fitImage(imageWidth: number, imageHeight: number, boxWidth: number, boxHeight: number) {
  const scale = Math.min(boxWidth / imageWidth, boxHeight / imageHeight);
  const width = imageWidth * scale;
  const height = imageHeight * scale;
  return { x: (boxWidth - width) / 2, y: (boxHeight - height) / 2, width, height };
}

export function boundaryCorners(boundary: RectBoundary, aspect = 1): Point[] {
  const c = Math.cos(boundary.rotation),
    s = Math.sin(boundary.rotation),
    hw = boundary.width / 2,
    hh = (boundary.height * aspect) / 2;
  return [
    { x: -hw, y: -hh },
    { x: hw, y: -hh },
    { x: hw, y: hh },
    { x: -hw, y: hh },
  ].map((p) => ({
    x: boundary.cx + p.x * c - p.y * s,
    y: (boundary.cy * aspect + p.x * s + p.y * c) / aspect,
  }));
}

export function pointInBoundary(point: Point, boundary: RectBoundary, margin = 0, aspect = 1) {
  const c = Math.cos(-boundary.rotation),
    s = Math.sin(-boundary.rotation),
    dx = point.x - boundary.cx,
    dy = (point.y - boundary.cy) * aspect;
  const x = dx * c - dy * s,
    y = dx * s + dy * c;
  return Math.abs(x) <= boundary.width / 2 - margin && Math.abs(y) <= (boundary.height * aspect) / 2 - margin;
}

export function convexHull(points: Point[]): Point[] {
  if (points.length <= 3) return points;
  const sorted = [...points].sort((a, b) => a.x - b.x || a.y - b.y);
  const cross = (o: Point, a: Point, b: Point) => (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
  const lower: Point[] = [];
  for (const point of sorted) {
    while (lower.length >= 2 && cross(lower[lower.length - 2], lower[lower.length - 1], point) <= 0) lower.pop();
    lower.push(point);
  }
  const upper: Point[] = [];
  for (let i = sorted.length - 1; i >= 0; i--) {
    const point = sorted[i];
    while (upper.length >= 2 && cross(upper[upper.length - 2], upper[upper.length - 1], point) <= 0) upper.pop();
    upper.push(point);
  }
  lower.pop();
  upper.pop();
  return lower.concat(upper);
}

export function polygonCentroid(points: Point[]): Point {
  let crossSum = 0,
    xSum = 0,
    ySum = 0;
  for (let index = 0; index < points.length; index++) {
    const point = points[index],
      next = points[(index + 1) % points.length];
    const cross = point.x * next.y - next.x * point.y;
    crossSum += cross;
    xSum += (point.x + next.x) * cross;
    ySum += (point.y + next.y) * cross;
  }
  if (Math.abs(crossSum) < Number.EPSILON) {
    return points.reduce((sum, point) => ({ x: sum.x + point.x / points.length, y: sum.y + point.y / points.length }), {
      x: 0,
      y: 0,
    });
  }
  return { x: xSum / (3 * crossSum), y: ySum / (3 * crossSum) };
}

export type Bounds = { minX: number; minY: number; maxX: number; maxY: number };

export function polygonBounds(points: Point[]): Bounds {
  return points.reduce(
    (bounds, point) => ({
      minX: Math.min(bounds.minX, point.x),
      minY: Math.min(bounds.minY, point.y),
      maxX: Math.max(bounds.maxX, point.x),
      maxY: Math.max(bounds.maxY, point.y),
    }),
    { minX: Infinity, minY: Infinity, maxX: -Infinity, maxY: -Infinity },
  );
}

export function polygonsOverlap(a: Point[], b: Point[], epsilon = 0.0005) {
  for (const polygon of [a, b])
    for (let i = 0; i < polygon.length; i++) {
      const p1 = polygon[i],
        p2 = polygon[(i + 1) % polygon.length],
        nx = -(p2.y - p1.y),
        ny = p2.x - p1.x;
      let aMin = Infinity,
        aMax = -Infinity,
        bMin = Infinity,
        bMax = -Infinity;
      for (const p of a) {
        const v = p.x * nx + p.y * ny;
        aMin = Math.min(aMin, v);
        aMax = Math.max(aMax, v);
      }
      for (const p of b) {
        const v = p.x * nx + p.y * ny;
        bMin = Math.min(bMin, v);
        bMax = Math.max(bMax, v);
      }
      if (aMax <= bMin + epsilon || bMax <= aMin + epsilon) return false;
    }
  return true;
}

export const clamp = (value: number, min: number, max: number) => Math.max(min, Math.min(max, value));

// Vectors and angles

export function wrapAngle(angle: number): number {
  return Math.atan2(Math.sin(angle), Math.cos(angle));
}

export function rotate(point: Point, angle: number): Point {
  return {
    x: point.x * Math.cos(angle) - point.y * Math.sin(angle),
    y: point.x * Math.sin(angle) + point.y * Math.cos(angle),
  };
}

export function add(a: Point, b: Point): Point {
  return { x: a.x + b.x, y: a.y + b.y };
}

export function dot(a: Point, b: Point): number {
  return a.x * b.x + a.y * b.y;
}

export function distance(a: Point, b: Point): number {
  return Math.hypot(a.x - b.x, a.y - b.y);
}

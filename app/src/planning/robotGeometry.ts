// Robot footprint and collision tests in table cm. A pose is the robot center, and the robot is a
// ROBOT_LENGTH by ROBOT_WIDTH rectangle or, for coarse checks, its bounding circle.
import {
  CELL_SIDE,
  PLANNER_COLLISION_STEP_CM,
  ROBOT_LENGTH,
  ROBOT_WIDTH,
  TABLE_LENGTH,
  TABLE_WIDTH,
} from '../constants';
import { add, distance, polygonsOverlap, rotate } from '../geometry';
import { DetectedObject, Point } from '../types';
import { buildConfigurationGrid } from './configurationGrid';
import { Pose, RobotWaypoint } from './planTypes';

export const ROBOT_RADIUS = Math.hypot(ROBOT_LENGTH, ROBOT_WIDTH) / 2;

export function waypointPoint(point: RobotWaypoint): Point {
  return { x: point.xCm, y: point.yCm };
}

export function robotLineFree(from: Point, to: Point, heading: number, obstacles: Point[][]): boolean {
  const steps = Math.max(1, Math.ceil(distance(from, to) / PLANNER_COLLISION_STEP_CM));
  for (let index = 0; index <= steps; index++) {
    const t = index / steps;
    if (!robotPolygonFree({ x: from.x + (to.x - from.x) * t, y: from.y + (to.y - from.y) * t, heading }, obstacles))
      return false;
  }
  return true;
}

export function robotPolygonFree(pose: Pose, obstacles: Point[][]): boolean {
  return polygonFree(robotPolygon(pose), obstacles);
}

export function robotFootprint(pose: RobotWaypoint): Point[] {
  return robotPolygon({ x: pose.xCm, y: pose.yCm, heading: pose.headingRad });
}

export function robotPolygon(pose: Pose): Point[] {
  const halfLength = ROBOT_LENGTH / 2,
    halfWidth = ROBOT_WIDTH / 2;
  return [
    { x: -halfLength, y: -halfWidth },
    { x: halfLength, y: -halfWidth },
    { x: halfLength, y: halfWidth },
    { x: -halfLength, y: halfWidth },
  ].map((point) => add({ x: pose.x, y: pose.y }, rotate(point, pose.heading)));
}

export function polygonFree(polygon: Point[], obstacles: Point[][]): boolean {
  return (
    polygon.every(
      (point) =>
        point.x >= -1e-8 && point.y >= -1e-8 && point.x <= TABLE_LENGTH + 1e-8 && point.y <= TABLE_WIDTH + 1e-8,
    ) && obstacles.every((obstacle) => !polygonsOverlap(polygon, obstacle))
  );
}

export function robotCircleLineFree(from: Point, to: Point, obstacles: Point[][]): boolean {
  const steps = Math.max(1, Math.ceil(distance(from, to) / PLANNER_COLLISION_STEP_CM));
  for (let index = 0; index <= steps; index++) {
    const t = index / steps;
    if (!robotCircleFree({ x: from.x + (to.x - from.x) * t, y: from.y + (to.y - from.y) * t }, obstacles)) return false;
  }
  return true;
}

export function robotCircleFree(center: Point, obstacles: Point[][]): boolean {
  if (Math.min(center.x, center.y, TABLE_LENGTH - center.x, TABLE_WIDTH - center.y) < ROBOT_RADIUS) return false;
  return obstacles.every((polygon) => distanceToPolygon(center, polygon) >= ROBOT_RADIUS);
}

// Not shared with configurationGrid.ts, which returns Infinity for polygons with fewer than two points.
export function distanceToPolygon(point: Point, polygon: Point[]): number {
  let inside = false;
  let nearest = Infinity;
  for (let index = 0; index < polygon.length; index++) {
    const a = polygon[index],
      b = polygon[(index + 1) % polygon.length];
    if (a.y > point.y !== b.y > point.y && point.x < ((b.x - a.x) * (point.y - a.y)) / (b.y - a.y) + a.x)
      inside = !inside;
    const dx = b.x - a.x,
      dy = b.y - a.y;
    const projection = Math.max(
      0,
      Math.min(1, ((point.x - a.x) * dx + (point.y - a.y) * dy) / (dx * dx + dy * dy || 1)),
    );
    nearest = Math.min(nearest, Math.hypot(point.x - a.x - projection * dx, point.y - a.y - projection * dy));
  }
  return inside ? 0 : nearest;
}

export function configurationCells(objects: DetectedObject[], selectedId: string, clearance: number): Uint8Array {
  const columns = Math.ceil(TABLE_LENGTH / CELL_SIDE);
  const cells = new Uint8Array(columns * Math.ceil(TABLE_WIDTH / CELL_SIDE));
  for (const run of buildConfigurationGrid(objects, selectedId, clearance)) {
    for (let column = run.firstColumn; column <= run.lastColumn; column++) cells[run.row * columns + column] = 1;
  }
  return cells;
}

export function configurationCellBlocked(point: Point, cells: Uint8Array): boolean {
  const column = Math.floor(point.x / CELL_SIDE),
    row = Math.floor(point.y / CELL_SIDE);
  const columns = Math.ceil(TABLE_LENGTH / CELL_SIDE),
    rows = Math.ceil(TABLE_WIDTH / CELL_SIDE);
  return column < 0 || row < 0 || column >= columns || row >= rows || cells[row * columns + column] === 1;
}

export function objectCentroid(pose: Pose, local: Point): Point {
  return add({ x: pose.x, y: pose.y }, rotate(local, pose.heading));
}

export function toCm(points: Point[]): Point[] {
  return points.map(toCmPoint);
}

export function toCmPoint(point: Point): Point {
  return { x: point.x * TABLE_LENGTH, y: point.y * TABLE_WIDTH };
}

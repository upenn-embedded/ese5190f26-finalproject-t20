// Approach path to the staging pose behind the object. Theta* on the CELL_SIDE grid treats the robot
// as its bounding circle, and the last straight run into the staging pose is checked with its full outline.
import { CELL_SIDE, PLANNER_COLLISION_STEP_CM, ROBOT_LENGTH, TABLE_LENGTH, TABLE_WIDTH } from '../constants';
import { distance, polygonsOverlap, wrapAngle } from '../geometry';
import { Point } from '../types';
import { MinQueue } from './minQueue';
import { RobotWaypoint } from './planTypes';
import {
  distanceToPolygon,
  polygonFree,
  ROBOT_RADIUS,
  robotCircleFree,
  robotCircleLineFree,
  robotLineFree,
  robotPolygon,
} from './robotGeometry';

export function prepareApproachStart(
  start: RobotWaypoint,
  obstacles: Point[][],
  releasedPolygon: Point[] | null,
): Point[] | null {
  const direction = { x: Math.cos(start.headingRad), y: Math.sin(start.headingRad) };
  const otherObstacles = releasedPolygon ? obstacles.filter((polygon) => polygon !== releasedPolygon) : obstacles;
  const startPoint = { x: start.xCm, y: start.yCm };
  let releasedClear = false;
  let previousDistance = releasedPolygon ? distanceToPolygon(startPoint, releasedPolygon) : Infinity;
  const maxSteps = Math.ceil(Math.max(TABLE_LENGTH, TABLE_WIDTH) / PLANNER_COLLISION_STEP_CM);
  for (let index = 0; index <= maxSteps; index++) {
    const point = {
      x: startPoint.x - index * PLANNER_COLLISION_STEP_CM * direction.x,
      y: startPoint.y - index * PLANNER_COLLISION_STEP_CM * direction.y,
    };
    const robot = robotPolygon({ ...point, heading: start.headingRad });
    if (!polygonFree(robot, otherObstacles)) return null;
    if (releasedPolygon) {
      const currentDistance = distanceToPolygon(point, releasedPolygon);
      if (currentDistance + 1e-6 < previousDistance) return null;
      previousDistance = currentDistance;
      if (polygonsOverlap(robot, releasedPolygon)) {
        if (releasedClear) return null;
      } else releasedClear = true;
    }
    if (robotCircleFree(point, obstacles)) return index > 0 ? [startPoint, point] : [startPoint];
  }
  return null;
}

export function planApproach(
  staging: Point,
  heading: number,
  obstacles: Point[][],
  approachStart: Point[],
): Point[] | null {
  const angle = heading;
  const direction = { x: Math.cos(angle), y: Math.sin(angle) };
  let preStage: Point | null = null;
  for (let backoffCm = 0; backoffCm <= ROBOT_LENGTH + ROBOT_RADIUS * 2; backoffCm += CELL_SIDE / 2) {
    const point = { x: staging.x - backoffCm * direction.x, y: staging.y - backoffCm * direction.y };
    if (robotCircleFree(point, obstacles) && robotLineFree(point, staging, heading, obstacles)) {
      preStage = point;
      break;
    }
  }
  if (!preStage) return null;

  const nearby: Point[] = [];
  const baseColumn = Math.floor(preStage.x / CELL_SIDE);
  const baseRow = Math.floor(preStage.y / CELL_SIDE);
  for (let row = baseRow - 2; row <= baseRow + 2; row++)
    for (let column = baseColumn - 2; column <= baseColumn + 2; column++) {
      const point = { x: (column + 0.5) * CELL_SIDE, y: (row + 0.5) * CELL_SIDE };
      if (robotCircleLineFree(point, preStage, obstacles)) nearby.push(point);
    }
  nearby.sort((a, b) => distance(a, preStage) - distance(b, preStage));
  // Which cells the search can reach from the start does not depend on the goal. Once one search has
  // used up every reachable cell, an endpoint outside that set cannot be reached either, so it is
  // skipped instead of searched again. Results stay the same and blocked objects answer much faster.
  let reachable: Uint8Array | null = null;
  for (const endpoint of nearby) {
    if (reachable && !reachable[cellIndex(endpoint)]) continue;
    const search = thetaStar(approachStart[approachStart.length - 1], endpoint, obstacles);
    if (search.path) return [...approachStart, ...search.path.slice(1), preStage, staging];
    if (search.exhausted) reachable = search.closed;
  }
  return null;
}

const GRID_COLUMNS = Math.ceil(TABLE_LENGTH / CELL_SIDE);

function cellIndex(point: Point): number {
  return Math.floor(point.y / CELL_SIDE) * GRID_COLUMNS + Math.floor(point.x / CELL_SIDE);
}

type ThetaStarResult = { path: Point[] | null; exhausted: boolean; closed: Uint8Array | null };

function thetaStar(start: Point, goal: Point, obstacles: Point[][]): ThetaStarResult {
  const columns = GRID_COLUMNS;
  const rows = Math.ceil(TABLE_WIDTH / CELL_SIDE);
  const indexOf = cellIndex;
  const startIndex = indexOf(start),
    goalIndex = indexOf(goal);
  const pointOf = (index: number): Point =>
    index === startIndex
      ? start
      : { x: ((index % columns) + 0.5) * CELL_SIDE, y: (Math.floor(index / columns) + 0.5) * CELL_SIDE };
  const notFound: ThetaStarResult = { path: null, exhausted: false, closed: null };
  if (!robotCircleFree(start, obstacles) || !robotCircleFree(goal, obstacles)) return notFound;
  if (startIndex === goalIndex)
    return robotCircleLineFree(start, goal, obstacles)
      ? { path: [start, goal], exhausted: false, closed: null }
      : notFound;
  const size = columns * rows;
  const costs = new Float64Array(size).fill(Infinity);
  const parents = new Int32Array(size).fill(-1);
  const closed = new Uint8Array(size);
  const queue = new MinQueue();
  costs[startIndex] = 0;
  parents[startIndex] = startIndex;
  queue.push(startIndex, distance(start, goal));
  const offsets = [-1, 0, 1];
  while (queue.size) {
    const current = queue.pop()!;
    if (closed[current]) continue;
    if (current === goalIndex) {
      const path: Point[] = [];
      let cursor = current;
      while (cursor !== startIndex) {
        path.push(pointOf(cursor));
        cursor = parents[cursor];
      }
      path.push(start);
      return { path: path.reverse(), exhausted: false, closed: null };
    }
    closed[current] = 1;
    const row = Math.floor(current / columns),
      column = current % columns;
    for (const dy of offsets)
      for (const dx of offsets) {
        if (dx === 0 && dy === 0) continue;
        const nextRow = row + dy,
          nextColumn = column + dx;
        if (nextRow < 0 || nextRow >= rows || nextColumn < 0 || nextColumn >= columns) continue;
        const next = nextRow * columns + nextColumn;
        if (closed[next]) continue;
        const nextPoint = pointOf(next);
        if (!robotCircleLineFree(pointOf(current), nextPoint, obstacles)) continue;
        const parent = parents[current];
        const viaParent = parent >= 0 && robotCircleLineFree(pointOf(parent), nextPoint, obstacles);
        const from = viaParent ? parent : current;
        const newCost = costs[from] + distance(pointOf(from), nextPoint);
        if (newCost < costs[next]) {
          costs[next] = newCost;
          parents[next] = from;
          queue.push(next, newCost + distance(nextPoint, goal));
        }
      }
  }
  return { path: null, exhausted: true, closed };
}

export function waypointsForApproach(points: Point[], startHeading: number, retreatLastIndex: number): RobotWaypoint[] {
  if (!points.length) return [];
  const normalizedStartHeading = (startHeading + Math.PI * 2) % (Math.PI * 2);
  const waypoints: RobotWaypoint[] = [{ xCm: points[0].x, yCm: points[0].y, headingRad: normalizedStartHeading }];
  let heading = normalizedStartHeading;
  for (let index = 1; index < points.length; index++) {
    const previous = points[index - 1],
      current = points[index];
    if (distance(previous, current) < 1e-8) continue;
    if (index <= retreatLastIndex) {
      waypoints.push({ xCm: current.x, yCm: current.y, headingRad: heading });
      continue;
    }
    const nextHeading = (Math.atan2(current.y - previous.y, current.x - previous.x) + Math.PI * 2) % (Math.PI * 2);
    if (Math.abs(wrapAngle(nextHeading - heading)) > 1e-8) {
      waypoints.push({ xCm: previous.x, yCm: previous.y, headingRad: nextHeading });
    }
    waypoints.push({ xCm: current.x, yCm: current.y, headingRad: nextHeading });
    heading = nextHeading;
  }
  return waypoints;
}

import {
  CELL_SIDE, PLANNER_COLLISION_STEP_CM, PLANNER_COLLISION_TURN_STEP_DEG,
  PLANNER_MAX_EXPANSIONS, PLANNER_POSITION_STEP_CM,
  ROBOT_LENGTH, ROBOT_START_TOP_LEFT_X_CM,
  ROBOT_START_TOP_LEFT_Y_CM, ROBOT_WIDTH, TABLE_LENGTH, TABLE_WIDTH,
} from './constants';
import { buildConfigurationGrid, configurationClearance } from './configurationGrid';
import { polygonsOverlap } from './geometry';
import { DetectedObject, ObjectPosition, Point } from './types';

type Pose = { x: number; y: number; heading: number };
type Candidate = { heading: number; staging: Point; localObject: Point[]; localCentroid: Point };
export type RobotWaypoint = { xCm: number; yCm: number; headingRad: number };
const MAX_HELD_WAYPOINT_SPACING_CM = 5;
// Keep in sync with LOCATION_TOLERANCE_CM in firmware/src/constants.h.
const FIRMWARE_ARRIVAL_TOLERANCE_CM = 0.5;
export type PlannedRoute = { status: 'found'; approach: Point[]; robot: Point[]; object: Point[]; waypoints: RobotWaypoint[]; captureWaypointIndex: number } |
  { status: 'no-path' | 'search-limit'; approach: Point[]; robot: Point[]; object: Point[] };

const START: Point = {
  x: ROBOT_START_TOP_LEFT_X_CM + ROBOT_LENGTH / 2,
  y: ROBOT_START_TOP_LEFT_Y_CM + ROBOT_WIDTH / 2,
};
const ROBOT_RADIUS = Math.hypot(ROBOT_LENGTH, ROBOT_WIDTH) / 2;
export const INITIAL_ROBOT_POSE: RobotWaypoint = { xCm: START.x, yCm: START.y, headingRad: 0 };

export function planObjectMove(objects: DetectedObject[], selectedId: string, positions: ObjectPosition[], robotStart: RobotWaypoint = INITIAL_ROBOT_POSE, releasedObjectId?: string): PlannedRoute {
  const selected = objects.find((object) => object.id === selectedId);
  const destination = positions.find((position) => position.id === selectedId);
  const empty: PlannedRoute = { status: 'no-path', approach: [], robot: [], object: [] };
  if (!selected || !destination) return empty;

  const sourcePolygon = toCm(selected.polygon);
  const sourceCentroid = toCmPoint(selected.centroid);
  const goal = { x: sourceCentroid.x + destination.dx * TABLE_LENGTH, y: sourceCentroid.y + destination.dy * TABLE_WIDTH };
  const selectedSpan = sourcePolygon.reduce((longest, first) => Math.max(longest, ...sourcePolygon.map((second) => distance(first, second))), 0);
  const blocked = configurationCells(objects, selectedId, configurationClearance(selectedSpan));
  const otherObjects = objects.filter((object) => object.id !== selectedId);
  const otherPolygons = otherObjects.map((object) => toCm(object.polygon));
  const allPolygons = [sourcePolygon, ...otherPolygons];
  const releasedIndex = otherObjects.findIndex((object) => object.id === releasedObjectId);
  const releasedPolygon = releasedIndex >= 0 ? otherPolygons[releasedIndex] : null;
  const approachStart = prepareApproachStart(robotStart, allPolygons, releasedPolygon);
  if (!approachStart) return empty;

  const goalDirection = { x: goal.x - sourceCentroid.x, y: goal.y - sourceCentroid.y };
  const goalDistance = Math.hypot(goalDirection.x, goalDirection.y);
  if (goalDistance < 1e-8) return empty;
  const candidates: Candidate[] = [];
  for (const angle of [Math.atan2(goalDirection.y, goalDirection.x)]) {
    const direction = { x: Math.cos(angle), y: Math.sin(angle) };
    const rear = Math.min(...sourcePolygon.map((point) => dot(point, direction)));
    const rearOffsets = sourcePolygon.filter((point) => dot(point, direction) <= rear + 1e-6)
      .map((point) => -(point.x - sourceCentroid.x) * direction.y + (point.y - sourceCentroid.y) * direction.x);
    if (Math.min(...rearOffsets) > ROBOT_WIDTH / 2 || Math.max(...rearOffsets) < -ROBOT_WIDTH / 2) continue;
    const centerProjection = dot(sourceCentroid, direction);
    const staging = {
      x: sourceCentroid.x + (rear - centerProjection - ROBOT_LENGTH / 2) * direction.x,
      y: sourceCentroid.y + (rear - centerProjection - ROBOT_LENGTH / 2) * direction.y,
    };
    const stagingPose = { ...staging, heading: angle };
    if (!robotPolygonFree(stagingPose, allPolygons)) continue;
    const localObject = sourcePolygon.map((point) => rotate({ x: point.x - staging.x, y: point.y - staging.y }, -angle));
    const localCentroid = rotate({ x: sourceCentroid.x - staging.x, y: sourceCentroid.y - staging.y }, -angle);
    candidates.push({ heading: angle, staging, localObject, localCentroid });
  }

  let remaining = PLANNER_MAX_EXPANSIONS;
  for (const candidate of candidates) {
    const approach = planApproach(candidate.staging, candidate.heading, allPolygons, approachStart);
    if (!approach) continue;
    const result = searchHeldMove(candidate, goal, otherPolygons, blocked, remaining);
    remaining -= result.expansions;
    if (result.poses) {
      const approachWaypoints = waypointsForApproach(approach, robotStart.headingRad, approachStart.length - 1);
      const originalHeldWaypoints = result.poses.map((pose) => ({ xCm: pose.x, yCm: pose.y, headingRad: pose.heading }));
      const held = simplifyHeldWaypoints(originalHeldWaypoints, candidate, otherPolygons, blocked);
      return {
        status: 'found',
        approach,
        robot: held.robot,
        object: held.object,
        waypoints: [...approachWaypoints, ...held.waypoints.slice(1)],
        captureWaypointIndex: approachWaypoints.length - 1,
      };
    }
    if (remaining <= 0) return { status: 'search-limit', approach: [], robot: [], object: [] };
  }
  return empty;
}

function prepareApproachStart(start: RobotWaypoint, obstacles: Point[][], releasedPolygon: Point[] | null): Point[] | null {
  const direction = { x: Math.cos(start.headingRad), y: Math.sin(start.headingRad) };
  const otherObstacles = releasedPolygon ? obstacles.filter((polygon) => polygon !== releasedPolygon) : obstacles;
  const startPoint = { x: start.xCm, y: start.yCm };
  let releasedClear = false;
  let previousDistance = releasedPolygon ? distanceToPolygon(startPoint, releasedPolygon) : Infinity;
  const maxSteps = Math.ceil(Math.max(TABLE_LENGTH, TABLE_WIDTH) / PLANNER_COLLISION_STEP_CM);
  for (let index = 0; index <= maxSteps; index++) {
    const point = { x: startPoint.x - index * PLANNER_COLLISION_STEP_CM * direction.x, y: startPoint.y - index * PLANNER_COLLISION_STEP_CM * direction.y };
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

function planApproach(staging: Point, heading: number, obstacles: Point[][], approachStart: Point[]): Point[] | null {
  const angle = heading;
  const direction = { x: Math.cos(angle), y: Math.sin(angle) };
  let preStage: Point | null = null;
  for (let distance = 0; distance <= ROBOT_LENGTH + ROBOT_RADIUS * 2; distance += CELL_SIDE / 2) {
    const point = { x: staging.x - distance * direction.x, y: staging.y - distance * direction.y };
    if (robotCircleFree(point, obstacles) && robotLineFree(point, staging, heading, obstacles)) {
      preStage = point;
      break;
    }
  }
  if (!preStage) return null;

  const nearby: Point[] = [];
  const baseColumn = Math.floor(preStage.x / CELL_SIDE);
  const baseRow = Math.floor(preStage.y / CELL_SIDE);
  for (let row = baseRow - 2; row <= baseRow + 2; row++) for (let column = baseColumn - 2; column <= baseColumn + 2; column++) {
    const point = { x: (column + 0.5) * CELL_SIDE, y: (row + 0.5) * CELL_SIDE };
    if (robotCircleLineFree(point, preStage, obstacles)) nearby.push(point);
  }
  nearby.sort((a, b) => distance(a, preStage) - distance(b, preStage));
  for (const endpoint of nearby) {
    const route = thetaStar(approachStart[approachStart.length - 1], endpoint, obstacles);
    if (route) return [...approachStart, ...route.slice(1), preStage, staging];
  }
  return null;
}

function thetaStar(start: Point, goal: Point, obstacles: Point[][]): Point[] | null {
  const columns = Math.ceil(TABLE_LENGTH / CELL_SIDE);
  const rows = Math.ceil(TABLE_WIDTH / CELL_SIDE);
  const indexOf = (point: Point) => Math.floor(point.y / CELL_SIDE) * columns + Math.floor(point.x / CELL_SIDE);
  const startIndex = indexOf(start), goalIndex = indexOf(goal);
  const pointOf = (index: number): Point => index === startIndex ? start : ({ x: (index % columns + 0.5) * CELL_SIDE, y: (Math.floor(index / columns) + 0.5) * CELL_SIDE });
  if (!robotCircleFree(start, obstacles) || !robotCircleFree(goal, obstacles)) return null;
  if (startIndex === goalIndex) return robotCircleLineFree(start, goal, obstacles) ? [start, goal] : null;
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
      while (cursor !== startIndex) { path.push(pointOf(cursor)); cursor = parents[cursor]; }
      path.push(start);
      return path.reverse();
    }
    closed[current] = 1;
    const row = Math.floor(current / columns), column = current % columns;
    for (const dy of offsets) for (const dx of offsets) {
      if (dx === 0 && dy === 0) continue;
      const nextRow = row + dy, nextColumn = column + dx;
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
  return null;
}

function searchHeldMove(candidate: Candidate, goal: Point, obstacles: Point[][], blocked: Uint8Array, limit: number): { poses: Pose[] | null; expansions: number } {
  const start: Pose = { ...candidate.staging, heading: candidate.heading };
  const source = objectCentroid(start, candidate.localCentroid);
  const dx = goal.x - source.x, dy = goal.y - source.y;
  const steps = Math.max(1, Math.ceil(Math.hypot(dx, dy) / PLANNER_POSITION_STEP_CM));
  if (steps > limit) return { poses: null, expansions: limit };
  const poses: Pose[] = [start];
  for (let index = 1; index <= steps; index++) {
    const fraction = index / steps;
    const next = { x: start.x + dx * fraction, y: start.y + dy * fraction, heading: start.heading };
    if (!heldMotionFree(poses[poses.length - 1], next, candidate.localObject, candidate.localCentroid, obstacles, blocked)) {
      return { poses: null, expansions: index };
    }
    poses.push(next);
  }
  return { poses, expansions: steps };
}

function heldMotionFree(from: Pose, to: Pose, localObject: Point[], localCentroid: Point, obstacles: Point[][], blocked: Uint8Array): boolean {
  const angleChange = shortestAngle(to.heading - from.heading);
  const steps = Math.max(1, Math.ceil(Math.max(
    distance(from, to) / PLANNER_COLLISION_STEP_CM,
    Math.abs(angleChange) * 180 / Math.PI / PLANNER_COLLISION_TURN_STEP_DEG,
  )));
  for (let index = 1; index <= steps; index++) {
    const fraction = index / steps;
    const pose = {
      x: from.x + (to.x - from.x) * fraction,
      y: from.y + (to.y - from.y) * fraction,
      heading: from.heading + angleChange * fraction,
    };
    const robot = robotPolygon(pose);
    const object = localObject.map((point) => add({ x: pose.x, y: pose.y }, rotate(point, pose.heading)));
    const center = add({ x: pose.x, y: pose.y }, rotate(localCentroid, pose.heading));
    if (configurationCellBlocked(center, blocked) || !polygonFree(robot, obstacles) || !polygonFree(object, obstacles)) return false;
  }
  return true;
}

function simplifyHeldWaypoints(
  original: RobotWaypoint[], candidate: Candidate, obstacles: Point[][], blocked: Uint8Array,
): { waypoints: RobotWaypoint[]; robot: Point[]; object: Point[] } {
  const fallback = {
    waypoints: original,
    robot: original.map(({ xCm, yCm }) => ({ x: xCm, y: yCm })),
    object: original.map(({ xCm, yCm, headingRad }) =>
      add({ x: xCm, y: yCm }, rotate(candidate.localCentroid, headingRad))),
  };
  if (original.length < 3) return fallback;

  // Keep straight push targets at most 5 cm apart for the robot controller.
  for (const maxSpacing of [MAX_HELD_WAYPOINT_SPACING_CM, 3, 2]) {
    const retained = [0];
    while (retained[retained.length - 1] < original.length - 1) {
      const fromIndex = retained[retained.length - 1];
      let nextIndex = fromIndex + 1;
      for (let index = original.length - 1; index > fromIndex + 1; index--) {
        if (distance(waypointPoint(original[fromIndex]), waypointPoint(original[index])) > maxSpacing) continue;
        if (!isStraightRun(original, fromIndex, index)) continue;
        if (traceHeldTransition(original[fromIndex], original[index], candidate, obstacles, blocked)) {
          nextIndex = index;
          break;
        }
      }
      retained.push(nextIndex);
    }
    if (retained.length === original.length) continue;
    const selected = retained.map((index) => ({ ...original[index] }));
    const traced = traceHeldRoute(selected, candidate, obstacles, blocked);
    if (traced) return { waypoints: traced.waypoints, robot: traced.robot, object: traced.object };
  }
  return fallback;
}

function isStraightRun(waypoints: RobotWaypoint[], fromIndex: number, toIndex: number): boolean {
  const heading = waypoints[fromIndex].headingRad;
  const forward = { x: Math.cos(heading), y: Math.sin(heading) };
  for (let index = fromIndex + 1; index <= toIndex; index++) {
    if (Math.abs(shortestAngle(waypoints[index].headingRad - heading)) > 1e-8) return false;
    const dx = waypoints[index].xCm - waypoints[index - 1].xCm;
    const dy = waypoints[index].yCm - waypoints[index - 1].yCm;
    if (dx * forward.x + dy * forward.y <= 0) return false;
    if (Math.abs(dx * forward.y - dy * forward.x) > 1e-6) return false;
  }
  return true;
}

function traceHeldRoute(
  waypoints: RobotWaypoint[], candidate: Candidate, obstacles: Point[][], blocked: Uint8Array,
): { waypoints: RobotWaypoint[]; robot: Point[]; object: Point[] } | null {
  const robot: Point[] = [], object: Point[] = [];
  if (waypoints.length === 1) {
    if (!sampleHeldPose(waypoints[0], candidate, obstacles, blocked, robot, object)) return null;
  }
  for (let index = 1; index < waypoints.length; index++) {
    const segment = traceHeldTransition(waypoints[index - 1], waypoints[index], candidate, obstacles, blocked);
    if (!segment) return null;
    robot.push(...segment.robot);
    object.push(...segment.object);
  }
  return { waypoints, robot, object };
}

function traceHeldTransition(
  from: RobotWaypoint, to: RobotWaypoint, candidate: Candidate, obstacles: Point[][], blocked: Uint8Array,
): { robot: Point[]; object: Point[] } | null {
  const robot: Point[] = [], object: Point[] = [];
  const start = waypointPoint(from), end = waypointPoint(to), length = distance(start, end);
  const check = (x: number, y: number, headingRad: number, record = true) =>
    sampleHeldPose({ xCm: x, yCm: y, headingRad }, candidate, obstacles, blocked,
      record ? robot : null, record ? object : null);
  const turn = (at: Point, first: number, last: number, record = true) => {
    const delta = shortestAngle(last - first);
    const steps = Math.max(1, Math.ceil(Math.abs(delta) * 180 / Math.PI / PLANNER_COLLISION_TURN_STEP_DEG));
    for (let index = 0; index <= steps; index++) {
      if (!check(at.x, at.y, first + delta * index / steps, record)) return false;
    }
    return true;
  };
  if (length < 1e-8) {
    return turn(start, from.headingRad, to.headingRad) ? { robot, object } : null;
  }
  const bearing = Math.atan2(end.y - start.y, end.x - start.x);
  if (!turn(start, from.headingRad, bearing)) return null;
  const steps = Math.ceil(length / PLANNER_COLLISION_STEP_CM);
  for (let index = 1; index <= steps; index++) {
    const fraction = index / steps;
    if (!check(start.x + (end.x - start.x) * fraction, start.y + (end.y - start.y) * fraction, bearing)) return null;
  }
  // Position tolerance allows the AVR to start its final turn before the
  // exact waypoint. Check those possible turn centers as well as the endpoint.
  for (let shortfall = Math.min(FIRMWARE_ARRIVAL_TOLERANCE_CM, length); shortfall > 0; shortfall -= PLANNER_COLLISION_STEP_CM) {
    const fraction = (length - shortfall) / length;
    if (!turn({ x: start.x + (end.x - start.x) * fraction, y: start.y + (end.y - start.y) * fraction },
      bearing, to.headingRad, false)) return null;
  }
  return turn(end, bearing, to.headingRad) ? { robot, object } : null;
}

function sampleHeldPose(
  pose: RobotWaypoint, candidate: Candidate, obstacles: Point[][], blocked: Uint8Array,
  robotTrace: Point[] | null, objectTrace: Point[] | null,
): boolean {
  const center = { x: pose.xCm, y: pose.yCm };
  const robot = robotPolygon({ ...center, heading: pose.headingRad });
  const object = candidate.localObject.map((point) => add(center, rotate(point, pose.headingRad)));
  const objectCenter = add(center, rotate(candidate.localCentroid, pose.headingRad));
  if (configurationCellBlocked(objectCenter, blocked) ||
      !polygonFree(robot, obstacles) || !polygonFree(object, obstacles)) return false;
  robotTrace?.push(center);
  objectTrace?.push(objectCenter);
  return true;
}

function waypointPoint(point: RobotWaypoint): Point { return { x: point.xCm, y: point.yCm }; }

function robotLineFree(from: Point, to: Point, heading: number, obstacles: Point[][]): boolean {
  const steps = Math.max(1, Math.ceil(distance(from, to) / PLANNER_COLLISION_STEP_CM));
  for (let index = 0; index <= steps; index++) {
    const t = index / steps;
    if (!robotPolygonFree({ x: from.x + (to.x - from.x) * t, y: from.y + (to.y - from.y) * t, heading }, obstacles)) return false;
  }
  return true;
}

function robotPolygonFree(pose: Pose, obstacles: Point[][]): boolean {
  return polygonFree(robotPolygon(pose), obstacles);
}

export function robotFootprint(pose: RobotWaypoint): Point[] {
  return robotPolygon({ x: pose.xCm, y: pose.yCm, heading: pose.headingRad });
}

function robotPolygon(pose: Pose): Point[] {
  const halfLength = ROBOT_LENGTH / 2, halfWidth = ROBOT_WIDTH / 2;
  return [
    { x: -halfLength, y: -halfWidth }, { x: halfLength, y: -halfWidth },
    { x: halfLength, y: halfWidth }, { x: -halfLength, y: halfWidth },
  ].map((point) => add({ x: pose.x, y: pose.y }, rotate(point, pose.heading)));
}

function polygonFree(polygon: Point[], obstacles: Point[][]): boolean {
  return polygon.every((point) => point.x >= -1e-8 && point.y >= -1e-8 && point.x <= TABLE_LENGTH + 1e-8 && point.y <= TABLE_WIDTH + 1e-8) &&
    obstacles.every((obstacle) => !polygonsOverlap(polygon, obstacle));
}

function robotCircleLineFree(from: Point, to: Point, obstacles: Point[][]): boolean {
  const steps = Math.max(1, Math.ceil(distance(from, to) / PLANNER_COLLISION_STEP_CM));
  for (let index = 0; index <= steps; index++) {
    const t = index / steps;
    if (!robotCircleFree({ x: from.x + (to.x - from.x) * t, y: from.y + (to.y - from.y) * t }, obstacles)) return false;
  }
  return true;
}

function robotCircleFree(center: Point, obstacles: Point[][]): boolean {
  if (Math.min(center.x, center.y, TABLE_LENGTH - center.x, TABLE_WIDTH - center.y) < ROBOT_RADIUS) return false;
  return obstacles.every((polygon) => distanceToPolygon(center, polygon) >= ROBOT_RADIUS);
}

function distanceToPolygon(point: Point, polygon: Point[]): number {
  let inside = false;
  let nearest = Infinity;
  for (let index = 0; index < polygon.length; index++) {
    const a = polygon[index], b = polygon[(index + 1) % polygon.length];
    if ((a.y > point.y) !== (b.y > point.y) && point.x < (b.x - a.x) * (point.y - a.y) / (b.y - a.y) + a.x) inside = !inside;
    const dx = b.x - a.x, dy = b.y - a.y;
    const projection = Math.max(0, Math.min(1, ((point.x - a.x) * dx + (point.y - a.y) * dy) / (dx * dx + dy * dy || 1)));
    nearest = Math.min(nearest, Math.hypot(point.x - a.x - projection * dx, point.y - a.y - projection * dy));
  }
  return inside ? 0 : nearest;
}

function configurationCells(objects: DetectedObject[], selectedId: string, clearance: number): Uint8Array {
  const columns = Math.ceil(TABLE_LENGTH / CELL_SIDE);
  const cells = new Uint8Array(columns * Math.ceil(TABLE_WIDTH / CELL_SIDE));
  for (const run of buildConfigurationGrid(objects, selectedId, clearance)) {
    for (let column = run.firstColumn; column <= run.lastColumn; column++) cells[run.row * columns + column] = 1;
  }
  return cells;
}

function configurationCellBlocked(point: Point, cells: Uint8Array): boolean {
  const column = Math.floor(point.x / CELL_SIDE), row = Math.floor(point.y / CELL_SIDE);
  const columns = Math.ceil(TABLE_LENGTH / CELL_SIDE), rows = Math.ceil(TABLE_WIDTH / CELL_SIDE);
  return column < 0 || row < 0 || column >= columns || row >= rows || cells[row * columns + column] === 1;
}

function waypointsForApproach(points: Point[], startHeading: number, retreatLastIndex: number): RobotWaypoint[] {
  if (!points.length) return [];
  const normalizedStartHeading = (startHeading + Math.PI * 2) % (Math.PI * 2);
  const waypoints: RobotWaypoint[] = [{ xCm: points[0].x, yCm: points[0].y, headingRad: normalizedStartHeading }];
  let heading = normalizedStartHeading;
  for (let index = 1; index < points.length; index++) {
    const previous = points[index - 1], current = points[index];
    if (distance(previous, current) < 1e-8) continue;
    if (index <= retreatLastIndex) {
      waypoints.push({ xCm: current.x, yCm: current.y, headingRad: heading });
      continue;
    }
    const nextHeading = (Math.atan2(current.y - previous.y, current.x - previous.x) + Math.PI * 2) % (Math.PI * 2);
    if (Math.abs(shortestAngle(nextHeading - heading)) > 1e-8) {
      waypoints.push({ xCm: previous.x, yCm: previous.y, headingRad: nextHeading });
    }
    waypoints.push({ xCm: current.x, yCm: current.y, headingRad: nextHeading });
    heading = nextHeading;
  }
  return waypoints;
}
function objectCentroid(pose: Pose, local: Point): Point {
  return add({ x: pose.x, y: pose.y }, rotate(local, pose.heading));
}
function shortestAngle(angle: number): number { return Math.atan2(Math.sin(angle), Math.cos(angle)); }
function rotate(point: Point, angle: number): Point { return { x: point.x * Math.cos(angle) - point.y * Math.sin(angle), y: point.x * Math.sin(angle) + point.y * Math.cos(angle) }; }
function add(a: Point, b: Point): Point { return { x: a.x + b.x, y: a.y + b.y }; }
function dot(a: Point, b: Point): number { return a.x * b.x + a.y * b.y; }
function distance(a: Point, b: Point): number { return Math.hypot(a.x - b.x, a.y - b.y); }
function toCm(points: Point[]): Point[] { return points.map(toCmPoint); }
function toCmPoint(point: Point): Point { return { x: point.x * TABLE_LENGTH, y: point.y * TABLE_WIDTH }; }

class MinQueue {
  private items: { value: number; priority: number }[] = [];
  get size() { return this.items.length; }
  push(value: number, priority: number) { this.items.push({ value, priority }); this.rise(this.items.length - 1); }
  pop(): number | undefined {
    if (!this.items.length) return undefined;
    const first = this.items[0].value;
    const last = this.items.pop()!;
    if (this.items.length) { this.items[0] = last; this.sink(0); }
    return first;
  }
  private rise(index: number) {
    while (index > 0) {
      const parent = Math.floor((index - 1) / 2);
      if (this.items[parent].priority <= this.items[index].priority) break;
      [this.items[parent], this.items[index]] = [this.items[index], this.items[parent]];
      index = parent;
    }
  }
  private sink(index: number) {
    while (true) {
      let child = index * 2 + 1;
      if (child >= this.items.length) break;
      if (child + 1 < this.items.length && this.items[child + 1].priority < this.items[child].priority) child++;
      if (this.items[index].priority <= this.items[child].priority) break;
      [this.items[index], this.items[child]] = [this.items[child], this.items[index]];
      index = child;
    }
  }
}


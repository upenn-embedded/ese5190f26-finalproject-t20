import {
  CELL_SIDE, PLANNER_COLLISION_STEP_CM, PLANNER_COLLISION_TURN_STEP_DEG,
  PLANNER_GOAL_TOLERANCE_CM, PLANNER_MAX_EXPANSIONS, PLANNER_POSITION_STEP_CM,
  PLANNER_TURN_STEP_DEG, ROBOT_LENGTH, ROBOT_START_TOP_LEFT_X_CM,
  ROBOT_START_TOP_LEFT_Y_CM, ROBOT_WIDTH, TABLE_LENGTH, TABLE_WIDTH,
} from './constants';
import { buildConfigurationGrid, configurationClearance } from './configurationGrid';
import { polygonsOverlap } from './geometry';
import { DetectedObject, ObjectPosition, Point } from './types';

type Pose = { x: number; y: number; heading: number };
type SearchNode = Pose & { cost: number; parent: number | null };
type Candidate = { heading: number; staging: Point; approach: Point[]; retreatLastIndex: number; localObject: Point[]; localCentroid: Point };
export type RobotWaypoint = { xCm: number; yCm: number; headingRad: number };
export type PlannedRoute = { status: 'found'; approach: Point[]; robot: Point[]; object: Point[]; waypoints: RobotWaypoint[]; captureWaypointIndex: number } |
  { status: 'no-path' | 'search-limit'; approach: Point[]; robot: Point[]; object: Point[] };

const HEADING_COUNT = Math.round(360 / PLANNER_TURN_STEP_DEG);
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
  if (!selected || !destination || !Number.isInteger(HEADING_COUNT)) return empty;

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

  const candidates: Candidate[] = [];
  for (let heading = 0; heading < HEADING_COUNT; heading++) {
    const angle = headingAngle(heading);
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
    const stagingPose = { ...staging, heading };
    if (!robotPolygonFree(stagingPose, allPolygons)) continue;
    const approach = planApproach(staging, heading, allPolygons, approachStart);
    if (!approach) continue;
    const localObject = sourcePolygon.map((point) => rotate({ x: point.x - staging.x, y: point.y - staging.y }, -angle));
    const localCentroid = rotate({ x: sourceCentroid.x - staging.x, y: sourceCentroid.y - staging.y }, -angle);
    candidates.push({ heading, staging, approach, retreatLastIndex: approachStart.length - 1, localObject, localCentroid });
  }
  const goalDirection = { x: goal.x - sourceCentroid.x, y: goal.y - sourceCentroid.y };
  const goalDistance = Math.hypot(goalDirection.x, goalDirection.y);
  const candidateScore = (candidate: Candidate) => {
    const heading = headingAngle(candidate.heading);
    const alignment = goalDistance > 0 ? (goalDirection.x * Math.cos(heading) + goalDirection.y * Math.sin(heading)) / goalDistance : 1;
    return pathLength(candidate.approach) + goalDistance * (1 - alignment);
  };
  candidates.sort((a, b) => candidateScore(a) - candidateScore(b));

  let remaining = PLANNER_MAX_EXPANSIONS;
  for (const candidate of candidates) {
    const result = searchHeldMove(candidate, goal, otherPolygons, blocked, remaining);
    remaining -= result.expansions;
    if (result.poses) {
      const approachWaypoints = waypointsForApproach(candidate.approach, robotStart.headingRad, candidate.retreatLastIndex);
      const heldWaypoints = result.poses.map((pose) => ({ xCm: pose.x, yCm: pose.y, headingRad: headingAngle(pose.heading) }));
      return {
        status: 'found',
        approach: candidate.approach,
        robot: result.poses.map(({ x, y }) => ({ x, y })),
        object: result.poses.map((pose) => objectCentroid(pose, candidate.localCentroid)),
        waypoints: [...approachWaypoints, ...heldWaypoints.slice(1)],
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
  const angle = headingAngle(heading);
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
  const start: SearchNode = { ...candidate.staging, heading: candidate.heading, cost: 0, parent: null };
  const nodes: SearchNode[] = [start];
  const bestCosts = new Map<string, number>([[poseKey(start), 0]]);
  const queue = new MinQueue();
  queue.push(0, distance(objectCentroid(start, candidate.localCentroid), goal));
  let expansions = 0;
  while (queue.size && expansions < limit) {
    const index = queue.pop()!;
    const current = nodes[index];
    if (current.cost > (bestCosts.get(poseKey(current)) ?? Infinity)) continue;
    const heuristic = distance(objectCentroid(current, candidate.localCentroid), goal);
    if (heuristic <= PLANNER_GOAL_TOLERANCE_CM) {
      const poses: Pose[] = [];
      let cursor: number | null = index;
      while (cursor !== null) {
        const node: SearchNode = nodes[cursor];
        poses.push({ x: node.x, y: node.y, heading: node.heading });
        cursor = node.parent;
      }
      return { poses: poses.reverse(), expansions };
    }
    expansions++;
    const angle = headingAngle(current.heading);
    const direction = { x: Math.cos(angle), y: Math.sin(angle) };
    const moves: Pose[] = [
      { x: current.x + direction.x * PLANNER_POSITION_STEP_CM, y: current.y + direction.y * PLANNER_POSITION_STEP_CM, heading: current.heading },
      { x: current.x, y: current.y, heading: (current.heading + 1) % HEADING_COUNT },
      { x: current.x, y: current.y, heading: (current.heading + HEADING_COUNT - 1) % HEADING_COUNT },
    ];
    for (const next of moves) {
      if (!heldMotionFree(current, next, candidate.localObject, candidate.localCentroid, obstacles, blocked)) continue;
      const key = poseKey(next);
      const turnDistance = distance(candidate.localCentroid, { x: 0, y: 0 }) * Math.PI * PLANNER_TURN_STEP_DEG / 180;
      const moveCost = current.heading === next.heading ? PLANNER_POSITION_STEP_CM : Math.max(PLANNER_POSITION_STEP_CM, turnDistance);
      const cost = current.cost + moveCost;
      if (cost >= (bestCosts.get(key) ?? Infinity)) continue;
      bestCosts.set(key, cost);
      nodes.push({ ...next, cost, parent: index });
      queue.push(nodes.length - 1, cost + distance(objectCentroid(next, candidate.localCentroid), goal));
    }
  }
  return { poses: null, expansions };
}

function heldMotionFree(from: Pose, to: Pose, localObject: Point[], localCentroid: Point, obstacles: Point[][], blocked: Uint8Array): boolean {
  const angleChange = shortestAngle(headingAngle(to.heading) - headingAngle(from.heading));
  const steps = Math.max(1, Math.ceil(Math.max(
    distance(from, to) / PLANNER_COLLISION_STEP_CM,
    Math.abs(angleChange) * 180 / Math.PI / PLANNER_COLLISION_TURN_STEP_DEG,
  )));
  for (let index = 1; index <= steps; index++) {
    const fraction = index / steps;
    const pose = {
      x: from.x + (to.x - from.x) * fraction,
      y: from.y + (to.y - from.y) * fraction,
      heading: headingAngle(from.heading) + angleChange * fraction,
    };
    const robot = robotPolygon(pose);
    const object = localObject.map((point) => add({ x: pose.x, y: pose.y }, rotate(point, pose.heading)));
    const center = add({ x: pose.x, y: pose.y }, rotate(localCentroid, pose.heading));
    if (configurationCellBlocked(center, blocked) || !polygonFree(robot, obstacles) || !polygonFree(object, obstacles)) return false;
  }
  return true;
}

function robotLineFree(from: Point, to: Point, heading: number, obstacles: Point[][]): boolean {
  const steps = Math.max(1, Math.ceil(distance(from, to) / PLANNER_COLLISION_STEP_CM));
  for (let index = 0; index <= steps; index++) {
    const t = index / steps;
    if (!robotPolygonFree({ x: from.x + (to.x - from.x) * t, y: from.y + (to.y - from.y) * t, heading }, obstacles)) return false;
  }
  return true;
}

function robotPolygonFree(pose: Pose, obstacles: Point[][]): boolean {
  return polygonFree(robotPolygon({ ...pose, heading: headingAngle(pose.heading) }), obstacles);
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

function poseKey(pose: Pose): string {
  return `${Math.round(pose.x / PLANNER_POSITION_STEP_CM)},${Math.round(pose.y / PLANNER_POSITION_STEP_CM)},${pose.heading}`;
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
  return add({ x: pose.x, y: pose.y }, rotate(local, headingAngle(pose.heading)));
}
function headingAngle(index: number): number { return index * PLANNER_TURN_STEP_DEG * Math.PI / 180; }
function shortestAngle(angle: number): number { return Math.atan2(Math.sin(angle), Math.cos(angle)); }
function rotate(point: Point, angle: number): Point { return { x: point.x * Math.cos(angle) - point.y * Math.sin(angle), y: point.x * Math.sin(angle) + point.y * Math.cos(angle) }; }
function add(a: Point, b: Point): Point { return { x: a.x + b.x, y: a.y + b.y }; }
function dot(a: Point, b: Point): number { return a.x * b.x + a.y * b.y; }
function distance(a: Point, b: Point): number { return Math.hypot(a.x - b.x, a.y - b.y); }
function toCm(points: Point[]): Point[] { return points.map(toCmPoint); }
function toCmPoint(point: Point): Point { return { x: point.x * TABLE_LENGTH, y: point.y * TABLE_WIDTH }; }
function pathLength(points: Point[]): number { return points.reduce((sum, point, index) => index ? sum + distance(point, points[index - 1]) : sum, 0); }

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


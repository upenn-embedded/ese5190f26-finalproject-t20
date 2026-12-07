// DeskDozer planner, bundled for the browser from the real app sources in app/src
// (pathPlanning, robotUpload, configurationGrid, previewTimeline, geometry, constants, planningBoard, objectMeasurements).
// Generated file. Do not edit by hand. Regenerate from the repo root with
//   npx esbuild@0.28.2 docs/tools/planner-entry.ts --bundle --format=esm --target=es2020 --outfile=docs/js/vendor/planner.js --banner:js="$(cat docs/tools/planner-banner.txt)"
// Units are cm and radians in the table frame. x runs along the 120 cm table length, y along the 100 cm width.
var __defProp = Object.defineProperty;
var __defNormalProp = (obj, key, value) => key in obj ? __defProp(obj, key, { enumerable: true, configurable: true, writable: true, value }) : obj[key] = value;
var __publicField = (obj, key, value) => __defNormalProp(obj, typeof key !== "symbol" ? key + "" : key, value);

// app/src/constants.ts
var TABLE_LENGTH = 120;
var TABLE_WIDTH = 100;
var ROBOT_LENGTH = 20;
var ROBOT_WIDTH = 24;
var ROBOT_START_TOP_LEFT_X_CM = 20;
var ROBOT_START_TOP_LEFT_Y_CM = 20;
var CELL_SIDE = 1;
var PLANNER_POSITION_STEP_CM = 1;
var PLANNER_TURN_STEP_DEG = 15;
var PLANNER_GOAL_TOLERANCE_CM = 1;
var PLANNER_COLLISION_STEP_CM = 0.25;
var PLANNER_COLLISION_TURN_STEP_DEG = 3;
var PLANNER_MAX_EXPANSIONS = 6e4;
var SAFE_OFFSET = 0;

// app/src/geometry.ts
function fitImage(imageWidth, imageHeight, boxWidth, boxHeight) {
  const scale = Math.min(boxWidth / imageWidth, boxHeight / imageHeight);
  const width = imageWidth * scale;
  const height = imageHeight * scale;
  return { x: (boxWidth - width) / 2, y: (boxHeight - height) / 2, width, height };
}
function boundaryCorners(boundary, aspect = 1) {
  const c = Math.cos(boundary.rotation), s = Math.sin(boundary.rotation), hw = boundary.width / 2, hh = boundary.height * aspect / 2;
  return [
    { x: -hw, y: -hh },
    { x: hw, y: -hh },
    { x: hw, y: hh },
    { x: -hw, y: hh }
  ].map((p) => ({
    x: boundary.cx + p.x * c - p.y * s,
    y: (boundary.cy * aspect + p.x * s + p.y * c) / aspect
  }));
}
function pointInBoundary(point, boundary, margin = 0, aspect = 1) {
  const c = Math.cos(-boundary.rotation), s = Math.sin(-boundary.rotation), dx = point.x - boundary.cx, dy = (point.y - boundary.cy) * aspect;
  const x = dx * c - dy * s, y = dx * s + dy * c;
  return Math.abs(x) <= boundary.width / 2 - margin && Math.abs(y) <= boundary.height * aspect / 2 - margin;
}
function convexHull(points) {
  if (points.length <= 3) return points;
  const sorted = [...points].sort((a, b) => a.x - b.x || a.y - b.y);
  const cross = (o, a, b) => (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
  const lower = [];
  for (const point of sorted) {
    while (lower.length >= 2 && cross(lower[lower.length - 2], lower[lower.length - 1], point) <= 0) lower.pop();
    lower.push(point);
  }
  const upper = [];
  for (let i = sorted.length - 1; i >= 0; i--) {
    const point = sorted[i];
    while (upper.length >= 2 && cross(upper[upper.length - 2], upper[upper.length - 1], point) <= 0) upper.pop();
    upper.push(point);
  }
  lower.pop();
  upper.pop();
  return lower.concat(upper);
}
function polygonCentroid(points) {
  let crossSum = 0, xSum = 0, ySum = 0;
  for (let index = 0; index < points.length; index++) {
    const point = points[index], next = points[(index + 1) % points.length];
    const cross = point.x * next.y - next.x * point.y;
    crossSum += cross;
    xSum += (point.x + next.x) * cross;
    ySum += (point.y + next.y) * cross;
  }
  if (Math.abs(crossSum) < Number.EPSILON) {
    return points.reduce((sum, point) => ({ x: sum.x + point.x / points.length, y: sum.y + point.y / points.length }), {
      x: 0,
      y: 0
    });
  }
  return { x: xSum / (3 * crossSum), y: ySum / (3 * crossSum) };
}
function polygonBounds(points) {
  return points.reduce(
    (bounds, point) => ({
      minX: Math.min(bounds.minX, point.x),
      minY: Math.min(bounds.minY, point.y),
      maxX: Math.max(bounds.maxX, point.x),
      maxY: Math.max(bounds.maxY, point.y)
    }),
    { minX: Infinity, minY: Infinity, maxX: -Infinity, maxY: -Infinity }
  );
}
function polygonsOverlap(a, b, epsilon = 5e-4) {
  for (const polygon of [a, b])
    for (let i = 0; i < polygon.length; i++) {
      const p1 = polygon[i], p2 = polygon[(i + 1) % polygon.length], nx = -(p2.y - p1.y), ny = p2.x - p1.x;
      let aMin = Infinity, aMax = -Infinity, bMin = Infinity, bMax = -Infinity;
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
var clamp = (value, min, max) => Math.max(min, Math.min(max, value));
function wrapAngle(angle) {
  return Math.atan2(Math.sin(angle), Math.cos(angle));
}
function rotate(point, angle) {
  return {
    x: point.x * Math.cos(angle) - point.y * Math.sin(angle),
    y: point.x * Math.sin(angle) + point.y * Math.cos(angle)
  };
}
function add(a, b) {
  return { x: a.x + b.x, y: a.y + b.y };
}
function dot(a, b) {
  return a.x * b.x + a.y * b.y;
}
function distance(a, b) {
  return Math.hypot(a.x - b.x, a.y - b.y);
}

// app/src/planning/configurationGrid.ts
function configurationClearance(selectedObjectSpanCm) {
  return Math.max(Math.hypot(ROBOT_LENGTH, ROBOT_WIDTH), selectedObjectSpanCm) / 2;
}
function boundaryCellBlocked(column, row, clearanceCm) {
  const x = Math.min((column + 0.5) * CELL_SIDE, TABLE_LENGTH);
  const y = Math.min((row + 0.5) * CELL_SIDE, TABLE_WIDTH);
  return Math.min(x, TABLE_LENGTH - x, y, TABLE_WIDTH - y) <= clearanceCm;
}
function configurationBoundaryBlocked(centerCm, clearanceCm) {
  const column = Math.floor(centerCm.x / CELL_SIDE);
  const row = Math.floor(centerCm.y / CELL_SIDE);
  if (column < 0 || row < 0 || column >= Math.ceil(TABLE_LENGTH / CELL_SIDE) || row >= Math.ceil(TABLE_WIDTH / CELL_SIDE))
    return true;
  return boundaryCellBlocked(column, row, clearanceCm);
}
function buildConfigurationGrid(objects, selectedObjectId, clearanceCm) {
  const columns = Math.ceil(TABLE_LENGTH / CELL_SIDE);
  const rows = Math.ceil(TABLE_WIDTH / CELL_SIDE);
  const obstacles = objects.filter((object) => object.id !== selectedObjectId).map((object) => object.polygon.map((point) => ({ x: point.x * TABLE_LENGTH, y: point.y * TABLE_WIDTH })));
  const runs = [];
  for (let row = 0; row < rows; row++) {
    const y = Math.min((row + 0.5) * CELL_SIDE, TABLE_WIDTH);
    let firstColumn = -1;
    for (let column = 0; column <= columns; column++) {
      const x = Math.min((column + 0.5) * CELL_SIDE, TABLE_LENGTH);
      const blocked = column < columns && (boundaryCellBlocked(column, row, clearanceCm) || obstacles.some((polygon) => distanceToPolygon({ x, y }, polygon) <= clearanceCm));
      if (blocked && firstColumn < 0) firstColumn = column;
      if (!blocked && firstColumn >= 0) {
        runs.push({ row, firstColumn, lastColumn: column - 1 });
        firstColumn = -1;
      }
    }
  }
  return runs;
}
function distanceToPolygon(point, polygon) {
  if (polygon.length < 2) return Infinity;
  let inside = false;
  let nearest = Infinity;
  for (let index = 0; index < polygon.length; index++) {
    const start = polygon[index];
    const end = polygon[(index + 1) % polygon.length];
    if (start.y > point.y !== end.y > point.y && point.x < (end.x - start.x) * (point.y - start.y) / (end.y - start.y) + start.x)
      inside = !inside;
    const dx = end.x - start.x;
    const dy = end.y - start.y;
    const fraction = Math.max(
      0,
      Math.min(1, ((point.x - start.x) * dx + (point.y - start.y) * dy) / (dx * dx + dy * dy || 1))
    );
    nearest = Math.min(nearest, Math.hypot(point.x - start.x - fraction * dx, point.y - start.y - fraction * dy));
  }
  return inside ? 0 : nearest;
}

// app/src/planning/minQueue.ts
var MinQueue = class {
  constructor() {
    __publicField(this, "items", []);
  }
  get size() {
    return this.items.length;
  }
  push(value, priority) {
    this.items.push({ value, priority });
    this.rise(this.items.length - 1);
  }
  pop() {
    if (!this.items.length) return void 0;
    const first = this.items[0].value;
    const last = this.items.pop();
    if (this.items.length) {
      this.items[0] = last;
      this.sink(0);
    }
    return first;
  }
  rise(index) {
    while (index > 0) {
      const parent = Math.floor((index - 1) / 2);
      if (this.items[parent].priority <= this.items[index].priority) break;
      [this.items[parent], this.items[index]] = [this.items[index], this.items[parent]];
      index = parent;
    }
  }
  sink(index) {
    while (true) {
      let child = index * 2 + 1;
      if (child >= this.items.length) break;
      if (child + 1 < this.items.length && this.items[child + 1].priority < this.items[child].priority) child++;
      if (this.items[index].priority <= this.items[child].priority) break;
      [this.items[index], this.items[child]] = [this.items[child], this.items[index]];
      index = child;
    }
  }
};

// app/src/planning/robotGeometry.ts
var ROBOT_RADIUS = Math.hypot(ROBOT_LENGTH, ROBOT_WIDTH) / 2;
function waypointPoint(point) {
  return { x: point.xCm, y: point.yCm };
}
function robotLineFree(from, to, heading, obstacles) {
  const steps = Math.max(1, Math.ceil(distance(from, to) / PLANNER_COLLISION_STEP_CM));
  for (let index = 0; index <= steps; index++) {
    const t = index / steps;
    if (!robotPolygonFree({ x: from.x + (to.x - from.x) * t, y: from.y + (to.y - from.y) * t, heading }, obstacles))
      return false;
  }
  return true;
}
function robotPolygonFree(pose, obstacles) {
  return polygonFree(robotPolygon(pose), obstacles);
}
function robotFootprint(pose) {
  return robotPolygon({ x: pose.xCm, y: pose.yCm, heading: pose.headingRad });
}
function robotPolygon(pose) {
  const halfLength = ROBOT_LENGTH / 2, halfWidth = ROBOT_WIDTH / 2;
  return [
    { x: -halfLength, y: -halfWidth },
    { x: halfLength, y: -halfWidth },
    { x: halfLength, y: halfWidth },
    { x: -halfLength, y: halfWidth }
  ].map((point) => add({ x: pose.x, y: pose.y }, rotate(point, pose.heading)));
}
function polygonFree(polygon, obstacles) {
  return polygon.every(
    (point) => point.x >= -1e-8 && point.y >= -1e-8 && point.x <= TABLE_LENGTH + 1e-8 && point.y <= TABLE_WIDTH + 1e-8
  ) && obstacles.every((obstacle) => !polygonsOverlap(polygon, obstacle));
}
function robotCircleLineFree(from, to, obstacles) {
  const steps = Math.max(1, Math.ceil(distance(from, to) / PLANNER_COLLISION_STEP_CM));
  for (let index = 0; index <= steps; index++) {
    const t = index / steps;
    if (!robotCircleFree({ x: from.x + (to.x - from.x) * t, y: from.y + (to.y - from.y) * t }, obstacles)) return false;
  }
  return true;
}
function robotCircleFree(center, obstacles) {
  if (Math.min(center.x, center.y, TABLE_LENGTH - center.x, TABLE_WIDTH - center.y) < ROBOT_RADIUS) return false;
  return obstacles.every((polygon) => distanceToPolygon2(center, polygon) >= ROBOT_RADIUS);
}
function distanceToPolygon2(point, polygon) {
  let inside = false;
  let nearest = Infinity;
  for (let index = 0; index < polygon.length; index++) {
    const a = polygon[index], b = polygon[(index + 1) % polygon.length];
    if (a.y > point.y !== b.y > point.y && point.x < (b.x - a.x) * (point.y - a.y) / (b.y - a.y) + a.x)
      inside = !inside;
    const dx = b.x - a.x, dy = b.y - a.y;
    const projection = Math.max(
      0,
      Math.min(1, ((point.x - a.x) * dx + (point.y - a.y) * dy) / (dx * dx + dy * dy || 1))
    );
    nearest = Math.min(nearest, Math.hypot(point.x - a.x - projection * dx, point.y - a.y - projection * dy));
  }
  return inside ? 0 : nearest;
}
function configurationCells(objects, selectedId, clearance) {
  const columns = Math.ceil(TABLE_LENGTH / CELL_SIDE);
  const cells = new Uint8Array(columns * Math.ceil(TABLE_WIDTH / CELL_SIDE));
  for (const run of buildConfigurationGrid(objects, selectedId, clearance)) {
    for (let column = run.firstColumn; column <= run.lastColumn; column++) cells[run.row * columns + column] = 1;
  }
  return cells;
}
function configurationCellBlocked(point, cells) {
  const column = Math.floor(point.x / CELL_SIDE), row = Math.floor(point.y / CELL_SIDE);
  const columns = Math.ceil(TABLE_LENGTH / CELL_SIDE), rows = Math.ceil(TABLE_WIDTH / CELL_SIDE);
  return column < 0 || row < 0 || column >= columns || row >= rows || cells[row * columns + column] === 1;
}
function objectCentroid(pose, local) {
  return add({ x: pose.x, y: pose.y }, rotate(local, pose.heading));
}
function toCm(points) {
  return points.map(toCmPoint);
}
function toCmPoint(point) {
  return { x: point.x * TABLE_LENGTH, y: point.y * TABLE_WIDTH };
}

// app/src/planning/approachPath.ts
function prepareApproachStart(start, obstacles, releasedPolygon) {
  const direction = { x: Math.cos(start.headingRad), y: Math.sin(start.headingRad) };
  const otherObstacles = releasedPolygon ? obstacles.filter((polygon) => polygon !== releasedPolygon) : obstacles;
  const startPoint = { x: start.xCm, y: start.yCm };
  let releasedClear = false;
  let previousDistance = releasedPolygon ? distanceToPolygon2(startPoint, releasedPolygon) : Infinity;
  const maxSteps = Math.ceil(Math.max(TABLE_LENGTH, TABLE_WIDTH) / PLANNER_COLLISION_STEP_CM);
  for (let index = 0; index <= maxSteps; index++) {
    const point = {
      x: startPoint.x - index * PLANNER_COLLISION_STEP_CM * direction.x,
      y: startPoint.y - index * PLANNER_COLLISION_STEP_CM * direction.y
    };
    const robot = robotPolygon({ ...point, heading: start.headingRad });
    if (!polygonFree(robot, otherObstacles)) return null;
    if (releasedPolygon) {
      const currentDistance = distanceToPolygon2(point, releasedPolygon);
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
function planApproach(staging, heading, obstacles, approachStart) {
  const angle = heading;
  const direction = { x: Math.cos(angle), y: Math.sin(angle) };
  let preStage = null;
  for (let backoffCm = 0; backoffCm <= ROBOT_LENGTH + ROBOT_RADIUS * 2; backoffCm += CELL_SIDE / 2) {
    const point = { x: staging.x - backoffCm * direction.x, y: staging.y - backoffCm * direction.y };
    if (robotCircleFree(point, obstacles) && robotLineFree(point, staging, heading, obstacles)) {
      preStage = point;
      break;
    }
  }
  if (!preStage) return null;
  const nearby = [];
  const baseColumn = Math.floor(preStage.x / CELL_SIDE);
  const baseRow = Math.floor(preStage.y / CELL_SIDE);
  for (let row = baseRow - 2; row <= baseRow + 2; row++)
    for (let column = baseColumn - 2; column <= baseColumn + 2; column++) {
      const point = { x: (column + 0.5) * CELL_SIDE, y: (row + 0.5) * CELL_SIDE };
      if (robotCircleLineFree(point, preStage, obstacles)) nearby.push(point);
    }
  nearby.sort((a, b) => distance(a, preStage) - distance(b, preStage));
  let reachable = null;
  for (const endpoint of nearby) {
    if (reachable && !reachable[cellIndex(endpoint)]) continue;
    const search = thetaStar(approachStart[approachStart.length - 1], endpoint, obstacles);
    if (search.path) return [...approachStart, ...search.path.slice(1), preStage, staging];
    if (search.exhausted) reachable = search.closed;
  }
  return null;
}
var GRID_COLUMNS = Math.ceil(TABLE_LENGTH / CELL_SIDE);
function cellIndex(point) {
  return Math.floor(point.y / CELL_SIDE) * GRID_COLUMNS + Math.floor(point.x / CELL_SIDE);
}
function thetaStar(start, goal, obstacles) {
  const columns = GRID_COLUMNS;
  const rows = Math.ceil(TABLE_WIDTH / CELL_SIDE);
  const indexOf = cellIndex;
  const startIndex = indexOf(start), goalIndex = indexOf(goal);
  const pointOf = (index) => index === startIndex ? start : { x: (index % columns + 0.5) * CELL_SIDE, y: (Math.floor(index / columns) + 0.5) * CELL_SIDE };
  const notFound = { path: null, exhausted: false, closed: null };
  if (!robotCircleFree(start, obstacles) || !robotCircleFree(goal, obstacles)) return notFound;
  if (startIndex === goalIndex)
    return robotCircleLineFree(start, goal, obstacles) ? { path: [start, goal], exhausted: false, closed: null } : notFound;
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
    const current = queue.pop();
    if (closed[current]) continue;
    if (current === goalIndex) {
      const path = [];
      let cursor = current;
      while (cursor !== startIndex) {
        path.push(pointOf(cursor));
        cursor = parents[cursor];
      }
      path.push(start);
      return { path: path.reverse(), exhausted: false, closed: null };
    }
    closed[current] = 1;
    const row = Math.floor(current / columns), column = current % columns;
    for (const dy of offsets)
      for (const dx of offsets) {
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
  return { path: null, exhausted: true, closed };
}
function waypointsForApproach(points, startHeading, retreatLastIndex) {
  if (!points.length) return [];
  const normalizedStartHeading = (startHeading + Math.PI * 2) % (Math.PI * 2);
  const waypoints = [{ xCm: points[0].x, yCm: points[0].y, headingRad: normalizedStartHeading }];
  let heading = normalizedStartHeading;
  for (let index = 1; index < points.length; index++) {
    const previous = points[index - 1], current = points[index];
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

// app/src/planning/heldPush.ts
var MAX_HELD_WAYPOINT_SPACING_CM = 5;
var FIRMWARE_ARRIVAL_TOLERANCE_CM = 0.5;
function searchHeldMove(candidate, goal, obstacles, blocked, limit) {
  const start = { ...candidate.staging, heading: candidate.heading };
  const source = objectCentroid(start, candidate.localCentroid);
  const dx = goal.x - source.x, dy = goal.y - source.y;
  const steps = Math.max(1, Math.ceil(Math.hypot(dx, dy) / PLANNER_POSITION_STEP_CM));
  if (steps > limit) return { poses: null, expansions: limit };
  const poses = [start];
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
function heldMotionFree(from, to, localObject, localCentroid, obstacles, blocked) {
  const angleChange = wrapAngle(to.heading - from.heading);
  const steps = Math.max(
    1,
    Math.ceil(
      Math.max(
        distance(from, to) / PLANNER_COLLISION_STEP_CM,
        Math.abs(angleChange) * 180 / Math.PI / PLANNER_COLLISION_TURN_STEP_DEG
      )
    )
  );
  for (let index = 1; index <= steps; index++) {
    const fraction = index / steps;
    const pose = {
      x: from.x + (to.x - from.x) * fraction,
      y: from.y + (to.y - from.y) * fraction,
      heading: from.heading + angleChange * fraction
    };
    const robot = robotPolygon(pose);
    const object = localObject.map((point) => add({ x: pose.x, y: pose.y }, rotate(point, pose.heading)));
    const center = add({ x: pose.x, y: pose.y }, rotate(localCentroid, pose.heading));
    if (configurationCellBlocked(center, blocked) || !polygonFree(robot, obstacles) || !polygonFree(object, obstacles))
      return false;
  }
  return true;
}
function simplifyHeldWaypoints(original, candidate, obstacles, blocked) {
  const fallback = {
    waypoints: original,
    robot: original.map(({ xCm, yCm }) => ({ x: xCm, y: yCm })),
    object: original.map(
      ({ xCm, yCm, headingRad }) => add({ x: xCm, y: yCm }, rotate(candidate.localCentroid, headingRad))
    )
  };
  if (original.length < 3) return fallback;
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
function isStraightRun(waypoints, fromIndex, toIndex) {
  const heading = waypoints[fromIndex].headingRad;
  const forward = { x: Math.cos(heading), y: Math.sin(heading) };
  for (let index = fromIndex + 1; index <= toIndex; index++) {
    if (Math.abs(wrapAngle(waypoints[index].headingRad - heading)) > 1e-8) return false;
    const dx = waypoints[index].xCm - waypoints[index - 1].xCm;
    const dy = waypoints[index].yCm - waypoints[index - 1].yCm;
    if (dx * forward.x + dy * forward.y <= 0) return false;
    if (Math.abs(dx * forward.y - dy * forward.x) > 1e-6) return false;
  }
  return true;
}
function traceHeldRoute(waypoints, candidate, obstacles, blocked) {
  const robot = [], object = [];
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
function traceHeldTransition(from, to, candidate, obstacles, blocked) {
  const robot = [], object = [];
  const start = waypointPoint(from), end = waypointPoint(to), length = distance(start, end);
  const check = (x, y, headingRad, record = true) => sampleHeldPose(
    { xCm: x, yCm: y, headingRad },
    candidate,
    obstacles,
    blocked,
    record ? robot : null,
    record ? object : null
  );
  const turn = (at, first, last, record = true) => {
    const delta = wrapAngle(last - first);
    const steps2 = Math.max(1, Math.ceil(Math.abs(delta) * 180 / Math.PI / PLANNER_COLLISION_TURN_STEP_DEG));
    for (let index = 0; index <= steps2; index++) {
      if (!check(at.x, at.y, first + delta * index / steps2, record)) return false;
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
  for (let shortfall = Math.min(FIRMWARE_ARRIVAL_TOLERANCE_CM, length); shortfall > 0; shortfall -= PLANNER_COLLISION_STEP_CM) {
    const fraction = (length - shortfall) / length;
    if (!turn(
      { x: start.x + (end.x - start.x) * fraction, y: start.y + (end.y - start.y) * fraction },
      bearing,
      to.headingRad,
      false
    ))
      return null;
  }
  return turn(end, bearing, to.headingRad) ? { robot, object } : null;
}
function sampleHeldPose(pose, candidate, obstacles, blocked, robotTrace, objectTrace) {
  const center = { x: pose.xCm, y: pose.yCm };
  const robot = robotPolygon({ ...center, heading: pose.headingRad });
  const object = candidate.localObject.map((point) => add(center, rotate(point, pose.headingRad)));
  const objectCenter = add(center, rotate(candidate.localCentroid, pose.headingRad));
  if (configurationCellBlocked(objectCenter, blocked) || !polygonFree(robot, obstacles) || !polygonFree(object, obstacles))
    return false;
  robotTrace?.push(center);
  objectTrace?.push(objectCenter);
  return true;
}

// app/src/planning/pathPlanning.ts
var START = {
  x: ROBOT_START_TOP_LEFT_X_CM + ROBOT_LENGTH / 2,
  y: ROBOT_START_TOP_LEFT_Y_CM + ROBOT_WIDTH / 2
};
var INITIAL_ROBOT_POSE = { xCm: START.x, yCm: START.y, headingRad: 0 };
function planObjectMove(objects, selectedId, positions, robotStart = INITIAL_ROBOT_POSE, releasedObjectId) {
  const selected = objects.find((object) => object.id === selectedId);
  const destination = positions.find((position) => position.id === selectedId);
  const empty = { status: "no-path", approach: [], robot: [], object: [] };
  if (!selected || !destination) return empty;
  const sourcePolygon = toCm(selected.polygon);
  const sourceCentroid = toCmPoint(selected.centroid);
  const goal = {
    x: sourceCentroid.x + destination.dx * TABLE_LENGTH,
    y: sourceCentroid.y + destination.dy * TABLE_WIDTH
  };
  const selectedSpan = sourcePolygon.reduce(
    (longest, first) => Math.max(longest, ...sourcePolygon.map((second) => distance(first, second))),
    0
  );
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
  const candidates = [];
  for (const angle of [Math.atan2(goalDirection.y, goalDirection.x)]) {
    const direction = { x: Math.cos(angle), y: Math.sin(angle) };
    const rear = Math.min(...sourcePolygon.map((point) => dot(point, direction)));
    const rearOffsets = sourcePolygon.filter((point) => dot(point, direction) <= rear + 1e-6).map((point) => -(point.x - sourceCentroid.x) * direction.y + (point.y - sourceCentroid.y) * direction.x);
    if (Math.min(...rearOffsets) > ROBOT_WIDTH / 2 || Math.max(...rearOffsets) < -ROBOT_WIDTH / 2) continue;
    const centerProjection = dot(sourceCentroid, direction);
    const staging = {
      x: sourceCentroid.x + (rear - centerProjection - ROBOT_LENGTH / 2) * direction.x,
      y: sourceCentroid.y + (rear - centerProjection - ROBOT_LENGTH / 2) * direction.y
    };
    const stagingPose = { ...staging, heading: angle };
    if (!robotPolygonFree(stagingPose, allPolygons)) continue;
    const localObject = sourcePolygon.map(
      (point) => rotate({ x: point.x - staging.x, y: point.y - staging.y }, -angle)
    );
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
      const originalHeldWaypoints = result.poses.map((pose) => ({
        xCm: pose.x,
        yCm: pose.y,
        headingRad: pose.heading
      }));
      const held = simplifyHeldWaypoints(originalHeldWaypoints, candidate, otherPolygons, blocked);
      return {
        status: "found",
        approach,
        robot: held.robot,
        object: held.object,
        waypoints: [...approachWaypoints, ...held.waypoints.slice(1)],
        captureWaypointIndex: approachWaypoints.length - 1
      };
    }
    if (remaining <= 0) return { status: "search-limit", approach: [], robot: [], object: [] };
  }
  return empty;
}

// app/src/robot/robotUpload.ts
var MAX_UPLOAD_COMMANDS = 500;
var EventType = /* @__PURE__ */ ((EventType2) => {
  EventType2[EventType2["None"] = 0] = "None";
  EventType2[EventType2["Capture"] = 1] = "Capture";
  EventType2[EventType2["Release"] = 2] = "Release";
  return EventType2;
})(EventType || {});
function commandsForRoute(route, robotStart) {
  const commands = [];
  let previous = robotStart;
  route.waypoints.forEach((waypoint, index) => {
    if (![waypoint.xCm, waypoint.yCm].every(Number.isFinite)) {
      throw new Error("A robot target has an invalid coordinate.");
    }
    const eventType = index === route.captureWaypointIndex ? 1 /* Capture */ : index === route.waypoints.length - 1 ? 2 /* Release */ : 0 /* None */;
    if (Math.hypot(waypoint.xCm - previous.xCm, waypoint.yCm - previous.yCm) > 1e-3 || eventType !== 0 /* None */) {
      commands.push({ xCm: waypoint.xCm, yCm: waypoint.yCm, eventType });
    }
    if (index === route.captureWaypointIndex && index === route.waypoints.length - 1) {
      commands.push({ xCm: waypoint.xCm, yCm: waypoint.yCm, eventType: 2 /* Release */ });
    }
    previous = waypoint;
  });
  return commands;
}
function buildRobotUpload(cycles, expectedObjects) {
  if (expectedObjects === 0 || cycles.length !== expectedObjects) {
    throw new Error("Find paths for every moved object before sending.");
  }
  const commands = [];
  for (const cycle of cycles) {
    const route = cycle.route;
    if (route?.status !== "found" || !route.waypoints.length || route.captureWaypointIndex < 0 || route.captureWaypointIndex >= route.waypoints.length) {
      throw new Error("Find paths for every moved object before sending.");
    }
    commands.push(...commandsForRoute(route, cycle.robotStart));
  }
  if (commands.length > MAX_UPLOAD_COMMANDS) {
    throw new Error(`This route has ${commands.length} commands; the robot accepts at most ${MAX_UPLOAD_COMMANDS}.`);
  }
  return commands;
}
function esp32Url(ipAddress) {
  const octets = ipAddress.trim().split(".");
  if (octets.length !== 4 || octets.some((octet) => !/^\d{1,3}$/.test(octet) || Number(octet) > 255)) {
    throw new Error("Enter the ESP32 IPv4 address, such as 192.168.1.42.");
  }
  return `http://${octets.map(Number).join(".")}/commands`;
}

// app/src/planning/previewTimeline.ts
var PREVIEW_SPEED_CM_S = 18;
var PREVIEW_TURN_RAD_S = 2.5;
var EVENT_PAUSE_MS = 550;
var LOOP_PAUSE_MS = 900;
function buildPreviewTimeline(objects, cycles) {
  if (!cycles.length || cycles.some((cycle) => cycle.route?.status !== "found")) return null;
  const initial = {
    robotPose: cycles[0].robotStart,
    positions: objects.map((object) => ({ id: object.id, dx: 0, dy: 0 }))
  };
  let current = initial;
  let elapsedMs = 0;
  const segments = [];
  const routes = [];
  const append = (to, durationMs, phase, objectNumber) => {
    segments.push({ from: current, to, startMs: elapsedMs, durationMs, phase, objectNumber });
    elapsedMs += durationMs;
    current = to;
  };
  const rotateTo = (headingRad, phase, objectNumber) => {
    const change = wrapAngle(headingRad - current.robotPose.headingRad);
    if (Math.abs(change) < 0.02) return;
    append(
      {
        robotPose: { ...current.robotPose, headingRad: current.robotPose.headingRad + change },
        positions: current.positions
      },
      Math.abs(change) / PREVIEW_TURN_RAD_S * 1e3,
      phase,
      objectNumber
    );
  };
  const moveTo = (point, phase, objectNumber, movingObject, objectCenter, forceForward) => {
    const dx = point.x - current.robotPose.xCm;
    const dy = point.y - current.robotPose.yCm;
    const robotDistance = Math.hypot(dx, dy);
    if (robotDistance > 1e-3) {
      const forward = Math.atan2(dy, dx);
      const reverse = wrapAngle(forward + Math.PI);
      const heading = phase === "Approach" && !forceForward && Math.abs(wrapAngle(reverse - current.robotPose.headingRad)) < Math.abs(wrapAngle(forward - current.robotPose.headingRad)) ? reverse : forward;
      rotateTo(heading, phase, objectNumber);
    }
    const positions = movingObject && objectCenter ? current.positions.map(
      (position) => position.id === movingObject.id ? {
        id: position.id,
        dx: objectCenter.x / TABLE_LENGTH - movingObject.centroid.x,
        dy: objectCenter.y / TABLE_WIDTH - movingObject.centroid.y
      } : position
    ) : current.positions;
    const objectPosition = positions.find((position) => position.id === movingObject?.id);
    const previousPosition = current.positions.find((position) => position.id === movingObject?.id);
    const objectDistance = objectPosition && previousPosition ? Math.hypot(
      (objectPosition.dx - previousPosition.dx) * TABLE_LENGTH,
      (objectPosition.dy - previousPosition.dy) * TABLE_WIDTH
    ) : 0;
    const distance2 = Math.max(robotDistance, objectDistance);
    if (distance2 < 1e-3) return;
    append(
      {
        robotPose: { ...current.robotPose, xCm: point.x, yCm: point.y },
        positions
      },
      Math.max(20, distance2 / PREVIEW_SPEED_CM_S * 1e3),
      phase,
      objectNumber
    );
  };
  for (const [cycleIndex, cycle] of cycles.entries()) {
    const route = cycle.route;
    if (route?.status !== "found") return null;
    const object = objects.find((item) => item.id === cycle.selectedObjectId);
    if (!object || route.robot.length !== route.object.length) return null;
    const objectNumber = cycleIndex + 1;
    routes.push({ approach: route.approach, robot: route.robot, object: route.object });
    for (let index = 1; index < route.approach.length; index++) {
      moveTo(route.approach[index], "Approach", objectNumber, null, null, index === route.approach.length - 1);
    }
    append(current, EVENT_PAUSE_MS, "Capture", objectNumber);
    for (let index = 0; index < route.robot.length; index++) {
      moveTo(route.robot[index], "Push", objectNumber, object, route.object[index], true);
    }
    append(current, EVENT_PAUSE_MS, "Release", objectNumber);
  }
  append(current, LOOP_PAUSE_MS, "Complete", cycles.length);
  return { initial, segments, routes, durationMs: elapsedMs, objectCount: cycles.length };
}
function samplePreview(timeline, elapsedMs) {
  if (!timeline.segments.length) {
    return { ...timeline.initial, phase: "Complete", objectNumber: timeline.objectCount };
  }
  const timeMs = (elapsedMs % timeline.durationMs + timeline.durationMs) % timeline.durationMs;
  let lo = 0, hi = timeline.segments.length;
  while (lo < hi) {
    const mid = Math.floor((lo + hi) / 2);
    const segment2 = timeline.segments[mid];
    if (timeMs >= segment2.startMs + segment2.durationMs) lo = mid + 1;
    else hi = mid;
  }
  const segment = timeline.segments[Math.min(lo, timeline.segments.length - 1)];
  const fraction = Math.max(0, Math.min(1, (timeMs - segment.startMs) / segment.durationMs));
  const from = segment.from.robotPose, to = segment.to.robotPose;
  return {
    robotPose: {
      xCm: from.xCm + (to.xCm - from.xCm) * fraction,
      yCm: from.yCm + (to.yCm - from.yCm) * fraction,
      headingRad: from.headingRad + wrapAngle(to.headingRad - from.headingRad) * fraction
    },
    positions: segment.from.positions.map((position, index) => ({
      id: position.id,
      dx: position.dx + (segment.to.positions[index].dx - position.dx) * fraction,
      dy: position.dy + (segment.to.positions[index].dy - position.dy) * fraction
    })),
    phase: segment.phase,
    objectNumber: segment.objectNumber
  };
}

// app/src/planning/planningBoard.ts
function objectsAfterMoves(objects, positions, completedIds) {
  const completed = new Set(completedIds);
  const positionById = new Map(positions.map((position) => [position.id, position]));
  return objects.map((object) => {
    const position = completed.has(object.id) ? positionById.get(object.id) : void 0;
    if (!position) return object;
    return {
      ...object,
      polygon: object.polygon.map((point) => ({ x: point.x + position.dx, y: point.y + position.dy })),
      centroid: { x: object.centroid.x + position.dx, y: object.centroid.y + position.dy }
    };
  });
}

// app/src/tableCoordinates.ts
function tableAxes() {
  return { horizontalCm: TABLE_LENGTH, verticalCm: TABLE_WIDTH };
}

// app/src/planning/objectMeasurements.ts
function measureObjects(objects, positions) {
  const { horizontalCm, verticalCm } = tableAxes();
  const positionById = new Map(positions.map((position) => [position.id, position]));
  return objects.map((object) => {
    const position = positionById.get(object.id) ?? { dx: 0, dy: 0 };
    let longestSpanCm = 0;
    for (let first = 0; first < object.polygon.length; first++) {
      for (let second = first + 1; second < object.polygon.length; second++) {
        const a = object.polygon[first], b = object.polygon[second];
        longestSpanCm = Math.max(longestSpanCm, Math.hypot((a.x - b.x) * horizontalCm, (a.y - b.y) * verticalCm));
      }
    }
    const initialCentroidCm = { x: object.centroid.x * horizontalCm, y: object.centroid.y * verticalCm };
    return {
      id: object.id,
      color: object.color,
      longestSpanCm,
      initialCentroidCm,
      finalCentroidCm: {
        x: initialCentroidCm.x + position.dx * horizontalCm,
        y: initialCentroidCm.y + position.dy * verticalCm
      }
    };
  });
}
export {
  CELL_SIDE,
  EventType,
  INITIAL_ROBOT_POSE,
  MAX_UPLOAD_COMMANDS,
  PLANNER_COLLISION_STEP_CM,
  PLANNER_COLLISION_TURN_STEP_DEG,
  PLANNER_GOAL_TOLERANCE_CM,
  PLANNER_MAX_EXPANSIONS,
  PLANNER_POSITION_STEP_CM,
  PLANNER_TURN_STEP_DEG,
  ROBOT_LENGTH,
  ROBOT_START_TOP_LEFT_X_CM,
  ROBOT_START_TOP_LEFT_Y_CM,
  ROBOT_WIDTH,
  SAFE_OFFSET,
  TABLE_LENGTH,
  TABLE_WIDTH,
  add,
  boundaryCorners,
  buildConfigurationGrid,
  buildPreviewTimeline,
  buildRobotUpload,
  clamp,
  commandsForRoute,
  configurationBoundaryBlocked,
  configurationClearance,
  convexHull,
  distance,
  dot,
  esp32Url,
  fitImage,
  measureObjects,
  objectsAfterMoves,
  planObjectMove,
  pointInBoundary,
  polygonBounds,
  polygonCentroid,
  polygonsOverlap,
  robotFootprint,
  rotate,
  samplePreview,
  tableAxes,
  wrapAngle
};

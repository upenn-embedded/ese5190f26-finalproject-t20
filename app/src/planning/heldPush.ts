// Straight push of the held object to its target, checked for collisions at every sample, then
// thinned out to fewer waypoints for the robot controller.
import { PLANNER_COLLISION_STEP_CM, PLANNER_COLLISION_TURN_STEP_DEG, PLANNER_POSITION_STEP_CM } from '../constants';
import { add, distance, rotate, wrapAngle } from '../geometry';
import { Point } from '../types';
import { Pose, PushCandidate, RobotWaypoint } from './planTypes';
import { configurationCellBlocked, objectCentroid, polygonFree, robotPolygon, waypointPoint } from './robotGeometry';

const MAX_HELD_WAYPOINT_SPACING_CM = 5;

// Keep in sync with LOCATION_TOLERANCE_CM in firmware/src/constants.h.
const FIRMWARE_ARRIVAL_TOLERANCE_CM = 0.5;

export function searchHeldMove(
  candidate: PushCandidate,
  goal: Point,
  obstacles: Point[][],
  blocked: Uint8Array,
  limit: number,
): { poses: Pose[] | null; expansions: number } {
  const start: Pose = { ...candidate.staging, heading: candidate.heading };
  const source = objectCentroid(start, candidate.localCentroid);
  const dx = goal.x - source.x,
    dy = goal.y - source.y;
  const steps = Math.max(1, Math.ceil(Math.hypot(dx, dy) / PLANNER_POSITION_STEP_CM));
  if (steps > limit) return { poses: null, expansions: limit };
  const poses: Pose[] = [start];
  for (let index = 1; index <= steps; index++) {
    const fraction = index / steps;
    const next = { x: start.x + dx * fraction, y: start.y + dy * fraction, heading: start.heading };
    if (
      !heldMotionFree(poses[poses.length - 1], next, candidate.localObject, candidate.localCentroid, obstacles, blocked)
    ) {
      return { poses: null, expansions: index };
    }
    poses.push(next);
  }
  return { poses, expansions: steps };
}

function heldMotionFree(
  from: Pose,
  to: Pose,
  localObject: Point[],
  localCentroid: Point,
  obstacles: Point[][],
  blocked: Uint8Array,
): boolean {
  const angleChange = wrapAngle(to.heading - from.heading);
  const steps = Math.max(
    1,
    Math.ceil(
      Math.max(
        distance(from, to) / PLANNER_COLLISION_STEP_CM,
        (Math.abs(angleChange) * 180) / Math.PI / PLANNER_COLLISION_TURN_STEP_DEG,
      ),
    ),
  );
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
    if (configurationCellBlocked(center, blocked) || !polygonFree(robot, obstacles) || !polygonFree(object, obstacles))
      return false;
  }
  return true;
}

export function simplifyHeldWaypoints(
  original: RobotWaypoint[],
  candidate: PushCandidate,
  obstacles: Point[][],
  blocked: Uint8Array,
): { waypoints: RobotWaypoint[]; robot: Point[]; object: Point[] } {
  const fallback = {
    waypoints: original,
    robot: original.map(({ xCm, yCm }) => ({ x: xCm, y: yCm })),
    object: original.map(({ xCm, yCm, headingRad }) =>
      add({ x: xCm, y: yCm }, rotate(candidate.localCentroid, headingRad)),
    ),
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
    if (Math.abs(wrapAngle(waypoints[index].headingRad - heading)) > 1e-8) return false;
    const dx = waypoints[index].xCm - waypoints[index - 1].xCm;
    const dy = waypoints[index].yCm - waypoints[index - 1].yCm;
    if (dx * forward.x + dy * forward.y <= 0) return false;
    if (Math.abs(dx * forward.y - dy * forward.x) > 1e-6) return false;
  }
  return true;
}

function traceHeldRoute(
  waypoints: RobotWaypoint[],
  candidate: PushCandidate,
  obstacles: Point[][],
  blocked: Uint8Array,
): { waypoints: RobotWaypoint[]; robot: Point[]; object: Point[] } | null {
  const robot: Point[] = [],
    object: Point[] = [];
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
  from: RobotWaypoint,
  to: RobotWaypoint,
  candidate: PushCandidate,
  obstacles: Point[][],
  blocked: Uint8Array,
): { robot: Point[]; object: Point[] } | null {
  const robot: Point[] = [],
    object: Point[] = [];
  const start = waypointPoint(from),
    end = waypointPoint(to),
    length = distance(start, end);
  const check = (x: number, y: number, headingRad: number, record = true) =>
    sampleHeldPose(
      { xCm: x, yCm: y, headingRad },
      candidate,
      obstacles,
      blocked,
      record ? robot : null,
      record ? object : null,
    );
  const turn = (at: Point, first: number, last: number, record = true) => {
    const delta = wrapAngle(last - first);
    const steps = Math.max(1, Math.ceil((Math.abs(delta) * 180) / Math.PI / PLANNER_COLLISION_TURN_STEP_DEG));
    for (let index = 0; index <= steps; index++) {
      if (!check(at.x, at.y, first + (delta * index) / steps, record)) return false;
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
  for (
    let shortfall = Math.min(FIRMWARE_ARRIVAL_TOLERANCE_CM, length);
    shortfall > 0;
    shortfall -= PLANNER_COLLISION_STEP_CM
  ) {
    const fraction = (length - shortfall) / length;
    if (
      !turn(
        { x: start.x + (end.x - start.x) * fraction, y: start.y + (end.y - start.y) * fraction },
        bearing,
        to.headingRad,
        false,
      )
    )
      return null;
  }
  return turn(end, bearing, to.headingRad) ? { robot, object } : null;
}

function sampleHeldPose(
  pose: RobotWaypoint,
  candidate: PushCandidate,
  obstacles: Point[][],
  blocked: Uint8Array,
  robotTrace: Point[] | null,
  objectTrace: Point[] | null,
): boolean {
  const center = { x: pose.xCm, y: pose.yCm };
  const robot = robotPolygon({ ...center, heading: pose.headingRad });
  const object = candidate.localObject.map((point) => add(center, rotate(point, pose.headingRad)));
  const objectCenter = add(center, rotate(candidate.localCentroid, pose.headingRad));
  if (
    configurationCellBlocked(objectCenter, blocked) ||
    !polygonFree(robot, obstacles) ||
    !polygonFree(object, obstacles)
  )
    return false;
  robotTrace?.push(center);
  objectTrace?.push(objectCenter);
  return true;
}

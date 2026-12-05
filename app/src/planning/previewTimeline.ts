// Turns the planned routes into a timed animation for the preview step. Playback speeds are
// illustrative and do not match the robot.
import { TABLE_LENGTH, TABLE_WIDTH } from '../constants';
import { wrapAngle } from '../geometry';
import { PlannedRoute, RobotWaypoint } from './planTypes';
import { DetectedObject, ObjectPosition, Point } from '../types';

export type PreviewCycle = {
  selectedObjectId: string;
  robotStart: RobotWaypoint;
  route: PlannedRoute | null;
};

export type PreviewRouteTrace = { approach: Point[]; robot: Point[]; object: Point[] };
export type PreviewPhase = 'Approach' | 'Capture' | 'Push' | 'Release' | 'Complete';

type PreviewState = { robotPose: RobotWaypoint; positions: ObjectPosition[] };
type PreviewSegment = {
  from: PreviewState;
  to: PreviewState;
  startMs: number;
  durationMs: number;
  phase: PreviewPhase;
  objectNumber: number;
};

export type PreviewTimeline = {
  initial: PreviewState;
  segments: PreviewSegment[];
  routes: PreviewRouteTrace[];
  durationMs: number;
  objectCount: number;
};

export type PreviewSample = PreviewState & { phase: PreviewPhase; objectNumber: number };

const PREVIEW_SPEED_CM_S = 18;
const PREVIEW_TURN_RAD_S = 2.5;
const EVENT_PAUSE_MS = 550;
const LOOP_PAUSE_MS = 900;

export function buildPreviewTimeline(
  objects: DetectedObject[],
  cycles: readonly PreviewCycle[],
): PreviewTimeline | null {
  if (!cycles.length || cycles.some((cycle) => cycle.route?.status !== 'found')) return null;

  const initial: PreviewState = {
    robotPose: cycles[0].robotStart,
    positions: objects.map((object) => ({ id: object.id, dx: 0, dy: 0 })),
  };
  let current = initial;
  let elapsedMs = 0;
  const segments: PreviewSegment[] = [];
  const routes: PreviewRouteTrace[] = [];

  const append = (to: PreviewState, durationMs: number, phase: PreviewPhase, objectNumber: number) => {
    segments.push({ from: current, to, startMs: elapsedMs, durationMs, phase, objectNumber });
    elapsedMs += durationMs;
    current = to;
  };

  const rotateTo = (headingRad: number, phase: PreviewPhase, objectNumber: number) => {
    const change = wrapAngle(headingRad - current.robotPose.headingRad);
    if (Math.abs(change) < 0.02) return;
    append(
      {
        robotPose: { ...current.robotPose, headingRad: current.robotPose.headingRad + change },
        positions: current.positions,
      },
      (Math.abs(change) / PREVIEW_TURN_RAD_S) * 1000,
      phase,
      objectNumber,
    );
  };

  const moveTo = (
    point: Point,
    phase: 'Approach' | 'Push',
    objectNumber: number,
    movingObject: DetectedObject | null,
    objectCenter: Point | null,
    forceForward: boolean,
  ) => {
    const dx = point.x - current.robotPose.xCm;
    const dy = point.y - current.robotPose.yCm;
    const robotDistance = Math.hypot(dx, dy);
    if (robotDistance > 0.001) {
      const forward = Math.atan2(dy, dx);
      const reverse = wrapAngle(forward + Math.PI);
      const heading =
        phase === 'Approach' &&
        !forceForward &&
        Math.abs(wrapAngle(reverse - current.robotPose.headingRad)) <
          Math.abs(wrapAngle(forward - current.robotPose.headingRad))
          ? reverse
          : forward;
      rotateTo(heading, phase, objectNumber);
    }

    const positions =
      movingObject && objectCenter
        ? current.positions.map((position) =>
            position.id === movingObject.id
              ? {
                  id: position.id,
                  dx: objectCenter.x / TABLE_LENGTH - movingObject.centroid.x,
                  dy: objectCenter.y / TABLE_WIDTH - movingObject.centroid.y,
                }
              : position,
          )
        : current.positions;
    const objectPosition = positions.find((position) => position.id === movingObject?.id);
    const previousPosition = current.positions.find((position) => position.id === movingObject?.id);
    const objectDistance =
      objectPosition && previousPosition
        ? Math.hypot(
            (objectPosition.dx - previousPosition.dx) * TABLE_LENGTH,
            (objectPosition.dy - previousPosition.dy) * TABLE_WIDTH,
          )
        : 0;
    const distance = Math.max(robotDistance, objectDistance);
    if (distance < 0.001) return;
    append(
      {
        robotPose: { ...current.robotPose, xCm: point.x, yCm: point.y },
        positions,
      },
      Math.max(20, (distance / PREVIEW_SPEED_CM_S) * 1000),
      phase,
      objectNumber,
    );
  };

  for (const [cycleIndex, cycle] of cycles.entries()) {
    const route = cycle.route;
    if (route?.status !== 'found') return null;
    const object = objects.find((item) => item.id === cycle.selectedObjectId);
    if (!object || route.robot.length !== route.object.length) return null;
    const objectNumber = cycleIndex + 1;
    routes.push({ approach: route.approach, robot: route.robot, object: route.object });

    for (let index = 1; index < route.approach.length; index++) {
      // The capture command is always approached forward by the AVR.
      moveTo(route.approach[index], 'Approach', objectNumber, null, null, index === route.approach.length - 1);
    }
    append(current, EVENT_PAUSE_MS, 'Capture', objectNumber);

    for (let index = 0; index < route.robot.length; index++) {
      moveTo(route.robot[index], 'Push', objectNumber, object, route.object[index], true);
    }
    append(current, EVENT_PAUSE_MS, 'Release', objectNumber);
  }
  append(current, LOOP_PAUSE_MS, 'Complete', cycles.length);
  return { initial, segments, routes, durationMs: elapsedMs, objectCount: cycles.length };
}

export function samplePreview(timeline: PreviewTimeline, elapsedMs: number): PreviewSample {
  if (!timeline.segments.length) {
    return { ...timeline.initial, phase: 'Complete', objectNumber: timeline.objectCount };
  }
  const timeMs = ((elapsedMs % timeline.durationMs) + timeline.durationMs) % timeline.durationMs;
  let lo = 0,
    hi = timeline.segments.length;
  while (lo < hi) {
    const mid = Math.floor((lo + hi) / 2);
    const segment = timeline.segments[mid];
    if (timeMs >= segment.startMs + segment.durationMs) lo = mid + 1;
    else hi = mid;
  }
  const segment = timeline.segments[Math.min(lo, timeline.segments.length - 1)];
  const fraction = Math.max(0, Math.min(1, (timeMs - segment.startMs) / segment.durationMs));
  const from = segment.from.robotPose,
    to = segment.to.robotPose;
  return {
    robotPose: {
      xCm: from.xCm + (to.xCm - from.xCm) * fraction,
      yCm: from.yCm + (to.yCm - from.yCm) * fraction,
      headingRad: from.headingRad + wrapAngle(to.headingRad - from.headingRad) * fraction,
    },
    positions: segment.from.positions.map((position, index) => ({
      id: position.id,
      dx: position.dx + (segment.to.positions[index].dx - position.dx) * fraction,
      dy: position.dy + (segment.to.positions[index].dy - position.dy) * fraction,
    })),
    phase: segment.phase,
    objectNumber: segment.objectNumber,
  };
}

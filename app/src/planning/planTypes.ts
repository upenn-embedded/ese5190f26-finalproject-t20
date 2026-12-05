import { Point } from '../types';

export type Pose = { x: number; y: number; heading: number };

export type PushCandidate = { heading: number; staging: Point; localObject: Point[]; localCentroid: Point };

export type RobotWaypoint = { xCm: number; yCm: number; headingRad: number };

export type PlannedRoute =
  | {
      status: 'found';
      approach: Point[];
      robot: Point[];
      object: Point[];
      waypoints: RobotWaypoint[];
      captureWaypointIndex: number;
    }
  | { status: 'no-path' | 'search-limit'; approach: Point[]; robot: Point[]; object: Point[] };

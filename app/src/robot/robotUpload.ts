// Turns planned routes into the GO_TO command list that the ESP32 forwards to the robot.
import type { PlannedRoute } from '../planning/planTypes';

// Keep in sync with the command limit in WebServer/WebServer.ino.
export const MAX_UPLOAD_COMMANDS = 500;

export enum EventType {
  None = 0,
  Capture = 1,
  Release = 2,
}

export type UploadCommand = {
  xCm: number;
  yCm: number;
  eventType: EventType;
};

export function commandsForRoute(
  route: Extract<PlannedRoute, { status: 'found' }>,
  robotStart: { xCm: number; yCm: number },
): UploadCommand[] {
  const commands: UploadCommand[] = [];
  let previous = robotStart;
  route.waypoints.forEach((waypoint, index) => {
    if (![waypoint.xCm, waypoint.yCm].every(Number.isFinite)) {
      throw new Error('A robot target has an invalid coordinate.');
    }
    const eventType =
      index === route.captureWaypointIndex
        ? EventType.Capture
        : index === route.waypoints.length - 1
          ? EventType.Release
          : EventType.None;
    if (Math.hypot(waypoint.xCm - previous.xCm, waypoint.yCm - previous.yCm) > 0.001 || eventType !== EventType.None) {
      commands.push({ xCm: waypoint.xCm, yCm: waypoint.yCm, eventType });
    }
    if (index === route.captureWaypointIndex && index === route.waypoints.length - 1) {
      commands.push({ xCm: waypoint.xCm, yCm: waypoint.yCm, eventType: EventType.Release });
    }
    previous = waypoint;
  });
  return commands;
}

export function buildRobotUpload(
  cycles: readonly { route: PlannedRoute | null; robotStart: { xCm: number; yCm: number } }[],
  expectedObjects: number,
): UploadCommand[] {
  if (expectedObjects === 0 || cycles.length !== expectedObjects) {
    throw new Error('Find paths for every moved object before sending.');
  }

  const commands: UploadCommand[] = [];
  for (const cycle of cycles) {
    const route = cycle.route;
    if (
      route?.status !== 'found' ||
      !route.waypoints.length ||
      route.captureWaypointIndex < 0 ||
      route.captureWaypointIndex >= route.waypoints.length
    ) {
      throw new Error('Find paths for every moved object before sending.');
    }

    commands.push(...commandsForRoute(route, cycle.robotStart));
  }

  if (commands.length > MAX_UPLOAD_COMMANDS) {
    throw new Error(`This route has ${commands.length} commands; the robot accepts at most ${MAX_UPLOAD_COMMANDS}.`);
  }
  return commands;
}

export function esp32Url(ipAddress: string): string {
  const octets = ipAddress.trim().split('.');
  if (octets.length !== 4 || octets.some((octet) => !/^\d{1,3}$/.test(octet) || Number(octet) > 255)) {
    throw new Error('Enter the ESP32 IPv4 address, such as 192.168.1.42.');
  }
  return `http://${octets.map(Number).join('.')}/commands`;
}

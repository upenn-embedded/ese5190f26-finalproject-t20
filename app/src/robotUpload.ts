import type { PlannedRoute } from './pathPlanning';

export const MAX_UPLOAD_POINTS = 500;

export type UploadPoint = {
  xCm: number;
  yCm: number;
  headingRad: number;
  type: 0 | 1 | 2;
};

export function buildRobotUpload(cycles: readonly { route: PlannedRoute | null }[], expectedObjects: number): UploadPoint[] {
  if (expectedObjects === 0 || cycles.length !== expectedObjects) {
    throw new Error('Find paths for every moved object before sending.');
  }

  const points: UploadPoint[] = [];
  for (const cycle of cycles) {
    const route = cycle.route;
    if (route?.status !== 'found' || !route.waypoints.length || route.captureWaypointIndex < 0 || route.captureWaypointIndex >= route.waypoints.length) {
      throw new Error('Find paths for every moved object before sending.');
    }

    route.waypoints.forEach((waypoint, index) => {
      if (![waypoint.xCm, waypoint.yCm, waypoint.headingRad].every(Number.isFinite)) {
        throw new Error('A robot waypoint has an invalid coordinate.');
      }
      const type = index === route.captureWaypointIndex ? 1 : index === route.waypoints.length - 1 ? 2 : 0;
      points.push({ ...waypoint, type });
      if (index === route.captureWaypointIndex && index === route.waypoints.length - 1) {
        points.push({ ...waypoint, type: 2 });
      }
    });
  }

  if (points.length > MAX_UPLOAD_POINTS) {
    throw new Error(`This route has ${points.length} points; the robot accepts at most ${MAX_UPLOAD_POINTS}.`);
  }
  return points;
}

export function esp32Url(ipAddress: string): string {
  const octets = ipAddress.trim().split('.');
  if (octets.length !== 4 || octets.some((octet) => !/^\d{1,3}$/.test(octet) || Number(octet) > 255)) {
    throw new Error('Enter the ESP32 IPv4 address, such as 192.168.1.42.');
  }
  return `http://${octets.map(Number).join('.')}/waypoints`;
}

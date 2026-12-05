// Object sizes and centroids in cm, shown in the arrange list and used to size the planner clearance.
import { tableAxes } from '../tableCoordinates';
import { DetectedObject, ObjectPosition, Point } from '../types';

export type ObjectMeasurement = {
  id: string;
  color: string;
  longestSpanCm: number;
  initialCentroidCm: Point;
  finalCentroidCm: Point;
};

export function measureObjects(objects: DetectedObject[], positions: ObjectPosition[]): ObjectMeasurement[] {
  const { horizontalCm, verticalCm } = tableAxes();
  const positionById = new Map(positions.map((position) => [position.id, position]));
  return objects.map((object) => {
    const position = positionById.get(object.id) ?? { dx: 0, dy: 0 };
    let longestSpanCm = 0;
    for (let first = 0; first < object.polygon.length; first++) {
      for (let second = first + 1; second < object.polygon.length; second++) {
        const a = object.polygon[first],
          b = object.polygon[second];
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
        y: initialCentroidCm.y + position.dy * verticalCm,
      },
    };
  });
}

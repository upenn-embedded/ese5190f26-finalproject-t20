// The board a later cycle plans on: objects moved by earlier cycles sit at their targets.
import { DetectedObject, ObjectPosition } from '../types';

export function objectsAfterMoves(
  objects: DetectedObject[],
  positions: ObjectPosition[],
  completedIds: string[],
): DetectedObject[] {
  const completed = new Set(completedIds);
  const positionById = new Map(positions.map((position) => [position.id, position]));
  return objects.map((object) => {
    const position = completed.has(object.id) ? positionById.get(object.id) : undefined;
    if (!position) return object;
    return {
      ...object,
      polygon: object.polygon.map((point) => ({ x: point.x + position.dx, y: point.y + position.dy })),
      centroid: { x: object.centroid.x + position.dx, y: object.centroid.y + position.dy },
    };
  });
}

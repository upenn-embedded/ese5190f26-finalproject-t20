import { CELL_SIDE, ROBOT_LENGTH, ROBOT_WIDTH, TABLE_LENGTH, TABLE_WIDTH } from './constants';
import { DetectedObject, Point } from './types';

export type GridRun = { row: number; firstColumn: number; lastColumn: number };

export function configurationClearance(selectedObjectSpanCm: number): number {
  return Math.max(Math.hypot(ROBOT_LENGTH, ROBOT_WIDTH), selectedObjectSpanCm) / 2;
}

export function buildConfigurationGrid(objects: DetectedObject[], selectedObjectId: string, clearanceCm: number): GridRun[] {
  const columns = Math.ceil(TABLE_LENGTH / CELL_SIDE);
  const rows = Math.ceil(TABLE_WIDTH / CELL_SIDE);
  const obstacles = objects.filter((object) => object.id !== selectedObjectId).map((object) =>
    object.polygon.map((point) => ({ x: point.x * TABLE_LENGTH, y: point.y * TABLE_WIDTH })));
  const runs: GridRun[] = [];

  for (let row = 0; row < rows; row++) {
    const y = Math.min((row + 0.5) * CELL_SIDE, TABLE_WIDTH);
    let firstColumn = -1;
    for (let column = 0; column <= columns; column++) {
      const x = Math.min((column + 0.5) * CELL_SIDE, TABLE_LENGTH);
      const blocked = column < columns && (
        Math.min(x, TABLE_LENGTH - x, y, TABLE_WIDTH - y) <= clearanceCm ||
        obstacles.some((polygon) => distanceToPolygon({ x, y }, polygon) <= clearanceCm)
      );
      if (blocked && firstColumn < 0) firstColumn = column;
      if (!blocked && firstColumn >= 0) {
        runs.push({ row, firstColumn, lastColumn: column - 1 });
        firstColumn = -1;
      }
    }
  }
  return runs;
}

function distanceToPolygon(point: Point, polygon: Point[]): number {
  if (polygon.length < 2) return Infinity;
  let inside = false;
  let nearest = Infinity;
  for (let index = 0; index < polygon.length; index++) {
    const start = polygon[index];
    const end = polygon[(index + 1) % polygon.length];
    if ((start.y > point.y) !== (end.y > point.y) &&
      point.x < (end.x - start.x) * (point.y - start.y) / (end.y - start.y) + start.x) inside = !inside;
    const dx = end.x - start.x;
    const dy = end.y - start.y;
    const fraction = Math.max(0, Math.min(1, ((point.x - start.x) * dx + (point.y - start.y) * dy) / (dx * dx + dy * dy || 1)));
    nearest = Math.min(nearest, Math.hypot(point.x - start.x - fraction * dx, point.y - start.y - fraction * dy));
  }
  return inside ? 0 : nearest;
}

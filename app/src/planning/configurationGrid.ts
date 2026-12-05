// Configuration grid: cells where the pushed object's center would come within the clearance of the
// table edge or another object. Drawn in the planning stepper and used by the push search.
import { CELL_SIDE, ROBOT_LENGTH, ROBOT_WIDTH, TABLE_LENGTH, TABLE_WIDTH } from '../constants';
import { DetectedObject, Point } from '../types';

export type GridRun = { row: number; firstColumn: number; lastColumn: number };

export function configurationClearance(selectedObjectSpanCm: number): number {
  return Math.max(Math.hypot(ROBOT_LENGTH, ROBOT_WIDTH), selectedObjectSpanCm) / 2;
}

function boundaryCellBlocked(column: number, row: number, clearanceCm: number): boolean {
  const x = Math.min((column + 0.5) * CELL_SIDE, TABLE_LENGTH);
  const y = Math.min((row + 0.5) * CELL_SIDE, TABLE_WIDTH);
  return Math.min(x, TABLE_LENGTH - x, y, TABLE_WIDTH - y) <= clearanceCm;
}

export function configurationBoundaryBlocked(centerCm: Point, clearanceCm: number): boolean {
  const column = Math.floor(centerCm.x / CELL_SIDE);
  const row = Math.floor(centerCm.y / CELL_SIDE);
  if (
    column < 0 ||
    row < 0 ||
    column >= Math.ceil(TABLE_LENGTH / CELL_SIDE) ||
    row >= Math.ceil(TABLE_WIDTH / CELL_SIDE)
  )
    return true;
  return boundaryCellBlocked(column, row, clearanceCm);
}

export function buildConfigurationGrid(
  objects: DetectedObject[],
  selectedObjectId: string,
  clearanceCm: number,
): GridRun[] {
  const columns = Math.ceil(TABLE_LENGTH / CELL_SIDE);
  const rows = Math.ceil(TABLE_WIDTH / CELL_SIDE);
  const obstacles = objects
    .filter((object) => object.id !== selectedObjectId)
    .map((object) => object.polygon.map((point) => ({ x: point.x * TABLE_LENGTH, y: point.y * TABLE_WIDTH })));
  const runs: GridRun[] = [];

  for (let row = 0; row < rows; row++) {
    const y = Math.min((row + 0.5) * CELL_SIDE, TABLE_WIDTH);
    let firstColumn = -1;
    for (let column = 0; column <= columns; column++) {
      const x = Math.min((column + 0.5) * CELL_SIDE, TABLE_LENGTH);
      const blocked =
        column < columns &&
        (boundaryCellBlocked(column, row, clearanceCm) ||
          obstacles.some((polygon) => distanceToPolygon({ x, y }, polygon) <= clearanceCm));
      if (blocked && firstColumn < 0) firstColumn = column;
      if (!blocked && firstColumn >= 0) {
        runs.push({ row, firstColumn, lastColumn: column - 1 });
        firstColumn = -1;
      }
    }
  }
  return runs;
}

// Not shared with robotGeometry.ts. This copy returns Infinity for polygons with fewer than two points.
function distanceToPolygon(point: Point, polygon: Point[]): number {
  if (polygon.length < 2) return Infinity;
  let inside = false;
  let nearest = Infinity;
  for (let index = 0; index < polygon.length; index++) {
    const start = polygon[index];
    const end = polygon[(index + 1) % polygon.length];
    if (
      start.y > point.y !== end.y > point.y &&
      point.x < ((end.x - start.x) * (point.y - start.y)) / (end.y - start.y) + start.x
    )
      inside = !inside;
    const dx = end.x - start.x;
    const dy = end.y - start.y;
    const fraction = Math.max(
      0,
      Math.min(1, ((point.x - start.x) * dx + (point.y - start.y) * dy) / (dx * dx + dy * dy || 1)),
    );
    nearest = Math.min(nearest, Math.hypot(point.x - start.x - fraction * dx, point.y - start.y - fraction * dy));
  }
  return inside ? 0 : nearest;
}

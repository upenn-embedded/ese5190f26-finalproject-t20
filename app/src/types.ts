export type Point = { x: number; y: number };
export type Size = { width: number; height: number };
export type Photo = { uri: string; width: number; height: number };
/**
 * The four corner markers of the mat in normalized image coordinates (0..1 across the photo's width and height), in the
 * order front left (the board origin, HOME's corner), front right, back right, back left. They map to the board points
 * (0, 0), (1016, 0), (1016, 762) and (0, 762) mm. See src/board.ts.
 */
export type QuadBoundary = [Point, Point, Point, Point];
export type DetectedObject = { id: string; polygon: Point[]; color: string; fillColor: string };
export type ObjectPosition = { id: string; dx: number; dy: number };

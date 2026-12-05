export type Point = { x: number; y: number };
export type Size = { width: number; height: number };
export type Photo = { uri: string; width: number; height: number };
export type RectBoundary = { cx: number; cy: number; width: number; height: number; rotation: number };
export type DetectedObject = { id: string; polygon: Point[]; centroid: Point; color: string; fillColor: string };
export type ObjectPosition = { id: string; dx: number; dy: number };

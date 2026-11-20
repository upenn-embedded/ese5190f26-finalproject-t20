import { manipulateAsync, SaveFormat } from 'expo-image-manipulator';
import { toByteArray } from 'base64-js';
import { decode } from 'jpeg-js';
import { BOARD_X_MM, BOARD_Y_MM, imageToBoardMap, insideBoard, PlaneMap } from '../board';
import { convexHull } from '../geometry';
import { DetectedObject, Photo, Point, QuadBoundary } from '../types';

const MAX_SIDE = 1600;
const MAX_OBJECTS = 24;
const OBJECT_COLORS = ['#0A84FF', '#30D158', '#FF9F0A', '#BF5AF2', '#64D2FF', '#FF375F'];
// An object counts when its center lies on the board, at least this far inside every edge.
const CENTER_MARGIN_MM = 5;
// The tabletop color comes from the outer band of the board, 12 % of its shorter side wide (about 91 mm).
const COLOR_RING_MM = 0.12 * Math.min(BOARD_X_MM, BOARD_Y_MM);

type Candidate = { area: number; bounds: Bounds; polygon: Point[]; confidence: number };
type Bounds = { minX: number; minY: number; maxX: number; maxY: number };
type RoboflowPoint = { x: number; y: number };
type RoboflowPrediction = { confidence?: number; points?: RoboflowPoint[] };
type PredictionGroup = { image: { width: number; height: number }; predictions: RoboflowPrediction[] };
type SamPrediction = { confidence?: number; masks?: unknown[] };

export async function detectObjects(photo: Photo, boundary: QuadBoundary): Promise<DetectedObject[]> {
  const apiKey = process.env.EXPO_PUBLIC_ROBOFLOW_API_KEY;
  if (!apiKey) throw new Error('Add EXPO_PUBLIC_ROBOFLOW_API_KEY to .env.local, then reload the app.');
  const toBoard = imageToBoardMap(boundary);
  if (!toBoard) throw new Error('The board corners do not form a usable outline. Drag each corner onto its marker.');

  const scale = Math.min(1, MAX_SIDE / Math.max(photo.width, photo.height));
  const resized = await manipulateAsync(
    photo.uri,
    [{ resize: { width: Math.max(1, Math.round(photo.width * scale)) } }],
    { compress: 0.92, format: SaveFormat.JPEG, base64: true },
  );
  if (!resized.base64) throw new Error('The image could not be read.');

  const response = await fetch(`https://serverless.roboflow.com/sam3/concept_segment?api_key=${encodeURIComponent(apiKey)}`, {
    method: 'POST',
    headers: {
      'Content-Type': 'application/json',
    },
    body: JSON.stringify({
      format: 'polygon',
      image: { type: 'base64', value: resized.base64 },
      prompts: [{ type: 'text', text: 'objects on a desk' }],
    }),
  });

  const responseText = await response.text();
  if (!response.ok) throw new Error(apiError(responseText, response.status));
  let result: unknown;
  try {
    result = JSON.parse(responseText);
  } catch {
    throw new Error('The segmentation service returned an unreadable response.');
  }

  const workflowGroups = findPredictionGroups(result);
  const directPredictions = findSamPredictions(result).flatMap(toPolygonPredictions);
  const predictionGroup = [
    ...workflowGroups,
    { image: { width: resized.width, height: resized.height }, predictions: directPredictions },
  ].sort((a, b) => b.predictions.length - a.predictions.length)[0];
  if (!predictionGroup) throw new Error('The workflow did not return polygon predictions. Check that its output includes the segmentation predictions.');

  const source = decode(toByteArray(resized.base64), { useTArray: true, formatAsRGBA: true });
  const tableColor = estimateTableColor(source.data, source.width, source.height, toBoard);
  // The board's area in the photo, in the same normalized units as the object outlines.
  const tableArea = polygonArea(boundary);
  const candidates = predictionGroup.predictions
    .map((prediction) => polygonCandidate(prediction, predictionGroup.image.width, predictionGroup.image.height, toBoard, tableArea))
    .filter((candidate): candidate is Candidate => candidate !== null)
    .sort((a, b) => b.confidence - a.confidence || b.area - a.area)
    .filter((candidate, index, all) => all.slice(0, index).every((kept) => boundsIoU(candidate.bounds, kept.bounds) < 0.82))
    .sort((a, b) => b.area - a.area)
    .slice(0, MAX_OBJECTS);

  return candidates.map((candidate, index) => ({
    id: `object-${index + 1}`,
    polygon: candidate.polygon,
    color: OBJECT_COLORS[index % OBJECT_COLORS.length],
    fillColor: `rgb(${tableColor[0]},${tableColor[1]},${tableColor[2]})`,
  }));
}

function polygonCandidate(prediction: RoboflowPrediction, width: number, height: number, toBoard: PlaneMap, tableArea: number): Candidate | null {
  if (!prediction.points || prediction.points.length < 3 || width <= 0 || height <= 0) return null;
  const coordinatesAreNormalized = prediction.points.every((point) => point.x >= 0 && point.x <= 1.01 && point.y >= 0 && point.y <= 1.01);
  const points = prediction.points.map((point) => ({
    x: coordinatesAreNormalized ? point.x : point.x / width,
    y: coordinatesAreNormalized ? point.y : point.y / height,
  }));
  const center = points.reduce((sum, point) => ({ x: sum.x + point.x, y: sum.y + point.y }), { x: 0, y: 0 });
  center.x /= points.length;
  center.y /= points.length;
  if (!insideBoard(toBoard(center), CENTER_MARGIN_MM)) return null;

  const polygon = convexHull(points);
  if (polygon.length < 3) return null;
  const area = polygonArea(polygon);
  if (area < tableArea * 0.0001 || area > tableArea * 0.8) return null;
  return { area, polygon, bounds: polygonBounds(polygon), confidence: prediction.confidence ?? 0.5 };
}

function findPredictionGroups(value: unknown): PredictionGroup[] {
  if (Array.isArray(value)) {
    return value.flatMap(findPredictionGroups);
  }
  if (!value || typeof value !== 'object') return [];
  const record = value as Record<string, unknown>;
  if (isPredictionGroup(record)) return [record];
  return Object.values(record).flatMap(findPredictionGroups);
}

function isPredictionGroup(value: Record<string, unknown>): value is PredictionGroup & Record<string, unknown> {
  if (!Array.isArray(value.predictions) || !value.image || typeof value.image !== 'object') return false;
  const image = value.image as Record<string, unknown>;
  return typeof image.width === 'number' && typeof image.height === 'number';
}

function findSamPredictions(value: unknown): SamPrediction[] {
  if (Array.isArray(value)) return value.flatMap(findSamPredictions);
  if (!value || typeof value !== 'object') return [];
  const record = value as Record<string, unknown>;
  const matches: SamPrediction[] = [];
  if (Array.isArray(record.predictions)) {
    for (const prediction of record.predictions) {
      if (prediction && typeof prediction === 'object' && Array.isArray((prediction as SamPrediction).masks)) {
        matches.push(prediction as SamPrediction);
      }
    }
  }
  return [...matches, ...Object.values(record).flatMap(findSamPredictions)];
}

function toPolygonPredictions(prediction: SamPrediction): RoboflowPrediction[] {
  return (prediction.masks ?? []).flatMap((mask) => {
    if (!Array.isArray(mask)) return [];
    const points = mask.flatMap((point): RoboflowPoint[] => {
      if (Array.isArray(point) && typeof point[0] === 'number' && typeof point[1] === 'number') {
        return [{ x: point[0], y: point[1] }];
      }
      if (point && typeof point === 'object') {
        const candidate = point as Record<string, unknown>;
        if (typeof candidate.x === 'number' && typeof candidate.y === 'number') return [{ x: candidate.x, y: candidate.y }];
      }
      return [];
    });
    return points.length >= 3 ? [{ points, confidence: prediction.confidence }] : [];
  });
}

function polygonArea(points: Point[]) {
  return Math.abs(points.reduce((sum, point, index) => {
    const next = points[(index + 1) % points.length];
    return sum + point.x * next.y - next.x * point.y;
  }, 0)) / 2;
}

function estimateTableColor(data: Uint8Array, width: number, height: number, toBoard: PlaneMap) {
  const samples: number[][] = [];
  for (let y = 0; y < height; y += 6) for (let x = 0; x < width; x += 6) {
    // Keep samples on the board but outside the board shrunk by COLOR_RING_MM on every side.
    const board = toBoard({ x: x / width, y: y / height });
    if (!insideBoard(board) || insideBoard(board, COLOR_RING_MM)) continue;
    const index = (y * width + x) * 4;
    samples.push([data[index], data[index + 1], data[index + 2]]);
  }
  if (!samples.length) return [32, 33, 36];
  return [0, 1, 2].map((channel) => samples.map((sample) => sample[channel]).sort((a, b) => a - b)[Math.floor(samples.length / 2)]);
}

function polygonBounds(points: Point[]): Bounds {
  return points.reduce((bounds, point) => ({
    minX: Math.min(bounds.minX, point.x), minY: Math.min(bounds.minY, point.y),
    maxX: Math.max(bounds.maxX, point.x), maxY: Math.max(bounds.maxY, point.y),
  }), { minX: Infinity, minY: Infinity, maxX: -Infinity, maxY: -Infinity });
}

function boundsIoU(a: Bounds, b: Bounds) {
  const intersection = Math.max(0, Math.min(a.maxX, b.maxX) - Math.max(a.minX, b.minX)) * Math.max(0, Math.min(a.maxY, b.maxY) - Math.max(a.minY, b.minY));
  const areaA = (a.maxX - a.minX) * (a.maxY - a.minY);
  const areaB = (b.maxX - b.minX) * (b.maxY - b.minY);
  return intersection / Math.max(Number.EPSILON, areaA + areaB - intersection);
}

function apiError(body: string, status: number) {
  try {
    const parsed = JSON.parse(body) as { error?: string | { message?: string }; message?: string };
    if (typeof parsed.error === 'string') return parsed.error;
    return parsed.error?.message ?? parsed.message ?? `Object detection failed (${status}).`;
  } catch {
    return `Object detection failed (${status}).`;
  }
}

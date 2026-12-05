// Finds objects with Roboflow's hosted SAM 3, then drops tape markers, labels on other objects and
// weak results that overlap stronger ones, such as shadows.
import { manipulateAsync, SaveFormat } from 'expo-image-manipulator';
import { toByteArray } from 'base64-js';
import { decode } from 'jpeg-js';
import { boundaryCorners, Bounds, convexHull, pointInBoundary, polygonBounds, polygonCentroid } from '../geometry';
import { DetectedObject, Photo, Point, RectBoundary } from '../types';
import { isMarkerBlue, isMarkerRed } from './tableMarkers';

const COLOR_SAMPLE_MAX_SIDE = 1600;
const CLOUD_SIDE = 1008; // SAM 3 resizes every image to 1008 by 1008, so more pixels add nothing
const CLOUD_MARGIN = 0.03; // of the photo, kept around the table outline in that crop
const CLOUD_TIMEOUT_MS = 20000;
// One request runs every prompt and Roboflow merges overlapping results. Each
// prompt finds things the others miss: on a real overhead photo 'object' found
// a box and a ruler and 'objects on a desk' only the box, while on a drawn test
// table only 'objects seen from above' found all five shapes.
const CLOUD_PROMPTS = ['object', 'objects on a desk', 'objects seen from above'];
const CLOUD_NMS_IOU = 0.5; // results that overlap more than this are one object
// Roboflow's default is 0.5. On a real overhead photo the ruler scored 0.49 to
// 0.54 from shot to shot, while floor debris and a stray piece of tape scored
// at most 0.42.
const CLOUD_MIN_CONFIDENCE = 0.45;
// Below this, a result must stand alone. A shadow next to its object scored
// 0.47 in a test, so a weak result that overlaps a stronger one is dropped.
const ALONE_BELOW = 0.5;
const ALONE_OVERLAP = 0.3; // of the weak result's bounding box
const NESTED_SHARE = 0.8; // of an outline's corners inside a larger one, for a label on a box
const MARKER_AREA = 0.002; // of the table, a smaller detection at a corner is a tape marker
const MAX_OBJECTS = 24;
const OBJECT_COLORS = ['#0A84FF', '#30D158', '#FF9F0A', '#BF5AF2', '#64D2FF', '#FF375F'];

type DetectionCandidate = { area: number; bounds: Bounds; polygon: Point[]; centroid: Point; confidence: number };
type RoboflowPoint = { x: number; y: number };
type RoboflowPrediction = { confidence?: number; points?: RoboflowPoint[] };
type PredictionGroup = { image: { width: number; height: number }; predictions: RoboflowPrediction[] };
type SamPrediction = { confidence?: number; masks?: unknown[] };

export async function detectObjects(photo: Photo, boundary: RectBoundary): Promise<DetectedObject[]> {
  const apiKey = process.env.EXPO_PUBLIC_ROBOFLOW_API_KEY;
  if (!apiKey) throw new Error('Add EXPO_PUBLIC_ROBOFLOW_API_KEY to .env.local, then reload the app.');

  // The upload and the local copy for the tabletop color run at the same time.
  const [predictions, source] = await Promise.all([cloudPredictions(photo, boundary, apiKey), decodedPhoto(photo)]);
  const tableColor = estimateTableColor(source.data, source.width, source.height, boundary);
  const candidates = withoutTapeMarkers(
    toCandidates({ image: { width: 1, height: 1 }, predictions }, boundary),
    source,
    boundary,
  );

  return candidates.map((candidate, index) => ({
    id: `object-${index + 1}`,
    polygon: candidate.polygon,
    centroid: candidate.centroid,
    color: OBJECT_COLORS[index % OBJECT_COLORS.length],
    fillColor: `rgb(${tableColor[0]},${tableColor[1]},${tableColor[2]})`,
  }));
}

async function decodedPhoto(photo: Photo) {
  const scale = Math.min(1, COLOR_SAMPLE_MAX_SIDE / Math.max(photo.width, photo.height));
  const resized = await manipulateAsync(
    photo.uri,
    [{ resize: { width: Math.max(1, Math.round(photo.width * scale)) } }],
    { compress: 0.92, format: SaveFormat.JPEG, base64: true },
  );
  if (!resized.base64) throw new Error('The image could not be read.');
  return decode(toByteArray(resized.base64), { useTArray: true, formatAsRGBA: true });
}

/*
 * Asks Roboflow's SAM 3 for objects in a crop around the table, so objects get
 * more pixels and nothing off the table is found. Returns outlines in
 * coordinates normalized to the whole photo.
 */
async function cloudPredictions(photo: Photo, boundary: RectBoundary, apiKey: string): Promise<RoboflowPrediction[]> {
  const crop = tableCrop(photo, boundary);
  const fit = Math.min(1, CLOUD_SIDE / Math.max(crop.width, crop.height));
  const sent = await manipulateAsync(
    photo.uri,
    [{ crop }, { resize: { width: Math.max(1, Math.round(crop.width * fit)) } }],
    { compress: 0.9, format: SaveFormat.JPEG, base64: true },
  );
  if (!sent.base64) throw new Error('The image could not be read.');

  const controller = new AbortController();
  const timer = setTimeout(() => controller.abort(), CLOUD_TIMEOUT_MS);
  let response: Response;
  let responseText: string;
  try {
    response = await fetch('https://serverless.roboflow.com/sam3/concept_segment', {
      method: 'POST',
      headers: {
        'Content-Type': 'application/json',
        Authorization: `Bearer ${apiKey}`,
      },
      body: JSON.stringify({
        format: 'polygon',
        image: { type: 'base64', value: sent.base64 },
        prompts: CLOUD_PROMPTS.map((text) => ({ type: 'text', text })),
        nms_iou_threshold: CLOUD_NMS_IOU,
        output_prob_thresh: CLOUD_MIN_CONFIDENCE,
      }),
      signal: controller.signal,
    });
    responseText = await response.text();
  } catch (error) {
    if (controller.signal.aborted) throw new Error('Object detection timed out. Check the network and try again.');
    throw error;
  } finally {
    clearTimeout(timer);
  }
  if (!response.ok) throw new Error(apiError(responseText, response.status));
  let result: unknown;
  try {
    result = JSON.parse(responseText);
  } catch {
    throw new Error('The segmentation service returned an unreadable response.');
  }

  const workflowGroups = findPredictionGroups(result);
  const directPredictions = findSamPredictions(result).flatMap(toPolygonPredictions);
  const group = [
    ...workflowGroups,
    { image: { width: sent.width, height: sent.height }, predictions: directPredictions },
  ].sort((a, b) => b.predictions.length - a.predictions.length)[0];
  if (!group || group.image.width <= 0 || group.image.height <= 0) return [];

  // Back from the crop's pixels to the whole photo, normalized.
  return group.predictions.flatMap((prediction) => {
    if (!prediction.points || prediction.points.length < 3) return [];
    const normalized = prediction.points.every(
      (point) => point.x >= 0 && point.x <= 1.01 && point.y >= 0 && point.y <= 1.01,
    );
    const points = prediction.points.map((point) => ({
      x: (crop.originX + (normalized ? point.x : point.x / group.image.width) * crop.width) / photo.width,
      y: (crop.originY + (normalized ? point.y : point.y / group.image.height) * crop.height) / photo.height,
    }));
    return [{ points, confidence: prediction.confidence }];
  });
}

/* The table outline's bounding box in photo pixels, with a margin, inside the photo. */
function tableCrop(photo: Photo, boundary: RectBoundary) {
  const corners = boundaryCorners(boundary, photo.height / photo.width);
  const clampUnit = (value: number) => Math.min(1, Math.max(0, value));
  const minX = clampUnit(Math.min(...corners.map((p) => p.x)) - CLOUD_MARGIN),
    maxX = clampUnit(Math.max(...corners.map((p) => p.x)) + CLOUD_MARGIN);
  const minY = clampUnit(Math.min(...corners.map((p) => p.y)) - CLOUD_MARGIN),
    maxY = clampUnit(Math.max(...corners.map((p) => p.y)) + CLOUD_MARGIN);
  const originX = Math.floor(minX * photo.width),
    originY = Math.floor(minY * photo.height);
  const width = Math.max(1, Math.min(photo.width - originX, Math.ceil(maxX * photo.width) - originX));
  const height = Math.max(1, Math.min(photo.height - originY, Math.ceil(maxY * photo.height) - originY));
  return { originX, originY, width, height };
}

/* Drops detections at a table corner that are small or mostly marker colored, which are the tape markers. */
function withoutTapeMarkers(
  candidates: DetectionCandidate[],
  image: { data: Uint8Array; width: number; height: number },
  boundary: RectBoundary,
) {
  const aspect = image.height / image.width;
  const corners = boundaryCorners(boundary, aspect);
  const reach = Math.min(boundary.width, boundary.height * aspect) * 0.1;
  return candidates.filter((candidate) => {
    const nearCorner = corners.some(
      (corner) => Math.hypot(candidate.centroid.x - corner.x, (candidate.centroid.y - corner.y) * aspect) < reach,
    );
    if (!nearCorner) return true;
    if (candidate.area < MARKER_AREA * boundary.width * boundary.height) return false;
    let inside = 0,
      marker = 0;
    const { minX, minY, maxX, maxY } = candidate.bounds;
    const step = Math.max(1, Math.round((Math.max(maxX - minX, maxY - minY) * image.width) / 40));
    for (let y = Math.floor(minY * image.height); y <= Math.ceil(maxY * image.height); y += step) {
      for (let x = Math.floor(minX * image.width); x <= Math.ceil(maxX * image.width); x += step) {
        if (x < 0 || y < 0 || x >= image.width || y >= image.height) continue;
        if (!insidePolygon({ x: x / image.width, y: y / image.height }, candidate.polygon)) continue;
        const offset = (y * image.width + x) * 4;
        const r = image.data[offset],
          g = image.data[offset + 1],
          b = image.data[offset + 2];
        inside++;
        if (isMarkerBlue(r, g, b) || isMarkerRed(r, g, b)) marker++;
      }
    }
    return inside === 0 || marker < inside * 0.4;
  });
}

/* True when most of a smaller outline's corners are inside a larger one, like a label on a box. */
function nestedIn(small: Point[], large: Point[]) {
  const inside = small.filter((point) => insidePolygon(point, large)).length;
  return inside >= NESTED_SHARE * small.length;
}

function insidePolygon(point: Point, polygon: Point[]) {
  let inside = false;
  for (let i = 0, j = polygon.length - 1; i < polygon.length; j = i++) {
    const a = polygon[i],
      b = polygon[j];
    if (a.y > point.y !== b.y > point.y && point.x < ((b.x - a.x) * (point.y - a.y)) / (b.y - a.y) + a.x)
      inside = !inside;
  }
  return inside;
}

function toCandidates(group: PredictionGroup, boundary: RectBoundary): DetectionCandidate[] {
  return group.predictions
    .map((prediction) => polygonCandidate(prediction, group.image.width, group.image.height, boundary))
    .filter((candidate): candidate is DetectionCandidate => candidate !== null)
    .sort((a, b) => b.confidence - a.confidence || b.area - a.area)
    .filter((candidate, index, all) =>
      all.slice(0, index).every((kept) => boundsIoU(candidate.bounds, kept.bounds) < 0.82),
    )
    .sort((a, b) => b.area - a.area)
    .filter((candidate, index, all) =>
      all.slice(0, index).every((larger) => !nestedIn(candidate.polygon, larger.polygon)),
    )
    .filter(
      (candidate, _, all) =>
        candidate.confidence >= ALONE_BELOW ||
        all.every(
          (other) =>
            other.confidence <= candidate.confidence || overlapShare(candidate.bounds, other.bounds) < ALONE_OVERLAP,
        ),
    )
    .slice(0, MAX_OBJECTS);
}

function polygonCandidate(
  prediction: RoboflowPrediction,
  width: number,
  height: number,
  boundary: RectBoundary,
): DetectionCandidate | null {
  if (!prediction.points || prediction.points.length < 3 || width <= 0 || height <= 0) return null;
  const aspect = height / width;
  const coordinatesAreNormalized = prediction.points.every(
    (point) => point.x >= 0 && point.x <= 1.01 && point.y >= 0 && point.y <= 1.01,
  );
  const points = prediction.points.map((point) => ({
    x: coordinatesAreNormalized ? point.x : point.x / width,
    y: coordinatesAreNormalized ? point.y : point.y / height,
  }));
  const center = polygonCentroid(points);
  if (!pointInBoundary(center, boundary, 0.004, aspect)) return null;

  const polygon = convexHull(points);
  if (polygon.length < 3) return null;
  const area = polygonArea(polygon);
  const tableArea = boundary.width * boundary.height;
  if (area < tableArea * 0.0001 || area > tableArea * 0.8) return null;
  return { area, polygon, centroid: center, bounds: polygonBounds(polygon), confidence: prediction.confidence ?? 0.5 };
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
        if (typeof candidate.x === 'number' && typeof candidate.y === 'number')
          return [{ x: candidate.x, y: candidate.y }];
      }
      return [];
    });
    return points.length >= 3 ? [{ points, confidence: prediction.confidence }] : [];
  });
}

function polygonArea(points: Point[]) {
  return (
    Math.abs(
      points.reduce((sum, point, index) => {
        const next = points[(index + 1) % points.length];
        return sum + point.x * next.y - next.x * point.y;
      }, 0),
    ) / 2
  );
}

function estimateTableColor(data: Uint8Array, width: number, height: number, boundary: RectBoundary) {
  const samples: number[][] = [];
  const aspect = height / width;
  const inset = Math.min(boundary.width, boundary.height * aspect) * 0.12;
  for (let y = 0; y < height; y += 6)
    for (let x = 0; x < width; x += 6) {
      const point = { x: x / width, y: y / height };
      if (!pointInBoundary(point, boundary, 0, aspect) || pointInBoundary(point, boundary, inset, aspect)) continue;
      const index = (y * width + x) * 4;
      samples.push([data[index], data[index + 1], data[index + 2]]);
    }
  if (!samples.length) return [32, 33, 36];
  return [0, 1, 2].map(
    (channel) => samples.map((sample) => sample[channel]).sort((a, b) => a - b)[Math.floor(samples.length / 2)],
  );
}

/* How much of a's bounding box lies inside b's. */
function overlapShare(a: Bounds, b: Bounds) {
  const intersection =
    Math.max(0, Math.min(a.maxX, b.maxX) - Math.max(a.minX, b.minX)) *
    Math.max(0, Math.min(a.maxY, b.maxY) - Math.max(a.minY, b.minY));
  return intersection / Math.max(Number.EPSILON, (a.maxX - a.minX) * (a.maxY - a.minY));
}

function boundsIoU(a: Bounds, b: Bounds) {
  const intersection =
    Math.max(0, Math.min(a.maxX, b.maxX) - Math.max(a.minX, b.minX)) *
    Math.max(0, Math.min(a.maxY, b.maxY) - Math.max(a.minY, b.minY));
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

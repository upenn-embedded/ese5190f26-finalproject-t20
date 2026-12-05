// Finds the table outline from colored tape markers: three blue corners and a red one at the bottom right.
import { toByteArray } from 'base64-js';
import { manipulateAsync, SaveFormat } from 'expo-image-manipulator';
import { decode } from 'jpeg-js';
import { distance } from '../geometry';
import { Photo, Point, RectBoundary } from '../types';

const MARKER_SCAN_MAX_SIDE = 1200; // small tape pieces need the pixels
type Marker = Point & { area: number };

// This is the only marker-specific entry point used by the app. A different
// marker design can replace this detector without changing the boundary UI.
export async function detectTableBoundary(photo: Photo): Promise<RectBoundary | null> {
  const scale = Math.min(1, MARKER_SCAN_MAX_SIDE / Math.max(photo.width, photo.height));
  const resized = await manipulateAsync(
    photo.uri,
    [{ resize: { width: Math.max(1, Math.round(photo.width * scale)) } }],
    { compress: 0.9, format: SaveFormat.JPEG, base64: true },
  );
  if (!resized.base64) return null;
  const image = decode(toByteArray(resized.base64), { useTArray: true, formatAsRGBA: true });
  return findTableMarkerBoundary(image.data, image.width, image.height);
}

// Pixel detection is kept separate from image loading so it can be checked
// against sample photos and replaced when the physical markers change.
export function findTableMarkerBoundary(data: Uint8Array, width: number, height: number): RectBoundary | null {
  if (width <= 0 || height <= 0 || data.length < width * height * 4) return null;
  const blueMask = new Uint8Array(width * height);
  const redMask = new Uint8Array(width * height);
  for (let index = 0; index < blueMask.length; index++) {
    const offset = index * 4;
    const r = data[offset],
      g = data[offset + 1],
      b = data[offset + 2];
    if (isMarkerBlue(r, g, b)) blueMask[index] = 1;
    if (isMarkerRed(r, g, b)) redMask[index] = 1;
  }

  const blueMarkers = findMarkerPatches(blueMask, width, height);
  const redMarkers = findMarkerPatches(redMask, width, height);
  const corners = chooseFourCorners(blueMarkers, redMarkers, width, height);
  if (!corners) return null;
  return rectangleFromCorners(corners, width, height);
}

function findMarkerPatches(mask: Uint8Array, width: number, height: number): Marker[] {
  const visited = new Uint8Array(mask.length);
  const minArea = Math.max(8, width * height * 0.00003);
  const maxArea = width * height * 0.02;
  const patches: Marker[] = [];
  for (let start = 0; start < mask.length; start++) {
    if (!mask[start] || visited[start]) continue;
    const stack = [start];
    visited[start] = 1;
    let area = 0,
      sumX = 0,
      sumY = 0;
    let minX = width,
      minY = height,
      maxX = 0,
      maxY = 0;
    while (stack.length) {
      const index = stack.pop()!;
      const x = index % width,
        y = Math.floor(index / width);
      area++;
      sumX += x;
      sumY += y;
      minX = Math.min(minX, x);
      maxX = Math.max(maxX, x);
      minY = Math.min(minY, y);
      maxY = Math.max(maxY, y);
      for (const neighbor of [index - 1, index + 1, index - width, index + width]) {
        if (neighbor < 0 || neighbor >= mask.length || visited[neighbor] || !mask[neighbor]) continue;
        if (Math.abs((neighbor % width) - x) + Math.abs(Math.floor(neighbor / width) - y) !== 1) continue;
        visited[neighbor] = 1;
        stack.push(neighbor);
      }
    }
    const patchWidth = maxX - minX + 1,
      patchHeight = maxY - minY + 1;
    const aspect = patchWidth / patchHeight;
    if (
      area >= minArea &&
      area <= maxArea &&
      aspect >= 0.4 &&
      aspect <= 2.5 &&
      area / (patchWidth * patchHeight) >= 0.35
    ) {
      patches.push({ x: sumX / area, y: sumY / area, area });
    }
  }
  return patches.sort((a, b) => b.area - a.area).slice(0, 16);
}

function chooseFourCorners(blueMarkers: Marker[], redMarkers: Marker[], width: number, height: number): Point[] | null {
  let best: Point[] | null = null;
  let bestScore = 0;
  for (const red of redMarkers) {
    for (let a = 0; a < blueMarkers.length - 2; a++)
      for (let b = a + 1; b < blueMarkers.length - 1; b++) {
        for (let c = b + 1; c < blueMarkers.length; c++) {
          const group = [blueMarkers[a], blueMarkers[b], blueMarkers[c], red];
          const center = {
            x: group.reduce((sum, p) => sum + p.x, 0) / 4,
            y: group.reduce((sum, p) => sum + p.y, 0) / 4,
          };
          const ordered = group.sort(
            (p, q) => Math.atan2(p.y - center.y, p.x - center.x) - Math.atan2(q.y - center.y, q.x - center.x),
          );
          const first = (ordered.indexOf(red) + 2) % 4;
          const corners = [...ordered.slice(first), ...ordered.slice(0, first)]; // TL, TR, BR, BL
          const sides = corners.map((p, index) => distance(p, corners[(index + 1) % 4]));
          if (Math.min(...sides) < Math.min(width, height) * 0.15) continue;
          const area =
            Math.abs(
              corners.reduce((sum, p, index) => {
                const next = corners[(index + 1) % 4];
                return sum + p.x * next.y - next.x * p.y;
              }, 0),
            ) / 2;
          if (area < width * height * 0.08) continue;
          const oppositeRatio =
            ((Math.min(sides[0], sides[2]) / Math.max(sides[0], sides[2])) * Math.min(sides[1], sides[3])) /
            Math.max(sides[1], sides[3]);
          const top = { x: corners[1].x - corners[0].x, y: corners[1].y - corners[0].y };
          const left = { x: corners[3].x - corners[0].x, y: corners[3].y - corners[0].y };
          const perpendicular = 1 - Math.abs(top.x * left.x + top.y * left.y) / (sides[0] * sides[3]);
          const markerSimilarity = Math.min(...group.map((p) => p.area)) / Math.max(...group.map((p) => p.area));
          if (oppositeRatio < 0.55 || perpendicular < 0.65 || markerSimilarity < 0.25) continue;
          const score = area * oppositeRatio * perpendicular * markerSimilarity;
          if (score > bestScore) {
            best = corners;
            bestScore = score;
          }
        }
      }
  }
  return best;
}

function rectangleFromCorners(
  [topLeft, topRight, bottomRight, bottomLeft]: Point[],
  width: number,
  height: number,
): RectBoundary {
  const top = {
    x: (topRight.x - topLeft.x + bottomRight.x - bottomLeft.x) / 2,
    y: (topRight.y - topLeft.y + bottomRight.y - bottomLeft.y) / 2,
  };
  const side = {
    x: (bottomLeft.x - topLeft.x + bottomRight.x - topRight.x) / 2,
    y: (bottomLeft.y - topLeft.y + bottomRight.y - topRight.y) / 2,
  };
  const rotation = Math.atan2(top.y, top.x);
  const horizontal = { x: Math.cos(rotation), y: Math.sin(rotation) };
  const vertical = { x: -horizontal.y, y: horizontal.x };
  return {
    cx: (topLeft.x + topRight.x + bottomRight.x + bottomLeft.x) / (4 * width),
    cy: (topLeft.y + topRight.y + bottomRight.y + bottomLeft.y) / (4 * height),
    width: (top.x * horizontal.x + top.y * horizontal.y) / width,
    height: Math.abs(side.x * vertical.x + side.y * vertical.y) / height,
    rotation,
  };
}

/*
 * Blue painter's tape. Blue must clearly beat both red and green, which keeps
 * out the gray floor, white or wood tables, shadows and brown boxes. Measured
 * on a real photo: tape (76, 101, 133) on a floor of (136, 134, 133).
 */
export function isMarkerBlue(r: number, g: number, b: number) {
  return b > 70 && b - r > 35 && b - Math.max(r, g) > 18;
}

export function isMarkerRed(r: number, g: number, b: number) {
  // The red tape can look dark in a phone photo; green and blue stay close together.
  return r > 60 && r - g > 25 && r - b > 25 && Math.abs(g - b) < 20 && r > Math.max(g, b) * 1.35;
}

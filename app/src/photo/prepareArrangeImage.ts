// Builds the arrange image. From here on, object coordinates are fractions of the straightened table,
// with x along its length and y along its width.
import { ImageManipulator, SaveFormat } from 'expo-image-manipulator';
import { DetectedObject, Photo, Point, RectBoundary } from '../types';

type CropGeometry = { originX: number; originY: number; width: number; height: number; rotation: number };

/** Straighten and crop the selected rectangle, then map object outlines into it. */
export async function prepareArrangeImage(photo: Photo, boundary: RectBoundary, objects: DetectedObject[]) {
  const rotation = -boundary.rotation;
  const rotateContext = ImageManipulator.manipulate(photo.uri);
  const rotated = await rotateContext.rotate((rotation * 180) / Math.PI).renderAsync();
  try {
    const crop = getCropGeometry(photo, boundary, rotated.width, rotated.height);
    const cropContext = ImageManipulator.manipulate(rotated);
    try {
      const image = await cropContext
        .crop({ originX: crop.originX, originY: crop.originY, width: crop.width, height: crop.height })
        .renderAsync();
      try {
        const saved = await image.saveAsync({ format: SaveFormat.JPEG, compress: 0.95 });
        const mappedObjects = objects.flatMap((object) => {
          const polygon = clipToUnitSquare(
            object.polygon.map((point) => mapPoint(point, photo, crop, rotated.width, rotated.height)),
          );
          const centroid = mapPoint(object.centroid, photo, crop, rotated.width, rotated.height);
          return polygon.length >= 3 ? [{ ...object, polygon, centroid }] : [];
        });
        return { photo: { uri: saved.uri, width: saved.width, height: saved.height }, objects: mappedObjects };
      } finally {
        image.release();
      }
    } finally {
      cropContext.release();
    }
  } finally {
    rotated.release();
    rotateContext.release();
  }
}

export function getCropGeometry(
  photo: Photo,
  boundary: RectBoundary,
  rotatedWidth: number,
  rotatedHeight: number,
): CropGeometry {
  const rotation = -boundary.rotation;
  const dx = (boundary.cx - 0.5) * photo.width;
  const dy = (boundary.cy - 0.5) * photo.height;
  const centerX = rotatedWidth / 2 + dx * Math.cos(rotation) - dy * Math.sin(rotation);
  const centerY = rotatedHeight / 2 + dx * Math.sin(rotation) + dy * Math.cos(rotation);
  const width = Math.round(boundary.width * photo.width);
  const height = Math.round(boundary.height * photo.height);
  const originX = Math.round(centerX - width / 2);
  const originY = Math.round(centerY - height / 2);
  if (
    width < 1 ||
    height < 1 ||
    originX < -1 ||
    originY < -1 ||
    originX + width > rotatedWidth + 1 ||
    originY + height > rotatedHeight + 1
  ) {
    throw new Error('The selected rectangle extends outside the photo. Move its handles inside and try again.');
  }
  const safeOriginX = Math.max(0, originX),
    safeOriginY = Math.max(0, originY);
  if (safeOriginX + width > rotatedWidth || safeOriginY + height > rotatedHeight) {
    throw new Error('The selected rectangle extends outside the photo. Move its handles inside and try again.');
  }
  return { originX: safeOriginX, originY: safeOriginY, width, height, rotation };
}

function mapPoint(point: Point, photo: Photo, crop: CropGeometry, rotatedWidth: number, rotatedHeight: number): Point {
  const dx = (point.x - 0.5) * photo.width;
  const dy = (point.y - 0.5) * photo.height;
  const rotatedX = rotatedWidth / 2 + dx * Math.cos(crop.rotation) - dy * Math.sin(crop.rotation);
  const rotatedY = rotatedHeight / 2 + dx * Math.sin(crop.rotation) + dy * Math.cos(crop.rotation);
  return { x: (rotatedX - crop.originX) / crop.width, y: (rotatedY - crop.originY) / crop.height };
}

function clipToUnitSquare(points: Point[]): Point[] {
  let clipped = points;
  const edges: { inside: (point: Point) => boolean; intersect: (a: Point, b: Point) => Point }[] = [
    { inside: (p) => p.x >= 0, intersect: (a, b) => ({ x: 0, y: a.y + ((b.y - a.y) * (0 - a.x)) / (b.x - a.x) }) },
    { inside: (p) => p.x <= 1, intersect: (a, b) => ({ x: 1, y: a.y + ((b.y - a.y) * (1 - a.x)) / (b.x - a.x) }) },
    { inside: (p) => p.y >= 0, intersect: (a, b) => ({ x: a.x + ((b.x - a.x) * (0 - a.y)) / (b.y - a.y), y: 0 }) },
    { inside: (p) => p.y <= 1, intersect: (a, b) => ({ x: a.x + ((b.x - a.x) * (1 - a.y)) / (b.y - a.y), y: 1 }) },
  ];
  for (const edge of edges) {
    const input = clipped;
    clipped = [];
    for (let index = 0; index < input.length; index++) {
      const a = input[index],
        b = input[(index + 1) % input.length];
      const aInside = edge.inside(a),
        bInside = edge.inside(b);
      if (aInside) clipped.push(a);
      if (aInside !== bInside) clipped.push(edge.intersect(a, b));
    }
  }
  return clipped;
}

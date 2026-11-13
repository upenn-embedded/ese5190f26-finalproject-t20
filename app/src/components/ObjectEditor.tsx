/* eslint-disable react-hooks/refs -- PanResponder callbacks access refs only after touch events, never during render. */
import * as Haptics from 'expo-haptics';
import { forwardRef, useEffect, useImperativeHandle, useMemo, useRef, useState } from 'react';
import { Animated, Easing, PanResponder, StyleSheet, View } from 'react-native';
import Svg, { Circle, ClipPath, Defs, Image as SvgImage, Line, Polygon } from 'react-native-svg';
import { boundaryCorners, pointInBoundary, polygonsOverlap } from '../geometry';
import { DetectedObject, ObjectPosition, Photo, Point, RectBoundary } from '../types';

export type ObjectEditorHandle = { undo: () => void; redo: () => void; reset: () => void; canUndo: boolean; canRedo: boolean };
type Props = { photo: Photo; boundary: RectBoundary; objects: DetectedObject[]; width: number; height: number; onHistoryChange?: (state: { canUndo: boolean; canRedo: boolean }) => void };
const AnimatedLine = Animated.createAnimatedComponent(Line);

export const ObjectEditor = forwardRef<ObjectEditorHandle, Props>(function ObjectEditor({ photo, boundary, objects, width, height, onHistoryChange }, ref) {
  const initial = useMemo(() => objects.map((o) => ({ id: o.id, dx: 0, dy: 0 })), [objects]);
  const [positions, setPositions] = useState<ObjectPosition[]>(initial);
  const [preview, setPreview] = useState<{ id: string; dx: number; dy: number; valid: boolean } | null>(null);
  const history = useRef<ObjectPosition[][]>([initial]);
  const historyIndex = useRef(0);
  const boundaryPoints = pointsString(boundaryCorners(boundary, height / width), width, height);
  const gridLines = boundaryGridLines(boundary, height / width);
  const dashOffset = useRef(new Animated.Value(0)).current;

  useEffect(() => {
    const animation = Animated.loop(Animated.timing(dashOffset, {
      toValue: -14,
      duration: 650,
      easing: Easing.linear,
      useNativeDriver: false,
      isInteraction: false,
    }));
    animation.start();
    return () => animation.stop();
  }, [dashOffset]);

  const notify = () => onHistoryChange?.({ canUndo: historyIndex.current > 0, canRedo: historyIndex.current < history.current.length - 1 });
  const applyHistory = (index: number) => { historyIndex.current = index; setPositions(history.current[index].map((p) => ({ ...p }))); setTimeout(notify, 0); };
  const reset = () => { const next = initial.map((p) => ({ ...p })); commit(next); };
  const commit = (next: ObjectPosition[]) => {
    history.current = history.current.slice(0, historyIndex.current + 1).concat([next.map((p) => ({ ...p }))]);
    historyIndex.current += 1; setPositions(next); setTimeout(notify, 0);
  };
  useImperativeHandle(ref, () => ({ undo: () => historyIndex.current > 0 && applyHistory(historyIndex.current - 1), redo: () => historyIndex.current < history.current.length - 1 && applyHistory(historyIndex.current + 1), reset, canUndo: historyIndex.current > 0, canRedo: historyIndex.current < history.current.length - 1 }));

  const getSavedPosition = (id: string) => positions.find((p) => p.id === id) ?? { id, dx: 0, dy: 0 };
  const getPosition = (id: string) => {
    const saved = getSavedPosition(id);
    return preview?.id === id ? { ...saved, dx: preview.dx, dy: preview.dy } : saved;
  };
  const movedPolygon = (object: DetectedObject, dx: number, dy: number) => object.polygon.map((p) => ({ x: p.x + dx, y: p.y + dy }));
  const isValid = (id: string, dx: number, dy: number) => {
    const object = objects.find((o) => o.id === id)!;
    const polygon = movedPolygon(object, dx, dy);
    if (polygon.some((p) => !pointInBoundary(p, boundary, 0.002, height / width))) return false;
    return objects.every((other) => {
      if (other.id === id) return true;
      const otherPosition = getPosition(other.id);
      return !polygonsOverlap(polygon, movedPolygon(other, otherPosition.dx, otherPosition.dy));
    });
  };
  const finishDrag = (id: string, dx: number, dy: number, valid: boolean) => {
    setPreview(null);
    const next = positions.map((p) => p.id === id ? { ...p, dx, dy } : p);
    commit(next);
    if (valid) Haptics.impactAsync(Haptics.ImpactFeedbackStyle.Light);
    else Haptics.notificationAsync(Haptics.NotificationFeedbackType.Error);
  };

  return <View style={StyleSheet.absoluteFill}>
    <Svg pointerEvents="none" width={width} height={height} style={StyleSheet.absoluteFill}>
      <SvgImage href={{ uri: photo.uri }} x={0} y={0} width={width} height={height} preserveAspectRatio="none" />
      {objects.map((object) => <Polygon key={`fill-${object.id}`} points={pointsString(object.polygon, width, height)} fill={object.fillColor} />)}
      <Defs>
        <ClipPath id="table-boundary-clip"><Polygon points={boundaryPoints} /></ClipPath>
        {objects.map((object) => { const p = getPosition(object.id); return <ClipPath id={`clip-${object.id}`} key={object.id}><Polygon points={pointsString(movedPolygon(object, p.dx, p.dy), width, height)} /></ClipPath>; })}
      </Defs>
      {objects.map((object) => { const p = getPosition(object.id); return <SvgImage key={`image-${object.id}`} href={{ uri: photo.uri }} x={p.dx * width} y={p.dy * height} width={width} height={height} preserveAspectRatio="none" clipPath={`url(#clip-${object.id})`} />; })}
      {gridLines.map((line, index) => <Line key={`grid-${index}`} x1={line.start.x * width} y1={line.start.y * height} x2={line.end.x * width} y2={line.end.y * height} stroke="rgba(255,255,255,0.42)" strokeWidth={1} clipPath="url(#table-boundary-clip)" />)}
      {objects.map((object) => {
        const position = getPosition(object.id);
        if (Math.abs(position.dx) + Math.abs(position.dy) < 0.0005) return null;
        const origin = polygonCentroid(object.polygon);
        return <AnimatedLine key={`movement-${object.id}`} x1={origin.x * width} y1={origin.y * height} x2={(origin.x + position.dx) * width} y2={(origin.y + position.dy) * height} stroke="#FFFFFF" strokeWidth={3} strokeDasharray="8 6" strokeDashoffset={dashOffset} />;
      })}
      {objects.map((object) => {
        const position = getPosition(object.id);
        const active = preview?.id === object.id;
        const valid = active ? preview.valid : isValid(object.id, position.dx, position.dy);
        return <Polygon key={`outline-${object.id}`} points={pointsString(movedPolygon(object, position.dx, position.dy), width, height)} fill={valid ? (active ? 'rgba(48,209,88,0.13)' : 'rgba(10,132,255,0.07)') : 'rgba(255,69,58,0.18)'} stroke={valid ? (active ? '#30D158' : object.color) : '#FF453A'} strokeWidth={active || !valid ? 3 : 2} />;
      })}
      {objects.map((object) => {
        const position = getPosition(object.id);
        const centroid = polygonCentroid(object.polygon);
        return <Circle key={`centroid-${object.id}`} cx={(centroid.x + position.dx) * width} cy={(centroid.y + position.dy) * height} r={5} fill={object.color} stroke="#FFFFFF" strokeWidth={2} />;
      })}
      <Polygon points={boundaryPoints} fill="none" stroke="rgba(0,0,0,0.5)" strokeWidth={4} />
      <Polygon points={boundaryPoints} fill="none" stroke="#FFFFFF" strokeWidth={2} />
    </Svg>
    {objects.map((object) => <DragTarget key={object.id} object={object} position={getSavedPosition(object.id)} width={width} height={height}
      onStart={() => Haptics.selectionAsync()}
      onMove={(dx, dy) => setPreview({ id: object.id, dx, dy, valid: isValid(object.id, dx, dy) })}
      onEnd={(dx, dy) => finishDrag(object.id, dx, dy, isValid(object.id, dx, dy))} />)}
  </View>;
});

function DragTarget({ object, position, width, height, onStart, onMove, onEnd }: { object: DetectedObject; position: ObjectPosition; width: number; height: number; onStart: () => void; onMove: (dx: number, dy: number) => void; onEnd: (dx: number, dy: number) => void }) {
  const start = useRef(position);
  const current = useRef({ position, width, height, onStart, onMove, onEnd });
  current.current = { position, width, height, onStart, onMove, onEnd };
  const bounds = polygonBounds(object.polygon);
  const responder = useMemo(() => PanResponder.create({
    onStartShouldSetPanResponder: () => true,
    onMoveShouldSetPanResponder: () => true,
    onPanResponderGrant: () => {
      start.current = current.current.position;
      current.current.onStart();
    },
    onPanResponderMove: (_, gesture) => current.current.onMove(start.current.dx + gesture.dx / current.current.width, start.current.dy + gesture.dy / current.current.height),
    onPanResponderRelease: (_, gesture) => current.current.onEnd(start.current.dx + gesture.dx / current.current.width, start.current.dy + gesture.dy / current.current.height),
    onPanResponderTerminate: (_, gesture) => current.current.onEnd(start.current.dx + gesture.dx / current.current.width, start.current.dy + gesture.dy / current.current.height),
  }), []);
  return <View {...responder.panHandlers} style={{ position: 'absolute', left: (bounds.minX + position.dx) * width - 8, top: (bounds.minY + position.dy) * height - 8, width: (bounds.maxX - bounds.minX) * width + 16, height: (bounds.maxY - bounds.minY) * height + 16 }} />;
}

function pointsString(points: Point[], width: number, height: number) { return points.map((p) => `${p.x * width},${p.y * height}`).join(' '); }
function polygonBounds(points: Point[]) { return points.reduce((b, p) => ({ minX: Math.min(b.minX, p.x), minY: Math.min(b.minY, p.y), maxX: Math.max(b.maxX, p.x), maxY: Math.max(b.maxY, p.y) }), { minX: Infinity, minY: Infinity, maxX: -Infinity, maxY: -Infinity }); }

function boundaryGridLines(boundary: RectBoundary, aspect: number) {
  const lines: { start: Point; end: Point }[] = [];
  const transform = (x: number, y: number): Point => {
    const c = Math.cos(boundary.rotation), s = Math.sin(boundary.rotation);
    return { x: boundary.cx + x * c - y * s, y: boundary.cy + (x * s + y * c) / aspect };
  };
  const halfWidth = boundary.width / 2;
  const halfHeight = boundary.height * aspect / 2;
  for (let index = 1; index < 10; index++) {
    const x = -halfWidth + boundary.width * index / 10;
    const y = -halfHeight + boundary.height * aspect * index / 10;
    lines.push({ start: transform(x, -halfHeight), end: transform(x, halfHeight) });
    lines.push({ start: transform(-halfWidth, y), end: transform(halfWidth, y) });
  }
  return lines;
}

function polygonCentroid(points: Point[]): Point {
  let crossSum = 0, xSum = 0, ySum = 0;
  for (let index = 0; index < points.length; index++) {
    const point = points[index], next = points[(index + 1) % points.length];
    const cross = point.x * next.y - next.x * point.y;
    crossSum += cross;
    xSum += (point.x + next.x) * cross;
    ySum += (point.y + next.y) * cross;
  }
  if (Math.abs(crossSum) < Number.EPSILON) {
    return points.reduce((sum, point) => ({ x: sum.x + point.x / points.length, y: sum.y + point.y / points.length }), { x: 0, y: 0 });
  }
  return { x: xSum / (3 * crossSum), y: ySum / (3 * crossSum) };
}

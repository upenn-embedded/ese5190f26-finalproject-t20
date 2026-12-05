// Table view shared by the arrange, planning and preview steps. In arrange, objects are dragged with
// undo and redo. Planning and preview reuse it read only to draw the robot and its routes.
/* eslint-disable react-hooks/refs -- PanResponder callbacks access refs only after touch events, never during render. */
import * as Haptics from 'expo-haptics';
import { Fragment, forwardRef, useEffect, useImperativeHandle, useMemo, useRef, useState } from 'react';
import { Animated, Easing, PanResponder, StyleSheet, View } from 'react-native';
import Svg, { Circle, ClipPath, Defs, Image as SvgImage, Line, Polygon, Polyline, Rect } from 'react-native-svg';
import { CELL_SIDE, TABLE_LENGTH, TABLE_WIDTH } from '../constants';
import { GridRun } from '../planning/configurationGrid';
import { boundaryCorners, pointInBoundary, polygonBounds, polygonsOverlap } from '../geometry';
import { PlannedRoute, RobotWaypoint } from '../planning/planTypes';
import { PreviewRouteTrace } from '../planning/previewTimeline';
import { robotFootprint } from '../planning/robotGeometry';
import { tableAxes } from '../tableCoordinates';
import { DetectedObject, ObjectPosition, Photo, Point, RectBoundary } from '../types';

export type ObjectEditorHandle = {
  undo: () => void;
  redo: () => void;
  reset: () => void;
  removeObject: (id: string) => void;
  canUndo: boolean;
  canRedo: boolean;
};
type Props = {
  photo: Photo;
  boundary: RectBoundary;
  objects: DetectedObject[];
  width: number;
  height: number;
  readOnly?: boolean;
  robotPose?: RobotWaypoint;
  routePreview?: { positions: ObjectPosition[]; routes: PreviewRouteTrace[] };
  selectedObjectId?: string | null;
  completedObjectIds?: string[];
  plannerBoundaryBlockedIds?: string[];
  blockedGridRuns?: GridRun[];
  plannedRoute?: PlannedRoute | null;
  onHistoryChange?: (state: { canUndo: boolean; canRedo: boolean }) => void;
  onPositionsChange?: (positions: ObjectPosition[]) => void;
};
const AnimatedLine = Animated.createAnimatedComponent(Line);

export const ObjectEditor = forwardRef<ObjectEditorHandle, Props>(function ObjectEditor(
  {
    photo,
    boundary,
    objects,
    width,
    height,
    readOnly = false,
    robotPose,
    routePreview,
    selectedObjectId,
    completedObjectIds = [],
    plannerBoundaryBlockedIds = [],
    blockedGridRuns = [],
    plannedRoute,
    onHistoryChange,
    onPositionsChange,
  },
  ref,
) {
  const initial = useMemo(() => objects.map((o) => ({ id: o.id, dx: 0, dy: 0 })), [objects]);
  const [positions, setPositions] = useState<ObjectPosition[]>(initial);
  const [preview, setPreview] = useState<{ id: string; dx: number; dy: number; valid: boolean } | null>(null);
  const history = useRef<ObjectPosition[][]>([initial]);
  const historyIndex = useRef(0);
  const boundaryPoints = pointsString(boundaryCorners(boundary, height / width), width, height);
  const gridLines = useMemo(() => {
    const { horizontalCm, verticalCm } = tableAxes();
    return boundaryGridLines(boundary, height / width, horizontalCm, verticalCm);
  }, [boundary, height, width]);
  const dashOffset = useRef(new Animated.Value(0)).current;
  const isRoutePreview = routePreview !== undefined;

  useEffect(() => {
    onPositionsChange?.(positions);
  }, [onPositionsChange, positions]);

  useEffect(() => {
    if (isRoutePreview) return;
    const animation = Animated.loop(
      Animated.timing(dashOffset, {
        toValue: -14,
        duration: 650,
        easing: Easing.linear,
        useNativeDriver: false,
        isInteraction: false,
      }),
    );
    animation.start();
    return () => animation.stop();
  }, [dashOffset, isRoutePreview]);

  const notify = () =>
    onHistoryChange?.({
      canUndo: historyIndex.current > 0,
      canRedo: historyIndex.current < history.current.length - 1,
    });
  const applyHistory = (index: number) => {
    historyIndex.current = index;
    setPositions(history.current[index].map((p) => ({ ...p })));
    setTimeout(notify, 0);
  };
  const reset = () => {
    const next = initial.map((p) => ({ ...p }));
    commit(next);
  };
  const commit = (next: ObjectPosition[]) => {
    history.current = history.current.slice(0, historyIndex.current + 1).concat([next.map((p) => ({ ...p }))]);
    historyIndex.current += 1;
    setPositions(next);
    setTimeout(notify, 0);
  };
  const removeObject = (id: string) => {
    history.current = history.current.map((snapshot) => snapshot.filter((position) => position.id !== id));
    setPositions((current) => current.filter((position) => position.id !== id));
    setPreview((current) => (current?.id === id ? null : current));
    setTimeout(notify, 0);
  };
  useImperativeHandle(ref, () => ({
    undo: () => historyIndex.current > 0 && applyHistory(historyIndex.current - 1),
    redo: () => historyIndex.current < history.current.length - 1 && applyHistory(historyIndex.current + 1),
    reset,
    removeObject,
    canUndo: historyIndex.current > 0,
    canRedo: historyIndex.current < history.current.length - 1,
  }));

  const getSavedPosition = (id: string) => positions.find((p) => p.id === id) ?? { id, dx: 0, dy: 0 };
  const getPosition = (id: string) => {
    if (routePreview) return routePreview.positions.find((position) => position.id === id) ?? { id, dx: 0, dy: 0 };
    if (readOnly && selectedObjectId !== id && !completedObjectIds.includes(id)) return { id, dx: 0, dy: 0 };
    const saved = getSavedPosition(id);
    return preview?.id === id ? { ...saved, dx: preview.dx, dy: preview.dy } : saved;
  };
  const movedPolygon = (object: DetectedObject, dx: number, dy: number) =>
    object.polygon.map((p) => ({ x: p.x + dx, y: p.y + dy }));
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
    if (valid) {
      const next = positions.map((p) => (p.id === id ? { ...p, dx, dy } : p));
      commit(next);
      Haptics.impactAsync(Haptics.ImpactFeedbackStyle.Light);
    } else Haptics.notificationAsync(Haptics.NotificationFeedbackType.Error);
  };

  return (
    <View style={StyleSheet.absoluteFill}>
      <Svg pointerEvents="none" width={width} height={height} style={StyleSheet.absoluteFill}>
        <SvgImage href={{ uri: photo.uri }} x={0} y={0} width={width} height={height} preserveAspectRatio="none" />
        {objects.map((object) => (
          <Polygon
            key={`fill-${object.id}`}
            points={pointsString(object.polygon, width, height)}
            fill={object.fillColor}
          />
        ))}
        {blockedGridRuns.map((run) => (
          <Rect
            key={`blocked-${run.row}-${run.firstColumn}`}
            x={((run.firstColumn * CELL_SIDE) / TABLE_LENGTH) * width}
            y={((run.row * CELL_SIDE) / TABLE_WIDTH) * height}
            width={(((run.lastColumn - run.firstColumn + 1) * CELL_SIDE) / TABLE_LENGTH) * width}
            height={(CELL_SIDE / TABLE_WIDTH) * height}
            fill="rgba(255,69,58,0.40)"
          />
        ))}
        <Defs>
          <ClipPath id="table-boundary-clip">
            <Polygon points={boundaryPoints} />
          </ClipPath>
          {objects.map((object) => {
            const p = getPosition(object.id);
            return (
              <ClipPath id={`clip-${object.id}`} key={object.id}>
                <Polygon points={pointsString(movedPolygon(object, p.dx, p.dy), width, height)} />
              </ClipPath>
            );
          })}
        </Defs>
        {objects.map((object) => {
          const p = getPosition(object.id);
          return (
            <SvgImage
              key={`image-${object.id}`}
              href={{ uri: photo.uri }}
              x={p.dx * width}
              y={p.dy * height}
              width={width}
              height={height}
              preserveAspectRatio="none"
              clipPath={`url(#clip-${object.id})`}
            />
          );
        })}
        {!routePreview &&
          gridLines.map((line, index) => (
            <Line
              key={`grid-${index}`}
              x1={line.start.x * width}
              y1={line.start.y * height}
              x2={line.end.x * width}
              y2={line.end.y * height}
              stroke="rgba(255,255,255,0.42)"
              strokeWidth={1}
              clipPath="url(#table-boundary-clip)"
            />
          ))}
        {routePreview?.routes.map((route, index) => (
          <Fragment key={`preview-route-${index}`}>
            <Polyline
              points={cmPointsString(route.approach, width, height)}
              fill="none"
              stroke="#5CADFF"
              strokeWidth={2.5}
              strokeDasharray="6 4"
              opacity={0.65}
            />
            <Polyline
              points={cmPointsString(route.robot, width, height)}
              fill="none"
              stroke="#5CADFF"
              strokeWidth={2.5}
              opacity={0.65}
            />
            <Polyline
              points={cmPointsString(route.object, width, height)}
              fill="none"
              stroke="#FFD60A"
              strokeWidth={3}
              opacity={0.75}
            />
          </Fragment>
        ))}
        {plannedRoute?.status === 'found' && (
          <>
            <Polyline
              points={cmPointsString(plannedRoute.approach, width, height)}
              fill="none"
              stroke="#5CADFF"
              strokeWidth={3}
              strokeDasharray="6 4"
            />
            <Polyline
              points={cmPointsString(plannedRoute.robot, width, height)}
              fill="none"
              stroke="#5CADFF"
              strokeWidth={3}
            />
            <Polyline
              points={cmPointsString(plannedRoute.object, width, height)}
              fill="none"
              stroke="#FFD60A"
              strokeWidth={4}
            />
          </>
        )}
        {robotPose && (
          <Fragment>
            <Polygon
              points={cmPointsString(robotFootprint(robotPose), width, height)}
              fill="rgba(92,173,255,0.16)"
              stroke="#5CADFF"
              strokeWidth={2.5}
              strokeDasharray="6 4"
            />
            <Circle
              cx={(robotPose.xCm / TABLE_LENGTH) * width}
              cy={(robotPose.yCm / TABLE_WIDTH) * height}
              r={4}
              fill="#5CADFF"
              stroke="#FFFFFF"
              strokeWidth={1.5}
            />
          </Fragment>
        )}
        {!routePreview &&
          objects.map((object) => {
            const position = getPosition(object.id);
            if (
              Math.abs(position.dx) + Math.abs(position.dy) < 0.0005 ||
              (readOnly && completedObjectIds.includes(object.id)) ||
              (plannedRoute?.status === 'found' && object.id === selectedObjectId)
            )
              return null;
            const origin = object.centroid;
            return (
              <AnimatedLine
                key={`movement-${object.id}`}
                x1={origin.x * width}
                y1={origin.y * height}
                x2={(origin.x + position.dx) * width}
                y2={(origin.y + position.dy) * height}
                stroke="#FFFFFF"
                strokeWidth={3}
                strokeDasharray="8 6"
                strokeDashoffset={dashOffset}
              />
            );
          })}
        {objects.map((object) => {
          const position = getPosition(object.id);
          const active = preview?.id === object.id;
          const valid = active ? preview.valid : isValid(object.id, position.dx, position.dy);
          const plannerBlocked = !active && plannerBoundaryBlockedIds.includes(object.id);
          return (
            <Polygon
              key={`outline-${object.id}`}
              points={pointsString(movedPolygon(object, position.dx, position.dy), width, height)}
              fill={
                valid
                  ? plannerBlocked
                    ? 'rgba(255,159,10,0.13)'
                    : active
                      ? 'rgba(48,209,88,0.13)'
                      : 'rgba(10,132,255,0.07)'
                  : 'rgba(255,69,58,0.18)'
              }
              stroke={valid ? (plannerBlocked ? '#FF9F0A' : active ? '#30D158' : object.color) : '#FF453A'}
              strokeWidth={active || !valid || plannerBlocked ? 3 : 2}
            />
          );
        })}
        {selectedObjectId &&
          objects
            .filter((object) => object.id === selectedObjectId)
            .map((object) => {
              const position = getPosition(object.id);
              return (
                <Fragment key={object.id}>
                  <Polygon
                    points={pointsString(object.polygon, width, height)}
                    fill="none"
                    stroke="#FFD60A"
                    strokeWidth={4}
                  />
                  <Polygon
                    points={pointsString(movedPolygon(object, position.dx, position.dy), width, height)}
                    fill="none"
                    stroke="#FFD60A"
                    strokeWidth={4}
                  />
                </Fragment>
              );
            })}
        {objects.map((object) => {
          const position = getPosition(object.id);
          const centroid = object.centroid;
          const plannerBlocked = preview?.id !== object.id && plannerBoundaryBlockedIds.includes(object.id);
          return (
            <Circle
              key={`centroid-${object.id}`}
              cx={(centroid.x + position.dx) * width}
              cy={(centroid.y + position.dy) * height}
              r={plannerBlocked ? 7 : 5}
              fill={object.color}
              stroke={plannerBlocked ? '#FF9F0A' : '#FFFFFF'}
              strokeWidth={plannerBlocked ? 3 : 2}
            />
          );
        })}
        <Polygon points={boundaryPoints} fill="none" stroke="rgba(0,0,0,0.5)" strokeWidth={4} />
        <Polygon points={boundaryPoints} fill="none" stroke="#FFFFFF" strokeWidth={2} />
      </Svg>
      {!readOnly &&
        objects.map((object) => (
          <DragTarget
            key={object.id}
            object={object}
            position={getSavedPosition(object.id)}
            width={width}
            height={height}
            onStart={() => Haptics.selectionAsync()}
            onMove={(dx, dy) => setPreview({ id: object.id, dx, dy, valid: isValid(object.id, dx, dy) })}
            onEnd={(dx, dy) => finishDrag(object.id, dx, dy, isValid(object.id, dx, dy))}
          />
        ))}
    </View>
  );
});

function DragTarget({
  object,
  position,
  width,
  height,
  onStart,
  onMove,
  onEnd,
}: {
  object: DetectedObject;
  position: ObjectPosition;
  width: number;
  height: number;
  onStart: () => void;
  onMove: (dx: number, dy: number) => void;
  onEnd: (dx: number, dy: number) => void;
}) {
  const start = useRef(position);
  const current = useRef({ position, width, height, onStart, onMove, onEnd });
  current.current = { position, width, height, onStart, onMove, onEnd };
  const bounds = polygonBounds(object.polygon);
  const responder = useMemo(
    () =>
      PanResponder.create({
        onStartShouldSetPanResponder: () => true,
        onMoveShouldSetPanResponder: () => true,
        onPanResponderGrant: () => {
          start.current = current.current.position;
          current.current.onStart();
        },
        onPanResponderMove: (_, gesture) =>
          current.current.onMove(
            start.current.dx + gesture.dx / current.current.width,
            start.current.dy + gesture.dy / current.current.height,
          ),
        onPanResponderRelease: (_, gesture) =>
          current.current.onEnd(
            start.current.dx + gesture.dx / current.current.width,
            start.current.dy + gesture.dy / current.current.height,
          ),
        onPanResponderTerminate: (_, gesture) =>
          current.current.onEnd(
            start.current.dx + gesture.dx / current.current.width,
            start.current.dy + gesture.dy / current.current.height,
          ),
      }),
    [],
  );
  return (
    <View
      {...responder.panHandlers}
      style={{
        position: 'absolute',
        left: (bounds.minX + position.dx) * width - 8,
        top: (bounds.minY + position.dy) * height - 8,
        width: (bounds.maxX - bounds.minX) * width + 16,
        height: (bounds.maxY - bounds.minY) * height + 16,
      }}
    />
  );
}

function pointsString(points: Point[], width: number, height: number) {
  return points.map((p) => `${p.x * width},${p.y * height}`).join(' ');
}
function cmPointsString(points: Point[], width: number, height: number) {
  return points.map((p) => `${(p.x / TABLE_LENGTH) * width},${(p.y / TABLE_WIDTH) * height}`).join(' ');
}

function boundaryGridLines(boundary: RectBoundary, aspect: number, horizontalCm: number, verticalCm: number) {
  const lines: { start: Point; end: Point }[] = [];
  if (CELL_SIDE <= 0 || horizontalCm <= 0 || verticalCm <= 0) return lines;
  // Like boundaryCorners in geometry.ts, but adds cy after dividing by aspect, so the last bits can differ.
  const transform = (x: number, y: number): Point => {
    const c = Math.cos(boundary.rotation),
      s = Math.sin(boundary.rotation);
    return { x: boundary.cx + x * c - y * s, y: boundary.cy + (x * s + y * c) / aspect };
  };
  const halfWidth = boundary.width / 2;
  const halfHeight = (boundary.height * aspect) / 2;
  for (let positionCm = CELL_SIDE; positionCm < horizontalCm; positionCm += CELL_SIDE) {
    const x = -halfWidth + (boundary.width * positionCm) / horizontalCm;
    lines.push({ start: transform(x, -halfHeight), end: transform(x, halfHeight) });
  }
  for (let positionCm = CELL_SIDE; positionCm < verticalCm; positionCm += CELL_SIDE) {
    const y = -halfHeight + (boundary.height * aspect * positionCm) / verticalCm;
    lines.push({ start: transform(-halfWidth, y), end: transform(halfWidth, y) });
  }
  return lines;
}

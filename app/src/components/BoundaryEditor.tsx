// Overlay for fitting the table rectangle to the photo. Dragging a corner keeps the opposite corner
// fixed, and the handle above the top edge rotates it. The red corner is the bottom right.
/* eslint-disable react-hooks/refs -- PanResponder callbacks access refs only after touch events, never during render. */
import { useMemo, useRef } from 'react';
import { PanResponder, StyleSheet, View } from 'react-native';
import Svg, { Line, Polygon, Rect } from 'react-native-svg';
import { boundaryCorners, clamp } from '../geometry';
import { Point, RectBoundary } from '../types';

type Props = {
  boundary: RectBoundary;
  onChange: (value: RectBoundary) => void;
  width: number;
  height: number;
  disabled?: boolean;
};

export function BoundaryEditor({ boundary, onChange, width, height, disabled }: Props) {
  const corners = boundaryCorners(boundary, height / width);
  const screenCorners = corners.map((p) => ({ x: p.x * width, y: p.y * height }));
  const topMid = { x: (screenCorners[0].x + screenCorners[1].x) / 2, y: (screenCorners[0].y + screenCorners[1].y) / 2 };
  const rotateHandle = {
    x: topMid.x + Math.sin(boundary.rotation) * 38,
    y: topMid.y - Math.cos(boundary.rotation) * 38,
  };

  return (
    <View style={StyleSheet.absoluteFill} pointerEvents={disabled ? 'none' : 'auto'}>
      <Svg pointerEvents="none" style={StyleSheet.absoluteFill} width={width} height={height}>
        <Rect width={width} height={height} fill="rgba(0,0,0,0.42)" />
        <Polygon
          points={screenCorners.map((p) => `${p.x},${p.y}`).join(' ')}
          fill="rgba(255,255,255,0.06)"
          stroke="#FFFFFF"
          strokeWidth={2}
        />
        <Line x1={topMid.x} y1={topMid.y} x2={rotateHandle.x} y2={rotateHandle.y} stroke="#FFFFFF" strokeWidth={1.5} />
      </Svg>
      {screenCorners.map((point, index) => (
        <CornerHandle
          key={index}
          index={index}
          point={point}
          boundary={boundary}
          onChange={onChange}
          width={width}
          height={height}
        />
      ))}
      <RotateHandle point={rotateHandle} boundary={boundary} onChange={onChange} width={width} height={height} />
    </View>
  );
}

function CornerHandle({
  index,
  point,
  boundary,
  onChange,
  width,
  height,
}: {
  index: number;
  point: Point;
  boundary: RectBoundary;
  onChange: (b: RectBoundary) => void;
  width: number;
  height: number;
}) {
  const start = useRef(boundary);
  const responder = useMemo(
    () =>
      PanResponder.create({
        onStartShouldSetPanResponder: () => true,
        onPanResponderGrant: () => {
          start.current = boundary;
        },
        onPanResponderMove: (_, gesture) => {
          const b = start.current;
          const corners = boundaryCorners(b, height / width);
          const opposite = corners[(index + 2) % 4];
          const target = {
            x: clamp(point.x + gesture.dx, width * 0.02, width * 0.98),
            y: clamp(point.y + gesture.dy, height * 0.02, height * 0.98),
          };
          const oppositePx = { x: opposite.x * width, y: opposite.y * height };
          const c = Math.cos(-b.rotation),
            s = Math.sin(-b.rotation),
            dx = target.x - oppositePx.x,
            dy = target.y - oppositePx.y;
          const localX = dx * c - dy * s,
            localY = dx * s + dy * c;
          const center = { x: (target.x + oppositePx.x) / 2, y: (target.y + oppositePx.y) / 2 };
          onChange({
            ...b,
            cx: center.x / width,
            cy: center.y / height,
            width: clamp(Math.abs(localX) / width, 0.12, 1.3),
            height: clamp(Math.abs(localY) / height, 0.12, 1.3),
          });
        },
      }),
    [boundary, height, index, onChange, point.x, point.y, width],
  );
  return (
    <View {...responder.panHandlers} style={[styles.cornerHit, { left: point.x - 22, top: point.y - 22 }]}>
      <View style={[styles.corner, index === 2 && styles.redCorner]} />
    </View>
  );
}

function RotateHandle({
  point,
  boundary,
  onChange,
  width,
  height,
}: {
  point: Point;
  boundary: RectBoundary;
  onChange: (b: RectBoundary) => void;
  width: number;
  height: number;
}) {
  const current = useRef({ boundary, point, onChange, width, height });
  current.current = { boundary, point, onChange, width, height };
  const start = useRef({ boundary, point, width, height });
  const responder = useMemo(
    () =>
      PanResponder.create({
        onStartShouldSetPanResponder: () => true,
        onMoveShouldSetPanResponder: () => true,
        onPanResponderTerminationRequest: () => false,
        onPanResponderGrant: () => {
          const latest = current.current;
          start.current = {
            boundary: latest.boundary,
            point: latest.point,
            width: latest.width,
            height: latest.height,
          };
        },
        onPanResponderMove: (_, gesture) => {
          const { boundary: b, point: startPoint, width: startWidth, height: startHeight } = start.current;
          const centerX = b.cx * startWidth;
          const centerY = b.cy * startHeight;
          const startAngle = Math.atan2(startPoint.y - centerY, startPoint.x - centerX);
          const angle = Math.atan2(startPoint.y + gesture.dy - centerY, startPoint.x + gesture.dx - centerX);
          const angleDelta = Math.atan2(Math.sin(angle - startAngle), Math.cos(angle - startAngle));
          current.current.onChange({ ...b, rotation: b.rotation + angleDelta });
        },
      }),
    [],
  );
  return (
    <View {...responder.panHandlers} style={[styles.rotateHit, { left: point.x - 22, top: point.y - 22 }]}>
      <View style={styles.rotate} />
    </View>
  );
}

const styles = StyleSheet.create({
  cornerHit: { position: 'absolute', width: 44, height: 44, alignItems: 'center', justifyContent: 'center' },
  corner: {
    width: 18,
    height: 18,
    borderRadius: 5,
    backgroundColor: '#FFFFFF',
    borderWidth: 3,
    borderColor: '#0A84FF',
  },
  redCorner: { borderColor: '#FF453A' },
  rotateHit: { position: 'absolute', zIndex: 2, width: 44, height: 44, alignItems: 'center', justifyContent: 'center' },
  rotate: {
    width: 22,
    height: 22,
    borderRadius: 11,
    backgroundColor: '#0A84FF',
    borderWidth: 3,
    borderColor: '#FFFFFF',
  },
});

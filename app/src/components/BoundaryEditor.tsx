/* eslint-disable react-hooks/refs -- PanResponder callbacks access refs only after touch events, never during render. */
import { useMemo, useRef } from 'react';
import { PanResponder, StyleSheet, Text, View } from 'react-native';
import Svg, { Line, Polygon, Rect } from 'react-native-svg';
import { boardGridLines, CORNER_LABELS } from '../board';
import { clamp } from '../geometry';
import { Point, QuadBoundary } from '../types';

type Props = { boundary: QuadBoundary; onChange: (value: QuadBoundary) => void; width: number; height: number; disabled?: boolean; invalid?: boolean };

// Labels sit this far outside each corner (px), so they never cover the marker under the handle.
const LABEL_OFFSET = 30;

/** Four independent corner handles that the user drags onto the corner markers of the mat. */
export function BoundaryEditor({ boundary, onChange, width, height, disabled, invalid }: Props) {
  const screen = boundary.map((p) => ({ x: p.x * width, y: p.y * height }));
  const middle = { x: screen.reduce((sum, p) => sum + p.x, 0) / 4, y: screen.reduce((sum, p) => sum + p.y, 0) / 4 };
  // A coarse board grid drawn through the homography shows at a glance whether the outline follows the mat.
  const grid = invalid ? [] : boardGridLines(boundary, 4);

  return (
    <View style={StyleSheet.absoluteFill} pointerEvents={disabled ? 'none' : 'auto'}>
      <Svg pointerEvents="none" style={StyleSheet.absoluteFill} width={width} height={height}>
        <Rect width={width} height={height} fill="rgba(0,0,0,0.42)" />
        <Polygon points={screen.map((p) => `${p.x},${p.y}`).join(' ')} fill="rgba(255,255,255,0.06)" stroke={invalid ? '#FF453A' : '#FFFFFF'} strokeWidth={2} />
        {grid.map((line, index) => <Line key={index} x1={line.start.x * width} y1={line.start.y * height} x2={line.end.x * width} y2={line.end.y * height} stroke="rgba(255,255,255,0.35)" strokeWidth={1} />)}
      </Svg>
      {screen.map((point, index) => <CornerLabel key={`label-${index}`} index={index} point={point} middle={middle} width={width} height={height} />)}
      {screen.map((point, index) => <CornerHandle key={index} index={index} point={point} boundary={boundary} onChange={onChange} width={width} height={height} />)}
    </View>
  );
}

function CornerLabel({ index, point, middle, width, height }: { index: number; point: Point; middle: Point; width: number; height: number }) {
  const dx = point.x - middle.x, dy = point.y - middle.y;
  const length = Math.hypot(dx, dy) || 1;
  const x = clamp(point.x + (dx / length) * LABEL_OFFSET, 18, width - 18);
  const y = clamp(point.y + (dy / length) * LABEL_OFFSET, 11, height - 11);
  return <View pointerEvents="none" style={[styles.label, index === 0 && styles.homeLabel, { left: x - 18, top: y - 11 }]}><Text style={styles.labelText}>{CORNER_LABELS[index]}</Text></View>;
}

function CornerHandle({ index, point, boundary, onChange, width, height }: { index: number; point: Point; boundary: QuadBoundary; onChange: (value: QuadBoundary) => void; width: number; height: number }) {
  // The responder is created once. It reads the latest props through this ref, so a drag survives re-renders.
  const latest = useRef({ boundary, onChange, width, height });
  latest.current = { boundary, onChange, width, height };
  const start = useRef(boundary);
  const responder = useMemo(() => PanResponder.create({
    onStartShouldSetPanResponder: () => true,
    onMoveShouldSetPanResponder: () => true,
    onPanResponderTerminationRequest: () => false,
    onPanResponderGrant: () => { start.current = latest.current.boundary; },
    onPanResponderMove: (_, gesture) => {
      const { onChange: change, width: w, height: h } = latest.current;
      if (w <= 0 || h <= 0) return;
      // Only this corner moves. A marker can sit right at the edge of the photo, so the whole photo is allowed.
      const from = start.current[index];
      const next: QuadBoundary = [...start.current];
      next[index] = { x: clamp(from.x + gesture.dx / w, 0, 1), y: clamp(from.y + gesture.dy / h, 0, 1) };
      change(next);
    },
  }), [index]);
  return <View {...responder.panHandlers} style={[styles.cornerHit, { left: point.x - 22, top: point.y - 22 }]}><View style={[styles.corner, index === 0 && styles.homeCorner]} /></View>;
}

const styles = StyleSheet.create({
  cornerHit: { position: 'absolute', zIndex: 2, width: 44, height: 44, alignItems: 'center', justifyContent: 'center' },
  corner: { width: 18, height: 18, borderRadius: 5, backgroundColor: '#FFFFFF', borderWidth: 3, borderColor: '#0A84FF' },
  homeCorner: { backgroundColor: '#0A84FF', borderColor: '#FFFFFF' },
  label: { position: 'absolute', zIndex: 1, width: 36, height: 22, borderRadius: 6, alignItems: 'center', justifyContent: 'center', backgroundColor: 'rgba(18,19,22,0.86)' },
  homeLabel: { backgroundColor: '#0A84FF' },
  labelText: { color: '#FFFFFF', fontSize: 12, fontWeight: '700', letterSpacing: 0.4 },
});

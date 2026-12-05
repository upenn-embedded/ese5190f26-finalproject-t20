import { useEffect, useMemo, useState } from 'react';
import { StyleSheet, Text, View } from 'react-native';
import { PreviewCycle, buildPreviewTimeline, samplePreview } from '../planning/previewTimeline';
import { DetectedObject, Photo, RectBoundary } from '../types';
import { ObjectEditor } from './ObjectEditor';

type Props = {
  photo: Photo;
  boundary: RectBoundary;
  objects: DetectedObject[];
  cycles: PreviewCycle[];
  width: number;
  height: number;
};

export function RoutePreviewBoard({ photo, boundary, objects, cycles, width, height }: Props) {
  const timeline = useMemo(() => buildPreviewTimeline(objects, cycles), [objects, cycles]);
  const [sample, setSample] = useState(() => (timeline ? samplePreview(timeline, 0) : null));

  useEffect(() => {
    if (!timeline) return;
    const startedAt = Date.now();
    const timer = setInterval(() => setSample(samplePreview(timeline, Date.now() - startedAt)), 40);
    return () => clearInterval(timer);
  }, [timeline]);

  if (!timeline || !sample)
    return (
      <View style={styles.unavailable}>
        <Text style={styles.label}>Preview unavailable</Text>
      </View>
    );

  return (
    <View style={StyleSheet.absoluteFill}>
      <ObjectEditor
        photo={photo}
        boundary={boundary}
        objects={objects}
        width={width}
        height={height}
        readOnly
        robotPose={sample.robotPose}
        routePreview={{ positions: sample.positions, routes: timeline.routes }}
      />
      <View pointerEvents="none" style={styles.badge}>
        <Text style={styles.label}>
          {sample.phase === 'Complete'
            ? 'Route complete · replaying'
            : `Object ${sample.objectNumber} of ${timeline.objectCount} · ${sample.phase}`}
        </Text>
      </View>
    </View>
  );
}

const styles = StyleSheet.create({
  unavailable: {
    position: 'absolute',
    top: 0,
    right: 0,
    bottom: 0,
    left: 0,
    alignItems: 'center',
    justifyContent: 'center',
  },
  badge: {
    position: 'absolute',
    top: 10,
    left: 10,
    paddingHorizontal: 10,
    paddingVertical: 6,
    borderRadius: 8,
    backgroundColor: 'rgba(0,0,0,0.75)',
  },
  label: { color: '#FFFFFF', fontSize: 12, fontWeight: '600' },
});

import { Pressable, ScrollView, StyleSheet, Text, View } from 'react-native';
import { ObjectMeasurement } from '../planning/objectMeasurements';

type Props = { items: ObjectMeasurement[]; plannerBoundaryBlockedIds: string[]; onRemove: (id: string) => void };

export function ObjectInfoList({ items, plannerBoundaryBlockedIds, onRemove }: Props) {
  return (
    <View style={styles.panel}>
      <View style={styles.header}>
        <Text style={styles.title}>Objects ({items.length})</Text>
        <Text style={styles.origin}>cm from top-left</Text>
      </View>
      <ScrollView style={styles.list} contentContainerStyle={styles.listContent} showsVerticalScrollIndicator>
        {items.length === 0 && <Text style={styles.empty}>No objects selected. Tap Detect to scan again.</Text>}
        {items.map((item, index) => (
          <View key={item.id} style={styles.row}>
            <View style={styles.rowHeader}>
              <View style={[styles.swatch, { backgroundColor: item.color }]} />
              <Text style={styles.name}>Object {index + 1}</Text>
              <Text style={styles.span}>Longest span {item.longestSpanCm.toFixed(1)} cm</Text>
              <Pressable
                accessibilityRole="button"
                accessibilityLabel={`Remove object ${index + 1}`}
                hitSlop={8}
                onPress={() => onRemove(item.id)}
                style={styles.removeButton}
              >
                <Text style={styles.removeLabel}>Remove</Text>
              </Pressable>
            </View>
            <View style={styles.positions}>
              {/* The two spaces after each label are on purpose. JSX text would collapse them. */}
              <Text style={styles.position}>
                {'Initial centroid  '}
                {formatPoint(item.initialCentroidCm)}
              </Text>
              <Text style={styles.position}>
                {'Final centroid  '}
                {formatPoint(item.finalCentroidCm)}
              </Text>
            </View>
            {plannerBoundaryBlockedIds.includes(item.id) && (
              <Text style={styles.warning}>
                Target center is too close to the table edge for path planning. Move it inward.
              </Text>
            )}
          </View>
        ))}
      </ScrollView>
    </View>
  );
}

function formatPoint(point: { x: number; y: number }) {
  return `(${point.x.toFixed(1)}, ${point.y.toFixed(1)})`;
}

const styles = StyleSheet.create({
  panel: { backgroundColor: '#121316', borderTopWidth: StyleSheet.hairlineWidth, borderTopColor: '#2A2B2E' },
  header: {
    paddingHorizontal: 20,
    paddingTop: 10,
    paddingBottom: 6,
    flexDirection: 'row',
    justifyContent: 'space-between',
    alignItems: 'center',
  },
  title: { color: '#F4F4F6', fontSize: 15, fontWeight: '600' },
  origin: { color: '#92949A', fontSize: 12 },
  list: { maxHeight: 180 },
  listContent: { paddingHorizontal: 20, paddingBottom: 5 },
  empty: { color: '#AEB0B6', fontSize: 13, paddingVertical: 12 },
  row: { paddingVertical: 9, borderTopWidth: StyleSheet.hairlineWidth, borderTopColor: '#2A2B2E' },
  rowHeader: { flexDirection: 'row', alignItems: 'center', gap: 7 },
  swatch: { width: 9, height: 9, borderRadius: 5 },
  name: { color: '#F4F4F6', fontSize: 13, fontWeight: '600' },
  span: { marginLeft: 'auto', color: '#D0D1D4', fontSize: 12 },
  removeButton: { minHeight: 32, justifyContent: 'center', paddingHorizontal: 8, marginLeft: 5 },
  removeLabel: { color: '#FF6961', fontSize: 12, fontWeight: '600' },
  positions: { paddingLeft: 16, marginTop: 5, flexDirection: 'row', flexWrap: 'wrap', columnGap: 14, rowGap: 3 },
  position: { color: '#AEB0B6', fontSize: 11, fontVariant: ['tabular-nums'] },
  warning: { color: '#FFB340', fontSize: 12, lineHeight: 16, marginTop: 5, paddingLeft: 16 },
});

import { ScrollView, StyleSheet, Text, View } from 'react-native';
import { RobotWaypoint } from '../pathPlanning';

type Props = { waypoints: RobotWaypoint[]; captureWaypointIndex: number };

export function WaypointList({ waypoints, captureWaypointIndex }: Props) {
  return <View style={styles.panel}>
    <Text style={styles.title}>Robot waypoints ({waypoints.length})</Text>
    <Text style={styles.note}>cm · radians · 0 = right, positive = clockwise</Text>
    <ScrollView style={styles.list} showsVerticalScrollIndicator>
      {waypoints.map((waypoint, index) => <View key={index} style={styles.row}>
        <Text style={styles.index}>{index + 1}</Text>
        <Text style={styles.phase}>{index === captureWaypointIndex ? 'Capture' : index === waypoints.length - 1 ? 'Release' : index < captureWaypointIndex ? 'Approach' : 'Holding'}</Text>
        <Text style={styles.coordinates}>({waypoint.xCm.toFixed(3)}, {waypoint.yCm.toFixed(3)}, {waypoint.headingRad.toFixed(4)})</Text>
      </View>)}
    </ScrollView>
  </View>;
}

const styles = StyleSheet.create({
  panel: { backgroundColor: '#121316', borderTopWidth: StyleSheet.hairlineWidth, borderTopColor: '#2A2B2E', paddingHorizontal: 20, paddingTop: 10 },
  title: { color: '#F4F4F6', fontSize: 14, fontWeight: '600' },
  note: { color: '#92949A', fontSize: 11, marginTop: 3, marginBottom: 6 },
  list: { maxHeight: 150 },
  row: { flexDirection: 'row', alignItems: 'center', paddingVertical: 5, borderTopWidth: StyleSheet.hairlineWidth, borderTopColor: '#2A2B2E' },
  index: { color: '#92949A', fontSize: 11, width: 25 },
  phase: { color: '#AEB0B6', fontSize: 11, width: 65 },
  coordinates: { color: '#F4F4F6', fontSize: 11, fontVariant: ['tabular-nums'] },
});

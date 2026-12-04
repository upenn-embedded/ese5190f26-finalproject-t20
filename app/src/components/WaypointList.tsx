import { ScrollView, StyleSheet, Text, View } from 'react-native';
import { EventType, UploadCommand } from '../robotUpload';

type Props = { commands: UploadCommand[] };

export function WaypointList({ commands }: Props) {
  const captureIndex = commands.findIndex((command) => command.eventType === EventType.Capture);
  return <View style={styles.panel}>
    <Text style={styles.title}>GO_TO commands ({commands.length})</Text>
    <Text style={styles.note}>Targets in cm · approach direction is chosen by the robot</Text>
    <ScrollView style={styles.list} showsVerticalScrollIndicator>
      {commands.map((command, index) => {
        const phase = command.eventType === EventType.Capture ? 'Capture' : command.eventType === EventType.Release ? 'Release' : index > captureIndex ? 'Push' : 'Approach';
        return <View key={index} style={styles.row}>
        <Text style={styles.index}>{index + 1}</Text>
        <Text style={styles.phase}>{phase}</Text>
        <Text style={styles.coordinates}>({command.xCm.toFixed(1)}, {command.yCm.toFixed(1)})</Text>
      </View>;
      })}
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

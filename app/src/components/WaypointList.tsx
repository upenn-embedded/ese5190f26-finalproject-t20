import { ScrollView, StyleSheet, Text, View } from 'react-native';
import { EventType, UploadCommand } from '../robot/robotUpload';

type Props = { commands: UploadCommand[]; showObjectNumbers?: boolean };

export function WaypointList({ commands, showObjectNumbers = false }: Props) {
  const rows = labelCommands(commands);
  return (
    <View style={styles.panel}>
      <Text style={styles.title}>GO_TO commands ({commands.length})</Text>
      <Text style={styles.note}>
        {showObjectNumbers
          ? 'Object # · targets in cm · capture and release are events'
          : 'Targets in cm · approach direction is chosen by the robot'}
      </Text>
      <ScrollView style={styles.list} showsVerticalScrollIndicator>
        {rows.map(({ command, phase, objectNumber }, index) => {
          return (
            <View key={index} style={styles.row}>
              <Text style={styles.index}>{index + 1}</Text>
              {showObjectNumbers && <Text style={styles.objectNumber}>{objectNumber}</Text>}
              <Text style={styles.phase}>{phase}</Text>
              <Text style={styles.coordinates}>
                ({command.xCm.toFixed(1)}, {command.yCm.toFixed(1)})
              </Text>
            </View>
          );
        })}
      </ScrollView>
    </View>
  );
}

function labelCommands(commands: UploadCommand[]) {
  const rows: { command: UploadCommand; phase: string; objectNumber: number }[] = [];
  let holding = false;
  let objectNumber = 1;
  for (const command of commands) {
    const phase =
      command.eventType === EventType.Capture
        ? 'Capture'
        : command.eventType === EventType.Release
          ? 'Release'
          : holding
            ? 'Push'
            : 'Approach';
    rows.push({ command, phase, objectNumber });
    if (command.eventType === EventType.Capture) holding = true;
    if (command.eventType === EventType.Release) {
      holding = false;
      objectNumber += 1;
    }
  }
  return rows;
}

const styles = StyleSheet.create({
  panel: {
    backgroundColor: '#121316',
    borderTopWidth: StyleSheet.hairlineWidth,
    borderTopColor: '#2A2B2E',
    paddingHorizontal: 20,
    paddingTop: 10,
  },
  title: { color: '#F4F4F6', fontSize: 14, fontWeight: '600' },
  note: { color: '#92949A', fontSize: 11, marginTop: 3, marginBottom: 6 },
  list: { maxHeight: 150 },
  row: {
    flexDirection: 'row',
    alignItems: 'center',
    paddingVertical: 5,
    borderTopWidth: StyleSheet.hairlineWidth,
    borderTopColor: '#2A2B2E',
  },
  index: { color: '#92949A', fontSize: 11, width: 25 },
  objectNumber: { color: '#92949A', fontSize: 11, width: 24 },
  phase: { color: '#AEB0B6', fontSize: 11, width: 65 },
  coordinates: { color: '#F4F4F6', fontSize: 11, fontVariant: ['tabular-nums'] },
});

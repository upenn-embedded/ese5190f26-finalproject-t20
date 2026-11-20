import { StatusBar } from 'expo-status-bar';
import * as Haptics from 'expo-haptics';
import * as ImagePicker from 'expo-image-picker';
// SDK 58 moved saveToLibraryAsync to the legacy entry point. From 'expo-media-library' it throws at runtime.
import * as MediaLibrary from 'expo-media-library/legacy';
import { ComponentRef, useMemo, useRef, useState } from 'react';
import { ActivityIndicator, Alert, Image, LayoutChangeEvent, Platform, Pressable, SafeAreaView, StyleSheet, Text, View } from 'react-native';
import ViewShot, { captureRef } from 'react-native-view-shot';
import { destinationProblem, makeTaskPacket, objectTask, quadProblem } from './src/board';
import { BoundaryEditor } from './src/components/BoundaryEditor';
import { ObjectEditor, ObjectEditorHandle } from './src/components/ObjectEditor';
import { detectObjects } from './src/detection/colorSegmentation';
import { fitImage } from './src/geometry';
import { relayUrl, RobotReply, sendTask } from './src/robotLink';
import { DetectedObject, Photo, QuadBoundary, Size } from './src/types';

type Step = 'start' | 'boundary' | 'detecting' | 'arrange';
// Front left, front right, back right, back left (see src/types.ts). The photo is normally taken from the front of the
// mat, so FL (the board origin and HOME's corner) starts at the lower left.
const INITIAL_BOUNDARY: QuadBoundary = [{ x: 0.09, y: 0.82 }, { x: 0.91, y: 0.82 }, { x: 0.91, y: 0.18 }, { x: 0.09, y: 0.18 }];
const SEQUENCE_MAX = 65535;

export default function App() {
  const [step, setStep] = useState<Step>('start');
  const [photo, setPhoto] = useState<Photo | null>(null);
  const [boundary, setBoundary] = useState(INITIAL_BOUNDARY);
  const [objects, setObjects] = useState<DetectedObject[]>([]);
  const [canvas, setCanvas] = useState<Size>({ width: 1, height: 1 });
  const exportRef = useRef<ComponentRef<typeof ViewShot>>(null);
  const editorRef = useRef<ObjectEditorHandle>(null);
  const [historyState, setHistoryState] = useState({ canUndo: false, canRedo: false });
  // The packet sequence number, 1..65535. It moves on after every packet, so each robot reply names one packet.
  const [sequence, setSequence] = useState(1);
  const [sending, setSending] = useState(false);
  // Set synchronously, so a quick second tap cannot start a second send before the button re-renders as disabled.
  const sendingRef = useRef(false);
  const imageFrame = useMemo(() => photo ? fitImage(photo.width, photo.height, canvas.width, canvas.height) : null, [photo, canvas]);
  const boundaryIssue = useMemo(() => photo ? quadProblem(boundary, photo.height / photo.width) : null, [boundary, photo]);

  const choosePhoto = async (camera: boolean) => {
    const permission = camera ? await ImagePicker.requestCameraPermissionsAsync() : await ImagePicker.requestMediaLibraryPermissionsAsync();
    if (!permission.granted) {
      Alert.alert('Permission needed', camera ? 'Camera access is required to take a photo.' : 'Photo access is required to choose an image.');
      return;
    }
    const result = camera
      ? await ImagePicker.launchCameraAsync({ mediaTypes: ['images'], quality: 1 })
      : await ImagePicker.launchImageLibraryAsync({ mediaTypes: ['images'], quality: 1 });
    if (result.canceled) return;
    const asset = result.assets[0];
    setPhoto({ uri: asset.uri, width: asset.width, height: asset.height });
    setBoundary(INITIAL_BOUNDARY);
    setObjects([]);
    setStep('boundary');
  };

  const warn = (title: string, message: string) => {
    Haptics.notificationAsync(Haptics.NotificationFeedbackType.Warning);
    Alert.alert(title, message);
  };

  const runDetection = async () => {
    if (!photo) return;
    if (boundaryIssue) return warn('Fix the board corners', boundaryIssue);
    setHistoryState({ canUndo: false, canRedo: false });
    setStep('detecting');
    try {
      const result = await detectObjects(photo, boundary);
      if (!result.length) {
        setStep('boundary');
        Alert.alert('No objects found', 'Check that the corners sit on the markers and try again. Detection works best when objects contrast clearly with the mat.');
        return;
      }
      setObjects(result);
      setStep('arrange');
      Haptics.notificationAsync(Haptics.NotificationFeedbackType.Success);
    } catch (error) {
      setStep('boundary');
      Alert.alert('Detection failed', error instanceof Error ? error.message : 'Please try again.');
    }
  };

  // Sends the object the user moved most recently to the robot as one task packet.
  const sendMovedObject = async () => {
    if (sendingRef.current) return;
    const moved = editorRef.current?.lastMoved() ?? null;
    if (!moved) return warn('Nothing to send', 'Drag an object to where it should go first. Send uses the object you moved most recently.');
    if (boundaryIssue) return warn('Fix the board corners', boundaryIssue);
    if (!moved.valid) return warn('Destination not allowed', 'The object you moved overlaps another object or leaves the board. Drag it to a free spot on the board.');
    const task = objectTask(boundary, moved.object.polygon, moved.dx, moved.dy);
    if (!task) return warn('Not on the board', 'The object or its destination could not be placed on the board. Go back to Boundary and check the corners.');
    const problem = destinationProblem(task);
    if (problem) return warn('Move the destination', problem);
    let packet: string;
    try {
      packet = makeTaskPacket(sequence, task.x, task.y, task.targetX, task.targetY);
    } catch (error) {
      return warn('Cannot build the packet', error instanceof Error ? error.message : String(error));
    }
    const sent = sequence;
    setSequence(sent >= SEQUENCE_MAX ? 1 : sent + 1);
    const summary = `Object at (${task.x}, ${task.y}) mm, destination (${task.targetX}, ${task.targetY}) mm.`;
    if (!relayUrl()) {
      console.info(`DeskDozer task packet: ${packet}`);
      Alert.alert('No relay set', `${summary}\n\nSet EXPO_PUBLIC_RELAY_URL in .env.local to send from the app. Until then, send this packet from the laptop:\n\n${packet}\n\npython3 tools/send_task.py ${task.x} ${task.y} ${task.targetX} ${task.targetY} --sequence ${sent} --serial /dev/cu.usbmodem…`);
      return;
    }
    sendingRef.current = true;
    setSending(true);
    let reply: RobotReply;
    try {
      reply = await sendTask(packet);
    } finally {
      sendingRef.current = false;
      setSending(false);
    }
    Haptics.notificationAsync(reply.result === 'ACK' ? Haptics.NotificationFeedbackType.Success : Haptics.NotificationFeedbackType.Error);
    const [title, message] = describeReply(reply, sent);
    Alert.alert(title, `${summary}\n\n${message}`);
  };

  const exportImage = async () => {
    try {
      const permission = await MediaLibrary.requestPermissionsAsync();
      if (!permission.granted) return Alert.alert('Permission needed', 'Photo access is required to save the layout.');
      const uri = await captureRef(exportRef, { format: 'png', quality: 1 });
      await MediaLibrary.saveToLibraryAsync(uri);
      Haptics.notificationAsync(Haptics.NotificationFeedbackType.Success);
      Alert.alert('Saved', 'The arranged tabletop was saved to Photos.');
    } catch {
      Alert.alert('Could not save', 'Please try exporting the image again.');
    }
  };

  const onCanvasLayout = (event: LayoutChangeEvent) => setCanvas(event.nativeEvent.layout);

  if (step === 'start') {
    return (
      <SafeAreaView style={styles.startScreen}>
        <StatusBar style="dark" />
        <View style={styles.startContent}>
        <Text style={styles.mainTitle}>DeskDozer</Text>
        <View style={styles.actions}>
          <PrimaryButton label="Take Photo" onPress={() => choosePhoto(true)} />
          <Pressable style={styles.secondaryButton} onPress={() => choosePhoto(false)}><Text style={styles.secondaryLabel}>Choose from Photos</Text></Pressable>
        </View>
        </View>
      </SafeAreaView>
    );
  }

  return (
    <View style={styles.editorScreen}>
      <StatusBar style="light" />
      <View style={styles.editorHeader}>
        <Pressable hitSlop={12} onPress={() => setStep(step === 'arrange' ? 'boundary' : 'start')}><Text style={styles.headerAction}>{step === 'arrange' ? 'Boundary' : 'Cancel'}</Text></Pressable>
        <Text style={styles.headerTitle}>{step === 'arrange' ? 'Arrange' : 'Set Table'}</Text>
        {step === 'boundary' ? <Pressable hitSlop={12} disabled={!!boundaryIssue} onPress={runDetection}><Text style={[styles.headerActionStrong, boundaryIssue ? styles.headerActionDisabled : null]}>Detect</Text></Pressable>
          : step === 'arrange' ? <Pressable hitSlop={12} onPress={exportImage}><Text style={styles.headerActionStrong}>Save</Text></Pressable> : <View style={{ width: 44 }} />}
      </View>
      <View style={styles.canvas} onLayout={onCanvasLayout}>
        {photo && imageFrame && (
          <ViewShot ref={exportRef} style={[styles.exportSurface, imageFrame]} options={{ format: 'png', quality: 1 }}>
            {step === 'boundary' || step === 'detecting' ? <>
              <Image source={{ uri: photo.uri }} style={StyleSheet.absoluteFill} resizeMode="stretch" />
              <BoundaryEditor boundary={boundary} onChange={setBoundary} width={imageFrame.width} height={imageFrame.height} disabled={step === 'detecting'} invalid={!!boundaryIssue} />
            </> : <ObjectEditor ref={editorRef} photo={photo} boundary={boundary} objects={objects} width={imageFrame.width} height={imageFrame.height} onHistoryChange={setHistoryState} />}
          </ViewShot>
        )}
        {step === 'detecting' && <View style={styles.detectingOverlay}><View style={styles.detectingCard}>
          <ActivityIndicator color="#0A84FF" /><Text style={styles.detectingTitle}>Finding objects</Text><Text style={styles.detectingCopy}>Analyzing object boundaries…</Text>
        </View></View>}
      </View>
      {step === 'boundary' && <View style={styles.helpBar}>
        <Text style={styles.helpTitle}>{boundaryIssue ? 'Fix the corners' : 'Mark the four corners'}</Text>
        <Text style={[styles.helpCopy, boundaryIssue ? styles.helpWarning : null]}>{boundaryIssue ?? 'Drag FL, FR, BR and BL onto the corner markers of the mat. FL is the front left corner, where HOME is.'}</Text>
      </View>}
      {step === 'arrange' && <View style={styles.toolBar}>
        <ToolButton label="Undo" glyph="↶" disabled={!historyState.canUndo} onPress={() => editorRef.current?.undo()} />
        <ToolButton label="Redo" glyph="↷" disabled={!historyState.canRedo} onPress={() => editorRef.current?.redo()} />
        <View style={styles.toolDivider} />
        <ToolButton label="Reset" glyph="↺" onPress={() => editorRef.current?.reset()} />
        <ToolButton label="Detect" glyph="◎" onPress={runDetection} />
        <View style={styles.toolDivider} />
        <ToolButton label={sending ? 'Sending' : 'Send'} glyph="➤" disabled={sending} onPress={sendMovedObject} />
      </View>}
    </View>
  );
}

// The alert title and text for the robot's answer to one packet.
function describeReply(reply: RobotReply, sequence: number): [string, string] {
  switch (reply.result) {
    case 'ACK':
      return ['Task stored', `The robot answered ACK,${reply.sequence ?? sequence}.`];
    case 'NAK':
      return ['Robot rejected the task', 'The robot answered NAK and kept its previous task. Press Send to try again.'];
    case 'TIMEOUT':
      return ['No answer', `${reply.detail ?? 'The robot did not answer in time.'} Check the USB cable and the relay window, then press Send again.`];
    default:
      return ['Could not send', `${reply.detail ?? 'The relay could not be reached.'} Check that relay.py is running and that the phone is on the same network as the laptop.`];
  }
}

function PrimaryButton({ label, onPress }: { label: string; onPress: () => void }) {
  return <Pressable style={({ pressed }) => [styles.primaryButton, pressed && styles.pressed]} onPress={onPress}><Text style={styles.primaryLabel}>{label}</Text></Pressable>;
}

function ToolButton({ label, glyph, disabled, onPress }: { label: string; glyph: string; disabled?: boolean; onPress: () => void }) {
  return <Pressable disabled={disabled} onPress={onPress} style={({ pressed }) => [styles.toolButton, pressed && !disabled && styles.pressed]}>
    <Text style={[styles.toolGlyph, disabled && styles.toolDisabled]}>{glyph}</Text><Text style={[styles.toolLabel, disabled && styles.toolDisabled]}>{label}</Text>
  </Pressable>;
}

const styles = StyleSheet.create({
  startScreen: { flex: 1, backgroundColor: '#F7F7F5', paddingTop: Platform.OS === 'android' ? 24 : 0 },
  startContent: { flex: 1, paddingHorizontal: 24, paddingTop: 20, paddingBottom: 12 },
  brandRow: { flexDirection: 'row', alignItems: 'center', gap: 10 },
  brandMark: { width: 30, height: 30, borderRadius: 8, backgroundColor: '#111214', alignItems: 'center', justifyContent: 'center' },
  brandGlyph: { color: 'white', fontSize: 22, lineHeight: 25, fontWeight: '500' },
  brand: { color: '#111214', fontSize: 17, fontWeight: '600', letterSpacing: -0.2 },
  mainTitle: { marginTop: 32, color: '#111214', fontSize: 40, lineHeight: 46, fontWeight: '700', letterSpacing: -1.2, textAlign: 'center' },
  startCopy: { paddingTop: 72 },
  title: { fontSize: 42, lineHeight: 46, fontWeight: '700', color: '#111214', letterSpacing: -1.4 },
  subtitle: { marginTop: 18, maxWidth: 340, fontSize: 17, lineHeight: 24, color: '#606267', letterSpacing: -0.15 },
  actions: { position: 'absolute', left: 24, right: 24, top: '50%', transform: [{ translateY: -59 }], gap: 12 },
  primaryButton: { minHeight: 54, borderRadius: 13, backgroundColor: '#0A84FF', alignItems: 'center', justifyContent: 'center' },
  primaryLabel: { color: 'white', fontSize: 17, lineHeight: 22, fontWeight: '600', includeFontPadding: false, textAlignVertical: 'center' },
  secondaryButton: { minHeight: 52, borderRadius: 13, borderWidth: StyleSheet.hairlineWidth, borderColor: '#C9C9C7', alignItems: 'center', justifyContent: 'center', backgroundColor: '#FFFFFF' },
  secondaryLabel: { color: '#17181A', fontSize: 17, lineHeight: 22, fontWeight: '500', includeFontPadding: false, textAlignVertical: 'center' },
  footnote: { textAlign: 'center', color: '#818389', fontSize: 13, marginTop: 2 },
  pressed: { opacity: 0.72 },
  editorScreen: { flex: 1, backgroundColor: '#0B0C0E' },
  editorHeader: { paddingTop: Platform.OS === 'ios' ? 56 : 24, height: Platform.OS === 'ios' ? 104 : 72, paddingHorizontal: 18, flexDirection: 'row', alignItems: 'center', justifyContent: 'space-between', backgroundColor: '#121316' },
  headerTitle: { color: '#F5F5F7', fontSize: 17, fontWeight: '600' },
  headerAction: { color: '#AEB0B6', fontSize: 17 },
  headerActionStrong: { color: '#5CADFF', fontSize: 17, fontWeight: '600' },
  headerActionDisabled: { color: '#56575C' },
  canvas: { flex: 1, alignItems: 'center', justifyContent: 'center', overflow: 'hidden' },
  exportSurface: { position: 'absolute', overflow: 'hidden', backgroundColor: '#202124' },
  helpBar: { paddingHorizontal: 24, paddingTop: 17, paddingBottom: Platform.OS === 'ios' ? 32 : 20, backgroundColor: '#121316', borderTopWidth: StyleSheet.hairlineWidth, borderTopColor: '#2A2B2E' },
  helpTitle: { color: '#F4F4F6', fontSize: 15, fontWeight: '600', textAlign: 'center' },
  helpCopy: { color: '#92949A', fontSize: 13, lineHeight: 18, textAlign: 'center', marginTop: 4 },
  helpWarning: { color: '#FF9F0A' },
  detectingOverlay: { position: 'absolute', left: 0, right: 0, top: 0, bottom: 0, alignItems: 'center', justifyContent: 'center', backgroundColor: 'rgba(0,0,0,0.35)' },
  detectingCard: { width: 190, paddingVertical: 22, paddingHorizontal: 20, borderRadius: 16, backgroundColor: 'rgba(27,28,31,0.96)', alignItems: 'center' },
  detectingTitle: { marginTop: 12, color: '#FFFFFF', fontSize: 15, fontWeight: '600' },
  detectingCopy: { marginTop: 4, color: '#A5A6AB', fontSize: 12 },
  toolBar: { paddingTop: 8, paddingBottom: Platform.OS === 'ios' ? 26 : 10, paddingHorizontal: 20, minHeight: Platform.OS === 'ios' ? 88 : 72, flexDirection: 'row', alignItems: 'center', justifyContent: 'space-around', backgroundColor: '#121316', borderTopWidth: StyleSheet.hairlineWidth, borderTopColor: '#2A2B2E' },
  toolButton: { minWidth: 54, height: 50, alignItems: 'center', justifyContent: 'center' },
  toolGlyph: { color: '#E9E9EB', fontSize: 23, lineHeight: 25 },
  toolLabel: { color: '#C4C5C9', fontSize: 11, marginTop: 2 },
  toolDisabled: { color: '#56575C' },
  toolDivider: { width: StyleSheet.hairlineWidth, height: 32, backgroundColor: '#3A3B40', marginHorizontal: 4 },
});

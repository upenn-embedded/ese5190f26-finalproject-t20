import { StatusBar } from 'expo-status-bar';
import * as Haptics from 'expo-haptics';
import * as ImagePicker from 'expo-image-picker';
import * as MediaLibrary from 'expo-media-library';
import { ComponentRef, useMemo, useRef, useState } from 'react';
import { ActivityIndicator, Alert, Image, LayoutChangeEvent, Platform, Pressable, SafeAreaView, StyleSheet, Text, View } from 'react-native';
import ViewShot, { captureRef } from 'react-native-view-shot';
import { BoundaryEditor } from './src/components/BoundaryEditor';
import { ObjectEditor, ObjectEditorHandle } from './src/components/ObjectEditor';
import { detectObjects } from './src/detection/colorSegmentation';
import { fitImage } from './src/geometry';
import { DetectedObject, Photo, RectBoundary, Size } from './src/types';

type Step = 'start' | 'boundary' | 'detecting' | 'arrange';
const INITIAL_BOUNDARY: RectBoundary = { cx: 0.5, cy: 0.5, width: 0.82, height: 0.64, rotation: 0 };

export default function App() {
  const [step, setStep] = useState<Step>('start');
  const [photo, setPhoto] = useState<Photo | null>(null);
  const [boundary, setBoundary] = useState(INITIAL_BOUNDARY);
  const [objects, setObjects] = useState<DetectedObject[]>([]);
  const [canvas, setCanvas] = useState<Size>({ width: 1, height: 1 });
  const exportRef = useRef<ComponentRef<typeof ViewShot>>(null);
  const editorRef = useRef<ObjectEditorHandle>(null);
  const [historyState, setHistoryState] = useState({ canUndo: false, canRedo: false });
  const imageFrame = useMemo(() => photo ? fitImage(photo.width, photo.height, canvas.width, canvas.height) : null, [photo, canvas]);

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

  const runDetection = async () => {
    if (!photo) return;
    setHistoryState({ canUndo: false, canRedo: false });
    setStep('detecting');
    try {
      const result = await detectObjects(photo, boundary);
      if (!result.length) {
        setStep('boundary');
        Alert.alert('No objects found', 'Adjust the table boundary and try again. Detection works best when objects contrast clearly with the tabletop.');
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
        {step === 'boundary' ? <Pressable hitSlop={12} onPress={runDetection}><Text style={styles.headerActionStrong}>Detect</Text></Pressable>
          : step === 'arrange' ? <Pressable hitSlop={12} onPress={exportImage}><Text style={styles.headerActionStrong}>Save</Text></Pressable> : <View style={{ width: 44 }} />}
      </View>
      <View style={styles.canvas} onLayout={onCanvasLayout}>
        {photo && imageFrame && (
          <ViewShot ref={exportRef} style={[styles.exportSurface, imageFrame]} options={{ format: 'png', quality: 1 }}>
            {step === 'boundary' || step === 'detecting' ? <>
              <Image source={{ uri: photo.uri }} style={StyleSheet.absoluteFill} resizeMode="stretch" />
              <BoundaryEditor boundary={boundary} onChange={setBoundary} width={imageFrame.width} height={imageFrame.height} disabled={step === 'detecting'} />
            </> : <ObjectEditor ref={editorRef} photo={photo} boundary={boundary} objects={objects} width={imageFrame.width} height={imageFrame.height} onHistoryChange={setHistoryState} />}
          </ViewShot>
        )}
        {step === 'detecting' && <View style={styles.detectingOverlay}><View style={styles.detectingCard}>
          <ActivityIndicator color="#0A84FF" /><Text style={styles.detectingTitle}>Finding objects</Text><Text style={styles.detectingCopy}>Analyzing object boundaries…</Text>
        </View></View>}
      </View>
      {step === 'boundary' && <View style={styles.helpBar}><Text style={styles.helpTitle}>Outline the tabletop</Text><Text style={styles.helpCopy}>Drag the corners to the table edges. Use the round handle to rotate.</Text></View>}
      {step === 'arrange' && <View style={styles.toolBar}>
        <ToolButton label="Undo" glyph="↶" disabled={!historyState.canUndo} onPress={() => editorRef.current?.undo()} />
        <ToolButton label="Redo" glyph="↷" disabled={!historyState.canRedo} onPress={() => editorRef.current?.redo()} />
        <View style={styles.toolDivider} />
        <ToolButton label="Reset" glyph="↺" onPress={() => editorRef.current?.reset()} />
        <ToolButton label="Detect" glyph="◎" onPress={runDetection} />
      </View>}
    </View>
  );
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
  canvas: { flex: 1, alignItems: 'center', justifyContent: 'center', overflow: 'hidden' },
  exportSurface: { position: 'absolute', overflow: 'hidden', backgroundColor: '#202124' },
  helpBar: { paddingHorizontal: 24, paddingTop: 17, paddingBottom: Platform.OS === 'ios' ? 32 : 20, backgroundColor: '#121316', borderTopWidth: StyleSheet.hairlineWidth, borderTopColor: '#2A2B2E' },
  helpTitle: { color: '#F4F4F6', fontSize: 15, fontWeight: '600', textAlign: 'center' },
  helpCopy: { color: '#92949A', fontSize: 13, lineHeight: 18, textAlign: 'center', marginTop: 4 },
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

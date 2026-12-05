// Root screen. Holds all app state and walks through the start, boundary, detecting, arrange,
// planning and preview steps.
import { StatusBar } from 'expo-status-bar';
import * as Haptics from 'expo-haptics';
import * as ImagePicker from 'expo-image-picker';
import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import {
  ActivityIndicator,
  Alert,
  Image,
  KeyboardAvoidingView,
  LayoutChangeEvent,
  Platform,
  Pressable,
  SafeAreaView,
  StyleSheet,
  Text,
  TextInput,
  View,
} from 'react-native';
import { BoundaryEditor } from './src/components/BoundaryEditor';
import { PrimaryButton, ToolButton } from './src/components/Buttons';
import { ObjectEditor, ObjectEditorHandle } from './src/components/ObjectEditor';
import { ObjectInfoList } from './src/components/ObjectInfoList';
import { RoutePreviewBoard } from './src/components/RoutePreviewBoard';
import { WaypointList } from './src/components/WaypointList';
import {
  buildConfigurationGrid,
  configurationBoundaryBlocked,
  configurationClearance,
} from './src/planning/configurationGrid';
import { detectObjects } from './src/photo/objectDetection';
import { detectTableBoundary } from './src/photo/tableMarkers';
import { fitImage } from './src/geometry';
import { prepareArrangeImage } from './src/photo/prepareArrangeImage';
import { measureObjects } from './src/planning/objectMeasurements';
import { INITIAL_ROBOT_POSE, planObjectMove } from './src/planning/pathPlanning';
import { PlannedRoute, RobotWaypoint } from './src/planning/planTypes';
import { objectsAfterMoves } from './src/planning/planningBoard';
import { buildRobotUpload, commandsForRoute, esp32Url } from './src/robot/robotUpload';
import { DetectedObject, ObjectPosition, Photo, RectBoundary, Size } from './src/types';

type Step = 'start' | 'boundary' | 'detecting' | 'arrange' | 'planning' | 'preview';
// Sub-steps of each planning cycle: select object, configuration grid, find path.
type PlanningStep = 0 | 1 | 2;
type PlanningCycle = {
  selectedObjectId: string;
  completedIds: string[];
  robotStart: RobotWaypoint;
  route: PlannedRoute | null;
};
const INITIAL_BOUNDARY: RectBoundary = { cx: 0.5, cy: 0.5, width: 0.82, height: 0.64, rotation: 0 };
const ARRANGE_BOUNDARY: RectBoundary = { cx: 0.5, cy: 0.5, width: 1, height: 1, rotation: 0 };

// Labels shown in the header and the planning stepper.

function backLabel(step: Step) {
  return step === 'planning' || step === 'preview' ? 'Back' : step === 'arrange' ? 'Boundary' : 'Cancel';
}

function headerTitleText(step: Step) {
  return step === 'preview'
    ? 'Route Preview'
    : step === 'planning'
      ? 'Path Planning'
      : step === 'arrange'
        ? 'Arrange'
        : 'Set Table';
}

function planningStepName(planningStep: PlanningStep) {
  return planningStep === 0 ? 'Select object' : planningStep === 1 ? 'Configuration grid' : 'Find path';
}

function routeStatusText(plannedRoute: PlannedRoute | null, remainingCount: number) {
  return !plannedRoute
    ? 'Searching…'
    : plannedRoute.status === 'found'
      ? remainingCount
        ? 'Route found · Next object is ready'
        : 'All object routes found'
      : plannedRoute.status === 'search-limit'
        ? 'Search limit reached; route not confirmed'
        : 'No route found at this resolution';
}

export default function App() {
  // State
  const [step, setStep] = useState<Step>('start');
  const [photo, setPhoto] = useState<Photo | null>(null);
  const [arrangePhoto, setArrangePhoto] = useState<Photo | null>(null);
  const [boundary, setBoundary] = useState(INITIAL_BOUNDARY);
  const [objects, setObjects] = useState<DetectedObject[]>([]);
  const [arrangePositions, setArrangePositions] = useState<ObjectPosition[]>([]);
  const [planningCycles, setPlanningCycles] = useState<PlanningCycle[]>([]);
  const [cycleIndex, setCycleIndex] = useState(0);
  const [planningStep, setPlanningStep] = useState<PlanningStep>(0);
  const [autoAdvance, setAutoAdvance] = useState(false);
  const [espIpAddress, setEspIpAddress] = useState('');
  const [isSending, setIsSending] = useState(false);
  const [sendStatus, setSendStatus] = useState<string | null>(null);
  const sendingRef = useRef(false);
  const [canvas, setCanvas] = useState<Size>({ width: 0, height: 0 });
  const editorRef = useRef<ObjectEditorHandle>(null);
  const [historyState, setHistoryState] = useState({ canUndo: false, canRedo: false });
  const [detectionPhase, setDetectionPhase] = useState<'objects' | 'crop'>('objects');
  const [isFindingMarkers, setIsFindingMarkers] = useState(false);
  const [markersFound, setMarkersFound] = useState(false);

  // Derived values
  const displayedPhoto = step === 'arrange' || step === 'planning' || step === 'preview' ? arrangePhoto : photo;
  const eligibleObjects = useMemo(
    () =>
      objects.filter((object) => {
        const position = arrangePositions.find((item) => item.id === object.id);
        return position && (position.dx !== 0 || position.dy !== 0);
      }),
    [objects, arrangePositions],
  );
  const currentCycle = planningCycles[cycleIndex];
  const selectedObjectId = currentCycle?.selectedObjectId ?? null;
  const completedIds = currentCycle?.completedIds ?? [];
  const plannedRoute = currentCycle?.route ?? null;
  const boardObjects = useMemo(
    () => objectsAfterMoves(objects, arrangePositions, completedIds),
    [objects, arrangePositions, completedIds],
  );
  const remainingObjects = useMemo(
    () => eligibleObjects.filter((object) => object.id !== selectedObjectId && !completedIds.includes(object.id)),
    [eligibleObjects, selectedObjectId, completedIds],
  );
  const allRoutesFound =
    eligibleObjects.length > 0 &&
    planningCycles.length === eligibleObjects.length &&
    planningCycles.every((cycle) => cycle.route?.status === 'found');
  const previewCommands = useMemo(
    () =>
      allRoutesFound
        ? planningCycles.flatMap((cycle) =>
            cycle.route?.status === 'found' ? commandsForRoute(cycle.route, cycle.robotStart) : [],
          )
        : [],
    [allRoutesFound, planningCycles],
  );
  const imageFrame = useMemo(
    () =>
      displayedPhoto && canvas.width > 0 && canvas.height > 0
        ? fitImage(displayedPhoto.width, displayedPhoto.height, canvas.width, canvas.height)
        : null,
    [displayedPhoto, canvas],
  );
  const objectMeasurements = useMemo(
    () => (arrangePhoto ? measureObjects(objects, arrangePositions) : []),
    [arrangePhoto, arrangePositions, objects],
  );
  const selectedMeasurement = objectMeasurements.find((item) => item.id === selectedObjectId);
  const plannerBoundaryBlockedIds = useMemo(() => {
    const movedIds = new Set(eligibleObjects.map((object) => object.id));
    return objectMeasurements
      .filter(
        (item) =>
          movedIds.has(item.id) &&
          configurationBoundaryBlocked(item.finalCentroidCm, configurationClearance(item.longestSpanCm)),
      )
      .map((item) => item.id);
  }, [eligibleObjects, objectMeasurements]);
  const clearanceCm = selectedMeasurement ? configurationClearance(selectedMeasurement.longestSpanCm) : 0;
  const blockedGridRuns = useMemo(
    () =>
      step === 'planning' && planningStep >= 1 && selectedObjectId
        ? buildConfigurationGrid(boardObjects, selectedObjectId, clearanceCm)
        : [],
    [step, planningStep, boardObjects, selectedObjectId, clearanceCm],
  );

  // Planning effects

  // Route search for the current cycle. It runs in a timeout so the Find path step can
  // show "Searching…" before the synchronous search blocks the JS thread.
  useEffect(() => {
    if (step !== 'planning' || planningStep !== 2 || !currentCycle || currentCycle.route) return;
    let cancelled = false;
    const timer = setTimeout(() => {
      const route = planObjectMove(
        boardObjects,
        currentCycle.selectedObjectId,
        arrangePositions,
        currentCycle.robotStart,
        currentCycle.completedIds.at(-1),
      );
      if (!cancelled)
        setPlanningCycles((cycles) =>
          cycles.map((cycle, index) => (index === cycleIndex ? { ...cycle, route } : cycle)),
        );
    }, 0);
    return () => {
      cancelled = true;
      clearTimeout(timer);
    };
  }, [step, planningStep, currentCycle, cycleIndex, boardObjects, arrangePositions]);

  // Used by Next and by auto-advance. After Find path it opens the next cycle (an existing one,
  // or a new one for a random remaining object), or the preview once every object has a route.
  const advancePlanning = useCallback(() => {
    if (planningStep < 2) {
      setPlanningStep((planningStep + 1) as PlanningStep);
      return;
    }
    if (plannedRoute?.status !== 'found') return;
    if (!remainingObjects.length) {
      if (allRoutesFound) setStep('preview');
      return;
    }
    if (planningCycles[cycleIndex + 1]) {
      setCycleIndex(cycleIndex + 1);
      setPlanningStep(0);
      return;
    }
    const selected = remainingObjects[Math.floor(Math.random() * remainingObjects.length)];
    const next: PlanningCycle = {
      selectedObjectId: selected.id,
      completedIds: [...completedIds, selectedObjectId!],
      robotStart: plannedRoute.waypoints[plannedRoute.waypoints.length - 1],
      route: null,
    };
    setPlanningCycles((cycles) => [...cycles, next]);
    setCycleIndex(cycleIndex + 1);
    setPlanningStep(0);
  }, [
    planningStep,
    plannedRoute,
    remainingObjects,
    allRoutesFound,
    planningCycles,
    cycleIndex,
    completedIds,
    selectedObjectId,
  ]);

  // Auto-advance waits on the Find path step until a route is found.
  useEffect(() => {
    if (step !== 'planning' || !autoAdvance) return;
    if (planningStep === 2 && plannedRoute?.status !== 'found') return;
    const timer = setTimeout(advancePlanning, 0);
    return () => clearTimeout(timer);
  }, [step, autoAdvance, planningStep, plannedRoute, advancePlanning]);

  // Actions

  const choosePhoto = async (camera: boolean) => {
    const permission = camera
      ? await ImagePicker.requestCameraPermissionsAsync()
      : await ImagePicker.requestMediaLibraryPermissionsAsync();
    if (!permission.granted) {
      Alert.alert(
        'Permission needed',
        camera ? 'Camera access is required to take a photo.' : 'Photo access is required to choose an image.',
      );
      return;
    }
    const result = camera
      ? await ImagePicker.launchCameraAsync({ mediaTypes: ['images'], quality: 1 })
      : await ImagePicker.launchImageLibraryAsync({ mediaTypes: ['images'], quality: 1 });
    if (result.canceled) return;
    const asset = result.assets[0];
    const nextPhoto = { uri: asset.uri, width: asset.width, height: asset.height };
    setIsFindingMarkers(true);
    let detectedBoundary: RectBoundary | null = null;
    try {
      detectedBoundary = await detectTableBoundary(nextPhoto);
    } catch {
      // The boundary editor remains available when a photo cannot be scanned.
    } finally {
      setIsFindingMarkers(false);
    }
    setPhoto(nextPhoto);
    setArrangePhoto(null);
    setBoundary(detectedBoundary ?? INITIAL_BOUNDARY);
    setMarkersFound(detectedBoundary !== null);
    setObjects([]);
    setArrangePositions([]);
    setPlanningCycles([]);
    setCycleIndex(0);
    setStep('boundary');
  };

  const runDetection = async () => {
    if (!photo) return;
    setHistoryState({ canUndo: false, canRedo: false });
    setDetectionPhase('objects');
    setStep('detecting');
    try {
      const result = await detectObjects(photo, boundary);
      if (!result.length) {
        setStep('boundary');
        Alert.alert(
          'No objects found',
          'Adjust the table boundary and try again. Detection works best when objects contrast clearly with the tabletop.',
        );
        return;
      }
      setDetectionPhase('crop');
      let arranged;
      try {
        arranged = await prepareArrangeImage(photo, boundary, result);
      } catch (error) {
        setStep('boundary');
        Alert.alert(
          'Could not crop selection',
          error instanceof Error ? error.message : 'Adjust the table boundary and try again.',
        );
        return;
      }
      if (!arranged.objects.length) {
        setStep('boundary');
        Alert.alert('No objects in selection', 'Adjust the table boundary and try again.');
        return;
      }
      setArrangePhoto(arranged.photo);
      setObjects(arranged.objects);
      setArrangePositions(arranged.objects.map((object) => ({ id: object.id, dx: 0, dy: 0 })));
      setPlanningCycles([]);
      setCycleIndex(0);
      setStep('arrange');
      Haptics.notificationAsync(Haptics.NotificationFeedbackType.Success);
    } catch (error) {
      setStep('boundary');
      Alert.alert('Detection failed', error instanceof Error ? error.message : 'Please try again.');
    }
  };

  const startPlanning = () => {
    if (!eligibleObjects.length) return;
    const selected = eligibleObjects[Math.floor(Math.random() * eligibleObjects.length)];
    setPlanningCycles([
      { selectedObjectId: selected.id, completedIds: [], robotStart: INITIAL_ROBOT_POSE, route: null },
    ]);
    setCycleIndex(0);
    setPlanningStep(0);
    setAutoAdvance(false);
    setSendStatus(null);
    setStep('planning');
  };

  const removeObject = (id: string) => {
    editorRef.current?.removeObject(id);
    setObjects((current) => current.filter((object) => object.id !== id));
    setArrangePositions((current) => current.filter((position) => position.id !== id));
  };

  const sendRobotWaypoints = async () => {
    if (sendingRef.current) return;
    let timeout: ReturnType<typeof setTimeout> | undefined;
    try {
      const commands = buildRobotUpload(planningCycles, eligibleObjects.length);
      const url = esp32Url(espIpAddress);
      sendingRef.current = true;
      setIsSending(true);
      setSendStatus(null);
      const controller = new AbortController();
      timeout = setTimeout(() => controller.abort(), 15000);
      const response = await fetch(url, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ commands }),
        signal: controller.signal,
      });
      if (!response.ok) {
        const detail = await response.text();
        throw new Error(detail || `ESP32 returned HTTP ${response.status}.`);
      }
      const message = `ESP32 accepted ${commands.length} move commands`;
      setSendStatus(message);
      Alert.alert('Sent to ESP32', message);
    } catch (error) {
      const message =
        error instanceof Error && error.name === 'AbortError'
          ? 'ESP32 did not respond within 15 seconds.'
          : error instanceof Error
            ? error.message
            : 'Could not send the route.';
      setSendStatus(message);
      Alert.alert('Send failed', message);
    } finally {
      if (timeout) clearTimeout(timeout);
      sendingRef.current = false;
      setIsSending(false);
    }
  };

  const onCanvasLayout = (event: LayoutChangeEvent) => setCanvas(event.nativeEvent.layout);

  // Render

  if (step === 'start') {
    return (
      <SafeAreaView style={styles.startScreen}>
        <StatusBar style="dark" />
        <View style={styles.startContent}>
          <Text style={styles.mainTitle}>DeskDozer</Text>
          <View style={styles.actions}>
            <PrimaryButton label="Take Photo" disabled={isFindingMarkers} onPress={() => choosePhoto(true)} />
            <Pressable disabled={isFindingMarkers} style={styles.secondaryButton} onPress={() => choosePhoto(false)}>
              <Text style={styles.secondaryLabel}>Choose from Photos</Text>
            </Pressable>
            {isFindingMarkers && (
              <View style={styles.markerProgress}>
                <ActivityIndicator color="#0A84FF" />
                <Text style={styles.markerProgressText}>Finding table markers…</Text>
              </View>
            )}
          </View>
        </View>
      </SafeAreaView>
    );
  }

  return (
    <KeyboardAvoidingView style={styles.editorScreen} behavior={Platform.OS === 'ios' ? 'padding' : 'height'}>
      <StatusBar style="light" />
      <View style={styles.editorHeader}>
        <Pressable
          hitSlop={12}
          onPress={() => {
            if (step === 'preview') {
              setAutoAdvance(false);
              setStep('planning');
            } else setStep(step === 'planning' ? 'arrange' : step === 'arrange' ? 'boundary' : 'start');
          }}
        >
          <Text style={styles.headerAction}>{backLabel(step)}</Text>
        </Pressable>
        <Text style={styles.headerTitle}>{headerTitleText(step)}</Text>
        {step === 'boundary' ? (
          <Pressable hitSlop={12} onPress={runDetection}>
            <Text style={styles.headerActionStrong}>Detect</Text>
          </Pressable>
        ) : step === 'arrange' ? (
          <Pressable hitSlop={12} disabled={!eligibleObjects.length} onPress={startPlanning}>
            <Text style={[styles.headerActionStrong, !eligibleObjects.length && styles.headerActionDisabled]}>
              Start
            </Text>
          </Pressable>
        ) : (
          <View style={{ width: 44 }} />
        )}
      </View>
      <View style={styles.canvas} onLayout={onCanvasLayout}>
        {displayedPhoto && imageFrame && (
          <View style={[styles.exportSurface, imageFrame]}>
            {step === 'boundary' || step === 'detecting' ? (
              <>
                <Image source={{ uri: displayedPhoto.uri }} style={StyleSheet.absoluteFill} resizeMode="stretch" />
                <BoundaryEditor
                  boundary={boundary}
                  onChange={setBoundary}
                  width={imageFrame.width}
                  height={imageFrame.height}
                  disabled={step === 'detecting'}
                />
              </>
            ) : step === 'preview' ? (
              <RoutePreviewBoard
                photo={displayedPhoto}
                boundary={ARRANGE_BOUNDARY}
                objects={objects}
                cycles={planningCycles}
                width={imageFrame.width}
                height={imageFrame.height}
              />
            ) : (
              <ObjectEditor
                ref={editorRef}
                photo={displayedPhoto}
                boundary={ARRANGE_BOUNDARY}
                objects={objects}
                width={imageFrame.width}
                height={imageFrame.height}
                onHistoryChange={setHistoryState}
                onPositionsChange={setArrangePositions}
                readOnly={step === 'planning'}
                robotPose={step === 'planning' ? currentCycle?.robotStart : INITIAL_ROBOT_POSE}
                selectedObjectId={step === 'planning' ? selectedObjectId : null}
                completedObjectIds={step === 'planning' ? completedIds : []}
                plannerBoundaryBlockedIds={step === 'arrange' ? plannerBoundaryBlockedIds : []}
                blockedGridRuns={blockedGridRuns}
                plannedRoute={step === 'planning' && planningStep === 2 ? plannedRoute : null}
              />
            )}
          </View>
        )}
        {step === 'detecting' && (
          <View style={styles.detectingOverlay}>
            <View style={styles.detectingCard}>
              <ActivityIndicator color="#0A84FF" />
              <Text style={styles.detectingTitle}>
                {detectionPhase === 'crop' ? 'Preparing layout' : 'Finding objects'}
              </Text>
              <Text style={styles.detectingCopy}>
                {detectionPhase === 'crop' ? 'Straightening selected region…' : 'Analyzing object boundaries…'}
              </Text>
            </View>
          </View>
        )}
      </View>
      {step === 'boundary' && (
        <View style={styles.helpBar}>
          <Text style={styles.helpTitle}>Outline the tabletop</Text>
          {/* Prettier would split this text into separate JSX children. */}
          {/* prettier-ignore */}
          <Text style={styles.helpCopy}>
            {markersFound
              ? 'Three blue markers and one red marker found. Red marks the bottom-right corner.'
              : 'Place three blue markers and one red marker at the corners. Red marks the bottom-right corner.'
            } Adjust the handles if needed.
          </Text>
        </View>
      )}
      {step === 'planning' && planningStep === 2 && plannedRoute?.status === 'found' && currentCycle && (
        <WaypointList commands={commandsForRoute(plannedRoute, currentCycle.robotStart)} />
      )}
      {step === 'planning' && (
        <View style={styles.stepper}>
          {/* Prettier would split this text into separate JSX children. */}
          {/* prettier-ignore */}
          <Text style={styles.stepTitle}>
            Object {cycleIndex + 1} of {eligibleObjects.length} ·
            Step {planningStep + 1} of 3 · {planningStepName(planningStep)}
          </Text>
          {planningStep === 1 && <Text style={styles.stepDetail}>Obstacle clearance: {clearanceCm.toFixed(1)} cm</Text>}
          {planningStep === 2 && (
            <Text style={styles.stepDetail}>{routeStatusText(plannedRoute, remainingObjects.length)}</Text>
          )}
          {planningStep === 2 && plannedRoute?.status === 'found' && (
            <Text style={styles.stepDetail}>Blue: robot · Yellow: object</Text>
          )}
          <View style={styles.stepControls}>
            <Pressable
              disabled={planningStep === 0 && cycleIndex === 0}
              onPress={() => {
                setAutoAdvance(false);
                if (planningStep > 0) setPlanningStep((current) => (current - 1) as PlanningStep);
                else {
                  setCycleIndex((index) => index - 1);
                  setPlanningStep(2);
                }
              }}
            >
              <Text style={[styles.stepControl, planningStep === 0 && cycleIndex === 0 && styles.stepControlDisabled]}>
                Previous
              </Text>
            </Pressable>
            <Pressable onPress={() => setAutoAdvance((current) => !current)}>
              <Text style={styles.stepControl}>Auto-advance: {autoAdvance ? 'On' : 'Off'}</Text>
            </Pressable>
            <Pressable disabled={planningStep === 2 && plannedRoute?.status !== 'found'} onPress={advancePlanning}>
              <Text
                style={[
                  styles.stepControl,
                  planningStep === 2 && plannedRoute?.status !== 'found' && styles.stepControlDisabled,
                ]}
              >
                {planningStep === 2 && allRoutesFound && cycleIndex === planningCycles.length - 1 ? 'Preview' : 'Next'}
              </Text>
            </Pressable>
          </View>
        </View>
      )}
      {step === 'preview' && (
        <>
          <View style={styles.previewInfo}>
            <Text style={styles.stepTitle}>All {eligibleObjects.length} object routes planned</Text>
            <Text style={styles.stepDetail}>Illustrative playback · Blue: robot · Yellow: object</Text>
          </View>
          <WaypointList commands={previewCommands} showObjectNumbers />
          <View style={styles.sendPanel}>
            <TextInput
              accessibilityLabel="ESP32 IP address"
              placeholder="ESP32 IP address"
              placeholderTextColor="#777A82"
              value={espIpAddress}
              onChangeText={(value) => {
                setEspIpAddress(value);
                setSendStatus(null);
              }}
              autoCapitalize="none"
              autoCorrect={false}
              style={styles.ipInput}
            />
            <Pressable
              disabled={isSending}
              onPress={sendRobotWaypoints}
              style={[styles.sendButton, isSending && styles.sendButtonDisabled]}
            >
              {isSending ? (
                <ActivityIndicator color="#FFFFFF" />
              ) : (
                <Text style={styles.sendButtonText}>Send to ESP32</Text>
              )}
            </Pressable>
            {sendStatus && <Text style={styles.sendStatus}>{sendStatus}</Text>}
          </View>
        </>
      )}
      {step === 'arrange' && (
        <ObjectInfoList
          items={objectMeasurements}
          plannerBoundaryBlockedIds={plannerBoundaryBlockedIds}
          onRemove={removeObject}
        />
      )}
      {step === 'arrange' && (
        <View style={styles.toolBar}>
          <ToolButton
            label="Undo"
            glyph="↶"
            disabled={!historyState.canUndo}
            onPress={() => editorRef.current?.undo()}
          />
          <ToolButton
            label="Redo"
            glyph="↷"
            disabled={!historyState.canRedo}
            onPress={() => editorRef.current?.redo()}
          />
          <View style={styles.toolDivider} />
          <ToolButton label="Reset" glyph="↺" onPress={() => editorRef.current?.reset()} />
          <ToolButton label="Detect" glyph="◎" onPress={runDetection} />
        </View>
      )}
    </KeyboardAvoidingView>
  );
}

const styles = StyleSheet.create({
  startScreen: { flex: 1, backgroundColor: '#F7F7F5', paddingTop: Platform.OS === 'android' ? 24 : 0 },
  startContent: { flex: 1, paddingHorizontal: 24, paddingTop: 20, paddingBottom: 12 },
  brandRow: { flexDirection: 'row', alignItems: 'center', gap: 10 },
  brandMark: {
    width: 30,
    height: 30,
    borderRadius: 8,
    backgroundColor: '#111214',
    alignItems: 'center',
    justifyContent: 'center',
  },
  brandGlyph: { color: 'white', fontSize: 22, lineHeight: 25, fontWeight: '500' },
  brand: { color: '#111214', fontSize: 17, fontWeight: '600', letterSpacing: -0.2 },
  mainTitle: {
    marginTop: 32,
    color: '#111214',
    fontSize: 40,
    lineHeight: 46,
    fontWeight: '700',
    letterSpacing: -1.2,
    textAlign: 'center',
  },
  startCopy: { paddingTop: 72 },
  title: { fontSize: 42, lineHeight: 46, fontWeight: '700', color: '#111214', letterSpacing: -1.4 },
  subtitle: { marginTop: 18, maxWidth: 340, fontSize: 17, lineHeight: 24, color: '#606267', letterSpacing: -0.15 },
  actions: { position: 'absolute', left: 24, right: 24, top: '50%', transform: [{ translateY: -59 }], gap: 12 },
  markerProgress: { flexDirection: 'row', alignItems: 'center', justifyContent: 'center', gap: 10, marginTop: 12 },
  markerProgressText: { color: '#606267', fontSize: 14 },
  secondaryButton: {
    minHeight: 52,
    borderRadius: 13,
    borderWidth: StyleSheet.hairlineWidth,
    borderColor: '#C9C9C7',
    alignItems: 'center',
    justifyContent: 'center',
    backgroundColor: '#FFFFFF',
  },
  secondaryLabel: {
    color: '#17181A',
    fontSize: 17,
    lineHeight: 22,
    fontWeight: '500',
    includeFontPadding: false,
    textAlignVertical: 'center',
  },
  footnote: { textAlign: 'center', color: '#818389', fontSize: 13, marginTop: 2 },
  editorScreen: { flex: 1, backgroundColor: '#0B0C0E' },
  editorHeader: {
    paddingTop: Platform.OS === 'ios' ? 56 : 24,
    height: Platform.OS === 'ios' ? 104 : 72,
    paddingHorizontal: 18,
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'space-between',
    backgroundColor: '#121316',
  },
  headerTitle: { color: '#F5F5F7', fontSize: 17, fontWeight: '600' },
  headerAction: { color: '#AEB0B6', fontSize: 17 },
  headerActionStrong: { color: '#5CADFF', fontSize: 17, fontWeight: '600' },
  headerActionDisabled: { color: '#56575C' },
  stepper: {
    paddingHorizontal: 20,
    paddingTop: 12,
    paddingBottom: Platform.OS === 'ios' ? 30 : 16,
    backgroundColor: '#121316',
    borderTopWidth: StyleSheet.hairlineWidth,
    borderTopColor: '#2A2B2E',
  },
  stepTitle: { color: '#F4F4F6', fontSize: 15, fontWeight: '600', textAlign: 'center' },
  stepDetail: { color: '#AEB0B6', fontSize: 12, marginTop: 4, textAlign: 'center' },
  stepControls: { flexDirection: 'row', alignItems: 'center', justifyContent: 'space-between', marginTop: 12 },
  previewInfo: {
    paddingTop: 10,
    paddingBottom: 8,
    backgroundColor: '#121316',
    borderTopWidth: StyleSheet.hairlineWidth,
    borderTopColor: '#2A2B2E',
  },
  sendPanel: {
    paddingHorizontal: 20,
    paddingTop: 8,
    paddingBottom: Platform.OS === 'ios' ? 30 : 16,
    gap: 8,
    backgroundColor: '#121316',
  },
  ipInput: {
    minHeight: 44,
    borderRadius: 9,
    borderWidth: StyleSheet.hairlineWidth,
    borderColor: '#55575D',
    color: '#F4F4F6',
    paddingHorizontal: 12,
    fontSize: 15,
  },
  sendButton: {
    minHeight: 44,
    borderRadius: 9,
    backgroundColor: '#0A84FF',
    alignItems: 'center',
    justifyContent: 'center',
  },
  sendButtonDisabled: { opacity: 0.6 },
  sendButtonText: { color: '#FFFFFF', fontSize: 15, fontWeight: '600' },
  sendStatus: { color: '#AEB0B6', fontSize: 12, textAlign: 'center' },
  stepControl: { color: '#5CADFF', fontSize: 14, fontWeight: '600' },
  stepControlDisabled: { color: '#56575C' },
  canvas: { flex: 1, alignItems: 'center', justifyContent: 'center', overflow: 'hidden' },
  exportSurface: { position: 'absolute', overflow: 'hidden', backgroundColor: '#202124' },
  helpBar: {
    paddingHorizontal: 24,
    paddingTop: 17,
    paddingBottom: Platform.OS === 'ios' ? 32 : 20,
    backgroundColor: '#121316',
    borderTopWidth: StyleSheet.hairlineWidth,
    borderTopColor: '#2A2B2E',
  },
  helpTitle: { color: '#F4F4F6', fontSize: 15, fontWeight: '600', textAlign: 'center' },
  helpCopy: { color: '#92949A', fontSize: 13, lineHeight: 18, textAlign: 'center', marginTop: 4 },
  detectingOverlay: {
    position: 'absolute',
    left: 0,
    right: 0,
    top: 0,
    bottom: 0,
    alignItems: 'center',
    justifyContent: 'center',
    backgroundColor: 'rgba(0,0,0,0.35)',
  },
  detectingCard: {
    width: 190,
    paddingVertical: 22,
    paddingHorizontal: 20,
    borderRadius: 16,
    backgroundColor: 'rgba(27,28,31,0.96)',
    alignItems: 'center',
  },
  detectingTitle: { marginTop: 12, color: '#FFFFFF', fontSize: 15, fontWeight: '600' },
  detectingCopy: { marginTop: 4, color: '#A5A6AB', fontSize: 12 },
  toolBar: {
    paddingTop: 8,
    paddingBottom: Platform.OS === 'ios' ? 26 : 10,
    paddingHorizontal: 20,
    minHeight: Platform.OS === 'ios' ? 88 : 72,
    flexDirection: 'row',
    alignItems: 'center',
    justifyContent: 'space-around',
    backgroundColor: '#121316',
    borderTopWidth: StyleSheet.hairlineWidth,
    borderTopColor: '#2A2B2E',
  },
  toolDivider: { width: StyleSheet.hairlineWidth, height: 32, backgroundColor: '#3A3B40', marginHorizontal: 4 },
});

# DeskDozer

An iOS-first React Native proof of concept for rearranging objects in a top-down tabletop photo.

## Run

```sh
npm install
npm run ios
```

The app also runs in Expo Go for camera/library testing:

```sh
npm start
```

## Hosted SAM 3 object detection

The app sends a resized crop around the table to Roboflow's hosted SAM 3 concept-segmentation endpoint and requests polygon output for every prompt in `CLOUD_PROMPTS` in `src/photo/objectDetection.ts`. Returned polygons are filtered against the user-defined tabletop boundary, deduplicated, and converted to editor objects.

Copy `.env.example` to `.env.local` and add a Roboflow API key:

```sh
EXPO_PUBLIC_ROBOFLOW_API_KEY=your-roboflow-api-key
```

Reload the app after changing the value. This is a temporary client-side integration: Expo embeds every `EXPO_PUBLIC_` value in the application bundle, so move the API call behind a server before distributing the app.

## Code layout

- `App.tsx`: the root screen. It holds all app state and renders each step.
- `src/photo`: table marker detection, SAM 3 object detection and the straightened arrange image.
- `src/planning`: route planning (approach, push and collision tests), the configuration grid, object measurements and the preview animation.
- `src/robot`: the GO_TO command list sent to the ESP32.
- `src/components`: screen pieces such as the boundary editor, object editor, lists and buttons.
- `src`: constants, geometry helpers, table axes and shared types used across the folders above.

## Implemented

- Camera and photo-library input
- Adjustable, rotatable rectangular table boundary
- Hosted SAM 3 object segmentation with tabletop-boundary filtering
- Direct object dragging with no rotation or resizing
- Boundary and object collision validation; touching is allowed
- Invalid-drop snap-back and haptic feedback
- Locally sampled tabletop-color fill at vacated positions
- Undo, redo, reset, and rerun detection

## Validation

```sh
npx expo lint
npx tsc --noEmit
npm run format:check
npx expo export --platform ios
```

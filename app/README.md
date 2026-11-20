# DeskDozer

An iOS-first React Native app for the DeskDozer robot. The user photographs the mat, marks its four corner markers, drags an object to where it should go, and sends that move to the robot as one task packet.

## Run

```sh
npm install
npm run ios
```

The app also runs in Expo Go for camera/library testing:

```sh
npm start
```

## The corner markers and the board frame

The mat is 1016 × 762 mm with a marker at each corner. After choosing a photo, drag the four labeled handles onto the markers.

| Handle | Corner | Board point (mm) |
| --- | --- | --- |
| FL | front left, the origin and HOME's corner | (0, 0) |
| FR | front right | (1016, 0) |
| BR | back right | (1016, 762) |
| BL | back left | (0, 762) |

The board frame is the one the firmware uses (top-level README, section 5.1): x points right and y points toward the back, in millimeters. The handles start where a photo taken from the front of the mat puts the corners, with FL at the lower left. From the four handles the app computes the planar perspective transform (a homography) between the photo and the board, so positions come out in true millimeters even when the photo is not taken straight from above. The grid drawn over the photo follows that transform, which makes a misplaced corner easy to spot. Detect stays off while the outline is not usable: corners too close together, a corner almost flat, an outline that crosses itself or bends inward, or labels in mirrored order.

The math is in `src/board.ts`, which has no React Native imports. Its tests run in plain Node 22.18 or newer, which strips the TypeScript types by itself:

```sh
npm test
```

## Sending a task to the robot

In the Arrange step, Send takes the object you moved most recently. Its center (the centroid of its outline) and its destination both go through the homography and are rounded to whole millimeters. Then the app builds the packet described in `firmware/PROTOCOL.md`:

```text
@TASK,1,<sequence>,<x>,<y>,<target x>,<target y>*CCCC
```

Before sending, the app checks that an object was moved, that its new spot is free and on the board, that the destination is at least 40 mm from every edge, and that the move is at least 10 mm. The robot still decides whether it can make the push. The sequence number starts at 1, goes up by one for each packet and wraps after 65535.

The phone cannot reach the robot's USB port, so a small relay on the laptop forwards the packet. Start it from `firmware/` with a shared secret in `RELAY_TOKEN`:

```sh
export RELAY_TOKEN="$(python3 -c 'import secrets; print(secrets.token_urlsafe(24))')"
python3 tools/relay.py --serial /dev/cu.usbmodemYOURBOARD
```

Then put the relay's address and the same token in `.env.local`. The relay prints the address when it starts and answers 401 to a send without the right token. The phone and the laptop must be on the same network. For the web build, also start the relay with `--web-origin` set to the page's origin, for example `http://localhost:8081`.

```sh
EXPO_PUBLIC_RELAY_URL=http://192.168.1.10:8765
EXPO_PUBLIC_RELAY_TOKEN=the value of RELAY_TOKEN
```

Reload the app after changing the value. After each Send the app shows the board coordinates and the robot's answer: ACK, NAK, no answer, or an error from the relay or the network. A send gives up after 5 s. Without `EXPO_PUBLIC_RELAY_URL` the app shows the packet and the matching `send_task.py` command instead, so the packet can be sent from the laptop by hand. iOS asks for local network access the first time. `app.json` allows plain HTTP on the local network so that a development build can reach the relay. Receiving a packet never makes the robot move.

## Hosted SAM 3 object detection

The app sends a resized photo to Roboflow's hosted SAM 3 concept-segmentation endpoint and requests polygon output for the prompt `objects on a desk`. Returned polygons are kept when their center lies on the board, deduplicated, and converted to editor objects.

Copy `.env.example` to `.env.local` and add a Roboflow API key:

```sh
EXPO_PUBLIC_ROBOFLOW_API_KEY=your-roboflow-api-key
```

Reload the app after changing the value. This is a temporary client-side integration: Expo embeds every `EXPO_PUBLIC_` value in the application bundle, so move the API call behind a server before distributing the app.

## Implemented

- Camera and photo-library input
- Four-corner board outline on the mat's corner markers, with perspective correction to board millimeters
- Hosted SAM 3 object segmentation, keeping objects whose center is on the board
- Direct object dragging with no rotation or resizing
- Board edge and object collision validation; touching is allowed
- Invalid drops outlined in red, with haptic feedback
- Tabletop-color fill at vacated positions, sampled from the outer band of the board
- Undo, redo, reset, rerun detection, and Photos export
- Sending the most recently moved object to the robot through the laptop relay

## Validation

```sh
npm test
npx expo lint .
npx tsc --noEmit
npx expo export --platform ios
```

Without the `.`, `npx expo lint` checks only `src/`.

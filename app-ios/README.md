# DeskDozer for iPhone and iPad

A native SwiftUI app for DeskDozer. Take a photo of the mat, drag each object to where it belongs, and press Start. The app finds the objects, plans every push, sends the route to the robot and follows its progress until it is back at HOME.

Everything runs on the device. There are no third party packages and nothing to install besides Xcode.

## Install on an iPhone

You need a Mac with Xcode 26 or later and an iPhone or iPad with iOS 17 or later. The phone and the robot must be on the same Wi-Fi network.

1. Open `app-ios/DeskDozer.xcodeproj` in Xcode.
2. In Xcode, open Settings, then Accounts, and add your Apple Account.
3. Select the DeskDozer target, open Signing & Capabilities and choose your team. If Xcode says the bundle identifier is taken, change `com.deskdozer.tabletop` to something of your own.
4. Connect the phone with a cable, turn on Developer Mode under Settings, Privacy & Security, and pick the phone as the run destination.
5. Press Run. On the first launch with a free account, trust the developer under Settings, General, VPN & Device Management.
6. Allow Camera and Local Network when the app asks. Local Network is what lets it reach the robot.

An install signed with a free account works for 7 days. Press Run again to renew it. Teams with the paid Apple Developer Program can use Product, Archive and send the build to TestFlight, so teammates install it without a Mac.

## Set up the mat

* The mat is 1016 × 762 mm (40 × 30 in) and should be a plain, light, neutral color.
* Put a square of saturated yellow tape on each corner, centered on the corner. Each square should be about 20 to 70 mm on a side, for example 50 mm cut from 48 mm tape. Larger squares are not found. Pastel or sticky note yellow is too pale. If a corner is not found you can drag it by hand.
* Objects should be at least 20 percent darker than the mat. Avoid lamps that throw hard shadows.
* Place the robot at HOME before every run: the point midway between the wheels sits 174 mm from the left edge and 174 mm from the front edge, with the blade facing the back of the mat. The Arrange screen draws HOME with these distances.

HOME is far enough from both edges for the robot to turn in place. The app works it out from the robot's size in `DeskDozer/Core/Board.swift`, so it moves on its own when those numbers change.

## Using the app

1. **Photo.** Take a photo of the whole mat from above the front edge, at least 1 m above the mat, or pick one from the library.
2. **Corners.** Check that the four handles sit on the tape. Drag any that do not. A magnifier helps with exact placement.
3. **Arrange.** Drag each object to its new spot. A red object cannot be placed there and says why. Undo and redo are in the toolbar.
4. **Review.** The planned route plays back on the board. Objects the planner could not reach are listed with the reason. Start asks you to confirm that the robot is on HOME and that nothing on the mat moved.
5. **Run.** The app sends the route. The screen shows the robot's state, each object as it is placed, and the time since the start. STOP stays on screen while the robot may be moving. STOP pressed before the route went out keeps it from being sent.

On iPad the app opens in one window, so a run is never followed from two places at once.

Settings holds the robot address and an optional key for the hosted segmentation service. Without a key the app finds objects on the device.

## Object positions

The app finds where the phone was held from the four corner markers. For an object with height, the photo also shows its top and the sides that face the phone, so its outline leans away from the camera. The app finds the edge between the darker sides and the top, and scales the outline back toward the camera's spot on the mat until it covers only the base. The robot pushes this base, and the app reports its center. Flat objects such as paper, prints and coasters keep their outline. An object right below the camera also keeps its outline. In tests with objects up to 60 mm tall, 97 percent of centers are within 30 mm.

Known limit: under soft light the sides look as bright as the top, so the lean cannot be seen. About 3 in 10 objects 60 mm tall are then more than 30 mm off, always toward the back of the mat. Strong light from one side, or a photo taken from higher up, helps.

## Planning

The planner picks a straight push from behind whenever the robot can reach the spot behind the object. It turns with an object only when no straight push fits. For example, an object 250 to 300 mm from an edge leaves no room for the robot to turn in behind it. A turn with the object on the blade swings it around the axle, which shows as a V in the preview. The choice is made one push at a time, so a plan can still contain a turned push where another order of objects would have allowed only straight ones. Where a drive would cross itself, the robot turns at the crossing instead, if it has room. Drives are planned on a grid, which can miss a narrow gap. When every object is routed but there is no way back to HOME, the planner tries again on other grids for the rest of its time.

When no order of the objects routes them all, for example when two objects trade places, the planner can park one. It pushes the object to a free spot and later from there to its target. The spot is the one with the most room from the other objects, their targets, the lines to them, the edges and HOME, with a small preference for short pushes. Only objects that have their own target are parked, so every object ends at its start or at its target. The route holds a parking push as plain path points, so the robot still sees one object cycle per object.

Parking is on, with up to two parks per plan (`RoutePlanner.parkLimit`). The firmware drives to every point the same way whatever its type, so a parking push drives like any other push. The Review preview pushes a parked object to its spot, leaves it there and later pushes it on to its target, and its thick line passes through the spot, which a P marks. Its row and the Start confirmation say that it is moved aside first. On the Run map it moves to its spot once the robot reports a point past the parking push. Its row says Next while the robot drives to it, Pushing while the robot is on that push and Parked until its own push starts. The object whose leg holds the parking push says Waiting until then. The robot's placed count leaves parking pushes out, because they use path points, so an object counts as placed only when its own push ends at its target.

Each plan has 1.5 s. A benchmark in the planner tests places blocks at random, keeps their starts and their targets a minimum distance apart, and plans 40 layouts for each case within that limit, without and with parking. The table comes from a Release build on a busy Mac simulator, with 0 flawed routes. A plan that reaches the limit stops and reports the objects it had no time for. The table counts layouts where every object is routed and the robot returns HOME.

| Objects | Parking | 200 mm apart | 280 mm apart | 350 mm apart |
| --- | --- | --- | --- | --- |
| 3 | off | 36 of 40 | 36 of 40 | 36 of 40 |
| 4 | off | 20 of 40 | 24 of 40 | 25 of 40 |
| 3 | on | 40 of 40 | 40 of 40 | 40 of 40 |
| 4 | on | 38 of 40 | 38 of 40 | 40 of 40 |

Without parking every plan took less than 0.8 s. One three object layout at 200 mm stopped routing when the planner began to charge a push for turning only once. The push search keeps one carry for each 20 mm cell, so cheaper carries can crowd out the one that worked. A 15 mm cell changes about ten layouts both ways, so this is grid luck. Parking routes that layout again. In almost every failed four object layout a target lies within 120 mm of where another object starts. With parking, fully routed four object plans took up to about 1.2 s, so a few finish close to the limit. A failed plan can use the whole 1.5 s, and a phone or a loaded machine routes fewer layouts. The layouts that still fail have an object boxed in after both parks are used, no way back to HOME, or no time left within the 1.5 s. Objects the planner cannot route are listed on the Review screen and stay where they are.

The robot shape lives in `Robot.outline` in `DeskDozer/Core/Board.swift`. Changing front and rear there updates the planner footprint, the robot drawing and the HOME placement together.

## Robot link

The app talks to the ESP32 over HTTP on the local network. The default address is `esp32.local`. An IPv4 address with an optional port also works.

| Request | Reply | Required |
| --- | --- | --- |
| `GET /` | `hello from esp32!` | Yes |
| `POST /waypoints` | `{"forwarded": n, "ack": true}` | Yes. `ack` is optional |
| `GET /status` | `{"state": "PUSH", "point": 12, "placed": 1, "blocked": []}` | No |
| `POST /stop` | `{"stopped": true}` | No |

**Route.** The body is `{"points": [{"xCm", "yCm", "headingRad", "type"}], "crc16": n}` with 1 to 500 points. `type` is 0 for driving, 1 for reaching an object and 2 for releasing it at its target. A route is never sent twice, because the robot starts as soon as it has one. Each step either turns in place or drives straight along the current heading. Some drives go backwards, such as the short retreat after every release, so the robot must reverse when the next point is behind it.

**Frame.** Points are relative to HOME, the pose where the robot starts. The first point is always (0, 0) with heading 0. x points the way the robot faces, y points to its right, and a positive heading turns right. This matches the odometry in `firmware/src/main.c` on the `esp` branch, which starts at (0, 0, 0). The `HOME_X_MM`, `HOME_Y_MM` and `HOME_HEADING_DEG` values in `firmware/src/config.h` on `main` are in a mat frame and do not apply to this route.

**Checksum.** `crc16` is CRC16/CCITT FALSE over the bytes the ESP32 forwards on the UART: the point count as a little endian uint16, then for each point x, y and heading as little endian float32 followed by the type as a uint8. If the robot checks it, it answers `"ack": true` or `false`. A robot that ignores it still works.

**Status and STOP.** When `/status` exists the app asks every 250 ms. Contact counts as lost when the robot gives no reply for 1 s. Right after Start it gets 4 s, because the sketch is busy for a moment after a route. Before it sends a route, the app asks once, and it sends nothing while the robot reports that it drives.

| Field | Meaning |
| --- | --- |
| `state` | Always present. One of `IDLE`, `NAVIGATE`, `PUSH`, `BLOCKED`, `STOPPED` and `COMPLETE`. Report `IDLE` before any run. Every state other than `IDLE`, `STOPPED` and `COMPLETE` counts as driving and blocks Start. `COMPLETE` ends the run. |
| `point` | Index of the last waypoint reached, counting from 0. Point 0 is HOME, the first point of the route. |
| `placed` | Objects released at their targets, not counting blocked ones. |
| `blocked` | Indexes of the blocked objects in route order, counting from 0. These are not object numbers. |

A report that only repeats the previous run does not count as progress. Until the robot reports the new route, the Run screen shows "Waiting for the robot". Such a reply still counts as contact. This has one limit. If the app misses the whole new run, for example because the robot finished before the first poll, and the final report equals the previous one, the two cannot be told apart and the app keeps waiting. Running the same layout twice can do this. Press STOP and check the robot. If `/status` echoed the route's `crc16`, the app could tell the runs apart. `/stop` must answer `{"stopped": true}` and nothing else counts as stopped. Answer it only once the motors are braked, and from then on report `STOPPED` in `/status`, never a cached driving state. When STOP cannot be confirmed the app tells the user to press STOP on the robot. It does the same when a report after a confirmed STOP still says the robot drives, and STOP can then be sent again. Robots without these two requests still run. The app then says it gets no progress reports. When the robot may still drive as the Run screen closes, Home keeps its last report and a STOP until the robot reports that it no longer drives.

### Notes for the firmware

These notes refer to the sketch and the AVR code on the `esp` branch.

* `handleWaypoints` prints every point with `Serial.printf` after replying. On a long route that blocks the server for about 3 s, so STOP and status get no answer. Move the print out of the handler or drop it.
* `WHEEL_CENTER_SPACING_CM` in `firmware/src/constants.h` is 20.0. The measured wheel track is closer to 21.1 cm.
* In `firmware/src/main.c`, `double dy = goal.xCm - currentState.location.y_cm` uses the goal's x. It should be `goal.yCm`. Until then the robot drives the wrong distance to every waypoint whose x and y differ.
* In `seek_apply_pid` the speed follows `hypot(dx, dy)`, which is never negative, and steering follows only `goal.headingRad`. So the robot cannot reverse, and it drives each retreat forward into the object it just placed.

## Try it without the robot

```sh
python3 tools/mock_robot.py --port 8080
```

Enter the Mac's address with the port, for example `192.168.1.20:8080`, in Settings. The mock listens on every network interface so a phone can reach it.

* `--legacy` behaves like the current sketch with no status or stop.
* `--block N` makes object N blocked.
* `--nak` refuses every checksum.
* `--speed X` runs X times faster than real time.
* `--stale S` keeps reporting the previous run's `COMPLETE` for S seconds after a new route arrives.
* `--drop-after S` stops answering S seconds into a run.

## Build and test

```sh
xcodebuild test -project DeskDozer.xcodeproj -scheme DeskDozer \
  -destination 'platform=iOS Simulator,name=iPhone 17' -skip-testing:DeskDozerUITests
```

The unit tests cover geometry, vision, planning, the robot link and the session. Debug builds give the planner a long time limit. To check the 1.5 s limit and print the planner benchmark, run the planner tests in Release, one at a time so they do not slow each other down.

```sh
TEST_RUNNER_DESKDOZER_BENCHMARK=1 xcodebuild test -project DeskDozer.xcodeproj -scheme DeskDozer \
  -destination 'platform=iOS Simulator,name=iPhone 17' -configuration Release ENABLE_TESTABILITY=YES \
  -only-testing:DeskDozerTests/PlannerTests -parallel-testing-enabled NO
```

The same variable turns on the vision benchmark in `VisionTests`. Code follows `.swift-format`, checked with `xcrun swift-format lint --strict -r DeskDozer DeskDozerTests DeskDozerUITests`.

### UI tests

```sh
tools/ui-tests.sh 'iPhone 17'
```

The script takes a simulator name or id. It boots the simulator and adds `tools/mat.jpg` to its photos. It starts seven mock robots on a base port and the six ports after it, then runs DeskDozerUITests on that same simulator. The mocks always stop when the script ends. The base port is 18480. To run two simulators at once, give each its own base port as the second argument and its own `-derivedDataPath`, for example `tools/ui-tests.sh 'DeskDozer Phone' 18500 -derivedDataPath /tmp/dd2`. Any further arguments go to xcodebuild, for example `-only-testing:DeskDozerUITests/FlowTests/testStop`. The tests build in Debug, but Run installs a Release build. Add `-configuration Release ENABLE_TESTABILITY=YES` to test what Run installs. The full suite takes about nine minutes. A Debug build plans too slowly to park within 1.5 s, so `testSwap` skips there and needs the Release options.

Set `TEST_RUNNER_DESKDOZER_TEXT_SIZE` to a content size such as `UICTContentSizeCategoryAccessibilityXXXL` to run at that text size, or `TEST_RUNNER_DESKDOZER_LANDSCAPE=1` to run in landscape on an iPad. The app keeps iPhones in portrait.

When a name matches more than one simulator, use the id from `xcrun simctl list devices`. A missing mock or photo makes the tests fail, so always run them with the script. If a mock does not start, the script prints its log.

`tools/mat.jpg` is a synthetic photo of the mat with four objects. `python3 tools/make_mat.py` makes it again. It needs Pillow.

## Layout

| Folder | Contents |
| --- | --- |
| `DeskDozer/Core` | Mat and robot sizes, geometry, shared types |
| `DeskDozer/Vision` | Corner markers, flattening the photo, finding objects |
| `DeskDozer/Planner` | Push search and the full route |
| `DeskDozer/Robot` | HTTP client, route packet and progress |
| `DeskDozer/App` | App entry, session state, settings |
| `DeskDozer/Views` | Screens and the shared board drawing |
| `tools` | Mock robot, UI test script and test photo |

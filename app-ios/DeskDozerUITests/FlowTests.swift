import XCTest

/// Run with tools/ui-tests.sh, which adds tools/mat.jpg to the photos and starts the mock robots on
/// seven ports from DESKDOZER_ROBOT_PORT, 18480 by default. Each mock drives one route at a time,
/// so give each simulator its own base port.
final class FlowTests: XCTestCase {
    /// A missing mock or photo fails the test, so a broken setup never passes.
    private struct Setup: Error, CustomStringConvertible {
        let description: String
    }

    private static let port =
        ProcessInfo.processInfo.environment["DESKDOZER_ROBOT_PORT"].flatMap(Int.init) ?? 18480
    private static let robot = "127.0.0.1:\(port)"
    private static let legacyRobot = "127.0.0.1:\(port + 1)"
    private static let blockingRobot = "127.0.0.1:\(port + 2)"
    private static let slowRobot = "127.0.0.1:\(port + 3)"
    private static let crawlingRobot = "127.0.0.1:\(port + 4)"
    private static let droppingRobot = "127.0.0.1:\(port + 5)"
    private static let fadingRobot = "127.0.0.1:\(port + 6)"
    private static let unreachableRobot = "127.0.0.1:1"

    @MainActor private var app: XCUIApplication { XCUIApplication() }
    /// With the largest text the bar can fill the window, and the list shows little.
    private let isLargeText = ProcessInfo.processInfo.environment["DESKDOZER_TEXT_SIZE"] != nil

    override func setUp() {
        continueAfterFailure = false
    }

    @MainActor func testFullRun() async throws {
        try await arrange(robot: Self.robot, screenshots: true)
        XCTAssertTrue(app.buttons["Start"].waitForExistence(timeout: 120))
        snap("4 Review")
        startRobot()
        XCTAssertTrue(app.buttons["STOP"].waitForExistence(timeout: 10))
        snapRun("5 Run")
        XCTAssertTrue(app.buttons["Start Over"].waitForExistence(timeout: 180))
        snapRun("6 Complete")
        XCTAssertTrue(app.staticTexts["Complete"].exists)
        XCTAssertTrue(app.staticTexts["Placed, 2 of 2"].exists)
        app.buttons["Start Over"].tap()
        XCTAssertTrue(app.buttons["Choose Photo"].waitForExistence(timeout: 5))
    }

    /// Two objects trade places, so the route parks one of them on the way. Debug builds plan too slowly
    /// to park within the time limit, so only Release checks the route and runs it.
    @MainActor func testSwap() async throws {
        // The first object goes just behind the start of the second, which takes the place of the first.
        let moves: [Move] = [
            ((430, 532), CGVector(dx: 130, dy: -195)), ((560, 292), CGVector(dx: -130, dy: 240)),
        ]
        try await arrange(robot: Self.robot, moves: moves)
        XCTAssertTrue(app.buttons["Start"].waitForExistence(timeout: 120))
        #if DEBUG
            throw XCTSkip("Run with -configuration Release ENABLE_TESTABILITY=YES to plan the swap in time.")
        #else
            snap("Swap review")
            let ready = NSPredicate(format: "label BEGINSWITH 'Object' AND label CONTAINS 'Ready'")
            if !isLargeText { XCTAssertEqual(app.descendants(matching: .any).matching(ready).count, 2) }
            XCTAssertTrue(app.buttons["Start"].isEnabled)
            startRobot()
            XCTAssertTrue(app.buttons["Start Over"].waitForExistence(timeout: 180))
            snapRun("Swap complete")
            XCTAssertTrue(app.staticTexts["Complete"].exists)
            XCTAssertTrue(app.staticTexts["Placed, 2 of 2"].exists)
        #endif
    }

    @MainActor func testStop() async throws {
        try await arrange(robot: Self.slowRobot)
        startRobot()
        let stop = app.buttons["STOP"]
        XCTAssertTrue(stop.waitForExistence(timeout: 10))
        snapRun("Running")
        stop.tap()
        XCTAssertTrue(app.staticTexts["The robot confirmed that it stopped."].waitForExistence(timeout: 10))
        snapRun("Stopped")
        XCTAssertFalse(stop.exists)
        let row = NSPredicate(format: "label BEGINSWITH 'Object' AND label ENDSWITH 'Stopped'")
        if !isLargeText { XCTAssertTrue(app.descendants(matching: .any).matching(row).firstMatch.exists) }
    }

    @MainActor func testLegacyRobot() async throws {
        try await arrange(robot: Self.legacyRobot)
        startRobot()
        XCTAssertTrue(app.staticTexts["No progress reports"].waitForExistence(timeout: 15))
        XCTAssertTrue(
            app.staticTexts["This robot may not stop from the app. Be ready to press STOP on it."].exists)
        let map = app.otherElements["Map"].frame
        app.buttons["STOP"].tap()
        XCTAssertTrue(app.descendants(matching: .any)["StopFailure"].waitForExistence(timeout: 10))
        // The bar grew, and the map above it kept its size. On a small phone the map scrolls below the
        // facts, so it never shrinks to a thumbnail.
        let window = app.windows.firstMatch.frame
        if !isLargeText, map.width == window.width || window.height < 700 {
            XCTAssertEqual(app.otherElements["Map"].frame, map)
        }
        if !isLargeText { XCTAssertGreaterThan(app.otherElements["Map"].frame.width, window.width / 2) }
        snapRun("Legacy stop")
        app.navigationBars.buttons["Leave"].tap()
        app.buttons["Leave Without Stopping"].tap()
        XCTAssertTrue(app.buttons["Choose Photo"].waitForExistence(timeout: 5))
    }

    @MainActor func testBlockedObject() async throws {
        try await arrange(robot: Self.blockingRobot)
        startRobot()
        XCTAssertTrue(app.buttons["Start Over"].waitForExistence(timeout: 180))
        snapRun("Blocked")
        XCTAssertTrue(app.staticTexts["Finished with blocked objects"].exists)
        XCTAssertEqual(
            app.staticTexts.matching(NSPredicate(format: "label ENDSWITH 'was blocked.'")).count, 1)
    }

    /// After the app is quit during a run, Home still offers STOP.
    @MainActor func testRelaunchDuringRun() async throws {
        try await arrange(robot: Self.slowRobot)
        startRobot()
        XCTAssertTrue(app.buttons["STOP"].waitForExistence(timeout: 10))
        app.terminate()
        launch(robot: Self.slowRobot)
        XCTAssertTrue(app.staticTexts["The robot is running"].waitForExistence(timeout: 10))
        snap("Relaunched")
        app.buttons["STOP"].tap()
        XCTAssertTrue(app.staticTexts["The robot is running"].waitForNonExistence(timeout: 10))
        XCTAssertTrue(app.staticTexts["The robot confirmed that it stopped."].exists)
        XCTAssertTrue(app.buttons["Robot connected. Settings"].waitForExistence(timeout: 10))
    }

    /// A robot last seen driving keeps its STOP and its failure on Home when it stops answering.
    @MainActor func testContactLostAfterRelaunch() async throws {
        try await arrange(robot: Self.droppingRobot)
        startRobot()
        XCTAssertTrue(app.buttons["STOP"].waitForExistence(timeout: 10))
        app.terminate()
        launch(robot: Self.droppingRobot)
        XCTAssertTrue(app.staticTexts["The robot is running"].waitForExistence(timeout: 10))
        let lost = NSPredicate(format: "label ENDSWITH 'has not answered since. It may still be moving.'")
        XCTAssertTrue(app.staticTexts.matching(lost).firstMatch.waitForExistence(timeout: 40))
        app.buttons["STOP"].tap()
        let failure = app.descendants(matching: .any)["StopFailure"]
        XCTAssertTrue(failure.waitForExistence(timeout: 10))
        // Longer than a round of checks, which cannot reach the robot.
        sleep(15)
        XCTAssertTrue(failure.exists)
        XCTAssertTrue(app.staticTexts["The robot is running"].exists)
        snap("Contact lost")
    }

    /// STOP stays on the Run screen when the robot stops answering, and says it was not confirmed.
    @MainActor func testContactLost() async throws {
        try await arrange(robot: Self.fadingRobot)
        startRobot()
        XCTAssertTrue(app.staticTexts["Contact lost"].waitForExistence(timeout: 40))
        snapRun("Lost")
        app.buttons["STOP"].tap()
        XCTAssertTrue(app.descendants(matching: .any)["StopFailure"].waitForExistence(timeout: 10))
        XCTAssertTrue(app.buttons["STOP"].exists)
        snapRun("Lost stop")
    }

    /// Choosing a photo again keeps the title and the photo in place while the corners change.
    @MainActor func testSecondPhoto() async throws {
        try await arrange(robot: Self.robot)
        XCTAssertTrue(app.buttons["Start"].waitForExistence(timeout: 120))
        for _ in 0..<3 { app.navigationBars.buttons.element(boundBy: 0).tap() }
        try pickNewest()
        let photo = app.descendants(matching: .any)["FR"].firstMatch.frame
        let grip = app.descendants(matching: .any)["FL"].firstMatch.coordinate(
            withNormalizedOffset: CGVector(dx: 0.5, dy: 0.5))
        grip.press(forDuration: 0.2, thenDragTo: grip.withOffset(CGVector(dx: 30, dy: 0)))
        XCTAssertTrue(app.navigationBars["Corners"].exists)
        XCTAssertEqual(app.descendants(matching: .any)["FR"].firstMatch.frame, photo)
        app.buttons["Continue"].tap()
        XCTAssertTrue(app.buttons["Plan Route"].waitForExistence(timeout: 120))
    }

    /// A robot still driving an earlier route gets no new one, and STOP stays one tap away.
    @MainActor func testBusyRobot() async throws {
        try await arrange(robot: Self.crawlingRobot)
        startRobot()
        XCTAssertTrue(app.buttons["STOP"].waitForExistence(timeout: 10))
        try await arrange(robot: Self.crawlingRobot)
        startRobot()
        XCTAssertTrue(app.staticTexts["Robot busy"].waitForExistence(timeout: 10))
        // Nothing of the route that was not sent is shown as happening.
        XCTAssertEqual(app.otherElements["Map"].value as? String, "No robot position")
        let unsent = NSPredicate(format: "label BEGINSWITH 'Object' AND label ENDSWITH 'Not sent'")
        if !isLargeText { XCTAssertEqual(app.descendants(matching: .any).matching(unsent).count, 2) }
        snapRun("Busy")
        app.buttons["STOP"].tap()
        XCTAssertTrue(app.staticTexts["Stopped"].waitForExistence(timeout: 10))
        XCTAssertFalse(app.buttons["STOP"].exists)
        app.buttons["Back to Review"].tap()
        startRobot()
        let stop = app.buttons["STOP"]
        XCTAssertTrue(stop.waitForExistence(timeout: 10))
        stop.tap()
        XCTAssertTrue(app.staticTexts["The robot confirmed that it stopped."].waitForExistence(timeout: 10))
    }

    @MainActor func testUnreachableRobot() async throws {
        try await arrange(robot: Self.unreachableRobot)
        startRobot()
        XCTAssertTrue(app.staticTexts["Not started"].waitForExistence(timeout: 15))
        snapRun("Not started")
        app.buttons["Back to Review"].tap()
        XCTAssertTrue(app.buttons["Start"].waitForExistence(timeout: 5))
    }

    /// Points of objects in the photo and how far each goes, in millimeters with y toward the back.
    private typealias Move = (start: (x: Double, y: Double), offset: CGVector)
    private static let moves: [Move] = [
        ((430, 532), CGVector(dx: -130, dy: 0)), ((560, 292), CGVector(dx: 0, dy: 140)),
    ]

    @MainActor private func arrange(robot: String, moves: [Move] = moves, screenshots: Bool = false)
        async throws
    {
        if robot != Self.unreachableRobot {
            let reply = try? await URLSession.shared.data(from: URL(string: "http://\(robot)/")!)
            guard reply?.0.starts(with: Data("hello".utf8)) == true else {
                throw Setup(description: "No mock robot at \(robot). Run the tests with tools/ui-tests.sh.")
            }
        }
        launch(robot: robot)
        let isLandscape = ProcessInfo.processInfo.environment["DESKDOZER_LANDSCAPE"] != nil
        XCUIDevice.shared.orientation = isLandscape ? .landscapeLeft : .portrait
        XCTAssertTrue(app.buttons["Choose Photo"].waitForExistence(timeout: 10))
        if screenshots {
            snap("1 Home")
            app.buttons["Settings"].tap()
            XCTAssertTrue(app.navigationBars["Settings"].waitForExistence(timeout: 5))
            snap("7 Settings")
            app.buttons["Done"].tap()
        }
        try pickNewest()
        if screenshots {
            snap("2 Corners")
            // Out and back, while the title and the photo stay where they are.
            let handle = app.descendants(matching: .any)["FL"].firstMatch
            let other = app.descendants(matching: .any)["FR"].firstMatch
            let photo = other.frame
            for dx in [30.0, -30.0] {
                let grip = handle.coordinate(withNormalizedOffset: CGVector(dx: 0.5, dy: 0.5))
                grip.press(forDuration: 0.2, thenDragTo: grip.withOffset(CGVector(dx: dx, dy: 0)))
                XCTAssertTrue(app.navigationBars["Corners"].exists)
                XCTAssertEqual(other.frame, photo)
            }
            snap("2b Corners adjusted")
        }
        app.buttons["Continue"].tap()
        let plan = app.buttons["Plan Route"]
        XCTAssertTrue(plan.waitForExistence(timeout: 120))
        // Another photo can also show four markers.
        let found = app.otherElements["Board"].value as? String ?? ""
        guard found.hasPrefix("4 objects.") else {
            throw Setup(description: "The newest photo gave \"\(found)\", not the 4 objects of mat.jpg.")
        }
        XCTAssertEqual(found, "4 objects. Use the list to select and move them.")
        XCTAssertFalse(plan.isEnabled)
        if screenshots { snap("3a Arrange disabled") }
        let board = app.otherElements["Board"].frame
        for (start, offset) in moves { drag(from: start, by: offset) }
        if screenshots {
            snap("3 Arrange")
            drag(from: (300, 532), by: CGVector(dx: 560, dy: -290))
            let problem = NSPredicate(format: "label CONTAINS 'overlaps object'")
            XCTAssertTrue(app.staticTexts.matching(problem).firstMatch.exists)
            XCTAssertFalse(plan.isEnabled)
            snap("3b Arrange invalid")
            // The board keeps its place while the details below it change. With the largest text a small
            // phone wraps each message in the bar differently, and the board yields to the details.
            if !isLargeText || app.windows.firstMatch.frame.height >= 700 {
                XCTAssertEqual(app.otherElements["Board"].frame, board)
            }
            app.buttons["Undo"].tap()
        }
        XCTAssertTrue(plan.isEnabled)
        plan.tap()
    }

    @MainActor private func launch(robot: String) {
        let app = XCUIApplication()
        app.launchArguments = ["-robotAddress", robot]
        // Only the app, because the photo picker hides its grid at the largest sizes.
        if let size = ProcessInfo.processInfo.environment["DESKDOZER_TEXT_SIZE"] {
            app.launchArguments += ["-UIPreferredContentSizeCategoryName", size]
        }
        app.launch()
    }

    @MainActor private func pickNewest() throws {
        app.buttons["Choose Photo"].tap()
        let newest = app.images.matching(identifier: "PXGGridLayout-Info").firstMatch
        // At large text sizes the picker's privacy tip covers the photos.
        let tip = app.buttons["Close"].firstMatch
        if !newest.waitForExistence(timeout: 10), tip.exists { tip.tap() }
        guard newest.waitForExistence(timeout: 90) else {
            throw Setup(description: "The photo library is empty.")
        }
        newest.tap()
        let found = app.staticTexts["All four markers were found. Check that each handle is on its marker."]
        guard found.waitForExistence(timeout: 120) else {
            throw Setup(description: "The newest photo has no four markers. Run tools/ui-tests.sh.")
        }
    }

    /// Moves the object at a point of the synthetic photo by millimeters, with y toward the back.
    @MainActor private func drag(from start: (x: Double, y: Double), by offset: CGVector) {
        let board = app.otherElements["Board"]
        let scale = board.frame.width / 1016
        func point(_ x: Double, _ y: Double) -> XCUICoordinate {
            board.coordinate(withNormalizedOffset: .zero).withOffset(
                CGVector(dx: x * scale, dy: (762 - y) * scale))
        }
        point(start.x, start.y).tap()
        let readout = app.staticTexts["Readout"]
        XCTAssertTrue(readout.waitForExistence(timeout: 5))
        let found = millimeters(readout.label)
        XCTAssertEqual(found.x, start.x, accuracy: 15)
        XCTAssertEqual(found.y, start.y, accuracy: 15)
        point(start.x, start.y).press(
            forDuration: 0.2, thenDragTo: point(start.x + offset.dx, start.y + offset.dy),
            withVelocity: .default,
            thenHoldForDuration: 0.3)
        let end = millimeters(readout.label)
        let tolerance = 5 / scale
        XCTAssertEqual(end.x, found.x + offset.dx, accuracy: tolerance)
        XCTAssertEqual(end.y, found.y + offset.dy, accuracy: tolerance)
    }

    private func millimeters(_ label: String) -> (x: Double, y: Double) {
        let numbers = label.split(whereSeparator: { !$0.isNumber }).compactMap { Double($0) }
        return (numbers[numbers.count - 2], numbers[numbers.count - 1])
    }

    /// Opens the confirmation, checks both items and starts.
    @MainActor private func startRobot() {
        let start = app.buttons["Start"]
        XCTAssertTrue(start.waitForExistence(timeout: 120))
        start.tap()
        let go = app.buttons["Start Robot"]
        XCTAssertTrue(go.waitForExistence(timeout: 5))
        XCTAssertFalse(go.isEnabled)
        // A switch under the bar counts as hittable, but the bar takes the tap.
        let bar = app.staticTexts["Check both items to start."]
        let middle = app.windows.firstMatch.coordinate(withNormalizedOffset: CGVector(dx: 0.5, dy: 0.5))
        for name in ["The robot is on HOME", "Nothing on the mat moved"] {
            // The inner switch, because the middle of the row is its label.
            let control = app.switches.matching(NSPredicate(format: "label BEGINSWITH %@", name)).switches
                .firstMatch
            for _ in 0..<12 where !control.isHittable || control.frame.maxY > bar.frame.minY - 16 {
                middle.press(
                    forDuration: 0.1, thenDragTo: middle.withOffset(CGVector(dx: 0, dy: -100)),
                    withVelocity: .slow, thenHoldForDuration: 0.2)
            }
            control.tap()
            XCTAssertEqual(control.value as? String, "1")
        }
        snap("Checklist")
        XCTAssertTrue(go.isEnabled)
        go.tap()
    }

    /// The facts of the run show in full above the bar.
    @MainActor private func snapRun(_ name: String) {
        snap(name)
        XCTAssertLessThanOrEqual(
            app.otherElements["Facts"].frame.maxY, app.otherElements["Bar"].frame.minY, name)
    }

    @MainActor private func snap(_ name: String) {
        sleep(1)
        let shot = XCTAttachment(screenshot: XCUIScreen.main.screenshot())
        shot.name = name
        shot.lifetime = .keepAlways
        add(shot)
    }
}

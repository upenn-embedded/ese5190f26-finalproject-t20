import CoreGraphics
import Foundation
import ImageIO
import Testing
import UIKit
import UniformTypeIdentifiers
import os

@testable import DeskDozer

@MainActor
struct SessionTests {
    /// A session on a blank board, where nothing is found.
    private func blankSession() async throws -> Session {
        let context = try #require(
            CGContext(
                data: nil, width: 400, height: 300, bitsPerComponent: 8, bytesPerRow: 0,
                space: CGColorSpace(name: CGColorSpace.sRGB)!,
                bitmapInfo: CGImageAlphaInfo.noneSkipLast.rawValue))
        context.setFillColor(gray: 0.8, alpha: 1)
        context.fill(CGRect(x: 0, y: 0, width: 400, height: 300))
        let data = NSMutableData()
        let destination = try #require(
            CGImageDestinationCreateWithData(data, UTType.jpeg.identifier as CFString, 1, nil))
        CGImageDestinationAddImage(destination, try #require(context.makeImage()), nil)
        #expect(CGImageDestinationFinalize(destination))
        let session = Session()
        try await session.open(data as Data)
        #expect(session.path == [.corners])
        #expect(session.detected == nil)
        try await session.flatten(key: "")
        #expect(session.path == [.corners, .arrange])
        #expect(session.objects.isEmpty)
        #expect(session.notice != nil)
        #expect(session.blocker == "Tap the board to add an object.")
        return session
    }

    @Test func editsCanBeUndone() async throws {
        let session = try await blankSession()
        #expect(session.add(at: Vec(300, 300)))
        #expect(session.add(at: Vec(5, 5)))
        #expect(session.objects.map(\.id) == [0, 1])
        #expect(session.objects[1].center == Vec(30, 30))
        #expect(session.blocker == "Drag at least one object to a new place.")
        session.move(0, to: Vec(200, 0))
        #expect(session.blocker == nil)
        session.remove(0)
        #expect(session.add(at: Vec(600, 600)))
        #expect(session.objects.map(\.id) == [1, 0])
        session.undo()
        session.undo()
        #expect(session.objects.map(\.id) == [0, 1])
        #expect(session.objects[0].offset == Vec(200, 0))
        session.redo()
        #expect(session.objects.map(\.id) == [1])
        session.undo()
        session.resetTargets()
        #expect(session.objects.allSatisfy { !$0.isMoved })
        session.undo()
        #expect(session.canRedo)
        session.move(1, to: Vec(0, 100))
        #expect(!session.canRedo)
    }

    /// Going back to the corners and on again without moving them keeps the edits.
    @Test func sameCornersKeepTheLayout() async throws {
        let session = try await blankSession()
        #expect(session.add(at: Board.center))
        session.path.removeLast()
        try await session.flatten(key: "")
        #expect(session.objects.count == 1)
        #expect(session.canUndo)
        #expect(session.pieces.count == 1)
        session.path.removeLast()
        session.corners.frontLeft.x += 0.01
        try await session.flatten(key: "")
        #expect(session.objects.isEmpty)
        #expect(!session.canUndo)
        #expect(session.pieces.isEmpty)
    }

    @Test func editsDropTheOldPlan() async throws {
        let session = try await blankSession()
        #expect(session.add(at: Vec(500, 300)))
        session.move(0, to: Vec(150, 0))
        await session.makePlan()
        #expect(session.plan != nil)
        session.undo()
        #expect(session.plan == nil)
        await session.makePlan()
        session.redo()
        #expect(session.plan == nil)
    }

    @Test func detectingAgainClearsTheSelection() async throws {
        let session = try await blankSession()
        #expect(session.add(at: Board.center))
        #expect(session.selection == 0)
        try await session.detectAgain(key: "")
        #expect(session.selection == nil)
        #expect(session.objects.isEmpty)
    }

    @Test func layoutImageShowsTheBoard() async throws {
        let session = try await blankSession()
        #expect(session.add(at: Board.center))
        let png = try LayoutImage(session: session).png()
        let image = try #require(UIImage(data: png))
        #expect(image.size == CGSize(width: Board.width * 2, height: Board.height * 2))
    }

    @Test func boardHoldsAtMostTheLimit() async throws {
        let session = try await blankSession()
        for index in 0..<Board.maxObjects {
            #expect(session.add(at: Vec(Double(index % 6) * 150 + 60, Double(index / 6) * 150 + 60)))
        }
        #expect(!session.add(at: Board.center))
        #expect(session.objects.count == Board.maxObjects)
    }

    @Test func startingTwiceSendsTheRouteOnce() async throws {
        let session = try await blankSession()
        #expect(session.add(at: Vec(500, 300)))
        session.move(0, to: Vec(150, 0))
        await session.makePlan()
        let robot = try await StubRobot { _ in .reply(200, #"{"state":"IDLE"}"#) }
        session.start(with: robot.client)
        let run = try #require(session.run)
        session.start(with: robot.client)
        #expect(session.run === run)
        #expect(session.path == [.corners, .arrange, .run])
        await run.sending?.value
        #expect(robot.requests.prefix(2) == ["GET /status", "POST /waypoints"])
        #expect(robot.requests.count(where: { $0 == "POST /waypoints" }) == 1)
    }

    @Test func invalidDropsExplainWhy() {
        let block = { (id: Int, center: Vec) in
            DeskObject(id: id, outline: Polygon.rectangle(center: center, halfLength: 30, halfWidth: 30))
        }
        var first = block(0, Vec(200, 200))
        let second = block(1, Vec(400, 200))
        #expect(Session.problem(with: first, among: [first, second]) == nil)
        first.offset = Vec(180, 0)
        #expect(Session.problem(with: first, among: [first, second]) == "Object 1 overlaps object 2.")
        first.offset = Vec(-180, 0)
        #expect(Session.problem(with: first, among: [first, second]) == "Object 1 is off the board.")
        first.offset = Vec(0, 500)
        #expect(Session.problem(with: first, among: [first, second]) == nil)
        #expect(Session.problem(with: second, among: [first, second]) == nil)
    }
}

@MainActor @Suite(.timeLimit(.minutes(5)))
struct RunTests {
    /// The first push passes point 3 on its way.
    private let plan: RoutePlan = {
        var waypoints = (0..<9).map { Waypoint(pose: Pose(Vec(Double($0) * 50, 100), heading: 0)) }
        waypoints[2].kind = .object
        waypoints[4].kind = .destination
        waypoints[6].kind = .object
        waypoints[7].kind = .destination
        return RoutePlan(
            legs: [
                .init(id: 4, outcome: .routed, range: 1..<5), .init(id: 2, outcome: .routed, range: 5..<8),
                .init(id: 0, outcome: .noPath, range: 0..<0),
            ], waypoints: waypoints, returnsHome: true)
    }()

    private let objects = [4, 2].map { id in
        DeskObject(
            id: id,
            outline: Polygon.rectangle(center: Vec(Double(id) * 50, 200), halfLength: 30, halfWidth: 30),
            offset: Vec(0, 100))
    }

    private func run(_ robot: StubRobot) -> Run { Run(plan, objects: objects, client: robot.client) }

    /// Polls until the first report arrives.
    private func poll(_ run: Run) async throws {
        let polling = Task { await run.monitor.run() }
        defer { polling.cancel() }
        try await waitUntil { run.monitor.status != nil }
    }

    /// Answers that the robot is idle, then gives the replies in turn.
    private func robot(_ replies: [StubRobot.Answer]) async throws -> StubRobot {
        try await StubRobot { count in
            count == 1 ? .reply(200, #"{"state":"IDLE"}"#) : replies[min(count - 2, replies.count - 1)]
        }
    }

    @Test(arguments: [
        (#"{"forwarded":9,"ack":true}"#, Run.Handoff.sent(confirmed: true)),
        (#"{"forwarded":9}"#, .sent(confirmed: false)),
        (
            #"{"forwarded":9,"ack":false}"#,
            .refused("The robot refused the route because its checksum did not match.")
        ),
    ])
    func reportsWhatTheRobotSaid(reply: String, delivery: Run.Handoff) async throws {
        let robot = try await robot([.reply(200, reply)])
        let run = run(robot)
        run.begin()
        #expect(run.delivery == .sending)
        await run.sending?.value
        #expect(run.delivery == delivery)
        #expect(run.mayHaveArrived == !reply.contains("false"))
        #expect((run.ended != nil) == !run.mayHaveArrived)
    }

    @Test func lostReplyMayHaveStarted() async throws {
        let robot = try await robot([.drop])
        let run = run(robot)
        run.begin()
        await run.sending?.value
        guard case .unsure = run.delivery else {
            Issue.record("\(run.delivery)")
            return
        }
        #expect(run.isActive)
        // URLSession repeats a GET on a dropped connection by itself, but never the POST.
        #expect(Array(robot.requests.drop { $0 == "GET /status" }) == ["POST /waypoints"])
    }

    /// The robot is watched after the busy check, so the screen can say when it is free.
    @Test func busyRobotIsWatchedUntilItIsFree() async throws {
        let robot = try await StubRobot { count in
            .reply(200, count == 1 ? #"{"state":"NAVIGATE","point":5,"placed":1}"# : #"{"state":"idle"}"#)
        }
        let run = run(robot)
        run.begin()
        await run.sending?.value
        #expect(run.isWatched)
        #expect(run.isActive)
        try await poll(run)
        #expect(!run.isActive)
        #expect(run.report == nil)
        #expect(run.robot == nil)
        #expect(run.progress(of: plan.legs[0]) == .unknown)
        #expect(!robot.requests.contains("POST /waypoints"))
    }

    /// STOP stays on screen, because the robot is driving.
    @Test(arguments: ["NAVIGATE", "push", "BLOCKED"])
    func busyRobotGetsNoRoute(state: String) async throws {
        let robot = try await StubRobot { count in
            count == 1 ? .reply(200, #"{"state":"\#(state)","point":3}"#) : .reply(200, #"{"stopped":true}"#)
        }
        let run = run(robot)
        run.begin()
        await run.sending?.value
        #expect(run.delivery == .busy(RobotStatus(state: state, point: 3, placed: nil, blocked: nil)))
        #expect(!run.mayHaveArrived)
        #expect(run.isActive)
        await run.requestStop()
        #expect(run.stop == .confirmed)
        #expect(!run.isActive)
        #expect(robot.requests == ["GET /status", "POST /stop"])
    }

    @Test(arguments: ["IDLE", "COMPLETE", "STOPPED", "idle"])
    func waitingRobotGetsTheRoute(state: String) async throws {
        let robot = try await StubRobot { count in
            count == 1 ? .reply(200, #"{"state":"\#(state)"}"#) : .reply(200, #"{"forwarded":9,"ack":true}"#)
        }
        let run = run(robot)
        run.begin()
        await run.sending?.value
        #expect(run.delivery == .sent(confirmed: true))
        #expect(run.monitor.leftover?.state == state)
        #expect(robot.requests == ["GET /status", "POST /waypoints"])
    }

    /// The robot still reports the end of its previous run, which says nothing about this route.
    @Test func leftoverReportIsNotShown() async throws {
        let leftover = #"{"state":"COMPLETE","point":8,"placed":2,"blocked":[]}"#
        let robot = try await StubRobot { .reply(200, $0 == 2 ? #"{"forwarded":9,"ack":true}"# : leftover) }
        let run = run(robot)
        run.begin()
        await run.sending?.value
        #expect(run.monitor.leftover == RobotStatus(state: "COMPLETE", point: 8, placed: 2, blocked: []))
        run.monitor.replyWithin = .seconds(120)
        let polling = Task { await run.monitor.run() }
        try await waitUntil { robot.requests.count >= 5 }
        polling.cancel()
        await polling.value
        #expect(run.monitor.link == .waiting)
        #expect(run.report == nil)
        #expect(run.isActive)
        #expect(run.progress(of: plan.legs[0]) == .unknown)
        #expect(objects.allSatisfy { run.poses(on: RouteTimeline(plan))[$0.id]?.position == $0.center })
    }

    @Test(arguments: [StubRobot.Answer.hang, .reply(500, "")])
    func unansweredBusyCheckSendsNothing(answer: StubRobot.Answer) async throws {
        let robot = try await StubRobot(timeout: .seconds(1)) { _ in answer }
        let run = run(robot)
        run.begin()
        await run.sending?.value
        guard case .refused(let reason) = run.delivery else {
            Issue.record("\(run.delivery)")
            return
        }
        #expect(reason.hasPrefix("The route was not sent. "))
        #expect(!run.isActive)
        #expect(!robot.requests.contains("POST /waypoints"))
    }

    @Test func stopDuringSendingIsRepeated() async throws {
        let robot = try await StubRobot { count in
            switch count {
            case 1: .reply(404, "")
            case 2: .hang
            default: .reply(200, #"{"stopped":true}"#)
            }
        }
        let run = run(robot)
        run.begin()
        try await waitUntil { robot.requests.count >= 2 }
        let stopping = Task { await run.requestStop() }
        try await waitUntil { robot.requests.count >= 3 }
        try await Task.sleep(for: .milliseconds(300))
        #expect(run.stop == .sending)
        // Ends the hanging send the way its timeout would.
        run.sending?.cancel()
        await stopping.value
        #expect(run.stop == .confirmed)
        #expect(!run.isActive)
        #expect(run.ended != nil)
        #expect(robot.requests == ["GET /status", "POST /waypoints", "POST /stop", "POST /stop"])
    }

    /// STOP while the busy check is out keeps the route from being sent, and the robot's answer counts.
    @Test(arguments: ["IDLE", "NAVIGATE"])
    func stopBeforeTheRouteLeaves(state: String) async throws {
        let gate = OSAllocatedUnfairLock(initialState: false)
        let robot = try await StubRobot { count in
            count == 1 ? .gated(gate, #"{"state":"\#(state)","point":3}"#) : .reply(200, #"{"stopped":true}"#)
        }
        let run = run(robot)
        run.begin()
        try await waitUntil { robot.requests.count == 1 }
        #expect(run.delivery == .sending)
        let stopping = Task { await run.requestStop() }
        try await waitUntil { robot.requests.count == 2 }
        gate.withLock { $0 = true }
        await stopping.value
        #expect(run.stop == .confirmed)
        #expect(!run.isActive)
        #expect(!run.mayHaveArrived)
        #expect(robot.requests == ["GET /status", "POST /stop"])
        if state == "IDLE" {
            #expect(run.delivery == .refused("STOP was pressed before the route was sent."))
        }
    }

    /// The robot did not answer, so it may still drive an earlier route, and STOP stays.
    @Test func failedStopKeepsAnUnsentRunActive() async throws {
        let robot = try await StubRobot(timeout: .seconds(1)) { _ in .hang }
        let run = run(robot)
        run.begin()
        await run.requestStop()
        guard case .refused = run.delivery, case .failed = run.stop else {
            Issue.record("\(run.delivery) \(run.stop)")
            return
        }
        #expect(run.isActive)
        #expect(!robot.requests.contains("POST /waypoints"))
    }

    @Test func leavingBeforeTheRouteLeavesSendsNothing() async throws {
        let robot = try await StubRobot { _ in .late(#"{"state":"IDLE"}"#) }
        let run = run(robot)
        run.begin()
        run.leave()
        await run.sending?.value
        #expect(!run.mayHaveArrived)
        #expect(robot.requests == ["GET /status"])
    }

    /// A report after a confirmed STOP that says the robot drives brings STOP back.
    @Test func stopThatDidNotHoldCanBeSentAgain() async throws {
        let robot = try await robot([
            .reply(200, #"{"forwarded":9,"ack":true}"#), .reply(200, #"{"stopped":true}"#),
            .reply(200, #"{"state":"PUSH","point":3,"placed":0}"#),
        ])
        let run = run(robot)
        run.begin()
        await run.sending?.value
        await run.requestStop()
        #expect(run.stop == .confirmed)
        #expect(!run.isActive)
        try await poll(run)
        guard case .failed = run.stop else {
            Issue.record("\(run.stop)")
            return
        }
        #expect(run.isActive)
        #expect(run.ended == nil)
        await run.requestStop()
        #expect(robot.requests.count(where: { $0 == "POST /stop" }) == 2)
    }

    /// A report asked for before the STOP reply says nothing about whether the STOP held.
    @Test func reportFromBeforeTheStopKeepsItConfirmed() async throws {
        let gate = OSAllocatedUnfairLock(initialState: false)
        let robot = try await robot([
            .reply(200, #"{"forwarded":9,"ack":true}"#),
            .gated(gate, #"{"state":"PUSH","point":3,"placed":0}"#),
            .reply(200, #"{"stopped":true}"#), .reply(200, #"{"state":"STOPPED","point":3,"placed":0}"#),
        ])
        let run = run(robot)
        run.begin()
        await run.sending?.value
        let polling = Task { await run.monitor.run() }
        defer { polling.cancel() }
        try await waitUntil { robot.requests.count == 3 }
        await run.requestStop()
        #expect(run.stop == .confirmed)
        gate.withLock { $0 = true }
        try await waitUntil { run.monitor.status != nil }
        #expect(run.stop == .confirmed)
        #expect(!run.isActive)
    }

    @Test func failedStopIsReported() async throws {
        let robot = try await robot([.reply(200, #"{"forwarded":9,"ack":true}"#), .reply(404, "")])
        let run = run(robot)
        run.begin()
        await run.sending?.value
        await run.requestStop()
        guard case .failed = run.stop else {
            Issue.record("\(run.stop)")
            return
        }
        #expect(run.isActive)
        #expect(run.ended == nil)
    }

    @Test func progressFollowsTheReports() async throws {
        let push = #"{"state":"PUSH","point":5,"placed":1,"blocked":[]}"#
        let report = OSAllocatedUnfairLock(initialState: push)
        let robot = try await StubRobot { count in
            switch count {
            case 1: .reply(200, #"{"state":"IDLE"}"#)
            case 2: .reply(200, #"{"forwarded":9,"ack":true}"#)
            default: .reply(200, report.withLock { $0 })
            }
        }
        let run = run(robot)
        #expect(run.progress(of: plan.legs[0]) == .unknown)
        run.begin()
        await run.sending?.value
        try await poll(run)
        #expect(run.robot == plan.waypoints[5].pose)
        #expect(run.progress(of: plan.legs[0]) == .placed)
        #expect(run.progress(of: plan.legs[1]) == .next)
        report.withLock { $0 = #"{"state":"COMPLETE","point":8,"placed":0,"blocked":[0]}"# }
        await run.monitor.run()
        #expect(run.monitor.link == .finished)
        #expect(!run.isActive)
        #expect(run.progress(of: plan.legs[0]) == .blocked)
        #expect(run.progress(of: plan.legs[1]) == .waiting)
    }

    @Test(arguments: [
        (#"{"state":"NAVIGATE","point":0,"placed":0,"blocked":[]}"#, Run.Progress.next),
        (#"{"state":"NAVIGATE","point":1,"placed":0,"blocked":[]}"#, .next),
        (#"{"state":"PUSH","point":3,"placed":0,"blocked":[]}"#, .pushing),
        (#"{"state":"NAVIGATE","point":5,"placed":1,"blocked":[0]}"#, .placed),
    ])
    func progressWithinTheLegs(status: String, progress: Run.Progress) async throws {
        let robot = try await robot([.reply(200, #"{"forwarded":9}"#), .reply(200, status)])
        let run = run(robot)
        run.begin()
        await run.sending?.value
        try await poll(run)
        let leg = progress == .placed ? plan.legs[1] : plan.legs[0]
        #expect(run.progress(of: leg) == progress)
    }

    /// A blocked object stays where it was on the map and a placed one is at its target.
    @Test func mapShowsOnlyWhatTheRobotReported() async throws {
        let status = #"{"state":"COMPLETE","point":8,"placed":1,"blocked":[0]}"#
        let robot = try await robot([.reply(200, #"{"forwarded":9}"#), .reply(200, status)])
        let run = run(robot)
        let timeline = RouteTimeline(plan)
        let start = run.poses(on: timeline)
        #expect(objects.allSatisfy { start[$0.id]?.position == $0.center })
        run.begin()
        await run.sending?.value
        try await poll(run)
        let poses = run.poses(on: timeline)
        #expect(poses[4]?.position == objects[0].center)
        #expect(poses[2] == timeline.poses(of: objects, at: timeline.duration)[2])
        #expect(poses[2]?.position != objects[1].center)
    }

    /// An object being pushed is where the robot last reported, neither at its start nor at its target.
    @Test func mapMovesAPushedObjectWithTheRobot() async throws {
        let status = #"{"state":"PUSH","point":3,"placed":0,"blocked":[]}"#
        let robot = try await robot([.reply(200, #"{"forwarded":9}"#), .reply(200, status)])
        let run = run(robot)
        let timeline = RouteTimeline(plan)
        run.begin()
        await run.sending?.value
        try await poll(run)
        #expect(run.progress(of: plan.legs[0]) == .pushing)
        let pose = run.poses(on: timeline)[4]
        #expect(pose == timeline.poses(of: objects, at: timeline.time(at: 3))[4])
        #expect(pose?.position != objects[0].center)
        #expect(pose != timeline.poses(of: objects, at: timeline.duration)[4])
    }

    /// Two blocks that trade places, so the planner parks one of them.
    private func swap() async throws -> (objects: [DeskObject], plan: RoutePlan, park: RoutePlan.Park) {
        let objects = [Vec(300, 365), Vec(550, 365)].enumerated().map { id, center in
            DeskObject(
                id: id, outline: Polygon.rectangle(center: center, halfLength: 30, halfWidth: 30),
                offset: Vec(id == 0 ? 250 : -250, 0))
        }
        let plan = await RoutePlanner(timeLimit: .seconds(600)).plan(objects)
        #expect(plan.legs.allSatisfy { $0.outcome == .routed })
        return (objects, plan, try #require(plan.parks.first))
    }

    /// The preview pushes a parked object to its spot, leaves it there, then pushes it to its target.
    @Test func timelineParksAnObjectOnItsWay() async throws {
        let (objects, plan, park) = try await swap()
        let timeline = RouteTimeline(plan)
        let own = try #require(timeline.pushes.first { $0.id == park.id && $0.capture > park.release })
        let pose = { timeline.poses(of: objects, at: timeline.time(at: $0))[park.id]! }
        let spot = pose(park.release)
        #expect(pose(park.capture).position == objects[park.id].center)
        #expect(spot.position.distance(to: objects[park.id].center) > 100)
        #expect(pose(own.capture) == spot)
        let end = timeline.poses(of: objects, at: timeline.duration)
        for object in objects {
            #expect(end[object.id]!.position.distance(to: object.target) < 1)
            #expect(timeline.path(of: object).last!.distance(to: object.target) < 1)
        }
        #expect(timeline.path(of: objects[park.id]).contains { $0.distance(to: spot.position) < 1e-9 })
        #expect(timeline.spots(of: objects[park.id]) == [spot])
        // The picture turns with every push, the parking push included.
        let turn = timeline.pushes.filter { $0.id == park.id }.map {
            timeline.waypoints[$0.release].pose.heading - timeline.waypoints[$0.capture].pose.heading
        }.reduce(0, +)
        #expect(abs(wrapped(end[park.id]!.heading - turn)) < 1e-9)
    }

    /// The robot counts only object cycles as placed, and a parking push holds none.
    @Test func runFollowsAParkingPush() async throws {
        let (objects, plan, park) = try await swap()
        let timeline = RouteTimeline(plan)
        let report = OSAllocatedUnfairLock(initialState: #"{"state":"IDLE"}"#)
        let robot = try await StubRobot { count in
            .reply(200, count == 2 ? #"{"forwarded":9}"# : report.withLock { $0 })
        }
        let run = Run(plan, objects: objects, client: robot.client)
        run.begin()
        await run.sending?.value
        let polling = Task { await run.monitor.run() }
        defer { polling.cancel() }
        let legs = try [#require(plan.legs.first { $0.id != park.id }), #require(plan.legs.last)]
        #expect(legs[1].id == park.id)
        let releases = plan.waypoints.indices.filter { plan.waypoints[$0].kind == .destination }
        let start: Pose? = Pose(objects[park.id].center, heading: 0)
        let spot = timeline.poses(of: objects, at: timeline.time(at: park.release))[park.id]
        let end = timeline.poses(of: objects, at: timeline.duration)[park.id]
        for (point, rows, pose) in [
            (legs[0].range.lowerBound - 1, [Run.Progress.waiting, .next], start),
            (park.capture, [.waiting, .pushing], start),
            (park.release, [.next, .parked], spot),
            (releases[0], [.placed, .parked], spot),
            (plan.waypoints.count - 1, [.placed, .placed], end),
        ] {
            let placed = releases.count(where: { $0 <= point })
            let status = #"{"state":"PUSH","point":\#(point),"placed":\#(placed),"blocked":[]}"#
            report.withLock { $0 = status }
            try await waitUntil { run.monitor.status?.point == point }
            #expect(legs.map(run.progress) == rows)
            #expect(run.poses(on: timeline)[park.id] == pose)
        }
    }
}

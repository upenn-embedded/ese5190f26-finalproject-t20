import Foundation
import Testing

@testable import DeskDozer

struct PlannerTests {
    /// Debug builds are slow, so the time limit is out of the way.
    private let planner = RoutePlanner(timeLimit: .seconds(600))

    @Test func pushesStraightAndReturnsHome() async {
        let objects = [block(0, at: Vec(400, 250), to: Vec(700, 250))]
        let plan = await planner.plan(objects)
        #expect(flaw(in: plan, for: objects) == nil)
        #expect(plan.legs.map(\.outcome) == [.routed] && plan.returnsHome)
        let capture = plan.waypoints.first { $0.kind == .object }!.pose
        let release = plan.waypoints.first { $0.kind == .destination }!.pose
        #expect(abs(wrapped(capture.heading)) < 1e-9 && abs(wrapped(release.heading)) < 1e-9)
        #expect(capture.position.distance(to: Vec(370 - Robot.bladeFace, 250)) < 1e-6)
        #expect(release.position.distance(to: Vec(670 - Robot.bladeFace, 250)) < 1e-6)
    }

    @Test(arguments: 0..<12)
    func pushesStraightWhenTheWayIsFree(step: Int) async {
        let direction = Double(step) * .pi / 6
        let objects = [block(0, at: Board.center, to: Board.center + Vec(160, 0).rotated(by: direction))]
        let plan = await planner.plan(objects)
        #expect(flaw(in: plan, for: objects) == nil)
        let capture = plan.waypoints.firstIndex { $0.kind == .object }!
        let (held, release) = (plan.waypoints[capture].pose, plan.waypoints[capture + 1])
        #expect(release.kind == .destination && abs(wrapped(release.pose.heading - direction)) < 1e-9)
        #expect(abs(wrapped(held.heading - direction)) < 1e-9)
    }

    @Test func turnsWithTheObjectWhenNoStraightPushFits() async {
        let objects = [block(0, at: Vec(135, 300), to: Vec(600, 300))]
        let plan = await planner.plan(objects)
        #expect(flaw(in: plan, for: objects) == nil)
        #expect(plan.legs.map(\.outcome) == [.routed] && plan.returnsHome)
    }

    @Test(arguments: [(1, 1), (2, 2), (3, 3), (4, 3)])
    func randomLayouts(seed: UInt64, count: Int) async {
        var generator = SeededGenerator(state: seed)
        let objects = randomLayout(count: count, spacing: 350, using: &generator)
        let plan = await planner.plan(objects)
        #expect(flaw(in: plan, for: objects) == nil)
        #expect(plan.legs.allSatisfy { $0.outcome == .routed } && plan.returnsHome)
        #expect(!drives(in: plan).contains(where: crossesItself))
    }

    /// In Release this plans within the time limit of the app.
    @Test func routesFourObjects() async {
        let objects = [
            block(0, at: Vec(350, 200), to: Vec(550, 200)), block(1, at: Vec(750, 250), to: Vec(750, 450)),
            block(2, at: Vec(450, 450), to: Vec(450, 650)), block(3, at: Vec(800, 620), to: Vec(600, 620)),
        ]
        #if DEBUG
            let plan = await planner.plan(objects)
        #else
            let plan = await RoutePlanner().plan(objects)
        #endif
        #expect(flaw(in: plan, for: objects) == nil)
        #expect(plan.legs.allSatisfy { $0.outcome == .routed } && plan.returnsHome)
    }

    /// Layouts fully routed within the time limit of the app, without and with parking. Run in Release with
    /// DESKDOZER_BENCHMARK set.
    @Test(.enabled(if: ProcessInfo.processInfo.environment["DESKDOZER_BENCHMARK"] != nil), arguments: [0, 2])
    func benchmark(parkLimit: Int) async {
        for count in [3, 4] {
            for spacing in [200.0, 280, 350] {
                var generator = SeededGenerator(state: 7)
                var (routed, timedOut, flaws, slowest) = (0, 0, 0, Duration.zero)
                for _ in 0..<40 {
                    let objects = randomLayout(count: count, spacing: spacing, using: &generator)
                    let start = ContinuousClock.now
                    let plan = await RoutePlanner(parkLimit: parkLimit).plan(objects)
                    slowest = max(slowest, start.duration(to: .now))
                    if flaw(in: plan, for: objects) != nil { flaws += 1 }
                    if plan.legs.allSatisfy({ $0.outcome == .routed }) && plan.returnsHome { routed += 1 }
                    if plan.legs.contains(where: { $0.outcome == .timedOut }) { timedOut += 1 }
                }
                print(
                    "Park limit \(parkLimit), \(count) objects \(Int(spacing)) mm apart: \(routed) of 40 routed,",
                    "\(timedOut) timed out, \(flaws) flawed, slowest \(slowest).")
                #expect(flaws == 0 && slowest < .seconds(2))
            }
        }
    }

    /// The objects as found in tools/mat.jpg. The first drive lattice finds no way home here, and another
    /// lattice finds one without parking.
    @Test func returnsHomeFromTheTestPhoto() async {
        let outlines = [
            [Vec(398, 200), Vec(460, 200), Vec(460, 260), Vec(448, 262), Vec(410, 262), Vec(398, 260)],
            [Vec(828, 490), Vec(890, 490), Vec(890, 550), Vec(830, 550), Vec(828, 548)],
            [Vec(708, 172), Vec(710, 170), Vec(770, 170), Vec(770, 230), Vec(710, 230), Vec(708, 228)],
            [Vec(530, 440), Vec(590, 440), Vec(590, 500), Vec(530, 500)],
        ]
        let offsets = [Vec(-180, 132), Vec(-160, -138), Vec(-240, -58), Vec(-160, 112)]
        let objects = outlines.indices.map { DeskObject(id: $0, outline: outlines[$0], offset: offsets[$0]) }
        let plan = await RoutePlanner(timeLimit: .seconds(600)).plan(objects)
        #expect(flaw(in: plan, for: objects) == nil)
        #expect(plan.legs.allSatisfy { $0.outcome == .routed } && plan.returnsHome && plan.parks.isEmpty)
    }

    @Test func turnsWhereTheDriveWouldLoop() async {
        let objects = [
            block(0, at: Vec(856, 277), to: Vec(485, 354), heading: 1.76),
            block(1, at: Vec(214, 201), to: Vec(661, 630), heading: 1.33),
        ]
        let plan = await planner.plan(objects)
        #expect(flaw(in: plan, for: objects) == nil)
        #expect(!drives(in: plan).contains(where: crossesItself))
    }

    /// A drive here crosses itself where a turn in place would pass too close to object 1.
    @Test func turnsAtACrossingOnlyWithRoom() async {
        let objects = [
            block(0, at: Vec(532, 341), to: Vec(249, 132), heading: 2.93),
            block(1, at: Vec(466, 136), to: Vec(729, 295), heading: 1.22),
        ]
        let plan = await planner.plan(objects)
        #expect(flaw(in: plan, for: objects) == nil)
        #expect(plan.legs.allSatisfy { $0.outcome == .routed } && plan.returnsHome)
    }

    @Test func movesTheObjectOnTheTargetFirst() async {
        let objects = [
            block(0, at: Vec(350, 200), to: Vec(650, 200)), block(1, at: Vec(650, 200), to: Vec(800, 520)),
        ]
        let plan = await planner.plan(objects)
        #expect(flaw(in: plan, for: objects) == nil)
        #expect(plan.legs.map(\.id) == [1, 0] && plan.legs.allSatisfy { $0.outcome == .routed })
    }

    @Test func reportsAnObjectInACorner() async {
        let objects = [
            block(0, at: Vec(970, 45), to: Vec(600, 300)), block(1, at: Vec(400, 250), to: Vec(650, 500)),
            block(2, at: Vec(700, 100)),
        ]
        let plan = await planner.plan(objects)
        #expect(flaw(in: plan, for: objects) == nil)
        #expect(plan.legs.map(\.id) == [1, 0] && plan.legs.map(\.outcome) == [.routed, .noPath])
        #expect(plan.legs[1].range.isEmpty && plan.returnsHome)
    }

    /// The roomiest spot for a parked object here is next to HOME, which a parking push leaves free.
    @Test func swapsTwoObjects() async {
        let objects = [
            block(0, at: Vec(300, 365), to: Vec(550, 365)), block(1, at: Vec(550, 365), to: Vec(300, 365)),
        ]
        let plan = await planner.plan(objects)
        #expect(flaw(in: plan, for: objects) == nil)
        #expect(plan.legs.allSatisfy { $0.outcome == .routed } && plan.returnsHome)
        #expect(plan.parks.count == 1)
    }

    /// Two pairs trade places, so routing all four takes two parks.
    @Test func parksNoMoreThanTheLimit() async {
        let objects = [
            block(0, at: Vec(350, 180), to: Vec(650, 180)), block(1, at: Vec(650, 180), to: Vec(350, 180)),
            block(2, at: Vec(820, 300), to: Vec(820, 600)), block(3, at: Vec(820, 600), to: Vec(820, 300)),
        ]
        let one = await RoutePlanner(timeLimit: .seconds(600), parkLimit: 1).plan(objects)
        #expect(flaw(in: one, for: objects) == nil)
        #expect(one.parks.count == 1 && one.legs.filter { $0.outcome == .routed }.count == 2)
        let plan = await planner.plan(objects)
        #expect(flaw(in: plan, for: objects) == nil)
        #expect(plan.legs.allSatisfy { $0.outcome == .routed } && plan.returnsHome && plan.parks.count == 2)
    }

    /// Object 1 sits on the target of object 0, and its own target is too close to the corner. Parking it
    /// would let object 0 through, but object 1 could never leave its parking spot.
    @Test func leavesNoObjectParked() async {
        let objects = [
            block(0, at: Vec(350, 250), to: Vec(700, 250)), block(1, at: Vec(700, 250), to: Vec(975, 40)),
        ]
        let plan = await planner.plan(objects)
        #expect(flaw(in: plan, for: objects) == nil)
        #expect(plan.legs.allSatisfy { $0.outcome == .noPath } && plan.parks.isEmpty)
    }

    /// The carry for object 0 turns away and later back to the heading it started with. Only the first
    /// turn pays for leaving the line, so this cheaper carry wins.
    @Test func turnsBackToTheCaptureHeading() async {
        let objects = [
            block(0, at: Vec(733, 372), to: Vec(396, 136), heading: 1.9),
            block(1, at: Vec(368, 344), to: Vec(644, 276), heading: 0.62),
        ]
        let plan = await planner.plan(objects)
        #expect(flaw(in: plan, for: objects) == nil)
        let marks = plan.legs.first { $0.id == 0 }!.range.filter { plan.waypoints[$0].kind != .path }
        let headings = plan.waypoints[marks[0]...marks[1]].map(\.pose.heading)
        let turned = headings.drop { abs(wrapped($0 - headings[0])) < 1e-6 }
        #expect(turned.contains { abs(wrapped($0 - headings[0])) < 1e-6 })
    }

    /// Object 0 is nearer but needs a turn, so object 1 goes first.
    @Test func pushesStraightBeforeTurning() async {
        let objects = [
            block(0, at: Vec(135, 300), to: Vec(600, 300)), block(1, at: Vec(700, 180), to: Vec(880, 180)),
        ]
        let plan = await planner.plan(objects)
        #expect(flaw(in: plan, for: objects) == nil)
        #expect(plan.legs.map(\.id) == [1, 0] && plan.legs.allSatisfy { $0.outcome == .routed })
    }

    @Test func pushesOtherShapes() async {
        let disc = (0..<16).map { Vec(400, 250) + Vec(35, 0).rotated(by: Double($0) * .pi / 8) }
        let bar = Polygon.rectangle(center: Vec(700, 300), halfLength: 20, halfWidth: 75)
        let objects = [
            DeskObject(id: 0, outline: disc, offset: Vec(30, 250)),
            DeskObject(id: 1, outline: bar, offset: Vec(120, 0)),
        ]
        let plan = await planner.plan(objects)
        #expect(flaw(in: plan, for: objects) == nil)
        #expect(plan.legs.allSatisfy { $0.outcome == .routed } && plan.returnsHome)
    }

    @Test(arguments: [(36.0, 36.0, 0.0), (36, 36, Double.pi / 4), (20, 76, 0.6), (20, 76, 1.2)])
    func touchesWideObjectsWithTheBlade(halfLength: Double, halfWidth: Double, heading: Double) async {
        let outline = Polygon.rectangle(
            center: Vec(450, 300), halfLength: halfLength, halfWidth: halfWidth, heading: heading)
        let objects = [DeskObject(id: 0, outline: outline, offset: Vec(260, 40))]
        let plan = await planner.plan(objects)
        #expect(flaw(in: plan, for: objects) == nil)
        #expect(plan.legs.map(\.outcome) == [.routed])
    }

    @Test(arguments: [0.0, 1, 2])
    func refusesToPushWithOneWing(degrees: Double) {
        let tilt = degrees * .pi / 180
        let bar = Polygon.rectangle(center: .zero, halfLength: 20, halfWidth: 76, heading: tilt)
        let grasps = Grasp.all(samples: Footprint.samples(of: bar), center: .zero, heading: 0)
        #expect(grasps.isEmpty == (degrees > 0))
    }

    @Test func releasesAnObjectThatBarelyMoves() async {
        let objects = [block(0, at: Vec(500, 300), to: Vec(500 + 1e-7, 300))]
        let plan = await planner.plan(objects)
        #expect(flaw(in: plan, for: objects) == nil)
        #expect(plan.legs.map(\.outcome) == [.routed])
    }

    @Test func nothingToMove() async {
        let plan = await planner.plan([block(0, at: Vec(500, 300))])
        #expect(plan.legs.isEmpty && plan.waypoints.isEmpty)
    }

    @Test func stopsAtTheTimeLimit() async {
        let objects = [block(0, at: Vec(400, 250), to: Vec(700, 250))]
        let plan = await RoutePlanner(timeLimit: .zero).plan(objects)
        #expect(plan.legs.map(\.outcome) == [.timedOut] && plan.waypoints.isEmpty)
    }

    @Test func stopsWhenCancelled() async {
        let objects = [block(0, at: Vec(400, 250), to: Vec(700, 250))]
        let task = Task {
            withUnsafeCurrentTask { $0?.cancel() }
            return await planner.plan(objects)
        }
        #expect(await task.value.legs.map(\.outcome) == [.timedOut])
    }

    @Test func headingsStayBelowAFullTurn() {
        for heading in [-1e-17, -1e-12, 2 * .pi, -.pi, 7.0] {
            let normalized = Pose(.zero, heading: heading).normalized.heading
            #expect(normalized >= 0 && normalized < 2 * .pi && abs(wrapped(normalized - heading)) < 1e-9)
        }
    }

    @Test func fieldMatchesExactDistances() {
        let outline = block(0, at: Vec(500, 300), heading: 0.4).outline
        let field = DistanceField([outline])
        var generator = SeededGenerator(state: 5)
        for _ in 0..<300 {
            let point = Vec(
                .random(in: 0..<Board.width, using: &generator),
                .random(in: 0..<Board.height, using: &generator))
            let edge = min(point.x, Board.width - point.x, point.y, Board.height - point.y)
            let exact = min(edge, Polygon.distance(outline, to: point))
            guard exact > Robot.clearance else { continue }
            #expect(field(point) < exact + 1.5 && field(point) > exact - 8)
        }
        #expect(field(Vec(-1, 300)) < 0)
    }

    @Test func clearFootprintKeepsTheClearance() {
        var generator = SeededGenerator(state: 6)
        for _ in 0..<300 {
            let outline = block(0, at: Vec(500, 380), heading: .random(in: 0...(.pi), using: &generator))
                .outline
            let offset = Vec(.random(in: 100...220, using: &generator), 0)
            let pose = Pose(
                Vec(500, 380) + offset.rotated(by: .random(in: 0...6, using: &generator)),
                heading: .random(in: 0...6, using: &generator))
            let room = parts(at: pose).map { gap($0, outline) }.min()!
            #expect(room >= Robot.clearance || !Footprint().isClear(pose, in: DistanceField([outline])))
        }
    }
}

private struct SeededGenerator: RandomNumberGenerator {
    var state: UInt64

    mutating func next() -> UInt64 {
        state &+= 0x9E37_79B9_7F4A_7C15
        var z = state
        z = (z ^ (z >> 30)) &* 0xBF58_476D_1CE4_E5B9
        z = (z ^ (z >> 27)) &* 0x94D0_49BB_1331_11EB
        return z ^ (z >> 31)
    }
}

private func block(_ id: Int, at center: Vec, to target: Vec? = nil, heading: Double = 0) -> DeskObject {
    let outline = Polygon.rectangle(
        center: center, halfLength: Board.blockSide / 2, halfWidth: Board.blockSide / 2, heading: heading)
    return DeskObject(id: id, outline: outline, offset: (target ?? center) - center)
}

/// Blocks with targets at least 200 mm away, all of them clear of the robot at home.
private func randomLayout(count: Int, spacing: Double, using generator: inout SeededGenerator) -> [DeskObject]
{
    func points() -> [Vec] {
        var points: [Vec] = []
        for _ in 0..<200 where points.count < count {
            let point = Vec(
                .random(in: 130...Board.width - 130, using: &generator),
                .random(in: 130...Board.height - 130, using: &generator))
            let reach = Vec(Robot.front, Robot.wheelHalfWidth).length + Robot.clearance + Board.blockSide
            if points.allSatisfy({ $0.distance(to: point) >= spacing }),
                point.distance(to: Robot.home.position) > reach
            {
                points.append(point)
            }
        }
        return points.count == count ? points : []
    }
    while true {
        let (starts, targets) = (points(), points())
        guard !starts.isEmpty, !targets.isEmpty,
            zip(starts, targets).allSatisfy({ $0.distance(to: $1) >= 200 })
        else { continue }
        return zip(starts, targets).enumerated().map { id, move in
            block(id, at: move.0, to: move.1, heading: .random(in: 0...(.pi), using: &generator))
        }
    }
}

/// Body and wheels. The cup leaves out the space in front of the blade face between the wings.
private func parts(at pose: Pose, cup: Bool = false) -> [[Vec]] {
    let (wing, flat) = ((Robot.halfWidth - Robot.bladeFlat / 2) / 2, Robot.bladeFlat / 2)
    let tips = (Robot.front - Robot.bladeFace) / 2
    let front = cup ? Robot.bladeFace : Robot.front
    let shapes = [
        (Vec((front - Robot.rear) / 2, 0), (front + Robot.rear) / 2, Robot.halfWidth),
        (Vec.zero, Robot.wheelRadius, Robot.wheelHalfWidth),
    ]
    let wings = [-1.0, 1].map { (Vec(Robot.bladeFace + tips, $0 * (flat + wing)), tips, wing) }
    return (shapes + (cup ? wings : [])).map { center, halfLength, halfWidth in
        Polygon.rectangle(
            center: pose.position + center.rotated(by: pose.heading), halfLength: halfLength,
            halfWidth: halfWidth, heading: pose.heading)
    }
}

/// Exact distance between convex polygons, negative when they overlap.
private func gap(_ a: [Vec], _ b: [Vec]) -> Double {
    guard !Polygon.overlap(a, b) else { return -1 }
    return min(
        a.map { Polygon.distance(b, to: $0) }.min()!, b.map { Polygon.distance(a, to: $0) }.min()!)
}

/// Where the robot drives on its own: up to each capture and from each release on.
private func drives(in plan: RoutePlan) -> [[Pose]] {
    var drives: [[Pose]] = [[]]
    var isHolding = false
    for waypoint in plan.waypoints {
        if waypoint.kind == .destination { isHolding = false }
        if !isHolding { drives[drives.count - 1].append(waypoint.pose) }
        if waypoint.kind == .object {
            isHolding = true
            drives.append([])
        }
    }
    return drives
}

/// True when two moves that do not follow each other cross.
private func crossesItself(_ poses: [Pose]) -> Bool {
    let moves = zip(poses, poses.dropFirst()).map { ($0.position, $1.position) }.filter { $0 != $1 }
    return moves.indices.contains { i in
        moves.indices.dropFirst(i + 2).contains { j in
            let ((a, b), (c, d)) = (moves[i], moves[j])
            return (b - a).cross(c - a) * (b - a).cross(d - a) < 0
                && (d - c).cross(a - c) * (d - c).cross(b - c) < 0
        }
    }
}

private func edgeRoom(_ outline: [Vec]) -> Double {
    outline.map { min($0.x, Board.width - $0.x, $0.y, Board.height - $0.y) }.min()!
}

/// Replays a route with exact polygons and returns the first broken rule.
private func flaw(in plan: RoutePlan, for objects: [DeskObject]) -> String? {
    let routed = plan.legs.filter { $0.outcome == .routed }
    guard plan.legs.map(\.id).sorted() == objects.filter(\.isMoved).map(\.id).sorted() else { return "legs" }
    guard let first = plan.waypoints.first, let last = plan.waypoints.last, !routed.isEmpty else {
        return plan.waypoints.isEmpty && routed.isEmpty ? nil : "empty"
    }
    guard first == Waypoint(pose: Robot.home) else { return "start" }
    guard plan.waypoints.count <= Robot.maxWaypoints else { return "count" }
    guard routed.first!.range.lowerBound == 1,
        plan.legs.prefix(routed.count).allSatisfy({ $0.outcome == .routed }),
        zip(routed, routed.dropFirst()).allSatisfy({ $0.range.upperBound == $1.range.lowerBound })
    else { return "ranges" }
    guard plan.waypoints.allSatisfy({ (0..<2 * .pi).contains($0.pose.heading) }) else { return "heading" }
    let homing = wrapped(last.pose.heading - Robot.home.heading)
    let isHome = last.pose.position.distance(to: Robot.home.position) < 1e-6 && abs(homing) < 1e-6
    guard plan.returnsHome == isHome else { return "home" }

    var pushes: [(id: Int, capture: Int, release: Int, isParked: Bool)] = []
    for leg in routed {
        let marks = leg.range.filter { plan.waypoints[$0].kind != .path }
        guard marks.map({ plan.waypoints[$0].kind }) == [.object, .destination],
            leg.range.upperBound == marks[1] + 2
        else { return "kinds \(leg.id)" }
        pushes.append((leg.id, marks[0], marks[1], false))
    }
    for park in plan.parks {
        guard let own = pushes.first(where: { $0.id == park.id }), own.capture > park.release else {
            return "park \(park.id)"
        }
        pushes.append((park.id, park.capture, park.release, true))
    }
    pushes.sort { $0.capture < $1.capture }
    guard zip(pushes, pushes.dropFirst()).allSatisfy({ $0.release + 1 < $1.capture }) else { return "pushes" }

    var outlines = Dictionary(uniqueKeysWithValues: objects.map { ($0.id, $0.outline) })
    for i in plan.waypoints.indices.dropFirst() {
        let (from, to) = (plan.waypoints[i - 1].pose, plan.waypoints[i].pose)
        let travel = to.position - from.position
        let turn = wrapped(to.heading - from.heading)
        let ahead = (travel * from.forward).sum()
        let isStraight = abs(turn) < 1e-9 && abs(travel.cross(from.forward)) < 1e-6
        guard isStraight || travel.length < 1e-9 && abs(turn) < Motion.largestTurn else { return "move \(i)" }

        let push = pushes.first { $0.capture <= i && i <= $0.release + 1 }
        let (capture, release) = (push?.capture ?? -2, push?.release ?? -2)
        let isHeld = i > capture && i <= release
        let isContact = isHeld || i == capture || i == release + 1
        if i == capture, ahead <= 0 || !isStraight { return "approach \(i)" }
        if isHeld, ahead < 0 { return "reverse with the object \(i)" }
        if i == release + 1, ahead >= 0 || !isStraight { return "retreat \(i)" }
        if let push, i == capture + 1 {
            let contact = parts(at: from, cup: true).map { gap($0, outlines[push.id]!) }.min()!
            if contact < 0 || contact > 1 { return "contact \(contact) at \(i)" }
        }
        let grip = isHeld ? outlines[push!.id]! : []

        let steps = max(Int(max(travel.length / 4, abs(turn) * 40).rounded(.up)), 1)
        for step in 0...steps {
            let t = Double(step) / Double(steps)
            let pose = Pose(from.position + travel * t, heading: from.heading + turn * t)
            if let push, isHeld {
                outlines[push.id] = grip.map { ($0 - from.position).rotated(by: turn * t) + pose.position }
            }
            let body = parts(at: pose)
            guard body.map(edgeRoom).min()! >= Robot.clearance else { return "robot at the edge \(i)" }
            for (id, outline) in outlines {
                if id == push?.id && isContact {
                    if !isHeld, parts(at: pose, cup: true).contains(where: { Polygon.overlap($0, outline) }) {
                        return "robot hits its object at \(i)"
                    }
                    continue
                }
                let room = body.map { gap($0, outline) }.min()!
                if room < Robot.clearance { return "robot \(room) from \(id) at \(i)" }
                guard isHeld, let held = outlines[push!.id] else { continue }
                if gap(held, outline) < Robot.clearance { return "object near \(id) at \(i)" }
            }
            if let push, isHeld, edgeRoom(outlines[push.id]!) < Robot.clearance {
                return "object at the edge \(i)"
            }
        }
        if let push, push.isParked, i == release,
            parts(at: Robot.home).contains(where: { gap($0, outlines[push.id]!) < Robot.clearance })
        {
            return "parked at HOME \(i)"
        }
        if let push, !push.isParked, i == release {
            let target = objects.first { $0.id == push.id }!.target
            if Polygon.centroid(outlines[push.id]!).distance(to: target) > 10 { return "missed target \(i)" }
        }
    }
    return nil
}

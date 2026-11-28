import Foundation

struct RoutePlanner: Sendable {
    /// For the whole request, which has to answer within 2 s on a phone.
    var timeLimit = Duration.seconds(1.5)
    /// Objects a plan may push out of the way and later to their targets.
    var parkLimit = 2

    @concurrent
    func plan(_ objects: [DeskObject]) async -> RoutePlan {
        let moved = objects.indices.filter { objects[$0].isMoved }
        guard !moved.isEmpty else { return RoutePlan() }
        let deadline = ContinuousClock.now + timeLimit
        var plan: RoutePlan?
        // The drive lattice can miss a narrow gap. A plan that routes every object but cannot return home
        // tries other lattices while time is left.
        for spacing in [20.0, 17, 23, 15, 25] {
            let start = Stage(outlines: objects.map(\.outline), remaining: moved, spacing: spacing)
            var tour = Tour(objects: objects, deadline: deadline, parkLimit: parkLimit, best: start)
            if tour.run(from: start) { return tour.plan }
            plan = plan ?? tour.plan
            guard plan?.legs.allSatisfy({ $0.outcome == .routed }) == true, ContinuousClock.now < deadline,
                !Task.isCancelled
            else { break }
        }
        return plan ?? RoutePlan()
    }
}

/// The board between two pushes.
private struct Stage {
    let outlines: [[Vec]]
    let remaining: [Int]
    /// Objects pushed out of the way that still have to reach their targets.
    let parked: [Int]
    let waypoints: [Waypoint]
    let legs: [RoutePlan.Leg]
    let parks: [RoutePlan.Park]
    let field: DistanceField
    let map: DriveMap
    let home: [Pose]?
    /// False when the push that led here turned with its object.
    let isStraight: Bool

    var pose: Pose { waypoints[waypoints.count - 1].pose }

    init(
        outlines: [[Vec]], remaining: [Int], parked: [Int] = [],
        waypoints: [Waypoint] = [Waypoint(pose: Robot.home)], legs: [RoutePlan.Leg] = [],
        parks: [RoutePlan.Park] = [], isStraight: Bool = true, spacing: Double
    ) {
        self.outlines = outlines
        self.remaining = remaining
        self.parked = parked
        self.waypoints = waypoints
        self.legs = legs
        self.parks = parks
        self.isStraight = isStraight
        field = DistanceField(outlines)
        map = DriveMap(from: waypoints[waypoints.count - 1].pose, in: field, spacing: spacing)
        home = map.path(to: Robot.home)
    }

    func adding(_ push: Push, of index: Int, id: Int, parking: Bool) -> Stage {
        var outlines = outlines
        outlines[index] = push.outline
        var waypoints = waypoints
        waypoints.append(push.approach, endingWith: .object)
        let capture = waypoints.count - 1
        waypoints.append(push.carry, endingWith: .destination)
        let release = waypoints.count - 1
        waypoints.append([push.retreat])
        var (legs, parks, parked, remaining) = (legs, parks, parked, remaining)
        if parking {
            waypoints[capture].kind = .path
            waypoints[release].kind = .path
            parks.append(RoutePlan.Park(id: id, capture: capture, release: release))
            parked.append(index)
        } else {
            let range = (legs.last?.range.upperBound ?? 1)..<waypoints.count
            legs.append(RoutePlan.Leg(id: id, outcome: .routed, range: range))
            parked.removeAll { $0 == index }
            remaining.removeAll { $0 == index }
        }
        return Stage(
            outlines: outlines, remaining: remaining, parked: parked, waypoints: waypoints, legs: legs,
            parks: parks, isStraight: push.isStraight, spacing: map.spacing)
    }
}

/// Depth first search over the order of the objects that keeps the longest route.
private struct Tour {
    let objects: [DeskObject]
    let deadline: ContinuousClock.Instant
    let parkLimit: Int
    var best: Stage
    var timedOut: Set<Int> = []
    private var visited: Set<[Int]> = []
    /// Zero on the first pass, then parkLimit.
    private var allowedParks = 0

    var plan: RoutePlan {
        let failed = best.remaining.map { index in
            let outcome = timedOut.contains(index) ? RoutePlan.Outcome.timedOut : .noPath
            return RoutePlan.Leg(id: objects[index].id, outcome: outcome, range: 0..<0)
        }
        guard !best.legs.isEmpty else { return RoutePlan(legs: failed) }
        var waypoints = best.waypoints
        waypoints.append(best.home ?? [])
        return RoutePlan(
            legs: best.legs + failed, waypoints: waypoints, returnsHome: best.home != nil, parks: best.parks)
    }

    /// Plans without moving anything out of the way first, so such pushes only come in when needed.
    /// A plan that routes every object but cannot return home tries the next lattice first.
    mutating func run(from start: Stage) -> Bool {
        if extend(start) { return true }
        guard parkLimit > 0, !best.remaining.isEmpty, ContinuousClock.now < deadline, !Task.isCancelled else {
            return false
        }
        (allowedParks, visited) = (parkLimit, [])
        return extend(start)
    }

    /// Returns true once every object is routed and the robot is back home.
    private mutating func extend(_ stage: Stage) -> Bool {
        guard stage.waypoints.count + (stage.home ?? []).count <= Robot.maxWaypoints else { return false }
        // A parked object must still reach its target, so the route cannot end here.
        if stage.parked.isEmpty {
            let gained = stage.legs.count - best.legs.count
            if gained > 0 || (gained == 0 && best.home == nil) { best = stage }
            if stage.remaining.isEmpty && stage.home != nil { return true }
        }
        // A parked object is told apart from the same object at its start, but not by its spot, so a
        // second spot is tried only when the first has no push.
        guard visited.insert(stage.remaining.map { stage.parked.contains($0) ? ~$0 : $0 }).inserted else {
            return false
        }
        let distances = stage.remaining.map {
            Polygon.centroid(stage.outlines[$0]).distance(to: stage.pose.position)
        }
        // A push that turns with the object waits until every other object had its chance to go straight.
        var (turning, stuck): ([Stage], [Int]) = ([], [])
        for (index, _) in zip(stage.remaining, distances).sorted(by: { $0.1 < $1.1 }) {
            guard !isOutOfTime(stage) else { return false }
            guard let next = push(index, to: objects[index].target, from: stage) else {
                stuck.append(index)
                continue
            }
            if !next.isStraight {
                turning.append(next)
            } else if extend(next) {
                return true
            }
        }
        for next in turning {
            if extend(next) { return true }
        }
        guard stage.parks.count < allowedParks else { return false }
        for index in inTheWay(of: stuck, in: stage) {
            for spot in spots(for: index, in: stage) {
                guard !isOutOfTime(stage) else { return false }
                if let next = push(index, to: spot, from: stage, parking: true), extend(next) { return true }
            }
        }
        return false
    }

    private mutating func isOutOfTime(_ stage: Stage) -> Bool {
        guard ContinuousClock.now > deadline || Task.isCancelled else { return false }
        timedOut.formUnion(stage.remaining)
        return true
    }

    /// Objects that wait for their own push, nearest first to the targets of the stuck ones.
    private func inTheWay(of stuck: [Int], in stage: Stage) -> [Int] {
        let reach = 2 * (Robot.front + Robot.rear)
        let gaps = stage.remaining.filter { !stage.parked.contains($0) }.map { index in
            let center = Polygon.centroid(stage.outlines[index])
            let gap = stuck.filter { $0 != index }.map { objects[$0].target.distance(to: center) }.min()
            return (index: index, gap: gap ?? .infinity)
        }
        return gaps.filter { $0.gap < reach }.sorted { $0.gap < $1.gap }.map(\.index)
    }

    /// Open spots for an object, ranked by the room around them less a little for the length of the push.
    /// Room counts up to the other objects, their targets and the lines to them, the edges and HOME.
    private func spots(for index: Int, in stage: Stage) -> [Vec] {
        func size(_ outline: [Vec]) -> (center: Vec, radius: Double) {
            let center = Polygon.centroid(outline)
            return (center, outline.map { $0.distance(to: center) }.max()!)
        }
        let (center, radius) = size(stage.outlines[index])
        let others = stage.outlines.indices.filter { $0 != index }
        let field = DistanceField(others.map { stage.outlines[$0] })
        // A line from an object to its target, as a two point outline.
        let lanes = stage.remaining.filter { $0 != index }.map { other in
            let (start, radius) = size(stage.outlines[other])
            return (line: [start, objects[other].target], radius: radius)
        }
        let ranked = stride(from: 0.0, through: Board.width, by: 40).flatMap { x in
            stride(from: 0.0, through: Board.height, by: 40).map { y in
                let spot = Vec(x, y)
                let lane = lanes.map { Polygon.distance($0.line, to: spot) - $0.radius }.min() ?? .infinity
                let room =
                    min(field(spot), spot.distance(to: Robot.home.position) - Robot.homeInset, lane) - radius
                return (spot: spot, room: room, score: min(room, 150) - spot.distance(to: center) / 10)
            }
        }.filter { $0.room > Footprint.margin }.sorted { $0.score > $1.score }.map(\.spot)
        var picked: [Vec] = []
        for spot in ranked where picked.count < 2 && picked.allSatisfy({ $0.distance(to: spot) > 150 }) {
            picked.append(spot)
        }
        return picked
    }

    /// The board after the cheapest push of one object.
    private mutating func push(_ index: Int, to target: Vec, from stage: Stage, parking: Bool = false)
        -> Stage?
    {
        let others = stage.outlines.indices.filter { $0 != index }.map { stage.outlines[$0] }
        let search = PushSearch(
            from: stage.pose, map: stage.map, all: stage.field, others: DistanceField(others),
            outline: stage.outlines[index], target: target)
        var (next, fallback): (Stage?, Stage?)
        let outcome = search.run(until: deadline) { push in
            let candidate = stage.adding(push, of: index, id: objects[index].id, parking: parking)
            // A push that leaves no way home is used only when no other push turns up.
            guard candidate.home != nil || stage.home == nil else {
                fallback = fallback ?? candidate
                return false
            }
            next = candidate
            return true
        }
        if outcome == .timedOut { timedOut.insert(index) }
        return next ?? fallback
    }
}

extension [Waypoint] {
    fileprivate mutating func append(_ poses: [Pose], endingWith kind: Waypoint.Kind = .path) {
        let first = count
        for pose in poses where !pose.isClose(to: self[count - 1].pose) {
            if count > first, pose.extends(self[count - 1].pose, from: self[count - 2].pose) { removeLast() }
            append(Waypoint(pose: pose.normalized))
        }
        // An object that barely moves still needs its own release point.
        if count == first, kind != .path { append(self[count - 1]) }
        if count > first { self[count - 1].kind = kind }
    }
}

extension Pose {
    /// Heading from 0 up to but not including 2 pi. A tiny negative turn would round up to 2 pi.
    var normalized: Pose {
        let turn = wrapped(heading)
        return Pose(position, heading: turn < -1e-9 ? turn + 2 * .pi : max(turn, 0))
    }

    fileprivate func isClose(to other: Pose) -> Bool {
        position.distance(to: other.position) < 1e-6 && abs(wrapped(heading - other.heading)) < 1e-6
    }

    fileprivate func extends(_ last: Pose, from previous: Pose) -> Bool {
        let turns = [wrapped(last.heading - previous.heading), wrapped(heading - last.heading)]
        if turns.allSatisfy({ abs($0) < 1e-6 }) { return true }
        return [previous, self].allSatisfy { $0.position.distance(to: last.position) < 1e-6 }
            && abs(turns[0] + turns[1]) < Motion.largestTurn
    }
}

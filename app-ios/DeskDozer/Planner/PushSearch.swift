import Foundation

struct Push: Sendable {
    /// Poses after the start, ending at the capture pose.
    let approach: [Pose]
    /// Poses after the capture pose, ending at the release pose.
    let carry: [Pose]
    let retreat: Pose
    let outline: [Vec]

    var isStraight: Bool {
        let headings = (approach.suffix(1) + carry).map(\.heading)
        return headings.allSatisfy { abs(wrapped($0 - headings[0])) < 1e-6 }
    }
}

/// Finds drives up to one object and pushes that end with its center on the target, cheapest first.
struct PushSearch {
    private enum Phase {
        case grasp, carry, release
    }

    private struct Node {
        let pose: Pose
        let cost: Double
        let grasp: Int
        var parent = -1
        var phase = Phase.grasp
        /// Set once the carry leaves the heading it captured the object with.
        var hasTurned = false
    }

    private static let headings = 24
    private static let turn = 2 * Double.pi / Double(headings)
    private static let step = 30.0
    private static let cell = 20.0
    private static let turnPenalty = 6.0
    /// Seconds added once a push leaves its line. Longer than any drive on the mat, so a straight push wins.
    private static let leavingLine = 1000.0
    /// Leaves the wing tips past the check margin with room for the field error, so the next drive can start.
    private static let retreat = Robot.front - Robot.bladeFace + Footprint.margin + 2.5

    private let start: Pose
    private let map: DriveMap
    private let others: DistanceField
    private let outline: [Vec]
    private let center: Vec
    private let target: Vec
    private let direction: Double
    private let grasps: [Grasp]
    private let robot = Footprint()

    /// The first field covers every object and the second one leaves out the pushed object.
    init(
        from start: Pose, map: DriveMap, all: DistanceField, others: DistanceField, outline: [Vec],
        target: Vec
    ) {
        let center = Polygon.centroid(outline)
        let direction = atan2(target.y - center.y, target.x - center.x)
        let samples = Footprint.samples(of: outline)
        let robot = robot
        self.start = start
        self.map = map
        self.others = others
        self.outline = outline
        self.center = center
        self.target = target
        self.direction = direction
        grasps = (0..<Self.headings).flatMap {
            Grasp.all(samples: samples, center: center, heading: direction + Double($0) * Self.turn)
        }.filter {
            let staging = $0.capture.advanced(by: -Self.retreat)
            return $0.footprint.isClear($0.capture, in: others) && robot.isClear(staging, in: all)
                && robot.isClear(from: $0.capture, to: staging, in: others)
        }
    }

    func run(until deadline: ContinuousClock.Instant, accept: (Push) -> Bool) -> RoutePlan.Outcome {
        var nodes: [Node] = []
        var queue = MinQueue()
        var costs: [Int: Double] = [:]
        var approaches: [Int: [Pose]] = [:]
        var rejected: Set<Int> = []

        func add(_ node: Node) {
            let grasp = grasps[node.grasp]
            let held = node.pose.position + grasp.center.rotated(by: node.pose.heading)
            let turn = mustLeaveLine(node) ? Self.leavingLine : 0
            queue.push(nodes.count, priority: node.cost + held.distance(to: target) / Robot.pushSpeed + turn)
            nodes.append(node)
        }
        for (i, grasp) in grasps.enumerated() {
            let drive = start.position.distance(to: grasp.capture.position) / Robot.cruiseSpeed
            add(Node(pose: grasp.capture, cost: drive + offsetCost(grasp), grasp: i))
        }
        while let (_, index) = queue.pop() {
            if Task.isCancelled || ContinuousClock.now > deadline { return .timedOut }
            let node = nodes[index]
            let grasp = grasps[node.grasp]
            switch node.phase {
            case .grasp:
                // An approach is planned only once its grasp looks like the cheapest option.
                guard let approach = approach(to: grasp) else { continue }
                approaches[node.grasp] = approach
                let cost = Motion.cost([start] + approach) + offsetCost(grasp)
                add(Node(pose: node.pose, cost: cost, grasp: node.grasp, phase: .carry))
            case .carry:
                if let release = release(from: node.pose, with: grasp) {
                    let cost = node.cost + carryCost(from: node, to: release)
                    add(Node(pose: release, cost: cost, grasp: node.grasp, parent: index, phase: .release))
                }
                for next in [
                    node.pose.advanced(by: Self.step),
                    Pose(node.pose.position, heading: node.pose.heading + Self.turn),
                    Pose(node.pose.position, heading: node.pose.heading - Self.turn),
                ] {
                    let hasTurned = node.hasTurned || next.heading != node.pose.heading
                    let cell = key(next, hasTurned: hasTurned)
                    let cost = node.cost + carryCost(from: node, to: next)
                    guard cost < costs[cell, default: .infinity],
                        grasp.footprint.isClear(from: node.pose, to: next, in: others)
                    else { continue }
                    costs[cell] = cost
                    add(
                        Node(
                            pose: next, cost: cost, grasp: node.grasp, parent: index, phase: .carry,
                            hasTurned: hasTurned))
                }
            case .release:
                // Another push that ends with the same heading would most likely be refused too.
                let ending = headingIndex(node.pose)
                guard !rejected.contains(ending) else { continue }
                let parents = sequence(first: node.parent) { nodes[$0].parent }.prefix { $0 >= 0 }
                let held = parents.reversed().map { nodes[$0].pose }
                let turned = Pose(held[held.count - 1].position, heading: node.pose.heading)
                let spin = node.pose.heading - grasp.capture.heading
                let push = Push(
                    approach: approaches[node.grasp] ?? [], carry: held.dropFirst() + [turned, node.pose],
                    retreat: node.pose.advanced(by: -Self.retreat),
                    outline: outline.map { ($0 - center).rotated(by: spin) + target })
                if accept(push) { return .routed }
                rejected.insert(ending)
            }
        }
        return .noPath
    }

    private func approach(to grasp: Grasp) -> [Pose]? {
        for distance in stride(from: Self.retreat, through: 200, by: 40) {
            let staging = grasp.capture.advanced(by: -distance)
            guard robot.isClear(from: grasp.capture, to: staging, in: others) else { return nil }
            if let path = map.path(to: staging) { return path + [grasp.capture] }
        }
        return nil
    }

    /// Heading and length of the straight push from this position that brings the object exactly to its target.
    private func aim(from position: Vec, with grasp: Grasp) -> (heading: Double, length: Double)? {
        let path = target - position
        let (ahead, aside) = (grasp.center.x, grasp.center.y)
        let length = max((path * path).sum() - aside * aside, 0).squareRoot() - ahead
        guard length > -1e-6 else { return nil }
        return (atan2(path.y, path.x) - atan2(aside, ahead + length), length)
    }

    /// A turn in place and a straight push bring the object exactly to its target.
    private func release(from pose: Pose, with grasp: Grasp) -> Pose? {
        guard let aim = aim(from: pose.position, with: grasp) else { return nil }
        let turned = Pose(pose.position, heading: aim.heading)
        let release = turned.advanced(by: aim.length)
        // The end decides most cases, so it is checked first.
        let isClear =
            grasp.footprint.isClear(release, in: others)
            && robot.isClear(from: release, to: release.advanced(by: -Self.retreat), in: others)
            && grasp.footprint.isClear(from: pose, to: turned, in: others)
            && grasp.footprint.isClear(from: turned, to: release, in: others)
        return isClear ? release : nil
    }

    private func carryCost(from node: Node, to end: Pose) -> Double {
        let turn = abs(wrapped(end.heading - node.pose.heading))
        let leaving = turn > 1e-6 && !node.hasTurned ? Self.leavingLine : 0
        return node.pose.position.distance(to: end.position) / Robot.pushSpeed
            + turn / Robot.turnSpeed * Self.turnPenalty + leaving
    }

    /// True when the push has not turned yet but the target is not straight ahead.
    private func mustLeaveLine(_ node: Node) -> Bool {
        guard !node.hasTurned else { return false }
        guard let aim = aim(from: node.pose.position, with: grasps[node.grasp]) else { return true }
        return abs(wrapped(aim.heading - node.pose.heading)) > 1e-6
    }

    private func offsetCost(_ grasp: Grasp) -> Double { abs(grasp.center.y) / 10 }

    private func headingIndex(_ pose: Pose) -> Int {
        (Int((wrapped(pose.heading - direction) / Self.turn).rounded()) + Self.headings) % Self.headings
    }

    /// A push that has not turned is kept apart from one that did, so the cheaper straight one cannot hide it.
    private func key(_ pose: Pose, hasTurned: Bool) -> Int {
        let column = Int(pose.position.x / Self.cell)
        let columns = Int(Board.width / Self.cell) + 1
        let cell = (Int(pose.position.y / Self.cell) * columns + column) * Self.headings + headingIndex(pose)
        return 2 * cell + (hasTurned ? 0 : 1)
    }
}

/// One way to hold an object against the blade.
struct Grasp: Sendable {
    let capture: Pose
    /// Object center relative to the robot, x forward.
    let center: Vec
    let footprint: Footprint

    /// Grasps for one push heading, the most centered first. Samples lie along the object outline.
    static func all(samples: [Vec], center: Vec, heading: Double) -> [Grasp] {
        let local = samples.map { ($0 - center).rotated(by: -heading) }
        let edges = zip(local, local.dropFirst() + local.prefix(1))
        let (left, right) = local.reduce((0.0, 0.0)) { (min($0.0, $1.y), max($0.1, $1.y)) }
        let flat = Robot.bladeFlat / 2
        let slack = max(flat - (right - left) / 2, 0)
        let middle = -(left + right) / 2
        return [middle, middle + slack, middle - slack].prefix(slack > 0 ? 3 : 1).compactMap { offset in
            // Inside the flat the blade face meets the object, outside it the wing tips do.
            let ends: [Vec] = edges.flatMap { a, b in
                [flat - offset, -flat - offset].filter { (a.y - $0) * (b.y - $0) < 0 }
                    .map { a + (b - a) * (($0 - a.y) / (b.y - a.y)) }
            }
            let faces = local.map { abs($0.y + offset) <= flat + 1e-6 ? Robot.bladeFace : Robot.front }
            let contacts = zip(local + ends, faces + ends.map { _ in Robot.front }).map { point, face in
                (reach: face - point.x, side: point.y + offset)
            }
            guard let ahead = contacts.map(\.reach).max() else { return nil }
            let touching = contacts.filter { $0.reach > ahead - 1 }.map(\.side)
            // One wing alone would spin the object.
            guard touching.min()! < flat - 1e-6, touching.max()! > -flat + 1e-6 else { return nil }
            let held = Vec(ahead, offset)
            return Grasp(
                capture: Pose(center - held.rotated(by: heading), heading: heading), center: held,
                footprint: Footprint(held: local.map { $0 + held }, around: held))
        }
    }
}

/// Cheapest drives from one pose to every pose the robot can reach without touching anything.
struct DriveMap {
    private static let steps = [
        (1, 0), (2, 1), (1, 1), (1, 2), (0, 1), (-1, 2), (-1, 1), (-2, 1),
        (-1, 0), (-2, -1), (-1, -1), (-1, -2), (0, -1), (1, -2), (1, -1), (2, -1),
    ]

    /// The lattice is anchored at the start, so the start is one of its nodes.
    let spacing: Double
    private let start: Pose
    private let field: DistanceField
    private let robot = Footprint()
    /// Reaches two nodes past the farthest point of the board.
    private let radius: Int
    private let axis: Vec
    private var costs: [Double]
    private var parents: [Int]

    init(from start: Pose, in field: DistanceField, spacing: Double) {
        self.spacing = spacing
        self.start = start
        self.field = field
        radius = Int(Vec(Board.width, Board.height).length / spacing) + 3
        axis = start.forward * spacing
        let side = 2 * radius + 1
        let headings = Self.steps.count
        costs = Array(repeating: .infinity, count: side * side * headings)
        parents = Array(repeating: -1, count: costs.count)
        let root = node(0, 0, 0)
        costs[root] = 0
        var queue = MinQueue()
        queue.push(root, priority: 0)
        while let (cost, current) = queue.pop() {
            guard cost == costs[current] else { continue }
            let heading = current % headings
            let cell = current - heading
            let jump = (Self.steps[heading].0 * side + Self.steps[heading].1) * headings
            let pose = pose(current)
            for next in [
                current + jump, current - jump,
                cell + (heading + 1) % headings, cell + (heading + headings - 1) % headings,
            ] {
                let target = self.pose(next)
                let total = cost + Motion.cost(from: pose, to: target)
                guard total < costs[next], robot.isClear(from: pose, to: target, in: field) else { continue }
                costs[next] = total
                parents[next] = current
                queue.push(next, priority: total)
            }
        }
    }

    /// Poses after the start, each a straight move or a turn in place from the one before.
    func path(to goal: Pose) -> [Pose]? {
        let offset = (goal.position - start.position).rotated(by: -start.heading) / spacing
        let (x, y) = (Int(offset.x.rounded()), Int(offset.y.rounded()))
        var best: (cost: Double, node: Int, link: [Pose])?
        for i in x - 2...x + 2 {
            for j in y - 2...y + 2 {
                for node in node(i, j, 0)..<node(i, j, Self.steps.count) where costs[node] < .infinity {
                    for link in Self.links(from: pose(node), to: goal) {
                        let cost = costs[node] + Motion.cost(link)
                        if cost < best?.cost ?? .infinity, isClear(link) { best = (cost, node, link) }
                    }
                }
            }
        }
        guard let best else { return nil }
        let chain = sequence(first: best.node) { parents[$0] }.prefix { $0 >= 0 }
        return Array(untangled(shortened(chain.dropFirst().reversed().map(pose) + best.link)).dropFirst())
    }

    /// Where the path crosses itself, the robot turns at the crossing when it can instead of driving the loop.
    private func untangled(_ poses: [Pose]) -> [Pose] {
        for i in poses.indices.dropLast() {
            for j in poses.indices.dropLast().dropFirst(i + 2) {
                let (a, b) = (poses[i].position, poses[i + 1].position)
                let (c, d) = (poses[j].position, poses[j + 1].position)
                let (s, t) = ((b - a).cross(c - a), (b - a).cross(d - a))
                guard s * t < 0, (d - c).cross(a - c) * (d - c).cross(b - c) < 0 else { continue }
                let crossing = c + (d - c) * (s / (s - t))
                let enter = Pose(crossing, heading: poses[i].heading)
                let leave = Pose(crossing, heading: poses[j].heading)
                if robot.isClear(from: enter, to: leave, in: field) {
                    return untangled(poses[...i] + [enter, leave] + poses[(j + 1)...])
                }
            }
        }
        return poses
    }

    private func shortened(_ poses: [Pose]) -> [Pose] {
        var result = [poses[0]]
        var i = 0
        while i < poses.count - 1 {
            let shortcut = poses.indices.reversed().prefix { $0 > i + 1 }.lazy.compactMap { j in
                Self.links(from: poses[i], to: poses[j])
                    .first { Motion.cost($0) <= Motion.cost(Array(poses[i...j])) && isClear($0) }
                    .map { (j, $0) }
            }.first
            if let (j, link) = shortcut {
                result += link.dropFirst()
                i = j
            } else {
                i += 1
                result.append(poses[i])
            }
        }
        return result
    }

    private func isClear(_ poses: [Pose]) -> Bool {
        zip(poses, poses.dropFirst()).allSatisfy { robot.isClear(from: $0, to: $1, in: field) }
    }

    /// Turn, drive and turn, either forward or in reverse.
    private static func links(from start: Pose, to end: Pose) -> [[Pose]] {
        let travel = end.position - start.position
        guard travel.length > 1e-6 else { return [[start, end]] }
        let bearing = atan2(travel.y, travel.x)
        return [bearing, bearing + .pi].map {
            [start, Pose(start.position, heading: $0), Pose(end.position, heading: $0), end]
        }
    }

    private func node(_ i: Int, _ j: Int, _ heading: Int) -> Int {
        ((i + radius) * (2 * radius + 1) + j + radius) * Self.steps.count + heading
    }

    private func pose(_ node: Int) -> Pose {
        let (cell, heading) = node.quotientAndRemainder(dividingBy: Self.steps.count)
        let (column, row) = cell.quotientAndRemainder(dividingBy: 2 * radius + 1)
        let (i, j) = (Double(column - radius), Double(row - radius))
        let (dx, dy) = Self.steps[heading]
        return Pose(
            start.position + axis * i + Vec(-axis.y, axis.x) * j,
            heading: start.heading + atan2(Double(dy), Double(dx)))
    }
}

struct MinQueue {
    private var items: [(priority: Double, index: Int)] = []

    mutating func push(_ index: Int, priority: Double) {
        var child = items.count
        items.append((priority, index))
        while child > 0, items[(child - 1) / 2].priority > items[child].priority {
            items.swapAt(child, (child - 1) / 2)
            child = (child - 1) / 2
        }
    }

    mutating func pop() -> (priority: Double, index: Int)? {
        guard let first = items.first, let last = items.popLast() else { return nil }
        guard !items.isEmpty else { return first }
        items[0] = last
        var parent = 0
        while 2 * parent + 1 < items.count {
            var child = 2 * parent + 1
            if child + 1 < items.count, items[child + 1].priority < items[child].priority { child += 1 }
            guard items[child].priority < items[parent].priority else { break }
            items.swapAt(child, parent)
            parent = child
        }
        return first
    }
}

enum Motion {
    /// A longer turn could be driven in either direction.
    static let largestTurn = 170 * Double.pi / 180

    /// Seconds for a straight move or a turn in place. Reverse counts double.
    static func cost(from start: Pose, to end: Pose) -> Double {
        let travel = end.position - start.position
        let slowdown = (travel * start.forward).sum() < 0 ? 2.0 : 1
        return travel.length * slowdown / Robot.cruiseSpeed
            + abs(wrapped(end.heading - start.heading)) / Robot.turnSpeed
    }

    static func cost(_ poses: [Pose]) -> Double {
        zip(poses, poses.dropFirst()).reduce(0) { $0 + cost(from: $1.0, to: $1.1) }
    }
}

extension Pose {
    func advanced(by distance: Double) -> Pose { Pose(position + forward * distance, heading: heading) }
}

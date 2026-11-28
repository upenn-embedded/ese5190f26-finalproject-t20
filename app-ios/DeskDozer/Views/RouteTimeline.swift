import Foundation

/// Where the robot and the pushed objects are at any time of a route.
struct RouteTimeline {
    struct Push {
        let id: Int
        /// Waypoint indexes.
        let capture: Int
        let release: Int
    }

    let waypoints: [Waypoint]
    let pushes: [Push]
    let distance: Double
    private let times: [Double]

    var duration: Double { times.last ?? 0 }

    init(_ plan: RoutePlan) {
        waypoints = plan.waypoints
        let legs = plan.legs.compactMap { leg -> Push? in
            guard let capture = leg.range.first(where: { plan.waypoints[$0].kind == .object }),
                let release = leg.range.first(where: { plan.waypoints[$0].kind == .destination })
            else { return nil }
            return Push(id: leg.id, capture: capture, release: release)
        }
        let parks = plan.parks.map { Push(id: $0.id, capture: $0.capture, release: $0.release) }
        pushes = (legs + parks).sorted { $0.capture < $1.capture }
        var (distance, time) = (0.0, 0.0)
        var times = plan.waypoints.isEmpty ? [] : [0.0]
        for (end, (from, to)) in zip(waypoints, waypoints.dropFirst()).enumerated() {
            let length = from.pose.position.distance(to: to.pose.position)
            let isPush = pushes.contains { $0.capture <= end && end < $0.release }
            distance += length
            time += length / (isPush ? Robot.pushSpeed : Robot.cruiseSpeed)
            time += abs(wrapped(to.pose.heading - from.pose.heading)) / Robot.turnSpeed
            times.append(time)
        }
        self.distance = distance
        self.times = times
    }

    func time(at index: Int) -> Double { times.indices.contains(index) ? times[index] : 0 }

    func pose(at time: Double) -> Pose {
        guard let end = times.firstIndex(where: { $0 > time }), end > 0 else {
            return (time > 0 ? waypoints.last : waypoints.first)?.pose ?? Robot.home
        }
        let (from, to) = (waypoints[end - 1].pose, waypoints[end].pose)
        let t = (time - times[end - 1]) / (times[end] - times[end - 1])
        return Pose(
            from.position + (to.position - from.position) * t,
            heading: from.heading + wrapped(to.heading - from.heading) * t)
    }

    /// Objects the robot has not touched yet are where they started.
    func poses(of objects: [DeskObject], at time: Double) -> [Int: Pose] {
        var poses = Dictionary(uniqueKeysWithValues: objects.map { ($0.id, Pose($0.center, heading: 0)) })
        for push in pushes where time > times[push.capture] {
            guard let start = poses[push.id] else { continue }
            poses[push.id] = carried(start, by: push, robot: pose(at: min(time, times[push.release])))
        }
        return poses
    }

    /// Where the center of a pushed object passes, through its parking spot when it has one.
    func path(of object: DeskObject) -> [Vec] { carries(of: object).joined().map(\.position) }

    /// Where a parked object waits for its own push.
    func spots(of object: DeskObject) -> [Pose] { carries(of: object).dropLast().map { $0[$0.count - 1] } }

    /// The poses of an object along each of its pushes.
    private func carries(of object: DeskObject) -> [[Pose]] {
        var start = Pose(object.center, heading: 0)
        return pushes.filter { $0.id == object.id }.map { push in
            let poses = waypoints[push.capture...push.release].map {
                carried(start, by: push, robot: $0.pose)
            }
            start = poses[poses.count - 1]
            return poses
        }
    }

    private func carried(_ start: Pose, by push: Push, robot: Pose) -> Pose {
        let capture = waypoints[push.capture].pose
        let turn = robot.heading - capture.heading
        return Pose(
            robot.position + (start.position - capture.position).rotated(by: turn),
            heading: start.heading + turn)
    }
}

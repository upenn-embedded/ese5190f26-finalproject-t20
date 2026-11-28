import Foundation

struct Pose: Hashable, Sendable {
    var position: Vec
    var heading: Double

    init(_ position: Vec, heading: Double) {
        self.position = position
        self.heading = heading
    }

    var forward: Vec { Vec(cos(heading), sin(heading)) }
}

struct DeskObject: Identifiable, Hashable, Sendable {
    let id: Int
    var outline: [Vec]
    var offset = Vec.zero

    var center: Vec { Polygon.centroid(outline) }
    var target: Vec { center + offset }
    var isMoved: Bool { offset != .zero }
    var placedOutline: [Vec] { outline.map { $0 + offset } }
}

struct Waypoint: Hashable, Sendable {
    enum Kind: Int, Sendable {
        case path, object, destination
    }

    var pose: Pose
    var kind = Kind.path
}

struct RoutePlan: Sendable {
    enum Outcome: Hashable, Sendable {
        case routed, noPath, timedOut
    }

    struct Leg: Identifiable, Sendable {
        let id: Int
        let outcome: Outcome
        /// Indexes into waypoints. Empty unless the object was routed.
        let range: Range<Int>
    }

    /// A push that moves an object out of the way before its own leg. Its points are path points, so the
    /// robot sees one object cycle per object.
    struct Park: Sendable {
        let id: Int
        /// Indexes into waypoints, inside a later leg.
        let capture: Int
        let release: Int
    }

    /// One leg per moved object. Routed legs come first in driving order.
    var legs: [Leg] = []
    var waypoints: [Waypoint] = []
    var returnsHome = false
    var parks: [Park] = []
}

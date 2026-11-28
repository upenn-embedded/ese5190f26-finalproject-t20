import Foundation

/// Millimeters. x points right and y points toward the front of the mat.
enum Board {
    static let width = 1016.0
    static let height = 762.0
    static let center = Vec(width / 2, height / 2)
    static let blockSide = 60.0
    static let maxObjects = 24
}

/// Distances from the axle center, which is the point the robot tracks.
enum Robot {
    static let front = 105.0
    static let rear = 100.0
    static let halfWidth = 89.0
    static let wheelHalfWidth = 118.5
    static let wheelRadius = 32.5
    static let bladeFace = 85.0
    static let bladeFlat = 100.0
    static let clearance = 15.0
    /// The body and the wheels together, with x forward and y to the right.
    static let outline: [Vec] = {
        let side = [
            Vec(front, halfWidth), Vec(wheelRadius, halfWidth), Vec(wheelRadius, wheelHalfWidth),
            Vec(-wheelRadius, wheelHalfWidth), Vec(-wheelRadius, halfWidth), Vec(-rear, halfWidth),
        ]
        return side + side.reversed().map { Vec($0.x, -$0.y) }
    }()
    /// Far enough from both edges for the robot to turn in place, facing the back of the mat.
    static let homeInset = (hypot(max(front, rear), wheelHalfWidth) + clearance).rounded(.up)
    static let home = Pose(Vec(homeInset, Board.height - homeInset), heading: 1.5 * .pi)
    static let cruiseSpeed = 100.0
    static let pushSpeed = 60.0
    static let turnSpeed = Double.pi / 4
    static let maxWaypoints = 500
}

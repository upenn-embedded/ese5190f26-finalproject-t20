import Foundation

/// Distance from any point on the board to the nearest edge or object, sampled on a grid.
struct DistanceField: Sendable {
    private let cell = 10.0
    private let columns: Int
    private var values: [Float] = []

    init(_ outlines: [[Vec]]) {
        columns = Int((Board.width / cell).rounded(.up)) + 1
        let discs = outlines.map { outline in
            let center = Polygon.centroid(outline)
            return (outline, center, outline.reduce(0) { max($0, $1.distance(to: center)) })
        }
        for row in 0...Int((Board.height / cell).rounded(.up)) {
            for column in 0..<columns {
                let point = Vec(Double(column), Double(row)) * cell
                var nearest = min(point.x, Board.width - point.x, point.y, Board.height - point.y)
                for (outline, center, radius) in discs where point.distance(to: center) - radius < nearest {
                    nearest = min(nearest, Polygon.distance(outline, to: point))
                }
                values.append(Float(nearest))
            }
        }
    }

    func callAsFunction(_ point: Vec) -> Double {
        guard point.x >= 0, point.y >= 0, point.x < Board.width, point.y < Board.height else { return -1 }
        let (x, y) = (point.x / cell, point.y / cell)
        let (column, row) = (Int(x), Int(y))
        let (u, v) = (Float(x) - Float(column), Float(y) - Float(row))
        let i = row * columns + column
        let top = values[i] + (values[i + 1] - values[i]) * u
        let bottom = values[i + columns] + (values[i + columns + 1] - values[i + columns]) * u
        return Double(top + (bottom - top) * v)
    }
}

/// Samples along the outline of the robot and of an object held by the blade, relative to the robot
/// with x forward.
struct Footprint: Sendable {
    private struct Part {
        /// Runs of five neighbors, each within two spacings of the middle one.
        let runs: [ArraySlice<Vec>]
        let center: Vec
        let radius: Double

        init(_ points: [Vec], around center: Vec) {
            runs = stride(from: 0, to: points.count, by: 5).map { points[$0..<min($0 + 5, points.count)] }
            self.center = center
            radius = points.reduce(0) { max($0, $1.distance(to: center)) }
        }
    }

    private static let spacing = 10.0
    /// Covers the error of the field and the gaps between samples, so the true gap stays above clearance.
    static let margin = Robot.clearance + 2.5
    private static let body = Part(samples(of: Robot.outline), around: .zero)

    private let parts: [Part]
    private let reach: Double

    init(held: [Vec] = [], around center: Vec = .zero) {
        parts = held.isEmpty ? [Self.body] : [Self.body, Part(held, around: center)]
        reach = parts.map { $0.center.length + $0.radius }.max()!
    }

    static func samples(of outline: [Vec]) -> [Vec] {
        zip(outline, outline.dropFirst() + outline.prefix(1)).flatMap { a, b in
            let count = max(Int((a.distance(to: b) / spacing).rounded(.up)), 1)
            return (0..<count).map { a + (b - a) * Double($0) / Double(count) }
        }
    }

    func isClear(_ pose: Pose, in field: DistanceField) -> Bool {
        let forward = pose.forward
        let side = Vec(-forward.y, forward.x)
        func room(_ point: Vec) -> Double { field(pose.position + forward * point.x + side * point.y) }
        return parts.allSatisfy { part in
            room(part.center) >= part.radius + Self.margin
                || part.runs.allSatisfy { run in
                    room(run[run.startIndex + run.count / 2]) >= Self.margin + 2 * Self.spacing
                        || run.allSatisfy { room($0) >= Self.margin }
                }
        }
    }

    /// Checks a straight move or a turn in place. The start is assumed clear.
    func isClear(from start: Pose, to end: Pose, in field: DistanceField) -> Bool {
        let turn = wrapped(end.heading - start.heading)
        guard abs(turn) < Motion.largestTurn else { return false }
        let travel = end.position - start.position
        let steps = Int((max(travel.length, abs(turn) * reach) / Self.spacing).rounded(.up))
        return (0..<steps).allSatisfy { step in
            let t = Double(step + 1) / Double(steps)
            return isClear(Pose(start.position + travel * t, heading: start.heading + turn * t), in: field)
        }
    }
}

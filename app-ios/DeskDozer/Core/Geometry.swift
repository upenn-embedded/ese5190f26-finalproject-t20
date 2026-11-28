import Foundation
import simd

typealias Vec = SIMD2<Double>

extension Vec {
    var length: Double { simd_length(self) }

    func distance(to other: Vec) -> Double { simd_distance(self, other) }

    func cross(_ other: Vec) -> Double { x * other.y - y * other.x }

    func rotated(by angle: Double) -> Vec {
        Vec(x * cos(angle) - y * sin(angle), x * sin(angle) + y * cos(angle))
    }
}

/// Wraps to the range from minus pi to pi.
func wrapped(_ angle: Double) -> Double { remainder(angle, 2 * .pi) }

/// Corner markers in photo coordinates from 0 to 1, y down.
struct Quad: Hashable, Sendable {
    var frontLeft: Vec
    var frontRight: Vec
    var backRight: Vec
    var backLeft: Vec

    static let initial = Quad(
        frontLeft: Vec(0.12, 0.8), frontRight: Vec(0.88, 0.8),
        backRight: Vec(0.82, 0.2), backLeft: Vec(0.18, 0.2))

    var corners: [Vec] { [frontLeft, frontRight, backRight, backLeft] }

    /// True when the corners form a convex shape in the expected order that is large enough to rectify.
    /// Aspect is the photo height divided by its width.
    func isUsable(aspect: Double) -> Bool {
        let points = corners.map { Vec($0.x, $0.y * aspect) }
        return points.indices.allSatisfy { i in
            let before = points[(i + 3) % 4] - points[i]
            let after = points[(i + 1) % 4] - points[i]
            let angle = atan2(before.cross(after), simd_dot(before, after))
            return before.length > 0.1 && angle > .pi / 9 && angle < .pi * 8 / 9
        }
    }
}

/// Projective map between two planes.
struct Homography: Sendable {
    private let matrix: simd_double3x3

    /// Maps the board in millimeters to the photo.
    init?(boardTo quad: Quad) {
        let (p0, p1, p2, p3) = (quad.backLeft, quad.backRight, quad.frontRight, quad.frontLeft)
        let sum = p0 - p1 + p2 - p3
        let (d1, d2) = (p1 - p2, p3 - p2)
        let determinant = d1.cross(d2)
        guard abs(determinant) > 1e-9 else { return nil }
        let g = sum.cross(d2) / determinant
        let h = d1.cross(sum) / determinant
        let u = (p1 - p0 + g * p1) / Board.width
        let v = (p3 - p0 + h * p3) / Board.height
        matrix = simd_double3x3(
            SIMD3(u.x, u.y, g / Board.width), SIMD3(v.x, v.y, h / Board.height), SIMD3(p0.x, p0.y, 1))
        guard abs(matrix.determinant) > 1e-15 else { return nil }
    }

    private init(_ matrix: simd_double3x3) { self.matrix = matrix }

    var inverse: Homography { Homography(matrix.inverse) }

    func callAsFunction(_ point: Vec) -> Vec {
        let mapped = matrix * SIMD3(point.x, point.y, 1)
        return Vec(mapped.x, mapped.y) / mapped.z
    }
}

enum Polygon {
    static func rectangle(center: Vec, halfLength: Double, halfWidth: Double, heading: Double = 0) -> [Vec] {
        [Vec(-1, -1), Vec(1, -1), Vec(1, 1), Vec(-1, 1)].map {
            center + ($0 * Vec(halfLength, halfWidth)).rotated(by: heading)
        }
    }

    static func area(_ points: [Vec]) -> Double {
        abs(edges(points).reduce(0) { $0 + $1.0.cross($1.1) }) / 2
    }

    static func centroid(_ points: [Vec]) -> Vec {
        guard let origin = points.first else { return .zero }
        var sum = Vec.zero
        var total = 0.0
        for (a, b) in edges(points) {
            let weight = (a - origin).cross(b - origin)
            sum += (a + b - 2 * origin) * weight
            total += weight
        }
        guard abs(total) > 1e-9 else { return points.reduce(.zero, +) / Double(points.count) }
        return origin + sum / (3 * total)
    }

    static func contains(_ points: [Vec], _ point: Vec) -> Bool {
        edges(points).reduce(false) { inside, edge in
            let (a, b) = edge
            guard (a.y > point.y) != (b.y > point.y) else { return inside }
            return point.x < a.x + (b.x - a.x) * (point.y - a.y) / (b.y - a.y) ? !inside : inside
        }
    }

    /// Distance from a point to the polygon, 0 inside.
    static func distance(_ points: [Vec], to point: Vec) -> Double {
        guard !contains(points, point) else { return 0 }
        return edges(points).reduce(.infinity) { nearest, edge in
            let along = edge.1 - edge.0
            let t = simd_dot(point - edge.0, along) / max(simd_length_squared(along), 1e-12)
            return min(nearest, point.distance(to: edge.0 + along * min(max(t, 0), 1)))
        }
    }

    /// Separating axis test for convex polygons. Touching does not count.
    static func overlap(_ a: [Vec], _ b: [Vec]) -> Bool {
        for (start, end) in edges(a) + edges(b) where start != end {
            let along = simd_normalize(end - start)
            let normal = Vec(-along.y, along.x)
            let (p, q) = (a.map { simd_dot($0, normal) }, b.map { simd_dot($0, normal) })
            if p.max()! <= q.min()! + 1e-6 || q.max()! <= p.min()! + 1e-6 { return false }
        }
        return true
    }

    static func convexHull(_ points: [Vec]) -> [Vec] {
        let sorted = points.sorted { ($0.x, $0.y) < ($1.x, $1.y) }
        guard sorted.count > 2 else { return sorted }
        func chain(_ points: some Sequence<Vec>) -> [Vec] {
            var hull: [Vec] = []
            for point in points {
                while hull.count > 1,
                    (hull[hull.count - 1] - hull[hull.count - 2]).cross(point - hull[hull.count - 2]) <= 0
                {
                    hull.removeLast()
                }
                hull.append(point)
            }
            return hull.dropLast()
        }
        return chain(sorted) + chain(sorted.reversed())
    }

    private static func edges(_ points: [Vec]) -> [(Vec, Vec)] {
        points.indices.map { (points[$0], points[($0 + 1) % points.count]) }
    }
}

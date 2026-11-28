import Foundation
import simd

enum MarkerDetector {
    private struct Marker {
        let center: Vec
        let area: Double
        let color: SIMD3<Float>
    }

    /// Square millimeters.
    private static let markerSizes = 250.0...5000
    private static let thresholds: [Float] = [0.6, 0.45]
    private static let focalLengths = (0..<14).map { 0.4 * pow(1.18, Double($0)) }
    private static let maxDistortion = 0.05

    /// Corners in photo coordinates from 0 to 1, or nil unless four markers fit a mat seen from its front.
    static func corners(in photo: PixelBuffer) -> Quad? {
        let gains = photo.whiteBalance()
        let yellowness = (0..<photo.width * photo.height).map { photo.yellowness(at: $0, gains: gains) }
        let best = thresholds.lazy.compactMap { threshold in
            bestQuad(among: markers(yellowness.map { $0 > threshold }, in: photo), in: photo)
        }.first
        guard let best else { return nil }
        let size = Vec(Double(photo.width), Double(photo.height))
        let corners = best.corners.map { $0 / size }
        return Quad(
            frontLeft: corners[0], frontRight: corners[1], backRight: corners[2], backLeft: corners[3])
    }

    private static func markers(_ yellow: [Bool], in photo: PixelBuffer) -> [Marker] {
        let pixels = Double(yellow.count)
        let sizes = max(12, pixels * 0.00004)...max(12, pixels * 0.02)
        return Array(
            Grid(width: photo.width, height: photo.height).regions(yellow)
                .filter { sizes.contains(Double($0.count)) }
                .compactMap { marker($0, in: photo) }
                .sorted { $0.area > $1.area }
                .prefix(16))
    }

    /// Nil for regions too long or too ragged to be a piece of tape.
    private static func marker(_ region: [Int], in photo: PixelBuffer) -> Marker? {
        let points = region.map { Vec(Double($0 % photo.width), Double($0 / photo.width)) + 0.5 }
        let box = points.reduce(points[0], simd_max) - points.reduce(points[0], simd_min) + 1
        let area = Double(region.count)
        guard (0.3...3).contains(box.x / box.y), area > 0.4 * box.x * box.y else { return nil }
        let color = region.reduce(SIMD3<Float>.zero) { $0 + photo.color(at: $1) }
        return Marker(center: points.reduce(.zero, +) / area, area: area, color: color / color.sum())
    }

    private static func bestQuad(
        among markers: [Marker], in photo: PixelBuffer
    ) -> (corners: [Vec], score: Double)? {
        var best: (corners: [Vec], score: Double)?
        for a in markers.indices {
            for b in markers.indices.dropFirst(a + 1) {
                for c in markers.indices.dropFirst(b + 1) {
                    for d in markers.indices.dropFirst(c + 1) {
                        let group = fromFrontLeft([markers[a], markers[b], markers[c], markers[d]])
                        let score = score(group, in: photo)
                        if score > best?.score ?? 0 { best = (group.map(\.center), score) }
                    }
                }
            }
        }
        return best
    }

    /// The front edge is the lowest one in the photo.
    private static func fromFrontLeft(_ group: [Marker]) -> [Marker] {
        let middle = group.reduce(.zero) { $0 + $1.center } / 4
        func angle(_ marker: Marker) -> Double {
            atan2(middle.y - marker.center.y, marker.center.x - middle.x)
        }
        let around = group.sorted { angle($0) < angle($1) }
        func edgeHeight(_ i: Int) -> Double { around[i].center.y + around[(i + 1) % 4].center.y }
        let front = (0..<4).max { edgeHeight($0) < edgeHeight($1) }!
        return (0..<4).map { around[(front + $0) % 4] }
    }

    private static func score(_ group: [Marker], in photo: PixelBuffer) -> Double {
        let corners = group.map(\.center)
        let (width, height) = (Double(photo.width), Double(photo.height))
        let quad = Quad(
            frontLeft: corners[0], frontRight: corners[1], backRight: corners[2], backLeft: corners[3])
        let area = Polygon.area(corners) / (width * height)
        guard area > 0.08, quad.isUsable(aspect: 1),
            let toBoard = Homography(boardTo: quad)?.inverse
        else { return 0 }
        let sizes = group.map { marker in
            let origin = toBoard(marker.center)
            let right = toBoard(marker.center + Vec(1, 0)) - origin
            let down = toBoard(marker.center + Vec(0, 1)) - origin
            return marker.area * abs(right.cross(down))
        }
        let colors = group.map(\.color)
        let spread = simd_distance(colors.reduce(colors[0], simd_min), colors.reduce(colors[0], simd_max))
        let similarity = sizes.min()! / sizes.max()!
        let distortion = distortion(corners.map { $0 - Vec(width, height) / 2 }, side: max(width, height))
        guard similarity > 0.4, markerSizes.contains(sizes.max()!), distortion < maxDistortion, spread < 0.06
        else { return 0 }
        return area * similarity * (1 - distortion / maxDistortion)
    }

    /// Smallest deviation from the true mat shape over the focal lengths of phone cameras.
    private static func distortion(_ corners: [Vec], side: Double) -> Double {
        let points = corners.map { SIMD3($0.x, $0.y, 1) }
        let (frontLeft, frontRight, backRight, backLeft) = (points[0], points[1], points[2], points[3])
        let diagonal = cross(frontLeft, backRight)
        let right =
            dot(diagonal, backLeft) / dot(cross(frontRight, backRight), backLeft) * frontRight - frontLeft
        let back =
            dot(diagonal, frontRight) / dot(cross(backLeft, backRight), frontRight) * backLeft - frontLeft
        return focalLengths.map { focal in
            let scale = SIMD3(1, 1, focal * side)
            let (u, v) = (right * scale, back * scale)
            let aspect = simd_length(u) / simd_length(v) * Board.height / Board.width
            return hypot(dot(u, v) / (simd_length(u) * simd_length(v)), log(aspect))
        }.min()!
    }
}

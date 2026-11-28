import CoreGraphics
import simd

/// Where the camera was above the mat, found from the corners in the photo.
struct Viewpoint: Sendable {
    private typealias Side = (point: Vec, normal: Vec)

    private struct Sample {
        let point: Vec
        var depth = Double.infinity
        var farRim = false
        var color = SIMD3<Double>.zero
    }

    /// The point on the board right below the camera, in millimeters.
    let ground: Vec

    /// Phone focal lengths from about 17 to 52 mm full frame equivalent, as a share of the photo diagonal.
    private static let focalRange = 0.4...1.2
    /// Millimeters between the points looked at.
    private static let spacing = 2.0
    /// Millimeters of the outline left out, where the object blends with the mat.
    private static let inset = 5.0
    /// Millimeters inside the inset that show the color of the top at the far edge.
    private static let rim = 5.0
    /// Smallest color difference between the sides and the top, in log units.
    private static let contrast = 0.15
    /// Share of the object that must fit the sides and top.
    private static let fit = 0.85
    /// Share by which the sides and top must fit better than any straight line.
    private static let margin = 0.006

    /// Nil when the corners do not form a usable board.
    init?(corners: Quad, photoSize: CGSize) {
        let size = Vec(photoSize.width, photoSize.height)
        guard corners.isUsable(aspect: size.y / size.x) else { return nil }
        let points = [corners.backLeft, corners.backRight, corners.frontRight, corners.frontLeft].map {
            SIMD3(($0 - 0.5) * size, 1)
        }
        let weights = simd_double3x3(points[1], points[3], points[0]).inverse * points[2]
        // Projects board millimeters to pixels from the photo center, up to scale.
        let right = (weights.x * points[1] + weights.z * points[0]) / Board.width
        let front = (weights.y * points[3] + weights.z * points[0]) / Board.height
        let origin = -weights.z * points[0]
        // The board axes are square to each other and equally long, which fixes the focal length when the
        // photo is not cropped. Photos taken nearly straight down leave it open, so it stays in phone range.
        func flat(_ a: SIMD3<Double>, _ b: SIMD3<Double>) -> Double { a.x * b.x + a.y * b.y }
        let slopes = SIMD2(flat(right, front), flat(right, right) - flat(front, front))
        let offsets = SIMD2(right.z * front.z, right.z * right.z - front.z * front.z)
        let inverseSquare = -simd_dot(slopes, offsets) / simd_dot(slopes, slopes)
        let estimate = inverseSquare > 0 ? 1 / inverseSquare.squareRoot() / size.length : .infinity
        let focal = min(max(estimate, Self.focalRange.lowerBound), Self.focalRange.upperBound) * size.length
        let unfocused = SIMD3(1 / focal, 1 / focal, 1)
        let (x, y, offset) = (right * unfocused, front * unfocused, origin * unfocused)
        let scale = 2 / (simd_length(x) + simd_length(y))
        let axes = simd_double3x3(x * scale, y * scale, simd_normalize(simd_cross(x, y)))
        let camera = axes.inverse * (offset * -scale)
        ground = Vec(camera.x, camera.y)
    }

    /// The base of an object whose outline on the board also covers its sides and top, which lean away
    /// from the camera. The edge between the near sides and the top tells how far.
    func footprint(of outline: [Vec], in board: PixelBuffer) -> [Vec] {
        let center = Polygon.centroid(outline)
        guard outline.count > 2, center != ground else { return outline }
        let away = simd_normalize(center - ground)
        let near = outline.map { simd_dot($0 - ground, away) }.min()!
        let lean = near > 0 ? lean(of: outline, away: away, in: board) : 0
        guard lean > 0 else { return outline }
        // The top is the base scaled up from the ground point, so scaling the outline back down by as much
        // brings its far edge onto the base.
        let shrunk = outline.map { ground + ($0 - ground) * near / (near + lean) }
        let base = Polygon.convexHull(Self.clipped(outline, to: shrunk))
        return base.count > 2 ? base : outline
    }

    /// How far the top reaches past the near sides, which are darker than the top and end at the same depth
    /// behind every near edge. Zero when a straight line splits the colors about as well, as a print on a
    /// flat object would.
    private func lean(of outline: [Vec], away: Vec, in board: PixelBuffer) -> Double {
        let sides = Self.sides(of: outline).map { (side: $0, facing: simd_dot($0.normal, away)) }
        let scale = Double(board.width) / Board.width
        let last = Vec(Double(board.width - 1), Double(board.height - 1))
        let (low, high) = (outline.reduce(outline[0], simd_min), outline.reduce(outline[0], simd_max))
        var samples: [Sample] = []
        for y in stride(from: low.y.rounded(.down) + 0.5, to: high.y, by: Self.spacing) {
            points: for x in stride(from: low.x.rounded(.down) + 0.5, to: high.x, by: Self.spacing) {
                var sample = Sample(point: Vec(x, y))
                for (side, facing) in sides {
                    let gap = simd_dot(side.normal, side.point - sample.point)
                    guard gap >= Self.inset else { continue points }
                    if facing < -1e-6 { sample.depth = min(sample.depth, gap / -facing) }
                    if facing > 0.3, gap < Self.inset + Self.rim { sample.farRim = true }
                }
                let pixel = (sample.point * scale).clamped(lowerBound: .zero, upperBound: last)
                sample.color = log(
                    SIMD3<Double>(board.color(at: Int(pixel.y) * board.width + Int(pixel.x))) + 16)
                samples.append(sample)
            }
        }
        let rim = samples.filter(\.farRim).map(\.color)
        guard rim.count >= 10 else { return 0 }
        let top = Self.median(rim)
        // Sides get less light than the top.
        let isSide = samples.map {
            simd_distance($0.color, top) > Self.contrast && ($0.color - top).sum() < 0
        }
        let (count, dark) = (samples.count, isSide.filter { $0 }.count)
        // Dark samples below a split and light ones above it fit.
        func fit(_ below: SIMD2<Int>) -> Int { below.x + count - dark - below.y }
        let best = Self.splits(samples.map(\.depth), isSide).max { fit($0.1) < fit($1.1) }
        let line =
            (0..<90).map { step in
                let direction = Vec(1, 0).rotated(by: Double(step) * .pi / 90)
                let splits = Self.splits(samples.map { simd_dot($0.point, direction) }, isSide)
                return splits.map { max(fit($1), count - fit($1)) }.max() ?? 0
            }.max() ?? 0
        guard let (lean, below) = best, Double(fit(below)) >= Self.fit * Double(count) else { return 0 }
        return Double(fit(below) - line) >= Self.margin * Double(count) ? lean : 0
    }

    /// For each millimeter step of the values, how many samples below it are sides and how many are not.
    private static func splits(_ values: [Double], _ isSide: [Bool]) -> [(Double, SIMD2<Int>)] {
        let low = values.min() ?? 0
        var counts = [SIMD2<Int>](repeating: .zero, count: Int((values.max() ?? low) - low) + 2)
        for (value, side) in zip(values, isSide) {
            counts[Int(value - low)] &+= side ? SIMD2(1, 0) : SIMD2(0, 1)
        }
        var below = SIMD2<Int>.zero
        return counts.indices.map { index in
            defer { below &+= counts[index] }
            return (low + Double(index), below)
        }
    }

    /// Medians ignore bits of grid line or shadow.
    private static func median(_ colors: [SIMD3<Double>]) -> SIMD3<Double> {
        let middle = colors.count / 2
        return SIMD3(
            colors.map(\.x).sorted()[middle], colors.map(\.y).sorted()[middle],
            colors.map(\.z).sorted()[middle])
    }

    /// The part of a convex outline inside another one.
    private static func clipped(_ outline: [Vec], to other: [Vec]) -> [Vec] {
        sides(of: other).reduce(outline) { kept, side in
            kept.indices.flatMap { index in
                let (a, b) = (kept[index], kept[(index + 1) % kept.count])
                let outA = simd_dot(side.normal, a - side.point)
                let outB = simd_dot(side.normal, b - side.point)
                let crossing = (outA <= 0) != (outB <= 0) ? [a + (b - a) * outA / (outA - outB)] : []
                return (outA <= 0 ? [a] : []) + crossing
            }
        }
    }

    /// Edges of a convex outline with their outward normals.
    private static func sides(of outline: [Vec]) -> [Side] {
        let middle = outline.reduce(.zero, +) / Double(outline.count)
        return outline.indices.compactMap { index in
            let a = outline[index]
            let edge = outline[(index + 1) % outline.count] - a
            guard edge.length > 1e-9 else { return nil }
            let normal = Vec(edge.y, -edge.x) / edge.length
            return (a, simd_dot(normal, a - middle) < 0 ? -normal : normal)
        }
    }
}

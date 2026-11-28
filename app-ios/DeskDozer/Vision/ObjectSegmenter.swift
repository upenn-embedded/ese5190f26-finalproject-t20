import Foundation
import simd

/// Finds everything that differs from the mat on a rectified board at 1 pixel per millimeter.
enum ObjectSegmenter {
    /// Millimeters per grid cell.
    private static let cell = 2
    private static let faint: Float = 0.07
    private static let colorful: Float = 0.12
    private static let shadowLimit: Float = 0.6

    /// Convex outlines in millimeters, largest first.
    static func outlines(in board: PixelBuffer) -> [[Vec]] {
        let grid = Grid(width: board.width / cell, height: board.height / cell)
        let rough = objectMask(contrast(of: board, on: grid, ignoring: nil), on: grid)
        let mask = objectMask(contrast(of: board, on: grid, ignoring: grid.dilated(rough, by: 3)), on: grid)
        let parts = grid.regions(grid.dilated(mask, by: 1))
            .map { $0.filter { mask[$0] } }
            .filter { !isBorder($0, on: grid) }
            .map { outline(of: $0, on: grid) }
            .filter { !isMarker($0, in: board) }
        return largest(merged(parts))
    }

    /// Plausible object outlines, largest first.
    static func largest(_ outlines: [[Vec]]) -> [[Vec]] {
        outlines.map { (outline: $0, area: Polygon.area($0)) }
            .filter { (150...Board.width * Board.height * 0.8).contains($0.area) }
            .sorted { $0.area > $1.area }
            .prefix(Board.maxObjects)
            .map(\.outline)
    }

    /// Log ratio of each cell to the mat around it, so shading turns into a small neutral offset.
    /// Cells of objects found in a first rough pass are left out of the mat.
    private static func contrast(of board: PixelBuffer, on grid: Grid, ignoring: [Bool]?) -> [SIMD3<Float>] {
        var contrast = (0..<grid.count).map { index in
            let (x, y) = (grid.column(index) * cell, grid.row(index) * cell)
            let start = y * board.width + x
            let sum =
                board.color(at: start) + board.color(at: start + 1)
                + board.color(at: start + board.width) + board.color(at: start + board.width + 1)
            return log(sum / 4 + 16)
        }
        let sample = stride(from: 0, to: grid.count, by: 17).map { contrast[$0] }
        let mat = SIMD3(
            quantile(0.5, of: sample.map(\.x)), quantile(0.5, of: sample.map(\.y)),
            quantile(0.5, of: sample.map(\.z)))
        for index in contrast.indices { contrast[index] -= mat }
        let passes: [(Int, Float)] = [(200, 0.6), (120, 0.35), (80, 0.2), (60, 0.15)]
        for (pass, (radius, tolerance)) in passes.enumerated() {
            // Later passes average darker and brighter cells apart so a shadow edge leaves no halo.
            let sides: [Float] = ignoring != nil && pass > 1 ? [-1, 1] : [0]
            let sums = sides.map { side in
                BoxSums(grid) { index in
                    let value = contrast[index]
                    let usable = abs(value).max() < tolerance && value.sum() * side >= 0
                    return usable && ignoring?[index] != true ? SIMD4(value, 1) : .zero
                }
            }
            for index in contrast.indices {
                let sum = sums[contrast[index].sum() < 0 ? 0 : sides.count - 1](around: index, radius: radius)
                contrast[index] -= SIMD3(sum.x, sum.y, sum.z) / max(sum.w, 1)
            }
        }
        return contrast
    }

    private static func objectMask(_ contrast: [SIMD3<Float>], on grid: Grid) -> [Bool] {
        let brightness = contrast.map { $0.sum() / 3 }
        let difference = zip(contrast, brightness).map { value, mean in
            max(abs(mean) / shadowLimit, abs(value - mean).max() / colorful)
        }
        let core = grid.dilated(grid.opened(difference).map { $0 > 1 }, by: 2)
        var mask = zip(core, difference).map { $0 && $1 > 1 }
        for side: Float in [1, -1] {
            let edge = grid.dilated(mask, by: 1)
            let level = grid.opened(brightness.indices.map { edge[$0] ? 1 : brightness[$0] * side })
            var accepted = [Float](repeating: 0, count: grid.count)
            // Neutral cells may be soft shadow or glare, so they only count with a sharp outline.
            for region in grid.regions(level.indices.map { level[$0] > faint && !edge[$0] }) {
                let typical = quantile(0.75, of: region.map { level[$0] })
                let rim = region.filter { index in
                    grid.neighbors(index, radius: 1).contains { level[$0] <= faint || edge[$0] }
                }
                let sharp = rim.filter { index in
                    let nearby = grid.neighbors(index, radius: 2).filter { !edge[$0] }.map { level[$0] }
                    return nearby.max()! - max(0, nearby.min()!) > typical * 0.6
                }
                guard sharp.count * 5 > rim.count * 2 else { continue }
                for index in region where level[index] > typical * 0.6 { accepted[index] = 1 }
            }
            for (index, value) in grid.opened(accepted).enumerated() where value > 0 { mask[index] = true }
        }
        return mask
    }

    /// True for yellow tape in a corner of the board.
    static func isMarker(_ outline: [Vec], in board: PixelBuffer) -> Bool {
        let size = Vec(Board.width, Board.height)
        guard outline.allSatisfy({ min($0, size - $0).max() < 80 }) else { return false }
        let scale = Double(board.width) / Board.width
        let center = Polygon.centroid(outline)
        let gains = board.whiteBalance()
        let yellow = outline.filter { corner in
            let pixel = (corner + center) / 2 * scale
            return board.yellowness(at: Int(pixel.y) * board.width + Int(pixel.x), gains: gains) > 0.3
        }
        return yellow.count * 2 > outline.count
    }

    private static func isBorder(_ region: [Int], on grid: Grid) -> Bool {
        region.allSatisfy { index in
            let (x, y) = (grid.column(index), grid.row(index))
            return min(x, grid.width - 1 - x, y, grid.height - 1 - y) < 6
        }
    }

    private static func outline(of region: [Int], on grid: Grid) -> [Vec] {
        Polygon.convexHull(
            region.flatMap { index in
                let corner = Vec(Double(grid.column(index)), Double(grid.row(index)))
                return [Vec(0, 0), Vec(1, 0), Vec(1, 1), Vec(0, 1)].map { (corner + $0) * Double(cell) }
            })
    }

    /// Joins outlines that overlap.
    private static func merged(_ outlines: [[Vec]]) -> [[Vec]] {
        outlines.reduce(into: []) { merged, outline in
            var outline = outline
            while let part = merged.firstIndex(where: { Polygon.overlap($0, outline) }) {
                outline = Polygon.convexHull(outline + merged.remove(at: part))
            }
            merged.append(outline)
        }
    }

    private static func quantile(_ fraction: Double, of values: [Float]) -> Float {
        values.sorted()[Int(fraction * Double(values.count))]
    }
}

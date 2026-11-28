import Accelerate

/// Row by row cells with the morphology that both detectors share.
struct Grid: Sendable {
    let width: Int
    let height: Int

    var count: Int { width * height }

    func column(_ index: Int) -> Int { index % width }

    func row(_ index: Int) -> Int { index / width }

    func window(_ index: Int, radius: Int) -> (columns: Range<Int>, rows: Range<Int>) {
        let (x, y) = (column(index), row(index))
        return (
            max(0, x - radius)..<min(width, x + radius + 1), max(0, y - radius)..<min(height, y + radius + 1)
        )
    }

    func neighbors(_ index: Int, radius: Int) -> [Int] {
        let (columns, rows) = window(index, radius: radius)
        return rows.flatMap { row in columns.map { row * width + $0 } }
    }

    /// Indexes of each group of set cells that touch by a side.
    func regions(_ mask: [Bool]) -> [[Int]] {
        var pending = mask
        var regions: [[Int]] = []
        for start in pending.indices where pending[start] {
            pending[start] = false
            var region = [start]
            var next = 0
            while next < region.count {
                let index = region[next]
                next += 1
                func visit(_ neighbor: Int) {
                    guard pending[neighbor] else { return }
                    pending[neighbor] = false
                    region.append(neighbor)
                }
                if column(index) > 0 { visit(index - 1) }
                if column(index) < width - 1 { visit(index + 1) }
                if index >= width { visit(index - width) }
                if index < count - width { visit(index + width) }
            }
            regions.append(region)
        }
        return regions
    }

    /// Flattens everything thinner than 7 cells that rises above its surroundings.
    func opened(_ values: [Float]) -> [Float] {
        let source = vImage.PixelBuffer(
            pixelValues: values, size: vImage.Size(width: width, height: height),
            pixelFormat: vImage.PlanarF.self)
        let eroded = vImage.PixelBuffer(size: source.size, pixelFormat: vImage.PlanarF.self)
        let kernel = vImage.Size(width: 7, height: 7)
        source.applyMorphology(operation: .minimize(kernelSize: kernel), destination: eroded)
        eroded.applyMorphology(operation: .maximize(kernelSize: kernel), destination: source)
        return source.array
    }

    func dilated(_ mask: [Bool], by radius: Int) -> [Bool] {
        let set = BoxSums(self) { SIMD4(repeating: mask[$0] ? 1 : 0) }
        return (0..<count).map { set(around: $0, radius: radius).w > 0 }
    }
}

/// Summed area table, so the sum over any window takes four reads.
struct BoxSums {
    private let grid: Grid
    private var table: [SIMD4<Float>]

    init(_ grid: Grid, value: (Int) -> SIMD4<Float>) {
        self.grid = grid
        let stride = grid.width + 1
        table = Array(repeating: .zero, count: stride * (grid.height + 1))
        for y in 0..<grid.height {
            var sum = SIMD4<Float>.zero
            for x in 0..<grid.width {
                sum += value(y * grid.width + x)
                table[(y + 1) * stride + x + 1] = table[y * stride + x + 1] + sum
            }
        }
    }

    func callAsFunction(around index: Int, radius: Int) -> SIMD4<Float> {
        let (columns, rows) = grid.window(index, radius: radius)
        let (top, bottom) = (rows.lowerBound * (grid.width + 1), rows.upperBound * (grid.width + 1))
        return table[bottom + columns.upperBound] - table[top + columns.upperBound]
            - table[bottom + columns.lowerBound] + table[top + columns.lowerBound]
    }
}

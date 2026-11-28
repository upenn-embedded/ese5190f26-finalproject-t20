import CoreGraphics
import SwiftUI

/// The part of the board photo that shows one object.
struct Piece: Sendable {
    static let pixelsPerMM = 2.0

    let image: CGImage?
    /// The whole object as the photo shows it, which can be larger than its base.
    let outline: [Vec]
    /// Millimeters.
    let frame: CGRect
    /// The table around the object.
    let table: Color

    init(_ outline: [Vec], in board: CGImage) {
        let points = outline.map { CGPoint(x: $0.x, y: $0.y) }
        let path = CGMutablePath()
        path.addLines(between: points)
        let frame = path.boundingBox.integral
        let scale = Self.pixelsPerMM
        let context = CGContext(
            data: nil, width: Int(frame.width * scale), height: Int(frame.height * scale),
            bitsPerComponent: 8, bytesPerRow: 0, space: CGColorSpace(name: CGColorSpace.sRGB)!,
            bitmapInfo: CGImageAlphaInfo.premultipliedLast.rawValue)
        if let context {
            context.scaleBy(x: scale, y: scale)
            context.translateBy(x: -frame.minX, y: frame.maxY - Board.height)
            context.saveGState()
            context.translateBy(x: 0, y: Board.height)
            context.scaleBy(x: 1, y: -1)
            context.addPath(path)
            context.restoreGState()
            context.clip()
            context.draw(board, in: CGRect(x: 0, y: 0, width: Board.width, height: Board.height))
        }
        image = context?.makeImage()
        self.frame = frame
        self.outline = outline
        table = Self.table(around: outline, frame, in: board)
    }

    private static func table(around outline: [Vec], _ frame: CGRect, in board: CGImage) -> Color {
        let margin = 10.0
        let area = frame.insetBy(dx: -margin, dy: -margin)
            .applying(CGAffineTransform(scaleX: pixelsPerMM, y: pixelsPerMM))
            .intersection(CGRect(x: 0, y: 0, width: board.width, height: board.height))
        guard let crop = board.cropping(to: area) else { return Color(.card) }
        let pixels = PixelBuffer(crop)
        let center = Polygon.centroid(outline)
        let colors = outline.compactMap { corner -> SIMD3<Float>? in
            let arm = corner - center
            let point = (corner + arm * (margin * 0.8 / arm.length)) * pixelsPerMM
            let (x, y) = (Int(point.x - area.minX), Int(point.y - area.minY))
            guard (0..<pixels.width).contains(x), (0..<pixels.height).contains(y) else { return nil }
            return pixels.color(at: y * pixels.width + x)
        }
        guard !colors.isEmpty else { return Color(.card) }
        func median(_ channel: Int) -> Double {
            Double(colors.map { $0[channel] }.sorted()[colors.count / 2]) / 255
        }
        return Color(red: median(0), green: median(1), blue: median(2))
    }
}

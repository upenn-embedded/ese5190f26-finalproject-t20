import CoreGraphics

/// RGBA8 pixels in sRGB, row by row from the top.
struct PixelBuffer: Sendable {
    let width: Int
    let height: Int
    private(set) var bytes: [UInt8]

    /// Shrinks the image when its longest side exceeds maxSide.
    init(_ image: CGImage, maxSide: Int = .max) {
        let scale = min(1, Double(maxSide) / Double(max(image.width, image.height)))
        width = max(1, Int((Double(image.width) * scale).rounded()))
        height = max(1, Int((Double(image.height) * scale).rounded()))
        bytes = [UInt8](repeating: 0, count: width * height * 4)
        bytes.withUnsafeMutableBytes { [width, height] buffer in
            let context = CGContext(
                data: buffer.baseAddress, width: width, height: height, bitsPerComponent: 8,
                bytesPerRow: width * 4, space: CGColorSpace(name: CGColorSpace.sRGB)!,
                bitmapInfo: CGImageAlphaInfo.noneSkipLast.rawValue)
            context?.interpolationQuality = .medium
            context?.draw(image, in: CGRect(x: 0, y: 0, width: width, height: height))
        }
    }

    func color(at index: Int) -> SIMD3<Float> {
        SIMD3(Float(bytes[index * 4]), Float(bytes[index * 4 + 1]), Float(bytes[index * 4 + 2]))
    }

    /// Channel gains that turn the typical color around the center, which is the mat, gray.
    func whiteBalance() -> SIMD3<Float> {
        var samples = [[UInt8]](repeating: [], count: 3)
        for y in stride(from: height / 4, to: height * 3 / 4 + 1, by: 4) {
            for x in stride(from: width / 4, to: width * 3 / 4 + 1, by: 4) {
                for channel in 0..<3 { samples[channel].append(bytes[(y * width + x) * 4 + channel]) }
            }
        }
        let medians = samples.map { Float($0.sorted()[$0.count / 2]) + 1 }
        let typical = SIMD3(medians[0], medians[1], medians[2])
        return (typical.sum() / 3 / typical).clamped(
            lowerBound: SIMD3(repeating: 0.6), upperBound: SIMD3(repeating: 1.6))
    }

    /// Saturation of yellow tape, 0 for other hues and for dark pixels.
    func yellowness(at index: Int, gains: SIMD3<Float>) -> Float {
        let color = color(at: index) * gains
        let (red, green) = (color.x - color.z, color.y - color.z)
        guard color.max() > 50, green > 0.45 * red, red > 0.75 * green else { return 0 }
        return min(red, green) / color.max()
    }
}

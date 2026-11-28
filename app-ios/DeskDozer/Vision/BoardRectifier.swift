import CoreImage
import CoreImage.CIFilterBuiltins
import Foundation
import ImageIO

enum BoardRectifier {
    enum Failure: LocalizedError {
        case unreadable
        case unusableCorners

        var errorDescription: String? {
            switch self {
            case .unreadable: "This photo could not be read. Try another one."
            case .unusableCorners: "The mat could not be straightened. Check the four corners."
            }
        }
    }

    private static let maxSide = 3000
    private static let context = CIContext(options: [.cacheIntermediates: false])

    /// Upright copy of an encoded photo with its longest side limited.
    static func normalized(_ data: Data) throws -> CGImage {
        let options: [CFString: Any] = [
            kCGImageSourceCreateThumbnailFromImageAlways: true,
            kCGImageSourceCreateThumbnailWithTransform: true,
            kCGImageSourceThumbnailMaxPixelSize: maxSide,
            kCGImageSourceShouldCacheImmediately: true,
        ]
        guard let source = CGImageSourceCreateWithData(data as CFData, nil),
            let image = CGImageSourceCreateThumbnailAtIndex(source, 0, options as CFDictionary)
        else { throw Failure.unreadable }
        return image
    }

    /// Top down view where the board point (x, y) in millimeters lands on pixel (x, y) * pixelsPerMM.
    static func rectify(_ image: CGImage, corners: Quad, pixelsPerMM: Double) throws -> CGImage {
        let (width, height) = (Double(image.width), Double(image.height))
        guard corners.isUsable(aspect: height / width) else { throw Failure.unusableCorners }
        func pixel(_ corner: Vec) -> CGPoint { CGPoint(x: corner.x * width, y: (1 - corner.y) * height) }
        let filter = CIFilter.perspectiveCorrection()
        filter.inputImage = CIImage(cgImage: image)
        filter.topLeft = pixel(corners.backLeft)
        filter.topRight = pixel(corners.backRight)
        filter.bottomLeft = pixel(corners.frontLeft)
        filter.bottomRight = pixel(corners.frontRight)
        guard let flat = filter.outputImage else { throw Failure.unusableCorners }
        let size = CGSize(width: Board.width * pixelsPerMM, height: Board.height * pixelsPerMM)
        let extent = flat.extent
        let scaled =
            flat
            .transformed(by: .init(translationX: -extent.minX, y: -extent.minY))
            .transformed(by: .init(scaleX: size.width / extent.width, y: size.height / extent.height))
        guard let board = context.createCGImage(scaled, from: CGRect(origin: .zero, size: size)) else {
            throw Failure.unusableCorners
        }
        return board
    }
}

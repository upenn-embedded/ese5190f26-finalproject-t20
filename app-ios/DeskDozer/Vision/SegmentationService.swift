import Foundation
import ImageIO
import UniformTypeIdentifiers
import simd

/// Object outlines from the hosted segmentation service.
struct SegmentationService: Sendable {
    enum Failure: LocalizedError, Equatable {
        case unreadableBoard
        case unreachable
        case rejectedKey
        case rejected(status: Int, reason: String?)
        case unreadableReply

        var errorDescription: String? {
            switch self {
            case .unreadableBoard: "The board image could not be prepared for the segmentation service."
            case .unreachable: "The segmentation service cannot be reached. Check the internet connection."
            case .rejectedKey: "The segmentation service rejected the key. Check it in Settings."
            case .rejected(let status, nil): "The segmentation service failed with status \(status)."
            case .rejected(_, let reason?): "The segmentation service failed. \(reason)"
            case .unreadableReply: "The segmentation service sent a reply that could not be read."
            }
        }
    }

    private struct Shape {
        let outline: [Vec]
        let confidence: Double
    }

    private static let endpoint = URL(string: "https://serverless.roboflow.com/sam3/concept_segment")!
    private static let ephemeral = URLSession(configuration: .ephemeral)
    private static let maxSide = 1600

    var session = Self.ephemeral

    /// Convex outlines in millimeters, largest first.
    func outlines(in board: CGImage, key: String) async throws -> [[Vec]] {
        let request = try Self.request(for: board, key: key)
        let (data, response): (Data, URLResponse)
        do {
            (data, response) = try await session.data(for: request)
        } catch {
            try Task.checkCancellation()
            throw Failure.unreachable
        }
        let status = (response as? HTTPURLResponse)?.statusCode ?? 0
        let reply = Self.isShallow(data) ? try? JSONSerialization.jsonObject(with: data) : nil
        guard 200..<300 ~= status else {
            throw [401, 403].contains(status)
                ? Failure.rejectedKey : .rejected(status: status, reason: Self.reason(in: reply))
        }
        guard let reply, Self.hasPredictions(reply) else { throw Failure.unreadableReply }
        let scale = min(1, Double(Self.maxSide) / Double(max(board.width, board.height)))
        let sent = Vec(Double(board.width), Double(board.height)) * scale
        let pixels = PixelBuffer(board)
        let shapes = Self.shapes(in: reply, imageSize: sent)
            .filter { !ObjectSegmenter.isMarker($0.outline, in: pixels) }
        return ObjectSegmenter.largest(Self.distinct(shapes))
    }

    /// The parser recurses, and a deeply nested reply would overflow the stack of this task.
    static func isShallow(_ data: Data, limit: Int = 64) -> Bool {
        var depth = 0
        for byte in data {
            switch byte {
            case UInt8(ascii: "["), UInt8(ascii: "{"): depth += 1
            case UInt8(ascii: "]"), UInt8(ascii: "}"): depth -= 1
            default: continue
            }
            if depth > limit { return false }
        }
        return true
    }

    private static func request(for board: CGImage, key: String) throws -> URLRequest {
        let jpeg = NSMutableData()
        let options: [CFString: Any] = [
            kCGImageDestinationLossyCompressionQuality: 0.92, kCGImageDestinationImageMaxPixelSize: maxSide,
        ]
        guard
            let destination = CGImageDestinationCreateWithData(
                jpeg, UTType.jpeg.identifier as CFString, 1, nil)
        else { throw Failure.unreadableBoard }
        CGImageDestinationAddImage(destination, board, options as CFDictionary)
        guard CGImageDestinationFinalize(destination) else { throw Failure.unreadableBoard }
        let body: [String: Any] = [
            "format": "polygon",
            "image": ["type": "base64", "value": (jpeg as Data).base64EncodedString()],
            "prompts": [["type": "text", "text": "objects on a desk"]],
        ]
        var request = URLRequest(
            url: endpoint.appending(queryItems: [URLQueryItem(name: "api_key", value: key)]))
        request.httpMethod = "POST"
        request.timeoutInterval = 30
        request.setValue("application/json", forHTTPHeaderField: "Content-Type")
        request.httpBody = try JSONSerialization.data(withJSONObject: body)
        return request
    }

    private static func reason(in reply: Any?) -> String? {
        let reply = reply as? [String: Any]
        let reason =
            reply?["error"] as? String
            ?? (reply?["error"] as? [String: Any])?["message"] as? String
            ?? reply?["message"] as? String
        return reason?.isEmpty == false ? reason : nil
    }

    private static func hasPredictions(_ reply: Any) -> Bool {
        if let list = reply as? [Any] { return list.contains(where: hasPredictions) }
        guard let record = reply as? [String: Any] else { return false }
        return record["predictions"] != nil || record.values.contains(where: hasPredictions)
    }

    /// Workflow replies hold points beside their image size and direct replies hold masks.
    private static func shapes(in reply: Any, imageSize: Vec) -> [Shape] {
        if let list = reply as? [Any] { return list.flatMap { shapes(in: $0, imageSize: imageSize) } }
        guard let record = reply as? [String: Any] else { return [] }
        let image = record["image"] as? [String: Any]
        let imageSize =
            vector(image?["width"], image?["height"]).flatMap { $0.min() > 0 ? $0 : nil } ?? imageSize
        let polygons = (record["masks"] as? [Any] ?? []) + [record["points"] ?? []]
        let found = polygons.compactMap { polygon -> Shape? in
            let points = (polygon as? [Any] ?? []).compactMap(point)
            let size = points.allSatisfy { $0.max() <= 1.01 } ? Vec(1, 1) : imageSize
            let board = Vec(Board.width, Board.height)
            let outline = Polygon.convexHull(
                points.map { ($0 / size * board).clamped(lowerBound: .zero, upperBound: board) })
            guard outline.count > 2 else { return nil }
            return Shape(outline: outline, confidence: record["confidence"] as? Double ?? 0.5)
        }
        return found + record.values.flatMap { shapes(in: $0, imageSize: imageSize) }
    }

    private static func point(_ value: Any) -> Vec? {
        if let pair = value as? [Any], pair.count > 1 { return vector(pair[0], pair[1]) }
        let record = value as? [String: Any]
        return vector(record?["x"], record?["y"])
    }

    private static func vector(_ x: Any?, _ y: Any?) -> Vec? {
        guard let x = x as? Double, let y = y as? Double else { return nil }
        return Vec(x, y)
    }

    /// Keeps the most confident of shapes that cover the same box.
    private static func distinct(_ shapes: [Shape]) -> [[Vec]] {
        shapes.sorted { $0.confidence > $1.confidence }.reduce(into: []) { kept, shape in
            if kept.allSatisfy({ boxOverlap($0, shape.outline) < 0.82 }) { kept.append(shape.outline) }
        }
    }

    /// Intersection over union of the bounding boxes.
    private static func boxOverlap(_ a: [Vec], _ b: [Vec]) -> Double {
        let (minA, maxA) = (a.reduce(a[0], simd_min), a.reduce(a[0], simd_max))
        let (minB, maxB) = (b.reduce(b[0], simd_min), b.reduce(b[0], simd_max))
        let shared = simd_max(simd_min(maxA, maxB) - simd_max(minA, minB), .zero)
        let sizes = [maxA - minA, maxB - minB, shared].map { $0.x * $0.y }
        return sizes[2] / (sizes[0] + sizes[1] - sizes[2])
    }
}

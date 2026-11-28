import Foundation

struct RoutePacket: Encodable {
    struct Point: Encodable {
        let xCm: Double
        let yCm: Double
        let headingRad: Double
        let type: Int

        /// The robot counts from where it starts, so HOME is (0, 0) facing 0 with y to its right.
        init(_ waypoint: Waypoint) {
            let home = Robot.home
            let position = (waypoint.pose.position - home.position).rotated(by: -home.heading)
            xCm = Self.rounded(position.x / 10, places: 3)
            yCm = Self.rounded(position.y / 10, places: 3)
            headingRad = Self.rounded(wrapped(waypoint.pose.heading - home.heading), places: 5)
            type = waypoint.kind.rawValue
        }

        /// Short decimals keep the request small for the ESP32.
        private static func rounded(_ value: Double, places: Double) -> Double {
            let scale = pow(10, places)
            // Adding zero clears the sign of negative zero, which JSON parsers may drop.
            return (value * scale).rounded() / scale + 0
        }
    }

    let points: [Point]
    let crc16: UInt16

    init(_ route: [Waypoint]) {
        points = route.map(Point.init)
        crc16 = Self.crc16(Self.uartBytes(points))
    }

    static func uartBytes(_ points: [Point]) -> [UInt8] {
        littleEndian(UInt16(points.count))
            + points.flatMap { point in
                [point.xCm, point.yCm, point.headingRad].flatMap { littleEndian(Float($0).bitPattern) }
                    + [UInt8(point.type)]
            }
    }

    /// CRC-16/CCITT-FALSE
    static func crc16(_ bytes: [UInt8]) -> UInt16 {
        bytes.reduce(0xFFFF) { crc, byte in
            (0..<8).reduce(crc ^ UInt16(byte) << 8) { crc, _ in
                crc & 0x8000 == 0 ? crc << 1 : crc << 1 ^ 0x1021
            }
        }
    }

    private static func littleEndian(_ value: some FixedWidthInteger) -> [UInt8] {
        withUnsafeBytes(of: value.littleEndian) { Array($0) }
    }
}

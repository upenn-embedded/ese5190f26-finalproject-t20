import Foundation

enum RobotError: LocalizedError, Equatable {
    case badAddress
    case httpOnly
    case unreachable
    case timedOut
    case maybeDelivered
    case stopNotConfirmed
    case rejected(String)
    case routeTooLong(Int)
    case unsupported
    case unexpectedReply

    var errorDescription: String? {
        switch self {
        case .badAddress:
            "Enter a name such as esp32.local or an IPv4 address such as 192.168.1.42. A port may follow a colon."
        case .httpOnly:
            "The robot only supports http. Remove https from the address."
        case .unreachable:
            """
            The robot could not be reached. Check that it is on, that this device is on the same Wi-Fi \
            network, and that Local Network is allowed for DeskDozer in Settings.
            """
        case .timedOut:
            "The robot did not answer in time."
        case .maybeDelivered:
            """
            The robot did not confirm the route. It may already have it and may start moving. \
            Check the robot before sending again.
            """
        case .stopNotConfirmed:
            "The robot did not confirm that it stopped. Press STOP on the robot."
        case .rejected(let message):
            message.isEmpty
                ? "The robot rejected the request." : "The robot rejected the request. It said: \(message)"
        case .routeTooLong(let count):
            "This route has \(count) points. The robot accepts at most \(Robot.maxWaypoints)."
        case .unsupported:
            "The robot does not support this request."
        case .unexpectedReply:
            "The robot did not answer as expected. Check the address."
        }
    }
}

struct RobotAddress: Hashable, Sendable {
    let url: URL

    init(_ text: String) throws(RobotError) {
        let text = text.trimmingCharacters(in: .whitespacesAndNewlines).lowercased()
        guard !text.hasPrefix("https:") else { throw .httpOnly }
        let label = "[a-z0-9](?:[a-z0-9-]*[a-z0-9])?"
        guard
            let match = try? Regex("(?:http://)?(\(label)(?:\\.\(label))*)(?::([0-9]{1,5}))?/?")
                .wholeMatch(in: text),
            var host = match[1].substring.map(String.init)
        else { throw .badAddress }
        if host.allSatisfy({ $0.isNumber || $0 == "." }) {
            let octets = host.split(separator: ".").map { UInt8($0) }
            guard octets.count == 4, !octets.contains(nil) else { throw .badAddress }
            host = octets.map { String($0!) }.joined(separator: ".")
        } else if host.contains("."), !host.hasSuffix(".local") {
            throw .badAddress
        }
        let port = match[2].substring.map { UInt16($0) ?? 0 }
        guard port != 0, let url = URL(string: "http://\(host)\(port.map { ":\($0)" } ?? "")") else {
            throw .badAddress
        }
        self.url = url
    }
}

struct Delivery: Decodable, Equatable, Sendable {
    let forwarded: Int
    /// The robot's own answer to the checksum. Nil when it does not report one.
    let confirmed: Bool?

    private enum CodingKeys: String, CodingKey {
        case forwarded
        case confirmed = "ack"
    }
}

struct RobotStatus: Decodable, Equatable, Sendable {
    let state: String
    let point: Int?
    let placed: Int?
    let blocked: [Int]?

    var isComplete: Bool { state.uppercased() == "COMPLETE" }
    /// True unless the robot reports that it waits, finished or stopped.
    var isRunning: Bool { !["IDLE", "COMPLETE", "STOPPED"].contains(state.uppercased()) }
}

struct RobotClient: Sendable {
    let address: RobotAddress
    var sendTimeout = Duration.seconds(10)
    var statusTimeout = Duration.seconds(1)
    var stopTimeout = Duration.seconds(2)
    var checkTimeout = Duration.seconds(5)

    private static let session = URLSession(
        configuration: .ephemeral, delegate: SingleRequest(), delegateQueue: nil)

    func check() async throws {
        let greeting = try await request("GET", "", timeout: checkTimeout)
        guard greeting.starts(with: Data("hello from esp32".utf8)) else { throw RobotError.unexpectedReply }
    }

    /// Never retried, because the robot starts driving as soon as it has the route.
    func send(_ route: [Waypoint]) async throws -> Delivery {
        guard route.count <= Robot.maxWaypoints else { throw RobotError.routeTooLong(route.count) }
        let body = try JSONEncoder().encode(RoutePacket(route))
        try Task.checkCancellation()
        do {
            let reply = try await request("POST", "waypoints", body: body, timeout: sendTimeout)
            let delivery = try decode(Delivery.self, from: reply)
            guard delivery.forwarded == route.count else { throw RobotError.unexpectedReply }
            return delivery
        } catch RobotError.timedOut, RobotError.unexpectedReply, is CancellationError {
            throw RobotError.maybeDelivered
        }
    }

    func status() async throws -> RobotStatus {
        try decode(RobotStatus.self, from: await request("GET", "status", timeout: statusTimeout))
    }

    /// Any failure tells the user to use the button on the robot.
    func stop() async throws {
        struct Reply: Decodable { let stopped: Bool }
        let reply = try? decode(Reply.self, from: await request("POST", "stop", timeout: stopTimeout))
        guard reply?.stopped == true else { throw RobotError.stopNotConfirmed }
    }

    private func request(
        _ method: String, _ path: String, body: Data? = nil, timeout: Duration
    ) async throws -> Data {
        var request = URLRequest(
            url: address.url.appending(path: path), cachePolicy: .reloadIgnoringLocalCacheData)
        request.httpMethod = method
        request.httpBody = body
        request.setValue("application/json", forHTTPHeaderField: "Content-Type")
        do {
            let (data, response) = try await load(request, timeout: timeout)
            switch (response as? HTTPURLResponse)?.statusCode ?? 0 {
            case 200..<300:
                return data
            case 404:
                throw RobotError.unsupported
            case 400..<500:
                let message = String(decoding: data.prefix(300), as: UTF8.self)
                throw RobotError.rejected(message.trimmingCharacters(in: .whitespacesAndNewlines))
            default:
                throw RobotError.unexpectedReply
            }
        } catch let error as URLError {
            switch error.code {
            case .cancelled where Task.isCancelled:
                throw CancellationError()
            case .timedOut:
                throw RobotError.timedOut
            case .cannotFindHost, .cannotConnectToHost, .dnsLookupFailed, .notConnectedToInternet,
                .appTransportSecurityRequiresSecureConnection:
                throw RobotError.unreachable
            default:
                throw RobotError.unexpectedReply
            }
        }
    }

    /// The timeout of a URLRequest starts over with every byte, so a slow reply could last forever.
    private func load(_ request: URLRequest, timeout: Duration) async throws -> (Data, URLResponse) {
        try await withThrowingTaskGroup(of: (Data, URLResponse).self) { group in
            defer { group.cancelAll() }
            group.addTask { try await Self.session.data(for: request) }
            group.addTask {
                try await Task.sleep(for: timeout)
                throw RobotError.timedOut
            }
            return try await group.next()!
        }
    }

    private func decode<T: Decodable>(_ type: T.Type, from data: Data) throws -> T {
        do {
            return try JSONDecoder().decode(type, from: data)
        } catch {
            throw RobotError.unexpectedReply
        }
    }
}

/// Without this, URLSession repeats a POST after a redirect or a password challenge.
private final class SingleRequest: NSObject, URLSessionTaskDelegate {
    func urlSession(
        _ session: URLSession, task: URLSessionTask, willPerformHTTPRedirection response: HTTPURLResponse,
        newRequest request: URLRequest
    ) async -> URLRequest? {
        nil
    }

    func urlSession(
        _ session: URLSession, task: URLSessionTask, didReceive challenge: URLAuthenticationChallenge
    ) async -> (URLSession.AuthChallengeDisposition, URLCredential?) {
        (.cancelAuthenticationChallenge, nil)
    }
}

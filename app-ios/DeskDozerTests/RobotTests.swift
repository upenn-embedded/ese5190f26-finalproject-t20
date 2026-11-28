import Foundation
import Network
import Testing
import os

@testable import DeskDozer

struct RoutePacketTests {
    private let route = [
        Waypoint(pose: Robot.home),
        Waypoint(pose: Self.local(310.123456, 98.7654321, heading: -.pi / 3), kind: .object),
        Waypoint(pose: Self.local(700, 200.05, heading: 7), kind: .destination),
    ]

    /// A pose in the robot's own frame, which starts at HOME.
    private static func local(_ x: Double, _ y: Double, heading: Double = 0) -> Pose {
        let home = Robot.home
        return Pose(home.position + Vec(x, y).rotated(by: home.heading), heading: home.heading + heading)
    }

    @Test func homeIsTheOrigin() {
        let ahead = Pose(Robot.home.position - Vec(0, 100), heading: 0)
        let points = [Robot.home, ahead, Self.local(0, 100)].map { RoutePacket.Point(Waypoint(pose: $0)) }
        #expect(
            points.map { [$0.xCm, $0.yCm, $0.headingRad] } == [[0, 0, 0], [10, 0, 1.5708], [0, 10, 0]])
        #expect(Robot.home.position.x == Robot.homeInset)
        #expect(Board.height - Robot.home.position.y == Robot.homeInset)
    }

    @Test func checksumMatchesCCITTFalse() {
        #expect(RoutePacket.crc16(Array("123456789".utf8)) == 0x29B1)
    }

    @Test func bytesMatchTheSketch() {
        let point = RoutePacket.Point(Waypoint(pose: Self.local(75, -10), kind: .destination))
        let expected: [UInt8] = [1, 0, 0, 0, 0xF0, 0x40, 0, 0, 0x80, 0xBF, 0, 0, 0, 0, 2]
        #expect(RoutePacket.uartBytes([point]) == expected)
        #expect(RoutePacket.uartBytes(RoutePacket(route).points).count == 2 + 13 * route.count)
    }

    @Test func negativeZeroIsSentAsZero() {
        let point = RoutePacket.Point(Waypoint(pose: Self.local(-0.001, 0, heading: -0.0)))
        #expect(RoutePacket.uartBytes([point]).dropFirst(2).allSatisfy { $0 == 0 })
    }

    @Test(arguments: [-1e-17, 2 * .pi - 1e-7, .pi, -.pi, 1.5 * .pi, 1e6, -1e6])
    func headingStaysWithinHalfATurn(heading: Double) {
        let sent = RoutePacket.Point(Waypoint(pose: Self.local(0, 0, heading: heading))).headingRad
        #expect(abs(sent) <= .pi)
        #expect(abs(wrapped(sent - heading)) < 1e-5)
    }

    @Test func checksumCoversWhatTheRobotParses() throws {
        struct Body: Decodable {
            struct Point: Decodable { let xCm, yCm, headingRad: Double, type: UInt8 }
            let points: [Point]
            let crc16: UInt16
        }
        let packet = RoutePacket(route)
        let body = try JSONDecoder().decode(Body.self, from: JSONEncoder().encode(packet))
        var bytes: [UInt8] = [3, 0]
        for point in body.points {
            for value in [point.xCm, point.yCm, point.headingRad] {
                let bits = Float(value).bitPattern
                bytes += (0..<4).map { UInt8(truncatingIfNeeded: bits >> (8 * $0)) }
            }
            bytes.append(point.type)
        }
        #expect(bytes == RoutePacket.uartBytes(packet.points))
        #expect(body.crc16 == RoutePacket.crc16(bytes))
        #expect(body.points.map(\.type) == [0, 1, 2])
        #expect(body.points[1].xCm == 31.012)
        #expect(body.points[1].headingRad == -1.0472)
        #expect(body.points[2].headingRad == 0.71681)
    }
}

struct RobotAddressTests {
    @Test(arguments: [
        (" esp32.local ", "http://esp32.local"), ("ESP32.local:8080", "http://esp32.local:8080"),
        ("192.168.01.42", "http://192.168.1.42"), ("http://10.0.0.7:80/", "http://10.0.0.7:80"),
        ("localhost:9000", "http://localhost:9000"),
    ])
    func accepts(text: String, url: String) throws {
        #expect(try RobotAddress(text).url.absoluteString == url)
    }

    @Test(arguments: [
        "", "192.168.1", "192.168.1.256", "1.2.3.4.5", "1.2.3.4.999", "12345", "esp 32.local", "-esp.local",
        "esp32.local:0", "esp32.local:65536", "esp32.local:", "esp32.local/waypoints", "example.com",
        "ftp://esp32.local", "user@esp32.local", "esp32..local", ".local",
    ])
    func rejects(text: String) {
        #expect(throws: RobotError.badAddress) { try RobotAddress(text) }
    }

    @Test func rejectsHTTPS() {
        #expect(throws: RobotError.httpOnly) { try RobotAddress("https://esp32.local") }
    }
}

struct RobotClientTests {
    private let route = [Waypoint(pose: Robot.home), Waypoint(pose: Robot.home)]

    @Test(arguments: [("", nil), (#","ack":true"#, true), (#","ack":false"#, false)] as [(String, Bool?)])
    func reportsWhatTheRobotConfirmed(ack: String, confirmed: Bool?) async throws {
        let robot = try await StubRobot { _ in .reply(200, #"{"forwarded":2\#(ack)}"#) }
        #expect(try await robot.client.send(route).confirmed == confirmed)
        #expect(robot.requests == ["POST /waypoints"])
    }

    @Test(arguments: [
        (StubRobot.Answer.reply(400, "Bad point.\n"), RobotError.rejected("Bad point.")),
        (.reply(404, "File Not Found"), .unsupported),
        (.reply(200, "<html>"), .maybeDelivered),
        (.reply(200, #"{"forwarded":1}"#), .maybeDelivered),
        (.reply(500, ""), .maybeDelivered),
        (.reply(302, "", header: "Location: /login"), .maybeDelivered),
        (.reply(307, "", header: "Location: /waypoints"), .maybeDelivered),
        (.reply(308, "", header: "Location: /waypoints"), .maybeDelivered),
        (.reply(401, "", header: "WWW-Authenticate: Basic realm=x"), .maybeDelivered),
        (.reply(401, "", header: "WWW-Authenticate: NTLM"), .maybeDelivered),
        (.drop, .maybeDelivered),
        (.hang, .maybeDelivered),
        (.trickle, .maybeDelivered),
    ])
    func sendsOnceAndExplainsFailures(answer: StubRobot.Answer, error: RobotError) async throws {
        let robot = try await StubRobot(timeout: answer.timeout) { _ in answer }
        await #expect(throws: error) { try await robot.client.send(route) }
        // A loaded machine can time out before the request arrives.
        #expect(answer.isEndless ? robot.requests.count <= 1 : robot.requests == ["POST /waypoints"])
    }

    @Test func cancelledSendMayHaveArrived() async throws {
        let robot = try await StubRobot { _ in .hang }
        let client = robot.client
        let send = Task { [route] in try await client.send(route) }
        try await waitUntil { !robot.requests.isEmpty }
        send.cancel()
        await #expect(throws: RobotError.maybeDelivered) { try await send.value }
    }

    @Test func refusesLongRoutesWithoutSending() async throws {
        let robot = try await StubRobot { _ in .hang }
        await #expect(throws: RobotError.routeTooLong(501)) {
            try await robot.client.send(Array(repeating: Waypoint(pose: Robot.home), count: 501))
        }
        #expect(robot.requests.isEmpty)
    }

    @Test func checkNeedsTheGreeting() async throws {
        let robot = try await StubRobot { _ in .reply(200, "hello from esp32!") }
        try await robot.client.check()
        let portal = try await StubRobot { _ in .reply(200, "<html>Sign in</html>") }
        await #expect(throws: RobotError.unexpectedReply) { try await portal.client.check() }
        let locked = try await StubRobot { _ in .reply(401, "", header: "WWW-Authenticate: Basic realm=x") }
        await #expect(throws: RobotError.unexpectedReply) { try await locked.client.check() }
    }

    @Test func closedPortIsUnreachable() async throws {
        let client = RobotClient(address: try RobotAddress("127.0.0.1:1"), sendTimeout: .seconds(120))
        await #expect(throws: RobotError.unreachable) { try await client.send(route) }
        await #expect(throws: RobotError.stopNotConfirmed) { try await client.stop() }
    }

    @Test func stopSucceedsWhenTheRobotSaysSo() async throws {
        let robot = try await StubRobot { _ in .reply(200, #"{"stopped":true}"#) }
        try await robot.client.stop()
        #expect(robot.requests == ["POST /stop"])
    }

    @Test(arguments: [
        StubRobot.Answer.reply(404, "File Not Found"), .reply(400, "busy"), .reply(200, ""),
        .reply(200, "{}"),
        .reply(200, #"{"stopped":false}"#), .reply(200, "<html>Sign in</html>"),
        .reply(302, "", header: "Location: /login"), .hang,
    ])
    func stopNeedsAClearYes(answer: StubRobot.Answer) async throws {
        let robot = try await StubRobot(timeout: answer.timeout) {
            $0 == 1 ? answer : .reply(200, #"{"stopped":true}"#)
        }
        await #expect(throws: RobotError.stopNotConfirmed) { try await robot.client.stop() }
        #expect(answer.isEndless ? robot.requests.count <= 1 : robot.requests == ["POST /stop"])
    }

    @Test func defaultTimeouts() throws {
        let client = RobotClient(address: try RobotAddress("esp32.local"))
        #expect(client.sendTimeout == .seconds(10))
        #expect(client.statusTimeout == .seconds(1))
        #expect(client.stopTimeout == .seconds(2))
        #expect(client.checkTimeout == .seconds(5))
    }

    /// A trickle would last 300 s and never trips the timeout of URLSession, so only the client's own
    /// timeout ends it.
    @Test func statusGivesUpAtItsTimeout() async throws {
        let robot = try await StubRobot(timeout: .milliseconds(100)) { _ in .trickle }
        let start = ContinuousClock.now
        await #expect(throws: RobotError.timedOut) { try await robot.client.status() }
        #expect(ContinuousClock.now - start >= .milliseconds(100))
    }

    @Test func statusNeedsAState() async throws {
        let robot = try await StubRobot { _ in .reply(200, #"{"error":"busy"}"#) }
        await #expect(throws: RobotError.unexpectedReply) { try await robot.client.status() }
    }

    @Test func statusToleratesUnknownMissingAndExtraFields() async throws {
        let robot = try await StubRobot { _ in .reply(200, #"{"state":"DANCE","placed":1,"battery":[7.4]}"#) }
        let status = try await robot.client.status()
        #expect(status == RobotStatus(state: "DANCE", point: nil, placed: 1, blocked: nil))
    }
}

/// On the test clock the monitor polls only when a test moves the clock. So the allowances of the app are
/// tested exactly, however busy the machine is.
@MainActor @Suite(.timeLimit(.minutes(5)))
struct RunMonitorTests {
    private let leftover = #"{"state":"COMPLETE","point":12,"placed":2,"blocked":[]}"#
    private let clock = TestClock()

    /// A monitor on the test clock that knows the leftover.
    private func monitor(_ robot: StubRobot) throws -> RunMonitor {
        let monitor = RunMonitor(robot.client)
        monitor.leftover = try JSONDecoder().decode(RobotStatus.self, from: Data(leftover.utf8))
        monitor.clock = clock
        return monitor
    }

    /// Moves the clock on and waits for the poll that follows.
    private func poll(_ robot: StubRobot, after duration: Duration) async throws {
        let polls = robot.requests.count
        clock.advance(by: duration)
        try await waitUntil { robot.requests.count > polls }
    }

    @Test func leftoverCompletionWaitsForTheNewRun() async throws {
        let reply = OSAllocatedUnfairLock(initialState: leftover)
        let robot = try await StubRobot { _ in .reply(200, reply.withLock { $0 }) }
        let monitor = try monitor(robot)
        let polling = Task { await monitor.run() }
        try await waitUntil { robot.requests.count == 1 }
        try await poll(robot, after: .seconds(1))
        #expect(monitor.link == .waiting)
        #expect(monitor.status == nil)
        #expect(monitor.lastUpdate == nil)
        reply.withLock { $0 = #"{"state":"NAVIGATE","point":1,"placed":0}"# }
        try await poll(robot, after: .seconds(1))
        try await waitUntil { monitor.link == .live }
        #expect(monitor.status?.state == "NAVIGATE")
        reply.withLock { $0 = leftover }
        try await poll(robot, after: .seconds(1))
        try await waitUntil { monitor.link == .finished }
        clock.advance(by: .seconds(1))
        await polling.value
        #expect(monitor.status?.placed == 2)
        #expect(robot.requests.count == 4)
    }

    /// Answering with the leftover is still an answer, however long it lasts.
    @Test func longLeftoverKeepsContact() async throws {
        let robot = try await StubRobot { [leftover] _ in .late(leftover) }
        let monitor = try monitor(robot)
        let polling = Task { await monitor.run() }
        defer { polling.cancel() }
        try await waitUntil { robot.requests.count == 1 }
        for _ in 0..<6 {
            try await poll(robot, after: .seconds(1))
            #expect(monitor.link == .waiting)
        }
    }

    @Test func leftoverAfterSilenceRegainsContact() async throws {
        let answers = OSAllocatedUnfairLock(initialState: false)
        let robot = try await StubRobot { [leftover] _ in
            answers.withLock { $0 } ? .reply(200, leftover) : .reply(500, "")
        }
        let monitor = try monitor(robot)
        let polling = Task { await monitor.run() }
        defer { polling.cancel() }
        try await waitUntil { robot.requests.count == 1 }
        try await poll(robot, after: .seconds(5))
        #expect(monitor.link == .lost)
        answers.withLock { $0 = true }
        try await poll(robot, after: .seconds(1))
        try await waitUntil { monitor.link == .waiting }
        #expect(monitor.status == nil)
    }

    @Test func fastRunStillFinishes() async throws {
        let robot = try await StubRobot { _ in .reply(200, #"{"state":"COMPLETE","point":9,"placed":1}"#) }
        let monitor = RunMonitor(robot.client)
        monitor.leftover = RobotStatus(state: "IDLE", point: 0, placed: 0, blocked: [])
        await monitor.run()
        #expect(monitor.link == .finished)
        #expect(monitor.status == RobotStatus(state: "COMPLETE", point: 9, placed: 1, blocked: nil))
        await monitor.run()
        #expect(robot.requests.count == 1)
    }

    @Test func stopsPollingWhenUnsupported() async throws {
        let robot = try await StubRobot { _ in .reply(404, "File Not Found") }
        let monitor = RunMonitor(robot.client)
        await monitor.run()
        #expect(monitor.link == .unsupported)
        #expect(monitor.lastUpdate == nil)
        #expect(robot.requests.count == 1)
    }

    /// One stray not found after a report does not end the polling.
    @Test func keepsPollingAfterAStrayNotFound() async throws {
        let robot = try await StubRobot { count in
            count == 2 ? .reply(404, "") : .reply(200, #"{"state":"PUSH","point":\#(count)}"#)
        }
        let monitor = RunMonitor(robot.client)
        let polling = Task { await monitor.run() }
        defer { polling.cancel() }
        try await waitUntil { robot.requests.count >= 3 }
        #expect(monitor.link != .unsupported)
    }

    /// The leftover shows that this robot reports progress, so a stray not found does not end the polling.
    @Test func keepsPollingAfterAStrayNotFoundOnTheLeftover() async throws {
        let robot = try await StubRobot { [leftover] count in
            switch count {
            case 1: .reply(200, leftover)
            case 2: .reply(404, "")
            default: .reply(200, #"{"state":"PUSH","point":1}"#)
            }
        }
        let monitor = try monitor(robot)
        let polling = Task { await monitor.run() }
        defer { polling.cancel() }
        try await waitUntil { robot.requests.count == 1 }
        try await poll(robot, after: .seconds(1))
        try await poll(robot, after: .seconds(1))
        try await waitUntil { monitor.link == .live }
    }

    /// The robot may be silent for 4 s before its first report.
    @Test func waitsForASlowStart() async throws {
        let robot = try await StubRobot { _ in .reply(500, "") }
        let monitor = RunMonitor(robot.client)
        monitor.clock = clock
        let polling = Task { await monitor.run() }
        defer { polling.cancel() }
        try await waitUntil { robot.requests.count == 1 }
        try await poll(robot, after: .seconds(4))
        #expect(monitor.link == .waiting)
        try await poll(robot, after: .milliseconds(250))
        #expect(monitor.link == .lost)
    }

    /// Once the robot has reported, it may be silent for only 1 s, also after a restart.
    @Test func losesAndRegainsContact() async throws {
        let answers = OSAllocatedUnfairLock(initialState: true)
        let robot = try await StubRobot { _ in
            answers.withLock { $0 } ? .reply(200, #"{"state":"PUSH","placed":2}"#) : .reply(500, "")
        }
        let monitor = RunMonitor(robot.client)
        monitor.clock = clock
        let polling = Task { await monitor.run() }
        try await waitUntil { monitor.link == .live }
        let lastUpdate = try #require(monitor.lastUpdate)
        answers.withLock { $0 = false }
        try await poll(robot, after: .seconds(1))
        #expect(monitor.link == .live)
        try await poll(robot, after: .milliseconds(250))
        #expect(monitor.link == .lost)
        #expect(monitor.lastUpdate == lastUpdate)
        #expect(monitor.status?.placed == 2)
        answers.withLock { $0 = true }
        try await poll(robot, after: .milliseconds(250))
        try await waitUntil { monitor.link == .live }
        #expect(try #require(monitor.lastUpdate) > lastUpdate)
        polling.cancel()
        await polling.value
        answers.withLock { $0 = false }
        clock.advance(by: .seconds(10))
        let polls = robot.requests.count
        let resumed = Task { await monitor.run() }
        defer { resumed.cancel() }
        try await waitUntil { robot.requests.count > polls }
        // The report from before the pause is not shown as live.
        #expect(monitor.link == .waiting)
        try await poll(robot, after: .seconds(1))
        #expect(monitor.link == .waiting)
        try await poll(robot, after: .milliseconds(250))
        #expect(monitor.link == .lost)
    }
}

@MainActor
struct AppSettingsTests {
    @Test func remembersTheAddress() throws {
        let defaults = try #require(UserDefaults(suiteName: "AppSettingsTests"))
        defer { defaults.removePersistentDomain(forName: "AppSettingsTests") }
        let settings = AppSettings(defaults: defaults)
        #expect(settings.robotAddress == "esp32.local")
        settings.robotAddress = "10.0.0.7"
        #expect(AppSettings(defaults: defaults).robotAddress == "10.0.0.7")
    }

    #if os(iOS)
        @Test func keepsTheKeyInTheKeychain() {
            let settings = AppSettings()
            let original = settings.segmentationKey
            for key in ["abc", "déf", "", original] {
                #expect(settings.saveSegmentationKey(key))
                #expect(AppSettings().segmentationKey == key)
            }
        }
    #endif
}

/// Waits for the condition and fails the test if it does not hold in time.
func waitUntil(
    within limit: Duration = .seconds(120), isolation: isolated (any Actor)? = #isolation,
    sourceLocation: SourceLocation = #_sourceLocation, _ condition: () -> Bool
) async throws {
    let deadline = ContinuousClock.now + limit
    while !condition(), ContinuousClock.now < deadline { try await Task.sleep(for: .milliseconds(5)) }
    try #require(condition(), "The condition did not hold within \(limit)", sourceLocation: sourceLocation)
}

/// A clock that stands still until a test moves it.
final class TestClock: Clock {
    private let start = ContinuousClock.now
    private let elapsed = OSAllocatedUnfairLock(initialState: Duration.zero)

    var now: ContinuousClock.Instant { start + elapsed.withLock { $0 } }
    var minimumResolution: Duration { .zero }

    func advance(by duration: Duration) { elapsed.withLock { $0 += duration } }

    func sleep(until deadline: ContinuousClock.Instant, tolerance: Duration?) async throws {
        while now < deadline { try await Task.sleep(for: .milliseconds(5)) }
    }
}

final class StubRobot: Sendable {
    enum Answer {
        case reply(Int, String, header: String = "Server: stub")
        /// Answers 200 with the body after 0.3 s.
        case late(String)
        /// Answers 200 with the body once the test opens the gate.
        case gated(OSAllocatedUnfairLock<Bool>, String)
        case drop, hang, trickle

        /// Only these answers end with the client's timeout, so a short one keeps the test quick.
        var isEndless: Bool {
            switch self {
            case .hang, .trickle: true
            case .reply, .late, .gated, .drop: false
            }
        }

        var timeout: Duration { isEndless ? .seconds(1) : .seconds(120) }
    }

    let client: RobotClient
    private let listener: NWListener
    private let log: OSAllocatedUnfairLock<[String]>

    var requests: [String] { log.withLock { $0 } }

    /// The closure receives the number of requests so far. The timeout is long unless a test is about it,
    /// because a busy machine can stall a request for many seconds.
    init(timeout: Duration = .seconds(120), answer: @escaping @Sendable (Int) -> Answer) async throws {
        let log = OSAllocatedUnfairLock(initialState: [String]())
        // A listener on every address can share its port with a server on 127.0.0.1, which then answers.
        let parameters = NWParameters.tcp
        parameters.requiredLocalEndpoint = .hostPort(host: "127.0.0.1", port: .any)
        let listener = try NWListener(using: parameters)
        listener.newConnectionHandler = { connection in
            connection.start(queue: .global())
            Self.serve(connection, Data()) { request in
                answer(
                    log.withLock {
                        $0.append(request)
                        return $0.count
                    })
            }
        }
        await withCheckedContinuation { ready in
            listener.stateUpdateHandler = { if case .ready = $0 { ready.resume() } }
            listener.start(queue: .global())
        }
        self.log = log
        self.listener = listener
        let address = try RobotAddress("127.0.0.1:\(listener.port!)")
        client = RobotClient(
            address: address, sendTimeout: timeout, statusTimeout: timeout, stopTimeout: timeout,
            checkTimeout: timeout)
    }

    deinit { listener.cancel() }

    private static func serve(
        _ connection: NWConnection, _ received: Data, answer: @escaping @Sendable (String) -> Answer
    ) {
        connection.receive(minimumIncompleteLength: 1, maximumLength: 65536) { data, _, isComplete, _ in
            let request = received + (data ?? Data())
            let text = String(decoding: request, as: UTF8.self)
            let length = text.firstMatch(of: /Content-Length: (\d+)/).flatMap { Int($0.1) } ?? 0
            let body = text.firstRange(of: "\r\n\r\n").map { text[$0.upperBound...] }
            guard let body, body.utf8.count >= length else {
                return isComplete ? connection.cancel() : serve(connection, request, answer: answer)
            }
            switch answer(text.split(separator: " ").prefix(2).joined(separator: " ")) {
            case .drop:
                connection.cancel()
            case .hang:
                connection.receive(minimumIncompleteLength: 1, maximumLength: 1) { _, _, _, _ in
                    connection.cancel()
                }
            case .trickle:
                trickle(Data("HTTP/1.1 200 Stub\r\nContent-Length: 1000\r\n\r\n".utf8), on: connection)
            case .late(let body):
                DispatchQueue.global().asyncAfter(deadline: .now() + 0.3) {
                    reply(200, body, header: "Server: stub", on: connection)
                }
            case .gated(let gate, let body):
                whenOpen(gate) { reply(200, body, header: "Server: stub", on: connection) }
            case .reply(let status, let body, let header):
                reply(status, body, header: header, on: connection)
            }
        }
    }

    private static func reply(_ status: Int, _ body: String, header: String, on connection: NWConnection) {
        let head = """
            HTTP/1.1 \(status) Stub\r
            Connection: close\r
            Content-Length: \(body.utf8.count)\r
            \(header)\r
            \r

            """
        connection.send(
            content: Data((head + body).utf8), completion: .contentProcessed { _ in connection.cancel() })
    }

    private static func whenOpen(
        _ gate: OSAllocatedUnfairLock<Bool>, _ action: @escaping @Sendable () -> Void
    ) {
        guard gate.withLock({ $0 }) else {
            return DispatchQueue.global().asyncAfter(deadline: .now() + 0.01) { whenOpen(gate, action) }
        }
        action()
    }

    private static func trickle(_ data: Data, on connection: NWConnection) {
        connection.send(
            content: data,
            completion: .contentProcessed { error in
                guard error == nil else { return connection.cancel() }
                DispatchQueue.global().asyncAfter(deadline: .now() + 0.3) {
                    trickle(Data(" ".utf8), on: connection)
                }
            })
    }
}

import CoreGraphics
import Foundation
import Observation

@MainActor @Observable
final class Session {
    enum Step: Hashable {
        case corners, arrange, review, run
    }

    var path: [Step] = []
    /// What the robot last reported while it drove. Only the robot itself can clear it.
    var driving: String?
    var corners = Quad.initial
    var selection: Int?
    private(set) var photo: CGImage?
    /// The corners the markers gave, nil when they were not found.
    private(set) var detected: Quad?
    private(set) var board: CGImage?
    private(set) var pieces: [[Vec]: Piece] = [:]
    private(set) var objects: [DeskObject] = []
    private(set) var notice: String?
    private(set) var plan: RoutePlan?
    private(set) var run: Run?
    private var flattened: Quad?
    private var undoStack: [[DeskObject]] = []
    private var redoStack: [[DeskObject]] = []

    var canUndo: Bool { !undoStack.isEmpty }
    var canRedo: Bool { !redoStack.isEmpty }
    var canAdd: Bool { objects.count < Board.maxObjects }
    var selected: DeskObject? { objects.first { $0.id == selection } }

    /// Why the layout cannot be planned yet.
    var blocker: String? {
        guard !objects.isEmpty else { return "Tap the board to add an object." }
        return objects.compactMap { Self.problem(with: $0, among: objects) }.first
            ?? (objects.contains(where: \.isMoved) ? nil : "Drag at least one object to a new place.")
    }

    static func problem(with object: DeskObject, among objects: [DeskObject]) -> String? {
        guard object.isMoved else { return nil }
        let outline = object.placedOutline
        let size = Vec(Board.width, Board.height)
        guard outline.allSatisfy({ $0.min() >= 0 && (size - $0).min() >= 0 }) else {
            return "\(object.name) is off the board."
        }
        return objects.first { $0.id != object.id && Polygon.overlap($0.placedOutline, outline) }
            .map { "\(object.name) overlaps \($0.name.lowercased())." }
    }

    func open(_ data: Data) async throws {
        let (photo, found) = try await Self.prepare(data)
        try Task.checkCancellation()
        self.photo = photo
        corners = found ?? .initial
        detected = found
        flattened = nil
        path = [.corners]
    }

    /// Keeps the layout when the corners did not change since the last time.
    func flatten(key: String) async throws {
        guard let photo else { return }
        if flattened != corners {
            let corners = corners
            let board = try await Self.rectify(photo, corners)
            let detection = try await Self.detect(in: board, photo: photo, corners: corners, key: key)
            try Task.checkCancellation()
            self.board = board
            flattened = corners
            undoStack = []
            redoStack = []
            // Undo cannot reach the old layout any more, so its pictures go too.
            pieces = [:]
            show(detection)
        }
        path.append(.arrange)
    }

    func detectAgain(key: String) async throws {
        guard let board, let photo, let flattened else { return }
        let detection = try await Self.detect(in: board, photo: photo, corners: flattened, key: key)
        try Task.checkCancellation()
        remember()
        show(detection)
    }

    /// Returns false when the board is full.
    func add(at point: Vec) -> Bool {
        guard let board, canAdd, let id = (0...).first(where: { id in !objects.contains { $0.id == id } })
        else { return false }
        let half = Vec(repeating: Board.blockSide / 2)
        let center = point.clamped(lowerBound: half, upperBound: Vec(Board.width, Board.height) - half)
        let outline = Polygon.rectangle(center: center, halfLength: half.x, halfWidth: half.y)
        pieces[outline] = Piece(outline, in: board)
        remember()
        objects.append(DeskObject(id: id, outline: outline))
        selection = id
        return true
    }

    func remove(_ id: Int) {
        remember()
        objects.removeAll { $0.id == id }
        selection = nil
    }

    func move(_ id: Int, to offset: Vec) {
        guard let index = objects.firstIndex(where: { $0.id == id }), objects[index].offset != offset
        else { return }
        remember()
        objects[index].offset = offset
    }

    func resetTargets() {
        remember()
        for index in objects.indices { objects[index].offset = .zero }
    }

    func undo() { swapHistory(from: &undoStack, to: &redoStack) }

    func redo() { swapHistory(from: &redoStack, to: &undoStack) }

    func makePlan() async {
        guard plan == nil else { return }
        let plan = await RoutePlanner().plan(objects)
        if !Task.isCancelled { self.plan = plan }
    }

    func start(with client: RobotClient) {
        // A second tap while the confirmation closes must not send the route again.
        guard let plan, path.last != .run else { return }
        let run = Run(plan, objects: objects, client: client)
        run.begin()
        self.run = run
        path.append(.run)
    }

    private func remember() {
        undoStack.append(objects)
        redoStack = []
        plan = nil
    }

    private func swapHistory(from source: inout [[DeskObject]], to other: inout [[DeskObject]]) {
        guard let last = source.popLast() else { return }
        other.append(objects)
        objects = last
        plan = nil
        if selected == nil { selection = nil }
    }

    private func show(_ detection: Detection) {
        objects = detection.outlines.enumerated().map { DeskObject(id: $0, outline: $1) }
        pieces.merge(detection.pieces) { $1 }
        notice = detection.notice
        selection = nil
        plan = nil
    }

    private struct Detection {
        let outlines: [[Vec]]
        let pieces: [[Vec]: Piece]
        let notice: String?
    }

    @concurrent
    private static func prepare(_ data: Data) async throws -> (CGImage, Quad?) {
        let photo = try BoardRectifier.normalized(data)
        return (photo, MarkerDetector.corners(in: PixelBuffer(photo, maxSide: 800)))
    }

    @concurrent
    private static func rectify(_ photo: CGImage, _ corners: Quad) async throws -> CGImage {
        try BoardRectifier.rectify(photo, corners: corners, pixelsPerMM: Piece.pixelsPerMM)
    }

    @concurrent
    private static func detect(
        in board: CGImage, photo: CGImage, corners: Quad, key: String
    ) async throws -> Detection {
        var notice: String?
        var outlines: [[Vec]]?
        if !key.isEmpty {
            do {
                outlines = try await SegmentationService().outlines(in: board, key: key)
            } catch {
                try Task.checkCancellation()
                notice = "\(error.localizedDescription) The objects were found on this device instead."
            }
        }
        let pixels = PixelBuffer(board, maxSide: Int(Board.width))
        let found = outlines ?? ObjectSegmenter.outlines(in: pixels)
        let size = CGSize(width: photo.width, height: photo.height)
        let viewpoint = Viewpoint(corners: corners, photoSize: size)
        let bases = found.map { viewpoint?.footprint(of: $0, in: pixels) ?? $0 }
        // The robot pushes the base, while the picture shows the whole object.
        let pieces = zip(bases, found).map { ($0, Piece($1, in: board)) }
        return Detection(
            outlines: bases, pieces: Dictionary(pieces) { $1 },
            notice: notice ?? (bases.isEmpty ? "No objects were found. Tap the board to add them." : nil))
    }
}

/// One route on its way to the robot and what the robot reported about it.
@MainActor @Observable
final class Run {
    enum Handoff: Equatable {
        case sending
        case sent(confirmed: Bool)
        case unsure(String)
        /// The robot was still driving, so the route was not sent.
        case busy(RobotStatus)
        case refused(String)
    }

    enum Stop: Equatable {
        case idle, sending, confirmed
        case failed(String)

        static let didNotHold = failed(
            "The robot still reports driving after it confirmed STOP. Press STOP on the robot.")
    }

    enum Progress {
        case waiting, parked, next, pushing, placed, blocked, unknown
    }

    let plan: RoutePlan
    let objects: [DeskObject]
    let monitor: RunMonitor
    let started = Date.now
    private(set) var delivery = Handoff.sending
    private(set) var sending: Task<Void, Never>?
    /// What the robot answered to the last STOP.
    private var stopReply = Stop.idle
    private var stoppedAt: Date?
    /// Why a route that has not gone out yet must stay unsent.
    private var hold: String?
    private var endedAt: Date?
    private let client: RobotClient

    init(_ plan: RoutePlan, objects: [DeskObject], client: RobotClient) {
        self.plan = plan
        self.objects = objects
        self.client = client
        monitor = RunMonitor(client)
    }

    var routed: [RoutePlan.Leg] { plan.legs.filter { $0.outcome == .routed } }

    /// A report after a confirmed STOP that says the robot drives means the STOP did not hold.
    var stop: Stop {
        guard stopReply == .confirmed, let stoppedAt, let lastUpdate = monitor.lastUpdate,
            lastUpdate > stoppedAt, monitor.status?.isRunning == true
        else { return stopReply }
        return .didNotHold
    }

    /// True while the robot may be moving. A STOP that was not confirmed leaves that open, even when the
    /// route was not sent.
    var isActive: Bool {
        switch delivery {
        case .refused: stop != .idle && stop != .confirmed
        case .busy(let status): (monitor.status ?? status).isRunning && stop != .confirmed
        case .sending, .sent, .unsure: monitor.link != .finished && stop != .confirmed
        }
    }

    var mayHaveArrived: Bool {
        switch delivery {
        case .sent, .unsure: true
        case .sending, .busy, .refused: false
        }
    }

    /// A busy robot is watched too, so the screen can tell when it is free.
    var isWatched: Bool {
        if case .busy = delivery { return true }
        return mayHaveArrived
    }

    /// What the robot reported about this route. A busy robot reports on an earlier one.
    var report: RobotStatus? { mayHaveArrived ? monitor.status : nil }

    var ended: Date? {
        if monitor.link == .finished { return monitor.lastUpdate }
        return stop == .confirmed ? stoppedAt : endedAt
    }

    var robot: Pose? {
        guard let point = report?.point, plan.waypoints.indices.contains(point) else { return nil }
        return plan.waypoints[point].pose
    }

    func begin() {
        sending = Task { await send() }
    }

    func requestStop() async {
        guard stopReply != .sending else { return }
        hold = hold ?? "STOP was pressed before the route was sent."
        stopReply = .sending
        let isEarly = delivery == .sending
        let result = await askToStop()
        if !isEarly || result != .confirmed { stopReply = result }
        guard isEarly else { return }
        await sending?.value
        // A STOP that overtook the route did not stop it.
        if mayHaveArrived {
            stopReply = .sending
            stopReply = await askToStop()
        } else {
            stopReply = result
        }
    }

    /// A route already on its way stays sent, but one still waiting for the busy check never goes.
    func leave() {
        hold = hold ?? "The run was left before the route was sent."
    }

    /// Where the map draws each object. Only what the robot reported moves an object. A parked object waits
    /// at its spot once the robot reported a point past the parking push.
    func poses(on timeline: RouteTimeline) -> [Int: Pose] {
        let point = report?.point ?? 0
        let now = timeline.time(at: point)
        return Dictionary(
            uniqueKeysWithValues: objects.map { object in
                let park = plan.parks.first { $0.id == object.id && $0.capture < point }
                let time: Double? =
                    switch routed.first(where: { $0.id == object.id }).map(progress) {
                    case .placed: timeline.duration
                    case .pushing: now
                    default: park.map { min(now, timeline.time(at: $0.release)) }
                    }
                let pose = time.flatMap { timeline.poses(of: objects, at: $0)[object.id] }
                return (object.id, pose ?? Pose(object.center, heading: 0))
            })
    }

    /// The placed count says which objects are done, because they are driven in route order.
    func progress(of leg: RoutePlan.Leg) -> Progress {
        guard let status = report, let point = status.point, let placed = status.placed,
            let index = routed.firstIndex(where: { $0.id == leg.id })
        else { return .unknown }
        let blocked = status.blocked ?? []
        if blocked.contains(index) { return .blocked }
        if index - blocked.count(where: { $0 < index }) < placed { return .placed }
        // A parking push holds only path points, so the reported point alone tells it apart. It comes first
        // in the leg that holds it, and that leg waits until it ends.
        let holder = routed.first { $0.range.contains(point + 1) }?.range ?? 0..<0
        if let park = plan.parks.first(where: { holder.contains($0.capture) && point < $0.release }) {
            if park.id == leg.id { return point < park.capture ? .next : .pushing }
            if leg.range.contains(point + 1) { return .waiting }
        }
        let isParked = plan.parks.contains { $0.id == leg.id && $0.release <= point }
        guard leg.range.contains(point + 1) else { return isParked ? .parked : .waiting }
        return plan.waypoints[leg.range.lowerBound...point + 1].dropLast().contains { $0.kind == .object }
            ? .pushing : .next
    }

    private func send() async {
        do {
            let status = try await client.status()
            if status.isRunning {
                delivery = .busy(status)
                return
            }
            monitor.leftover = status
        } catch RobotError.unsupported {
            // This robot does not report progress, so it cannot say whether it is busy.
        } catch {
            return refuse("The route was not sent. \(error.localizedDescription)")
        }
        if let hold { return refuse(hold) }
        do {
            let reply = try await client.send(plan.waypoints)
            if reply.confirmed == false {
                refuse("The robot refused the route because its checksum did not match.")
            } else {
                delivery = .sent(confirmed: reply.confirmed == true)
            }
        } catch RobotError.maybeDelivered {
            delivery = .unsure(RobotError.maybeDelivered.localizedDescription)
        } catch {
            refuse(error.localizedDescription)
        }
    }

    private func refuse(_ reason: String) {
        delivery = .refused(reason)
        endedAt = .now
    }

    private func askToStop() async -> Stop {
        let result = await client.askToStop()
        if result == .confirmed { stoppedAt = .now }
        return result
    }
}

extension RobotClient {
    func askToStop() async -> Run.Stop {
        do {
            try await stop()
            return .confirmed
        } catch {
            return .failed(error.localizedDescription)
        }
    }
}

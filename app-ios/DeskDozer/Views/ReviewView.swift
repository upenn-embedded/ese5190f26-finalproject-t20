import SwiftUI

struct ReviewView: View {
    @Environment(Session.self) private var session

    var body: some View {
        Group {
            if let plan = session.plan {
                PlanReview(plan: plan, objects: session.objects)
            } else {
                Workbench {
                    LayoutBoard(image: session.board, pieces: session.pieces, objects: session.objects)
                } panel: {
                    VStack(spacing: 20) {
                        ProgressView("Planning the route").controlSize(.large)
                        Button("Cancel", role: .cancel) { session.path.removeLast() }
                            .buttonStyle(.bordered)
                            .controlSize(.large)
                    }
                    .frame(maxWidth: .infinity, maxHeight: .infinity)
                }
            }
        }
        .navigationTitle("Review")
        .navigationBarTitleDisplayMode(.inline)
        .task { await session.makePlan() }
    }
}

private struct PlanReview: View {
    private static let timeLimit = 480.0

    @Environment(Session.self) private var session
    @Environment(AppSettings.self) private var settings
    let plan: RoutePlan
    let objects: [DeskObject]
    let timeline: RouteTimeline
    @State private var isOnHome = false
    @State private var isUnchanged = false
    @State private var asksToStart = false
    @State private var showsSettings = false
    @State private var failure: String?

    init(plan: RoutePlan, objects: [DeskObject]) {
        self.plan = plan
        self.objects = objects
        timeline = RouteTimeline(plan)
    }

    var body: some View {
        Workbench {
            RoutePreview(timeline: timeline, objects: objects)
        } panel: {
            List {
                Section("Objects") {
                    ForEach(plan.legs) { leg in
                        if let object = objects.first(where: { $0.id == leg.id }) { row(object, leg) }
                    }
                }
                if !timeline.pushes.isEmpty { summary }
            }
            .listRowBackground(Color(.card))
            .paperList()
        }
        .toolbar {
            Button("Settings", systemImage: "gearshape") { showsSettings = true }
        }
        .bottomBar {
            if timeline.pushes.isEmpty {
                Text("No object can be moved. Change the layout and plan again.")
                    .foregroundStyle(Color(.inkSoft))
            }
            Button {
                // A refused run may have left the robot somewhere else.
                isOnHome = false
                isUnchanged = false
                asksToStart = true
            } label: {
                ActionLabel(title: "Start", symbol: "play.fill")
            }
            .primaryAction()
            .disabled(timeline.pushes.isEmpty)
        }
        .sheet(isPresented: $asksToStart) { confirmation }
        .sheet(isPresented: $showsSettings) { SettingsView() }
    }

    /// The checks sit next to the button they unlock.
    private var confirmation: some View {
        NavigationStack {
            Form {
                Section {
                    Text(warning)
                }
                // Short labels keep each switch next to its words at every text size.
                Section {
                    Toggle(
                        "The robot is on HOME and faces the \(Robot.homeDirection) of the mat",
                        isOn: $isOnHome)
                    Toggle("Nothing on the mat moved since the photo", isOn: $isUnchanged)
                } header: {
                    Text("Before you start")
                } footer: {
                    Text(Robot.homePlacement)
                }
                .tint(Color(.accent))
            }
            .listRowBackground(Color(.card))
            .paperList()
            .navigationTitle("The robot will move")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .cancellationAction) { Button("Cancel") { asksToStart = false } }
            }
            .bottomBar {
                if !(isOnHome && isUnchanged) {
                    Text("Check both items to start.").foregroundStyle(Color(.inkSoft))
                }
                Button {
                    do {
                        try session.start(with: RobotClient(address: RobotAddress(settings.robotAddress)))
                        asksToStart = false
                    } catch {
                        failure = error.localizedDescription
                    }
                } label: {
                    ActionLabel(title: "Start Robot", symbol: "play.fill")
                }
                .primaryAction()
                .disabled(!(isOnHome && isUnchanged))
            }
            .failureAlert("The robot address is not valid", message: $failure)
        }
    }

    private var warning: String {
        let routed = plan.legs.filter { $0.outcome == .routed }
        let skipped = plan.legs.filter { $0.outcome != .routed }
        let parked = routed.filter(isParked)
        return [
            "It will push \(routed.count == 1 ? "object" : "objects") \(routed.numbers).",
            parked.isEmpty
                ? nil
                : "It first moves \(parked.count == 1 ? "object" : "objects") \(parked.numbers) aside. "
                    + "Later it pushes \(parked.count == 1 ? "it to its target" : "them to their targets").",
            skipped.isEmpty
                ? nil : "It will skip \(skipped.count == 1 ? "object" : "objects") \(skipped.numbers).",
            plan.returnsHome ? nil : "It will not return to HOME.",
            "Keep hands off the mat and be ready to press STOP on the robot.",
        ].compactMap { $0 }.joined(separator: " ")
    }

    private func isParked(_ leg: RoutePlan.Leg) -> Bool { plan.parks.contains { $0.id == leg.id } }

    private var summary: some View {
        Section {
            LabeledContent(
                "Distance",
                value: (timeline.distance / 1000).formatted(.number.precision(.fractionLength(1))) + " m")
            LabeledContent("Estimated time", value: timeline.duration.minutesAndSeconds)
            if timeline.duration > Self.timeLimit {
                Label("This is longer than 8 minutes.", systemImage: "clock.badge.exclamationmark")
                    .foregroundStyle(Color(.danger))
            }
            if !plan.returnsHome {
                Label("There is no way back to HOME.", systemImage: "house.slash")
                    .foregroundStyle(Color(.danger))
            }
        }
        .monospacedDigit()
    }

    private func row(_ object: DeskObject, _ leg: RoutePlan.Leg) -> some View {
        let (text, symbol, color) =
            switch leg.outcome {
            case .routed where isParked(leg):
                ("Ready, moved aside first", "checkmark.circle.fill", Color(.good))
            case .routed: ("Ready", "checkmark.circle.fill", Color(.good))
            case .noPath: ("No path", "nosign", Color(.danger))
            case .timedOut: ("Timed out", "clock.badge.xmark", Color(.danger))
            }
        return ObjectRow(object: object) { Label(text, systemImage: symbol).foregroundStyle(color) }
    }
}

private struct RoutePreview: View {
    /// Seconds for the whole route on screen.
    private static let playTime = 16.0

    @Environment(\.accessibilityReduceMotion) private var reduceMotion
    let timeline: RouteTimeline
    let objects: [DeskObject]
    @State private var time = 0.0
    @State private var isPlaying = false

    var body: some View {
        VStack(spacing: 0) {
            TimelineView(.animation(paused: !isPlaying)) { frame in
                RouteBoard(
                    timeline: timeline, objects: objects, poses: timeline.poses(of: objects, at: time),
                    robot: timeline.pose(at: time)
                )
                .onChange(of: frame.date) { old, new in advance(by: new.timeIntervalSince(old)) }
            }
            .accessibilityValue(objects.filter(\.isMoved).map(\.name).formatted(.list(type: .and)))
            if timeline.duration > 0 { controls }
        }
        .onAppear { isPlaying = !reduceMotion && timeline.duration > 0 }
    }

    private var controls: some View {
        VStack(spacing: 4) {
            HStack(spacing: 12) {
                Button {
                    if time >= timeline.duration { time = 0 }
                    isPlaying.toggle()
                } label: {
                    Label(isPlaying ? "Pause" : "Play", systemImage: isPlaying ? "pause.fill" : "play.fill")
                        .labelStyle(.iconOnly)
                        .frame(width: 44, height: 44)
                        .contentShape(.rect)
                }
                Slider(value: $time, in: 0...timeline.duration) { _ in isPlaying = false }
                    .accessibilityLabel("Route preview")
                    .accessibilityValue(time.minutesAndSeconds)
            }
            ViewThatFits(in: .horizontal) {
                HStack(spacing: 20) { legend }
                VStack(alignment: .leading) { legend }
            }
        }
        .padding(.horizontal)
        .padding(.vertical, 8)
    }

    @ViewBuilder private var legend: some View {
        ForEach(["Drive", "Push"], id: \.self) { name in
            Label {
                Text(name)
            } icon: {
                Path(line: [Vec(0, 2), Vec(28, 2)])
                    .stroke(
                        Color(.ink),
                        style: name == "Drive"
                            ? StrokeStyle(lineWidth: 2, dash: [4, 4]) : StrokeStyle(lineWidth: 4)
                    )
                    .frame(width: 28, height: 4)
            }
            .font(.footnote)
        }
        if objects.contains(where: { !timeline.spots(of: $0).isEmpty }) {
            Label {
                Text("Moved aside")
            } icon: {
                Image(systemName: "p.circle.fill")
                    .foregroundStyle(Color(.ink))
                    .frame(width: 28)
            }
            .font(.footnote)
        }
    }

    private func advance(by seconds: Double) {
        guard isPlaying else { return }
        time = min(time + min(seconds, 0.1) * max(timeline.duration / Self.playTime, 1), timeline.duration)
        if time == timeline.duration { isPlaying = false }
    }
}

struct RouteBoard: View {
    @Environment(Session.self) private var session
    let timeline: RouteTimeline
    let objects: [DeskObject]
    let poses: [Int: Pose]
    let robot: Pose?
    var blocked: Set<Int> = []

    var body: some View {
        BoardView(image: session.board, pieces: session.pieces, objects: objects, poses: poses) {
            BoardCanvas { pen in
                pen.home(opacity: 0.3, showsDistances: true) {
                    for object in objects where object.isMoved {
                        pen.stroke(Path(outline: object.placedOutline), object.color, width: 1, dash: [3, 3])
                    }
                    pen.route(timeline, objects: objects)
                    if let robot { pen.robot(at: robot, opacity: 0.85) }
                }
                for object in objects {
                    pen.badge(
                        object, at: poses[object.id]?.position ?? object.center,
                        isInvalid: blocked.contains(object.id))
                }
            }
        }
    }
}

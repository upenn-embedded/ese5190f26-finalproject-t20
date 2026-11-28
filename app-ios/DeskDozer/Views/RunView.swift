import SwiftUI

struct RunView: View {
    @Environment(Session.self) private var session
    @Environment(\.scenePhase) private var scenePhase
    @Environment(\.dynamicTypeSize) private var typeSize
    @Environment(\.horizontalSizeClass) private var sizeClass
    @State private var asksToLeave = false
    /// Where the user asked to go while the robot may be moving.
    @State private var exit: [Session.Step] = []
    /// About two object rows, which the board gives up room for.
    @ScaledMetric private var rowsHeight = 150
    let run: Run

    private var monitor: RunMonitor { run.monitor }
    private var isLost: Bool { monitor.link == .lost }
    private var blocked: [RoutePlan.Leg] { run.routed.filter { run.progress(of: $0) == .blocked } }
    private var isUnsent: Bool { !run.mayHaveArrived && run.delivery != .sending }

    var body: some View {
        // Measured without the bar, so the layout stays the same while the bar grows.
        GeometryReader { proxy in
            TimelineView(.periodic(from: run.started, by: 1)) { _ in
                Group {
                    // With large text or on a small phone the facts fill most of the room above the bar,
                    // so the map scrolls below them at full width.
                    if sizeClass == .compact, typeSize.isAccessibilitySize || proxy.size.height < 700 {
                        details {
                            Section { facts }
                            Section { map }
                        }
                    } else {
                        // The board yields to the facts and two object rows, so they always show in full.
                        Workbench {
                            map
                        } panel: {
                            VStack(spacing: 0) {
                                facts
                                    .padding()
                                    .background(Color(.card), in: .rect(cornerRadius: 10))
                                    .fixedSize(horizontal: false, vertical: true)
                                    .padding([.horizontal, .top])
                                details {}.frame(minHeight: rowsHeight)
                            }
                        }
                    }
                }
                .bottomBar { controls }
            }
        }
        .navigationTitle("Run")
        .navigationBarTitleDisplayMode(.inline)
        .navigationBarBackButtonHidden()
        .toolbar {
            ToolbarItem(placement: .cancellationAction) {
                Button("Leave", systemImage: "xmark") { leave(to: []) }
                    .confirmationDialog(
                        "Leave this run?", isPresented: $asksToLeave, titleVisibility: .visible
                    ) {
                        Button("Leave Without Stopping", role: .destructive) { go(to: exit) }
                        Button("Stay", role: .cancel) {}
                    } message: {
                        Text("Leaving does not stop the robot.")
                    }
            }
        }
        .task(id: [run.isWatched, scenePhase != .background]) {
            if run.isWatched, scenePhase != .background { await monitor.run() }
        }
        .onChange(of: run.isActive, initial: true) {
            UIApplication.shared.isIdleTimerDisabled = $1
            if !$1 { asksToLeave = false }
        }
        .onDisappear { UIApplication.shared.isIdleTimerDisabled = false }
        .onChange(of: monitor.status) { old, new in
            guard let new, new.state != old?.state || new.placed != old?.placed else { return }
            announce(run.mayHaveArrived ? "\(state). \(placedText) placed." : state)
        }
        .onChange(of: monitor.link) { if $1 == .lost { announce("Contact with the robot is lost.") } }
        .sensoryFeedback(trigger: monitor.link) { _, link in
            switch link {
            case .finished where run.mayHaveArrived: blocked.isEmpty ? .success : .warning
            case .lost: .warning
            default: nil
            }
        }
        .sensoryFeedback(.impact, trigger: run.report?.placed)
        .sensoryFeedback(.warning, trigger: run.report?.blocked)
        .sensoryFeedback(trigger: run.stop) { _, stop in
            switch stop {
            case .failed: .error
            case .confirmed: .success
            default: nil
            }
        }
    }

    /// A route that was not sent is not drawn, so the map never shows it as planned to happen.
    private var map: some View {
        let timeline = RouteTimeline(isUnsent ? RoutePlan() : run.plan)
        return RouteBoard(
            timeline: timeline, objects: run.objects, poses: run.poses(on: timeline), robot: run.robot,
            blocked: Set(blocked.map(\.id))
        )
        .compositingGroup()
        .opacity(isLost ? 0.5 : 1)
        .accessibilityLabel("Map")
        .accessibilityValue(
            run.robot.map { "Robot last reported at \($0.position.tabletop)" } ?? "No robot position")
    }

    /// Smaller than the bar on a phone, so the facts fit above it. The cap needs a font set here,
    /// because a list row otherwise takes the full text size.
    private var facts: some View {
        VStack(alignment: .leading, spacing: 12) {
            Label(connection.text, systemImage: connection.symbol)
                .font(.headline)
                .foregroundStyle(connection.color)
            Text(explanation)
                .foregroundStyle(Color(.inkSoft))
            LabeledContent("Robot state", value: state)
                .opacity(isLost ? 0.5 : 1)
        }
        .font(.body)
        .frame(maxWidth: .infinity, alignment: .leading)
        .dynamicTypeSize(...(sizeClass == .compact ? .xxxLarge : .accessibility1))
        .accessibilityElement(children: .contain)
        .accessibilityIdentifier("Facts")
    }

    private func details(@ViewBuilder top: () -> some View) -> some View {
        List {
            top()
            Section("Objects") {
                ForEach(run.plan.legs) { leg in
                    if let object = run.objects.first(where: { $0.id == leg.id }) {
                        ObjectRow(object: object) { progress(of: leg) }
                            .opacity(isLost ? 0.5 : 1)
                    }
                }
            }
        }
        .listRowBackground(Color(.card))
        .paperList()
    }

    private func progress(of leg: RoutePlan.Leg) -> some View {
        let isStopped = run.stop == .confirmed
        let (text, symbol, color) =
            switch run.progress(of: leg) {
            case _ where leg.outcome != .routed: ("Skipped", "nosign", Color(.inkSoft))
            case _ where isUnsent: ("Not sent", "minus.circle", Color(.inkSoft))
            case .next where isStopped, .pushing where isStopped: ("Stopped", "octagon", Color(.ink))
            case .waiting where isStopped: ("Not started", "minus.circle", Color(.inkSoft))
            case .waiting: ("Waiting", "circle", Color(.inkSoft))
            case .parked: ("Parked", "parkingsign.circle", Color(.inkSoft))
            case .next: ("Next", "arrow.right.circle", Color(.accent))
            case .pushing: ("Pushing", "arrow.right.circle.fill", Color(.accent))
            case .placed: ("Placed", "checkmark.circle.fill", Color(.good))
            case .blocked: ("Blocked", "exclamationmark.octagon.fill", Color(.danger))
            case .unknown: ("Not reported", "questionmark.circle", Color(.inkSoft))
            }
        return Label(text, systemImage: symbol).foregroundStyle(color)
    }

    /// The numbers that matter stay next to STOP, whatever the screen size.
    @ViewBuilder private var controls: some View {
        switch run.delivery {
        case .busy, .refused:
            if run.isActive { StopControl(stop: run.stop) { await run.requestStop() } }
            Button {
                leave(to: Array(session.path.dropLast()))
            } label: {
                ActionLabel(title: "Back to Review", symbol: "arrow.left")
            }
            .primaryAction()
        case .sending, .sent, .unsure:
            ViewThatFits(in: .horizontal) {
                HStack(spacing: 24) { numbers }.fixedSize()
                VStack(spacing: 4) { numbers }
            }
            .monospacedDigit()
            if run.isActive {
                // Once STOP failed, its own message says this.
                if monitor.link == .unsupported, run.stop == .idle {
                    Text("This robot may not stop from the app. Be ready to press STOP on it.")
                        .font(.subheadline)
                }
                StopControl(stop: run.stop) { await run.requestStop() }
            } else {
                Label(outcome.text, systemImage: outcome.symbol)
                    .font(.headline)
                    .foregroundStyle(outcome.color)
                Button {
                    leave(to: [])
                } label: {
                    ActionLabel(title: "Start Over", symbol: "arrow.counterclockwise")
                }
                .primaryAction()
            }
        }
    }

    @ViewBuilder private var numbers: some View {
        LabeledContent("Placed", value: placedText)
            .opacity(isLost ? 0.5 : 1)
        LabeledContent("Elapsed", value: (run.ended ?? .now).timeIntervalSince(run.started).minutesAndSeconds)
    }

    private var connection: (text: String, symbol: String, color: Color) {
        if run.stop == .confirmed { return ("Stopped", "octagon.fill", Color(.ink)) }
        switch run.delivery {
        case .sending: return ("Sending the route", "arrow.up.circle", Color(.inkSoft))
        case .busy:
            return run.isActive
                ? ("Robot busy", "exclamationmark.triangle.fill", Color(.danger))
                : ("Not started", "pause.circle", Color(.inkSoft))
        case .refused: return ("Not started", "xmark.circle.fill", Color(.danger))
        case .sent, .unsure: break
        }
        return switch monitor.link {
        case .waiting: ("Waiting for the robot", "antenna.radiowaves.left.and.right", Color(.inkSoft))
        case .live: ("Connected", "checkmark.circle.fill", Color(.good))
        case .unsupported: ("No progress reports", "eye", Color(.accent))
        case .lost: ("Contact lost", "wifi.exclamationmark", Color(.danger))
        case .finished:
            blocked.isEmpty
                ? ("Complete", "flag.checkered", Color(.good))
                : ("Finished with blocked objects", "exclamationmark.triangle.fill", Color(.danger))
        }
    }

    private var explanation: String {
        let delivery =
            switch run.delivery {
            case .sending: "The robot may start moving at any moment."
            case .sent(true): "The robot confirmed the route."
            case .sent(false): "The route was delivered but not confirmed."
            case .busy where run.isActive:
                "The robot was still driving, so the route was not sent. Start again once it stopped."
            case .busy: "The robot reports that it no longer drives. Go back to Review to send the route."
            case .unsure(let reason), .refused(let reason): reason
            }
        return switch monitor.link {
        case .lost:
            monitor.lastUpdate.map {
                "The last report is \(Date.now.timeIntervalSince($0).minutesAndSeconds) old. The robot may still be moving."
            } ?? "\(delivery) It has not reported anything yet and may be moving."
        case .unsupported: "\(delivery) This robot sends no progress, so watch it."
        default: delivery
        }
    }

    /// A confirmed STOP is newer than any report that did not follow it.
    private var state: String {
        if run.stop == .confirmed, monitor.link != .live { return "Stopped" }
        if let status = monitor.status { return status.state.capitalized }
        if case .busy(let status) = run.delivery { return status.state.capitalized }
        return "Not reported"
    }

    private var placedText: String {
        guard let placed = run.report?.placed else { return "Not reported" }
        return "\(placed) of \(run.routed.count)"
    }

    private var outcome: (text: String, symbol: String, color: Color) {
        guard monitor.link == .finished else {
            return ("The robot confirmed that it stopped.", "octagon", Color(.ink))
        }
        return switch blocked.count {
        case 0: ("The robot reports that it finished.", "checkmark.circle.fill", Color(.good))
        case 1: ("Object \(blocked.numbers) was blocked.", "exclamationmark.triangle.fill", Color(.danger))
        default: ("Objects \(blocked.numbers) were blocked.", "exclamationmark.triangle.fill", Color(.danger))
        }
    }

    private func leave(to path: [Session.Step]) {
        exit = path
        if run.isActive { asksToLeave = true } else { go(to: path) }
    }

    /// Home keeps warning about a robot whose last report says it drives.
    private func go(to path: [Session.Step]) {
        run.leave()
        if let status = monitor.status {
            session.driving = run.isActive && status.isRunning ? status.state : nil
        }
        session.path = path
    }

    private func announce(_ text: String) { AccessibilityNotification.Announcement(text).post() }
}

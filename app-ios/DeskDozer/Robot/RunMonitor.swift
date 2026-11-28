import Foundation
import Observation

@MainActor @Observable
final class RunMonitor {
    enum Link {
        case waiting, live, unsupported, lost, finished
    }

    private(set) var link = Link.waiting
    private(set) var status: RobotStatus?
    /// When the last report was asked for, so a report never looks newer than it is.
    private(set) var lastUpdate: Date?
    /// What the robot reported before the route was sent. Until a report differs from it, the robot
    /// still describes its previous run. It also shows that the robot reports progress.
    var leftover: RobotStatus?
    /// How long the robot may be silent until its first report of the run. The sketch logs a long route
    /// for about 3 s before it answers again.
    var firstReplyWithin = Duration.seconds(4)
    /// How long the robot may be silent after a reply before contact counts as lost.
    var replyWithin = Duration.seconds(1)
    /// Tests replace it to control time.
    var clock: any Clock<Duration> = ContinuousClock()

    private let client: RobotClient

    init(_ client: RobotClient) {
        self.client = client
    }

    /// Polls until the run finishes, the robot turns out not to report progress, or the task is cancelled.
    func run() async {
        await run(on: self.clock)
    }

    private func run(on clock: some Clock<Duration>) async {
        var staleAt = clock.now.advanced(by: status == nil ? firstReplyWithin : replyWithin)
        // A report from before a pause is not live until the robot answers again.
        if link == .live { link = .waiting }
        while link != .finished, link != .unsupported, !Task.isCancelled {
            let (start, asked) = (clock.now, Date.now)
            if start > staleAt { link = .lost }
            do {
                let update = try await client.status()
                staleAt = start.advanced(by: replyWithin)
                if update != leftover {
                    leftover = nil
                    link = update.isComplete ? .finished : .live
                    status = update
                    lastUpdate = asked
                } else {
                    link = .waiting
                }
            } catch RobotError.unsupported where status == nil && leftover == nil {
                link = .unsupported
            } catch {}
            try? await clock.sleep(until: start.advanced(by: .milliseconds(250)), tolerance: nil)
        }
    }
}

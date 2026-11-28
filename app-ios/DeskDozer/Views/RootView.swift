import SwiftUI

struct RootView: View {
    @Environment(Session.self) private var session

    var body: some View {
        @Bindable var session = session
        NavigationStack(path: $session.path) {
            HomeView()
                .navigationDestination(for: Session.Step.self) { step in
                    switch step {
                    case .corners: CornersView()
                    case .arrange: ArrangeView()
                    case .review: ReviewView()
                    case .run: if let run = session.run { RunView(run: run) }
                    }
                }
        }
    }
}

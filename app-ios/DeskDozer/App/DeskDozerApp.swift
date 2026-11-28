import SwiftUI

@main
struct DeskDozerApp: App {
    @State private var session = Session()
    @State private var settings = AppSettings()

    var body: some Scene {
        WindowGroup {
            RootView()
                .environment(session)
                .environment(settings)
        }
    }
}

import AVFoundation
import PhotosUI
import SwiftUI

struct HomeView: View {
    private enum Reach: Equatable {
        case offline, connected
        case running(String)
    }

    @Environment(Session.self) private var session
    @Environment(AppSettings.self) private var settings
    @Environment(\.scenePhase) private var scenePhase
    @Environment(\.openURL) private var openURL
    @Environment(\.horizontalSizeClass) private var sizeClass
    @State private var picked: PhotosPickerItem?
    @State private var photo: Data?
    @State private var reach: Reach?
    @State private var stop = Run.Stop.idle
    @State private var showsCamera = false
    @State private var showsSettings = false
    @State private var isCameraDenied = false
    @State private var failure: String?

    private var isLoading: Bool { picked != nil || photo != nil }

    var body: some View {
        ScrollView {
            VStack(alignment: .leading, spacing: 20) {
                if let driving = session.driving {
                    running(driving)
                } else if stop == .confirmed {
                    Label("The robot confirmed that it stopped.", systemImage: "octagon.fill")
                        .font(.headline)
                        .task {
                            try? await Task.sleep(for: .seconds(5))
                            stop = .idle
                        }
                }
                Text("Photograph the mat, drag each object to its new place, and the robot pushes it there.")
                MatIllustration()
                    .frame(maxHeight: 220)
                    .frame(maxWidth: .infinity)
                VStack(alignment: .leading, spacing: 10) {
                    Text("Taking the photo").font(.headline)
                    Label("Stand at the front edge of the mat", systemImage: "figure.stand")
                    Label("Get all four corner markers in the photo", systemImage: "viewfinder")
                    Label("Hold the phone at least 1 m above the mat", systemImage: "arrow.up.and.down")
                }
            }
            .padding()
            .frame(maxWidth: 560)
            .frame(maxWidth: .infinity)
        }
        .background(Color(.paper))
        .foregroundStyle(Color(.ink))
        .navigationTitle("DeskDozer")
        // A large title would sit far left of the centered column on a wide window.
        .navigationBarTitleDisplayMode(sizeClass == .regular ? .inline : .automatic)
        .toolbar {
            Button {
                showsSettings = true
            } label: {
                HStack {
                    if let text = connection.text { Text(text) }
                    Image(systemName: "gearshape")
                }
                .foregroundStyle(connection.color)
            }
            .accessibilityLabel([connection.text, "Settings"].compactMap { $0 }.joined(separator: ". "))
            .accessibilityIdentifier("Settings")
        }
        .bottomBar {
            // In the bar, so STOP stays in reach at every text size.
            if session.driving != nil { StopControl(stop: stop, action: stopRobot) }
            Group {
                if session.driving != nil {
                    // One plain row while the robot may be moving, so STOP and its message keep the room.
                    ViewThatFits(in: .horizontal) {
                        HStack { photoActions }.fixedSize()
                        HStack { photoActions }.labelStyle(.iconOnly)
                    }
                    .buttonStyle(.bordered)
                } else if hasCamera {
                    camera.primaryAction()
                    picker.buttonStyle(.bordered)
                } else {
                    picker.primaryAction()
                }
            }
            .controlSize(.large)
            .disabled(isLoading)
        }
        .overlay {
            if isLoading {
                ProgressView("Reading the photo")
                    .padding(24)
                    .background(.regularMaterial, in: .rect(cornerRadius: 16))
            }
        }
        .sheet(isPresented: $showsSettings) { SettingsView() }
        .fullScreenCover(isPresented: $showsCamera) {
            CameraPicker { photo = $0 }.ignoresSafeArea()
        }
        .alert("Camera access is off", isPresented: $isCameraDenied) {
            Button("Open Settings") { openURL(URL(string: UIApplication.openSettingsURLString)!) }
            Button("Cancel", role: .cancel) {}
        } message: {
            Text("Allow the camera in Settings, or choose a photo you already took.")
        }
        .failureAlert("The photo could not be used", message: $failure)
        .task(id: picked) {
            guard let picked else { return }
            await open { try await picked.loadTransferable(type: Data.self) }
            self.picked = nil
        }
        .task(id: photo) {
            guard let photo else { return }
            await open { photo }
            self.photo = nil
        }
        // Only while Home is on screen, so a run is not slowed down by extra requests.
        .task(id: "\(settings.robotAddress) \(scenePhase == .active) \(session.path.isEmpty)") {
            while scenePhase == .active, session.path.isEmpty, !Task.isCancelled {
                await probe()
                try? await Task.sleep(for: .seconds(5))
            }
        }
    }

    /// After a crash or a forced quit, the robot may still drive the last route.
    private func running(_ state: String) -> some View {
        VStack(alignment: .leading, spacing: 10) {
            Label("The robot is running", systemImage: "exclamationmark.triangle.fill")
                .font(.headline)
                .foregroundStyle(Color(.danger))
            Text(
                reach == .running(state)
                    ? "It reports \(state.capitalized). It may still be driving an earlier route."
                    : "It last reported \(state.capitalized) and has not answered since. It may still be moving."
            )
        }
        .frame(maxWidth: .infinity, alignment: .leading)
        .padding()
        .background(Color(.card), in: .rect(cornerRadius: 16))
    }

    private func stopRobot() async {
        guard let client = try? RobotClient(address: RobotAddress(settings.robotAddress)) else { return }
        stop = .sending
        stop = await client.askToStop()
        if stop == .confirmed { session.driving = nil }
        await probe()
    }

    private var hasCamera: Bool { UIImagePickerController.isSourceTypeAvailable(.camera) }

    @ViewBuilder private var photoActions: some View {
        if hasCamera { camera }
        picker
    }

    private var camera: some View {
        Button(action: openCamera) { ActionLabel(title: "Take Photo", symbol: "camera") }
    }

    private var picker: some View {
        PhotosPicker(selection: $picked, matching: .images) {
            ActionLabel(title: "Choose Photo", symbol: "photo.on.rectangle")
        }
    }

    private var connection: (text: String?, color: Color) {
        switch reach {
        case nil: (nil, Color(.ink))
        case .connected?: ("Robot connected", Color(.good))
        case .offline?: ("Robot offline", Color(.ink))
        case .running?: ("Robot running", Color(.danger))
        }
    }

    private func probe() async {
        guard let client = try? RobotClient(address: RobotAddress(settings.robotAddress)) else {
            reach = .offline
            return
        }
        // Only a report asked for after STOP was confirmed shows that it did not hold.
        let afterStop = stop == .confirmed
        do {
            let status = try await client.status()
            reach = status.isRunning ? .running(status.state) : .connected
            session.driving = status.isRunning ? status.state : nil
            if status.isRunning, afterStop, stop == .confirmed { stop = .didNotHold }
            if !status.isRunning, case .failed = stop { stop = .idle }
        } catch {
            // Robots without progress reports, and slow name lookups, still answer the greeting.
            reach = (try? await client.check()) == nil ? .offline : .connected
        }
    }

    /// Waits until the picker has closed, because a push while it closes loses the next screen's title.
    private func open(_ load: () async throws -> Data?) async {
        do {
            let data = try await load()
            while isPresenting { try await Task.sleep(for: .milliseconds(50)) }
            if let data { try await session.open(data) }
        } catch {
            if !Task.isCancelled { failure = error.localizedDescription }
        }
    }

    /// True until the picker or the camera has fully slid away.
    private var isPresenting: Bool {
        let scenes = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }
        return scenes.flatMap(\.windows).contains { $0.rootViewController?.presentedViewController != nil }
    }

    private func openCamera() {
        Task {
            if await AVCaptureDevice.requestAccess(for: .video) {
                showsCamera = true
            } else {
                isCameraDenied = true
            }
        }
    }
}

private struct MatIllustration: View {
    private let block = DeskObject(
        id: 0, outline: Polygon.rectangle(center: Vec(420, 190), halfLength: 45, halfWidth: 45),
        offset: Vec(360, 220))

    var body: some View {
        BoardView(image: nil) {
            BoardCanvas { pen in
                for x in [0, Board.width] {
                    for y in [0, Board.height] {
                        let marker = Polygon.rectangle(center: Vec(x, y), halfLength: 60, halfWidth: 60)
                        pen.context.fill(Path(outline: marker), with: .color(Color(.amber)))
                    }
                }
                pen.context.fill(Path(outline: block.outline), with: .color(Color(.inkSoft)))
                pen.context.stroke(
                    Path(outline: block.placedOutline), with: .color(Color(.inkSoft)),
                    style: StrokeStyle(lineWidth: 2 * pen.point, dash: [5 * pen.point, 4 * pen.point]))
                pen.arrow(from: block.center, to: block.target, Color(.graphite))
                pen.home()
            }
        }
        .accessibilityLabel("Mat with a marker in each corner. HOME is \(Robot.homeDistances).")
    }
}

import SwiftUI

struct SettingsView: View {
    private enum Test: Equatable {
        case running, passed
        case failed(String)
    }

    @Environment(AppSettings.self) private var settings
    @Environment(\.dismiss) private var dismiss
    @State private var address = ""
    @State private var key = ""
    @State private var test: Test?
    @State private var isKeyRefused = false

    var body: some View {
        NavigationStack {
            Form {
                robot
                detection
                dimensions
                Section {
                    LabeledContent("Version", value: version)
                }
            }
            .listRowBackground(Color(.card))
            .paperList()
            .navigationTitle("Settings")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar { Button("Done") { dismiss() } }
        }
        .onAppear {
            address = settings.robotAddress
            key = settings.segmentationKey
        }
        .onDisappear(perform: saveAddress)
        .task(id: test) { if test == .running { test = await result() } }
        .sensoryFeedback(trigger: test) { _, test in
            switch test {
            case .passed: .success
            case .failed: .error
            default: nil
            }
        }
    }

    private var robot: some View {
        Section {
            TextField("esp32.local", text: $address)
                .keyboardType(.URL)
                .textInputAutocapitalization(.never)
                .autocorrectionDisabled()
                .accessibilityLabel("Robot address")
                .onChange(of: address) { test = nil }
                .onSubmit(saveAddress)
            if let addressProblem {
                Label("\(addressProblem) Not saved.", systemImage: "exclamationmark.triangle.fill")
                    .foregroundStyle(Color(.danger))
            }
            Button("Test Connection") { test = .running }
                .disabled(addressProblem != nil || test == .running)
            switch test {
            case .running: ProgressView()
            case .passed:
                Label("The robot answered.", systemImage: "checkmark.circle.fill").foregroundStyle(
                    Color(.good))
            case .failed(let reason):
                Label(reason, systemImage: "xmark.circle.fill").foregroundStyle(Color(.danger))
            case nil: EmptyView()
            }
        } header: {
            Text("Robot address")
        } footer: {
            Text("A name such as esp32.local or an IPv4 address. A port may follow a colon.")
        }
    }

    private var detection: some View {
        Section {
            SecureField("Not set", text: $key)
                .textContentType(.password)
                .accessibilityLabel("Segmentation key")
            Button("Save Key") { isKeyRefused = !settings.saveSegmentationKey(key) }
                .disabled(key == settings.segmentationKey)
            if isKeyRefused {
                Label("The key could not be saved.", systemImage: "exclamationmark.triangle.fill")
                    .foregroundStyle(Color(.danger))
            }
        } header: {
            Text("Segmentation key")
        } footer: {
            Text(
                """
                Optional. With a Roboflow key, photos of the board are sent to that service, which finds the \
                objects. Without one, they are found on this device and no photo leaves it. The key is kept in \
                the Keychain. Clear the field and save to remove it.
                """)
        }
    }

    private var dimensions: some View {
        Section {
            LabeledContent("Mat", value: "\(Int(Board.width)) x \(Int(Board.height)) mm")
            LabeledContent("HOME", value: Robot.home.position.tabletop)
            LabeledContent("Start direction", value: "Toward the \(Robot.homeDirection)")
        } header: {
            Text("Dimensions")
        } footer: {
            Text("Measured from the front left corner of the mat.")
        }
        .monospacedDigit()
    }

    private var addressProblem: String? {
        do {
            _ = try RobotAddress(address)
            return nil
        } catch {
            return error.localizedDescription
        }
    }

    /// Saved once, because every new address starts a connection check on Home.
    private func saveAddress() {
        if addressProblem == nil, address != settings.robotAddress { settings.robotAddress = address }
    }

    private var version: String {
        Bundle.main.object(forInfoDictionaryKey: "CFBundleShortVersionString") as? String ?? ""
    }

    private func result() async -> Test {
        do {
            try await RobotClient(address: RobotAddress(address)).check()
            return .passed
        } catch {
            return .failed(error.localizedDescription)
        }
    }
}

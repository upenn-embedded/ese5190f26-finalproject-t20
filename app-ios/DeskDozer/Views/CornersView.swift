import SwiftUI

struct CornersView: View {
    private enum Note: String, CaseIterable {
        case found = "All four markers were found. Check that each handle is on its marker."
        case missing = "The markers were not found. Drag each handle to its marker."
        case adjusted = "Corners adjusted. Check that each handle is on its marker."
        case unusable = "Put each handle on its own marker. The four corners have to form a large shape."

        var look: (symbol: String, color: Color) {
            switch self {
            case .found: ("checkmark.circle", Color(.good))
            case .missing, .adjusted: ("hand.draw", Color(.ink))
            case .unusable: ("exclamationmark.triangle.fill", Color(.danger))
            }
        }
    }

    @Environment(Session.self) private var session
    @Environment(AppSettings.self) private var settings
    @State private var isWorking = false
    @State private var failure: String?

    var body: some View {
        @Bindable var session = session
        Group {
            if let photo = session.photo {
                let aspect = Double(photo.height) / Double(photo.width)
                let isUsable = session.corners.isUsable(aspect: aspect)
                let note: Note =
                    switch session.detected {
                    case _ where !isUsable: .unusable
                    case session.corners: .found
                    case nil: .missing
                    default: .adjusted
                    }
                CornerEditor(photo: photo, aspect: aspect, isUsable: isUsable, corners: $session.corners)
                    .frame(maxWidth: .infinity, maxHeight: .infinity)
                    .background(Color(.paper))
                    .bottomBar {
                        // Every note keeps the room of the longest, so the photo never moves under the finger.
                        ZStack(alignment: .top) {
                            ForEach(Note.allCases, id: \.self) { each in
                                Label(each.rawValue, systemImage: each.look.symbol)
                                    .foregroundStyle(each.look.color)
                                    .opacity(each == note ? 1 : 0)
                                    .accessibilityHidden(each != note)
                            }
                        }
                        Button {
                            isWorking = true
                        } label: {
                            if isWorking {
                                ProgressView().frame(maxWidth: .infinity)
                            } else {
                                ActionLabel(title: "Continue", symbol: "arrow.right")
                            }
                        }
                        .primaryAction()
                        .disabled(!isUsable || isWorking)
                    }
            }
        }
        .navigationTitle("Corners")
        .navigationBarTitleDisplayMode(.inline)
        .failureAlert("The board could not be prepared", message: $failure)
        .task(id: isWorking) {
            guard isWorking else { return }
            do {
                try await session.flatten(key: settings.segmentationKey)
            } catch {
                if !Task.isCancelled { failure = error.localizedDescription }
            }
            isWorking = false
        }
    }
}

private struct CornerEditor: View {
    private struct Corner: Identifiable {
        let id: String
        let name: String
        let path: WritableKeyPath<Quad, Vec>
    }

    private static let all = [
        Corner(id: "FL", name: "Front left corner", path: \.frontLeft),
        Corner(id: "FR", name: "Front right corner", path: \.frontRight),
        Corner(id: "BR", name: "Back right corner", path: \.backRight),
        Corner(id: "BL", name: "Back left corner", path: \.backLeft),
    ]

    let photo: CGImage
    let aspect: Double
    let isUsable: Bool
    @Binding var corners: Quad
    @State private var dragged: String?
    @State private var grabbed = Vec.zero

    var body: some View {
        GeometryReader { proxy in
            let size = Vec(proxy.size.width, proxy.size.height)
            ZStack {
                Image(decorative: photo, scale: 1).resizable()
                grid
                ForEach(Self.all) { handle($0, in: size) }
                if let corner = Self.all.first(where: { $0.id == dragged }) {
                    loupe(at: corners[keyPath: corner.path], in: size)
                }
            }
            .coordinateSpace(.named("photo"))
        }
        .aspectRatio(1 / aspect, contentMode: .fit)
        .dynamicTypeSize(...DynamicTypeSize.xxLarge)
        .sensoryFeedback(.selection, trigger: dragged)
        .sensoryFeedback(.warning, trigger: isUsable) { $0 && !$1 }
    }

    private var grid: some View {
        Canvas { context, size in
            guard isUsable, let map = Homography(boardTo: corners) else { return }
            func line(_ a: Vec, _ b: Vec) -> Path {
                Path(
                    line: [a, b].map {
                        map($0 * Vec(Board.width, Board.height)) * Vec(size.width, size.height)
                    })
            }
            for step in 0...4 {
                let t = Double(step) / 4
                let path = Path { path in
                    path.addPath(line(Vec(t, 0), Vec(t, 1)))
                    path.addPath(line(Vec(0, t), Vec(1, t)))
                }
                context.stroke(path, with: .color(.black.opacity(0.5)), lineWidth: 3)
                context.stroke(path, with: .color(Color(.amber)), lineWidth: step % 4 == 0 ? 2 : 1)
            }
        }
        .allowsHitTesting(false)
        .accessibilityHidden(true)
    }

    private func handle(_ corner: Corner, in size: Vec) -> some View {
        let position = corners[keyPath: corner.path]
        let inward = Vec(position.x < 0.5 ? 1 : -1, position.y < 0.5 ? 1 : -1)
        return Circle()
            .strokeBorder(Color(.graphite), lineWidth: 6)
            .strokeBorder(isUsable ? Color(.amber) : .white, lineWidth: 4)
            .frame(width: 30, height: 30)
            .overlay {
                Text(corner.id)
                    .font(.caption.bold())
                    .foregroundStyle(Color(.graphite))
                    .padding(.horizontal, 5)
                    .background(isUsable ? Color(.amber) : .white, in: .capsule)
                    .fixedSize()
                    .offset(x: inward.x * 24, y: inward.y * 20)
                    .accessibilityHidden(true)
            }
            .frame(width: 60, height: 60)
            .contentShape(.circle)
            .gesture(
                DragGesture(minimumDistance: 0, coordinateSpace: .named("photo"))
                    .onChanged { drag in
                        let finger = Vec(drag.location.x, drag.location.y) / size
                        if dragged == nil { grabbed = position - finger }
                        dragged = corner.id
                        move(corner, to: finger + grabbed)
                    }
                    .onEnded { _ in dragged = nil }
            )
            .accessibilityElement()
            .accessibilityLabel(corner.name)
            .accessibilityValue("\(percent(position.x)) across, \(percent(position.y)) down")
            .accessibilityHint("Use actions to move it")
            .accessibilityAdjustableAction { direction in
                move(corner, to: position + inward * (direction == .increment ? -0.01 : 0.01))
            }
            .accessibilityAction(named: "Move left") { move(corner, to: position - Vec(0.01, 0)) }
            .accessibilityAction(named: "Move right") { move(corner, to: position + Vec(0.01, 0)) }
            .accessibilityAction(named: "Move up") { move(corner, to: position - Vec(0, 0.01)) }
            .accessibilityAction(named: "Move down") { move(corner, to: position + Vec(0, 0.01)) }
            .accessibilityIdentifier(corner.id)
            .position((position * size).cgPoint)
    }

    private func loupe(at position: Vec, in size: Vec) -> some View {
        let (zoom, side) = (4.0, 120.0)
        let shift = Vec(position.x < 0.5 ? 100 : -100, -80)
        let half = Vec(repeating: side / 2)
        let center = (position * size + shift).clamped(lowerBound: half, upperBound: size - half)
        let offset = (Vec(0.5, 0.5) - position) * size * zoom
        return Image(decorative: photo, scale: 1)
            .resizable()
            .frame(width: size.x * zoom, height: size.y * zoom)
            .offset(x: offset.x, y: offset.y)
            .frame(width: side, height: side)
            .background(Color(.graphite))
            .clipShape(.circle)
            .overlay { Image(systemName: "plus").font(.title2.weight(.light)).foregroundStyle(Color(.amber)) }
            .overlay { Circle().strokeBorder(Color(.amber), lineWidth: 3) }
            .shadow(radius: 4)
            .position(center.cgPoint)
            .allowsHitTesting(false)
            .accessibilityHidden(true)
    }

    private func move(_ corner: Corner, to position: Vec) {
        corners[keyPath: corner.path] = position.clamped(lowerBound: .zero, upperBound: Vec(1, 1))
    }

    private func percent(_ value: Double) -> String {
        value.formatted(.percent.precision(.fractionLength(0)))
    }
}

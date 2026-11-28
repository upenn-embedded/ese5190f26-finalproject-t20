import CoreTransferable
import SwiftUI
import UniformTypeIdentifiers

struct ArrangeView: View {
    private struct Drag {
        let id: Int?
        let start: Vec
    }

    @Environment(Session.self) private var session
    @Environment(AppSettings.self) private var settings
    @Environment(\.dynamicTypeSize) private var typeSize
    @State private var drag: Drag?
    @State private var offset = Vec.zero
    @State private var isDetecting = false
    @State private var isFull = false
    @State private var failure: String?

    private var objects: [DeskObject] {
        session.objects.map { object in
            var object = object
            if object.id == drag?.id { object.offset = offset }
            return object
        }
    }

    var body: some View {
        let objects = objects
        let problems = objects.reduce(into: [:]) { $0[$1.id] = Session.problem(with: $1, among: objects) }
        Workbench {
            board(objects, invalid: Set(problems.keys))
        } panel: {
            // With large text a fixed readout would leave no room for the list, so it scrolls with it.
            let readout = readout(objects.first { $0.id == session.selection }, problems)
                .dynamicTypeSize(...DynamicTypeSize.accessibility2)
            VStack(spacing: 0) {
                if !typeSize.isAccessibilitySize {
                    readout.fixedSize(horizontal: false, vertical: true).padding()
                }
                ObjectList(problems: problems) {
                    if typeSize.isAccessibilitySize { readout }
                }
            }
        }
        .navigationTitle("Arrange")
        .navigationBarTitleDisplayMode(.inline)
        .toolbar { tools }
        .bottomBar {
            if let blocker = session.blocker {
                Text(blocker).foregroundStyle(Color(.inkSoft))
            }
            Button {
                session.path.append(.review)
            } label: {
                ActionLabel(title: "Plan Route", symbol: "point.topleft.down.to.point.bottomright.curvepath")
            }
            .primaryAction()
            .disabled(session.blocker != nil || isDetecting)
        }
        .failureAlert("The objects could not be found", message: $failure)
        .alert("The board is full", isPresented: $isFull) {
        } message: {
            Text("The board can hold \(Board.maxObjects) objects. Remove one to add another.")
        }
        .sensoryFeedback(.impact(weight: .light), trigger: session.objects)
        .sensoryFeedback(.error, trigger: problems.isEmpty) { $0 && !$1 }
        .task(id: isDetecting) {
            guard isDetecting else { return }
            do {
                try await session.detectAgain(key: settings.segmentationKey)
            } catch {
                if !Task.isCancelled { failure = error.localizedDescription }
            }
            isDetecting = false
        }
    }

    private func board(_ objects: [DeskObject], invalid: Set<Int>) -> some View {
        LayoutBoard(
            image: session.board, pieces: session.pieces, objects: objects, selection: session.selection,
            lifted: drag?.id, invalid: invalid
        )
        .overlay {
            GeometryReader { proxy in
                Color.clear
                    .contentShape(.rect)
                    .gesture(gesture(scale: proxy.size.width / Board.width))
            }
        }
        .overlay { if isDetecting { ProgressView().controlSize(.large) } }
        .accessibilityValue("\(objects.count) objects. Use the list to select and move them.")
        .accessibilityIdentifier("Board")
    }

    /// A tall object shows more than its base in the photo, and a touch anywhere on it picks it.
    private func distance(from touch: Vec, to object: DeskObject) -> Double {
        let shown = session.pieces[object.outline]?.outline ?? object.outline
        return Polygon.distance(shown.map { $0 + object.offset }, to: touch)
    }

    private func gesture(scale: Double) -> some Gesture {
        DragGesture(minimumDistance: 0)
            .onChanged { change in
                let moved = Vec(change.translation.width, change.translation.height)
                if drag == nil {
                    let touch = Vec(change.startLocation.x, change.startLocation.y) / scale
                    let hit = session.objects.map { ($0, distance(from: touch, to: $0)) }
                        .filter { $0.1 <= 14 / scale }
                        .min { $0.1 < $1.1 }?.0
                    drag = Drag(id: hit?.id, start: hit?.offset ?? touch)
                    offset = hit?.offset ?? .zero
                }
                if let drag, let id = drag.id, moved.length > 4 || offset != drag.start {
                    // Every write redraws the list, so the selection is set once per drag.
                    if session.selection != id { session.selection = id }
                    offset = drag.start + moved / scale
                }
            }
            .onEnded { change in
                guard let drag else { return }
                if let id = drag.id {
                    if offset == drag.start {
                        session.selection = session.selection == id ? nil : id
                    } else {
                        // A drop this close to the start means the object stays.
                        session.move(id, to: offset.length < 10 ? .zero : offset)
                    }
                } else if hypot(change.translation.width, change.translation.height) < 10 {
                    isFull = !session.add(at: drag.start)
                }
                self.drag = nil
            }
    }

    private func readout(_ object: DeskObject?, _ problems: [Int: String]) -> some View {
        VStack(alignment: .leading, spacing: 4) {
            if let object {
                HStack {
                    NumberBadge(object: object)
                    Text(object.target.tabletop)
                        .font(.title3.monospacedDigit().weight(.medium))
                        .accessibilityLabel("\(object.name), \(object.target.tabletop)")
                        .accessibilityIdentifier("Readout")
                }
                if let problem = problems[object.id] {
                    Label(problem, systemImage: "exclamationmark.triangle.fill")
                        .foregroundStyle(Color(.danger))
                }
            } else {
                Text(
                    session.notice
                        ?? (session.objects.isEmpty
                            ? "No objects on the board yet."
                            : "Drag an object to its new place. Tap an empty spot to add a missed one.")
                )
                .foregroundStyle(Color(.inkSoft))
            }
        }
        .frame(maxWidth: .infinity, alignment: .leading)
    }

    @ToolbarContentBuilder private var tools: some ToolbarContent {
        ToolbarItemGroup(placement: .primaryAction) {
            Button("Undo", systemImage: "arrow.uturn.backward", action: session.undo)
                .disabled(!session.canUndo)
            Button("Redo", systemImage: "arrow.uturn.forward", action: session.redo)
                .disabled(!session.canRedo)
            Menu("More", systemImage: "ellipsis") {
                Button("Reset Targets", systemImage: "arrow.counterclockwise", action: session.resetTargets)
                Button("Detect Again", systemImage: "viewfinder") { isDetecting = true }
                if let board = session.board {
                    let preview = SharePreview("DeskDozer layout", image: Image(decorative: board, scale: 1))
                    ShareLink(item: LayoutImage(session: session), preview: preview) {
                        Label("Share Layout", systemImage: "square.and.arrow.up")
                    }
                }
            }
        }
    }
}

struct LayoutBoard: View {
    let image: CGImage?
    let pieces: [[Vec]: Piece]
    let objects: [DeskObject]
    var selection: Int?
    var lifted: Int?
    var invalid: Set<Int> = []

    var body: some View {
        BoardView(image: image, pieces: pieces, objects: objects, lifted: lifted ?? selection) {
            BoardCanvas { pen in
                pen.home(opacity: 0.45, showsDistances: true)
                for object in objects {
                    let isInvalid = invalid.contains(object.id)
                    let color = isInvalid ? Color(.stopFill) : object.color
                    if object.isMoved {
                        pen.stroke(Path(outline: object.outline), color, width: 1, dash: [3, 3])
                        pen.arrow(from: object.center, to: object.target, color)
                    }
                    let outline = Path(outline: object.placedOutline)
                    if object.id == selection { pen.stroke(outline, Color(.amber), width: 7) }
                    pen.stroke(outline, color, width: 2)
                    pen.badge(object, at: object.target, isInvalid: isInvalid)
                }
            }
        }
    }
}

private struct ObjectList<Readout: View>: View {
    @Environment(Session.self) private var session
    let problems: [Int: String]
    @ViewBuilder let readout: Readout

    var body: some View {
        List {
            readout
            if !session.objects.isEmpty {
                Section("Objects") {
                    ForEach(session.objects) { object in
                        row(object)
                        if object.id == session.selection { editor(object) }
                    }
                    .onDelete { $0.map { session.objects[$0].id }.forEach(session.remove) }
                }
            }
            Section {
                LabeledContent("HOME", value: Robot.home.position.tabletop).monospacedDigit()
            } footer: {
                Text("The robot starts and ends there, facing the \(Robot.homeDirection) of the mat.")
            }
        }
        .listRowBackground(Color(.card))
        .paperList()
    }

    private func row(_ object: DeskObject) -> some View {
        Button {
            session.selection = session.selection == object.id ? nil : object.id
        } label: {
            HStack {
                NumberBadge(object: object)
                VStack(alignment: .leading) {
                    Text(object.name)
                    Text(
                        object.isMoved ? "To \(object.target.tabletop)" : "Stays at \(object.center.tabletop)"
                    )
                    .font(.subheadline.monospacedDigit())
                    .foregroundStyle(Color(.inkSoft))
                }
                Spacer()
                if problems[object.id] != nil {
                    Image(systemName: "exclamationmark.triangle.fill")
                        .foregroundStyle(Color(.danger))
                        .accessibilityLabel("Not allowed here")
                }
            }
        }
        .accessibilityAddTraits(object.id == session.selection ? .isSelected : [])
    }

    @ViewBuilder private func editor(_ object: DeskObject) -> some View {
        Stepper("Left and right") {
            session.move(object.id, to: object.offset + Vec(10, 0))
        } onDecrement: {
            session.move(object.id, to: object.offset - Vec(10, 0))
        }
        .accessibilityValue(object.target.tabletop)
        Stepper("Front and back") {
            session.move(object.id, to: object.offset - Vec(0, 10))
        } onDecrement: {
            session.move(object.id, to: object.offset + Vec(0, 10))
        }
        .accessibilityValue(object.target.tabletop)
        Button("Remove \(object.name)", systemImage: "trash", role: .destructive) {
            session.remove(object.id)
        }
        .foregroundStyle(Color(.danger))
    }
}

struct LayoutImage: Transferable {
    let session: Session

    static var transferRepresentation: some TransferRepresentation {
        DataRepresentation(exportedContentType: .png) { try await $0.png() }
            .suggestedFileName("DeskDozer layout.png")
    }

    @MainActor func png() throws -> Data {
        let board = LayoutBoard(image: session.board, pieces: session.pieces, objects: session.objects)
        let renderer = ImageRenderer(content: board.frame(width: Board.width))
        renderer.scale = 2
        guard let data = renderer.uiImage?.pngData() else { throw CocoaError(.fileWriteUnknown) }
        return data
    }
}

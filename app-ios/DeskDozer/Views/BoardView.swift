import SwiftUI

/// The board and its objects, which stand at their targets unless other poses are given.
struct BoardView<Overlay: View>: View {
    let image: CGImage?
    var pieces: [[Vec]: Piece] = [:]
    var objects: [DeskObject] = []
    var poses: [Int: Pose] = [:]
    var lifted: Int?
    @ViewBuilder let overlay: Overlay

    var body: some View {
        GeometryReader { proxy in
            let scale = proxy.size.width / Board.width
            ZStack(alignment: .topLeading) {
                if let image {
                    Image(decorative: image, scale: 1).resizable()
                } else {
                    Color(.card)
                }
                BoardCanvas { pen in
                    for object in objects where pose(of: object).position != object.center {
                        guard let piece = pieces[object.outline] else { continue }
                        let place = Path(outline: piece.outline)
                        pen.context.fill(place, with: .color(piece.table))
                        pen.context.stroke(place, with: .color(piece.table), lineWidth: 6)
                    }
                }
                ForEach(objects) { object in
                    if let piece = pieces[object.outline], let image = piece.image {
                        let pose = pose(of: object)
                        let shift = pose.position - object.center
                        let frame = piece.frame
                        Image(decorative: image, scale: 1)
                            .resizable()
                            .frame(width: frame.width * scale, height: frame.height * scale)
                            .rotationEffect(
                                .radians(pose.heading),
                                anchor: UnitPoint(
                                    x: (object.center.x - frame.minX) / frame.width,
                                    y: (object.center.y - frame.minY) / frame.height)
                            )
                            .shadow(color: .black.opacity(lifted == object.id ? 0.45 : 0), radius: 6, y: 3)
                            .offset(x: (frame.minX + shift.x) * scale, y: (frame.minY + shift.y) * scale)
                    }
                }
                overlay
            }
        }
        .aspectRatio(Board.width / Board.height, contentMode: .fit)
        .clipShape(.rect(cornerRadius: 4))
        .overlay { RoundedRectangle(cornerRadius: 4).strokeBorder(Color(.ink).opacity(0.35)) }
        .accessibilityElement()
        .accessibilityLabel("Board")
    }

    private func pose(of object: DeskObject) -> Pose { poses[object.id] ?? Pose(object.target, heading: 0) }
}

/// Draws in millimeters.
struct BoardCanvas: View {
    let draw: (BoardPen) -> Void

    var body: some View {
        Canvas { context, size in
            let scale = size.width / Board.width
            context.scaleBy(x: scale, y: scale)
            draw(BoardPen(context: context, point: 1 / scale))
        }
        .allowsHitTesting(false)
    }
}

struct BoardPen {
    let context: GraphicsContext
    /// Millimeters per point on screen.
    let point: Double

    /// The white edge keeps lines visible on any mat.
    func stroke(_ path: Path, _ color: Color, width: Double = 2, dash: [Double] = []) {
        for (color, width, dash) in [(Color.white.opacity(0.8), width + 2, []), (color, width, dash)] {
            let style = StrokeStyle(
                lineWidth: width * point, lineCap: dash.isEmpty ? .round : .butt, lineJoin: .round,
                dash: dash.map { $0 * point })
            context.stroke(path, with: .color(color), style: style)
        }
    }

    /// Returns the capsule behind the text.
    @discardableResult func text(_ text: String, at position: Vec, on background: Color) -> Path {
        let label = context.resolve(
            Text(text).font(.system(size: 11 * point, weight: .bold)).foregroundStyle(.white))
        let size = label.measure(in: CGSize(width: 400, height: 400))
        let height = size.height + 4 * point
        let frame = CGRect(
            x: position.x - max(size.width / 2 + 5 * point, height / 2), y: position.y - height / 2,
            width: max(size.width + 10 * point, height), height: height)
        let capsule = Path(roundedRect: frame, cornerRadius: height / 2)
        context.fill(capsule, with: .color(background))
        context.draw(label, at: position.cgPoint)
        return capsule
    }

    func badge(_ object: DeskObject, at center: Vec, isInvalid: Bool = false) {
        let height = object.outline.map { object.center.y - $0.y }.max() ?? 0
        let position = (center - Vec(0, height + 6 * point)).clamped(
            lowerBound: Vec(repeating: 10 * point),
            upperBound: Vec(Board.width, Board.height) - 10 * point)
        guard !isInvalid else {
            text("\(object.number) !", at: position, on: Color(.stopFill))
            return
        }
        let capsule = text(object.number, at: position, on: Color(.graphite))
        context.stroke(capsule, with: .color(object.color), lineWidth: 2 * point)
    }

    func arrow(from start: Vec, to end: Vec, _ color: Color, dash: [Double] = [5, 4]) {
        let length = start.distance(to: end)
        guard length > 12 * point else { return }
        stroke(Path(line: [start, end]), color, dash: dash)
        let back = (start - end) / length * 9 * point
        stroke(Path(line: [end + back.rotated(by: 0.5), end, end + back.rotated(by: -0.5)]), color)
    }

    func robot(at pose: Pose, opacity: Double = 1) {
        func placed(_ outline: [Vec]) -> Path {
            Path(outline: outline.map { pose.position + $0.rotated(by: pose.heading) })
        }
        func part(_ back: Double, _ front: Double, _ left: Double, _ right: Double) -> Path {
            placed([Vec(back, left), Vec(front, left), Vec(front, right), Vec(back, right)])
        }
        let (body, wheel) = (Robot.halfWidth, Robot.wheelHalfWidth)
        let dark = Color(.graphite)
        var layer = context
        layer.opacity = opacity
        let deck = part(-Robot.rear, Robot.bladeFace, -body, body)
        // Only the wheels show beside the deck. The blade has its own shape.
        var wheels = layer
        wheels.clip(to: part(-Robot.rear, Robot.bladeFace, -wheel, wheel))
        wheels.clip(to: deck, options: .inverse)
        wheels.fill(placed(Robot.outline), with: .color(dark))
        layer.fill(deck, with: .color(Color(.amber)))
        layer.stroke(deck, with: .color(dark), lineWidth: 2 * point)
        let blade = Robot.bladeFlat / 2
        layer.fill(part(Robot.bladeFace, Robot.front, -blade, blade), with: .color(dark))
        let tip = pose.advanced(by: Robot.front * 0.5).position
        let tail = (pose.position - tip).rotated(by: 0.6)
        let other = (pose.position - tip).rotated(by: -0.6)
        layer.stroke(
            Path(line: [tip + tail, tip, tip + other]), with: .color(dark),
            style: StrokeStyle(lineWidth: 3 * point, lineCap: .round, lineJoin: .round))
    }

    /// What is drawn in between lies under the labels, so a robot standing on HOME cannot hide them.
    func home(opacity: Double = 1, showsDistances: Bool = false, under labels: () -> Void = {}) {
        let home = Robot.home
        // On a small board the distances would cover the HOME label.
        let showsDistances = showsDistances && Board.width / point >= 360
        let (left, front) = (Vec(0, home.position.y), Vec(home.position.x, Board.height))
        robot(at: home, opacity: opacity)
        if showsDistances {
            for edge in [left, front] {
                stroke(Path(line: [edge, home.position]), Color(.graphite), width: 1.5)
            }
        }
        labels()
        if showsDistances {
            let toFront = Board.height - home.position.y
            text("\(Int(home.position.x.rounded()))", at: (left + home.position) / 2, on: Color(.graphite))
            text("\(Int(toFront.rounded()))", at: (front + home.position) / 2, on: Color(.graphite))
        }
        text("HOME", at: home.advanced(by: -Robot.rear * 0.45).position, on: Color(.graphite))
    }

    /// Thin dashes are where the robot drives and thick lines are where it pushes objects. P marks where an
    /// object is moved aside until its own push.
    func route(_ timeline: RouteTimeline, objects: [DeskObject]) {
        var drive = Path()
        for (from, to) in zip(timeline.waypoints, timeline.waypoints.dropFirst()) {
            drive.move(to: from.pose.position.cgPoint)
            drive.addLine(to: to.pose.position.cgPoint)
        }
        stroke(drive, Color(.graphite), width: 1.5, dash: [4, 4])
        for object in objects {
            let path = timeline.path(of: object)
            guard let end = path.last, let before = path.last(where: { $0.distance(to: end) > 1 }) else {
                continue
            }
            stroke(Path(line: path), object.color, width: 4)
            arrow(from: before, to: end, object.color, dash: [])
            for spot in timeline.spots(of: object) { text("P", at: spot.position, on: object.color) }
        }
    }
}

extension Vec {
    var cgPoint: CGPoint { CGPoint(x: x, y: y) }
}

extension Path {
    init(line points: [Vec]) {
        self.init()
        addLines(points.map(\.cgPoint))
    }

    init(outline points: [Vec]) {
        self.init(line: points)
        closeSubpath()
    }
}

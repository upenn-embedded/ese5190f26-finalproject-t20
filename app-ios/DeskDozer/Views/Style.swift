import SwiftUI

extension DeskObject {
    var number: String { "\(id + 1)" }
    var name: String { "Object \(number)" }
    var color: Color { Color.object(id) }
}

extension Color {
    private static let objects: [Color] = [0x0B5FC4, 0xB3246B, 0x0A6F62, 0x7A3DB8, 0x9A4A00, 0x35690F].map {
        (hex: Int) in
        Color(
            red: Double(hex >> 16) / 255, green: Double(hex >> 8 & 0xFF) / 255,
            blue: Double(hex & 0xFF) / 255)
    }

    static func object(_ id: Int) -> Color { objects[id % objects.count] }
}

extension [RoutePlan.Leg] {
    /// Object numbers such as 1, 3 and 4.
    var numbers: String { map { "\($0.id + 1)" }.formatted(.list(type: .and)) }
}

extension Vec {
    /// Coordinates with the origin at the front left corner of the mat.
    var tabletop: String { "x \(Int(x.rounded())) mm, y \(Int((Board.height - y).rounded())) mm" }
}

extension Robot {
    static let homeDistances =
        "\(Int(home.position.x.rounded())) mm from the left edge and "
        + "\(Int((Board.height - home.position.y).rounded())) mm from the front edge"

    /// Gaps a ruler can measure, from the outermost points of the body and wheels.
    static let homePlacement: String = {
        let corners = outline.map { home.position + $0.rotated(by: home.heading) }
        let toLeft = corners.map(\.x).min()!
        let toFront = Board.height - corners.map(\.y).max()!
        return """
            HOME is the point midway between the wheels, \(homeDistances). The robot is then \
            \(Int(toLeft.rounded())) mm from the left edge and \(Int(toFront.rounded())) mm from the front edge.
            """
    }()

    static let homeDirection: String = {
        let forward = home.forward
        if abs(forward.x) > abs(forward.y) { return forward.x > 0 ? "right" : "left" }
        return forward.y > 0 ? "front" : "back"
    }()
}

extension TimeInterval {
    var minutesAndSeconds: String {
        Duration.seconds(rounded()).formatted(
            .units(allowed: [.minutes, .seconds], width: .abbreviated, fractionalPart: .hide))
    }
}

/// Neutral so it never clashes with the object itself. The ring is the object's color code.
struct NumberBadge: View {
    let object: DeskObject
    @ScaledMetric private var side = 26

    var body: some View {
        Text(object.number)
            .font(.footnote.bold().monospacedDigit())
            .foregroundStyle(.white)
            .frame(minWidth: side, minHeight: side)
            .background(Color(.graphite), in: .circle)
            .overlay { Circle().strokeBorder(object.color, lineWidth: 2.5) }
            .accessibilityHidden(true)
    }
}

/// The status goes under the name at accessibility text sizes, so no word breaks.
struct ObjectRow<Status: View>: View {
    @Environment(\.dynamicTypeSize) private var typeSize
    let object: DeskObject
    @ViewBuilder let status: Status

    var body: some View {
        let layout =
            typeSize.isAccessibilitySize
            ? AnyLayout(VStackLayout(alignment: .leading)) : AnyLayout(HStackLayout())
        layout {
            HStack {
                NumberBadge(object: object)
                Text(object.name)
            }
            .frame(maxWidth: .infinity, alignment: .leading)
            status
        }
        .alignmentGuide(.listRowSeparatorLeading) { $0[.leading] }
        .accessibilityElement(children: .combine)
    }
}

struct ActionLabel: View {
    let title: String
    let symbol: String

    var body: some View {
        Label(title, systemImage: symbol)
            .fontWeight(.semibold)
            .frame(maxWidth: .infinity)
    }
}

/// Amber with dark text, and still readable when disabled.
private struct PrimaryButtonStyle: ButtonStyle {
    @Environment(\.isEnabled) private var isEnabled
    @ScaledMetric private var height = 50

    func makeBody(configuration: Configuration) -> some View {
        configuration.label
            .foregroundStyle(isEnabled ? Color(.graphite) : Color(.inkSoft))
            .padding(.horizontal)
            .frame(minHeight: height)
            .background(isEnabled ? Color(.amber) : Color(.inkSoft).opacity(0.15), in: .capsule)
            .opacity(configuration.isPressed ? 0.75 : 1)
            .contentShape(.capsule)
    }
}

extension View {
    func primaryAction() -> some View { buttonStyle(PrimaryButtonStyle()) }

    func bottomBar(@ViewBuilder content: () -> some View) -> some View {
        safeAreaInset(edge: .bottom, spacing: 0) {
            VStack(spacing: 10, content: content)
                .multilineTextAlignment(.center)
                .frame(maxWidth: 560)
                .padding()
                .frame(maxWidth: .infinity)
                .background(.bar)
                .dynamicTypeSize(...DynamicTypeSize.accessibility1)
                .accessibilityElement(children: .contain)
                .accessibilityIdentifier("Bar")
        }
    }

    func paperList() -> some View {
        scrollContentBackground(.hidden)
            .contentMargins(.top, 0, for: .scrollContent)
            .listSectionSpacing(.compact)
            .background(Color(.paper))
    }
}

/// The board with its details below, or beside it where the window is wide.
struct Workbench<Hero: View, Panel: View>: View {
    @Environment(\.dynamicTypeSize) private var typeSize
    @ViewBuilder let hero: Hero
    @ViewBuilder let panel: Panel

    var body: some View {
        GeometryReader { proxy in
            let isWide = proxy.size.width > proxy.size.height && proxy.size.width > 700
            let layout =
                isWide ? AnyLayout(HStackLayout(spacing: 0)) : AnyLayout(VStackLayout(spacing: 0))
            // Measured with the bar below included, so the board keeps its size when the bar grows, as
            // long as the details keep a quarter of the window.
            let window = proxy.size.height + proxy.safeAreaInsets.bottom
            let share = typeSize.isAccessibilitySize ? 0.5 : 0.6
            let height = max(window / 4, min(window * share, proxy.size.height - window / 4))
            layout {
                Capped(maxHeight: isWide ? .infinity : height) {
                    hero.frame(maxWidth: .infinity)
                }
                .layoutPriority(1)
                .dynamicTypeSize(...DynamicTypeSize.xxxLarge)
                // Details that must always show take their room from the board.
                panel
                    .frame(width: isWide ? 360 : nil)
                    .frame(maxHeight: .infinity)
            }
        }
        .background(Color(.paper))
        .foregroundStyle(Color(.ink))
    }
}

/// Offers its content at most a height and takes only the height the content uses.
private struct Capped: Layout {
    let maxHeight: Double

    func sizeThatFits(proposal: ProposedViewSize, subviews: Subviews, cache: inout ()) -> CGSize {
        subviews.first?.sizeThatFits(
            ProposedViewSize(width: proposal.width, height: min(proposal.height ?? .infinity, maxHeight))
        ) ?? .zero
    }

    func placeSubviews(in bounds: CGRect, proposal: ProposedViewSize, subviews: Subviews, cache: inout ()) {
        subviews.first?.place(at: bounds.origin, proposal: ProposedViewSize(bounds.size))
    }
}

extension View {
    func failureAlert(_ title: String, message: Binding<String?>) -> some View {
        alert(
            title,
            isPresented: Binding {
                message.wrappedValue != nil
            } set: { _ in
                message.wrappedValue = nil
            }
        ) {
        } message: {
            Text(message.wrappedValue ?? "")
        }
    }
}

/// STOP, with a loud message when the robot did not confirm it.
struct StopControl: View {
    let stop: Run.Stop
    let action: () async -> Void

    var body: some View {
        let reason: String? = if case .failed(let reason) = stop { reason } else { nil }
        if let reason {
            Label(reason, systemImage: "exclamationmark.octagon.fill")
                .font(.headline)
                .foregroundStyle(.white)
                .padding(10)
                .frame(maxWidth: .infinity)
                .background(Color(.stopFill), in: .rect(cornerRadius: 12))
                .overlay { RoundedRectangle(cornerRadius: 12).strokeBorder(Color(.ink), lineWidth: 3) }
                .accessibilityIdentifier("StopFailure")
                .onAppear { AccessibilityNotification.Announcement("STOP failed. \(reason)").post() }
        }
        Button {
            Task { await action() }
        } label: {
            Label(stop == .sending ? "STOPPING" : "STOP", systemImage: "octagon.fill")
                .font(.largeTitle.weight(.heavy))
                .foregroundStyle(.white)
                .frame(maxWidth: .infinity, minHeight: reason == nil ? 76 : 56)
        }
        .buttonStyle(.borderedProminent)
        .buttonBorderShape(.roundedRectangle(radius: 20))
        .tint(Color(.stopFill))
        .accessibilityLabel("Stop the robot")
        .accessibilityIdentifier("STOP")
    }
}

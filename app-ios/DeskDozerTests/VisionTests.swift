import CoreImage
import CoreImage.CIFilterBuiltins
import Foundation
import ImageIO
import Testing
import UniformTypeIdentifiers
import simd

@testable import DeskDozer

struct BoardRectifierTests {
    @Test(arguments: [0.5, 1, 2])
    func pixelsMatchMillimeters(pixelsPerMM: Double) throws {
        let quad = Quad(
            frontLeft: Vec(0.08, 0.86), frontRight: Vec(0.93, 0.81),
            backRight: Vec(0.79, 0.22), backLeft: Vec(0.2, 0.18))
        let map = try #require(Homography(boardTo: quad))
        let size = Vec(3000, 2250)
        let dots = (0..<40).map { Vec(40 + Double($0 % 8) * 133, 40 + Double($0 / 8) * 170) }
        let photo = try picture(size: size, color: RGB(255, 255, 255)) { canvas in
            for dot in dots {
                let circle = (0..<36).map { dot + Vec(12, 0).rotated(by: Double($0) * .pi / 18) }
                canvas.fill(circle.map { map($0) * size }, RGB(0, 0, 0))
            }
        }
        let board = PixelBuffer(try BoardRectifier.rectify(photo, corners: quad, pixelsPerMM: pixelsPerMM))
        #expect(board.width == Int(Board.width * pixelsPerMM))
        #expect(board.height == Int(Board.height * pixelsPerMM))
        for dot in dots {
            var sum = Vec.zero
            var total = 0.0
            for y in Int((dot.y - 18) * pixelsPerMM)...Int((dot.y + 18) * pixelsPerMM) {
                for x in Int((dot.x - 18) * pixelsPerMM)...Int((dot.x + 18) * pixelsPerMM) {
                    let weight = 255 - Double(board.color(at: y * board.width + x).x)
                    sum += (Vec(Double(x), Double(y)) + 0.5) * weight
                    total += weight
                }
            }
            #expect((sum / total / pixelsPerMM).distance(to: dot) < 0.5)
        }
    }

    @Test func normalizedIsUprightAndLimited() throws {
        let sideways = try picture(size: Vec(4000, 2000), color: RGB(0, 0, 0)) { canvas in
            canvas.fill(rectangle(Vec(0, 0), Vec(2000, 2000)), RGB(255, 255, 255))
        }
        let upright = try BoardRectifier.normalized(jpeg(sideways, orientation: .right))
        #expect((upright.width, upright.height) == (1500, 3000))
        let pixels = PixelBuffer(upright, maxSide: 30)
        #expect((pixels.width, pixels.height) == (15, 30))
        #expect(pixels.color(at: 0).x > 250 && pixels.color(at: 15 * 30 - 1).x < 5)
        let small = try BoardRectifier.normalized(
            jpeg(sideways.cropping(to: CGRect(x: 0, y: 0, width: 8, height: 6))!))
        #expect((small.width, small.height) == (8, 6))
    }

    @Test func badInputThrows() throws {
        #expect(throws: BoardRectifier.Failure.unreadable) { try BoardRectifier.normalized(Data([1, 2, 3])) }
        let image = try picture(size: Vec(40, 30), color: RGB(0, 0, 0)) { _ in }
        var collapsed = Quad.initial
        collapsed.frontLeft = collapsed.frontRight
        #expect(throws: BoardRectifier.Failure.unusableCorners) {
            try BoardRectifier.rectify(image, corners: collapsed, pixelsPerMM: 1)
        }
    }
}

struct MarkerDetectorTests {
    @Test(arguments: [
        RGB(1, 1, 1), RGB(1.1, 0.7, 0.4), RGB(0.8, 0.95, 1.2), RGB(0.85, 1.05, 0.9), RGB(0.45, 0.45, 0.45),
    ])
    func findsMarkersInAnyLight(light: SIMD3<Double>) throws {
        for seed in 0..<3 as Range<UInt64> {
            var scene = Scene(seed: seed)
            scene.light = light
            let quad = try #require(MarkerDetector.corners(in: scene.photoPixels()))
            #expect(scene.markerError(quad) < 4)
        }
    }

    @Test func ignoresYellowObjects() throws {
        for seed in 20..<24 as Range<UInt64> {
            var scene = Scene(seed: seed)
            scene.blocks = []
            for _ in 0..<4 { scene.add(Scene.tape) }
            scene.markers += [Vec(300, 250), Vec(650, 500)]
            let quad = try #require(MarkerDetector.corners(in: scene.photoPixels()))
            #expect(scene.markerError(quad) < 4)
        }
    }

    @Test func missingMarkersGiveNoCorners() throws {
        for count in 0..<4 {
            var scene = Scene(seed: 40 + UInt64(count))
            scene.blocks = []
            for _ in 0..<3 { scene.add(Scene.tape) }
            scene.markers.removeLast(4 - count)
            #expect(try MarkerDetector.corners(in: scene.photoPixels()) == nil)
        }
        let tiny = try picture(size: Vec(16, 16), color: RGB(200, 200, 200)) {
            $0.fill(rectangle(Vec(4, 4), Vec(10, 10)), Scene.tape)
        }
        #expect(MarkerDetector.corners(in: PixelBuffer(tiny)) == nil)
    }

    /// Brownish patches such as wood knots are paler than tape, even in dim warm light.
    @Test(arguments: [4, 3])
    func brownPatchesAreNotTape(markers: Int) throws {
        for seed in 60..<63 as Range<UInt64> {
            var scene = Scene(seed: seed)
            scene.light = RGB(0.85, 0.75, 0.55)
            scene.knots = scene.markers.map { $0 + ($0 - Board.center) * 0.12 }
            scene.markers.removeLast(4 - markers)
            let quad = try MarkerDetector.corners(in: scene.photoPixels())
            #expect(markers == 4 ? quad.map(scene.markerError) ?? .infinity < 4 : quad == nil)
        }
    }
}

struct ObjectSegmenterTests {
    @Test(arguments: [(height: 0.0, typical: 2.0), (height: 30.0, typical: 12.0)])
    func centersMeetThePositionRequirement(height: Double, typical: Double) throws {
        var errors: [Double] = []
        var found = 0
        for seed in 0..<8 as Range<UInt64> {
            let scene = Scene(seed: seed, heights: Array(repeating: height, count: 6))
            let photo = try scene.photo()
            let corners = try #require(MarkerDetector.corners(in: PixelBuffer(photo, maxSide: 800)))
            let board = try BoardRectifier.rectify(photo, corners: corners, pixelsPerMM: 1)
            let outlines = ObjectSegmenter.outlines(in: PixelBuffer(board))
            found += outlines.count
            for block in scene.blocks {
                let error = outlines.map { Polygon.centroid($0).distance(to: block.center) }.min()
                errors.append(error ?? .infinity)
                #expect(errors.last! < 30, "seed \(seed) color \(block.color)")
            }
        }
        errors.sort()
        #expect(errors[errors.count / 2] < typical)
        #expect(abs(found - errors.count) <= 2)
    }

    @Test func emptyMatHasNoObjects() throws {
        for seed in 0..<4 as Range<UInt64> {
            var scene = Scene(seed: seed)
            scene.blocks = []
            let board = try BoardRectifier.rectify(scene.photo(), corners: scene.truth, pixelsPerMM: 1)
            #expect(ObjectSegmenter.outlines(in: PixelBuffer(board)).isEmpty)
        }
    }

    /// Darker or sharper shadows than these look like a gray sheet on the mat.
    @Test(arguments: [(0.2, 10.0), (0.25, 15), (0.3, 20)])
    func castShadowsAreNotObjects(opacity: Double, blur: Double) throws {
        let blocks = [Vec(560, 300), Vec(720, 420)].map {
            Polygon.rectangle(center: $0, halfLength: 30, halfWidth: 30, heading: 0.3)
        }
        let found = try outlines { canvas in
            for block in blocks { canvas.fill(block, RGB(160, 40, 40)) }
            let oval = (0..<36).map {
                Vec(300, 250) + Vec(180 * cos(Double($0) / 5.73), 110 * sin(Double($0) / 5.73))
            }
            canvas.shadow(oval, opacity: opacity, blur: blur)
            canvas.shadow(
                Polygon.rectangle(center: Vec(1000, 500), halfLength: 300, halfWidth: 900, heading: 0.4),
                opacity: opacity, blur: blur)
        }
        #expect(found.count == 2)
        #expect(
            zip(found.map(Polygon.centroid).sorted { $0.x < $1.x }, blocks.map(Polygon.centroid)).allSatisfy {
                $0.distance(to: $1) < 4
            })
    }

    @Test func outlineFollowsTheObject() throws {
        let block = Polygon.rectangle(center: Vec(500, 400), halfLength: 60, halfWidth: 35, heading: 0.5)
        let found = try outlines { $0.fill(block, RGB(40, 90, 180)) }
        let outline = try #require(found.first)
        #expect(found.count == 1)
        #expect(abs(Polygon.area(outline) / Polygon.area(block) - 1) < 0.08)
        #expect(block.allSatisfy { Polygon.distance(outline, to: $0) < 4 })
    }

    @Test func partsOfOneObjectAreJoined() throws {
        let found = try outlines { canvas in
            canvas.fill(rectangle(Vec(300, 300), Vec(320, 400)), RGB(160, 40, 40))
            canvas.fill(rectangle(Vec(300, 380), Vec(400, 400)), RGB(160, 40, 40))
            canvas.fill(rectangle(Vec(330, 355), Vec(350, 372)), RGB(30, 30, 30))
            canvas.fill(rectangle(Vec(600, 300), Vec(640, 340)), RGB(40, 90, 180))
            canvas.fill(rectangle(Vec(643, 300), Vec(680, 340)), RGB(40, 140, 60))
            canvas.fill(rectangle(Vec(600, 500), Vec(640, 540)), RGB(40, 90, 180))
            canvas.fill(rectangle(Vec(654, 500), Vec(694, 540)), RGB(40, 140, 60))
        }
        #expect(found.count == 4)
    }

    @Test func borderStripsAndSmoothShadingAreDropped() throws {
        let found = try outlines { canvas in
            canvas.fill(rectangle(Vec(0, 0), Vec(1016, 9)), RGB(60, 40, 20))
            canvas.fill(rectangle(Vec(0, 0), Vec(9, 762)), RGB(60, 40, 20))
            canvas.shadow(
                Polygon.rectangle(center: Vec(500, 400), halfLength: 40, halfWidth: 40), opacity: 0.4)
        }
        #expect(found.isEmpty)
    }

    @Test func keepsTheLargestObjects() throws {
        let found = try outlines { canvas in
            for i in 0..<30 {
                let corner = Vec(40 + Double(i % 6) * 150, 40 + Double(i / 6) * 140)
                canvas.fill(rectangle(corner, corner + 30 + Double(i)), RGB(40, 90, 180))
            }
        }
        #expect(found.count == Board.maxObjects)
        #expect(found.map(Polygon.area) == found.map(Polygon.area).sorted(by: >))
        #expect(Polygon.area(found[0]) > 59 * 59)
    }

    private func outlines(_ draw: (Canvas) -> Void) throws -> [[Vec]] {
        let size = Vec(Board.width, Board.height)
        return ObjectSegmenter.outlines(
            in: PixelBuffer(try picture(size: size, color: RGB(205, 204, 200), draw)))
    }
}

struct ViewpointTests {
    /// One object, the outlines a segmentation gives for it and the base found from each.
    private struct Outcome {
        let block: Scene.Block
        /// The outline a perfect hosted segmentation would give.
        let exact: [Vec]
        let exactBase: [Vec]
        /// The outline found on this device.
        let found: [Vec]
        let foundBase: [Vec]

        /// Millimeters from the true center of the object.
        func error(_ outline: KeyPath<Outcome, [Vec]>) -> Double {
            Polygon.centroid(self[keyPath: outline]).distance(to: block.center)
        }
    }

    private enum Kind: CaseIterable {
        case halfPrintedSheet, sheetWithLogo, coasterWithLogo, framedSheet, twoToneBook, labeledBox
        case labeledBoxSeenFromACorner, boxWithPlainSides
    }

    /// Phones held behind the front edge of the mat, some off center and some tilted.
    private static let poses = [
        Camera(position: RGB(508, 1062, 1100), target: Board.center, roll: 0),
        Camera(position: RGB(200, 880, 820), target: Board.center + Vec(40, 30), roll: 0.12),
        Camera(position: RGB(880, 1260, 1300), target: Board.center - Vec(40, 20), roll: -0.15),
    ]

    /// Far enough apart that leaning objects do not touch.
    private static let spots = (0..<8).map { Vec(130 + Double($0 % 4) * 252, 190 + Double($0 / 4) * 380) }

    @Test func cameraIsFoundFromTheCorners() throws {
        var random = Generator(state: 7)
        for camera in Self.poses + (0..<20).map({ _ in Camera(&random) }) {
            let viewpoint = try #require(Viewpoint(corners: camera.corners, photoSize: Camera.photoSize))
            #expect(viewpoint.ground.distance(to: camera.ground) < 2)
        }
        let above = Camera(position: RGB(508, 381, 1000), target: Board.center, roll: 0.3)
        let viewpoint = try #require(Viewpoint(corners: above.corners, photoSize: Camera.photoSize))
        #expect(viewpoint.ground.distance(to: above.ground) < 2)
    }

    @Test func collapsedCornersGiveNoViewpoint() {
        var collapsed = Quad.initial
        collapsed.frontLeft = collapsed.frontRight
        #expect(Viewpoint(corners: collapsed, photoSize: Camera.photoSize) == nil)
    }

    @Test func basesOfTallObjectsAreExact() throws {
        for (index, camera) in Self.poses.prefix(2).enumerated() {
            var random = Generator(state: UInt64(index))
            var scene = Scene(seed: UInt64(index), heights: [], camera: camera)
            scene.blocks = zip(Self.spots, [20.0, 40, 60, 40, 20, 60, 40, 60]).enumerated().map {
                Self.solid(at: $1.0, height: $1.1, round: $0 % 3 == 0, camera: camera, &random)
            }
            for outcome in try outcomes(scene, onDevice: false) {
                // Short objects near the camera barely lean, so their outline may be kept.
                #expect(outcome.error(\.exactBase) < (outcome.block.height < 30 ? 5 : 2))
                if outcome.block.height > 30 {
                    #expect(
                        abs(Polygon.area(outcome.exactBase) / Polygon.area(outcome.block.outline) - 1) < 0.05)
                }
            }
        }
    }

    @Test func printedTopsAndPlainSides() throws {
        let camera = Self.poses[1]
        var random = Generator(state: 10)
        var scene = Scene(seed: 10, heights: [], camera: camera)
        scene.blocks = zip(Self.spots, Kind.allCases).map {
            Self.printed($1, at: $0, camera: camera, &random)
        }
        for (kind, outcome) in zip(Kind.allCases, try outcomes(scene, onDevice: false)) {
            switch kind {
            case .labeledBoxSeenFromACorner: #expect(outcome.error(\.exactBase) < 3)
            case .boxWithPlainSides: #expect(outcome.exactBase == outcome.exact)
            default: #expect(outcome.error(\.exactBase) <= outcome.error(\.exact) + 5)
            }
        }
    }

    /// Sheets printed on the half toward the camera, turned to every heading.
    @Test func halfPrintedSheetsAtEveryHeading() throws {
        let camera = Self.poses[0]
        let viewpoint = try #require(Viewpoint(corners: camera.corners, photoSize: Camera.photoSize))
        let sheets = (0..<12).map { index in
            let center = Vec(110 + Double(index % 4) * 265, 120 + Double(index / 4) * 260)
            let toward = camera.ground - center
            let heading = atan2(toward.y, toward.x) + (Double(index) / 11 - 0.5) * 1.6
            func placed(_ a: Vec, _ b: Vec) -> [Vec] {
                rectangle(a, b).map { center + $0.rotated(by: heading) }
            }
            return [
                Scene.Block(
                    outline: placed(Vec(-70, -50), Vec(70, 50)), color: RGB(244, 243, 238), height: 0),
                Scene.Block(outline: placed(Vec(0, -50), Vec(70, 50)), color: RGB(40, 44, 60), height: 0),
            ]
        }
        let board = try Self.board(sheets.flatMap { $0 }, camera: camera)
        for sheet in sheets.map(\.[0].outline) {
            #expect(viewpoint.footprint(of: sheet, in: board) == sheet)
        }
    }

    /// A dark label on a tall box still lets its base be found, but a sheet with dark edges and blocks of
    /// print is too unlike a box to be moved.
    @Test func mostOfTheObjectMustFit() throws {
        let camera = Self.poses[0]
        let viewpoint = try #require(Viewpoint(corners: camera.corners, photoSize: Camera.photoSize))
        func placed(_ center: Vec) -> (Vec, Vec) -> [Vec] {
            let toward = camera.ground - center
            return { rectangle($0, $1).map { center + $0.rotated(by: atan2(toward.y, toward.x) + .pi / 4) } }
        }
        let (box, sheet) = (placed(Vec(300, 300)), placed(Vec(700, 300)))
        var tall = Scene.Block(outline: box(Vec(-40, -35), Vec(40, 35)), color: RGB(196, 44, 40), height: 60)
        tall.print = box(Vec(-13, -13), Vec(13, 13))
        let paper = Scene.Block(
            outline: sheet(Vec(-70, -50), Vec(70, 50)), color: RGB(244, 243, 238), height: 0)
        // Dark edges where the near sides of a box would show, and a block of print in the middle.
        let marks = [
            (Vec(50, -50), Vec(70, 50)), (Vec(-70, -50), Vec(70, -30)), (Vec(-45, -15), Vec(25, 25)),
        ]
        let ink = marks.map { Scene.Block(outline: sheet($0, $1), color: RGB(40, 44, 60), height: 0) }
        let board = try Self.board([tall, paper] + ink, camera: camera)
        let exact = Polygon.convexHull(tall.outline + tall.outline.map { camera.onMat($0, height: 60) })
        #expect(Polygon.centroid(viewpoint.footprint(of: exact, in: board)).distance(to: tall.center) < 3)
        #expect(viewpoint.footprint(of: paper.outline, in: board) == paper.outline)
    }

    /// A photo taken straight down shows no sides of a box right below the camera, so a dark band printed
    /// along its near edges must not move it.
    @Test func boxRightBelowTheCamera() throws {
        let camera = Camera(position: RGB(508, 381, 1000), target: Board.center, roll: 0.3)
        let viewpoint = try #require(Viewpoint(corners: camera.corners, photoSize: Camera.photoSize))
        let center = camera.ground + Vec(30, 25)
        let outline = rectangle(center - Vec(40, 35), center + Vec(40, 35))
        var box = Scene.Block(outline: outline, color: RGB(40, 44, 60), height: 60)
        box.print = rectangle(center - Vec(22, 20), center + Vec(40, 35))
        box.ink = RGB(244, 243, 238)
        let board = try Self.board([box], camera: camera)
        let exact = Polygon.convexHull(box.outline + box.outline.map { camera.onMat($0, height: 60) })
        #expect(viewpoint.footprint(of: exact, in: board) == exact)
    }

    /// The whole flow on this device, where the robot pushes the base and the screen shows the whole object.
    @MainActor @Test func sessionFindsBases() async throws {
        let camera = Self.poses[1]
        var random = Generator(state: 3)
        var scene = Scene(seed: 3, heights: [], camera: camera)
        let tall = Self.solid(at: Self.spots[0], height: 60, round: false, camera: camera, &random)
        let kinds: [Kind] = [.halfPrintedSheet, .coasterWithLogo, .labeledBoxSeenFromACorner, .sheetWithLogo]
        scene.blocks =
            [tall, Self.solid(at: Self.spots[2], height: 40, round: true, camera: camera, &random)]
            + zip([1, 3, 5, 6], kinds).map { Self.printed($1, at: Self.spots[$0], camera: camera, &random) }
        let session = Session()
        try await session.open(try jpeg(scene.photo()))
        try await session.flatten(key: "")
        #expect(session.objects.count == scene.blocks.count)
        let nearest = try scene.blocks.map { block in
            try #require(
                session.objects.min {
                    $0.center.distance(to: block.center) < $1.center.distance(to: block.center)
                })
        }
        for (block, object) in zip(scene.blocks, nearest) {
            #expect(object.center.distance(to: block.center) < (block.height == 0 ? 5 : 10))
        }
        let piece = try #require(session.pieces[nearest[0].outline])
        for corner in tall.outline + tall.outline.map({ camera.onMat($0, height: tall.height) }) {
            #expect(piece.frame.insetBy(dx: -4, dy: -4).contains(CGPoint(x: corner.x, y: corner.y)))
        }
    }

    /// Run with DESKDOZER_BENCHMARK set, or TEST_RUNNER_DESKDOZER_BENCHMARK through xcodebuild.
    @Test(.enabled(if: ProcessInfo.processInfo.environment["DESKDOZER_BENCHMARK"] != nil))
    func benchmark() throws {
        var random = Generator(state: 99)
        var mixed: [Outcome] = []
        var prints: [Kind: [Outcome]] = [:]
        // Its own numbers, so that the other objects stay the same as in earlier runs.
        var softRandom = Generator(state: 5)
        var soft: [Outcome] = []
        for x in [150.0, 508, 870] {
            for behind in [100.0, 300, 500] {
                for height in [800.0, 1050, 1300] {
                    let camera = Camera(
                        position: RGB(x, Board.height + behind, height),
                        target: Board.center + Vec(random.value(-60...60), random.value(-40...40)),
                        roll: random.value(-0.15...0.15))
                    for _ in 0..<2 {
                        let seed = random.next()
                        let heights = (0..<6).map { [0.0, 20, 40, 60, 100][(Int(seed % 5) + $0) % 5] }
                        mixed += try outcomes(Scene(seed: seed, heights: heights, camera: camera))
                    }
                    var scene = Scene(seed: random.next(), heights: [], camera: camera)
                    let kinds = Kind.allCases.shuffled(using: &random)
                    scene.blocks = zip(Self.spots.shuffled(using: &random), kinds).map {
                        Self.printed(
                            $1, at: $0 + Vec(random.value(-30...30), random.value(-30...30)),
                            camera: camera, &random)
                    }
                    for (kind, outcome) in zip(kinds, try outcomes(scene)) {
                        prints[kind, default: []].append(outcome)
                    }
                    // Sides nearly as bright as the top, as under soft light, are only reported.
                    scene.blocks = Self.spots.enumerated().map {
                        var block = Self.solid(
                            at: $1, height: [20.0, 40, 60][$0 % 3], round: $0 % 2 == 0, camera: camera,
                            &softRandom)
                        block.shade = 0.9
                        return block
                    }
                    soft += try outcomes(scene)
                }
            }
        }
        report(mixed, "Mixed")
        for kind in Kind.allCases { report(prints[kind] ?? [], "\(kind)") }
        report(soft, "Soft light")
        let required = mixed.filter { $0.block.height <= 60 }
        for (name, base) in [("Found", \Outcome.foundBase), ("Exact", \.exactBase)] {
            func share(_ group: [Outcome]) -> Double {
                Double(group.filter { $0.error(base) <= 30 }.count) / Double(group.count)
            }
            let tallest = required.filter { $0.block.height == 60 }
            print(
                String(
                    format: "\(name) bases within 30 mm, up to 60 mm %.1f%%, at 60 mm alone %.1f%%.",
                    share(required) * 100, share(tallest) * 100))
            #expect(share(required) >= 0.95)
        }
        for outcome in mixed + prints.values.joined() where outcome.block.height < 30 {
            #expect(outcome.error(\.foundBase) <= outcome.error(\.found) + 5)
            #expect(outcome.error(\.exactBase) <= outcome.error(\.exact) + 5)
        }
    }

    /// Without the slow pass on this device, the found outline is the exact one.
    private func outcomes(_ scene: Scene, onDevice: Bool = true) throws -> [Outcome] {
        let photo = try scene.photo()
        // The marker tests cover the rare photos where tall objects hide a marker.
        let corners = MarkerDetector.corners(in: PixelBuffer(photo, maxSide: 800)) ?? scene.truth
        let viewpoint = try #require(
            Viewpoint(corners: corners, photoSize: CGSize(width: photo.width, height: photo.height)))
        let board = PixelBuffer(try BoardRectifier.rectify(photo, corners: corners, pixelsPerMM: 1))
        let found = onDevice ? ObjectSegmenter.outlines(in: board) : nil
        return try scene.blocks.map { block in
            let exact = Polygon.convexHull(
                block.outline + block.outline.map { scene.camera.onMat($0, height: block.height) })
            let middle = Polygon.centroid(exact)
            let nearest = try #require(
                (found ?? [exact]).min {
                    Polygon.centroid($0).distance(to: middle) < Polygon.centroid($1).distance(to: middle)
                })
            return Outcome(
                block: block, exact: exact, exactBase: viewpoint.footprint(of: exact, in: board),
                found: nearest,
                foundBase: viewpoint.footprint(of: nearest, in: board))
        }
    }

    /// Prints the spread of errors for each height before and after finding the base.
    private func report(_ outcomes: [Outcome], _ name: String) {
        for height in Set(outcomes.map(\.block.height)).sorted() {
            let group = outcomes.filter { $0.block.height == height }
            func spread(_ title: String, _ outline: KeyPath<Outcome, [Vec]>) -> String {
                let sorted = group.map { $0.error(outline) }.sorted()
                let values = [sorted[sorted.count / 2], sorted[sorted.count * 95 / 100], sorted.last!]
                let over = sorted.filter { $0 > 30 }.count
                return String(
                    format: "\(title) median %.1f, 95th %.1f, max %.1f, over 30 mm \(over).",
                    arguments: values)
            }
            print(
                "\(name), \(Int(height)) mm, \(group.count) objects.", spread("Found", \.found),
                spread("Its base", \.foundBase), spread("Exact", \.exact), spread("Its base", \.exactBase))
        }
    }

    /// A box turned so that the camera sees two of its sides, or a round object.
    private static func solid(
        at center: Vec, height: Double, round: Bool, camera: Camera, _ random: inout Generator
    ) -> Scene.Block {
        let colors = [RGB(196, 44, 40), RGB(36, 84, 180), RGB(214, 176, 128), RGB(48, 140, 70)]
        let toward = camera.ground - center
        let outline =
            round
            ? circle(center, radius: random.value(28...40))
            : Polygon.rectangle(
                center: center, halfLength: random.value(25...45), halfWidth: random.value(20...35),
                heading: atan2(toward.y, toward.x) + .pi / 4 + random.value(-0.25...0.25))
        return Scene.Block(outline: outline, color: colors[Int(height) / 20 % 4], height: height)
    }

    private static func printed(
        _ kind: Kind, at center: Vec, camera: Camera, _ random: inout Generator
    ) -> Scene.Block {
        let toward = camera.ground - center
        let heading =
            switch kind {
            case .halfPrintedSheet: atan2(toward.y, toward.x) + random.value(-0.8...0.8)
            case .labeledBoxSeenFromACorner: atan2(toward.y, toward.x) + .pi / 4 + random.value(-0.25...0.25)
            default: random.value(0...2 * .pi)
            }
        func placed(_ a: Vec, _ b: Vec) -> [Vec] { rectangle(a, b).map { center + $0.rotated(by: heading) } }
        let (paper, ink) = (RGB(244, 243, 238), RGB(40, 44, 60))
        let sheet = placed(Vec(-70, -50), Vec(70, 50))
        var block: Scene.Block
        switch kind {
        case .halfPrintedSheet:
            block = Scene.Block(
                outline: sheet, color: paper, height: 0, print: placed(Vec(0, -50), Vec(70, 50)))
        case .sheetWithLogo:
            block = Scene.Block(
                outline: sheet, color: paper, height: 0, print: placed(Vec(-50, -40), Vec(10, 40)))
        case .coasterWithLogo:
            block = Scene.Block(
                outline: circle(center, radius: 45), color: RGB(235, 230, 220), height: 0,
                print: placed(Vec(-15, -15), Vec(15, 15)))
        case .framedSheet:
            block = Scene.Block(
                outline: sheet, color: ink, height: 0, print: placed(Vec(-58, -38), Vec(58, 38)))
            block.ink = paper
        case .twoToneBook:
            block = Scene.Block(
                outline: placed(Vec(-75, -50), Vec(75, 50)), color: RGB(30, 70, 140), height: 25,
                print: placed(Vec(-60, -40), Vec(0, 40)))
            block.ink = RGB(240, 200, 60)
        case .labeledBox, .labeledBoxSeenFromACorner:
            block = Scene.Block(
                outline: placed(Vec(-30, -30), Vec(30, 30)), color: RGB(200, 60, 50), height: 40,
                print: placed(Vec(-15, -15), Vec(15, 15)))
            block.ink = paper
        case .boxWithPlainSides:
            block = Scene.Block(
                outline: placed(Vec(-35, -30), Vec(35, 30)), color: RGB(36, 84, 180), height: 60)
            block.shade = 1
        }
        return block
    }

    /// The board as the rectified photo shows it, without noise.
    private static func board(_ blocks: [Scene.Block], camera: Camera) throws -> PixelBuffer {
        let picture = try picture(size: Vec(Board.width, Board.height), color: RGB(206, 205, 200)) { canvas in
            for block in blocks {
                let top = block.outline.map { camera.onMat($0, height: block.height) }
                for i in block.outline.indices {
                    let next = (i + 1) % block.outline.count
                    let (a, b) = (block.outline[i], block.outline[next])
                    var normal = simd_normalize(Vec(b.y - a.y, a.x - b.x))
                    if simd_dot(normal, a - block.center) < 0 { normal = -normal }
                    guard block.height > 0, simd_dot(normal, camera.ground - a) > 0 else { continue }
                    canvas.fill([a, b, top[next], top[i]], block.color * (block.shade ?? 0.7))
                }
                canvas.fill(top, block.color)
                if !block.print.isEmpty {
                    canvas.fill(block.print.map { camera.onMat($0, height: block.height) }, block.ink)
                }
            }
        }
        return PixelBuffer(picture)
    }

    private static func circle(_ center: Vec, radius: Double) -> [Vec] {
        (0..<24).map { center + Vec(radius, 0).rotated(by: Double($0) * .pi / 12) }
    }
}

struct SegmentationServiceTests {
    @Test func readsWorkflowReplies() async throws {
        let reply = """
            [{"outputs": [{"result": {"image": {"width": 508, "height": 381}, "predictions": [
              {"confidence": 0.9, "points": [{"x": 100, "y": 100}, {"x": 150, "y": 100},
                {"x": 150, "y": 150}, {"x": 125, "y": 125}, {"x": 100, "y": 150}]},
              {"confidence": 0.4, "points": [{"x": 101, "y": 100}, {"x": 150, "y": 100}, {"x": 125, "y": 152}]},
              {"points": [{"x": 2, "y": 2}, {"x": 3, "y": 2}, {"x": 3, "y": 3}]},
              {"points": [{"x": 0, "y": 0}, {"x": 508, "y": 0}, {"x": 508, "y": 381}, {"x": 0, "y": 381}]}
            ]}}]}]
            """
        let outlines = try await outlines(status: 200, reply: reply)
        let expected = [Vec(200, 200), Vec(300, 200), Vec(300, 300), Vec(200, 300)]
        #expect(outlines.map { Set($0) } == [Set(expected)])
    }

    @Test func readsMaskReplies() async throws {
        let reply = """
            {"prompt_results": [{"predictions": [
              {"confidence": 0.8, "masks": [[[100, 100], [150, 100], [150, 150], [100, 150]],
                [{"x": 300, "y": 300}, {"x": 400, "y": 300}, {"x": 400, "y": 400}, {"x": 300, "y": 400}]]},
              {"confidence": 0.8, "masks": [[[0.5, 0.1], [0.6, 0.1], [0.6, 0.2]], [], [[1, "a"]], 7]},
              {"confidence": 0.8, "masks": [[[-900, -900], [5000, -900], [5000, -800]]]}
            ]}]}
            """
        let centers = try await outlines(status: 200, reply: reply).map(Polygon.centroid)
        #expect(centers.count == 3)
        #expect(
            zip(centers, [Vec(350, 350), Vec(576, 102), Vec(125, 125)]).allSatisfy { $0.distance(to: $1) < 1 }
        )
    }

    @Test func noObjectsIsAnEmptyAnswer() async throws {
        #expect(try await outlines(status: 200, reply: #"{"predictions": []}"#).isEmpty)
    }

    @Test func dropsCornerMarkers() async throws {
        let board = try picture(size: Vec(Board.width, Board.height), color: RGB(205, 204, 200)) {
            $0.fill(rectangle(Vec(0, 0), Vec(30, 30)), Scene.tape)
        }
        let reply =
            #"{"predictions": [{"masks": [[[0, 0], [30, 0], [30, 30], [0, 30]], "#
            + "[[986, 0], [1016, 0], [1016, 30], [986, 30]]]}]}"
        let centers = try await outlines(status: 200, reply: reply, board: board).map(Polygon.centroid)
        #expect(centers.count == 1 && centers[0].x > 900)
    }

    @Test(arguments: [
        (200, "oops", SegmentationService.Failure.unreadableReply),
        (200, "{}", .unreadableReply),
        (200, #"{"type": "predictions"}"#, .unreadableReply),
        (
            200, String(repeating: "[", count: 600) + "1" + String(repeating: "]", count: 600),
            .unreadableReply
        ),
        (401, "{}", .rejectedKey),
        (403, "", .rejectedKey),
        (500, "", .rejected(status: 500, reason: nil)),
        (413, #"{"message": ""}"#, .rejected(status: 413, reason: nil)),
        (422, #"{"error": "Too big."}"#, .rejected(status: 422, reason: "Too big.")),
        (422, #"{"error": {"message": "Too big."}}"#, .rejected(status: 422, reason: "Too big.")),
        (429, #"{"message": "Slow down."}"#, .rejected(status: 429, reason: "Slow down.")),
        (0, "", .unreachable),
    ])
    func failuresAreClear(status: Int, reply: String, failure: SegmentationService.Failure) async throws {
        await #expect(throws: failure) { try await outlines(status: status, reply: reply) }
        #expect(failure.localizedDescription.contains("segmentation service"))
    }

    private func outlines(status: Int, reply: String, board: CGImage? = nil) async throws -> [[Vec]] {
        let configuration = URLSessionConfiguration.ephemeral
        configuration.protocolClasses = [CannedReply.self]
        let size = Vec(Board.width, Board.height)
        let board = try board ?? picture(size: size, color: RGB(205, 204, 200)) { _ in }
        return try await SegmentationService(session: URLSession(configuration: configuration))
            .outlines(in: board, key: "\(status) \(reply)")
    }
}

/// Answers with the status and body found in the key, and fails requests that the endpoint would not accept.
private final class CannedReply: URLProtocol {
    override class func canInit(with request: URLRequest) -> Bool { true }

    override class func canonicalRequest(for request: URLRequest) -> URLRequest { request }

    override func startLoading() {
        let url = request.url!
        let key = URLComponents(url: url, resolvingAgainstBaseURL: false)?.queryItems?.first?.value ?? ""
        let parts = key.split(separator: " ", maxSplits: 1, omittingEmptySubsequences: false)
        guard url.absoluteString.hasPrefix("https://serverless.roboflow.com/sam3/concept_segment?api_key="),
            request.httpMethod == "POST", hasImage, let status = Int(parts[0]), status > 0
        else {
            client?.urlProtocol(self, didFailWithError: URLError(.notConnectedToInternet))
            return
        }
        let response = HTTPURLResponse(url: url, statusCode: status, httpVersion: nil, headerFields: nil)!
        client?.urlProtocol(self, didReceive: response, cacheStoragePolicy: .notAllowed)
        client?.urlProtocol(self, didLoad: Data(parts[1].utf8))
        client?.urlProtocolDidFinishLoading(self)
    }

    override func stopLoading() {}

    private var hasImage: Bool {
        guard let stream = request.httpBodyStream else { return false }
        stream.open()
        defer { stream.close() }
        let body = try? JSONSerialization.jsonObject(with: stream) as? [String: Any]
        let value = (body?["image"] as? [String: String])?["value"]
        return body?["format"] as? String == "polygon" && Data(base64Encoded: value ?? "").map(isJPEG) == true
    }

    private func isJPEG(_ data: Data) -> Bool { data.starts(with: [0xFF, 0xD8]) }
}

private typealias RGB = SIMD3<Double>

private struct Canvas {
    let context: CGContext

    func fill(_ points: [Vec], _ color: RGB) {
        let color = color / 255
        context.setFillColor(CGColor(srgbRed: color.x, green: color.y, blue: color.z, alpha: 1))
        context.addLines(between: points.map { CGPoint(x: $0.x, y: $0.y) })
        context.fillPath()
    }

    func shadow(_ points: [Vec], opacity: Double, blur: Double = 40) {
        context.saveGState()
        // Drawn off the picture so that only the shadow shows.
        context.setShadow(
            offset: CGSize(width: 10_000, height: 0), blur: blur, color: CGColor(gray: 0, alpha: opacity))
        fill(points.map { $0 - Vec(10_000, 0) }, RGB(0, 0, 0))
        context.restoreGState()
    }
}

private func rectangle(_ a: Vec, _ b: Vec) -> [Vec] { [a, Vec(b.x, a.y), b, Vec(a.x, b.y)] }

/// Draws with y pointing down.
private func picture(size: Vec, color: RGB, _ draw: (Canvas) -> Void) throws -> CGImage {
    let context = try #require(
        CGContext(
            data: nil, width: Int(size.x), height: Int(size.y), bitsPerComponent: 8, bytesPerRow: 0,
            space: CGColorSpace(name: CGColorSpace.sRGB)!,
            bitmapInfo: CGImageAlphaInfo.noneSkipLast.rawValue))
    context.translateBy(x: 0, y: size.y)
    context.scaleBy(x: 1, y: -1)
    let canvas = Canvas(context: context)
    canvas.fill(rectangle(.zero, size), color)
    draw(canvas)
    return try #require(context.makeImage())
}

private func jpeg(_ image: CGImage, orientation: CGImagePropertyOrientation = .up) throws -> Data {
    let data = NSMutableData()
    let destination = try #require(
        CGImageDestinationCreateWithData(data, UTType.jpeg.identifier as CFString, 1, nil))
    let options: [CFString: Any] = [
        kCGImageDestinationLossyCompressionQuality: 0.85,
        kCGImagePropertyOrientation: orientation.rawValue,
    ]
    CGImageDestinationAddImage(destination, image, options as CFDictionary)
    #expect(CGImageDestinationFinalize(destination))
    return data as Data
}

private struct Generator: RandomNumberGenerator {
    var state: UInt64

    mutating func next() -> UInt64 {
        state &+= 0x9E37_79B9_7F4A_7C15
        var z = (state ^ (state >> 30)) &* 0xBF58_476D_1CE4_E5B9
        z = (z ^ (z >> 27)) &* 0x94D0_49BB_1331_11EB
        return z ^ (z >> 31)
    }

    mutating func value(_ range: ClosedRange<Double>) -> Double { .random(in: range, using: &self) }
}

/// Pinhole phone camera with z up.
private struct Camera {
    static let size = Vec(2000, 1500)
    static let photoSize = CGSize(width: size.x, height: size.y)
    let position: RGB
    private let forward: RGB
    private let right: RGB
    private let down: RGB
    private let focal: Double

    /// At least 1 m above the mat.
    init(_ random: inout Generator) {
        self.init(
            position: SIMD3(
                Board.center.x + random.value(-200...200), Board.center.y + random.value(0...650),
                random.value(1000...1250)),
            target: Vec(Board.center.x + random.value(-30...30), Board.center.y + random.value(-10...40)),
            roll: random.value(-0.12...0.12), focal: random.value(1380...1500))
    }

    /// Without a focal length the mat fills the photo.
    init(position: RGB, target: Vec, roll: Double, focal: Double? = nil) {
        let forward = simd_normalize(SIMD3(target, 0) - position)
        let level = simd_normalize(SIMD3(1, 0, 0) - forward * forward.x)
        let below = simd_normalize(SIMD3(0, 1, 0) - forward * forward.y - level * level.y)
        let (right, down) = (level * cos(roll) + below * sin(roll), below * cos(roll) - level * sin(roll))
        let corners = [Vec.zero, Vec(Board.width, 0), Vec(Board.width, Board.height), Vec(0, Board.height)]
        let spread = corners.map { corner in
            let ray = SIMD3(corner, 0) - position
            return simd_abs(Vec(simd_dot(ray, right), simd_dot(ray, down)) / simd_dot(ray, forward))
        }
        (self.position, self.forward, self.right, self.down) = (position, forward, right, down)
        self.focal = focal ?? spread.map { (Self.size * 0.46 / $0).min() }.min()!
    }

    func pixel(_ point: Vec, height: Double = 0) -> Vec {
        let ray = SIMD3(point, height) - position
        return Self.size / 2 + Vec(simd_dot(ray, right), simd_dot(ray, down)) * focal / simd_dot(ray, forward)
    }

    var ground: Vec { Vec(position.x, position.y) }

    var corners: Quad {
        let corners = [
            Vec(0, Board.height), Vec(Board.width, Board.height), Vec(Board.width, 0), .zero,
        ].map { pixel($0) / Self.size }
        return Quad(
            frontLeft: corners[0], frontRight: corners[1], backRight: corners[2], backLeft: corners[3])
    }

    /// Where the camera sees a point at this height on the mat.
    func onMat(_ point: Vec, height: Double) -> Vec {
        ground + (point - ground) * position.z / (position.z - height)
    }

    func distance(to point: Vec) -> Double { simd_distance(position, SIMD3(point, 0)) }
}

/// Photo of a gridded mat with tape corners, blocks with soft shadows, uneven light and noise.
private struct Scene {
    struct Block {
        let outline: [Vec]
        let color: RGB
        let height: Double
        /// Drawn on the top.
        var print: [Vec] = []
        var ink = RGB(40, 44, 60)
        /// How bright the sides are next to the top, set by the light when nil.
        var shade: Double?

        var center: Vec { Polygon.centroid(outline) }
    }

    static let tape = RGB(232, 196, 36)
    private static let knot = RGB(196, 150, 74)
    private static let colors = [
        RGB(248, 248, 245), RGB(28, 28, 30), RGB(176, 124, 74), RGB(214, 176, 128), RGB(120, 78, 48),
        RGB(196, 44, 40), RGB(36, 84, 180), RGB(48, 140, 70), RGB(90, 90, 94), RGB(230, 110, 40), tape,
    ]
    private static let mats = [
        RGB(206, 205, 200), RGB(190, 192, 196), RGB(214, 206, 190), RGB(150, 152, 150),
    ]
    private static let lights = [RGB(1, 1, 1), RGB(1.05, 0.95, 0.78), RGB(0.9, 0.97, 1.06)]

    var blocks: [Block] = []
    var markers = [.zero, Vec(Board.width, 0), Vec(Board.width, Board.height), Vec(0, Board.height)]
    var knots: [Vec] = []
    var light: RGB
    private var random: Generator
    let camera: Camera
    private let mat: RGB

    /// Heights in millimeters, one block each. Without a camera one is drawn at random.
    init(seed: UInt64, heights: [Double] = Array(repeating: 30, count: 6), camera: Camera? = nil) {
        random = Generator(state: seed)
        self.camera = camera ?? Camera(&random)
        mat = Self.mats.randomElement(using: &random)!
        light = Self.lights.randomElement(using: &random)!
        for (color, height) in zip(Self.colors.shuffled(using: &random), heights) {
            add(color, height: height)
        }
    }

    var truth: Quad { camera.corners }

    /// Largest distance in pixels of the full photo.
    func markerError(_ quad: Quad) -> Double {
        zip(quad.corners, truth.corners).map { ($0 * Camera.size).distance(to: $1 * Camera.size) }.max()!
    }

    mutating func add(_ color: RGB, height: Double = 30) {
        var center = Vec.zero
        repeat {
            center = Vec(random.value(90...Board.width - 90), random.value(90...Board.height - 90))
        } while blocks.contains { $0.center.distance(to: center) < 150 }
        let round = (0..<24).map { center + Vec(30, 0).rotated(by: Double($0) * .pi / 12) }
        let square = Polygon.rectangle(
            center: center, halfLength: random.value(20...40), halfWidth: random.value(15...32),
            heading: random.value(0...2 * .pi))
        blocks.append(
            Block(outline: Bool.random(using: &random) ? round : square, color: color, height: height))
    }

    func photoPixels() throws -> PixelBuffer { PixelBuffer(try photo(), maxSide: 800) }

    func photo() throws -> CGImage {
        var random = random
        let clean = try picture(size: Camera.size, color: RGB(110, 84, 62)) { draw(on: $0, &random) }
        return try BoardRectifier.normalized(jpeg(exposed(clean, &random)))
    }

    private func draw(on canvas: Canvas, _ random: inout Generator) {
        func ground(_ points: [Vec]) -> [Vec] { points.map { camera.pixel($0) } }
        canvas.fill(
            ground(Polygon.rectangle(center: Board.center, halfLength: 600, halfWidth: 460)), mat)
        for x in stride(from: 100, to: Board.width, by: 100) {
            canvas.fill(ground(rectangle(Vec(x - 1.5, 0), Vec(x + 1.5, Board.height))), mat * 0.6)
        }
        for y in stride(from: 100, to: Board.height, by: 100) {
            canvas.fill(ground(rectangle(Vec(0, y - 3), Vec(Board.width, y + 3))), RGB(40, 40, 40))
        }
        for (center, color) in markers.map({ ($0, Self.tape) }) + knots.map({ ($0, Self.knot) }) {
            let piece = Polygon.rectangle(
                center: center, halfLength: random.value(13...16), halfWidth: random.value(11...14),
                heading: random.value(0...3))
            canvas.fill(ground(piece), color * random.value(0.92...1.05))
        }
        for block in blocks.sorted(by: { camera.distance(to: $0.center) > camera.distance(to: $1.center) }) {
            let base = ground(block.outline)
            let top = block.outline.map { camera.pixel($0, height: block.height) }
            // Taller blocks cast longer shadows.
            canvas.shadow(base.map { $0 + Vec(14, 10) * block.height / 30 }, opacity: 0.35)
            canvas.fill(base, block.color)
            for i in base.indices {
                let next = (i + 1) % base.count
                let (a, b) = (block.outline[i], block.outline[next])
                var normal = simd_normalize(Vec(b.y - a.y, a.x - b.x))
                if simd_dot(normal, a - block.center) < 0 { normal = -normal }
                // Only faces toward the camera show, lit from the back left.
                guard simd_dot(normal, camera.ground - a) > 0 else { continue }
                let shade = block.shade ?? 0.7 + 0.12 * simd_dot(normal, Vec(-0.6, -0.8))
                canvas.fill([base[i], base[next], top[next], top[i]], block.color * shade)
            }
            canvas.fill(top, block.color)
            if !block.print.isEmpty {
                canvas.fill(block.print.map { camera.pixel($0, height: block.height) }, block.ink)
            }
        }
        let shade = [CGColor(gray: 0, alpha: 0), CGColor(gray: 0, alpha: 0.28)] as CFArray
        let gradient = CGGradient(colorsSpace: nil, colors: shade, locations: [0, 1])!
        let middle = CGPoint(x: Camera.size.x / 2, y: Camera.size.y / 2)
        canvas.context.drawRadialGradient(
            gradient, startCenter: middle, startRadius: 300, endCenter: middle, endRadius: 1250,
            options: .drawsAfterEndLocation)
        canvas.context.drawLinearGradient(
            gradient, start: CGPoint(x: random.value(0...Camera.size.x), y: 0),
            end: CGPoint(x: random.value(0...Camera.size.x), y: Camera.size.y),
            options: [.drawsBeforeStartLocation, .drawsAfterEndLocation])
    }

    private func exposed(_ image: CGImage, _ random: inout Generator) throws -> CGImage {
        let noise = 18 / 255.0
        let grain = CIFilter.colorMatrix()
        grain.inputImage = CIFilter.randomGenerator().outputImage?
            .settingAlphaOne(in: .infinite)
            .transformed(by: .init(translationX: random.value(-9000...0).rounded(), y: 0))
        grain.rVector = CIVector(x: noise, y: 0, z: 0, w: 0)
        grain.gVector = CIVector(x: 0, y: noise, z: 0, w: 0)
        grain.bVector = CIVector(x: 0, y: 0, z: noise, w: 0)
        grain.aVector = CIVector(x: 0, y: 0, z: 0, w: 0)
        grain.biasVector = CIVector(x: -noise / 2, y: -noise / 2, z: -noise / 2, w: 1)
        let lit = CIFilter.colorMatrix()
        lit.inputImage = CIImage(cgImage: image)
        lit.rVector = CIVector(x: light.x, y: 0, z: 0, w: 0)
        lit.gVector = CIVector(x: 0, y: light.y, z: 0, w: 0)
        lit.bVector = CIVector(x: 0, y: 0, z: light.z, w: 0)
        let sum = CIFilter.additionCompositing()
        sum.inputImage = grain.outputImage
        sum.backgroundImage = lit.outputImage
        let frame = CGRect(x: 0, y: 0, width: image.width, height: image.height)
        let context = CIContext(options: [.workingColorSpace: NSNull()])
        return try #require(sum.outputImage.flatMap { context.createCGImage($0, from: frame) })
    }
}

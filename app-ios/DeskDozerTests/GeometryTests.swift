import Testing

@testable import DeskDozer

struct GeometryTests {
    @Test func homographyMapsBoardCornersToMarkers() throws {
        let quad = Quad(
            frontLeft: Vec(0.08, 0.86), frontRight: Vec(0.93, 0.81),
            backRight: Vec(0.79, 0.22), backLeft: Vec(0.2, 0.18))
        let map = try #require(Homography(boardTo: quad))
        #expect(map(Vec(0, Board.height)).distance(to: quad.frontLeft) < 1e-9)
        #expect(map(Vec(Board.width, Board.height)).distance(to: quad.frontRight) < 1e-9)
        #expect(map(Vec(Board.width, 0)).distance(to: quad.backRight) < 1e-9)
        #expect(map(.zero).distance(to: quad.backLeft) < 1e-9)
        #expect(map.inverse(map(Vec(300, 500))).distance(to: Vec(300, 500)) < 1e-6)
    }

    @Test func quadRejectsMirroredAndCollapsedCorners() {
        let quad = Quad.initial
        #expect(quad.isUsable(aspect: 1))
        var mirrored = quad
        swap(&mirrored.frontLeft, &mirrored.frontRight)
        #expect(!mirrored.isUsable(aspect: 1))
        var collapsed = quad
        collapsed.frontLeft = quad.frontRight
        #expect(!collapsed.isUsable(aspect: 1))
    }

    @Test func polygonBasics() {
        let square = Polygon.rectangle(center: Vec(50, 40), halfLength: 10, halfWidth: 10, heading: 0.3)
        #expect(abs(Polygon.area(square) - 400) < 1e-9)
        #expect(Polygon.centroid(square).distance(to: Vec(50, 40)) < 1e-9)
        #expect(Polygon.contains(square, Vec(50, 40)))
        #expect(Polygon.convexHull(square + [Vec(50, 40)]).count == 4)
        let touching = Polygon.rectangle(center: Vec(10, 0), halfLength: 5, halfWidth: 5)
        #expect(!Polygon.overlap(Polygon.rectangle(center: .zero, halfLength: 5, halfWidth: 5), touching))
        #expect(Polygon.distance(touching, to: Vec(20, 0)) == 5)
    }
}

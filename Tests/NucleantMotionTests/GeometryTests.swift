import NucleantMotion
import Testing

@Suite("Mass, area and hulls")
struct GeometryTests {

    @Test func boxesAndCircles() {
        #expect(momentForBox(mass: 12.0, width: 2, height: 4) == 20)
        // The same box centered at (2, 0): m·|offset|² more.
        #expect(momentForBox(mass: 12.0, box: BoundingBox(left: 1, bottom: -2, right: 3, top: 2)) == 20 + 12 * 4)
        #expect(momentForCircle(mass: 2.0, innerRadius: 0, outerRadius: 3) == 9)
        #expect(momentForCircle(mass: 2.0, innerRadius: 0, outerRadius: 3, offset: SIMD2(1, 0)) == 11)
        #expect(abs(areaForCircle(innerRadius: 0.0, outerRadius: 2) - 4 * .pi) < 1e-12)
        #expect(abs(areaForSegment(from: SIMD2<Double>(0, 0), to: SIMD2(10, 0), radius: 1) - (.pi + 20)) < 1e-12)
    }

    @Test func polygons() {
        let square: [SIMD2<Double>] = [SIMD2(0, 0), SIMD2(2, 0), SIMD2(2, 2), SIMD2(0, 2)]
        #expect(areaForPoly(vertices: square) == 4)
        #expect(centroidForPoly(vertices: square) == SIMD2(1, 1))
        // A square's moment about its center equals a box's.
        let moment = momentForPoly(mass: 3, vertices: square, offset: SIMD2(-1, -1))
        #expect(abs(moment - momentForBox(mass: 3, width: 2, height: 2)) < 1e-12)
        // Rounded by a radius, the area grows by the edges and the corners.
        #expect(abs(areaForPoly(vertices: square, radius: 1) - (4 + 8 + .pi)) < 1e-12)
    }

    @Test func convexHullDropsInsidePoints() {
        let points: [SIMD2<Double>] = [SIMD2(0.5, 0.5), SIMD2(1, 1), SIMD2(0, 0), SIMD2(1, 0), SIMD2(0, 1), SIMD2(0.2, 0.7)]
        let hull = convexHull(of: points)
        #expect(hull.count == 4)
        #expect(Set(hull.map { [$0.x, $0.y] }) == Set([[0, 0], [1, 0], [1, 1], [0, 1]]))
        // Counterclockwise (y up): a positive area.
        #expect(areaForPoly(vertices: hull) == 1)

        // Points on an edge go with a tolerance.
        let withEdgePoint = convexHull(of: [SIMD2<Double>(0, 0), SIMD2(1, 0), SIMD2(2, 0), SIMD2(2, 2), SIMD2(0, 2)], tolerance: 0.01)
        #expect(withEdgePoint.count == 4)

        #expect(convexHull(of: [SIMD2<Double>(3, 3), SIMD2(3, 3)]).count == 1)
    }

    @Test func closestPoint() {
        let a = SIMD2<Double>(0, 0)
        let b = SIMD2<Double>(10, 0)
        #expect(closestPointOnSegment(SIMD2(5, 5), a, b) == SIMD2(5, 0))
        #expect(closestPointOnSegment(SIMD2(-5, 5), a, b) == a)
        #expect(closestPointOnSegment(SIMD2(15, -5), a, b) == b)
    }
}

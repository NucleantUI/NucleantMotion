import NucleantMotion
import Testing

@Suite("Vectors, boxes and transforms")
struct MathTests {

    @Test func crossPerpAndRotation() {
        let a = SIMD2<Double>(1, 0)
        let b = SIMD2<Double>(0, 1)
        #expect(a.cross(b) == 1)
        #expect(b.cross(a) == -1)
        #expect(a.perp == SIMD2(0, 1))
        #expect(a.rperp == SIMD2(0, -1))

        let quarter = SIMD2<Double>(angle: .pi / 2)
        let turned = SIMD2<Double>(3, 4).rotated(by: quarter)
        #expect(abs(turned.x + 4) < 1e-12 && abs(turned.y - 3) < 1e-12)
        let back = turned.unrotated(by: quarter)
        #expect(abs(back.x - 3) < 1e-12 && abs(back.y - 4) < 1e-12)
        #expect(abs(SIMD2<Double>(0, 2).angle - .pi / 2) < 1e-12)
    }

    @Test func lengthAndNormalize() {
        let v = SIMD2<Float>(3, 4)
        #expect(v.length == 5)
        #expect(v.lengthSquared == 25)
        #expect(abs(v.normalized.length - 1) < 1e-6)
        // The zero vector stays zero instead of turning into NaN.
        #expect(SIMD2<Float>.zero.normalized == .zero)
        #expect(v.clamped(toLength: 1).length < 1.0001)
        #expect(v.projected(onto: SIMD2(1, 0)) == SIMD2(3, 0))
        #expect(SIMD2<Double>(0, 0).lerp(to: SIMD2(10, 20), 0.25) == SIMD2(2.5, 5))
    }

    @Test func boundingBoxes() {
        let a = BoundingBox<Double>(left: 0, bottom: 0, right: 10, top: 10)
        let b = BoundingBox<Double>(left: 5, bottom: 5, right: 20, top: 8)
        #expect(a.intersects(b))
        #expect(!a.contains(b))
        #expect(a.merged(with: b) == BoundingBox(left: 0, bottom: 0, right: 20, top: 10))
        #expect(a.area == 100)
        #expect(a.mergedArea(with: b) == 200)
        #expect(a.center == SIMD2(5, 5))
        #expect(a.contains(SIMD2(10, 0)))
        #expect(a.clamp(SIMD2(-5, 15)) == SIMD2(0, 10))
        #expect(a.wrap(SIMD2(12, -3)) == SIMD2(2, 7))
        #expect(a.expanded(toInclude: SIMD2(-1, 12)) == BoundingBox(left: -1, bottom: 0, right: 10, top: 12))

        // A segment entering at x = 0 from x = -10, a fifth of the way.
        #expect(a.segmentQuery(from: SIMD2(-10, 5), to: SIMD2(40, 5)) == 0.2)
        #expect(a.segmentQuery(from: SIMD2(-10, 20), to: SIMD2(40, 20)) == .infinity)
        #expect(!a.intersectsSegment(from: SIMD2(-10, 20), to: SIMD2(40, 20)))
    }

    @Test func transforms() {
        let t = Transform2D<Double>.rigid(translation: SIMD2(10, 20), angle: .pi / 2)
        let p = t.transformPoint(SIMD2(1, 0))
        #expect(abs(p.x - 10) < 1e-12 && abs(p.y - 21) < 1e-12)
        #expect(abs(t.transformVector(SIMD2(1, 0)).y - 1) < 1e-12)

        let back = t.rigidInverted.transformPoint(p)
        #expect(abs(back.x - 1) < 1e-12 && abs(back.y) < 1e-12)

        let scaled = Transform2D<Double>.scale(x: 2, y: 4)
        let inverse = scaled.inverted.transformPoint(scaled.transformPoint(SIMD2(3, 5)))
        #expect(abs(inverse.x - 3) < 1e-12 && abs(inverse.y - 5) < 1e-12)

        // `lhs * rhs` applies rhs first.
        let moveThenScale = scaled * .translation(SIMD2(1, 1))
        #expect(moveThenScale.transformPoint(.zero) == SIMD2(2, 4))

        let box = BoundingBox<Double>(left: -1, bottom: -1, right: 1, top: 1)
        let turned = Transform2D<Double>.rotation(.pi / 4).transformBoundingBox(box)
        #expect(abs(turned.right - 2.0.squareRoot()) < 1e-12)

        let ortho = Transform2D<Double>.ortho(BoundingBox(left: 0, bottom: 0, right: 100, top: 50))
        #expect(ortho.transformPoint(SIMD2(100, 50)) == SIMD2(1, 1))
        #expect(ortho.transformPoint(.zero) == SIMD2(-1, -1))
    }

    @Test func scalarHelpers() {
        #expect(Double(0).lerp(to: 10, maxStep: 3) == 3)
        #expect(Float(2).lerp(to: 4, 0.5) == 3)
        #expect(abs(Float.sin(.pi / 2) - 1) < 1e-6)
        #expect(abs(Double.atan2(1, 1) - .pi / 4) < 1e-12)
    }
}

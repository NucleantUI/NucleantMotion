import NucleantMotion
import Testing

/// A static body at `position`, for shapes to collide without a space.
private func placed(_ position: SIMD2<Double>, angle: Double = 0) -> Body<Double> {
    let body = Body<Double>(mass: 1, moment: 1)
    body.position = position
    body.angle = angle
    return body
}

@Suite("Narrow phase")
struct CollisionTests {

    @Test func circleAgainstCircle() {
        let a = CircleShape(body: placed(.zero), radius: 10)
        let b = CircleShape(body: placed(SIMD2(15, 0)), radius: 10)
        a.cacheBoundingBox()
        b.cacheBoundingBox()
        let set = a.collide(with: b)
        #expect(set.count == 1)
        #expect(set.normal == SIMD2(1, 0))
        #expect(set.points[0].pointA == SIMD2(10, 0))
        #expect(set.points[0].pointB == SIMD2(5, 0))
        #expect(set.points[0].distance == -5)

        b.body.position = SIMD2(25, 0)
        b.cacheBoundingBox()
        #expect(a.collide(with: b).count == 0)
    }

    @Test func boxOnBoxHasTwoContacts() {
        let bottom = PolyShape(box: placed(.zero), width: 20, height: 20)
        let top = PolyShape(box: placed(SIMD2(3, 19)), width: 20, height: 20)
        bottom.cacheBoundingBox()
        top.cacheBoundingBox()
        let set = bottom.collide(with: top)
        #expect(set.count == 2)
        #expect(abs(set.normal.x) < 1e-9 && abs(set.normal.y - 1) < 1e-9)
        for point in set.points {
            #expect(abs(point.distance + 1) < 1e-9)
        }
        // Asked the other way round, the normal turns round.
        #expect(abs(top.collide(with: bottom).normal.y + 1) < 1e-9)
    }

    @Test func deepOverlapGoesThroughEPA() {
        let a = PolyShape(box: placed(.zero), width: 20, height: 20)
        let b = PolyShape(box: placed(SIMD2(2, 1), angle: 0.3), width: 20, height: 20)
        a.cacheBoundingBox()
        b.cacheBoundingBox()
        let set = a.collide(with: b)
        #expect(set.count > 0)
        for point in set.points {
            #expect(point.distance < 0)
            #expect(point.pointA.x.isFinite && point.pointB.y.isFinite)
        }
        #expect(abs(set.normal.length - 1) < 1e-9)
    }

    @Test func circleAgainstPolyAndSegment() {
        let box = PolyShape(box: placed(.zero), width: 20, height: 20)
        let ball = CircleShape(body: placed(SIMD2(0, 14)), radius: 5)
        box.cacheBoundingBox()
        ball.cacheBoundingBox()
        let set = box.collide(with: ball)
        #expect(set.count == 1)
        #expect(abs(set.normal.y - 1) < 1e-9)
        #expect(abs(set.points[0].distance + 1) < 1e-9)

        let ground = SegmentShape(body: placed(.zero), from: SIMD2(-50, 0), to: SIMD2(50, 0), radius: 0)
        let resting = CircleShape(body: placed(SIMD2(5, 4)), radius: 5)
        ground.cacheBoundingBox()
        resting.cacheBoundingBox()
        let onGround = resting.collide(with: ground)
        #expect(onGround.count == 1)
        #expect(abs(onGround.normal.y + 1) < 1e-9)
        #expect(abs(onGround.points[0].distance + 1) < 1e-9)
    }

    @Test func segmentAgainstPoly() {
        let ground = SegmentShape(body: placed(.zero), from: SIMD2(-50, 0), to: SIMD2(50, 0), radius: 1)
        let box = PolyShape(box: placed(SIMD2(0, 5.5)), width: 10, height: 10)
        ground.cacheBoundingBox()
        box.cacheBoundingBox()
        let set = ground.collide(with: box)
        #expect(set.count == 2)
        #expect(abs(set.normal.y - 1) < 1e-9)
        for point in set.points {
            #expect(abs(point.distance + 0.5) < 1e-9)
        }
    }

    @Test func roundedPolysTouchAtTheirRadius() {
        let a = PolyShape(box: placed(.zero), width: 10, height: 10, radius: 2)
        let b = PolyShape(box: placed(SIMD2(13, 0)), width: 10, height: 10, radius: 2)
        a.cacheBoundingBox()
        b.cacheBoundingBox()
        let set = a.collide(with: b)
        #expect(set.count == 2)
        for point in set.points {
            #expect(abs(point.distance + 1) < 1e-9)
        }
    }
}

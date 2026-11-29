import NucleantMotion
import Testing

@Suite("Bodies and shapes")
struct BodyAndShapeTests {

    @Test func positionAngleAndCoordinates() {
        let body = Body<Double>(mass: 1, moment: 1)
        body.position = SIMD2(10, 20)
        body.angle = .pi / 2
        #expect(body.position == SIMD2(10, 20))
        let world = body.localToWorld(SIMD2(1, 0))
        #expect(abs(world.x - 10) < 1e-12 && abs(world.y - 21) < 1e-12)
        let local = body.worldToLocal(world)
        #expect(abs(local.x - 1) < 1e-12 && abs(local.y) < 1e-12)
        #expect(abs(body.rotation.y - 1) < 1e-12)
    }

    @Test func impulsesAndForces() {
        let body = Body<Double>(mass: 2, moment: 4)
        body.applyImpulse(SIMD2(0, 10), atWorldPoint: SIMD2(1, 0))
        #expect(body.velocity == SIMD2(0, 5))
        // r × j = (1, 0) × (0, 10) = 10, over the moment.
        #expect(body.angularVelocity == 2.5)
        #expect(body.velocity(atLocalPoint: .zero) == SIMD2(0, 5))
        // |v|²·m + w²·i: 25·2 + 6.25·4.
        #expect(body.kineticEnergy == 75)

        body.applyForce(SIMD2(4, 0), atLocalPoint: SIMD2(0, 1))
        #expect(body.force == SIMD2(4, 0))
        #expect(body.torque == -4)
        body.integrateVelocity(gravity: .zero, damping: 1, dt: 0.5)
        #expect(body.velocity == SIMD2(1, 5))
        #expect(body.force == .zero)
    }

    @Test func massFromShapeDensity() {
        let space = Space<Double>()
        let body = space.add(Body<Double>(type: .dynamic))
        let box = PolyShape(box: body, width: 2, height: 3)
        box.density = 2
        space.add(box)
        #expect(body.mass == 12)
        #expect(abs(body.moment - momentForBox(mass: 12, width: 2, height: 3)) < 1e-9)

        // A second shape off to one side moves the center of gravity.
        let ball = CircleShape(body: body, radius: 1, offset: SIMD2(10, 0))
        ball.mass = 12
        space.add(ball)
        #expect(body.mass == 24)
        #expect(abs(body.centerOfGravity.x - 5) < 1e-9)
    }

    @Test func bodyTypes() {
        let space = Space<Float>()
        let body = space.add(Body<Float>(mass: 1, moment: 1))
        #expect(body.type == .dynamic)
        body.type = .kinematic
        #expect(body.type == .kinematic)
        #expect(body.mass == .infinity)
        body.type = .static
        #expect(body.type == .static)
        #expect(space.staticBody.type == .static)
    }

    @Test func circleQueries() {
        let body = Body<Double>(type: .static)
        body.position = SIMD2(50, 50)
        let circle = CircleShape(body: body, radius: 10)
        circle.cacheBoundingBox()
        #expect(circle.boundingBox == BoundingBox(left: 40, bottom: 40, right: 60, top: 60))

        let outside = circle.pointQuery(SIMD2(50, 75))
        #expect(outside.distance == 15)
        #expect(outside.point == SIMD2(50, 60))
        #expect(outside.gradient == SIMD2(0, 1))
        #expect(circle.pointQuery(SIMD2(55, 50)).distance == -5)

        let hit = circle.segmentQuery(from: SIMD2(0, 50), to: SIMD2(100, 50))
        #expect(hit != nil)
        #expect(abs(hit!.alpha - 0.4) < 1e-12)
        #expect(abs(hit!.normal.x + 1) < 1e-12)
        #expect(circle.segmentQuery(from: SIMD2(0, 0), to: SIMD2(100, 0)) == nil)
        // A thick segment reaches further.
        #expect(circle.segmentQuery(from: SIMD2(0, 35), to: SIMD2(100, 35), radius: 6) != nil)
    }

    @Test func segmentAndPolyQueries() {
        let body = Body<Double>(type: .static)
        let segment = SegmentShape(body: body, from: SIMD2(0, 0), to: SIMD2(10, 0), radius: 1)
        segment.cacheBoundingBox()
        #expect(segment.boundingBox == BoundingBox(left: -1, bottom: -1, right: 11, top: 1))
        #expect(segment.pointQuery(SIMD2(5, 4)).distance == 3)
        let down = segment.segmentQuery(from: SIMD2(5, 10), to: SIMD2(5, -10))
        #expect(down != nil && abs(down!.alpha - 0.45) < 1e-12)

        let box = PolyShape(box: body, width: 10, height: 10)
        box.cacheBoundingBox()
        #expect(box.count == 4)
        #expect(box.pointQuery(SIMD2(0, 8)).distance == 3)
        // Inside: the distance to the nearest edge, negative.
        #expect(box.pointQuery(SIMD2(1, 0)).distance == -4)
        let ray = box.segmentQuery(from: SIMD2(-20, 0), to: SIMD2(20, 0))
        #expect(ray != nil && abs(ray!.alpha - 0.375) < 1e-12)
        #expect(abs(ray!.point.x + 5) < 1e-12)

        // Vertices are taken as their hull, in any order.
        let triangle = PolyShape(body: body, vertices: [SIMD2<Double>(0, 1), SIMD2(1, 0), SIMD2(-1, 0), SIMD2(0, 0.2)])
        #expect(triangle.count == 3)
        #expect(abs(triangle.area - 1) < 1e-12)
    }

    @Test func filters() {
        let a = ShapeFilter(group: 1, categories: 0b01, mask: 0b11)
        let b = ShapeFilter(group: 1, categories: 0b10, mask: 0b11)
        let c = ShapeFilter(group: 2, categories: 0b10, mask: 0b10)
        #expect(a.rejects(b))           // same group
        #expect(a.rejects(c))           // c's mask leaves out a's category
        #expect(!b.rejects(c))
        #expect(!ShapeFilter.all.rejects(.all))
        #expect(ShapeFilter.none.rejects(.all))
    }
}

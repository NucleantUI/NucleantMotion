import NucleantMotion
import Testing

/// A space with gravity down (-y) and a ground segment along y = 0.
private func world<V: MotionFloat>(_: V.Type) -> (space: Space<V>, ground: SegmentShape<V>) {
    let space = Space<V>()
    space.gravity = SIMD2(0, -100)
    let ground = SegmentShape(body: space.staticBody, from: SIMD2(-200, 0), to: SIMD2(200, 0), radius: 0)
    ground.friction = 1
    space.add(ground)
    return (space, ground)
}

/// A dynamic box of `size`, mass 1, at `position`.
@discardableResult
private func addBox<V: MotionFloat>(to space: Space<V>, at position: SIMD2<V>, size: V = 10) -> (body: Body<V>, shape: PolyShape<V>) {
    let body = space.add(Body<V>(mass: 1, moment: momentForBox(mass: 1, width: size, height: size)))
    body.position = position
    let shape = space.add(PolyShape(box: body, width: size, height: size))
    shape.friction = 0.7
    return (body, shape)
}

private func step<V: MotionFloat>(_ space: Space<V>, _ count: Int) {
    for _ in 0..<count {
        space.step(1 / 60)
    }
}

/// A box dropped onto the ground comes to rest on it.
private func boxComesToRest<V: MotionFloat>(_: V.Type) {
    let (space, _) = world(V.self)
    let box = addBox(to: space, at: SIMD2(0, 30)).body
    step(space, 300)
    // Resting half its height up, sunk in by about the slop.
    #expect(abs(box.position.y - 5) < 0.2)
    #expect(box.velocity.length < 0.5)
    #expect(abs(box.angle) < 0.01)
}

/// A stack of boxes stays standing.
private func stackStands<V: MotionFloat>(_: V.Type) {
    let (space, _) = world(V.self)
    let boxes = (0..<6).map { addBox(to: space, at: SIMD2(0, 5 + V($0) * 10.5)).body }
    step(space, 600)
    for (index, box) in boxes.enumerated() {
        #expect(abs(box.position.x) < 1, "box \(index) slid off")
        #expect(abs(box.position.y - (5 + V(index) * 10)) < 1.5, "box \(index) at \(box.position.y)")
    }
}

@Suite("Space")
struct SpaceTests {

    @Test func freeFall() {
        let space = Space<Double>()
        space.gravity = SIMD2(0, -100)
        let body = space.add(Body<Double>(mass: 1, moment: 1))
        step(space, 60)
        // The velocity first, then the position each step.
        #expect(abs(body.velocity.y + 100) < 1e-9)
        #expect(abs(body.position.y + 100.0 * 60 * 59 / 2 / 3600) < 1e-9)
    }

    @Test func dampingSlowsDown() {
        let space = Space<Double>()
        space.damping = 0.5
        let body = space.add(Body<Double>(mass: 1, moment: 1))
        body.velocity = SIMD2(10, 0)
        step(space, 60)
        // Half its velocity left after a second.
        #expect(abs(body.velocity.x - 5) < 1e-6)
    }

    @Test func boxComesToRestInDouble() { boxComesToRest(Double.self) }
    @Test func boxComesToRestInFloat() { boxComesToRest(Float.self) }

    @Test func stackStandsInDouble() { stackStands(Double.self) }
    @Test func stackStandsInFloat() { stackStands(Float.self) }

    @Test func manyBodiesStayFinite() {
        let (space, _) = world(Double.self)
        let left = SegmentShape(body: space.staticBody, from: SIMD2(-60, 0), to: SIMD2(-60, 400), radius: 1)
        let right = SegmentShape(body: space.staticBody, from: SIMD2(60, 0), to: SIMD2(60, 400), radius: 1)
        space.add(left)
        space.add(right)
        var bodies: [Body<Double>] = []
        for i in 0..<60 {
            let x = Double(i % 8) * 12 - 42
            let y = 20 + Double(i / 8) * 14
            if i % 2 == 0 {
                bodies.append(addBox(to: space, at: SIMD2(x, y)).body)
            } else {
                let ball = space.add(Body<Double>(mass: 1, moment: momentForCircle(mass: 1, innerRadius: 0, outerRadius: 5)))
                ball.position = SIMD2(x, y)
                space.add(CircleShape(body: ball, radius: 5)).friction = 0.5
                bodies.append(ball)
            }
        }
        step(space, 600)
        for body in bodies {
            #expect(body.position.x.isFinite && body.position.y.isFinite)
            #expect(body.position.y > 0 && body.position.y < 400)
            #expect(abs(body.position.x) < 60)
        }
    }

    @Test func restingBodiesFallAsleepAndWake() {
        let (space, _) = world(Double.self)
        space.sleepTimeThreshold = 0.5
        let box = addBox(to: space, at: SIMD2(0, 20)).body
        step(space, 240)
        #expect(box.isSleeping)
        let y = box.position.y
        step(space, 60)
        #expect(box.position.y == y)

        box.applyImpulse(SIMD2(0, 50), atLocalPoint: .zero)
        #expect(!box.isSleeping)
        step(space, 1)
        #expect(box.position.y > y)
    }

    @Test func aBodyLandingOnASleeperWakesIt() {
        let (space, _) = world(Double.self)
        space.sleepTimeThreshold = 0.5
        let bottom = addBox(to: space, at: SIMD2(0, 5)).body
        step(space, 120)
        #expect(bottom.isSleeping)
        addBox(to: space, at: SIMD2(0, 40))
        var woke = false
        for _ in 0..<60 {
            space.step(1.0 / 60)
            woke = woke || !bottom.isSleeping
        }
        #expect(woke)
    }

    @Test func collisionHandlers() {
        let (space, ground) = world(Double.self)
        ground.collisionType = 2
        let box = addBox(to: space, at: SIMD2(0, 20))
        box.shape.collisionType = 1

        var begins = 0
        var postSolves = 0
        var separates = 0
        var sawRemoval = false
        var normal = SIMD2<Double>.zero
        let handler = space.addCollisionHandler(1, 2)
        handler.begin = { arbiter, _ in
            begins += 1
            // The handler's order of types: the box first.
            #expect(arbiter.shapes.a === box.shape)
            return true
        }
        handler.postSolve = { arbiter, _ in
            postSolves += 1
            normal = arbiter.normal
        }
        handler.separate = { arbiter, _ in
            separates += 1
            sawRemoval = arbiter.isRemoval
        }

        step(space, 120)
        #expect(begins == 1)
        #expect(postSolves > 30)
        #expect(separates == 0)
        // From the box down into the ground.
        #expect(abs(normal.y + 1) < 1e-6)

        space.remove(box.shape)
        #expect(separates == 1)
        #expect(sawRemoval)
    }

    @Test func rejectingInBeginLetsItFallThrough() {
        let (space, ground) = world(Double.self)
        ground.collisionType = 2
        let box = addBox(to: space, at: SIMD2(0, 20))
        box.shape.collisionType = 1
        space.addCollisionHandler(2, 1).begin = { _, _ in false }
        step(space, 120)
        #expect(box.body.position.y < -20)
    }

    @Test func wildcardHandlersRun() {
        let (space, ground) = world(Double.self)
        ground.collisionType = 7
        addBox(to: space, at: SIMD2(0, 20))
        var touches = 0
        space.addWildcardHandler(7).begin = { arbiter, _ in
            touches += 1
            #expect(arbiter.shapes.a.collisionType == 7)
            return true
        }
        step(space, 120)
        #expect(touches == 1)
    }

    @Test func sensorsReportButDoNotPush() {
        let (space, ground) = world(Double.self)
        ground.isSensor = true
        ground.collisionType = 3
        var sensed = false
        space.addWildcardHandler(3).begin = { _, _ in
            sensed = true
            return true
        }
        let box = addBox(to: space, at: SIMD2(0, 20)).body
        step(space, 120)
        #expect(sensed)
        #expect(box.position.y < -20)
    }

    @Test func postStepCallbackRemovesWhatWasHit() {
        let (space, ground) = world(Double.self)
        ground.collisionType = 2
        let box = addBox(to: space, at: SIMD2(0, 20))
        box.shape.collisionType = 1
        var calls = 0
        space.addCollisionHandler(1, 2).begin = { arbiter, space in
            let shape = arbiter.shapes.a
            // Twice for the same key: only once.
            for _ in 0..<2 {
                space.addPostStepCallback(for: shape) { space in
                    calls += 1
                    space.remove(shape)
                    space.remove(shape.body)
                }
            }
            return true
        }
        step(space, 120)
        #expect(calls == 1)
        #expect(!space.contains(box.shape))
        #expect(!space.contains(box.body))
    }

    @Test func queries() {
        let space = Space<Double>()
        let ball = SegmentShape(body: space.staticBody, from: SIMD2(40, 50), to: SIMD2(60, 50), radius: 2)
        space.add(ball)
        let circleBody = space.add(Body<Double>(mass: 1, moment: 1))
        circleBody.position = SIMD2(200, 0)
        let circle = space.add(CircleShape(body: circleBody, radius: 10))

        let nearest = space.pointQueryNearest(SIMD2(50, 60), maxDistance: 20)
        #expect(nearest?.shape === ball)
        #expect(abs(nearest!.distance - 8) < 1e-9)
        #expect(space.pointQueryNearest(SIMD2(50, 90), maxDistance: 20) == nil)

        let ray = space.segmentQueryFirst(from: SIMD2(150, 0), to: SIMD2(250, 0))
        #expect(ray?.shape === circle)
        #expect(abs(ray!.alpha - 0.4) < 1e-9)

        var found = 0
        space.pointQuery(SIMD2(100, 25), maxDistance: 200) { _ in found += 1 }
        #expect(found == 2)

        var inBox: [CollisionShape<Double>] = []
        space.boundingBoxQuery(BoundingBox(left: 180, bottom: -20, right: 220, top: 20)) { inBox.append($0) }
        #expect(inBox.count == 1 && inBox[0] === circle)

        var along: [CollisionShape<Double>] = []
        space.segmentQuery(from: SIMD2(0, 0), to: SIMD2(300, 0)) { along.append($0.shape!) }
        #expect(along.count == 1 && along[0] === circle)
        var down: [CollisionShape<Double>] = []
        space.segmentQuery(from: SIMD2(50, 100), to: SIMD2(50, -100)) { down.append($0.shape!) }
        #expect(down.count == 1 && down[0] === ball)

        let probeBody = Body<Double>(type: .kinematic)
        probeBody.position = SIMD2(205, 0)
        let probe = CircleShape(body: probeBody, radius: 3)
        var touched: [CollisionShape<Double>] = []
        let pushes = space.shapeQuery(probe) { shape, points in
            touched.append(shape)
            #expect(points.count == 1)
        }
        #expect(pushes)
        #expect(touched.count == 1 && touched[0] === circle)

        // Filtered out: nothing.
        #expect(space.pointQueryNearest(SIMD2(50, 60), maxDistance: 20, filter: .none) == nil)
    }

    @Test func iteration() {
        let (space, _) = world(Double.self)
        addBox(to: space, at: SIMD2(0, 20))
        addBox(to: space, at: SIMD2(30, 20))
        var bodies = 0
        var shapes = 0
        space.forEachBody { _ in bodies += 1 }
        space.forEachShape { _ in shapes += 1 }
        #expect(bodies == 2)
        #expect(shapes == 3)
    }

    @Test func movingAStaticBodyNeedsAReindex() {
        let space = Space<Double>()
        let wall = space.add(Body<Double>(type: .static))
        let shape = space.add(CircleShape(body: wall, radius: 5))
        #expect(space.pointQueryNearest(.zero, maxDistance: 1) != nil)
        wall.position = SIMD2(100, 0)
        space.reindex(shape)
        #expect(space.pointQueryNearest(.zero, maxDistance: 1) == nil)
        #expect(space.pointQueryNearest(SIMD2(100, 0), maxDistance: 1) != nil)
    }

    @Test func kinematicBodiesPush() {
        let space = Space<Double>()
        let paddle = space.add(Body<Double>(type: .kinematic))
        space.add(PolyShape(box: paddle, width: 10, height: 40))
        paddle.velocity = SIMD2(50, 0)
        let ball = space.add(Body<Double>(mass: 1, moment: momentForCircle(mass: 1, innerRadius: 0, outerRadius: 5)))
        ball.position = SIMD2(20, 0)
        space.add(CircleShape(body: ball, radius: 5))
        step(space, 60)
        // The paddle moves on regardless, the ball is pushed ahead of it.
        #expect(abs(paddle.position.x - 50) < 1e-6)
        #expect(ball.position.x > 55)
    }

    @Test func surfaceVelocityCarries() {
        let (space, ground) = world(Double.self)
        ground.surfaceVelocity = SIMD2(30, 0)
        let box = addBox(to: space, at: SIMD2(0, 6)).body
        step(space, 120)
        #expect(box.velocity.x > 10)
    }

    @Test func removingABodyAndItsShapes() {
        let (space, _) = world(Double.self)
        let box = addBox(to: space, at: SIMD2(0, 6))
        step(space, 30)
        space.remove(box.shape)
        space.remove(box.body)
        #expect(!space.contains(box.body))
        #expect(box.body.space == nil)
        step(space, 30)
        // Back into a new space it goes.
        let other = Space<Double>()
        other.add(box.body)
        other.add(box.shape)
        other.step(1.0 / 60)
        #expect(other.contains(box.shape))
    }

    @Test func bodiesOutliveTheirSpace() {
        var space: Space<Double>? = Space<Double>()
        let body = space!.add(Body<Double>(mass: 1, moment: 1))
        let shape = space!.add(CircleShape(body: body, radius: 1))
        space!.step(1.0 / 60)
        space = nil
        #expect(body.space == nil)
        #expect(shape.space == nil)
        let next = Space<Double>()
        next.add(body)
        next.add(shape)
        next.step(1.0 / 60)
        #expect(next.contains(shape))
    }
}

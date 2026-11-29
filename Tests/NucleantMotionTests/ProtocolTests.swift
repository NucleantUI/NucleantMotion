import NucleantMotion
import Testing

/// A body of its own, as a game would have: the physics body, and what it
/// knows besides.
private final class Crate: PhysicsBody {
    let base = Body<Double>(mass: 1, moment: momentForBox(mass: 1, width: 10, height: 10))
    let label: String

    init(label: String) {
        self.label = label
    }
}

/// A shape of its own.
private final class Hitbox: PhysicsShape {
    let base: PolyShape<Double>

    init(on crate: Crate) {
        base = PolyShape(box: crate, width: 10, height: 10)
    }
}

/// A world of its own, keeping its crates.
private final class Yard: PhysicsSpace {
    let base = Space<Double>()
    var crates: [Crate] = []

    func drop(_ crate: Crate, at position: SIMD2<Double>) {
        crate.position = position
        add(crate)
        add(Hitbox(on: crate))
        crates.append(crate)
    }
}

/// A joint of its own.
private final class Tether: PhysicsConstraint {
    let base: PinJoint<Double>

    init(_ a: Crate, _ b: Crate) {
        base = PinJoint(a, b, anchorA: .zero, anchorB: .zero)
    }
}

/// A kind of joint of its own: holds body B's spin to body A's, using only
/// the public body API.
private final class SpinLock: Constraint {
    typealias Value = Double
    var constraintState: ConstraintState<Double>
    var accumulatedImpulse: Double = 0

    init(_ a: Body<Double>, _ b: Body<Double>) {
        constraintState = ConstraintState(a, b)
    }

    func preStep(dt: Double) {
        accumulatedImpulse = 0
    }

    func applyImpulse(dt: Double) {
        let difference = bodyB.angularVelocity - bodyA.angularVelocity
        guard difference != 0 else { return }
        accumulatedImpulse += abs(difference) * bodyB.moment
        bodyB.angularVelocity = bodyA.angularVelocity
    }
}

/// The same generic code runs on any of them.
private func lift<B: PhysicsBody>(_ body: B) {
    body.applyImpulse(SIMD2(0, 10), atLocalPoint: .zero)
}

@Suite("Classes of your own")
struct ProtocolTests {

    @Test func ownClassesGoIntoASpace() {
        let yard = Yard()
        yard.gravity = SIMD2(0, -100)
        let floor = SegmentShape(body: yard.staticBody, from: SIMD2(-100, 0), to: SIMD2(100, 0), radius: 0)
        yard.add(floor)

        let first = Crate(label: "first")
        let second = Crate(label: "second")
        yard.drop(first, at: SIMD2(-20, 20))
        yard.drop(second, at: SIMD2(20, 20))
        let tether = yard.add(Tether(first, second))
        #expect(yard.contains(tether))

        for _ in 0..<240 {
            yard.step(1.0 / 60)
        }
        #expect(abs(first.position.y - 5) < 0.3)
        #expect(abs(first.position.distance(to: second.position) - 40) < 0.5)
        #expect(yard.crates.map(\.label) == ["first", "second"])
        #expect(first.space === yard.base)

        lift(first)
        #expect(first.velocity.y > 9)
    }

    @Test func aConstraintKindOfYourOwnIsSolved() {
        let space = Space<Double>()
        let wheel = space.add(Body<Double>(mass: 1, moment: 10))
        space.add(PivotJoint(space.staticBody, wheel, pivot: .zero))
        let lock = space.add(SpinLock(space.staticBody, wheel))
        wheel.angularVelocity = 5
        space.step(1.0 / 60)
        #expect(wheel.angularVelocity == 0)
        #expect(lock.impulse == 50)

        // Found by kind among the others.
        var locks = 0
        var pivots = 0
        space.forEachConstraint { constraint in
            if constraint.as(SpinLock.self) != nil { locks += 1 }
            if constraint.as(PivotJoint<Double>.self) != nil { pivots += 1 }
        }
        #expect(locks == 1 && pivots == 1)
        #expect(wheel.constraints.contains { $0.refers(to: lock) })

        space.remove(lock)
        wheel.angularVelocity = 5
        space.step(1.0 / 60)
        #expect(wheel.angularVelocity == 5)
        #expect(wheel.constraints.count == 1)
    }

    @Test func shapesComeBackAsTheirKind() {
        let space = Space<Double>()
        let body = space.add(Body<Double>(mass: 1, moment: 1))
        let circle = space.add(CircleShape(body: body, radius: 3))
        let box = space.add(PolyShape(box: body, width: 4, height: 4))
        var radii: [Double] = []
        var vertexCounts: [Int] = []
        space.forEachShape { shape in
            switch shape {
            case .circle(let circle): radii.append(circle.radius)
            case .poly(let poly): vertexCounts.append(poly.count)
            case .segment: Issue.record("No segment was added.")
            }
        }
        #expect(radii == [3] && vertexCounts == [4])
        #expect(Set(body.shapes) == [circle.reference, box.reference])
        #expect(body.shapes.allSatisfy { $0.body === body })
    }

    @Test func floatAndDoubleSpacesRunTheSameScene() {
        func drop<V: MotionFloat>(_: V.Type) -> V {
            let space = Space<V>()
            space.gravity = SIMD2(0, -100)
            space.add(SegmentShape(body: space.staticBody, from: SIMD2(-100, 0), to: SIMD2(100, 0), radius: 0))
            let body = space.add(Body<V>(mass: 1, moment: momentForCircle(mass: 1, innerRadius: 0, outerRadius: 5)))
            body.position = SIMD2(0, 50)
            space.add(CircleShape(body: body, radius: 5)).elasticity = 0.5
            for _ in 0..<120 {
                space.step(1 / 60)
            }
            return body.position.y
        }
        let single = drop(Float.self)
        let double = drop(Double.self)
        #expect(abs(Double(single) - double) < 0.01)
    }
}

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
    let base: CollisionShape<Double>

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
    let base: Constraint<Double>

    init(_ a: Crate, _ b: Crate) {
        base = PinJoint(a, b, anchorA: .zero, anchorB: .zero)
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

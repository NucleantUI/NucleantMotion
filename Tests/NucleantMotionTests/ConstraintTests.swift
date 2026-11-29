import NucleantMotion
import Testing

private func step(_ space: Space<Double>, _ count: Int) {
    for _ in 0..<count {
        space.step(1.0 / 60)
    }
}

/// A space with gravity down (-y).
private func fallingSpace() -> Space<Double> {
    let space = Space<Double>()
    space.gravity = SIMD2(0, -100)
    return space
}

/// A ball of mass 1 at `position`.
private func ball(in space: Space<Double>, at position: SIMD2<Double>, radius: Double = 5) -> Body<Double> {
    let body = space.add(Body<Double>(mass: 1, moment: momentForCircle(mass: 1, innerRadius: 0, outerRadius: radius)))
    body.position = position
    space.add(CircleShape(body: body, radius: radius))
    return body
}

/// A wheel turning about `center`, pinned there to the static body.
private func wheel(in space: Space<Double>, at center: SIMD2<Double>) -> Body<Double> {
    let body = space.add(Body<Double>(mass: 1, moment: 10))
    body.position = center
    space.add(PivotJoint(space.staticBody, body, pivot: center))
    return body
}

@Suite("Constraints")
struct ConstraintTests {

    @Test func pinJointKeepsItsLength() {
        let space = fallingSpace()
        let bob = ball(in: space, at: SIMD2(50, 0))
        let pin = space.add(PinJoint(space.staticBody, bob, anchorA: .zero, anchorB: .zero))
        #expect(pin.distance == 50)
        var lowest = 0.0
        for _ in 0..<240 {
            space.step(1.0 / 60)
            #expect(abs(bob.position.length - 50) < 0.5)
            lowest = min(lowest, bob.position.y)
        }
        // It swung down.
        #expect(lowest < -45)
        #expect(pin.impulse > 0)
    }

    @Test func slideJointIsSlackThenTaut() {
        let space = fallingSpace()
        let bob = ball(in: space, at: SIMD2(0, -10))
        space.add(SlideJoint(space.staticBody, bob, anchorA: .zero, anchorB: .zero, min: 0, max: 30))
        step(space, 10)
        // Still falling freely inside the range.
        #expect(bob.velocity.y < -10)
        step(space, 120)
        #expect(abs(bob.position.y + 30) < 0.5)
    }

    @Test func pivotJointHoldsThePoint() {
        let space = fallingSpace()
        let arm = space.add(Body<Double>(mass: 1, moment: momentForBox(mass: 1, width: 40, height: 4)))
        arm.position = SIMD2(20, 0)
        space.add(PolyShape(box: arm, width: 40, height: 4))
        space.add(PivotJoint(space.staticBody, arm, pivot: .zero))
        var lowest = 0.0
        for _ in 0..<180 {
            space.step(1.0 / 60)
            let end = arm.localToWorld(SIMD2(-20, 0))
            #expect(end.length < 0.2)
            lowest = min(lowest, arm.position.y)
        }
        // It swung down from the pin.
        #expect(lowest < -15)
    }

    @Test func grooveJointRidesItsGroove() {
        let space = Space<Double>()
        let slider = ball(in: space, at: .zero)
        space.add(GrooveJoint(space.staticBody, slider, grooveA: SIMD2(-50, 0), grooveB: SIMD2(50, 0), anchorB: .zero))
        slider.velocity = SIMD2(100, 40)
        var farthest = 0.0
        for _ in 0..<120 {
            space.step(1.0 / 60)
            // On the groove's line…
            #expect(abs(slider.position.y) < 1)
            farthest = max(farthest, slider.position.x)
        }
        // …and stopped at its end, give or take the step it took to get there.
        #expect(farthest > 49 && farthest < 52)
        #expect(slider.velocity.x <= 0)
    }

    @Test func dampedSpringSettlesAtItsRestLength() {
        let space = Space<Double>()
        let bob = ball(in: space, at: SIMD2(60, 0))
        let spring = space.add(DampedSpring(space.staticBody, bob, anchorA: .zero, anchorB: .zero, restLength: 20, stiffness: 200, damping: 20))
        step(space, 600)
        #expect(abs(bob.position.x - 20) < 0.5)
        #expect(bob.velocity.length < 0.5)

        // A force of its own: none at all.
        spring.springForce = { _, _ in 0 }
        bob.velocity = .zero
        bob.position = SIMD2(80, 0)
        step(space, 60)
        #expect(abs(bob.position.x - 80) < 1e-6)
    }

    @Test func dampedRotarySpringTurnsToItsRestAngle() {
        let space = Space<Double>()
        let spinner = wheel(in: space, at: .zero)
        spinner.angle = 1
        space.add(DampedRotarySpring(space.staticBody, spinner, restAngle: 0, stiffness: 2000, damping: 300))
        step(space, 600)
        #expect(abs(spinner.angle) < 0.05)
    }

    @Test func simpleMotorDrivesAtItsRate() {
        let space = Space<Double>()
        let spinner = wheel(in: space, at: .zero)
        space.add(SimpleMotor(space.staticBody, spinner, rate: 2))
        step(space, 60)
        // b.w - a.w + rate is held at zero.
        #expect(abs(spinner.angularVelocity + 2) < 1e-6)
    }

    @Test func gearJointKeepsTheRatio() {
        let space = Space<Double>()
        let driver = wheel(in: space, at: .zero)
        let driven = wheel(in: space, at: SIMD2(100, 0))
        space.add(SimpleMotor(space.staticBody, driver, rate: 3))
        space.add(GearJoint(driver, driven, phase: 0, ratio: 2))
        step(space, 120)
        #expect(abs(driver.angularVelocity + 3) < 0.05)
        #expect(abs(driven.angularVelocity * 2 - driver.angularVelocity) < 0.05)
    }

    @Test func rotaryLimitHoldsTheRange() {
        let space = Space<Double>()
        let spinner = wheel(in: space, at: .zero)
        space.add(RotaryLimitJoint(space.staticBody, spinner, min: -0.5, max: 0.5))
        spinner.angularVelocity = 10
        step(space, 120)
        #expect(spinner.angle < 0.55)
        spinner.angularVelocity = -10
        step(space, 120)
        #expect(spinner.angle > -0.55)
    }

    @Test func ratchetTurnsOneWayOnly() {
        let space = Space<Double>()
        let spinner = wheel(in: space, at: .zero)
        space.add(RatchetJoint(space.staticBody, spinner, phase: 0, ratchet: 0.5))
        spinner.angularVelocity = -5
        step(space, 60)
        #expect(spinner.angle > -0.1)
        spinner.angularVelocity = 5
        step(space, 60)
        #expect(spinner.angle > 3)
    }

    @Test func maxForceLetsAJointGive() {
        let space = fallingSpace()
        let bob = ball(in: space, at: SIMD2(0, -20))
        let pin = space.add(PinJoint(space.staticBody, bob, anchorA: .zero, anchorB: .zero))
        pin.maxForce = 10
        step(space, 60)
        // Gravity pulls harder than 10 on a mass of 1.
        #expect(bob.position.y < -40)
    }

    @Test func joinedBodiesNeedNotCollide() {
        let space = Space<Double>()
        let a = ball(in: space, at: .zero)
        let b = ball(in: space, at: SIMD2(4, 0))
        let pin = space.add(PinJoint(a, b, anchorA: .zero, anchorB: .zero))
        pin.collideBodies = false
        step(space, 30)
        var contacts = 0
        a.forEachArbiter { _ in contacts += 1 }
        #expect(contacts == 0)
        #expect(abs(a.position.distance(to: b.position) - 4) < 0.1)

        space.remove(pin)
        step(space, 30)
        // Free, they push apart.
        #expect(a.position.distance(to: b.position) > 9)
    }

    @Test func preAndPostSolveRun() {
        let space = fallingSpace()
        let bob = ball(in: space, at: SIMD2(30, 0))
        let pin = space.add(PinJoint(space.staticBody, bob, anchorA: .zero, anchorB: .zero))
        var pre = 0
        var post = 0
        pin.preSolve = { _, _ in pre += 1 }
        pin.postSolve = { _, _ in post += 1 }
        step(space, 10)
        #expect(pre == 10 && post == 10)
    }
}

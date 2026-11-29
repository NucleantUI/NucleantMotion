//
//  RotaryJoints.swift
//  NucleantMotion
//
//  The joints that act on how the two bodies are turned: a range of
//  relative angles, a ratchet, a gear ratio, a motor.
//

/// Keeps body B's angle relative to body A's between `min` and `max`
/// radians.
public final class RotaryLimitJoint<Value: MotionFloat>: Constraint {
    public var constraintState: ConstraintState<Value>
    @usableFromInline var minValue: Value
    @usableFromInline var maxValue: Value
    @usableFromInline var iSum: Value = 0
    @usableFromInline var bias: Value = 0
    @usableFromInline var jAcc: Value = 0

    @inlinable
    public init<A: PhysicsBody, B: PhysicsBody>(_ a: A, _ b: B, min: Value, max: Value)
    where A.Value == Value, B.Value == Value {
        minValue = min
        maxValue = max
        constraintState = ConstraintState(a, b)
    }

    @inlinable
    public var min: Value {
        get { minValue }
        set { activateBodies(); minValue = newValue }
    }

    @inlinable
    public var max: Value {
        get { maxValue }
        set { activateBodies(); maxValue = newValue }
    }

    @inlinable
    public func preStep(dt: Value) {
        let a = bodyA
        let b = bodyB

        let distance = b.a - a.a
        var pdist: Value = 0
        if distance > maxValue {
            pdist = maxValue - distance
        } else if distance < minValue {
            pdist = minValue - distance
        }

        iSum = 1 / (a.iInv + b.iInv)

        bias = (-biasCoefficient(errorBias, dt) * pdist / dt).clamped(-maxBias, maxBias)

        // No bias: not at a limit, so no impulse to carry over.
        if bias == 0 { jAcc = 0 }
    }

    @inlinable
    public func applyCachedImpulse(_ dtCoefficient: Value) {
        let j = jAcc * dtCoefficient
        bodyA.w -= j * bodyA.iInv
        bodyB.w += j * bodyB.iInv
    }

    @inlinable
    public func applyImpulse(dt: Value) {
        // Not at a limit: nothing to do.
        if bias == 0 { return }
        let a = bodyA
        let b = bodyB

        let wr = b.w - a.w
        let jMax = maxForce * dt

        var j = -(bias + wr) * iSum
        let jOld = jAcc
        if bias < 0 {
            jAcc = (jOld + j).clamped(0, jMax)
        } else {
            jAcc = (jOld + j).clamped(-jMax, 0)
        }
        j = jAcc - jOld

        a.w -= j * a.iInv
        b.w += j * b.iInv
    }

    @inlinable
    public var accumulatedImpulse: Value { Swift.abs(jAcc) }
}

/// Lets body B turn relative to body A one way only, in clicks of
/// `ratchet` radians, like a socket wrench.
public final class RatchetJoint<Value: MotionFloat>: Constraint {
    public var constraintState: ConstraintState<Value>
    @usableFromInline var angleValue: Value
    @usableFromInline var phaseValue: Value
    @usableFromInline var ratchetValue: Value
    @usableFromInline var iSum: Value = 0
    @usableFromInline var bias: Value = 0
    @usableFromInline var jAcc: Value = 0

    /// `phase` is where the clicks start, `ratchet` the distance between
    /// them; its sign is the direction it holds against.
    @inlinable
    public init<A: PhysicsBody, B: PhysicsBody>(_ a: A, _ b: B, phase: Value, ratchet: Value)
    where A.Value == Value, B.Value == Value {
        phaseValue = phase
        ratchetValue = ratchet
        angleValue = b.base.a - a.base.a
        constraintState = ConstraintState(a, b)
    }

    /// The relative angle it holds at now.
    @inlinable
    public var angle: Value {
        get { angleValue }
        set { activateBodies(); angleValue = newValue }
    }

    @inlinable
    public var phase: Value {
        get { phaseValue }
        set { activateBodies(); phaseValue = newValue }
    }

    @inlinable
    public var ratchet: Value {
        get { ratchetValue }
        set { activateBodies(); ratchetValue = newValue }
    }

    @inlinable
    public func preStep(dt: Value) {
        let a = bodyA
        let b = bodyB

        let delta = b.a - a.a
        let diff = angleValue - delta
        var pdist: Value = 0

        if diff * ratchetValue > 0 {
            pdist = diff
        } else {
            angleValue = ((delta - phaseValue) / ratchetValue).rounded(.down) * ratchetValue + phaseValue
        }

        iSum = 1 / (a.iInv + b.iInv)

        bias = (-biasCoefficient(errorBias, dt) * pdist / dt).clamped(-maxBias, maxBias)

        // No bias: not held, so no impulse to carry over.
        if bias == 0 { jAcc = 0 }
    }

    @inlinable
    public func applyCachedImpulse(_ dtCoefficient: Value) {
        let j = jAcc * dtCoefficient
        bodyA.w -= j * bodyA.iInv
        bodyB.w += j * bodyB.iInv
    }

    @inlinable
    public func applyImpulse(dt: Value) {
        if bias == 0 { return }
        let a = bodyA
        let b = bodyB

        let wr = b.w - a.w
        let ratchet = ratchetValue
        let jMax = maxForce * dt

        var j = -(bias + wr) * iSum
        let jOld = jAcc
        jAcc = ((jOld + j) * ratchet).clamped(0, jMax * Swift.abs(ratchet)) / ratchet
        j = jAcc - jOld

        a.w -= j * a.iInv
        b.w += j * b.iInv
    }

    @inlinable
    public var accumulatedImpulse: Value { Swift.abs(jAcc) }
}

/// Keeps the two bodies' angular velocities at a fixed ratio, like gears.
public final class GearJoint<Value: MotionFloat>: Constraint {
    public var constraintState: ConstraintState<Value>
    @usableFromInline var phaseValue: Value
    @usableFromInline var ratioValue: Value
    @usableFromInline var ratioInverse: Value
    @usableFromInline var iSum: Value = 0
    @usableFromInline var bias: Value = 0
    @usableFromInline var jAcc: Value = 0

    /// `phase` is the angle B starts at relative to A, `ratio` how many
    /// times A turns for each turn of B.
    @inlinable
    public init<A: PhysicsBody, B: PhysicsBody>(_ a: A, _ b: B, phase: Value, ratio: Value)
    where A.Value == Value, B.Value == Value {
        phaseValue = phase
        ratioValue = ratio
        ratioInverse = 1 / ratio
        constraintState = ConstraintState(a, b)
    }

    @inlinable
    public var phase: Value {
        get { phaseValue }
        set { activateBodies(); phaseValue = newValue }
    }

    @inlinable
    public var ratio: Value {
        get { ratioValue }
        set {
            activateBodies()
            ratioValue = newValue
            ratioInverse = 1 / newValue
        }
    }

    @inlinable
    public func preStep(dt: Value) {
        let a = bodyA
        let b = bodyB

        iSum = 1 / (a.iInv * ratioInverse + ratioValue * b.iInv)

        bias = (-biasCoefficient(errorBias, dt) * (b.a * ratioValue - a.a - phaseValue) / dt).clamped(-maxBias, maxBias)
    }

    @inlinable
    public func applyCachedImpulse(_ dtCoefficient: Value) {
        let j = jAcc * dtCoefficient
        bodyA.w -= j * bodyA.iInv * ratioInverse
        bodyB.w += j * bodyB.iInv
    }

    @inlinable
    public func applyImpulse(dt: Value) {
        let a = bodyA
        let b = bodyB

        let wr = b.w * ratioValue - a.w
        let jMax = maxForce * dt

        var j = (bias - wr) * iSum
        let jOld = jAcc
        jAcc = (jOld + j).clamped(-jMax, jMax)
        j = jAcc - jOld

        a.w -= j * a.iInv * ratioInverse
        b.w += j * b.iInv
    }

    @inlinable
    public var accumulatedImpulse: Value { Swift.abs(jAcc) }
}

/// Turns body B relative to body A at a constant rate, with as much torque
/// as `maxForce` allows.
public final class SimpleMotor<Value: MotionFloat>: Constraint {
    public var constraintState: ConstraintState<Value>
    @usableFromInline var rateValue: Value
    @usableFromInline var iSum: Value = 0
    @usableFromInline var jAcc: Value = 0

    /// `rate` in radians a second.
    @inlinable
    public init<A: PhysicsBody, B: PhysicsBody>(_ a: A, _ b: B, rate: Value)
    where A.Value == Value, B.Value == Value {
        rateValue = rate
        constraintState = ConstraintState(a, b)
    }

    @inlinable
    public var rate: Value {
        get { rateValue }
        set { activateBodies(); rateValue = newValue }
    }

    @inlinable
    public func preStep(dt: Value) {
        iSum = 1 / (bodyA.iInv + bodyB.iInv)
    }

    @inlinable
    public func applyCachedImpulse(_ dtCoefficient: Value) {
        let j = jAcc * dtCoefficient
        bodyA.w -= j * bodyA.iInv
        bodyB.w += j * bodyB.iInv
    }

    @inlinable
    public func applyImpulse(dt: Value) {
        let a = bodyA
        let b = bodyB

        let wr = b.w - a.w + rateValue
        let jMax = maxForce * dt

        var j = -wr * iSum
        let jOld = jAcc
        jAcc = (jOld + j).clamped(-jMax, jMax)
        j = jAcc - jOld

        a.w -= j * a.iInv
        b.w += j * b.iInv
    }

    @inlinable
    public var accumulatedImpulse: Value { Swift.abs(jAcc) }
}

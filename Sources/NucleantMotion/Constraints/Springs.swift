//
//  Springs.swift
//  NucleantMotion
//
//  Springs between two bodies: one pulling two points to a rest length, one
//  turning the bodies to a rest angle. Both damped.
//

/// A spring between a point on each body, pulling them toward `restLength`
/// apart, its motion damped.
public final class DampedSpring<Value: MotionFloat>: Constraint {
    public var constraintState: ConstraintState<Value>
    @usableFromInline var anchorAValue: SIMD2<Value>
    @usableFromInline var anchorBValue: SIMD2<Value>
    @usableFromInline var restLengthValue: Value
    @usableFromInline var stiffnessValue: Value
    @usableFromInline var dampingValue: Value
    @usableFromInline var forceFunction: ((DampedSpring, Value) -> Value)?

    @usableFromInline var targetVrn: Value = 0
    @usableFromInline var vCoefficient: Value = 0
    @usableFromInline var r1: SIMD2<Value> = .zero
    @usableFromInline var r2: SIMD2<Value> = .zero
    @usableFromInline var nMass: Value = 0
    @usableFromInline var n: SIMD2<Value> = .zero
    @usableFromInline var jAcc: Value = 0

    /// A spring from `anchorA` on `a` to `anchorB` on `b`, in each body's
    /// coordinates, with its rest length, its stiffness (force per unit of
    /// stretch) and its damping.
    @inlinable
    public init<A: PhysicsBody, B: PhysicsBody>(
        _ a: A, _ b: B, anchorA: SIMD2<Value>, anchorB: SIMD2<Value>,
        restLength: Value, stiffness: Value, damping: Value
    ) where A.Value == Value, B.Value == Value {
        anchorAValue = anchorA
        anchorBValue = anchorB
        restLengthValue = restLength
        stiffnessValue = stiffness
        dampingValue = damping
        constraintState = ConstraintState(a, b)
    }

    @inlinable
    public var anchorA: SIMD2<Value> {
        get { anchorAValue }
        set { activateBodies(); anchorAValue = newValue }
    }

    @inlinable
    public var anchorB: SIMD2<Value> {
        get { anchorBValue }
        set { activateBodies(); anchorBValue = newValue }
    }

    /// The length it pulls toward.
    @inlinable
    public var restLength: Value {
        get { restLengthValue }
        set { activateBodies(); restLengthValue = newValue }
    }

    /// The force per unit of stretch.
    @inlinable
    public var stiffness: Value {
        get { stiffnessValue }
        set { activateBodies(); stiffnessValue = newValue }
    }

    /// How quickly its motion dies down.
    @inlinable
    public var damping: Value {
        get { dampingValue }
        set { activateBodies(); dampingValue = newValue }
    }

    /// Replaces the spring's force for a length — Hooke's law to start
    /// with: `(restLength - length) · stiffness`. `nil` puts that back.
    @inlinable
    public var springForce: ((DampedSpring, Value) -> Value)? {
        get { forceFunction }
        set { forceFunction = newValue }
    }

    @inlinable
    public func preStep(dt: Value) {
        let a = bodyA
        let b = bodyB
        r1 = a.transform.transformVector(anchorAValue - a.cog)
        r2 = b.transform.transformVector(anchorBValue - b.cog)

        let delta = (b.p + r2) - (a.p + r1)
        let distance = delta.length
        n = delta * (1 / (distance != 0 ? distance : .infinity))

        let k = kScalar(a, b, r1, r2, n)
        assert(k != 0, "Unsolvable spring.")
        nMass = 1 / k

        targetVrn = 0
        vCoefficient = 1 - Value.exp(-dampingValue * dt * k)

        // The spring's force, applied here at once.
        let force = forceFunction?(self, distance) ?? (restLengthValue - distance) * stiffnessValue
        let jSpring = force * dt
        jAcc = jSpring
        applyImpulses(a, b, r1, r2, n * jSpring)
    }

    @inlinable
    public func applyImpulse(dt: Value) {
        let a = bodyA
        let b = bodyB
        let vrn = normalRelativeVelocity(a, b, r1, r2, n)

        // The velocity the damping takes away.
        let vDamp = (targetVrn - vrn) * vCoefficient
        targetVrn = vrn + vDamp

        let jDamp = vDamp * nMass
        jAcc += jDamp
        applyImpulses(a, b, r1, r2, n * jDamp)
    }

    @inlinable
    public var accumulatedImpulse: Value { jAcc }
}

/// A spring turning body B relative to body A toward `restAngle`, its
/// motion damped.
public final class DampedRotarySpring<Value: MotionFloat>: Constraint {
    public var constraintState: ConstraintState<Value>
    @usableFromInline var restAngleValue: Value
    @usableFromInline var stiffnessValue: Value
    @usableFromInline var dampingValue: Value
    @usableFromInline var torqueFunction: ((DampedRotarySpring, Value) -> Value)?

    @usableFromInline var targetWrn: Value = 0
    @usableFromInline var wCoefficient: Value = 0
    @usableFromInline var iSum: Value = 0
    @usableFromInline var jAcc: Value = 0

    /// A spring between `a` and `b` with its rest angle (radians, B's angle
    /// less A's), stiffness (torque per radian) and damping.
    @inlinable
    public init<A: PhysicsBody, B: PhysicsBody>(_ a: A, _ b: B, restAngle: Value, stiffness: Value, damping: Value)
    where A.Value == Value, B.Value == Value {
        restAngleValue = restAngle
        stiffnessValue = stiffness
        dampingValue = damping
        constraintState = ConstraintState(a, b)
    }

    /// The relative angle it turns toward.
    @inlinable
    public var restAngle: Value {
        get { restAngleValue }
        set { activateBodies(); restAngleValue = newValue }
    }

    /// The torque per radian.
    @inlinable
    public var stiffness: Value {
        get { stiffnessValue }
        set { activateBodies(); stiffnessValue = newValue }
    }

    @inlinable
    public var damping: Value {
        get { dampingValue }
        set { activateBodies(); dampingValue = newValue }
    }

    /// Replaces the spring's torque for a relative angle (A's angle less
    /// B's) — `(angle - restAngle) · stiffness` to start with. `nil` puts
    /// that back.
    @inlinable
    public var springTorque: ((DampedRotarySpring, Value) -> Value)? {
        get { torqueFunction }
        set { torqueFunction = newValue }
    }

    @inlinable
    public func preStep(dt: Value) {
        let a = bodyA
        let b = bodyB

        let moment = a.iInv + b.iInv
        assert(moment != 0, "Unsolvable spring.")
        iSum = 1 / moment

        wCoefficient = 1 - Value.exp(-dampingValue * dt * moment)
        targetWrn = 0

        // The spring's torque, applied here at once.
        let relativeAngle = a.a - b.a
        let torque = torqueFunction?(self, relativeAngle) ?? (relativeAngle - restAngleValue) * stiffnessValue
        let jSpring = torque * dt
        jAcc = jSpring

        a.w -= jSpring * a.iInv
        b.w += jSpring * b.iInv
    }

    @inlinable
    public func applyImpulse(dt: Value) {
        let a = bodyA
        let b = bodyB
        let wrn = a.w - b.w

        // The angular velocity the damping takes away.
        let wDamp = (targetWrn - wrn) * wCoefficient
        targetWrn = wrn + wDamp

        let jDamp = wDamp * iSum
        jAcc += jDamp

        a.w += jDamp * a.iInv
        b.w -= jDamp * b.iInv
    }

    @inlinable
    public var accumulatedImpulse: Value { jAcc }
}

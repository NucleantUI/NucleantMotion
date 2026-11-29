//
//  Joints.swift
//  NucleantMotion
//
//  The joints that hold points of two bodies to each other: at a fixed
//  distance, within a range of distances, at the same point, and along a
//  groove.
//

/// Keeps a point on each body at a fixed distance, like a rod between them
/// pinned at both ends.
public final class PinJoint<Value: MotionFloat>: Constraint {
    public var constraintState: ConstraintState<Value>
    @usableFromInline var anchorAValue: SIMD2<Value>
    @usableFromInline var anchorBValue: SIMD2<Value>
    @usableFromInline var dist: Value
    @usableFromInline var r1: SIMD2<Value> = .zero
    @usableFromInline var r2: SIMD2<Value> = .zero
    @usableFromInline var n: SIMD2<Value> = .zero
    @usableFromInline var nMass: Value = 0
    @usableFromInline var jnAcc: Value = 0
    @usableFromInline var bias: Value = 0

    /// Joins `anchorA` on `a` and `anchorB` on `b`, in each body's
    /// coordinates, at the distance they are apart now.
    @inlinable
    public init<A: PhysicsBody, B: PhysicsBody>(_ a: A, _ b: B, anchorA: SIMD2<Value>, anchorB: SIMD2<Value>)
    where A.Value == Value, B.Value == Value {
        anchorAValue = anchorA
        anchorBValue = anchorB
        let p1 = a.base.transform.transformPoint(anchorA)
        let p2 = b.base.transform.transformPoint(anchorB)
        dist = (p2 - p1).length
        assert(dist > 0, "You created a 0 length pin joint. A pivot joint will be much more stable.")
        constraintState = ConstraintState(a, b)
    }

    /// The point on body A, in its coordinates.
    @inlinable
    public var anchorA: SIMD2<Value> {
        get { anchorAValue }
        set { activateBodies(); anchorAValue = newValue }
    }

    /// The point on body B, in its coordinates.
    @inlinable
    public var anchorB: SIMD2<Value> {
        get { anchorBValue }
        set { activateBodies(); anchorBValue = newValue }
    }

    /// The distance it keeps.
    @inlinable
    public var distance: Value {
        get { dist }
        set { activateBodies(); dist = newValue }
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

        nMass = 1 / kScalar(a, b, r1, r2, n)

        bias = (-biasCoefficient(errorBias, dt) * (distance - dist) / dt).clamped(-maxBias, maxBias)
    }

    @inlinable
    public func applyCachedImpulse(_ dtCoefficient: Value) {
        applyImpulses(bodyA, bodyB, r1, r2, n * (jnAcc * dtCoefficient))
    }

    @inlinable
    public func applyImpulse(dt: Value) {
        let a = bodyA
        let b = bodyB
        let vrn = normalRelativeVelocity(a, b, r1, r2, n)
        let jnMax = maxForce * dt

        var jn = (bias - vrn) * nMass
        let jnOld = jnAcc
        jnAcc = (jnOld + jn).clamped(-jnMax, jnMax)
        jn = jnAcc - jnOld

        applyImpulses(a, b, r1, r2, n * jn)
    }

    @inlinable
    public var accumulatedImpulse: Value { Swift.abs(jnAcc) }
}

/// Keeps a point on each body between a minimum and a maximum distance
/// apart, like a chain: slack inside the range, taut at its ends.
public final class SlideJoint<Value: MotionFloat>: Constraint {
    public var constraintState: ConstraintState<Value>
    @usableFromInline var anchorAValue: SIMD2<Value>
    @usableFromInline var anchorBValue: SIMD2<Value>
    @usableFromInline var minValue: Value
    @usableFromInline var maxValue: Value
    @usableFromInline var r1: SIMD2<Value> = .zero
    @usableFromInline var r2: SIMD2<Value> = .zero
    @usableFromInline var n: SIMD2<Value> = .zero
    @usableFromInline var nMass: Value = 0
    @usableFromInline var jnAcc: Value = 0
    @usableFromInline var bias: Value = 0

    @inlinable
    public init<A: PhysicsBody, B: PhysicsBody>(
        _ a: A, _ b: B, anchorA: SIMD2<Value>, anchorB: SIMD2<Value>, min: Value, max: Value
    ) where A.Value == Value, B.Value == Value {
        anchorAValue = anchorA
        anchorBValue = anchorB
        minValue = min
        maxValue = max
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

    /// The shortest the two points may be apart.
    @inlinable
    public var min: Value {
        get { minValue }
        set { activateBodies(); minValue = newValue }
    }

    /// The longest the two points may be apart.
    @inlinable
    public var max: Value {
        get { maxValue }
        set { activateBodies(); maxValue = newValue }
    }

    @inlinable
    public func preStep(dt: Value) {
        let a = bodyA
        let b = bodyB
        r1 = a.transform.transformVector(anchorAValue - a.cog)
        r2 = b.transform.transformVector(anchorBValue - b.cog)

        let delta = (b.p + r2) - (a.p + r1)
        let distance = delta.length
        var pdist: Value = 0
        if distance > maxValue {
            pdist = distance - maxValue
            n = delta.normalized
        } else if distance < minValue {
            pdist = minValue - distance
            n = -delta.normalized
        } else {
            n = .zero
            jnAcc = 0
        }

        nMass = 1 / kScalar(a, b, r1, r2, n)

        bias = (-biasCoefficient(errorBias, dt) * pdist / dt).clamped(-maxBias, maxBias)
    }

    @inlinable
    public func applyCachedImpulse(_ dtCoefficient: Value) {
        applyImpulses(bodyA, bodyB, r1, r2, n * (jnAcc * dtCoefficient))
    }

    @inlinable
    public func applyImpulse(dt: Value) {
        // Inside the range: nothing to do.
        if n == .zero { return }
        let a = bodyA
        let b = bodyB
        let vrn = relativeVelocity(a, b, r1, r2).dot(n)

        var jn = (bias - vrn) * nMass
        let jnOld = jnAcc
        jnAcc = (jnOld + jn).clamped(-maxForce * dt, 0)
        jn = jnAcc - jnOld

        applyImpulses(a, b, r1, r2, n * jn)
    }

    @inlinable
    public var accumulatedImpulse: Value { Swift.abs(jnAcc) }
}

/// Keeps a point on each body at the same place: a pin the two turn about.
public final class PivotJoint<Value: MotionFloat>: Constraint {
    public var constraintState: ConstraintState<Value>
    @usableFromInline var anchorAValue: SIMD2<Value>
    @usableFromInline var anchorBValue: SIMD2<Value>
    @usableFromInline var r1: SIMD2<Value> = .zero
    @usableFromInline var r2: SIMD2<Value> = .zero
    @usableFromInline var k: Value.Matrix2x2 = Value.matrix(.zero, .zero)
    @usableFromInline var jAcc: SIMD2<Value> = .zero
    @usableFromInline var bias: SIMD2<Value> = .zero

    /// Joins `anchorA` on `a` and `anchorB` on `b`, in each body's
    /// coordinates.
    @inlinable
    public init<A: PhysicsBody, B: PhysicsBody>(_ a: A, _ b: B, anchorA: SIMD2<Value>, anchorB: SIMD2<Value>)
    where A.Value == Value, B.Value == Value {
        anchorAValue = anchorA
        anchorBValue = anchorB
        constraintState = ConstraintState(a, b)
    }

    /// Joins the two bodies at `pivot`, in world coordinates.
    @inlinable
    public convenience init<A: PhysicsBody, B: PhysicsBody>(_ a: A, _ b: B, pivot: SIMD2<Value>)
    where A.Value == Value, B.Value == Value {
        self.init(a, b, anchorA: a.worldToLocal(pivot), anchorB: b.worldToLocal(pivot))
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

    @inlinable
    public func preStep(dt: Value) {
        let a = bodyA
        let b = bodyB
        r1 = a.transform.transformVector(anchorAValue - a.cog)
        r2 = b.transform.transformVector(anchorBValue - b.cog)

        k = kTensor(a, b, r1, r2)

        let delta = (b.p + r2) - (a.p + r1)
        bias = (delta * (-biasCoefficient(errorBias, dt) / dt)).clamped(toLength: maxBias)
    }

    @inlinable
    public func applyCachedImpulse(_ dtCoefficient: Value) {
        applyImpulses(bodyA, bodyB, r1, r2, jAcc * dtCoefficient)
    }

    @inlinable
    public func applyImpulse(dt: Value) {
        let a = bodyA
        let b = bodyB
        let vr = relativeVelocity(a, b, r1, r2)

        var j = Value.multiply(k, bias - vr)
        let jOld = jAcc
        jAcc = (jAcc + j).clamped(toLength: maxForce * dt)
        j = jAcc - jOld

        applyImpulses(a, b, r1, r2, j)
    }

    @inlinable
    public var accumulatedImpulse: Value { jAcc.length }
}

/// Keeps a point on body B in a groove — a segment — on body A, free to
/// slide along it and turn.
public final class GrooveJoint<Value: MotionFloat>: Constraint {
    public var constraintState: ConstraintState<Value>
    @usableFromInline var grooveN: SIMD2<Value>
    @usableFromInline var grooveAValue: SIMD2<Value>
    @usableFromInline var grooveBValue: SIMD2<Value>
    @usableFromInline var anchorBValue: SIMD2<Value>
    @usableFromInline var grooveTN: SIMD2<Value> = .zero
    @usableFromInline var clampValue: Value = 0
    @usableFromInline var r1: SIMD2<Value> = .zero
    @usableFromInline var r2: SIMD2<Value> = .zero
    @usableFromInline var k: Value.Matrix2x2 = Value.matrix(.zero, .zero)
    @usableFromInline var jAcc: SIMD2<Value> = .zero
    @usableFromInline var bias: SIMD2<Value> = .zero

    /// The groove from `grooveA` to `grooveB` on `a`, and `anchorB` on `b`,
    /// each in its body's coordinates.
    @inlinable
    public init<A: PhysicsBody, B: PhysicsBody>(
        _ a: A, _ b: B, grooveA: SIMD2<Value>, grooveB: SIMD2<Value>, anchorB: SIMD2<Value>
    ) where A.Value == Value, B.Value == Value {
        grooveAValue = grooveA
        grooveBValue = grooveB
        grooveN = (grooveB - grooveA).normalized.perp
        anchorBValue = anchorB
        constraintState = ConstraintState(a, b)
    }

    /// The groove's first end, on body A.
    @inlinable
    public var grooveA: SIMD2<Value> {
        get { grooveAValue }
        set {
            grooveAValue = newValue
            grooveN = (grooveBValue - newValue).normalized.perp
            activateBodies()
        }
    }

    /// The groove's second end, on body A.
    @inlinable
    public var grooveB: SIMD2<Value> {
        get { grooveBValue }
        set {
            grooveBValue = newValue
            grooveN = (newValue - grooveAValue).normalized.perp
            activateBodies()
        }
    }

    /// The point on body B that rides the groove.
    @inlinable
    public var anchorB: SIMD2<Value> {
        get { anchorBValue }
        set { activateBodies(); anchorBValue = newValue }
    }

    @inlinable
    public func preStep(dt: Value) {
        let a = bodyA
        let b = bodyB

        // The groove in world coordinates…
        let ta = a.transform.transformPoint(grooveAValue)
        let tb = a.transform.transformPoint(grooveBValue)

        // …and its axis.
        let n = a.transform.transformVector(grooveN)
        let d = ta.dot(n)

        grooveTN = n
        r2 = b.transform.transformVector(anchorBValue - b.cog)

        // How far along the groove r2 is.
        let td = (b.p + r2).cross(n)

        // Held at an end, or anywhere between.
        if td <= ta.cross(n) {
            clampValue = 1
            r1 = ta - a.p
        } else if td >= tb.cross(n) {
            clampValue = -1
            r1 = tb - a.p
        } else {
            clampValue = 0
            r1 = (n.perp * -td + n * d) - a.p
        }

        k = kTensor(a, b, r1, r2)

        let delta = (b.p + r2) - (a.p + r1)
        bias = (delta * (-biasCoefficient(errorBias, dt) / dt)).clamped(toLength: maxBias)
    }

    @inlinable
    public func applyCachedImpulse(_ dtCoefficient: Value) {
        applyImpulses(bodyA, bodyB, r1, r2, jAcc * dtCoefficient)
    }

    /// `j` kept to what the groove allows: along its axis only, unless an
    /// end holds it.
    @inlinable
    func grooveConstrain(_ j: SIMD2<Value>, _ dt: Value) -> SIMD2<Value> {
        let n = grooveTN
        let jClamp = clampValue * j.cross(n) > 0 ? j : j.projected(onto: n)
        return jClamp.clamped(toLength: maxForce * dt)
    }

    @inlinable
    public func applyImpulse(dt: Value) {
        let a = bodyA
        let b = bodyB
        let vr = relativeVelocity(a, b, r1, r2)

        var j = Value.multiply(k, bias - vr)
        let jOld = jAcc
        jAcc = grooveConstrain(jOld + j, dt)
        j = jAcc - jOld

        applyImpulses(a, b, r1, r2, j)
    }

    @inlinable
    public var accumulatedImpulse: Value { jAcc.length }
}

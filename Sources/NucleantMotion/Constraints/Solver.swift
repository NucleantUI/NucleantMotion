//
//  Solver.swift
//  NucleantMotion
//
//  The impulse math contacts and joints share: relative velocities at
//  points on two bodies, impulses applied there, and effective masses.
//

/// How fast `r2` on `b` moves relative to `r1` on `a`.
@inlinable
func relativeVelocity<Value: MotionFloat>(
    _ a: Body<Value>, _ b: Body<Value>, _ r1: SIMD2<Value>, _ r2: SIMD2<Value>
) -> SIMD2<Value> {
    let v1 = a.v + r1.perp * a.w
    let v2 = b.v + r2.perp * b.w
    return v2 - v1
}

/// `relativeVelocity` along `n`.
@inlinable
func normalRelativeVelocity<Value: MotionFloat>(
    _ a: Body<Value>, _ b: Body<Value>, _ r1: SIMD2<Value>, _ r2: SIMD2<Value>, _ n: SIMD2<Value>
) -> Value {
    relativeVelocity(a, b, r1, r2).dot(n)
}

/// `j` on `b` at `r2`, and `-j` on `a` at `r1`.
@inlinable
func applyImpulses<Value: MotionFloat>(
    _ a: Body<Value>, _ b: Body<Value>, _ r1: SIMD2<Value>, _ r2: SIMD2<Value>, _ j: SIMD2<Value>
) {
    a.applyImpulse(-j, at: r1)
    b.applyImpulse(j, at: r2)
}

/// The same for the bias velocities.
@inlinable
func applyBiasImpulses<Value: MotionFloat>(
    _ a: Body<Value>, _ b: Body<Value>, _ r1: SIMD2<Value>, _ r2: SIMD2<Value>, _ j: SIMD2<Value>
) {
    a.applyBiasImpulse(-j, at: r1)
    b.applyBiasImpulse(j, at: r2)
}

/// One body's share of the inverse effective mass along `n` at `r`.
@inlinable
func kScalarBody<Value: MotionFloat>(_ body: Body<Value>, _ r: SIMD2<Value>, _ n: SIMD2<Value>) -> Value {
    let rcn = r.cross(n)
    return body.mInv + body.iInv * rcn * rcn
}

/// The inverse effective mass of two bodies along `n` at `r1` and `r2`.
@inlinable
func kScalar<Value: MotionFloat>(
    _ a: Body<Value>, _ b: Body<Value>, _ r1: SIMD2<Value>, _ r2: SIMD2<Value>, _ n: SIMD2<Value>
) -> Value {
    let value = kScalarBody(a, r1, n) + kScalarBody(b, r2, n)
    assert(value != 0, "Unsolvable collision or constraint.")
    return value
}

/// The effective mass of two bodies at `r1` and `r2` on both axes at once:
/// the inverse of their combined inverse mass matrix.
@inlinable
func kTensor<Value: MotionFloat>(
    _ a: Body<Value>, _ b: Body<Value>, _ r1: SIMD2<Value>, _ r2: SIMD2<Value>
) -> Value.Matrix2x2 {
    let massSum = a.mInv + b.mInv

    // Identity · massSum to start…
    var k11 = massSum, k12: Value = 0
    var k21: Value = 0, k22 = massSum

    // …with what r1 adds…
    let aInv = a.iInv
    let r1xsq = r1.x * r1.x * aInv
    let r1ysq = r1.y * r1.y * aInv
    let r1nxy = -r1.x * r1.y * aInv
    k11 += r1ysq; k12 += r1nxy
    k21 += r1nxy; k22 += r1xsq

    // …and what r2 adds.
    let bInv = b.iInv
    let r2xsq = r2.x * r2.x * bInv
    let r2ysq = r2.y * r2.y * bInv
    let r2nxy = -r2.x * r2.y * bInv
    k11 += r2ysq; k12 += r2nxy
    k21 += r2nxy; k22 += r2xsq

    assert(k11 * k22 - k12 * k21 != 0, "Unsolvable constraint.")
    return Value.inverse(Value.matrix(SIMD2(k11, k21), SIMD2(k12, k22)))
}

/// The share of an error a joint corrects in a step of `dt`.
@inlinable
func biasCoefficient<Value: MotionFloat>(_ errorBias: Value, _ dt: Value) -> Value {
    1 - Value.pow(errorBias, dt)
}

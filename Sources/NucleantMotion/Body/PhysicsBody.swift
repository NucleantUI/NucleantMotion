//
//  PhysicsBody.swift
//  NucleantMotion
//

/// What a body is and does: the API of `Body`, for any class that has one.
///
/// `Body` conforms as itself. A class of your own — a piece of debris that
/// also knows how it is drawn, a player — conforms by handing over the
/// `Body` it holds as `base`, and then has the whole API, and can be added
/// to a `Space` as it is:
///
/// ```swift
/// final class Crate: PhysicsBody {
///     let base = Body<Double>(mass: 1, moment: momentForBox(mass: 1, width: 20, height: 20))
///     let sprite: SpriteNode
/// }
///
/// space.add(crate)
/// crate.applyImpulse(SIMD2(0, -300), atLocalPoint: .zero)
/// ```
///
/// A setter wakes the body up when it is asleep.
public protocol PhysicsBody: AnyObject {
    associatedtype Value: MotionFloat
    /// The body all of this reads and changes.
    var base: Body<Value> { get }
}

extension PhysicsBody {

    // MARK: - Type and space

    /// Dynamic, kinematic or static. Changing it moves the body, and its
    /// shapes, to where that type is kept in its space.
    @inlinable
    public var type: BodyType {
        get { base.bodyType }
        set { base.setType(newValue) }
    }

    /// The space it was added to.
    @inlinable
    public var space: Space<Value>? { base.space }

    /// Whether it is asleep: still long enough, with everything it touches,
    /// for its space to stop simulating it until something wakes it.
    @inlinable
    public var isSleeping: Bool { base.sleepingRoot != nil }

    /// Wakes it, and the bodies asleep with it.
    @inlinable
    public func activate() { base.activate() }

    /// Wakes every body touching this static one; only those touching
    /// `shape` when it is given.
    @inlinable
    public func activateStatic<S: PhysicsShape>(touching shape: S) where S.Value == Value {
        base.activateStatic(filter: ShapeHandle(shape.base))
    }

    /// Wakes every body touching this static one.
    @inlinable
    public func activateStatic() { base.activateStatic(filter: nil) }

    /// Puts it to sleep now, whatever it is touching. Its space must have a
    /// `sleepTimeThreshold`, and must not be stepping.
    @inlinable
    public func sleep() { base.putToSleep(group: nil) }

    /// Puts it to sleep in the same group as `group`, which must be asleep:
    /// waking one wakes the other.
    @inlinable
    public func sleep<B: PhysicsBody>(with group: B) where B.Value == Value { base.putToSleep(group: group.base) }

    // MARK: - Mass

    /// Its mass. Only a dynamic body has one to set.
    @inlinable
    public var mass: Value {
        get { base.m }
        set { base.setMass(newValue) }
    }

    /// Its moment of inertia: how hard it is to turn.
    @inlinable
    public var moment: Value {
        get { base.i }
        set { base.setMoment(newValue) }
    }

    /// Where its mass is centered, in its own coordinates. The body turns
    /// about it.
    @inlinable
    public var centerOfGravity: SIMD2<Value> {
        get { base.cog }
        set {
            base.activate()
            base.cog = newValue
            base.assertSane()
        }
    }

    // MARK: - Position and motion

    /// Where its origin is. Setting it moves the body there in one jump:
    /// reindex its shapes (`Space.reindexShapes(for:)`) when it is static,
    /// for queries to find it there before the next step.
    @inlinable
    public var position: SIMD2<Value> {
        get { base.origin }
        set { base.setPosition(newValue) }
    }

    /// The velocity of its center of gravity.
    @inlinable
    public var velocity: SIMD2<Value> {
        get { base.v }
        set {
            base.activate()
            base.v = newValue
            base.assertSane()
        }
    }

    /// The force on it, applied in the next step and then cleared.
    @inlinable
    public var force: SIMD2<Value> {
        get { base.f }
        set {
            base.activate()
            base.f = newValue
            base.assertSane()
        }
    }

    /// Its rotation, radians.
    @inlinable
    public var angle: Value {
        get { base.a }
        set { base.setAngle(newValue) }
    }

    /// How fast it turns, radians a second.
    @inlinable
    public var angularVelocity: Value {
        get { base.w }
        set {
            base.activate()
            base.w = newValue
            base.assertSane()
        }
    }

    /// The torque on it, applied in the next step and then cleared.
    @inlinable
    public var torque: Value {
        get { base.t }
        set {
            base.activate()
            base.t = newValue
            base.assertSane()
        }
    }

    /// Its rotation as a unit vector: (cos `angle`, sin `angle`).
    @inlinable
    public var rotation: SIMD2<Value> { base.transform.x }

    /// Its own coordinates to the world's: where it is and how it is turned,
    /// to draw it with.
    @inlinable
    public var transform: Transform2D<Value> { base.transform }

    /// Its kinetic energy, linear and angular.
    @inlinable
    public var kineticEnergy: Value { base.energy }

    // MARK: - Coordinates

    /// `point`, in the body's own coordinates, in the world's.
    @inlinable
    public func localToWorld(_ point: SIMD2<Value>) -> SIMD2<Value> {
        base.transform.transformPoint(point)
    }

    /// `point`, in the world's coordinates, in the body's own.
    @inlinable
    public func worldToLocal(_ point: SIMD2<Value>) -> SIMD2<Value> {
        base.transform.rigidInverted.transformPoint(point)
    }

    /// How fast the body's point at `point` (world coordinates) is moving.
    @inlinable
    public func velocity(atWorldPoint point: SIMD2<Value>) -> SIMD2<Value> {
        let body = base
        let r = point - body.transform.transformPoint(body.cog)
        return body.v + r.perp * body.w
    }

    /// How fast the body's point at `point` (its own coordinates) is moving.
    @inlinable
    public func velocity(atLocalPoint point: SIMD2<Value>) -> SIMD2<Value> {
        let body = base
        let r = body.transform.transformVector(point - body.cog)
        return body.v + r.perp * body.w
    }

    // MARK: - Forces and impulses

    /// Adds `force` (world coordinates) at `point` (world coordinates) to
    /// the next step: a push, and a torque when `point` is off its center
    /// of gravity.
    @inlinable
    public func applyForce(_ force: SIMD2<Value>, atWorldPoint point: SIMD2<Value>) {
        let body = base
        body.activate()
        body.f += force
        let r = point - body.transform.transformPoint(body.cog)
        body.t += r.cross(force)
    }

    /// Adds `force` (the body's coordinates) at `point` (the body's
    /// coordinates) to the next step.
    @inlinable
    public func applyForce(_ force: SIMD2<Value>, atLocalPoint point: SIMD2<Value>) {
        let transform = base.transform
        applyForce(transform.transformVector(force), atWorldPoint: transform.transformPoint(point))
    }

    /// Changes its velocity at once by `impulse` (world coordinates) at
    /// `point` (world coordinates).
    @inlinable
    public func applyImpulse(_ impulse: SIMD2<Value>, atWorldPoint point: SIMD2<Value>) {
        let body = base
        body.activate()
        let r = point - body.transform.transformPoint(body.cog)
        body.applyImpulse(impulse, at: r)
    }

    /// Changes its velocity at once by `impulse` (the body's coordinates)
    /// at `point` (the body's coordinates).
    @inlinable
    public func applyImpulse(_ impulse: SIMD2<Value>, atLocalPoint point: SIMD2<Value>) {
        let transform = base.transform
        applyImpulse(transform.transformVector(impulse), atWorldPoint: transform.transformPoint(point))
    }

    // MARK: - Integration

    /// Replaces how a step updates the velocity: called with the body,
    /// gravity, the damping for the step and the step. `nil` puts the usual
    /// one back; `integrateVelocity` is it, to call from your own.
    @inlinable
    public var velocityUpdate: ((Body<Value>, SIMD2<Value>, Value, Value) -> Void)? {
        get { base.velocityUpdate }
        set { base.velocityUpdate = newValue }
    }

    /// Replaces how a step updates the position: called with the body and
    /// the step. `nil` puts the usual one back; `integratePosition` is it.
    @inlinable
    public var positionUpdate: ((Body<Value>, Value) -> Void)? {
        get { base.positionUpdate }
        set { base.positionUpdate = newValue }
    }

    /// The usual velocity update: gravity, damping, then the force and
    /// torque, which are cleared.
    @inlinable
    public func integrateVelocity(gravity: SIMD2<Value>, damping: Value, dt: Value) {
        base.updateVelocity(gravity: gravity, damping: damping, dt: dt)
    }

    /// The usual position update.
    @inlinable
    public func integratePosition(dt: Value) {
        base.updatePosition(dt: dt)
    }

    // MARK: - What is attached

    /// The shapes on it that are in its space.
    @inlinable
    public var shapes: [ShapeReference<Value>] { base.shapes }

    /// The constraints on it that are in its space.
    @inlinable
    public var constraints: [ConstraintReference<Value>] { base.constraints.map(ConstraintReference.init) }

    /// Calls `body` with each arbiter — each contact with another shape —
    /// this body has from the last step, its shapes first in each.
    @inlinable
    public func forEachArbiter(_ body: (Arbiter<Value>) -> Void) {
        let owner = base
        owner.eachArbiter { arbiter in
            let swapped = arbiter.swapped
            arbiter.swapped = owner === arbiter.bodyB
            body(arbiter)
            arbiter.swapped = swapped
        }
    }
}

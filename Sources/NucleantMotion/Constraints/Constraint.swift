//
//  Constraint.swift
//  NucleantMotion
//

/// A joint between two bodies: what keeps them a distance apart, pinned at a
/// point, sprung, geared, driven.
///
/// The kinds are `PinJoint`, `SlideJoint`, `PivotJoint`, `GrooveJoint`,
/// `DampedSpring`, `DampedRotarySpring`, `RotaryLimitJoint`,
/// `RatchetJoint`, `GearJoint` and `SimpleMotor`; what they all have is the
/// `PhysicsConstraint` API. To join a body to the world, join it to the
/// space's `staticBody`.
public class Constraint<Value: MotionFloat>: PhysicsConstraint {
    @usableFromInline weak var space: Space<Value>?
    /// The two bodies.
    public let bodyA: Body<Value>
    public let bodyB: Body<Value>

    @usableFromInline var maxForce: Value = .infinity
    @usableFromInline var errorBias: Value = Value.pow(1 - 0.1, 60)
    @usableFromInline var maxBias: Value = .infinity
    @usableFromInline var collideBodies = true
    @usableFromInline var preSolve: ((Constraint, Space<Value>) -> Void)?
    @usableFromInline var postSolve: ((Constraint, Space<Value>) -> Void)?

    /// Yours to point at whatever this constraint stands for.
    public var userData: UnsafeMutableRawPointer?

    @inlinable
    init(_ a: Body<Value>, _ b: Body<Value>) {
        bodyA = a
        bodyB = b
    }

    @inlinable
    public var base: Constraint<Value> { self }

    // MARK: - What each kind fills in

    @inlinable
    func preStep(dt: Value) {}

    @inlinable
    func applyCachedImpulse(_ dtCoefficient: Value) {}

    @inlinable
    func applyImpulse(dt: Value) {}

    /// The impulse it applied in the last step.
    @inlinable
    var impulse: Value { 0 }

    @inlinable
    func activateBodies() {
        bodyA.activate()
        bodyB.activate()
    }
}

/// The constraint API, for `Constraint`s and any class that has one.
///
/// Every constraint conforms as itself. A class of your own conforms by
/// handing over the constraint it holds as `base`, and can then be added to
/// a `Space` as it is. A setter wakes both bodies.
public protocol PhysicsConstraint: AnyObject {
    associatedtype Value: MotionFloat
    /// The constraint all of this reads and changes.
    var base: Constraint<Value> { get }
}

extension PhysicsConstraint {

    /// The space it was added to.
    @inlinable
    public var space: Space<Value>? { base.space }

    /// The most force it applies to hold: infinity, the default, has no
    /// limit.
    @inlinable
    public var maxForce: Value {
        get { base.maxForce }
        set {
            precondition(newValue >= 0, "maxForce must be positive.")
            base.activateBodies()
            base.maxForce = newValue
        }
    }

    /// The share of its error left after a second: how fast it pulls the
    /// bodies back. 0.9⁶⁰ — a tenth corrected each 1/60 s — to start with.
    @inlinable
    public var errorBias: Value {
        get { base.errorBias }
        set {
            precondition(newValue >= 0, "errorBias must be positive.")
            base.activateBodies()
            base.errorBias = newValue
        }
    }

    /// The fastest it corrects its error.
    @inlinable
    public var maxBias: Value {
        get { base.maxBias }
        set {
            precondition(newValue >= 0, "maxBias must be positive.")
            base.activateBodies()
            base.maxBias = newValue
        }
    }

    /// Whether the two bodies still collide with each other. True to start
    /// with.
    @inlinable
    public var collideBodies: Bool {
        get { base.collideBodies }
        set {
            base.activateBodies()
            base.collideBodies = newValue
        }
    }

    /// Runs each step before the solver: change the constraint for the step.
    @inlinable
    public var preSolve: ((Constraint<Value>, Space<Value>) -> Void)? {
        get { base.preSolve }
        set { base.preSolve = newValue }
    }

    /// Runs each step after the solver: read the impulse.
    @inlinable
    public var postSolve: ((Constraint<Value>, Space<Value>) -> Void)? {
        get { base.postSolve }
        set { base.postSolve = newValue }
    }

    /// The impulse it applied in the last step. Divided by the step, the
    /// force it took: to break a joint pulled too hard.
    @inlinable
    public var impulse: Value { base.impulse }
}

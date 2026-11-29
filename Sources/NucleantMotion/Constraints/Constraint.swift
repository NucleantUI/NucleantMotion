//
//  Constraint.swift
//  NucleantMotion
//

/// What the engine keeps for every constraint, whatever its kind: its two
/// bodies, its limits and callbacks, its space.
///
/// Each constraint stores one, made from its two bodies. Read and change
/// it through the `PhysicsConstraint` API.
public struct ConstraintState<Value: MotionFloat> {
    @usableFromInline weak var space: Space<Value>?
    @usableFromInline let bodyA: Body<Value>
    @usableFromInline let bodyB: Body<Value>
    @usableFromInline var maxForce: Value = .infinity
    @usableFromInline var errorBias: Value = Value.pow(1 - 0.1, 60)
    @usableFromInline var maxBias: Value = .infinity
    @usableFromInline var collideBodies = true
    @usableFromInline var preSolve: ((Space<Value>) -> Void)?
    @usableFromInline var postSolve: ((Space<Value>) -> Void)?
    @usableFromInline var userData: UnsafeMutableRawPointer?

    /// The state of a constraint between `a` and `b`.
    @inlinable
    public init<A: PhysicsBody, B: PhysicsBody>(_ a: A, _ b: B) where A.Value == Value, B.Value == Value {
        bodyA = a.base
        bodyB = b.base
    }
}

/// The constraint API: what any class that is, or has, a constraint can do.
///
/// Every `Constraint` — every joint — is its own `base`. A class of your
/// own conforms by handing over the joint it holds as `base`, and can then
/// be added to a `Space` as it is. A setter wakes both bodies.
public protocol PhysicsConstraint: AnyObject {
    associatedtype Value: MotionFloat
    associatedtype Base: Constraint where Base.Value == Value
    /// The constraint all of this reads and changes.
    var base: Base { get }
}

/// A joint between two bodies: what keeps them a distance apart, pinned at a
/// point, sprung, geared, driven.
///
/// The kinds are `PinJoint`, `SlideJoint`, `PivotJoint`, `GrooveJoint`,
/// `DampedSpring`, `DampedRotarySpring`, `RotaryLimitJoint`,
/// `RatchetJoint`, `GearJoint` and `SimpleMotor`, each its own `base`. A
/// kind of your own conforms with its state and the three solver steps: the
/// space runs it like the others. To join a body to the world, join it to
/// the space's `staticBody`.
public protocol Constraint: PhysicsConstraint where Base == Self {
    /// What the engine keeps for this constraint.
    var constraintState: ConstraintState<Value> { get set }

    /// Before the solver, once a step: what the step needs worked out.
    func preStep(dt: Value)

    /// The last step's impulse again, scaled by `dtCoefficient` for a step
    /// of another length, to start the solver from.
    func applyCachedImpulse(_ dtCoefficient: Value)

    /// One pass of the solver.
    func applyImpulse(dt: Value)

    /// The impulse it applied in the last step.
    var accumulatedImpulse: Value { get }
}

extension Constraint {
    @inlinable
    public var base: Self { self }

    /// Nothing to carry over: springs, which start each step afresh.
    @inlinable
    public func applyCachedImpulse(_ dtCoefficient: Value) {}

    @inlinable
    func activateBodies() {
        constraintState.bodyA.activate()
        constraintState.bodyB.activate()
    }
}

extension PhysicsConstraint {

    /// The space it was added to.
    @inlinable
    public var space: Space<Value>? { base.constraintState.space }

    /// The first body.
    @inlinable
    public var bodyA: Body<Value> { base.constraintState.bodyA }

    /// The second body.
    @inlinable
    public var bodyB: Body<Value> { base.constraintState.bodyB }

    /// The most force it applies to hold: infinity, the default, has no
    /// limit.
    @inlinable
    public var maxForce: Value {
        get { base.constraintState.maxForce }
        set {
            precondition(newValue >= 0, "maxForce must be positive.")
            base.activateBodies()
            base.constraintState.maxForce = newValue
        }
    }

    /// The share of its error left after a second: how fast it pulls the
    /// bodies back. 0.9⁶⁰ — a tenth corrected each 1/60 s — to start with.
    @inlinable
    public var errorBias: Value {
        get { base.constraintState.errorBias }
        set {
            precondition(newValue >= 0, "errorBias must be positive.")
            base.activateBodies()
            base.constraintState.errorBias = newValue
        }
    }

    /// The fastest it corrects its error.
    @inlinable
    public var maxBias: Value {
        get { base.constraintState.maxBias }
        set {
            precondition(newValue >= 0, "maxBias must be positive.")
            base.activateBodies()
            base.constraintState.maxBias = newValue
        }
    }

    /// Whether the two bodies still collide with each other. True to start
    /// with.
    @inlinable
    public var collideBodies: Bool {
        get { base.constraintState.collideBodies }
        set {
            base.activateBodies()
            base.constraintState.collideBodies = newValue
        }
    }

    /// Runs each step before the solver: change the constraint for the step.
    @inlinable
    public var preSolve: ((Space<Value>) -> Void)? {
        get { base.constraintState.preSolve }
        set { base.constraintState.preSolve = newValue }
    }

    /// Runs each step after the solver: read the impulse.
    @inlinable
    public var postSolve: ((Space<Value>) -> Void)? {
        get { base.constraintState.postSolve }
        set { base.constraintState.postSolve = newValue }
    }

    /// Yours to point at whatever this constraint stands for.
    @inlinable
    public var userData: UnsafeMutableRawPointer? {
        get { base.constraintState.userData }
        set { base.constraintState.userData = newValue }
    }

    /// The impulse it applied in the last step. Divided by the step, the
    /// force it took: to break a joint pulled too hard.
    @inlinable
    public var impulse: Value { base.accumulatedImpulse }
}

// MARK: - Erased

/// What the space calls on a constraint it holds by pointer: the solver
/// steps and the state it reads, made once for the constraint's own type,
/// so each call runs that type's specialized code.
@usableFromInline
struct ConstraintWitness<Value: MotionFloat> {
    @usableFromInline let preStep: (UnsafeMutableRawPointer, Value) -> Void
    @usableFromInline let applyCachedImpulse: (UnsafeMutableRawPointer, Value) -> Void
    @usableFromInline let applyImpulse: (UnsafeMutableRawPointer, Value) -> Void
    @usableFromInline let impulse: (UnsafeMutableRawPointer) -> Value
    @usableFromInline let collideBodies: (UnsafeMutableRawPointer) -> Bool
    @usableFromInline let preSolve: (UnsafeMutableRawPointer) -> ((Space<Value>) -> Void)?
    @usableFromInline let postSolve: (UnsafeMutableRawPointer) -> ((Space<Value>) -> Void)?
    @usableFromInline let setSpace: (UnsafeMutableRawPointer, Space<Value>?) -> Void
    @usableFromInline let release: (UnsafeMutableRawPointer) -> Void

    @inlinable
    init<C: Constraint>(_: C.Type) where C.Value == Value {
        preStep = { Unmanaged<C>.fromOpaque($0).takeUnretainedValue().preStep(dt: $1) }
        applyCachedImpulse = { Unmanaged<C>.fromOpaque($0).takeUnretainedValue().applyCachedImpulse($1) }
        applyImpulse = { Unmanaged<C>.fromOpaque($0).takeUnretainedValue().applyImpulse(dt: $1) }
        impulse = { Unmanaged<C>.fromOpaque($0).takeUnretainedValue().accumulatedImpulse }
        collideBodies = { Unmanaged<C>.fromOpaque($0).takeUnretainedValue().constraintState.collideBodies }
        preSolve = { Unmanaged<C>.fromOpaque($0).takeUnretainedValue().constraintState.preSolve }
        postSolve = { Unmanaged<C>.fromOpaque($0).takeUnretainedValue().constraintState.postSolve }
        setSpace = { Unmanaged<C>.fromOpaque($0).takeUnretainedValue().constraintState.space = $1 }
        release = { Unmanaged<C>.fromOpaque($0).release() }
    }
}

/// A constraint as the space keeps it: a pointer to it, its bodies, and
/// its type's witness. The space holds one retain on it from `add` to
/// `remove`.
@usableFromInline
struct ConstraintHandle<Value: MotionFloat> {
    @usableFromInline let object: UnsafeMutableRawPointer
    @usableFromInline unowned(unsafe) let bodyA: Body<Value>
    @usableFromInline unowned(unsafe) let bodyB: Body<Value>
    @usableFromInline let type: ObjectIdentifier
    @usableFromInline let witness: ConstraintWitness<Value>

    /// A handle that holds a retain on `constraint`: release it once.
    @inlinable
    init<C: Constraint>(retaining constraint: C) where C.Value == Value {
        object = Unmanaged.passRetained(constraint).toOpaque()
        bodyA = constraint.constraintState.bodyA
        bodyB = constraint.constraintState.bodyB
        type = ObjectIdentifier(C.self)
        witness = ConstraintWitness(C.self)
    }

    @inlinable func preStep(dt: Value) { witness.preStep(object, dt) }
    @inlinable func applyCachedImpulse(_ dtCoefficient: Value) { witness.applyCachedImpulse(object, dtCoefficient) }
    @inlinable func applyImpulse(dt: Value) { witness.applyImpulse(object, dt) }
    @inlinable var impulse: Value { witness.impulse(object) }
    @inlinable var collideBodies: Bool { witness.collideBodies(object) }
    @inlinable var preSolve: ((Space<Value>) -> Void)? { witness.preSolve(object) }
    @inlinable var postSolve: ((Space<Value>) -> Void)? { witness.postSolve(object) }
    @inlinable func setSpace(_ space: Space<Value>?) { witness.setSpace(object, space) }
    @inlinable func release() { witness.release(object) }
}

/// One constraint of whatever kind: what a body is joined by.
///
/// `as(_:)` gives the joint itself when it is of that kind. Two references
/// are equal when they are to the same constraint.
public struct ConstraintReference<Value: MotionFloat>: Hashable {
    @usableFromInline let handle: ConstraintHandle<Value>

    @inlinable
    init(_ handle: ConstraintHandle<Value>) {
        self.handle = handle
    }

    @inlinable
    public static func == (lhs: ConstraintReference, rhs: ConstraintReference) -> Bool {
        lhs.handle.object == rhs.handle.object
    }

    @inlinable
    public func hash(into hasher: inout Hasher) {
        hasher.combine(handle.object)
    }

    /// The constraint as `type`, when it is one.
    @inlinable
    public func `as`<C: Constraint>(_ type: C.Type) -> C? where C.Value == Value {
        guard handle.type == ObjectIdentifier(C.self) else { return nil }
        return Unmanaged<C>.fromOpaque(handle.object).takeUnretainedValue()
    }

    /// Whether this is `constraint`, or the one a class of yours holds.
    @inlinable
    public func refers<C: PhysicsConstraint>(to constraint: C) -> Bool where C.Value == Value {
        handle.object == Unmanaged.passUnretained(constraint.base).toOpaque()
    }

    @inlinable
    public var bodyA: Body<Value> { handle.bodyA }

    @inlinable
    public var bodyB: Body<Value> { handle.bodyB }

    @inlinable
    public var impulse: Value { handle.impulse }

    @inlinable
    public var collideBodies: Bool { handle.collideBodies }
}

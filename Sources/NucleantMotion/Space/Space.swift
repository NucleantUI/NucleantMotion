//
//  Space.swift
//  NucleantMotion
//

/// The key an arbiter is cached under: its two shapes, either order.
@usableFromInline
struct ArbiterKey: Hashable {
    @usableFromInline let low: Int
    @usableFromInline let high: Int

    @inlinable
    init(_ a: Int, _ b: Int) {
        low = Swift.min(a, b)
        high = Swift.max(a, b)
    }
}

/// The key a collision handler is kept under: its two types, either order.
@usableFromInline
struct HandlerKey: Hashable {
    @usableFromInline let low: CollisionType
    @usableFromInline let high: CollisionType

    @inlinable
    init(_ a: CollisionType, _ b: CollisionType) {
        low = Swift.min(a, b)
        high = Swift.max(a, b)
    }
}

/// A callback to run once the space is no longer stepping.
@usableFromInline
struct PostStepCallback<Value: MotionFloat> {
    @usableFromInline var key: ObjectIdentifier?
    @usableFromInline var action: ((Space<Value>) -> Void)?

    @inlinable
    init(key: ObjectIdentifier?, action: @escaping (Space<Value>) -> Void) {
        self.key = key
        self.action = action
    }
}

/// The world a simulation runs in: its bodies, their shapes and the
/// constraints between them, stepped forward in time.
///
/// ```swift
/// let space = Space<Double>()
/// space.gravity = SIMD2(0, 900)
///
/// let ground = SegmentShape(body: space.staticBody, from: SIMD2(0, 400), to: SIMD2(800, 400), radius: 1)
/// space.add(ground)
///
/// let ball = Body<Double>(mass: 1, moment: momentForCircle(mass: 1, innerRadius: 0, outerRadius: 10))
/// space.add(ball)
/// space.add(CircleShape(body: ball, radius: 10))
///
/// space.step(1.0 / 60)
/// ```
///
/// Its API is `PhysicsSpace`'s, which a class of your own can have too by
/// holding a space as its `base`. Nothing may be added or removed while it
/// steps or runs a query — from a collision callback, say: put such changes
/// in a post-step callback.
public final class Space<Value: MotionFloat>: PhysicsSpace {
    @usableFromInline var iterations = 10
    @usableFromInline var gravity: SIMD2<Value> = .zero
    @usableFromInline var damping: Value = 1
    @usableFromInline var idleSpeedThreshold: Value = 0
    @usableFromInline var sleepTimeThreshold: Value = .infinity
    @usableFromInline var collisionSlop: Value = 0.1
    @usableFromInline var collisionBias: Value = Value.pow(1 - 0.1, 60)
    @usableFromInline var collisionPersistence: UInt = 3

    /// Yours to point at whatever this space stands for.
    public var userData: UnsafeMutableRawPointer?

    @usableFromInline var stamp: UInt = 0
    @usableFromInline var currentDt: Value = 0

    @usableFromInline var dynamicBodies: [Body<Value>] = []
    @usableFromInline var staticBodies: [Body<Value>] = []
    /// Bodies woken while the space was locked, to activate once it is not.
    @usableFromInline var rousedBodies: [Body<Value>] = []
    /// The roots of the components that are asleep.
    @usableFromInline var sleepingComponents: [Body<Value>] = []

    @usableFromInline var shapeIDCounter = 0
    @usableFromInline let staticShapes: BBTree<Value>
    @usableFromInline let dynamicShapes: BBTree<Value>

    @usableFromInline var constraints: [Constraint<Value>] = []

    /// The arbiters solved this step.
    @usableFromInline var arbiters: [Arbiter<Value>] = []
    /// Every arbiter of shapes touching, or touching recently.
    @usableFromInline var cachedArbiters: [ArbiterKey: Arbiter<Value>] = [:]
    @usableFromInline var pooledArbiters: [Arbiter<Value>] = []

    @usableFromInline var locked = 0

    @usableFromInline var usesWildcards = false
    @usableFromInline var collisionHandlers: [HandlerKey: CollisionHandler<Value>] = [:]
    @usableFromInline var defaultHandler: CollisionHandler<Value>
    /// Stands in for a wildcard handler a type has none of.
    @usableFromInline let doNothingHandler: CollisionHandler<Value>

    @usableFromInline var skipPostStep = false
    @usableFromInline var postStepCallbacks: [PostStepCallback<Value>] = []

    /// The space's own static body, for the ground and walls: no need to
    /// make one or add it.
    public let staticBody: Body<Value>

    @inlinable
    public init() {
        staticShapes = BBTree(staticIndex: nil, usesVelocity: false)
        dynamicShapes = BBTree(staticIndex: staticShapes, usesVelocity: true)
        doNothingHandler = .doingNothing()
        defaultHandler = .doingNothing()
        staticBody = Body(type: .static)
        staticBody.space = self
    }

    deinit {
        // Bodies and shapes may outlive their space: take them out of it, so
        // they hold nothing of it and can go into another.
        var bodies = dynamicBodies + staticBodies + [staticBody]
        for root in sleepingComponents {
            root.eachInComponent { bodies.append($0) }
        }
        for body in bodies {
            body.space = nil
            body.arbiterList = nil
            body.sleepingRoot = nil
            body.sleepingNext = nil
            for shape in body.shapes {
                shape.space = nil
            }
            for constraint in body.constraints {
                constraint.space = nil
            }
            body.shapes = []
            body.constraints = []
        }
    }

    @inlinable
    public var base: Space<Value> { self }

    // MARK: - Locking

    @inlinable
    func assertUnlocked() {
        precondition(locked == 0, "This operation cannot be done safely during a call to step() or during a query. Put these calls into a post-step callback.")
    }

    @inlinable
    func lock() {
        locked += 1
    }

    @inlinable
    func unlock(runPostStep: Bool) {
        locked -= 1
        precondition(locked >= 0, "Internal error: Space lock underflow.")
        guard locked == 0 else { return }

        let waking = rousedBodies
        rousedBodies.removeAll(keepingCapacity: true)
        for body in waking {
            activateBody(body)
        }

        if locked == 0 && runPostStep && !skipPostStep {
            skipPostStep = true
            var index = 0
            while index < postStepCallbacks.count {
                // Taken out first, in case it adds callbacks of its own.
                let action = postStepCallbacks[index].action
                postStepCallbacks[index].action = nil
                action?(self)
                index += 1
            }
            postStepCallbacks.removeAll(keepingCapacity: true)
            skipPostStep = false
        }
    }

    // MARK: - Post-step callbacks

    @inlinable
    func addPostStepCallback(key: ObjectIdentifier?, _ action: @escaping (Space<Value>) -> Void) -> Bool {
        if let key, postStepCallbacks.contains(where: { $0.key == key }) {
            return false
        }
        postStepCallbacks.append(PostStepCallback(key: key, action: action))
        return true
    }

    // MARK: - Collision handlers

    @inlinable
    func lookupHandler(_ a: CollisionType, _ b: CollisionType) -> CollisionHandler<Value>? {
        collisionHandlers[HandlerKey(a, b)]
    }

    /// Spaces run the slightly cheaper do-nothing default until a wildcard
    /// handler may be needed.
    @inlinable
    func useWildcardDefaultHandler() {
        if !usesWildcards {
            usesWildcards = true
            defaultHandler = .passingToWildcards(typeA: .wildcard, typeB: .wildcard)
        }
    }

    // MARK: - Adding and removing

    @inlinable
    func add(shape: CollisionShape<Value>) {
        precondition(shape.space !== self, "You have already added this shape to this space. You must not add it a second time.")
        precondition(shape.space == nil, "You have already added this shape to another space. You cannot add it to a second.")
        let body = shape.body
        precondition(body.space === self, "The shape's body must be added to the space before the shape.")
        assertUnlocked()

        let isStatic = body.bodyType == .static
        if !isStatic {
            body.activate()
        }
        body.addShape(shape)

        shape.hashid = shapeIDCounter
        shapeIDCounter += 1
        shape.update(body.transform)
        (isStatic ? staticShapes : dynamicShapes).insert(shape)
        shape.space = self
    }

    @inlinable
    func add(body: Body<Value>) {
        precondition(body.space !== self, "You have already added this body to this space. You must not add it a second time.")
        precondition(body.space == nil, "You have already added this body to another space. You cannot add it to a second.")
        assertUnlocked()

        if body.bodyType == .static {
            staticBodies.append(body)
        } else {
            dynamicBodies.append(body)
        }
        body.space = self
    }

    @inlinable
    func add(constraint: Constraint<Value>) {
        precondition(constraint.space !== self, "You have already added this constraint to this space. You must not add it a second time.")
        precondition(constraint.space == nil, "You have already added this constraint to another space. You cannot add it to a second.")
        assertUnlocked()

        let a = constraint.bodyA
        let b = constraint.bodyB
        a.activate()
        b.activate()
        constraints.append(constraint)
        a.constraints.append(constraint)
        if b !== a {
            b.constraints.append(constraint)
        }
        constraint.space = self
    }

    /// Drops the cached arbiters of `body` — only those of `shape` when it
    /// is given — running their separate callbacks when a shape is removed.
    @inlinable
    func filterArbiters(body: Body<Value>, shape: CollisionShape<Value>?) {
        lock()
        var removed: [ArbiterKey] = []
        for (key, arbiter) in cachedArbiters {
            // Matched on the shape, or on the body when there is none.
            let matches = (body === arbiter.bodyA && (shape == nil || shape === arbiter.a))
                || (body === arbiter.bodyB && (shape == nil || shape === arbiter.b))
            guard matches else { continue }

            if shape != nil && arbiter.state != .cached {
                // One of its shapes is going: separate, as invalidated.
                arbiter.state = .invalidated
                arbiter.handler.separate(arbiter, self)
            }
            arbiter.unthread()
            arbiters.removeFirstIdentical(arbiter)
            pooledArbiters.append(arbiter)
            removed.append(key)
        }
        for key in removed {
            cachedArbiters.removeValue(forKey: key)
        }
        unlock(runPostStep: true)
    }

    @inlinable
    func remove(shape: CollisionShape<Value>) {
        let body = shape.body
        precondition(shape.space === self, "Cannot remove a shape that was not added to the space. (Removed twice maybe?)")
        assertUnlocked()

        let isStatic = body.bodyType == .static
        if isStatic {
            body.activateStatic(filter: shape)
        } else {
            body.activate()
        }

        body.removeShape(shape)
        filterArbiters(body: body, shape: shape)
        (isStatic ? staticShapes : dynamicShapes).remove(shape)
        shape.space = nil
        shape.hashid = 0
    }

    @inlinable
    func remove(body: Body<Value>) {
        precondition(body !== staticBody, "Cannot remove the designated static body for the space.")
        precondition(body.space === self, "Cannot remove a body that was not added to the space. (Removed twice maybe?)")
        assertUnlocked()

        body.activate()
        if body.bodyType == .static {
            staticBodies.removeFirstIdentical(body)
        } else {
            dynamicBodies.removeFirstIdentical(body)
        }
        body.space = nil
    }

    @inlinable
    func remove(constraint: Constraint<Value>) {
        precondition(constraint.space === self, "Cannot remove a constraint that was not added to the space. (Removed twice maybe?)")
        assertUnlocked()

        constraint.bodyA.activate()
        constraint.bodyB.activate()
        constraints.removeFirstIdentical(constraint)
        constraint.bodyA.removeConstraint(constraint)
        constraint.bodyB.removeConstraint(constraint)
        constraint.space = nil
    }

    // MARK: - Iteration

    @inlinable
    func eachBody(_ body: (Body<Value>) -> Void) {
        lock()
        for item in dynamicBodies {
            body(item)
        }
        for item in staticBodies {
            body(item)
        }
        for root in sleepingComponents {
            root.eachInComponent(body)
        }
        unlock(runPostStep: true)
    }

    @inlinable
    func eachShape(_ body: (CollisionShape<Value>) -> Void) {
        lock()
        dynamicShapes.forEach(body)
        staticShapes.forEach(body)
        unlock(runPostStep: true)
    }

    @inlinable
    func eachConstraint(_ body: (Constraint<Value>) -> Void) {
        lock()
        for constraint in constraints {
            body(constraint)
        }
        unlock(runPostStep: true)
    }

    // MARK: - Indexing

    @inlinable
    func reindexStatic() {
        precondition(locked == 0, "You cannot manually reindex objects while the space is locked. Wait until the current query or step is complete.")
        staticShapes.forEach { $0.cacheBB() }
        staticShapes.reindex()
    }

    @inlinable
    func reindex(shape: CollisionShape<Value>) {
        precondition(locked == 0, "You cannot manually reindex objects while the space is locked. Wait until the current query or step is complete.")
        shape.cacheBB()
        // In whichever tree it is in.
        dynamicShapes.reindex(shape)
        staticShapes.reindex(shape)
    }

    @inlinable
    func reindexShapes(for body: Body<Value>) {
        for shape in body.shapes {
            reindex(shape: shape)
        }
    }
}

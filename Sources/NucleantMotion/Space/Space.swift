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

    /// The constraints solved each step: those of bodies awake.
    @usableFromInline var constraints: [ConstraintHandle<Value>] = []
    /// Every constraint added, asleep or awake, each holding one retain.
    @usableFromInline var addedConstraints: [ConstraintHandle<Value>] = []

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
                shape.handle.modify { $0.space = nil }
            }
            body.shapes = []
            body.constraints = []
        }
        // The retain each added constraint has been held by.
        for constraint in addedConstraints {
            constraint.setSpace(nil)
            constraint.release()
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
    func add<S: CollisionShape>(shape: S) where S.Value == Value {
        precondition(shape.shapeState.space !== self, "You have already added this shape to this space. You must not add it a second time.")
        precondition(shape.shapeState.space == nil, "You have already added this shape to another space. You cannot add it to a second.")
        let body = shape.shapeState.body
        precondition(body.space === self, "The shape's body must be added to the space before the shape.")
        assertUnlocked()

        let isStatic = body.bodyType == .static
        if !isStatic {
            body.activate()
        }
        // The body's list keeps the shape alive while it is in the space.
        body.addShape(shape.reference)

        shape.shapeState.hashid = shapeIDCounter
        shapeIDCounter += 1
        shape.shapeState.bb = shape.cacheData(body.transform)
        (isStatic ? staticShapes : dynamicShapes).insert(ShapeHandle(shape))
        shape.shapeState.space = self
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
    func add<C: Constraint>(constraint: C) where C.Value == Value {
        precondition(constraint.constraintState.space !== self, "You have already added this constraint to this space. You must not add it a second time.")
        precondition(constraint.constraintState.space == nil, "You have already added this constraint to another space. You cannot add it to a second.")
        assertUnlocked()

        let handle = ConstraintHandle(retaining: constraint)
        let a = handle.bodyA
        let b = handle.bodyB
        a.activate()
        b.activate()
        addedConstraints.append(handle)
        constraints.append(handle)
        a.constraints.append(handle)
        if b !== a {
            b.constraints.append(handle)
        }
        constraint.constraintState.space = self
    }

    /// Drops the cached arbiters of `body` — only those of `shape` when it
    /// is given — running their separate callbacks when a shape is removed.
    @inlinable
    func filterArbiters(body: Body<Value>, shape: ShapeHandle<Value>?) {
        lock()
        var removed: [ArbiterKey] = []
        for (key, arbiter) in cachedArbiters {
            // Matched on the shape, or on the body when there is none.
            let matches = (body === arbiter.bodyA && (shape == nil || shape == arbiter.a))
                || (body === arbiter.bodyB && (shape == nil || shape == arbiter.b))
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
    func remove<S: CollisionShape>(shape: S) where S.Value == Value {
        let body = shape.shapeState.body
        precondition(shape.shapeState.space === self, "Cannot remove a shape that was not added to the space. (Removed twice maybe?)")
        assertUnlocked()

        let handle = ShapeHandle(shape)
        let isStatic = body.bodyType == .static
        if isStatic {
            body.activateStatic(filter: handle)
        } else {
            body.activate()
        }

        body.removeShape(handle)
        filterArbiters(body: body, shape: handle)
        (isStatic ? staticShapes : dynamicShapes).remove(handle)
        shape.shapeState.space = nil
        shape.shapeState.hashid = 0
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
    func remove<C: Constraint>(constraint: C) where C.Value == Value {
        precondition(constraint.constraintState.space === self, "Cannot remove a constraint that was not added to the space. (Removed twice maybe?)")
        assertUnlocked()

        let object = Unmanaged.passUnretained(constraint).toOpaque()
        guard let handle = addedConstraints.first(where: { $0.object == object }) else { return }
        handle.bodyA.activate()
        handle.bodyB.activate()
        constraints.swapRemoveFirst { $0.object == object }
        addedConstraints.swapRemoveFirst { $0.object == object }
        handle.bodyA.removeConstraint(handle)
        handle.bodyB.removeConstraint(handle)
        constraint.constraintState.space = nil
        handle.release()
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
    func eachShape(_ body: (ShapeReference<Value>) -> Void) {
        lock()
        dynamicShapes.forEach { body($0.reference) }
        staticShapes.forEach { body($0.reference) }
        unlock(runPostStep: true)
    }

    @inlinable
    func eachConstraint(_ body: (ConstraintReference<Value>) -> Void) {
        lock()
        for constraint in addedConstraints {
            body(ConstraintReference(constraint))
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
    func reindex(shape: ShapeHandle<Value>) {
        precondition(locked == 0, "You cannot manually reindex objects while the space is locked. Wait until the current query or step is complete.")
        shape.cacheBB()
        // In whichever tree it is in.
        dynamicShapes.reindex(shape)
        staticShapes.reindex(shape)
    }

    @inlinable
    func reindexShapes(for body: Body<Value>) {
        for shape in body.shapes {
            reindex(shape: shape.handle)
        }
    }
}

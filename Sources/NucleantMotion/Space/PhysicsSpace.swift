//
//  PhysicsSpace.swift
//  NucleantMotion
//

/// What a space is and does: the API of `Space`, for any class that has one.
///
/// `Space` conforms as itself. A class of your own — a game's world that
/// also keeps its pieces — conforms by handing over the `Space` it holds as
/// `base`, and has the whole API:
///
/// ```swift
/// final class World: PhysicsSpace {
///     let base = Space<Double>()
///     var crates: [Crate] = []
/// }
///
/// world.gravity = SIMD2(0, 900)
/// world.step(1.0 / 60)
/// ```
public protocol PhysicsSpace: AnyObject {
    associatedtype Value: MotionFloat
    /// The space all of this reads and changes.
    var base: Space<Value> { get }
}

extension PhysicsSpace {

    // MARK: - Settings

    /// How many passes the solver makes each step: more is stiffer and
    /// slower. 10 to start with.
    @inlinable
    public var iterations: Int {
        get { base.iterations }
        set {
            precondition(newValue > 0, "Iterations must be positive and non-zero.")
            base.iterations = newValue
        }
    }

    /// The gravity every dynamic body falls with. Changing it wakes every
    /// body asleep.
    @inlinable
    public var gravity: SIMD2<Value> {
        get { base.gravity }
        set {
            let space = base
            space.gravity = newValue
            for root in space.sleepingComponents {
                root.activate()
            }
        }
    }

    /// The share of velocity a body keeps each second: 1 keeps it all, 0.9
    /// loses a tenth. Air resistance, simply.
    @inlinable
    public var damping: Value {
        get { base.damping }
        set {
            precondition(newValue >= 0, "Damping must be positive.")
            base.damping = newValue
        }
    }

    /// The speed under which a body counts as still, for sleeping. 0 takes
    /// the speed gravity gives in one step.
    @inlinable
    public var idleSpeedThreshold: Value {
        get { base.idleSpeedThreshold }
        set { base.idleSpeedThreshold = newValue }
    }

    /// How long a group of bodies must be still to fall asleep. Infinity,
    /// the default, never sleeps them.
    @inlinable
    public var sleepTimeThreshold: Value {
        get { base.sleepTimeThreshold }
        set { base.sleepTimeThreshold = newValue }
    }

    /// How much shapes may overlap: a little keeps contacts steady. 0.1 to
    /// start with.
    @inlinable
    public var collisionSlop: Value {
        get { base.collisionSlop }
        set { base.collisionSlop = newValue }
    }

    /// The share of an overlap left after a second: how fast shapes are
    /// pushed apart. 0.9⁶⁰ — a tenth corrected each 1/60 s — to start with.
    @inlinable
    public var collisionBias: Value {
        get { base.collisionBias }
        set { base.collisionBias = newValue }
    }

    /// How many steps an arbiter is kept after its shapes part, in case they
    /// touch again.
    @inlinable
    public var collisionPersistence: UInt {
        get { base.collisionPersistence }
        set { base.collisionPersistence = newValue }
    }

    /// The length of the last step, or the one under way.
    @inlinable
    public var currentTimeStep: Value { base.currentDt }

    /// Whether it is stepping or running a query: nothing may be added or
    /// removed now.
    @inlinable
    public var isLocked: Bool { base.locked > 0 }

    /// The space's own static body.
    @inlinable
    public var staticBody: Body<Value> { base.staticBody }

    // MARK: - Stepping

    /// Moves the simulation `dt` seconds on. A fixed `dt` steps most
    /// steadily.
    @inlinable
    public func step(_ dt: Value) {
        base.step(dt)
    }

    // MARK: - Adding and removing

    /// Adds `body`. Its shapes and constraints are added on their own.
    @inlinable
    @discardableResult
    public func add<B: PhysicsBody>(_ body: B) -> B where B.Value == Value {
        base.add(body: body.base)
        return body
    }

    /// Adds `shape`, its body added already.
    @inlinable
    @discardableResult
    public func add<S: PhysicsShape>(_ shape: S) -> S where S.Value == Value {
        base.add(shape: shape.base)
        return shape
    }

    /// Adds `constraint`.
    @inlinable
    @discardableResult
    public func add<C: PhysicsConstraint>(_ constraint: C) -> C where C.Value == Value {
        base.add(constraint: constraint.base)
        return constraint
    }

    /// Removes `body`. Remove its shapes and constraints too.
    @inlinable
    public func remove<B: PhysicsBody>(_ body: B) where B.Value == Value {
        base.remove(body: body.base)
    }

    /// Removes `shape`, running the separate callbacks of what it touches.
    @inlinable
    public func remove<S: PhysicsShape>(_ shape: S) where S.Value == Value {
        base.remove(shape: shape.base)
    }

    /// Removes `shape`, as a query or an arbiter handed it over.
    @inlinable
    public func remove(_ shape: ShapeReference<Value>) {
        switch shape {
        case .circle(let circle): base.remove(shape: circle)
        case .segment(let segment): base.remove(shape: segment)
        case .poly(let poly): base.remove(shape: poly)
        }
    }

    @inlinable
    public func contains(_ shape: ShapeReference<Value>) -> Bool {
        shape.state.space === base
    }

    @inlinable
    public func remove<C: PhysicsConstraint>(_ constraint: C) where C.Value == Value {
        base.remove(constraint: constraint.base)
    }

    @inlinable
    public func contains<B: PhysicsBody>(_ body: B) -> Bool where B.Value == Value {
        body.base.space === base
    }

    @inlinable
    public func contains<S: PhysicsShape>(_ shape: S) -> Bool where S.Value == Value {
        shape.base.shapeState.space === base
    }

    @inlinable
    public func contains<C: PhysicsConstraint>(_ constraint: C) -> Bool where C.Value == Value {
        constraint.base.constraintState.space === base
    }

    // MARK: - Post-step callbacks

    /// Runs `action` once the step under way, or the query, is done: where
    /// a collision callback adds and removes things. One action per `key`:
    /// false when `key` has one waiting already.
    @inlinable
    @discardableResult
    public func addPostStepCallback<Key: AnyObject>(for key: Key, _ action: @escaping (Space<Value>) -> Void) -> Bool {
        base.addPostStepCallback(key: ObjectIdentifier(key), action)
    }

    /// Runs `action` once the step under way, or the query, is done.
    @inlinable
    public func addPostStepCallback(_ action: @escaping (Space<Value>) -> Void) {
        _ = base.addPostStepCallback(key: nil, action)
    }

    // MARK: - Collision handlers

    /// The handler for shapes of types `a` and `b` touching, made the first
    /// time it is asked for. Until its callbacks are set, it runs the two
    /// types' wildcard handlers.
    @inlinable
    public func addCollisionHandler(_ a: CollisionType, _ b: CollisionType) -> CollisionHandler<Value> {
        let space = base
        let key = HandlerKey(a, b)
        if let handler = space.collisionHandlers[key] {
            return handler
        }
        let handler = CollisionHandler<Value>.passingToWildcards(typeA: a, typeB: b)
        space.collisionHandlers[key] = handler
        return handler
    }

    /// The handler for a shape of `type` touching any other, which runs
    /// alongside the pair's own handler. Collides and does nothing else
    /// until its callbacks are set.
    @inlinable
    public func addWildcardHandler(_ type: CollisionType) -> CollisionHandler<Value> {
        let space = base
        space.useWildcardDefaultHandler()
        let key = HandlerKey(type, .wildcard)
        if let handler = space.collisionHandlers[key] {
            return handler
        }
        let handler = CollisionHandler<Value>.doingNothing(typeA: type, typeB: .wildcard)
        space.collisionHandlers[key] = handler
        return handler
    }

    /// The handler for every pair that has none of its own. It runs the
    /// wildcard handlers until its callbacks are set.
    @inlinable
    public func addDefaultCollisionHandler() -> CollisionHandler<Value> {
        let space = base
        space.useWildcardDefaultHandler()
        return space.defaultHandler
    }

    // MARK: - Queries

    /// Calls `body` with each shape within `maxDistance` of `point` that
    /// `filter` lets through, and its nearest point. A negative distance
    /// only finds shapes the point is that far inside.
    @inlinable
    public func pointQuery(
        _ point: SIMD2<Value>, maxDistance: Value, filter: ShapeFilter = .all,
        _ body: (PointQueryInfo<Value>) -> Void
    ) {
        base.pointQuery(point, maxDistance: maxDistance, filter: filter, body)
    }

    /// The nearest shape to `point` within `maxDistance`, sensors left out.
    @inlinable
    public func pointQueryNearest(_ point: SIMD2<Value>, maxDistance: Value, filter: ShapeFilter = .all) -> PointQueryInfo<Value>? {
        base.pointQueryNearest(point, maxDistance: maxDistance, filter: filter)
    }

    /// Calls `body` with each shape the segment `start`→`end`, `radius`
    /// thick, touches.
    @inlinable
    public func segmentQuery(
        from start: SIMD2<Value>, to end: SIMD2<Value>, radius: Value = 0, filter: ShapeFilter = .all,
        _ body: (SegmentQueryInfo<Value>) -> Void
    ) {
        base.segmentQuery(from: start, to: end, radius: radius, filter: filter, body)
    }

    /// The first shape the segment `start`→`end`, `radius` thick, touches,
    /// sensors left out: a ray cast.
    @inlinable
    public func segmentQueryFirst(
        from start: SIMD2<Value>, to end: SIMD2<Value>, radius: Value = 0, filter: ShapeFilter = .all
    ) -> SegmentQueryInfo<Value>? {
        base.segmentQueryFirst(from: start, to: end, radius: radius, filter: filter)
    }

    /// Calls `body` with each shape whose bounding box overlaps `box`.
    @inlinable
    public func boundingBoxQuery(_ box: BoundingBox<Value>, filter: ShapeFilter = .all, _ body: (ShapeReference<Value>) -> Void) {
        base.boundingBoxQuery(box, filter: filter, body)
    }

    /// Calls `body` with each shape `shape` would touch where its body is
    /// now, and their contact points. Whether any of them would push back:
    /// a touch with a sensor does not.
    @inlinable
    @discardableResult
    public func shapeQuery<S: PhysicsShape>(
        _ shape: S, _ body: (ShapeReference<Value>, ContactPointSet<Value>) -> Void = { _, _ in }
    ) -> Bool where S.Value == Value {
        base.shapeQuery(ShapeHandle(shape.base), body)
    }

    // MARK: - Iteration

    /// Calls `body` with every body, awake or asleep.
    @inlinable
    public func forEachBody(_ body: (Body<Value>) -> Void) {
        base.eachBody(body)
    }

    /// Calls `body` with every shape.
    @inlinable
    public func forEachShape(_ body: (ShapeReference<Value>) -> Void) {
        base.eachShape(body)
    }

    /// Calls `body` with every constraint.
    @inlinable
    public func forEachConstraint(_ body: (ConstraintReference<Value>) -> Void) {
        base.eachConstraint(body)
    }

    // MARK: - Indexing

    /// Updates every static shape in the spatial index: after moving static
    /// bodies.
    @inlinable
    public func reindexStatic() {
        base.reindexStatic()
    }

    /// Updates `shape` in the spatial index: after moving it, for queries to
    /// find it there before the next step.
    @inlinable
    public func reindex<S: PhysicsShape>(_ shape: S) where S.Value == Value {
        base.reindex(shape: ShapeHandle(shape.base))
    }

    /// Updates every shape of `body` in the spatial index.
    @inlinable
    public func reindexShapes<B: PhysicsBody>(for body: B) where B.Value == Value {
        base.reindexShapes(for: body.base)
    }
}

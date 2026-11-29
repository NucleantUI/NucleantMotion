//
//  Arbiter.swift
//  NucleantMotion
//

/// Where an arbiter is in its life.
@usableFromInline
enum ArbiterState {
    /// Touching, for the first step.
    case firstCollision
    /// Touching, and was in the step before.
    case normal
    /// Touching, but told to be ignored — by a begin callback returning
    /// false, or `ignore()` — until the shapes part.
    case ignore
    /// Not touching anymore; kept for a few steps in case they touch again.
    case cached
    /// One of the shapes was removed.
    case invalidated
}

/// An arbiter's links in one body's list of arbiters.
@usableFromInline
struct ArbiterThread<Value: MotionFloat> {
    @usableFromInline var next: Arbiter<Value>?
    @usableFromInline unowned(unsafe) var prev: Arbiter<Value>?

    @inlinable
    init() {}
}

/// Two shapes in contact, from the step they touch until they part: their
/// contact points, and the impulses the solver has given them.
///
/// Handed to the callbacks of a `CollisionHandler`, its shapes in the order
/// the handler was added for. Only good while the callback runs: keep what
/// you need from it, not it.
public final class Arbiter<Value: MotionFloat> {
    /// Restitution and friction of the pair.
    @usableFromInline var e: Value = 0
    @usableFromInline var u: Value = 0
    @usableFromInline var surfaceVr: SIMD2<Value> = .zero

    /// Yours to point at whatever you keep for this contact, from its begin
    /// callback to its separate one.
    public var userData: UnsafeMutableRawPointer?

    @usableFromInline var a: ShapeHandle<Value>
    @usableFromInline var b: ShapeHandle<Value>
    @usableFromInline unowned(unsafe) var bodyA: Body<Value>
    @usableFromInline unowned(unsafe) var bodyB: Body<Value>
    @usableFromInline var threadA = ArbiterThread<Value>()
    @usableFromInline var threadB = ArbiterThread<Value>()

    @usableFromInline var count = 0
    @usableFromInline var contacts = ContactPair<Value>()
    @usableFromInline var n: SIMD2<Value> = .zero

    /// The handler for the pair's types, and the wildcard handlers of each
    /// shape's type.
    @usableFromInline unowned(unsafe) var handler: CollisionHandler<Value>
    @usableFromInline unowned(unsafe) var handlerA: CollisionHandler<Value>
    @usableFromInline unowned(unsafe) var handlerB: CollisionHandler<Value>
    /// Whether the shapes are the other way round from the handler's types.
    @usableFromInline var swapped = false

    @usableFromInline var stamp: UInt = 0
    @usableFromInline var state = ArbiterState.firstCollision

    @inlinable
    init(_ a: ShapeHandle<Value>, _ b: ShapeHandle<Value>, handler: CollisionHandler<Value>) {
        self.a = a
        self.b = b
        self.bodyA = a.body
        self.bodyB = b.body
        self.handler = handler
        self.handlerA = handler
        self.handlerB = handler
    }

    /// Ready for a new pair, out of the pool.
    @inlinable
    func reset(_ a: ShapeHandle<Value>, _ b: ShapeHandle<Value>, handler: CollisionHandler<Value>) {
        self.handler = handler
        handlerA = handler
        handlerB = handler
        swapped = false
        e = 0
        u = 0
        surfaceVr = .zero
        count = 0
        self.a = a
        bodyA = a.body
        self.b = b
        bodyB = b.body
        threadA = ArbiterThread()
        threadB = ArbiterThread()
        stamp = 0
        state = .firstCollision
        userData = nil
    }

    // MARK: - Contact graph

    @inlinable
    func thread(for body: Body<Value>) -> ArbiterThread<Value> {
        bodyA === body ? threadA : threadB
    }

    @inlinable
    func setNext(_ next: Arbiter<Value>?, for body: Body<Value>) {
        if bodyA === body {
            threadA.next = next
        } else {
            threadB.next = next
        }
    }

    @inlinable
    func setPrev(_ prev: Arbiter<Value>?, for body: Body<Value>) {
        if bodyA === body {
            threadA.prev = prev
        } else {
            threadB.prev = prev
        }
    }

    @inlinable
    func unthread(from body: Body<Value>) {
        let thread = self.thread(for: body)
        let prev = thread.prev
        let next = thread.next
        if let prev {
            prev.setNext(next, for: body)
        } else if body.arbiterList === self {
            // Only the head when it has no prev and the body points at it:
            // an arbiter that was never threaded must not clear the list.
            body.arbiterList = next
        }
        next?.setPrev(prev, for: body)
        setNext(nil, for: body)
        setPrev(nil, for: body)
    }

    @inlinable
    func unthread() {
        unthread(from: bodyA)
        unthread(from: bodyB)
    }

    // MARK: - Solver

    /// The contacts of this step: matched against the last step's by hash,
    /// so each keeps its impulses, and the handler looked up again.
    @inlinable
    func update(_ info: inout CollisionInfo<Value>, space: Space<Value>) {
        let a = info.a
        let b = info.b

        // Two shapes of the same kind may have come in the other order.
        self.a = a
        bodyA = a.body
        self.b = b
        bodyB = b.body

        for i in 0..<info.count {
            var contact = info.contacts[i]
            // Absolute points made relative to the centers of gravity.
            contact.r1 -= bodyA.p
            contact.r2 -= bodyB.p
            contact.jnAcc = 0
            contact.jtAcc = 0
            for j in 0..<count {
                let old = contacts[j]
                // A false match is unlikely, and harmless.
                if contact.hash == old.hash {
                    contact.jnAcc = old.jnAcc
                    contact.jtAcc = old.jtAcc
                }
            }
            info.contacts[i] = contact
        }

        contacts = info.contacts
        count = info.count
        n = info.n

        let materialA = a.material
        let materialB = b.material
        e = materialA.e * materialB.e
        u = materialA.u * materialB.u

        let surfaceVr = materialB.surfaceV - materialA.surfaceV
        self.surfaceVr = surfaceVr - info.n * surfaceVr.dot(info.n)

        let typeA = materialA.collisionType
        let typeB = materialB.collisionType
        let defaultHandler = space.defaultHandler
        let handler = space.lookupHandler(typeA, typeB) ?? defaultHandler
        self.handler = handler

        // Swapped when the types do not match the handler's order; the
        // default handler, whose types are both the wildcard, never is.
        let swapped = typeA != handler.typeA && handler.typeA != .wildcard
        self.swapped = swapped

        if handler !== defaultHandler || space.usesWildcards {
            // The main handler's order decides the wildcards' too.
            handlerA = space.lookupHandler(swapped ? typeB : typeA, .wildcard) ?? space.doNothingHandler
            handlerB = space.lookupHandler(swapped ? typeA : typeB, .wildcard) ?? space.doNothingHandler
        }

        // Cached and touching again: a new contact.
        if state == .cached {
            state = .firstCollision
        }
    }

    @inlinable
    func preStep(dt: Value, slop: Value, bias: Value) {
        let a = bodyA
        let b = bodyB
        let n = self.n
        let bodyDelta = b.p - a.p
        for i in 0..<count {
            var contact = contacts[i]
            // The effective masses along the normal and the tangent.
            contact.nMass = 1 / kScalar(a, b, contact.r1, contact.r2, n)
            contact.tMass = 1 / kScalar(a, b, contact.r1, contact.r2, n.perp)

            // How fast to push the overlap out.
            let distance = (contact.r2 - contact.r1 + bodyDelta).dot(n)
            contact.bias = -bias * Swift.min(0, distance + slop) / dt
            contact.jBias = 0

            // How fast to bounce.
            contact.bounce = normalRelativeVelocity(a, b, contact.r1, contact.r2, n) * e
            contacts[i] = contact
        }
    }

    @inlinable
    func applyCachedImpulse(_ dtCoefficient: Value) {
        if state == .firstCollision { return }
        let a = bodyA
        let b = bodyB
        for i in 0..<count {
            let contact = contacts[i]
            let j = n.rotated(by: SIMD2(contact.jnAcc, contact.jtAcc))
            applyImpulses(a, b, contact.r1, contact.r2, j * dtCoefficient)
        }
    }

    @inlinable
    func applyImpulse() {
        let a = bodyA
        let b = bodyB
        let n = self.n
        let surfaceVr = self.surfaceVr
        let friction = u

        for i in 0..<count {
            var contact = contacts[i]
            let nMass = contact.nMass
            let r1 = contact.r1
            let r2 = contact.r2

            let vb1 = a.vBias + r1.perp * a.wBias
            let vb2 = b.vBias + r2.perp * b.wBias
            let vr = relativeVelocity(a, b, r1, r2) + surfaceVr

            let vbn = (vb2 - vb1).dot(n)
            let vrn = vr.dot(n)
            let vrt = vr.dot(n.perp)

            let jbn = (contact.bias - vbn) * nMass
            let jbnOld = contact.jBias
            contact.jBias = Swift.max(jbnOld + jbn, 0)

            let jn = -(contact.bounce + vrn) * nMass
            let jnOld = contact.jnAcc
            contact.jnAcc = Swift.max(jnOld + jn, 0)

            let jtMax = friction * contact.jnAcc
            let jt = -vrt * contact.tMass
            let jtOld = contact.jtAcc
            contact.jtAcc = (jtOld + jt).clamped(-jtMax, jtMax)

            applyBiasImpulses(a, b, r1, r2, n * (contact.jBias - jbnOld))
            applyImpulses(a, b, r1, r2, n.rotated(by: SIMD2(contact.jnAcc - jnOld, contact.jtAcc - jtOld)))
            contacts[i] = contact
        }
    }

    // MARK: - Wildcards

    /// Runs the wildcard handler of the first shape's type, as its begin.
    @inlinable
    public func callWildcardBeginA(_ space: Space<Value>) -> Bool {
        handlerA.begin(self, space)
    }

    /// Runs the wildcard handler of the second shape's type, its shapes
    /// turned round so its own type comes first.
    @inlinable
    public func callWildcardBeginB(_ space: Space<Value>) -> Bool {
        swapped.toggle()
        defer { swapped.toggle() }
        return handlerB.begin(self, space)
    }

    @inlinable
    public func callWildcardPreSolveA(_ space: Space<Value>) -> Bool {
        handlerA.preSolve(self, space)
    }

    @inlinable
    public func callWildcardPreSolveB(_ space: Space<Value>) -> Bool {
        swapped.toggle()
        defer { swapped.toggle() }
        return handlerB.preSolve(self, space)
    }

    @inlinable
    public func callWildcardPostSolveA(_ space: Space<Value>) {
        handlerA.postSolve(self, space)
    }

    @inlinable
    public func callWildcardPostSolveB(_ space: Space<Value>) {
        swapped.toggle()
        defer { swapped.toggle() }
        handlerB.postSolve(self, space)
    }

    @inlinable
    public func callWildcardSeparateA(_ space: Space<Value>) {
        handlerA.separate(self, space)
    }

    @inlinable
    public func callWildcardSeparateB(_ space: Space<Value>) {
        swapped.toggle()
        defer { swapped.toggle() }
        handlerB.separate(self, space)
    }

    // MARK: - Public

    /// The two shapes, in the order of the handler's types.
    @inlinable
    public var shapes: (a: ShapeReference<Value>, b: ShapeReference<Value>) {
        swapped ? (b.reference, a.reference) : (a.reference, b.reference)
    }

    /// The two bodies, in the same order as `shapes`.
    @inlinable
    public var bodies: (a: Body<Value>, b: Body<Value>) {
        swapped ? (bodyB, bodyA) : (bodyA, bodyB)
    }

    /// The restitution of the contact: the shapes' elasticities multiplied.
    /// Change it in a pre-solve callback for this step.
    @inlinable
    public var restitution: Value {
        get { e }
        set { e = newValue }
    }

    /// The friction of the contact: the shapes' frictions multiplied.
    @inlinable
    public var friction: Value {
        get { u }
        set { u = newValue }
    }

    /// How the two surfaces slide past each other — the difference of their
    /// surface velocities along the tangent.
    @inlinable
    public var surfaceVelocity: SIMD2<Value> {
        get { surfaceVr * (swapped ? -1 : 1) }
        set { surfaceVr = newValue * (swapped ? -1 : 1) }
    }

    /// Whether the shapes touch for the first time this step.
    @inlinable
    public var isFirstContact: Bool { state == .firstCollision }

    /// Whether this is a separate callback for a shape being removed.
    @inlinable
    public var isRemoval: Bool { state == .invalidated }

    /// How many contact points there are: none in a separate callback.
    @inlinable
    public var contactCount: Int {
        switch state {
        case .cached, .invalidated: return 0
        default: return count
        }
    }

    /// The normal of the contact, from the first shape to the second.
    @inlinable
    public var normal: SIMD2<Value> { n * (swapped ? -1 : 1) }

    /// Contact point `index` on the surface of the first shape.
    @inlinable
    public func pointA(_ index: Int) -> SIMD2<Value> {
        precondition(0 <= index && index < contactCount, "The contact index is out of range for this arbiter.")
        return swapped ? bodyB.p + contacts[index].r2 : bodyA.p + contacts[index].r1
    }

    /// Contact point `index` on the surface of the second shape.
    @inlinable
    public func pointB(_ index: Int) -> SIMD2<Value> {
        precondition(0 <= index && index < contactCount, "The contact index is out of range for this arbiter.")
        return swapped ? bodyA.p + contacts[index].r1 : bodyB.p + contacts[index].r2
    }

    /// How deep contact `index` is: negative when overlapping.
    @inlinable
    public func depth(_ index: Int) -> Value {
        precondition(0 <= index && index < contactCount, "The contact index is out of range for this arbiter.")
        let contact = contacts[index]
        return (contact.r2 - contact.r1 + (bodyB.p - bodyA.p)).dot(n)
    }

    /// The contact points, in the order of the handler's types. Setting
    /// them, in a pre-solve callback, moves the points the solver uses; the
    /// count cannot change.
    @inlinable
    public var contactPointSet: ContactPointSet<Value> {
        get {
            let swapped = self.swapped
            let n = self.n
            var points: [ContactPoint<Value>] = []
            for i in 0..<contactCount {
                // Relative to the centers of gravity.
                let p1 = bodyA.p + contacts[i].r1
                let p2 = bodyB.p + contacts[i].r2
                points.append(ContactPoint(pointA: swapped ? p2 : p1, pointB: swapped ? p1 : p2, distance: (p2 - p1).dot(n)))
            }
            return ContactPointSet(normal: swapped ? -n : n, points: points)
        }
        set {
            precondition(newValue.count == count, "The number of contact points cannot be changed.")
            let swapped = self.swapped
            n = swapped ? -newValue.normal : newValue.normal
            for i in 0..<newValue.count {
                let p1 = newValue.points[i].pointA
                let p2 = newValue.points[i].pointB
                contacts[i].r1 = (swapped ? p2 : p1) - bodyA.p
                contacts[i].r2 = (swapped ? p1 : p2) - bodyB.p
            }
        }
    }

    /// The impulse the solver gave the contact this step. Read it in a
    /// post-solve callback.
    @inlinable
    public var totalImpulse: SIMD2<Value> {
        var sum = SIMD2<Value>.zero
        for i in 0..<contactCount {
            let contact = contacts[i]
            sum += n.rotated(by: SIMD2(contact.jnAcc, contact.jtAcc))
        }
        return swapped ? sum : -sum
    }

    /// The kinetic energy the collision took away this step, roughly. Read
    /// it in a post-solve callback.
    @inlinable
    public var totalKineticEnergy: Value {
        let eCoefficient = (1 - e) / (1 + e)
        var sum: Value = 0
        for i in 0..<contactCount {
            let contact = contacts[i]
            sum += eCoefficient * contact.jnAcc * contact.jnAcc / contact.nMass + contact.jtAcc * contact.jtAcc / contact.tMass
        }
        return sum
    }

    /// Ignores the collision until the shapes part. Returns false, to return
    /// from a begin or pre-solve callback.
    @inlinable
    @discardableResult
    public func ignore() -> Bool {
        state = .ignore
        return false
    }
}

/// What happens when shapes of two collision types touch.
///
/// Each callback gets the arbiter, its shapes in this handler's order of
/// types, and the space:
///
/// * `begin`: they touch for the first time. Return false to ignore the
///   collision until they part.
/// * `preSolve`: each step they touch, before the solver. Return false to
///   ignore it for this step; change the arbiter's friction or restitution
///   here.
/// * `postSolve`: each step, after the solver: read the impulse.
/// * `separate`: they part, or one of them is removed.
///
/// Get one from `Space.addCollisionHandler(_:_:)`, and set what you need.
public final class CollisionHandler<Value: MotionFloat> {
    public let typeA: CollisionType
    public let typeB: CollisionType
    public var begin: (Arbiter<Value>, Space<Value>) -> Bool
    public var preSolve: (Arbiter<Value>, Space<Value>) -> Bool
    public var postSolve: (Arbiter<Value>, Space<Value>) -> Void
    public var separate: (Arbiter<Value>, Space<Value>) -> Void
    /// Yours to point at whatever the callbacks need.
    public var userData: UnsafeMutableRawPointer?

    @inlinable
    init(
        typeA: CollisionType, typeB: CollisionType,
        begin: @escaping (Arbiter<Value>, Space<Value>) -> Bool,
        preSolve: @escaping (Arbiter<Value>, Space<Value>) -> Bool,
        postSolve: @escaping (Arbiter<Value>, Space<Value>) -> Void,
        separate: @escaping (Arbiter<Value>, Space<Value>) -> Void
    ) {
        self.typeA = typeA
        self.typeB = typeB
        self.begin = begin
        self.preSolve = preSolve
        self.postSolve = postSolve
        self.separate = separate
    }

    /// Runs both shapes' wildcard handlers: what a pair handler does until
    /// it is given callbacks of its own.
    @inlinable
    static func passingToWildcards(typeA: CollisionType, typeB: CollisionType) -> CollisionHandler {
        CollisionHandler(
            typeA: typeA, typeB: typeB,
            begin: { arbiter, space in
                let a = arbiter.callWildcardBeginA(space)
                let b = arbiter.callWildcardBeginB(space)
                return a && b
            },
            preSolve: { arbiter, space in
                let a = arbiter.callWildcardPreSolveA(space)
                let b = arbiter.callWildcardPreSolveB(space)
                return a && b
            },
            postSolve: { arbiter, space in
                arbiter.callWildcardPostSolveA(space)
                arbiter.callWildcardPostSolveB(space)
            },
            separate: { arbiter, space in
                arbiter.callWildcardSeparateA(space)
                arbiter.callWildcardSeparateB(space)
            }
        )
    }

    /// Collides, and does nothing else.
    @inlinable
    static func doingNothing(typeA: CollisionType = .wildcard, typeB: CollisionType = .wildcard) -> CollisionHandler {
        CollisionHandler(
            typeA: typeA, typeB: typeB,
            begin: { _, _ in true },
            preSolve: { _, _ in true },
            postSolve: { _, _ in },
            separate: { _, _ in }
        )
    }
}

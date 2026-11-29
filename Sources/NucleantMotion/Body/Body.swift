//
//  Body.swift
//  NucleantMotion
//

/// How a body moves.
public enum BodyType: Int, Sendable {
    /// Moved by forces, gravity and collisions. Its mass and moment come
    /// from what it was given or from its shapes' densities.
    case dynamic
    /// Moved only by the velocity it is given, pushing dynamic bodies out
    /// of its way and never pushed back: a moving platform.
    case kinematic
    /// Never moves: the ground, walls. Cheapest of all, as nothing about it
    /// is updated in a step.
    case `static`
}

/// A rigid body: a mass at a position and an angle, moving and turning.
///
/// What it collides as is its shapes (`CircleShape`, `SegmentShape`,
/// `PolyShape`), attached to it and added to the same `Space`. Its state and
/// what can be done with it is the `PhysicsBody` API, which every body —
/// this one, or a class of your own that holds one as its `base` — has.
///
/// ```swift
/// let box = Body<Double>(mass: 1, moment: momentForBox(mass: 1, width: 30, height: 30))
/// box.position = SIMD2(100, 50)
/// space.add(box)
/// space.add(PolyShape(box: box, width: 30, height: 30))
/// ```
public final class Body<Value: MotionFloat>: PhysicsBody {
    /// Replaces the velocity integration of a step when set: the body,
    /// gravity, damping (already raised to `dt`) and `dt`.
    @usableFromInline var velocityUpdate: ((Body, SIMD2<Value>, Value, Value) -> Void)?
    /// Replaces the position integration of a step when set: the body and
    /// `dt`.
    @usableFromInline var positionUpdate: ((Body, Value) -> Void)?

    /// Mass and its inverse.
    @usableFromInline var m: Value = 0
    @usableFromInline var mInv: Value = .infinity
    /// Moment of inertia and its inverse.
    @usableFromInline var i: Value = 0
    @usableFromInline var iInv: Value = .infinity
    /// The center of gravity, in body coordinates.
    @usableFromInline var cog: SIMD2<Value> = .zero
    /// The position of the center of gravity, its velocity and the force on
    /// the body.
    @usableFromInline var p: SIMD2<Value> = .zero
    @usableFromInline var v: SIMD2<Value> = .zero
    @usableFromInline var f: SIMD2<Value> = .zero
    /// The angle, angular velocity and torque, radians.
    @usableFromInline var a: Value = 0
    @usableFromInline var w: Value = 0
    @usableFromInline var t: Value = 0
    /// Body to world.
    @usableFromInline var transform: Transform2D<Value> = .identity

    /// The pseudo-velocities that push overlapping bodies apart, kept apart
    /// from the real ones so the push adds no energy.
    @usableFromInline var vBias: SIMD2<Value> = .zero
    @usableFromInline var wBias: Value = 0

    /// Yours to point at whatever this body stands for.
    public var userData: UnsafeMutableRawPointer?

    @usableFromInline weak var space: Space<Value>?
    /// The shapes on it that are in its space.
    @usableFromInline var shapes: [ShapeReference<Value>] = []
    /// The head of the contact graph's list of arbiters touching it.
    @usableFromInline var arbiterList: Arbiter<Value>?
    /// The constraints on it that are in its space.
    @usableFromInline var constraints: [ConstraintHandle<Value>] = []

    /// The first body of the sleeping (or being found) component it is in.
    @usableFromInline weak var sleepingRoot: Body?
    /// The next body in that component.
    @usableFromInline var sleepingNext: Body?
    /// How long it has been still. Infinity marks a static body.
    @usableFromInline var idleTime: Value = 0

    /// A dynamic body of `mass` and moment of inertia `moment`.
    ///
    /// Pass 0 for both to have them come from the shapes attached to it,
    /// from each shape's `mass` or `density`.
    @inlinable
    public init(mass: Value, moment: Value) {
        setMass(mass)
        setMoment(moment)
        setAngle(0)
    }

    /// A body of `type`: a dynamic one gets its mass from its shapes.
    @inlinable
    public convenience init(type: BodyType) {
        self.init(mass: 0, moment: 0)
        setType(type)
    }

    @inlinable
    public var base: Body<Value> { self }

    // MARK: - Type

    @inlinable
    var bodyType: BodyType {
        if idleTime == .infinity {
            return .static
        } else if m == .infinity {
            return .kinematic
        }
        return .dynamic
    }

    @inlinable
    func setType(_ type: BodyType) {
        let oldType = bodyType
        if oldType == type { return }

        // Static bodies have their idle time at infinity; the others start
        // over.
        idleTime = type == .static ? .infinity : 0

        if type == .dynamic {
            m = 0
            i = 0
            mInv = .infinity
            iInv = .infinity
            accumulateMassFromShapes()
        } else {
            m = .infinity
            i = .infinity
            mInv = 0
            iInv = 0
            v = .zero
            w = 0
        }

        // In a space already: move it and its shapes to where the new type
        // belongs.
        guard let space else { return }
        space.assertUnlocked()
        if oldType != .static {
            activate()
        }
        let fromStatic = oldType == .static
        let toStatic = type == .static
        if fromStatic != toStatic {
            if fromStatic {
                space.staticBodies.removeFirstIdentical(self)
                space.dynamicBodies.append(self)
            } else {
                space.dynamicBodies.removeFirstIdentical(self)
                space.staticBodies.append(self)
            }
            let fromIndex = fromStatic ? space.staticShapes : space.dynamicShapes
            let toIndex = toStatic ? space.staticShapes : space.dynamicShapes
            for shape in shapes {
                fromIndex.remove(shape.handle)
                toIndex.insert(shape.handle)
            }
        }
    }

    // MARK: - Mass

    @inlinable
    func setMass(_ mass: Value) {
        precondition(bodyType == .dynamic, "You cannot set the mass of kinematic or static bodies.")
        precondition(0 <= mass && mass < .infinity, "Mass must be positive and finite.")
        activate()
        m = mass
        mInv = mass == 0 ? .infinity : 1 / mass
        assertSane()
    }

    @inlinable
    func setMoment(_ moment: Value) {
        precondition(moment >= 0, "Moment of inertia must be positive.")
        activate()
        i = moment
        iInv = moment == 0 ? .infinity : 1 / moment
        assertSane()
    }

    /// Mass, moment and center of gravity again from the shapes. Only when
    /// a shape with a mass is added, removed or changed.
    @inlinable
    func accumulateMassFromShapes() {
        guard bodyType == .dynamic else { return }

        m = 0
        i = 0
        cog = .zero

        // Kept, to put the body back where it was once the center of
        // gravity has moved.
        let position = origin

        for shape in shapes {
            let info = shape.handle.massInfo
            let mass = info.m
            if mass > 0 {
                let sum = m + mass
                i += mass * info.i + cog.distanceSquared(to: info.cog) * (mass * m) / sum
                cog = cog.lerp(to: info.cog, mass / sum)
                m = sum
            }
        }

        mInv = 1 / m
        iInv = 1 / i

        setPosition(position)
        assertSane()
    }

    // MARK: - Position and angle

    /// The transform for the center of gravity at `p` and angle `a`.
    @inlinable
    func setTransform(_ p: SIMD2<Value>, _ a: Value) {
        let rotation = SIMD2<Value>(angle: a)
        let c = cog
        transform = Transform2D(
            rows: rotation.x, -rotation.y, p.x - (c.x * rotation.x - c.y * rotation.y),
            rotation.y, rotation.x, p.y - (c.x * rotation.y + c.y * rotation.x)
        )
    }

    /// Where the body's origin is.
    @inlinable
    var origin: SIMD2<Value> { transform.t }

    @inlinable
    func setPosition(_ position: SIMD2<Value>) {
        activate()
        p = transform.transformVector(cog) + position
        assertSane()
        setTransform(p, a)
    }

    @inlinable
    func setAngle(_ angle: Value) {
        activate()
        a = angle
        assertSane()
        setTransform(p, angle)
    }

    // MARK: - Integration

    /// One step of velocity: gravity, damping, and the force and torque on
    /// it, which are then cleared.
    @inlinable
    func updateVelocity(gravity: SIMD2<Value>, damping: Value, dt: Value) {
        // Kinematic bodies keep the velocity they were given.
        if bodyType == .kinematic { return }
        assert(m > 0 && i > 0, "A body's mass and moment must be positive to simulate. (Mass: \(m) Moment: \(i))")

        v = v * damping + (gravity + f * mInv) * dt
        w = w * damping + t * iInv * dt

        f = .zero
        t = 0
        assertSane()
    }

    /// One step of position, by the velocity and the bias velocity, which
    /// is then cleared.
    @inlinable
    func updatePosition(dt: Value) {
        p += (v + vBias) * dt
        a += (w + wBias) * dt
        assertSane()
        setTransform(p, a)

        vBias = .zero
        wBias = 0
    }

    // MARK: - Impulses

    /// `j` applied at `r` from the center of gravity.
    @inlinable
    func applyImpulse(_ j: SIMD2<Value>, at r: SIMD2<Value>) {
        v += j * mInv
        w += iInv * r.cross(j)
    }

    /// `j` applied to the bias velocities at `r`.
    @inlinable
    func applyBiasImpulse(_ j: SIMD2<Value>, at r: SIMD2<Value>) {
        vBias += j * mInv
        wBias += iInv * r.cross(j)
    }

    @inlinable
    var energy: Value {
        // Kept from NaN for infinite masses that stand still.
        let vsq = v.dot(v)
        let wsq = w * w
        return (vsq != 0 ? vsq * m : 0) + (wsq != 0 ? wsq * i : 0)
    }

    // MARK: - Lists

    @inlinable
    func addShape(_ shape: ShapeReference<Value>) {
        shapes.append(shape)
        if shape.handle.massInfo.m > 0 {
            accumulateMassFromShapes()
        }
    }

    @inlinable
    func removeShape(_ shape: ShapeHandle<Value>) {
        // Read before the list lets go of it.
        let hadMass = shape.massInfo.m > 0
        shapes.swapRemoveFirst { $0.handle == shape }
        if bodyType == .dynamic && hadMass {
            accumulateMassFromShapes()
        }
    }

    @inlinable
    func removeConstraint(_ constraint: ConstraintHandle<Value>) {
        constraints.swapRemoveFirst { $0.object == constraint.object }
    }

    /// The arbiter after `arbiter` in this body's list.
    @inlinable
    func arbiter(after arbiter: Arbiter<Value>) -> Arbiter<Value>? {
        arbiter.bodyA === self ? arbiter.threadA.next : arbiter.threadB.next
    }

    /// Calls `body` with each arbiter in this body's list; one may be
    /// unthreaded while it runs.
    @inlinable
    func eachArbiter(_ body: (Arbiter<Value>) -> Void) {
        var arbiter = arbiterList
        while let current = arbiter {
            let next = self.arbiter(after: current)
            body(current)
            arbiter = next
        }
    }

    /// Calls `body` with each body of the component this one is the root of.
    @inlinable
    func eachInComponent(_ body: (Body) -> Void) {
        var node: Body? = self
        while let current = node {
            let next = current.sleepingNext
            body(current)
            node = next
        }
    }

    // MARK: - Checks

    @inlinable
    func assertSane() {
        assert(m == m && mInv == mInv, "Body's mass is NaN.")
        assert(i == i && iInv == iInv, "Body's moment is NaN.")
        assert(m >= 0, "Body's mass is negative.")
        assert(i >= 0, "Body's moment is negative.")
        assert(p.x.isFinite && p.y.isFinite, "Body's position is invalid.")
        assert(v.x.isFinite && v.y.isFinite, "Body's velocity is invalid.")
        assert(f.x.isFinite && f.y.isFinite, "Body's force is invalid.")
        assert(a.isFinite, "Body's angle is invalid.")
        assert(w.isFinite, "Body's angular velocity is invalid.")
        assert(t.isFinite, "Body's torque is invalid.")
    }
}

extension Array where Element: AnyObject {
    /// Removes `element`, by identity, moving the last element into its
    /// place: order is not kept.
    @inlinable
    mutating func removeFirstIdentical(_ element: Element) {
        guard let index = firstIndex(where: { $0 === element }) else { return }
        swapAt(index, count - 1)
        removeLast()
    }

    @inlinable
    func containsIdentical(_ element: Element) -> Bool {
        contains { $0 === element }
    }
}

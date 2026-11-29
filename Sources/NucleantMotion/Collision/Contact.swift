//
//  Contact.swift
//  NucleantMotion
//

/// One point where two shapes touch, with what the solver keeps for it.
@usableFromInline
struct Contact<Value: MotionFloat> {
    /// From each body's center of gravity to the point. Collision fills
    /// them with the absolute points, the arbiter makes them relative.
    @usableFromInline var r1: SIMD2<Value> = .zero
    @usableFromInline var r2: SIMD2<Value> = .zero
    /// The effective masses along the normal and the tangent.
    @usableFromInline var nMass: Value = 0
    @usableFromInline var tMass: Value = 0
    /// The velocity the bounce aims for.
    @usableFromInline var bounce: Value = 0
    /// The impulses so far along the normal and the tangent, and the bias
    /// impulse.
    @usableFromInline var jnAcc: Value = 0
    @usableFromInline var jtAcc: Value = 0
    @usableFromInline var jBias: Value = 0
    /// The velocity that pushes the overlap out.
    @usableFromInline var bias: Value = 0
    /// Which features of the two shapes met here, so the point is known
    /// again in the next step and keeps its impulses.
    @usableFromInline var hash: UInt = 0

    @inlinable
    init() {}

    @inlinable
    init(r1: SIMD2<Value>, r2: SIMD2<Value>, hash: UInt) {
        self.r1 = r1
        self.r2 = r2
        self.hash = hash
    }
}

/// The at most two contacts of an arbiter, held inline: no allocation for
/// them, ever.
@usableFromInline
struct ContactPair<Value: MotionFloat> {
    @usableFromInline var first = Contact<Value>()
    @usableFromInline var second = Contact<Value>()

    @inlinable
    init() {}

    @inlinable
    subscript(index: Int) -> Contact<Value> {
        get { index == 0 ? first : second }
        set {
            if index == 0 {
                first = newValue
            } else {
                second = newValue
            }
        }
    }
}

/// The most contacts two shapes have.
@usableFromInline
let maxContactsPerArbiter = 2

/// What colliding two shapes found: the shapes, in the order the collision
/// code takes them, the normal from the first to the second, and the
/// contacts.
@usableFromInline
struct CollisionInfo<Value: MotionFloat> {
    @usableFromInline unowned(unsafe) var a: CollisionShape<Value>
    @usableFromInline unowned(unsafe) var b: CollisionShape<Value>
    /// The features GJK ended on, to start from in the next step.
    @usableFromInline var id: UInt32
    @usableFromInline var n: SIMD2<Value> = .zero
    @usableFromInline var count = 0
    @usableFromInline var contacts = ContactPair<Value>()

    @inlinable
    init(a: CollisionShape<Value>, b: CollisionShape<Value>, id: UInt32) {
        self.a = a
        self.b = b
        self.id = id
    }

    @inlinable
    mutating func pushContact(_ p1: SIMD2<Value>, _ p2: SIMD2<Value>, hash: UInt) {
        assert(count < maxContactsPerArbiter, "Internal error: Tried to push too many contacts.")
        contacts[count] = Contact(r1: p1, r2: p2, hash: hash)
        count += 1
    }
}

/// The two points of one contact, and how far apart along the normal:
/// negative when they overlap.
public struct ContactPoint<Value: MotionFloat>: Hashable, Sendable {
    /// On the surface of the first shape.
    public var pointA: SIMD2<Value>
    /// On the surface of the second shape.
    public var pointB: SIMD2<Value>
    public var distance: Value

    @inlinable
    public init(pointA: SIMD2<Value>, pointB: SIMD2<Value>, distance: Value) {
        self.pointA = pointA
        self.pointB = pointB
        self.distance = distance
    }
}

/// Where two shapes touch: up to two contacts, and the normal from the
/// first shape to the second.
public struct ContactPointSet<Value: MotionFloat>: Hashable, Sendable {
    public var normal: SIMD2<Value>
    public var points: [ContactPoint<Value>]

    @inlinable
    public init(normal: SIMD2<Value>, points: [ContactPoint<Value>]) {
        self.normal = normal
        self.points = points
    }

    @inlinable
    public var count: Int { points.count }
}

/// Two ids or hashes mixed into one, the same whichever comes first.
@inlinable
func hashPair(_ a: UInt, _ b: UInt) -> UInt {
    let coefficient: UInt = 3_344_921_057
    return (a &* coefficient) ^ (b &* coefficient)
}

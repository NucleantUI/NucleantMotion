//
//  CollisionShape.swift
//  NucleantMotion
//

/// Which collision groups and categories a shape is in, and which it
/// collides with.
///
/// Two shapes collide unless they are in the same group (other than
/// `noGroup`), or either one's `categories` has none of the other's `mask`.
/// Queries take one too: a query sees the shapes it would collide with.
public struct ShapeFilter: Hashable, Sendable {
    /// Shapes in the same group never collide: the parts of one ragdoll.
    public var group: UInt
    /// The categories the shape is in, one bit each.
    public var categories: UInt32
    /// The categories it collides with.
    public var mask: UInt32

    @inlinable
    public init(group: UInt = ShapeFilter.noGroup, categories: UInt32 = ShapeFilter.allCategories, mask: UInt32 = ShapeFilter.allCategories) {
        self.group = group
        self.categories = categories
        self.mask = mask
    }

    /// The group no shape shares with another.
    public static let noGroup: UInt = 0
    /// Every category.
    public static let allCategories: UInt32 = .max

    /// Collides with everything: every shape's default.
    public static let all = ShapeFilter()
    /// Collides with nothing.
    public static let none = ShapeFilter(categories: 0, mask: 0)

    /// Whether a shape with this filter and one with `other` do not collide.
    @inlinable
    public func rejects(_ other: ShapeFilter) -> Bool {
        (group != 0 && group == other.group)
            || (categories & other.mask) == 0
            || (other.categories & mask) == 0
    }
}

/// The collision type of a shape, for picking the `CollisionHandler` two
/// colliding shapes run.
public typealias CollisionType = UInt

extension CollisionType {
    /// Stands for any type in a wildcard handler.
    public static let wildcard: CollisionType = .max
}

/// The nearest point on a shape to a point.
public struct PointQueryInfo<Value: MotionFloat> {
    /// The shape, nil when there was none.
    public var shape: CollisionShape<Value>?
    /// The closest point on its surface.
    public var point: SIMD2<Value>
    /// How far that point is; negative when the queried point is inside.
    public var distance: Value
    /// The direction the distance grows in: the surface normal there.
    public var gradient: SIMD2<Value>

    @inlinable
    public init(shape: CollisionShape<Value>?, point: SIMD2<Value>, distance: Value, gradient: SIMD2<Value>) {
        self.shape = shape
        self.point = point
        self.distance = distance
        self.gradient = gradient
    }
}

/// Where a segment, or a circle moving along one, first touches a shape.
public struct SegmentQueryInfo<Value: MotionFloat> {
    /// The shape, nil when it touched none.
    public var shape: CollisionShape<Value>?
    /// Where on the shape it touched.
    public var point: SIMD2<Value>
    /// The shape's surface normal there.
    public var normal: SIMD2<Value>
    /// How far along the segment, 0…1.
    public var alpha: Value

    @inlinable
    public init(shape: CollisionShape<Value>?, point: SIMD2<Value>, normal: SIMD2<Value>, alpha: Value) {
        self.shape = shape
        self.point = point
        self.normal = normal
        self.alpha = alpha
    }
}

/// A shape's mass, its moment for a mass of 1, its center of gravity and its
/// area.
@usableFromInline
struct ShapeMassInfo<Value: MotionFloat> {
    @usableFromInline var m: Value
    @usableFromInline var i: Value
    @usableFromInline var cog: SIMD2<Value>
    @usableFromInline var area: Value

    @inlinable
    init(m: Value, i: Value, cog: SIMD2<Value>, area: Value) {
        self.m = m
        self.i = i
        self.cog = cog
        self.area = area
    }
}

/// What kind a shape is, ordered: collision code is written for each pair
/// with the lower kind first.
@usableFromInline
enum ShapeKind: Int {
    case circle = 0
    case segment = 1
    case poly = 2
}

/// The part of a body that collides: a circle, a segment or a convex
/// polygon (`CircleShape`, `SegmentShape`, `PolyShape`), fixed to its body
/// and moving with it.
///
/// What every shape has is the `PhysicsShape` API: its friction and
/// elasticity, its filter and collision type, queries against it.
public class CollisionShape<Value: MotionFloat>: PhysicsShape {
    @usableFromInline let kind: ShapeKind
    @usableFromInline weak var space: Space<Value>?
    @usableFromInline var body: Body<Value>
    @usableFromInline var massInfo: ShapeMassInfo<Value>
    /// The bounding box, as of the last time it was cached.
    @usableFromInline var bb: BoundingBox<Value>
    @usableFromInline var sensor = false
    /// Elasticity and friction.
    @usableFromInline var e: Value = 0
    @usableFromInline var u: Value = 0
    @usableFromInline var surfaceV: SIMD2<Value> = .zero
    @usableFromInline var collisionType: CollisionType = 0
    @usableFromInline var filter = ShapeFilter.all
    /// Its id in its space: what the spatial index and arbiters key it by.
    @usableFromInline var hashid = 0

    /// Yours to point at whatever this shape stands for.
    public var userData: UnsafeMutableRawPointer?

    @inlinable
    init(kind: ShapeKind, body: Body<Value>, massInfo: ShapeMassInfo<Value>) {
        self.kind = kind
        self.body = body
        self.massInfo = massInfo
        self.bb = BoundingBox(lower: .zero, upper: .zero)
    }

    @inlinable
    public var base: CollisionShape<Value> { self }

    // MARK: - What each kind fills in

    /// Caches the shape's world-space geometry for `transform` and returns
    /// its bounding box.
    @inlinable
    func cacheData(_ transform: Transform2D<Value>) -> BoundingBox<Value> {
        fatalError("Implemented by each kind of shape.")
    }

    /// The nearest point on the shape to `point`.
    @inlinable
    func nearestPoint(to point: SIMD2<Value>) -> PointQueryInfo<Value> {
        fatalError("Implemented by each kind of shape.")
    }

    /// Fills `info` when the segment `a`→`b`, `radius` thick, hits the
    /// shape closer than it says.
    @inlinable
    func segmentHit(from a: SIMD2<Value>, to b: SIMD2<Value>, radius: Value, into info: inout SegmentQueryInfo<Value>) {
        fatalError("Implemented by each kind of shape.")
    }

    // MARK: - Engine

    /// The bounding box for the body where it is now.
    @inlinable
    @discardableResult
    func cacheBB() -> BoundingBox<Value> {
        update(body.transform)
    }

    @inlinable
    @discardableResult
    func update(_ transform: Transform2D<Value>) -> BoundingBox<Value> {
        bb = cacheData(transform)
        return bb
    }

    @inlinable
    func pointQuery(_ point: SIMD2<Value>) -> PointQueryInfo<Value> {
        nearestPoint(to: point)
    }

    @inlinable
    func segmentQuery(from a: SIMD2<Value>, to b: SIMD2<Value>, radius: Value) -> SegmentQueryInfo<Value>? {
        var info = SegmentQueryInfo<Value>(shape: nil, point: b, normal: .zero, alpha: 1)
        let nearest = nearestPoint(to: a)
        if nearest.distance <= radius {
            // Starts inside.
            info.shape = self
            info.alpha = 0
            info.normal = (a - nearest.point).normalized
        } else {
            segmentHit(from: a, to: b, radius: radius, into: &info)
        }
        return info.shape == nil ? nil : info
    }

    /// Mass info changed: the body's mass again, when this shape has one.
    @inlinable
    func setMassInfo(_ info: ShapeMassInfo<Value>) {
        let mass = massInfo.m
        massInfo = info
        if mass > 0 {
            body.accumulateMassFromShapes()
        }
    }
}

/// Fills `info` when a circle of radius `r2` moving `a`→`b` hits the circle
/// at `center` of radius `r1`.
@inlinable
func circleSegmentQuery<Value: MotionFloat>(
    _ shape: CollisionShape<Value>, _ center: SIMD2<Value>, _ r1: Value,
    _ a: SIMD2<Value>, _ b: SIMD2<Value>, _ r2: Value, _ info: inout SegmentQueryInfo<Value>
) {
    let da = a - center
    let db = b - center
    let rsum = r1 + r2
    let qa = da.dot(da) - 2 * da.dot(db) + db.dot(db)
    let qb = da.dot(db) - da.dot(da)
    let det = qb * qb - qa * (da.dot(da) - rsum * rsum)
    if det >= 0 {
        let t = (-qb - det.squareRoot()) / qa
        if 0 <= t && t <= 1 {
            let n = da.lerp(to: db, t).normalized
            info.shape = shape
            info.point = a.lerp(to: b, t) - n * r2
            info.normal = n
            info.alpha = t
        }
    }
}

/// The shape API, for `CollisionShape`s and any class that has one.
///
/// Every shape conforms as itself. A class of your own conforms by handing
/// over the shape it holds as `base`, and can then be added to a `Space` as
/// it is. A setter wakes the shape's body up.
public protocol PhysicsShape: AnyObject {
    associatedtype Value: MotionFloat
    /// The shape all of this reads and changes.
    var base: CollisionShape<Value> { get }
}

extension PhysicsShape {

    /// The body it is attached to. Only changed while it is not in a space.
    @inlinable
    public var body: Body<Value> {
        get { base.body }
        set {
            precondition(base.space == nil, "You cannot change the body on an active shape. You must remove the shape from the space before changing the body.")
            base.body = newValue
        }
    }

    /// The space it was added to.
    @inlinable
    public var space: Space<Value>? { base.space }

    /// Its bounding box as of the last step, or the last `cacheBoundingBox()`.
    @inlinable
    public var boundingBox: BoundingBox<Value> { base.bb }

    /// Caches its bounding box for where its body is now, and returns it.
    @inlinable
    @discardableResult
    public func cacheBoundingBox() -> BoundingBox<Value> { base.cacheBB() }

    /// Caches its geometry and bounding box for its body at `transform`.
    @inlinable
    @discardableResult
    public func update(transform: Transform2D<Value>) -> BoundingBox<Value> { base.update(transform) }

    // MARK: - Mass

    /// Its share of its body's mass: set it, or `density`, for the body to
    /// take its mass and moment from its shapes.
    @inlinable
    public var mass: Value {
        get { base.massInfo.m }
        set {
            let shape = base
            shape.body.activate()
            shape.massInfo.m = newValue
            shape.body.accumulateMassFromShapes()
        }
    }

    /// Its mass per unit of area.
    @inlinable
    public var density: Value {
        get { base.massInfo.m / base.massInfo.area }
        set { mass = newValue * base.massInfo.area }
    }

    /// Its moment of inertia about its own center of gravity: `mass` times
    /// its moment for a mass of 1.
    @inlinable
    public var moment: Value { base.massInfo.m * base.massInfo.i }

    @inlinable
    public var area: Value { base.massInfo.area }

    /// Its own center of gravity, in its body's coordinates.
    @inlinable
    public var centerOfGravity: SIMD2<Value> { base.massInfo.cog }

    // MARK: - Surface

    /// A sensor reports collisions to its handlers but never pushes back.
    @inlinable
    public var isSensor: Bool {
        get { base.sensor }
        set {
            base.body.activate()
            base.sensor = newValue
        }
    }

    /// How much it bounces: 0 for none, 1 for all of it. Two shapes'
    /// elasticities multiply.
    @inlinable
    public var elasticity: Value {
        get { base.e }
        set {
            precondition(newValue >= 0, "Elasticity must be positive.")
            base.body.activate()
            base.e = newValue
        }
    }

    /// Coulomb friction: 0 for none. Two shapes' frictions multiply.
    @inlinable
    public var friction: Value {
        get { base.u }
        set {
            precondition(newValue >= 0, "Friction must be positive.")
            base.body.activate()
            base.u = newValue
        }
    }

    /// How its surface moves along itself, for friction to carry what
    /// touches it: a conveyor belt. Not the shape's own velocity.
    @inlinable
    public var surfaceVelocity: SIMD2<Value> {
        get { base.surfaceV }
        set {
            base.body.activate()
            base.surfaceV = newValue
        }
    }

    /// What `CollisionHandler` it runs with the shapes it touches.
    @inlinable
    public var collisionType: CollisionType {
        get { base.collisionType }
        set {
            base.body.activate()
            base.collisionType = newValue
        }
    }

    /// What it collides with.
    @inlinable
    public var filter: ShapeFilter {
        get { base.filter }
        set {
            base.body.activate()
            base.filter = newValue
        }
    }

    // MARK: - Queries

    /// The nearest point on the shape to `point`, as of its cached geometry.
    @inlinable
    public func pointQuery(_ point: SIMD2<Value>) -> PointQueryInfo<Value> {
        base.pointQuery(point)
    }

    /// Where the segment `a`→`b`, `radius` thick, first touches the shape;
    /// nil when it misses.
    @inlinable
    public func segmentQuery(from a: SIMD2<Value>, to b: SIMD2<Value>, radius: Value = 0) -> SegmentQueryInfo<Value>? {
        base.segmentQuery(from: a, to: b, radius: radius)
    }

    /// The contact points of this shape with `other` as their geometry is
    /// cached; none when they do not touch.
    @inlinable
    public func collide<S: PhysicsShape>(with other: S) -> ContactPointSet<Value> where S.Value == Value {
        shapesCollide(base, other.base)
    }
}

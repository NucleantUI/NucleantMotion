//
//  CollisionShape.swift
//  NucleantMotion
//

/// What the engine keeps for every shape, whatever its kind: its body and
/// space, its bounding box, its material and filter, its mass.
///
/// Each shape stores one. Read and change it through the `PhysicsShape`
/// API: friction, elasticity, filter and the rest.
public struct ShapeState<Value: MotionFloat> {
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
    @usableFromInline var userData: UnsafeMutableRawPointer?

    @inlinable
    init(body: Body<Value>, massInfo: ShapeMassInfo<Value>) {
        self.body = body
        self.massInfo = massInfo
        self.bb = BoundingBox(lower: .zero, upper: .zero)
    }
}

/// The shape API: what any class that is, or has, a shape can do.
///
/// Every `CollisionShape` — `CircleShape`, `SegmentShape`, `PolyShape` —
/// is its own `base`. A class of your own conforms by handing over the
/// shape it holds as `base`, and then has the whole API and can be added to
/// a `Space` as it is. A setter wakes the shape's body up.
public protocol PhysicsShape: AnyObject {
    associatedtype Value: MotionFloat
    associatedtype Base: CollisionShape where Base.Value == Value
    /// The shape all of this reads and changes.
    var base: Base { get }
}

/// A kind of shape the engine collides: `CircleShape`, `SegmentShape` and
/// `PolyShape` conform, each its own `base`.
///
/// What every kind has in common is its `shapeState`; what each kind fills
/// in is its geometry — caching it for where its body is, the nearest point
/// on it, where a segment hits it — and which kind it is, `reference`,
/// for the collision code each pair of kinds has.
public protocol CollisionShape: PhysicsShape where Base == Self {
    /// What the engine keeps for this shape.
    var shapeState: ShapeState<Value> { get set }

    /// This shape, as the kind it is.
    var reference: ShapeReference<Value> { get }

    /// Caches the shape's world geometry for its body at `transform`, and
    /// returns its bounding box.
    func cacheData(_ transform: Transform2D<Value>) -> BoundingBox<Value>

    /// The nearest point on the shape to `point`, as of the cached geometry.
    func nearestPoint(to point: SIMD2<Value>) -> PointQueryInfo<Value>

    /// Where the segment `a`→`b`, `radius` thick, first touches the shape's
    /// surface from outside; nil when it misses.
    func segmentHit(from a: SIMD2<Value>, to b: SIMD2<Value>, radius: Value) -> SegmentQueryInfo<Value>?
}

extension CollisionShape {
    @inlinable
    public var base: Self { self }

    /// Mass info changed: the body's mass again, when this shape has one.
    @inlinable
    func setMassInfo(_ info: ShapeMassInfo<Value>) {
        let mass = shapeState.massInfo.m
        shapeState.massInfo = info
        if mass > 0 {
            shapeState.body.accumulateMassFromShapes()
        }
    }
}

extension PhysicsShape {

    /// The body it is attached to. Only changed while it is not in a space.
    @inlinable
    public var body: Body<Value> {
        get { base.shapeState.body }
        set {
            precondition(base.shapeState.space == nil, "You cannot change the body on an active shape. You must remove the shape from the space before changing the body.")
            base.shapeState.body = newValue
        }
    }

    /// The space it was added to.
    @inlinable
    public var space: Space<Value>? { base.shapeState.space }

    /// This shape, as the kind it is.
    @inlinable
    public var reference: ShapeReference<Value> { base.reference }

    /// Yours to point at whatever this shape stands for.
    @inlinable
    public var userData: UnsafeMutableRawPointer? {
        get { base.shapeState.userData }
        set { base.shapeState.userData = newValue }
    }

    /// Its bounding box as of the last step, or the last `cacheBoundingBox()`.
    @inlinable
    public var boundingBox: BoundingBox<Value> { base.shapeState.bb }

    /// Caches its bounding box for where its body is now, and returns it.
    @inlinable
    @discardableResult
    public func cacheBoundingBox() -> BoundingBox<Value> {
        update(transform: base.shapeState.body.transform)
    }

    /// Caches its geometry and bounding box for its body at `transform`.
    @inlinable
    @discardableResult
    public func update(transform: Transform2D<Value>) -> BoundingBox<Value> {
        let shape = base
        let bb = shape.cacheData(transform)
        shape.shapeState.bb = bb
        return bb
    }

    // MARK: - Mass

    /// Its share of its body's mass: set it, or `density`, for the body to
    /// take its mass and moment from its shapes.
    @inlinable
    public var mass: Value {
        get { base.shapeState.massInfo.m }
        set {
            let shape = base
            shape.shapeState.body.activate()
            shape.shapeState.massInfo.m = newValue
            shape.shapeState.body.accumulateMassFromShapes()
        }
    }

    /// Its mass per unit of area.
    @inlinable
    public var density: Value {
        get { base.shapeState.massInfo.m / base.shapeState.massInfo.area }
        set { mass = newValue * base.shapeState.massInfo.area }
    }

    /// Its moment of inertia about its own center of gravity: `mass` times
    /// its moment for a mass of 1.
    @inlinable
    public var moment: Value { base.shapeState.massInfo.m * base.shapeState.massInfo.i }

    @inlinable
    public var area: Value { base.shapeState.massInfo.area }

    /// Its own center of gravity, in its body's coordinates.
    @inlinable
    public var centerOfGravity: SIMD2<Value> { base.shapeState.massInfo.cog }

    // MARK: - Surface

    /// A sensor reports collisions to its handlers but never pushes back.
    @inlinable
    public var isSensor: Bool {
        get { base.shapeState.sensor }
        set {
            base.shapeState.body.activate()
            base.shapeState.sensor = newValue
        }
    }

    /// How much it bounces: 0 for none, 1 for all of it. Two shapes'
    /// elasticities multiply.
    @inlinable
    public var elasticity: Value {
        get { base.shapeState.e }
        set {
            precondition(newValue >= 0, "Elasticity must be positive.")
            base.shapeState.body.activate()
            base.shapeState.e = newValue
        }
    }

    /// Coulomb friction: 0 for none. Two shapes' frictions multiply.
    @inlinable
    public var friction: Value {
        get { base.shapeState.u }
        set {
            precondition(newValue >= 0, "Friction must be positive.")
            base.shapeState.body.activate()
            base.shapeState.u = newValue
        }
    }

    /// How its surface moves along itself, for friction to carry what
    /// touches it: a conveyor belt. Not the shape's own velocity.
    @inlinable
    public var surfaceVelocity: SIMD2<Value> {
        get { base.shapeState.surfaceV }
        set {
            base.shapeState.body.activate()
            base.shapeState.surfaceV = newValue
        }
    }

    /// What `CollisionHandler` it runs with the shapes it touches.
    @inlinable
    public var collisionType: CollisionType {
        get { base.shapeState.collisionType }
        set {
            base.shapeState.body.activate()
            base.shapeState.collisionType = newValue
        }
    }

    /// What it collides with.
    @inlinable
    public var filter: ShapeFilter {
        get { base.shapeState.filter }
        set {
            base.shapeState.body.activate()
            base.shapeState.filter = newValue
        }
    }

    // MARK: - Queries

    /// The nearest point on the shape to `point`, as of its cached geometry.
    @inlinable
    public func pointQuery(_ point: SIMD2<Value>) -> PointQueryInfo<Value> {
        base.nearestPoint(to: point)
    }

    /// Where the segment `a`→`b`, `radius` thick, first touches the shape;
    /// nil when it misses. Starting inside it is a hit at alpha 0.
    @inlinable
    public func segmentQuery(from a: SIMD2<Value>, to b: SIMD2<Value>, radius: Value = 0) -> SegmentQueryInfo<Value>? {
        let shape = base
        let nearest = shape.nearestPoint(to: a)
        if nearest.distance <= radius {
            return SegmentQueryInfo(shape: shape.reference, point: b, normal: (a - nearest.point).normalized, alpha: 0)
        }
        return shape.segmentHit(from: a, to: b, radius: radius)
    }

    /// The contact points of this shape with `other` as their geometry is
    /// cached; none when they do not touch.
    @inlinable
    public func collide<S: PhysicsShape>(with other: S) -> ContactPointSet<Value> where S.Value == Value {
        shapesCollide(ShapeHandle(base), ShapeHandle(other.base))
    }
}

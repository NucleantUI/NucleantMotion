//
//  ShapeReference.swift
//  NucleantMotion
//

/// One shape, as the kind it is: what a query finds, what an arbiter
/// touches, what a body has on it.
///
/// Switch on it for the shape itself; what every kind has — its body, its
/// collision type, its filter — is here too. Two references are equal when
/// they are to the same shape.
public enum ShapeReference<Value: MotionFloat>: Hashable {
    case circle(CircleShape<Value>)
    case segment(SegmentShape<Value>)
    case poly(PolyShape<Value>)

    @inlinable
    public static func == (lhs: ShapeReference, rhs: ShapeReference) -> Bool {
        lhs.objectIdentifier == rhs.objectIdentifier
    }

    @inlinable
    public func hash(into hasher: inout Hasher) {
        hasher.combine(objectIdentifier)
    }

    @inlinable
    var objectIdentifier: ObjectIdentifier {
        switch self {
        case .circle(let shape): ObjectIdentifier(shape)
        case .segment(let shape): ObjectIdentifier(shape)
        case .poly(let shape): ObjectIdentifier(shape)
        }
    }

    /// Whether this is `shape`, or the shape a class of yours holds.
    @inlinable
    public func refers<S: PhysicsShape>(to shape: S) -> Bool where S.Value == Value {
        objectIdentifier == ObjectIdentifier(shape.base)
    }

    @inlinable
    var state: ShapeState<Value> {
        switch self {
        case .circle(let shape): shape.shapeState
        case .segment(let shape): shape.shapeState
        case .poly(let shape): shape.shapeState
        }
    }

    /// The body it is attached to.
    @inlinable
    public var body: Body<Value> { state.body }

    @inlinable
    public var collisionType: CollisionType { state.collisionType }

    @inlinable
    public var filter: ShapeFilter { state.filter }

    @inlinable
    public var isSensor: Bool { state.sensor }

    @inlinable
    public var boundingBox: BoundingBox<Value> { state.bb }

    @inlinable
    public var userData: UnsafeMutableRawPointer? { state.userData }

    @inlinable
    public var circle: CircleShape<Value>? {
        if case .circle(let shape) = self { return shape }
        return nil
    }

    @inlinable
    public var segment: SegmentShape<Value>? {
        if case .segment(let shape) = self { return shape }
        return nil
    }

    @inlinable
    public var poly: PolyShape<Value>? {
        if case .poly(let shape) = self { return shape }
        return nil
    }

    @inlinable
    var handle: ShapeHandle<Value> {
        switch self {
        case .circle(let shape): .circle(Unmanaged.passUnretained(shape))
        case .segment(let shape): .segment(Unmanaged.passUnretained(shape))
        case .poly(let shape): .poly(Unmanaged.passUnretained(shape))
        }
    }
}

/// A shape as the engine keeps it — in the spatial index, in arbiters, in
/// the contact code: the kind and an unretained pointer, so passing it
/// around costs no reference counting. Its body's list of shapes is what
/// keeps the shape alive while it is in a space.
@usableFromInline
enum ShapeHandle<Value: MotionFloat>: Equatable {
    case circle(Unmanaged<CircleShape<Value>>)
    case segment(Unmanaged<SegmentShape<Value>>)
    case poly(Unmanaged<PolyShape<Value>>)

    @inlinable
    init<S: CollisionShape>(_ shape: S) where S.Value == Value {
        self = shape.reference.handle
    }

    @inlinable
    static func == (lhs: ShapeHandle, rhs: ShapeHandle) -> Bool {
        lhs.pointer == rhs.pointer
    }

    @inlinable
    var pointer: UnsafeMutableRawPointer {
        switch self {
        case .circle(let shape): shape.toOpaque()
        case .segment(let shape): shape.toOpaque()
        case .poly(let shape): shape.toOpaque()
        }
    }

    @inlinable
    var reference: ShapeReference<Value> {
        switch self {
        case .circle(let shape): .circle(shape.takeUnretainedValue())
        case .segment(let shape): .segment(shape.takeUnretainedValue())
        case .poly(let shape): .poly(shape.takeUnretainedValue())
        }
    }

    /// Circles first, then segments, then polygons: the order the collision
    /// code takes a pair in.
    @inlinable
    var order: Int {
        switch self {
        case .circle: 0
        case .segment: 1
        case .poly: 2
        }
    }

    // MARK: - State

    @inlinable
    var body: Body<Value> {
        switch self {
        case .circle(let shape): shape.takeUnretainedValue().shapeState.body
        case .segment(let shape): shape.takeUnretainedValue().shapeState.body
        case .poly(let shape): shape.takeUnretainedValue().shapeState.body
        }
    }

    @inlinable
    var bb: BoundingBox<Value> {
        switch self {
        case .circle(let shape): shape.takeUnretainedValue().shapeState.bb
        case .segment(let shape): shape.takeUnretainedValue().shapeState.bb
        case .poly(let shape): shape.takeUnretainedValue().shapeState.bb
        }
    }

    @inlinable
    var hashid: Int {
        switch self {
        case .circle(let shape): shape.takeUnretainedValue().shapeState.hashid
        case .segment(let shape): shape.takeUnretainedValue().shapeState.hashid
        case .poly(let shape): shape.takeUnretainedValue().shapeState.hashid
        }
    }

    @inlinable
    var filter: ShapeFilter {
        switch self {
        case .circle(let shape): shape.takeUnretainedValue().shapeState.filter
        case .segment(let shape): shape.takeUnretainedValue().shapeState.filter
        case .poly(let shape): shape.takeUnretainedValue().shapeState.filter
        }
    }

    @inlinable
    var sensor: Bool {
        switch self {
        case .circle(let shape): shape.takeUnretainedValue().shapeState.sensor
        case .segment(let shape): shape.takeUnretainedValue().shapeState.sensor
        case .poly(let shape): shape.takeUnretainedValue().shapeState.sensor
        }
    }

    @inlinable
    var massInfo: ShapeMassInfo<Value> {
        switch self {
        case .circle(let shape): shape.takeUnretainedValue().shapeState.massInfo
        case .segment(let shape): shape.takeUnretainedValue().shapeState.massInfo
        case .poly(let shape): shape.takeUnretainedValue().shapeState.massInfo
        }
    }

    /// Elasticity, friction, surface velocity and collision type: what an
    /// arbiter takes from its shapes each step.
    @inlinable
    var material: (e: Value, u: Value, surfaceV: SIMD2<Value>, collisionType: CollisionType) {
        switch self {
        case .circle(let shape):
            let state = shape.takeUnretainedValue()
            return (state.shapeState.e, state.shapeState.u, state.shapeState.surfaceV, state.shapeState.collisionType)
        case .segment(let shape):
            let state = shape.takeUnretainedValue()
            return (state.shapeState.e, state.shapeState.u, state.shapeState.surfaceV, state.shapeState.collisionType)
        case .poly(let shape):
            let state = shape.takeUnretainedValue()
            return (state.shapeState.e, state.shapeState.u, state.shapeState.surfaceV, state.shapeState.collisionType)
        }
    }

    /// Changes the shape's state in place.
    @inlinable
    func modify(_ change: (inout ShapeState<Value>) -> Void) {
        switch self {
        case .circle(let shape): change(&shape.takeUnretainedValue().shapeState)
        case .segment(let shape): change(&shape.takeUnretainedValue().shapeState)
        case .poly(let shape): change(&shape.takeUnretainedValue().shapeState)
        }
    }

    // MARK: - Geometry

    /// Caches the geometry for the body's transform now; the bounding box.
    @inlinable
    @discardableResult
    func cacheBB() -> BoundingBox<Value> {
        update(body.transform)
    }

    @inlinable
    @discardableResult
    func update(_ transform: Transform2D<Value>) -> BoundingBox<Value> {
        switch self {
        case .circle(let shape): shape.takeUnretainedValue().update(transform: transform)
        case .segment(let shape): shape.takeUnretainedValue().update(transform: transform)
        case .poly(let shape): shape.takeUnretainedValue().update(transform: transform)
        }
    }

    @inlinable
    func pointQuery(_ point: SIMD2<Value>) -> PointQueryInfo<Value> {
        switch self {
        case .circle(let shape): shape.takeUnretainedValue().nearestPoint(to: point)
        case .segment(let shape): shape.takeUnretainedValue().nearestPoint(to: point)
        case .poly(let shape): shape.takeUnretainedValue().nearestPoint(to: point)
        }
    }

    @inlinable
    func segmentQuery(from a: SIMD2<Value>, to b: SIMD2<Value>, radius: Value) -> SegmentQueryInfo<Value>? {
        switch self {
        case .circle(let shape): shape.takeUnretainedValue().segmentQuery(from: a, to: b, radius: radius)
        case .segment(let shape): shape.takeUnretainedValue().segmentQuery(from: a, to: b, radius: radius)
        case .poly(let shape): shape.takeUnretainedValue().segmentQuery(from: a, to: b, radius: radius)
        }
    }
}

extension Array {
    /// Removes the first element `matches`, moving the last element into its
    /// place: order is not kept.
    @inlinable
    mutating func swapRemoveFirst(where matches: (Element) -> Bool) {
        guard let index = firstIndex(where: matches) else { return }
        swapAt(index, count - 1)
        removeLast()
    }
}

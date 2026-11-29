//
//  ShapeTypes.swift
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
    public var shape: ShapeReference<Value>?
    /// The closest point on its surface.
    public var point: SIMD2<Value>
    /// How far that point is; negative when the queried point is inside.
    public var distance: Value
    /// The direction the distance grows in: the surface normal there.
    public var gradient: SIMD2<Value>

    @inlinable
    public init(shape: ShapeReference<Value>?, point: SIMD2<Value>, distance: Value, gradient: SIMD2<Value>) {
        self.shape = shape
        self.point = point
        self.distance = distance
        self.gradient = gradient
    }
}

/// Where a segment, or a circle moving along one, first touches a shape.
public struct SegmentQueryInfo<Value: MotionFloat> {
    /// The shape, nil when it touched none.
    public var shape: ShapeReference<Value>?
    /// Where on the shape it touched.
    public var point: SIMD2<Value>
    /// The shape's surface normal there.
    public var normal: SIMD2<Value>
    /// How far along the segment, 0…1.
    public var alpha: Value

    @inlinable
    public init(shape: ShapeReference<Value>?, point: SIMD2<Value>, normal: SIMD2<Value>, alpha: Value) {
        self.shape = shape
        self.point = point
        self.normal = normal
        self.alpha = alpha
    }

    /// No hit yet, on the way from somewhere to `end`.
    @inlinable
    static func miss(at end: SIMD2<Value>) -> SegmentQueryInfo {
        SegmentQueryInfo(shape: nil, point: end, normal: .zero, alpha: 1)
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

/// Fills `info` when a circle of radius `r2` moving `a`→`b` hits the circle
/// at `center` of radius `r1`, which belongs to `shape`.
@inlinable
func circleSegmentQuery<Value: MotionFloat>(
    _ shape: ShapeReference<Value>, _ center: SIMD2<Value>, _ r1: Value,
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

extension MotionFloat {
    /// Distances under this are taken as zero.
    @inlinable
    static var magicEpsilon: Self { 1e-5 }
}

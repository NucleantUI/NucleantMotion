//
//  PolyShape.swift
//  NucleantMotion
//

/// One edge of a polygon: the vertex it ends at and its outward normal.
@usableFromInline
struct SplittingPlane<Value: MotionFloat> {
    @usableFromInline var v0: SIMD2<Value>
    @usableFromInline var n: SIMD2<Value>

    @inlinable
    init(v0: SIMD2<Value>, n: SIMD2<Value>) {
        self.v0 = v0
        self.n = n
    }
}

/// A convex polygon on a body, its corners rounded by `radius`: a box, a
/// wedge, any convex outline.
///
/// The vertices given are made into their convex hull, so their order does
/// not matter; a concave outline needs several polygons.
public final class PolyShape<Value: MotionFloat>: CollisionShape {
    public var shapeState: ShapeState<Value>
    @usableFromInline var r: Value
    /// The edges in world coordinates, as of the last cache.
    @usableFromInline var planes: [SplittingPlane<Value>]
    /// The edges in body coordinates.
    @usableFromInline var localPlanes: [SplittingPlane<Value>]

    /// The convex hull of `vertices`, put through `transform` first, on
    /// `body`, rounded by `radius`.
    @inlinable
    public convenience init<B: PhysicsBody>(
        body: B, vertices: [SIMD2<Value>], transform: Transform2D<Value> = .identity, radius: Value = 0
    ) where B.Value == Value {
        // Transformed before the hull is taken, for a negative scale.
        let hull = convexHull(of: vertices.map(transform.transformPoint), tolerance: 0)
        self.init(body: body, hullVertices: hull, radius: radius)
    }

    /// `vertices` as they are, which must already be convex and wound
    /// counterclockwise in a y-up space (clockwise in a y-down one).
    @inlinable
    public init<B: PhysicsBody>(body: B, hullVertices vertices: [SIMD2<Value>], radius: Value = 0) where B.Value == Value {
        r = radius
        localPlanes = PolyShape.planes(for: vertices)
        planes = localPlanes
        shapeState = ShapeState(body: body.base, massInfo: PolyShape.massInfo(mass: 0, vertices: vertices, radius: radius))
    }

    /// A box `width` by `height` centered on the body's origin.
    @inlinable
    public convenience init<B: PhysicsBody>(box body: B, width: Value, height: Value, radius: Value = 0) where B.Value == Value {
        let halfWidth = width / 2
        let halfHeight = height / 2
        self.init(box: body, bounds: BoundingBox(left: -halfWidth, bottom: -halfHeight, right: halfWidth, top: halfHeight), radius: radius)
    }

    /// A box over `bounds`, in body coordinates.
    @inlinable
    public convenience init<B: PhysicsBody>(box body: B, bounds: BoundingBox<Value>, radius: Value = 0) where B.Value == Value {
        self.init(body: body, hullVertices: [
            SIMD2(bounds.right, bounds.bottom),
            SIMD2(bounds.right, bounds.top),
            SIMD2(bounds.left, bounds.top),
            SIMD2(bounds.left, bounds.bottom),
        ], radius: radius)
    }

    @inlinable
    static func planes(for vertices: [SIMD2<Value>]) -> [SplittingPlane<Value>] {
        let count = vertices.count
        return (0..<count).map { i in
            let a = vertices[(i - 1 + count) % count]
            let b = vertices[i]
            return SplittingPlane(v0: b, n: (b - a).rperp.normalized)
        }
    }

    @inlinable
    static func massInfo(mass: Value, vertices: [SIMD2<Value>], radius: Value) -> ShapeMassInfo<Value> {
        // The moment leaves out the radius.
        let centroid = centroidForPoly(vertices: vertices)
        return ShapeMassInfo(
            m: mass,
            i: momentForPoly(mass: 1, vertices: vertices, offset: -centroid, radius: radius),
            cog: centroid,
            area: areaForPoly(vertices: vertices, radius: radius)
        )
    }

    @inlinable
    public var reference: ShapeReference<Value> { .poly(self) }

    /// How many vertices it has.
    @inlinable
    public var count: Int { localPlanes.count }

    /// Vertex `index`, in body coordinates.
    @inlinable
    public func vertex(_ index: Int) -> SIMD2<Value> {
        precondition(0 <= index && index < count, "Index out of range.")
        return localPlanes[index].v0
    }

    /// Its vertices, in body coordinates.
    @inlinable
    public var vertices: [SIMD2<Value>] { localPlanes.map(\.v0) }

    /// Its vertices in world coordinates, as of the last cache.
    @inlinable
    public var worldVertices: [SIMD2<Value>] { planes.map(\.v0) }

    /// How much its corners are rounded. The moment and area do not follow
    /// a change.
    @inlinable
    public var radius: Value {
        get { r }
        set { r = newValue }
    }

    /// New vertices, in one jump: their convex hull, through `transform`.
    @inlinable
    public func setVertices(_ vertices: [SIMD2<Value>], transform: Transform2D<Value> = .identity) {
        setHullVertices(convexHull(of: vertices.map(transform.transformPoint), tolerance: 0))
    }

    /// New vertices as they are, already convex and wound.
    @inlinable
    public func setHullVertices(_ vertices: [SIMD2<Value>]) {
        localPlanes = PolyShape.planes(for: vertices)
        planes = localPlanes
        setMassInfo(PolyShape.massInfo(mass: shapeState.massInfo.m, vertices: vertices, radius: r))
    }

    @inlinable
    public func cacheData(_ transform: Transform2D<Value>) -> BoundingBox<Value> {
        var lower = SIMD2<Value>(repeating: .infinity)
        var upper = SIMD2<Value>(repeating: -.infinity)
        let count = localPlanes.count
        localPlanes.withUnsafeBufferPointer { source in
            planes.withUnsafeMutableBufferPointer { destination in
                for i in 0..<count {
                    let v = transform.transformPoint(source[i].v0)
                    destination[i] = SplittingPlane(v0: v, n: transform.transformVector(source[i].n))
                    lower = Value.lanewiseMin(lower, v)
                    upper = Value.lanewiseMax(upper, v)
                }
            }
        }
        let radius = SIMD2(repeating: r)
        return BoundingBox(lower: lower - radius, upper: upper + radius)
    }

    @inlinable
    public func nearestPoint(to point: SIMD2<Value>) -> PointQueryInfo<Value> {
        let count = planes.count
        var minDistance = Value.infinity
        var closestPoint = SIMD2<Value>.zero
        var closestNormal = SIMD2<Value>.zero
        var outside = false
        planes.withUnsafeBufferPointer { planes in
            var v0 = planes[count - 1].v0
            for i in 0..<count {
                let v1 = planes[i].v0
                outside = outside || planes[i].n.dot(point - v1) > 0
                let closest = closestPointOnSegment(point, v0, v1)
                let distance = point.distance(to: closest)
                if distance < minDistance {
                    minDistance = distance
                    closestPoint = closest
                    closestNormal = planes[i].n
                }
                v0 = v1
            }
        }
        let distance = outside ? minDistance : -minDistance
        let g = (point - closestPoint) * (1 / distance)
        return PointQueryInfo(
            shape: .poly(self),
            point: closestPoint + g * r,
            distance: distance - r,
            // The closest edge's normal, when the point is right on it.
            gradient: minDistance > Value.magicEpsilon ? g : closestNormal
        )
    }

    @inlinable
    public func segmentHit(from a: SIMD2<Value>, to b: SIMD2<Value>, radius r2: Value) -> SegmentQueryInfo<Value>? {
        var info = SegmentQueryInfo<Value>.miss(at: b)
        let count = planes.count
        let rsum = r + r2
        planes.withUnsafeBufferPointer { planes in
            for i in 0..<count {
                let n = planes[i].n
                let an = a.dot(n)
                let d = an - planes[i].v0.dot(n) - rsum
                if d < 0 { continue }

                let bn = b.dot(n)
                // d is never negative here: kept from dividing by zero.
                let t = d / Swift.max(an - bn, .leastNormalMagnitude)
                if t < 0 || 1 < t { continue }

                let point = a.lerp(to: b, t)
                let dt = n.cross(point)
                let dtMin = n.cross(planes[(i - 1 + count) % count].v0)
                let dtMax = n.cross(planes[i].v0)
                if dtMin <= dt && dt <= dtMax {
                    info.shape = .poly(self)
                    info.point = a.lerp(to: b, t) - n * r2
                    info.normal = n
                    info.alpha = t
                }
            }

            // The rounded corners too.
            if rsum > 0 {
                for i in 0..<count {
                    var circleInfo = SegmentQueryInfo<Value>.miss(at: b)
                    circleSegmentQuery(.poly(self), planes[i].v0, r, a, b, r2, &circleInfo)
                    if circleInfo.alpha < info.alpha {
                        info = circleInfo
                    }
                }
            }
        }
        return info.shape == nil ? nil : info
    }
}

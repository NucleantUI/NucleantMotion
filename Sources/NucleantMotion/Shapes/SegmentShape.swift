//
//  SegmentShape.swift
//  NucleantMotion
//

/// A line segment on a body, with rounded ends `radius` thick: the ground,
/// walls, a terrain made of many.
///
/// Segments joined end to end can be told about their neighbors
/// (`setNeighbors(previous:next:)`), so a shape sliding along them does not
/// catch on the joins.
public final class SegmentShape<Value: MotionFloat>: CollisionShape {
    public var shapeState: ShapeState<Value>
    /// The ends and the normal, in body coordinates, and in world coordinates
    /// as of the last cache.
    @usableFromInline var a: SIMD2<Value>
    @usableFromInline var b: SIMD2<Value>
    @usableFromInline var n: SIMD2<Value>
    @usableFromInline var ta: SIMD2<Value> = .zero
    @usableFromInline var tb: SIMD2<Value> = .zero
    @usableFromInline var tn: SIMD2<Value> = .zero
    @usableFromInline var r: Value
    /// The directions to the neighboring segments' far ends, zero for none.
    @usableFromInline var aTangent: SIMD2<Value> = .zero
    @usableFromInline var bTangent: SIMD2<Value> = .zero

    /// A segment from `a` to `b` on `body`, in its coordinates, rounded by
    /// `radius`.
    @inlinable
    public init<B: PhysicsBody>(body: B, from a: SIMD2<Value>, to b: SIMD2<Value>, radius: Value) where B.Value == Value {
        self.a = a
        self.b = b
        self.n = (b - a).normalized.rperp
        self.r = radius
        shapeState = ShapeState(body: body.base, massInfo: SegmentShape.massInfo(mass: 0, a: a, b: b, radius: radius))
    }

    @inlinable
    static func massInfo(mass: Value, a: SIMD2<Value>, b: SIMD2<Value>, radius: Value) -> ShapeMassInfo<Value> {
        ShapeMassInfo(
            m: mass,
            // A box: close.
            i: momentForBox(mass: 1, width: a.distance(to: b) + 2 * radius, height: 2 * radius),
            cog: a.lerp(to: b, 0.5),
            area: areaForSegment(from: a, to: b, radius: radius)
        )
    }

    @inlinable
    public var reference: ShapeReference<Value> { .segment(self) }

    /// The first end, in body coordinates.
    @inlinable
    public var start: SIMD2<Value> { a }

    /// The second end, in body coordinates.
    @inlinable
    public var end: SIMD2<Value> { b }

    /// Its normal, in body coordinates: `start`→`end` turned a quarter
    /// clockwise (y up).
    @inlinable
    public var normal: SIMD2<Value> { n }

    /// Its thickness. Changing it resizes the shape in one jump.
    @inlinable
    public var radius: Value {
        get { r }
        set {
            r = newValue
            setMassInfo(SegmentShape.massInfo(mass: shapeState.massInfo.m, a: a, b: b, radius: r))
        }
    }

    /// Its ends in world coordinates, as of the last cache.
    @inlinable
    public var worldStart: SIMD2<Value> { ta }

    @inlinable
    public var worldEnd: SIMD2<Value> { tb }

    /// Moves its ends in one jump, without the collision response a move
    /// would have.
    @inlinable
    public func setEndpoints(_ start: SIMD2<Value>, _ end: SIMD2<Value>) {
        a = start
        b = end
        n = (end - start).normalized.rperp
        setMassInfo(SegmentShape.massInfo(mass: shapeState.massInfo.m, a: a, b: b, radius: r))
    }

    /// The far ends of the segments joined to this one's start and end, in
    /// body coordinates: collisions are smoothed over the joins.
    @inlinable
    public func setNeighbors(previous: SIMD2<Value>, next: SIMD2<Value>) {
        aTangent = previous - a
        bTangent = next - b
    }

    @inlinable
    public func cacheData(_ transform: Transform2D<Value>) -> BoundingBox<Value> {
        ta = transform.transformPoint(a)
        tb = transform.transformPoint(b)
        tn = transform.transformVector(n)
        let radius = SIMD2(repeating: r)
        return BoundingBox(lower: Value.lanewiseMin(ta, tb) - radius, upper: Value.lanewiseMax(ta, tb) + radius)
    }

    @inlinable
    public func nearestPoint(to point: SIMD2<Value>) -> PointQueryInfo<Value> {
        let closest = closestPointOnSegment(point, ta, tb)
        let delta = point - closest
        let d = delta.length
        let g = delta * (1 / d)
        return PointQueryInfo(
            shape: .segment(self),
            point: d != 0 ? closest + g * r : closest,
            distance: d - r,
            // The normal, when the point is right on the segment.
            gradient: d > Value.magicEpsilon ? g : tn
        )
    }

    @inlinable
    public func segmentHit(from qa: SIMD2<Value>, to qb: SIMD2<Value>, radius r2: Value) -> SegmentQueryInfo<Value>? {
        var info = SegmentQueryInfo<Value>.miss(at: qb)
        let n = tn
        let d = (ta - qa).dot(n)
        let r = self.r + r2

        let flippedN = d > 0 ? -n : n
        let segOffset = flippedN * r - qa

        // The ends relative to `qa`, moved out by the thickness.
        let segA = ta + segOffset
        let segB = tb + segOffset
        let delta = qb - qa

        if delta.cross(segA) * delta.cross(segB) <= 0 {
            let dOffset = d + (d > 0 ? -r : r)
            let ad = -dOffset
            let bd = delta.dot(n) - dOffset
            if ad * bd < 0 {
                let t = ad / (ad - bd)
                info.shape = .segment(self)
                info.point = qa.lerp(to: qb, t) - flippedN * r2
                info.normal = flippedN
                info.alpha = t
            }
        } else if r != 0 {
            var info1 = SegmentQueryInfo<Value>.miss(at: qb)
            var info2 = SegmentQueryInfo<Value>.miss(at: qb)
            circleSegmentQuery(.segment(self), ta, self.r, qa, qb, r2, &info1)
            circleSegmentQuery(.segment(self), tb, self.r, qa, qb, r2, &info2)
            info = info1.alpha < info2.alpha ? info1 : info2
        }
        return info.shape == nil ? nil : info
    }
}

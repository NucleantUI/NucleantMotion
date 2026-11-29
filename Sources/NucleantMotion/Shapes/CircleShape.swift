//
//  CircleShape.swift
//  NucleantMotion
//

/// A solid circle on a body. The fastest shape to collide.
public final class CircleShape<Value: MotionFloat>: CollisionShape {
    public var shapeState: ShapeState<Value>
    /// The center, in body coordinates, and in world coordinates as of the
    /// last cache.
    @usableFromInline var c: SIMD2<Value>
    @usableFromInline var tc: SIMD2<Value> = .zero
    @usableFromInline var r: Value

    /// A circle of `radius` on `body`, its center `offset` from the body's
    /// origin.
    @inlinable
    public init<B: PhysicsBody>(body: B, radius: Value, offset: SIMD2<Value> = .zero) where B.Value == Value {
        c = offset
        r = radius
        shapeState = ShapeState(body: body.base, massInfo: CircleShape.massInfo(mass: 0, radius: radius, center: offset))
    }

    @inlinable
    static func massInfo(mass: Value, radius: Value, center: SIMD2<Value>) -> ShapeMassInfo<Value> {
        ShapeMassInfo(
            m: mass,
            i: momentForCircle(mass: 1, innerRadius: 0, outerRadius: radius),
            cog: center,
            area: areaForCircle(innerRadius: 0, outerRadius: radius)
        )
    }

    @inlinable
    public var reference: ShapeReference<Value> { .circle(self) }

    /// Its center, in body coordinates. Changing it moves the shape in one
    /// jump, without the collision response a move would have.
    @inlinable
    public var offset: SIMD2<Value> {
        get { c }
        set {
            c = newValue
            setMassInfo(CircleShape.massInfo(mass: shapeState.massInfo.m, radius: r, center: c))
        }
    }

    /// Its radius. Changing it resizes the shape in one jump.
    @inlinable
    public var radius: Value {
        get { r }
        set {
            r = newValue
            setMassInfo(CircleShape.massInfo(mass: shapeState.massInfo.m, radius: r, center: c))
        }
    }

    /// Its center in world coordinates, as of the last cache.
    @inlinable
    public var worldCenter: SIMD2<Value> { tc }

    @inlinable
    public func cacheData(_ transform: Transform2D<Value>) -> BoundingBox<Value> {
        tc = transform.transformPoint(c)
        return BoundingBox(center: tc, radius: r)
    }

    @inlinable
    public func nearestPoint(to point: SIMD2<Value>) -> PointQueryInfo<Value> {
        let delta = point - tc
        let d = delta.length
        let rOverD = d > 0 ? r / d : r
        return PointQueryInfo(
            shape: .circle(self),
            point: tc + delta * rOverD,
            distance: d - r,
            // Up, when the point is right at the center.
            gradient: d > Value.magicEpsilon ? delta * (1 / d) : SIMD2(0, 1)
        )
    }

    @inlinable
    public func segmentHit(from a: SIMD2<Value>, to b: SIMD2<Value>, radius: Value) -> SegmentQueryInfo<Value>? {
        var info = SegmentQueryInfo<Value>.miss(at: b)
        circleSegmentQuery(.circle(self), tc, r, a, b, radius, &info)
        return info.shape == nil ? nil : info
    }
}

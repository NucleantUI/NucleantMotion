//
//  BoundingBox.swift
//  NucleantMotion
//

/// An axis-aligned box: `lower` is its left-bottom corner, `upper` its
/// right-top one (in a y-down space, left-top and right-bottom).
///
/// Kept as two vectors so merging and growing boxes are one lanewise min and
/// one max.
public struct BoundingBox<Value: MotionFloat>: Hashable, Sendable {
    /// (left, bottom).
    public var lower: SIMD2<Value>
    /// (right, top).
    public var upper: SIMD2<Value>

    @inlinable
    public init(lower: SIMD2<Value>, upper: SIMD2<Value>) {
        self.lower = lower
        self.upper = upper
    }

    @inlinable
    public init(left: Value, bottom: Value, right: Value, top: Value) {
        self.init(lower: SIMD2(left, bottom), upper: SIMD2(right, top))
    }

    /// The box `halfWidth`, `halfHeight` either side of `center`.
    @inlinable
    public init(center: SIMD2<Value>, halfWidth: Value, halfHeight: Value) {
        let half = SIMD2(halfWidth, halfHeight)
        self.init(lower: center - half, upper: center + half)
    }

    /// The box around a circle.
    @inlinable
    public init(center: SIMD2<Value>, radius: Value) {
        self.init(center: center, halfWidth: radius, halfHeight: radius)
    }

    @inlinable public var left: Value { lower.x }
    @inlinable public var bottom: Value { lower.y }
    @inlinable public var right: Value { upper.x }
    @inlinable public var top: Value { upper.y }

    @inlinable
    public var size: SIMD2<Value> { upper - lower }

    @inlinable
    public var center: SIMD2<Value> { Value.mix(lower, upper, 0.5) }

    @inlinable
    public var area: Value {
        let size = self.size
        return size.x * size.y
    }

    @inlinable
    public func intersects(_ other: BoundingBox) -> Bool {
        lower.x <= other.upper.x && other.lower.x <= upper.x && lower.y <= other.upper.y && other.lower.y <= upper.y
    }

    /// Whether `other` lies wholly inside this box.
    @inlinable
    public func contains(_ other: BoundingBox) -> Bool {
        lower.x <= other.lower.x && upper.x >= other.upper.x && lower.y <= other.lower.y && upper.y >= other.upper.y
    }

    @inlinable
    public func contains(_ point: SIMD2<Value>) -> Bool {
        lower.x <= point.x && upper.x >= point.x && lower.y <= point.y && upper.y >= point.y
    }

    /// The smallest box around both.
    @inlinable
    public func merged(with other: BoundingBox) -> BoundingBox {
        BoundingBox(lower: Value.lanewiseMin(lower, other.lower), upper: Value.lanewiseMax(upper, other.upper))
    }

    /// The smallest box around this one and `point`.
    @inlinable
    public func expanded(toInclude point: SIMD2<Value>) -> BoundingBox {
        BoundingBox(lower: Value.lanewiseMin(lower, point), upper: Value.lanewiseMax(upper, point))
    }

    /// The area `merged(with:)` would have.
    @inlinable
    public func mergedArea(with other: BoundingBox) -> Value {
        let size = Value.lanewiseMax(upper, other.upper) - Value.lanewiseMin(lower, other.lower)
        return size.x * size.y
    }

    /// The box moved by `offset`.
    @inlinable
    public func offset(by offset: SIMD2<Value>) -> BoundingBox {
        BoundingBox(lower: lower + offset, upper: upper + offset)
    }

    /// `point` moved to the nearest point inside the box.
    @inlinable
    public func clamp(_ point: SIMD2<Value>) -> SIMD2<Value> {
        Value.clamp(point, lower, upper)
    }

    /// `point` wrapped around into the box, as a torus: off the right edge
    /// comes back in at the left.
    @inlinable
    public func wrap(_ point: SIMD2<Value>) -> SIMD2<Value> {
        let size = SIMD2(Swift.abs(upper.x - lower.x), Swift.abs(upper.y - lower.y))
        let modX = (point.x - lower.x).truncatingRemainder(dividingBy: size.x)
        let modY = (point.y - lower.y).truncatingRemainder(dividingBy: size.y)
        let x = modX > 0 ? modX : modX + size.x
        let y = modY > 0 ? modY : modY + size.y
        return SIMD2(x, y) + lower
    }

    /// Where along the segment `a`→`b` it first touches the box, as a
    /// fraction 0…1; infinity when it misses.
    @inlinable
    public func segmentQuery(from a: SIMD2<Value>, to b: SIMD2<Value>) -> Value {
        let delta = b - a
        var tmin = -Value.infinity
        var tmax = Value.infinity

        if delta.x == 0 {
            if a.x < lower.x || upper.x < a.x { return .infinity }
        } else {
            let t1 = (lower.x - a.x) / delta.x
            let t2 = (upper.x - a.x) / delta.x
            tmin = Swift.max(tmin, Swift.min(t1, t2))
            tmax = Swift.min(tmax, Swift.max(t1, t2))
        }

        if delta.y == 0 {
            if a.y < lower.y || upper.y < a.y { return .infinity }
        } else {
            let t1 = (lower.y - a.y) / delta.y
            let t2 = (upper.y - a.y) / delta.y
            tmin = Swift.max(tmin, Swift.min(t1, t2))
            tmax = Swift.min(tmax, Swift.max(t1, t2))
        }

        if tmin <= tmax && 0 <= tmax && tmin <= 1 {
            return Swift.max(tmin, 0)
        }
        return .infinity
    }

    /// Whether the segment `a`→`b` touches the box.
    @inlinable
    public func intersectsSegment(from a: SIMD2<Value>, to b: SIMD2<Value>) -> Bool {
        segmentQuery(from: a, to: b) != .infinity
    }

    /// How far apart the centers of two boxes are, along x plus along y,
    /// doubled. The tie breaker a tree insert uses.
    @inlinable
    func proximity(to other: BoundingBox) -> Value {
        let delta = (lower + upper) - (other.lower + other.upper)
        return Swift.abs(delta.x) + Swift.abs(delta.y)
    }
}

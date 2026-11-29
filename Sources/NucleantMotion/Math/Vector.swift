//
//  Vector.swift
//  NucleantMotion
//
//  A point, a velocity, a force or a rotation in NucleantMotion is a plain
//  `SIMD2<Value>` — the same type NucleantUI's `Point` and `Size` are, and the
//  one a Skia canvas takes — with the 2D operations physics needs added here.
//  A rotation is the unit vector (cos θ, sin θ); `rotated(by:)` turns one
//  vector by another like a complex multiply.
//

extension SIMD2 where Scalar: MotionFloat {

    /// The unit vector at `angle` radians from +x: (cos, sin).
    @inlinable
    public init(angle: Scalar) {
        self.init(Scalar.cos(angle), Scalar.sin(angle))
    }

    /// The angle of this vector from +x, in radians.
    @inlinable
    public var angle: Scalar { Scalar.atan2(y, x) }

    @inlinable
    public func dot(_ other: Self) -> Scalar { Scalar.dot(self, other) }

    /// The z of the 3D cross product: `x·other.y - y·other.x`.
    @inlinable
    public func cross(_ other: Self) -> Scalar { Scalar.cross(self, other) }

    /// Turned a quarter counterclockwise: (-y, x).
    @inlinable
    public var perp: Self { Self(-y, x) }

    /// Turned a quarter clockwise: (y, -x).
    @inlinable
    public var rperp: Self { Self(y, -x) }

    @inlinable
    public var length: Scalar { Scalar.length(self) }

    @inlinable
    public var lengthSquared: Scalar { Scalar.lengthSquared(self) }

    /// This vector at length 1. The zero vector stays zero: the length has
    /// the smallest normal number added before it divides.
    @inlinable
    public var normalized: Self { self * (1 / (length + .leastNormalMagnitude)) }

    /// This vector turned by `rotation`, a unit vector (cos θ, sin θ).
    @inlinable
    public func rotated(by rotation: Self) -> Self {
        Self(x * rotation.x - y * rotation.y, x * rotation.y + y * rotation.x)
    }

    /// This vector turned back by `rotation`: `rotated(by:)` undone.
    @inlinable
    public func unrotated(by rotation: Self) -> Self {
        Self(x * rotation.x + y * rotation.y, y * rotation.x - x * rotation.y)
    }

    /// The part of this vector along `other`.
    @inlinable
    public func projected(onto other: Self) -> Self {
        other * (dot(other) / other.dot(other))
    }

    @inlinable
    public func distance(to other: Self) -> Scalar { Scalar.distance(self, other) }

    @inlinable
    public func distanceSquared(to other: Self) -> Scalar { Scalar.distanceSquared(self, other) }

    /// Whether `other` is closer than `distance`.
    @inlinable
    public func isNear(_ other: Self, within distance: Scalar) -> Bool {
        distanceSquared(to: other) < distance * distance
    }

    /// `self·(1 - t) + other·t`.
    @inlinable
    public func lerp(to other: Self, _ t: Scalar) -> Self { Scalar.mix(self, other, t) }

    /// `self` moved toward `other` by at most `distance`.
    @inlinable
    public func lerp(to other: Self, maxDistance distance: Scalar) -> Self {
        self + (other - self).clamped(toLength: distance)
    }

    /// This vector, shortened to `maxLength` when it is longer.
    @inlinable
    public func clamped(toLength maxLength: Scalar) -> Self {
        dot(self) > maxLength * maxLength ? normalized * maxLength : self
    }

    /// Turned toward `other` by `t` of the angle between them, the length
    /// going from this one's to the other's.
    @inlinable
    public func slerp(to other: Self, _ t: Scalar) -> Self {
        let cosine = normalized.dot(other.normalized)
        let omega = Scalar.acos(cosine.clamped(-1, 1))
        if omega < 1e-3 {
            // Nearly the same direction: a lerp, without the precision loss.
            return lerp(to: other, t)
        }
        let denominator = 1 / Scalar.sin(omega)
        return self * (Scalar.sin((1 - t) * omega) * denominator) + other * (Scalar.sin(t * omega) * denominator)
    }

    /// Turned toward `other` by at most `maxAngle` radians.
    @inlinable
    public func slerp(to other: Self, maxAngle: Scalar) -> Self {
        let cosine = normalized.dot(other.normalized)
        let omega = Scalar.acos(cosine.clamped(-1, 1))
        return slerp(to: other, Swift.min(maxAngle, omega) / omega)
    }
}

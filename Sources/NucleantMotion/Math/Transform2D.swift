//
//  Transform2D.swift
//  NucleantMotion
//

/// A 2D affine transform, column major: `x` is (a, b), `y` is (c, d), `t` is
/// (tx, ty), the same six numbers a `CGAffineTransform` or an `SkMatrix`
/// (scaleX = a, skewY = b, skewX = c, scaleY = d) has. A point maps to
/// `x·p.x + y·p.y + t`.
public struct Transform2D<Value: MotionFloat>: Hashable, Sendable {
    /// Where the x axis goes: (a, b).
    public var x: SIMD2<Value>
    /// Where the y axis goes: (c, d).
    public var y: SIMD2<Value>
    /// The translation: (tx, ty).
    public var t: SIMD2<Value>

    @inlinable
    public init(x: SIMD2<Value>, y: SIMD2<Value>, t: SIMD2<Value>) {
        self.x = x
        self.y = y
        self.t = t
    }

    @inlinable
    public init(a: Value, b: Value, c: Value, d: Value, tx: Value, ty: Value) {
        self.init(x: SIMD2(a, b), y: SIMD2(c, d), t: SIMD2(tx, ty))
    }

    /// From its two rows: `[a, c, tx]` and `[b, d, ty]`.
    @inlinable
    public init(rows a: Value, _ c: Value, _ tx: Value, _ b: Value, _ d: Value, _ ty: Value) {
        self.init(a: a, b: b, c: c, d: d, tx: tx, ty: ty)
    }

    @inlinable public var a: Value { x.x }
    @inlinable public var b: Value { x.y }
    @inlinable public var c: Value { y.x }
    @inlinable public var d: Value { y.y }
    @inlinable public var tx: Value { t.x }
    @inlinable public var ty: Value { t.y }

    @inlinable
    public static var identity: Transform2D { Transform2D(a: 1, b: 0, c: 0, d: 1, tx: 0, ty: 0) }

    @inlinable
    public static func translation(_ offset: SIMD2<Value>) -> Transform2D {
        Transform2D(rows: 1, 0, offset.x, 0, 1, offset.y)
    }

    @inlinable
    public static func scale(x: Value, y: Value) -> Transform2D {
        Transform2D(rows: x, 0, 0, 0, y, 0)
    }

    @inlinable
    public static func rotation(_ radians: Value) -> Transform2D {
        let rotation = SIMD2<Value>(angle: radians)
        return Transform2D(rows: rotation.x, -rotation.y, 0, rotation.y, rotation.x, 0)
    }

    /// A rotation by `radians`, then a move by `translation`.
    @inlinable
    public static func rigid(translation: SIMD2<Value>, angle radians: Value) -> Transform2D {
        let rotation = SIMD2<Value>(angle: radians)
        return Transform2D(rows: rotation.x, -rotation.y, translation.x, rotation.y, rotation.x, translation.y)
    }

    /// The transform that undoes this one.
    @inlinable
    public var inverted: Transform2D {
        let inverseDeterminant = 1 / (a * d - c * b)
        return Transform2D(
            rows: d * inverseDeterminant, -c * inverseDeterminant, (c * ty - tx * d) * inverseDeterminant,
            -b * inverseDeterminant, a * inverseDeterminant, (tx * b - a * ty) * inverseDeterminant
        )
    }

    /// `inverted`, for a transform that only rotates and moves.
    @inlinable
    public var rigidInverted: Transform2D {
        Transform2D(rows: d, -c, c * ty - tx * d, -b, a, tx * b - a * ty)
    }

    /// `lhs` after `rhs`: a point goes through `rhs` first.
    @inlinable
    public static func * (lhs: Transform2D, rhs: Transform2D) -> Transform2D {
        Transform2D(
            rows: lhs.a * rhs.a + lhs.c * rhs.b, lhs.a * rhs.c + lhs.c * rhs.d, lhs.a * rhs.tx + lhs.c * rhs.ty + lhs.tx,
            lhs.b * rhs.a + lhs.d * rhs.b, lhs.b * rhs.c + lhs.d * rhs.d, lhs.b * rhs.tx + lhs.d * rhs.ty + lhs.ty
        )
    }

    /// `point` through the whole transform.
    @inlinable
    public func transformPoint(_ point: SIMD2<Value>) -> SIMD2<Value> {
        x * point.x + y * point.y + t
    }

    /// `vector` through the transform without its translation.
    @inlinable
    public func transformVector(_ vector: SIMD2<Value>) -> SIMD2<Value> {
        x * vector.x + y * vector.y
    }

    /// The box around `box` once transformed.
    @inlinable
    public func transformBoundingBox(_ box: BoundingBox<Value>) -> BoundingBox<Value> {
        let half = box.size * 0.5
        let ea = a * half.x, eb = c * half.y, ed = b * half.x, ee = d * half.y
        let halfWidth = Swift.max(Swift.abs(ea + eb), Swift.abs(ea - eb))
        let halfHeight = Swift.max(Swift.abs(ed + ee), Swift.abs(ed - ee))
        return BoundingBox(center: transformPoint(box.center), halfWidth: halfWidth, halfHeight: halfHeight)
    }

    /// `inner` done in the space `outer` maps into: `outer⁻¹ · inner · outer`.
    @inlinable
    public static func wrap(_ outer: Transform2D, _ inner: Transform2D) -> Transform2D {
        outer.inverted * (inner * outer)
    }

    /// `outer · inner · outer⁻¹`.
    @inlinable
    public static func wrapInverse(_ outer: Transform2D, _ inner: Transform2D) -> Transform2D {
        outer * (inner * outer.inverted)
    }

    /// The box mapped onto -1…1 on both axes.
    @inlinable
    public static func ortho(_ box: BoundingBox<Value>) -> Transform2D {
        let size = box.size
        return Transform2D(
            rows: 2 / size.x, 0, -(box.right + box.left) / size.x,
            0, 2 / size.y, -(box.top + box.bottom) / size.y
        )
    }

    /// The unit x axis mapped onto the segment `from`→`to`, rotating and
    /// scaling both axes alike.
    @inlinable
    public static func boneScale(from v0: SIMD2<Value>, to v1: SIMD2<Value>) -> Transform2D {
        let delta = v1 - v0
        return Transform2D(rows: delta.x, -delta.y, v0.x, delta.y, delta.x, v0.y)
    }

    /// A scale by `scale` along the unit `axis` through `pivot`, nothing
    /// across it.
    @inlinable
    public static func axialScale(axis: SIMD2<Value>, pivot: SIMD2<Value>, scale: Value) -> Transform2D {
        let ea = axis.x * axis.y * (scale - 1)
        let eb = axis.dot(pivot) * (1 - scale)
        return Transform2D(
            rows: scale * axis.x * axis.x + axis.y * axis.y, ea, axis.x * eb,
            ea, axis.x * axis.x + scale * axis.y * axis.y, axis.y * eb
        )
    }
}

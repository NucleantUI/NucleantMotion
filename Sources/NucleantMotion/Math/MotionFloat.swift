//
//  MotionFloat.swift
//  NucleantMotion
//

import Foundation
import NucleantSIMD

/// The number a simulation runs in: `Float` or `Double`.
///
/// Every type in NucleantMotion is generic over it, as `Value`: a
/// `Space<Double>` hands out positions that are NucleantUI's `Point`s
/// (`SIMD2<Double>`), a `Space<Float>` ones a Skia canvas takes as they are.
///
/// The requirements are the vector and scalar math the engine is written
/// with. Nothing conforms by writing them out: the extensions below fill them
/// in for `Float` and for `Double` — the vector ones with NucleantSIMD (Apple's
/// simd on Apple platforms, its Swift version elsewhere), the scalar ones
/// with the C math library — so a build specialized for either runs on that
/// type's own instructions.
public protocol MotionFloat: BinaryFloatingPoint, SIMDScalar, Codable, Sendable where SIMD2Storage: Sendable {
    /// NucleantSIMD's 2x2 matrix of this type: `simd_float2x2`,
    /// `simd_double2x2`. What a joint's effective mass is kept as.
    associatedtype Matrix2x2: Sendable

    /// `a · b`.
    static func dot(_ a: SIMD2<Self>, _ b: SIMD2<Self>) -> Self
    /// `a × b`: the z of the 3D cross product, `a.x·b.y - a.y·b.x`.
    static func cross(_ a: SIMD2<Self>, _ b: SIMD2<Self>) -> Self
    /// `|v|`.
    static func length(_ v: SIMD2<Self>) -> Self
    /// `|v|²`.
    static func lengthSquared(_ v: SIMD2<Self>) -> Self
    /// `|a - b|`.
    static func distance(_ a: SIMD2<Self>, _ b: SIMD2<Self>) -> Self
    /// `|a - b|²`.
    static func distanceSquared(_ a: SIMD2<Self>, _ b: SIMD2<Self>) -> Self
    /// `a + (b - a)·t`, both lanes.
    static func mix(_ a: SIMD2<Self>, _ b: SIMD2<Self>, _ t: Self) -> SIMD2<Self>
    /// The smaller of each lane.
    static func lanewiseMin(_ a: SIMD2<Self>, _ b: SIMD2<Self>) -> SIMD2<Self>
    /// The larger of each lane.
    static func lanewiseMax(_ a: SIMD2<Self>, _ b: SIMD2<Self>) -> SIMD2<Self>
    /// Each lane of `v` held between the same lane of `low` and `high`.
    static func clamp(_ v: SIMD2<Self>, _ low: SIMD2<Self>, _ high: SIMD2<Self>) -> SIMD2<Self>

    /// The matrix with columns `c0` and `c1`.
    static func matrix(_ c0: SIMD2<Self>, _ c1: SIMD2<Self>) -> Matrix2x2
    /// `m · v`.
    static func multiply(_ m: Matrix2x2, _ v: SIMD2<Self>) -> SIMD2<Self>
    /// `m⁻¹`.
    static func inverse(_ m: Matrix2x2) -> Matrix2x2

    static func sin(_ x: Self) -> Self
    static func cos(_ x: Self) -> Self
    static func acos(_ x: Self) -> Self
    static func atan2(_ y: Self, _ x: Self) -> Self
    static func exp(_ x: Self) -> Self
    static func pow(_ x: Self, _ y: Self) -> Self
}

extension MotionFloat where Self == Float {
    @inlinable public static func dot(_ a: SIMD2<Float>, _ b: SIMD2<Float>) -> Float { simd_dot(a, b) }
    @inlinable public static func cross(_ a: SIMD2<Float>, _ b: SIMD2<Float>) -> Float { simd_orient(a, b) }
    @inlinable public static func length(_ v: SIMD2<Float>) -> Float { simd_length(v) }
    @inlinable public static func lengthSquared(_ v: SIMD2<Float>) -> Float { simd_length_squared(v) }
    @inlinable public static func distance(_ a: SIMD2<Float>, _ b: SIMD2<Float>) -> Float { simd_distance(a, b) }
    @inlinable public static func distanceSquared(_ a: SIMD2<Float>, _ b: SIMD2<Float>) -> Float { simd_distance_squared(a, b) }
    @inlinable public static func mix(_ a: SIMD2<Float>, _ b: SIMD2<Float>, _ t: Float) -> SIMD2<Float> {
        simd_mix(a, b, SIMD2(repeating: t))
    }
    @inlinable public static func lanewiseMin(_ a: SIMD2<Float>, _ b: SIMD2<Float>) -> SIMD2<Float> { simd_min(a, b) }
    @inlinable public static func lanewiseMax(_ a: SIMD2<Float>, _ b: SIMD2<Float>) -> SIMD2<Float> { simd_max(a, b) }
    @inlinable public static func clamp(_ v: SIMD2<Float>, _ low: SIMD2<Float>, _ high: SIMD2<Float>) -> SIMD2<Float> {
        simd_clamp(v, low, high)
    }
    @inlinable public static func matrix(_ c0: SIMD2<Float>, _ c1: SIMD2<Float>) -> simd_float2x2 { simd_matrix(c0, c1) }
    @inlinable public static func multiply(_ m: simd_float2x2, _ v: SIMD2<Float>) -> SIMD2<Float> { simd_mul(m, v) }
    @inlinable public static func inverse(_ m: simd_float2x2) -> simd_float2x2 { simd_inverse(m) }

    @inlinable public static func sin(_ x: Float) -> Float { sinf(x) }
    @inlinable public static func cos(_ x: Float) -> Float { cosf(x) }
    @inlinable public static func acos(_ x: Float) -> Float { acosf(x) }
    @inlinable public static func atan2(_ y: Float, _ x: Float) -> Float { atan2f(y, x) }
    @inlinable public static func exp(_ x: Float) -> Float { expf(x) }
    @inlinable public static func pow(_ x: Float, _ y: Float) -> Float { powf(x, y) }
}

extension MotionFloat where Self == Double {
    @inlinable public static func dot(_ a: SIMD2<Double>, _ b: SIMD2<Double>) -> Double { simd_dot(a, b) }
    @inlinable public static func cross(_ a: SIMD2<Double>, _ b: SIMD2<Double>) -> Double { simd_orient(a, b) }
    @inlinable public static func length(_ v: SIMD2<Double>) -> Double { simd_length(v) }
    @inlinable public static func lengthSquared(_ v: SIMD2<Double>) -> Double { simd_length_squared(v) }
    @inlinable public static func distance(_ a: SIMD2<Double>, _ b: SIMD2<Double>) -> Double { simd_distance(a, b) }
    @inlinable public static func distanceSquared(_ a: SIMD2<Double>, _ b: SIMD2<Double>) -> Double { simd_distance_squared(a, b) }
    @inlinable public static func mix(_ a: SIMD2<Double>, _ b: SIMD2<Double>, _ t: Double) -> SIMD2<Double> {
        simd_mix(a, b, SIMD2(repeating: t))
    }
    @inlinable public static func lanewiseMin(_ a: SIMD2<Double>, _ b: SIMD2<Double>) -> SIMD2<Double> { simd_min(a, b) }
    @inlinable public static func lanewiseMax(_ a: SIMD2<Double>, _ b: SIMD2<Double>) -> SIMD2<Double> { simd_max(a, b) }
    @inlinable public static func clamp(_ v: SIMD2<Double>, _ low: SIMD2<Double>, _ high: SIMD2<Double>) -> SIMD2<Double> {
        simd_clamp(v, low, high)
    }
    @inlinable public static func matrix(_ c0: SIMD2<Double>, _ c1: SIMD2<Double>) -> simd_double2x2 { simd_matrix(c0, c1) }
    @inlinable public static func multiply(_ m: simd_double2x2, _ v: SIMD2<Double>) -> SIMD2<Double> { simd_mul(m, v) }
    @inlinable public static func inverse(_ m: simd_double2x2) -> simd_double2x2 { simd_inverse(m) }

    @inlinable public static func sin(_ x: Double) -> Double { Foundation.sin(x) }
    @inlinable public static func cos(_ x: Double) -> Double { Foundation.cos(x) }
    @inlinable public static func acos(_ x: Double) -> Double { Foundation.acos(x) }
    @inlinable public static func atan2(_ y: Double, _ x: Double) -> Double { Foundation.atan2(y, x) }
    @inlinable public static func exp(_ x: Double) -> Double { Foundation.exp(x) }
    @inlinable public static func pow(_ x: Double, _ y: Double) -> Double { Foundation.pow(x, y) }
}

extension Float: MotionFloat {
    public typealias Matrix2x2 = simd_float2x2
}

extension Double: MotionFloat {
    public typealias Matrix2x2 = simd_double2x2
}

extension MotionFloat {
    /// `self` held between `low` and `high`.
    @inlinable
    func clamped(_ low: Self, _ high: Self) -> Self {
        Swift.min(Swift.max(self, low), high)
    }

    /// `self` held between 0 and 1.
    @inlinable
    var clamped01: Self {
        Swift.max(0, Swift.min(self, 1))
    }

    /// `self` moved toward `target` by at most `step`.
    @inlinable
    public func lerp(to target: Self, maxStep step: Self) -> Self {
        self + (target - self).clamped(-step, step)
    }

    /// `self·(1 - t) + other·t`.
    @inlinable
    public func lerp(to other: Self, _ t: Self) -> Self {
        self * (1 - t) + other * t
    }
}

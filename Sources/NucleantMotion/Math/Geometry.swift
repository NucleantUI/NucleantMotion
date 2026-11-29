//
//  Geometry.swift
//  NucleantMotion
//
//  Mass, moment of inertia, area and centroid of the shapes bodies are made
//  of, and the convex hull a polygon shape is built from. A moment is for
//  rotation about the body's center of gravity: pass a shape's `offset` from
//  it.
//

/// The moment of inertia of a hollow circle — a ring from `innerRadius` to
/// `outerRadius` (0 for a solid disc) — of `mass`, `offset` from the center
/// of gravity.
@inlinable
public func momentForCircle<Value: MotionFloat>(
    mass: Value, innerRadius: Value, outerRadius: Value, offset: SIMD2<Value> = .zero
) -> Value {
    mass * (0.5 * (innerRadius * innerRadius + outerRadius * outerRadius) + offset.lengthSquared)
}

/// The area of a ring from `innerRadius` to `outerRadius`.
@inlinable
public func areaForCircle<Value: MotionFloat>(innerRadius: Value, outerRadius: Value) -> Value {
    Value.pi * Swift.abs(innerRadius * innerRadius - outerRadius * outerRadius)
}

/// The moment of inertia of a line segment `radius` thick, with its ends at
/// `a` and `b` relative to the center of gravity. A thick segment is taken
/// as a box, which is close.
@inlinable
public func momentForSegment<Value: MotionFloat>(
    mass: Value, from a: SIMD2<Value>, to b: SIMD2<Value>, radius: Value
) -> Value {
    let offset = a.lerp(to: b, 0.5)
    let length = b.distance(to: a) + 2 * radius
    return mass * ((length * length + 4 * radius * radius) / 12 + offset.lengthSquared)
}

/// The area of a segment `radius` thick: its rectangle and its two round
/// caps.
@inlinable
public func areaForSegment<Value: MotionFloat>(from a: SIMD2<Value>, to b: SIMD2<Value>, radius: Value) -> Value {
    radius * (Value.pi * radius + 2 * a.distance(to: b))
}

/// The moment of inertia of a solid convex polygon, its vertices wound
/// counterclockwise in a y-up space, moved by `offset`. `radius` is not taken into account.
@inlinable
public func momentForPoly<Value: MotionFloat>(
    mass: Value, vertices: [SIMD2<Value>], offset: SIMD2<Value> = .zero, radius: Value = 0
) -> Value {
    if vertices.count == 2 {
        return momentForSegment(mass: mass, from: vertices[0], to: vertices[1], radius: 0)
    }
    var sum1: Value = 0
    var sum2: Value = 0
    let count = vertices.count
    for i in 0..<count {
        let v1 = vertices[i] + offset
        let v2 = vertices[(i + 1) % count] + offset
        let a = v2.cross(v1)
        let b = v1.dot(v1) + v1.dot(v2) + v2.dot(v2)
        sum1 += a * b
        sum2 += a
    }
    return (mass * sum1) / (6 * sum2)
}

/// The area of a convex polygon, wound counterclockwise in a y-up space, with its edges grown by
/// `radius`.
@inlinable
public func areaForPoly<Value: MotionFloat>(vertices: [SIMD2<Value>], radius: Value = 0) -> Value {
    var area: Value = 0
    var perimeter: Value = 0
    let count = vertices.count
    for i in 0..<count {
        let v1 = vertices[i]
        let v2 = vertices[(i + 1) % count]
        area += v1.cross(v2)
        perimeter += v1.distance(to: v2)
    }
    return radius * (Value.pi * Swift.abs(radius) + perimeter) + area / 2
}

/// The centroid of a polygon.
@inlinable
public func centroidForPoly<Value: MotionFloat>(vertices: [SIMD2<Value>]) -> SIMD2<Value> {
    var sum: Value = 0
    var vectorSum = SIMD2<Value>.zero
    let count = vertices.count
    for i in 0..<count {
        let v1 = vertices[i]
        let v2 = vertices[(i + 1) % count]
        let cross = v1.cross(v2)
        sum += cross
        vectorSum += (v1 + v2) * cross
    }
    return vectorSum * (1 / (3 * sum))
}

/// The moment of inertia of a solid box centered on the center of gravity.
@inlinable
public func momentForBox<Value: MotionFloat>(mass: Value, width: Value, height: Value) -> Value {
    mass * (width * width + height * height) / 12
}

/// The moment of inertia of a solid box, wherever it is.
@inlinable
public func momentForBox<Value: MotionFloat>(mass: Value, box: BoundingBox<Value>) -> Value {
    let size = box.size
    return momentForBox(mass: mass, width: size.x, height: size.y) + mass * box.center.lengthSquared
}

/// The point on the segment `a`→`b` closest to `point`.
@inlinable
public func closestPointOnSegment<Value: MotionFloat>(
    _ point: SIMD2<Value>, _ a: SIMD2<Value>, _ b: SIMD2<Value>
) -> SIMD2<Value> {
    let delta = a - b
    let t = (delta.dot(point - b) / delta.lengthSquared).clamped01
    return b + delta * t
}

// MARK: - Convex hull

/// The convex hull of `points`, wound counterclockwise in a y-up space
/// (clockwise in a y-down one), as a `PolyShape` wants it. Points closer than
/// `tolerance` to an edge are dropped from it.
@inlinable
public func convexHull<Value: MotionFloat>(of points: [SIMD2<Value>], tolerance: Value = 0) -> [SIMD2<Value>] {
    convexHullAndFirst(of: points, tolerance: tolerance).vertices
}

/// The hull and the index in `points` of its first vertex.
@inlinable
func convexHullAndFirst<Value: MotionFloat>(
    of points: [SIMD2<Value>], tolerance: Value
) -> (vertices: [SIMD2<Value>], first: Int) {
    guard !points.isEmpty else { return ([], 0) }
    var result = points
    let count = result.count
    let (start, end) = loopIndexes(points)
    if start == end {
        // Every point is the same.
        return ([points[0]], 0)
    }
    result.swapAt(0, start)
    result.swapAt(1, end == 0 ? start : end)
    let a = result[0]
    let b = result[1]
    let hullCount = result.withUnsafeMutableBufferPointer { buffer -> Int in
        let base = buffer.baseAddress!
        return quickHullReduce(tolerance, base + 2, count - 2, a, b, a, base + 1) + 1
    }
    return (Array(result.prefix(hullCount)), start)
}

/// The indexes of the leftmost (then lowest) and rightmost (then highest)
/// of `points`.
@inlinable
func loopIndexes<Value: MotionFloat>(_ points: [SIMD2<Value>]) -> (start: Int, end: Int) {
    var start = 0
    var end = 0
    var low = points[0]
    var high = low
    for i in points.indices.dropFirst() {
        let v = points[i]
        if v.x < low.x || (v.x == low.x && v.y < low.y) {
            low = v
            start = i
        } else if v.x > high.x || (v.x == high.x && v.y > high.y) {
            high = v
            end = i
        }
    }
    return (start, end)
}

/// Moves the points of `vertices` that lie beyond `a`→`b` (by more than the
/// tolerance) to its front, the farthest first, and returns how many did.
@inlinable
func quickHullPartition<Value: MotionFloat>(
    _ vertices: UnsafeMutablePointer<SIMD2<Value>>, _ count: Int,
    _ a: SIMD2<Value>, _ b: SIMD2<Value>, _ tolerance: Value
) -> Int {
    if count == 0 { return 0 }
    var maximum: Value = 0
    var pivot = 0
    let delta = b - a
    let valueTolerance = tolerance * delta.length
    var head = 0
    var tail = count - 1
    while head <= tail {
        let value = (vertices[head] - a).cross(delta)
        if value > valueTolerance {
            if value > maximum {
                maximum = value
                pivot = head
            }
            head += 1
        } else {
            let held = vertices[head]
            vertices[head] = vertices[tail]
            vertices[tail] = held
            tail -= 1
        }
    }
    // The pivot goes to the front.
    if pivot != 0 {
        let held = vertices[0]
        vertices[0] = vertices[pivot]
        vertices[pivot] = held
    }
    return head
}

/// QuickHull, in place: reduces the `count` points at `vertices` between
/// `a` and `b` around `pivot` into `result`, using `vertices` as scratch.
@inlinable
func quickHullReduce<Value: MotionFloat>(
    _ tolerance: Value, _ vertices: UnsafeMutablePointer<SIMD2<Value>>, _ count: Int,
    _ a: SIMD2<Value>, _ pivot: SIMD2<Value>, _ b: SIMD2<Value>,
    _ result: UnsafeMutablePointer<SIMD2<Value>>
) -> Int {
    if count < 0 {
        return 0
    } else if count == 0 {
        result[0] = pivot
        return 1
    }
    let leftCount = quickHullPartition(vertices, count, a, pivot, tolerance)
    var index = quickHullReduce(tolerance, vertices + 1, leftCount - 1, a, vertices[0], pivot, result)
    result[index] = pivot
    index += 1
    let rightCount = quickHullPartition(vertices + leftCount, count - leftCount, pivot, b, tolerance)
    return index + quickHullReduce(
        tolerance, vertices + leftCount + 1, rightCount - 1, pivot, vertices[leftCount], b, result + index
    )
}

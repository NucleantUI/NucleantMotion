//
//  Collision.swift
//  NucleantMotion
//
//  The narrow phase: whether two shapes touch, and where.
//
//  Circles against circles and segments are solved directly. Everything
//  else goes through GJK on the two shapes' Minkowski difference for their
//  closest points — EPA when they overlap — and then clips the two edges
//  facing each other for up to two contact points. Each shape kind gives
//  GJK its support points through `SupportShape`, and the pair functions are
//  generic over both kinds, so every pair compiles to its own code.
//

/// A point of a shape that lies furthest along a direction, and its index
/// (a vertex number), kept to start the next step's search from.
@usableFromInline
struct SupportPoint<Value: MotionFloat> {
    @usableFromInline var p: SIMD2<Value>
    @usableFromInline var index: UInt32

    @inlinable
    init(_ p: SIMD2<Value>, _ index: UInt32) {
        self.p = p
        self.index = index
    }
}

/// A point on the Minkowski difference of two shapes: `b - a` of two
/// support points, which are kept, with their two indexes as one id.
@usableFromInline
struct MinkowskiPoint<Value: MotionFloat> {
    @usableFromInline var a: SIMD2<Value>
    @usableFromInline var b: SIMD2<Value>
    @usableFromInline var ab: SIMD2<Value>
    @usableFromInline var id: UInt32

    @inlinable
    init(_ a: SupportPoint<Value>, _ b: SupportPoint<Value>) {
        self.a = a.p
        self.b = b.p
        self.ab = b.p - a.p
        self.id = (a.index & 0xFF) << 8 | (b.index & 0xFF)
    }
}

/// A shape kind GJK can search: its support point along a direction, and
/// its point at an index from an earlier search.
@usableFromInline
protocol SupportShape: AnyObject {
    associatedtype Value: MotionFloat
    func supportPoint(_ n: SIMD2<Value>) -> SupportPoint<Value>
    func shapePoint(_ index: Int) -> SupportPoint<Value>
    var bb: BoundingBox<Value> { get }
}

extension CircleShape: SupportShape {
    @inlinable
    func supportPoint(_ n: SIMD2<Value>) -> SupportPoint<Value> { SupportPoint(tc, 0) }

    @inlinable
    func shapePoint(_ index: Int) -> SupportPoint<Value> { SupportPoint(tc, 0) }
}

extension SegmentShape: SupportShape {
    @inlinable
    func supportPoint(_ n: SIMD2<Value>) -> SupportPoint<Value> {
        ta.dot(n) > tb.dot(n) ? SupportPoint(ta, 0) : SupportPoint(tb, 1)
    }

    @inlinable
    func shapePoint(_ index: Int) -> SupportPoint<Value> {
        index == 0 ? SupportPoint(ta, 0) : SupportPoint(tb, UInt32(index))
    }
}

extension PolyShape: SupportShape {
    /// The vertex furthest along `n`.
    @inlinable
    func supportPointIndex(_ n: SIMD2<Value>) -> Int {
        planes.withUnsafeBufferPointer { planes in
            var maximum = -Value.infinity
            var index = 0
            for i in 0..<planes.count {
                let d = planes[i].v0.dot(n)
                if d > maximum {
                    maximum = d
                    index = i
                }
            }
            return index
        }
    }

    @inlinable
    func supportPoint(_ n: SIMD2<Value>) -> SupportPoint<Value> {
        let i = supportPointIndex(n)
        return SupportPoint(planes[i].v0, UInt32(i))
    }

    @inlinable
    func shapePoint(_ index: Int) -> SupportPoint<Value> {
        // The vertex count may have changed since.
        let i = index < planes.count ? index : 0
        return SupportPoint(planes[i].v0, UInt32(i))
    }
}

/// The two shapes GJK searches the Minkowski difference of.
@usableFromInline
struct SupportContext<A: SupportShape, B: SupportShape> where A.Value == B.Value {
    @usableFromInline unowned(unsafe) let shape1: A
    @usableFromInline unowned(unsafe) let shape2: B

    @inlinable
    init(_ shape1: A, _ shape2: B) {
        self.shape1 = shape1
        self.shape2 = shape2
    }

    /// The point of the Minkowski difference furthest along `n`.
    @inlinable
    func support(_ n: SIMD2<A.Value>) -> MinkowskiPoint<A.Value> {
        MinkowskiPoint(shape1.supportPoint(-n), shape2.supportPoint(n))
    }
}

/// One end of an edge, with the hash of its feature.
@usableFromInline
struct EdgePoint<Value: MotionFloat> {
    @usableFromInline var p: SIMD2<Value>
    @usableFromInline var hash: UInt

    @inlinable
    init(_ p: SIMD2<Value>, _ hash: UInt) {
        self.p = p
        self.hash = hash
    }
}

/// The edge of a polygon or segment that faces the other shape.
@usableFromInline
struct Edge<Value: MotionFloat> {
    @usableFromInline var a: EdgePoint<Value>
    @usableFromInline var b: EdgePoint<Value>
    @usableFromInline var r: Value
    @usableFromInline var n: SIMD2<Value>

    @inlinable
    init(_ a: EdgePoint<Value>, _ b: EdgePoint<Value>, _ r: Value, _ n: SIMD2<Value>) {
        self.a = a
        self.b = b
        self.r = r
        self.n = n
    }
}

/// The closest points on the surfaces of two shapes.
@usableFromInline
struct ClosestPoints<Value: MotionFloat> {
    /// The points, world coordinates.
    @usableFromInline var a: SIMD2<Value>
    @usableFromInline var b: SIMD2<Value>
    /// The axis that separates them the least.
    @usableFromInline var n: SIMD2<Value>
    /// How far apart they are along it: negative when overlapping.
    @usableFromInline var d: Value
    /// The two Minkowski points' ids.
    @usableFromInline var id: UInt32

    @inlinable
    init(a: SIMD2<Value>, b: SIMD2<Value>, n: SIMD2<Value>, d: Value, id: UInt32) {
        self.a = a
        self.b = b
        self.n = n
        self.d = d
        self.id = id
    }
}

@usableFromInline let maxGJKIterations = 30
@usableFromInline let maxEPAIterations = 30

// MARK: - Edges

@inlinable
func supportEdge<Value: MotionFloat>(for poly: PolyShape<Value>, _ n: SIMD2<Value>) -> Edge<Value> {
    let count = poly.planes.count
    let i1 = poly.supportPointIndex(n)
    let i0 = (i1 - 1 + count) % count
    let i2 = (i1 + 1) % count
    let planes = poly.planes
    let hashid = UInt(bitPattern: poly.hashid)
    if n.dot(planes[i1].n) > n.dot(planes[i2].n) {
        return Edge(
            EdgePoint(planes[i0].v0, hashPair(hashid, UInt(i0))),
            EdgePoint(planes[i1].v0, hashPair(hashid, UInt(i1))),
            poly.r, planes[i1].n
        )
    }
    return Edge(
        EdgePoint(planes[i1].v0, hashPair(hashid, UInt(i1))),
        EdgePoint(planes[i2].v0, hashPair(hashid, UInt(i2))),
        poly.r, planes[i2].n
    )
}

@inlinable
func supportEdge<Value: MotionFloat>(for segment: SegmentShape<Value>, _ n: SIMD2<Value>) -> Edge<Value> {
    let hashid = UInt(bitPattern: segment.hashid)
    if segment.tn.dot(n) > 0 {
        return Edge(
            EdgePoint(segment.ta, hashPair(hashid, 0)),
            EdgePoint(segment.tb, hashPair(hashid, 1)),
            segment.r, segment.tn
        )
    }
    return Edge(
        EdgePoint(segment.tb, hashPair(hashid, 1)),
        EdgePoint(segment.ta, hashPair(hashid, 0)),
        segment.r, -segment.tn
    )
}

// MARK: - Closest points

/// The `t` of the point closest to the origin on `p(t) = a·(1-t)/2 + b·(1+t)/2`,
/// t in -1…1 so swapped arguments do not lose precision.
@inlinable
func closestT<Value: MotionFloat>(_ a: SIMD2<Value>, _ b: SIMD2<Value>) -> Value {
    let delta = b - a
    return -(delta.dot(a + b) / (delta.lengthSquared + .leastNormalMagnitude)).clamped(-1, 1)
}

/// A lerp with t in -1…1.
@inlinable
func lerpT<Value: MotionFloat>(_ a: SIMD2<Value>, _ b: SIMD2<Value>, _ t: Value) -> SIMD2<Value> {
    let ht = t / 2
    return a * (0.5 - ht) + b * (0.5 + ht)
}

/// The squared distance from the origin to the segment `v0`→`v1`.
@inlinable
func closestDistance<Value: MotionFloat>(_ v0: SIMD2<Value>, _ v1: SIMD2<Value>) -> Value {
    lerpT(v0, v1, closestT(v0, v1)).lengthSquared
}

/// Whether `c` is on the far side of the line `a`→`b`... robustly: the
/// midpoint form, which does not lose precision for long edges.
@inlinable
func checkPointGreater<Value: MotionFloat>(_ a: SIMD2<Value>, _ b: SIMD2<Value>, _ c: SIMD2<Value>) -> Bool {
    (b.y - a.y) * (a.x + b.x - 2 * c.x) > (b.x - a.x) * (a.y + b.y - 2 * c.y)
}

/// Whether `p` is no further along `n` than the edge `v0`→`v1`.
@inlinable
func checkAxis<Value: MotionFloat>(_ v0: SIMD2<Value>, _ v1: SIMD2<Value>, _ p: SIMD2<Value>, _ n: SIMD2<Value>) -> Bool {
    p.dot(n) <= Swift.max(v0.dot(n), v1.dot(n))
}

/// The closest points of two shapes from the edge `v0`→`v1` of their
/// Minkowski difference that is closest to the origin.
@inlinable
func closestPoints<Value: MotionFloat>(_ v0: MinkowskiPoint<Value>, _ v1: MinkowskiPoint<Value>) -> ClosestPoints<Value> {
    // The point of the difference closest to the origin…
    let t = closestT(v0.ab, v1.ab)
    let p = lerpT(v0.ab, v1.ab, t)

    // …and the surface points it came from, at the same t.
    let pa = lerpT(v0.a, v1.a, t)
    let pb = lerpT(v0.b, v1.b, t)
    let id = (v0.id & 0xFFFF) << 16 | (v1.id & 0xFFFF)

    // The edge's normal is the accurate axis when the surfaces are close.
    let delta = v1.ab - v0.ab
    let n = delta.rperp.normalized
    let d = n.dot(p)

    if d <= 0 || (-1 < t && t < 1) {
        // Overlapping, or a vertex against an edge.
        return ClosestPoints(a: pa, b: pb, n: n, d: d, id: id)
    }
    // A vertex against a vertex: the axis is not an edge of the difference.
    let d2 = p.length
    let n2 = p * (1 / (d2 + .leastNormalMagnitude))
    return ClosestPoints(a: pa, b: pb, n: n2, d: d2, id: id)
}

// MARK: - EPA

/// The closest points of two overlapping shapes, by growing the triangle GJK
/// found inside their Minkowski difference until its edge closest to the
/// origin lies on the difference's surface.
///
/// The expensive step: shapes with a radius rarely need it, as their inner
/// polygons seldom overlap.
@inlinable
func epa<A: SupportShape, B: SupportShape>(
    _ context: SupportContext<A, B>,
    _ v0: MinkowskiPoint<A.Value>, _ v1: MinkowskiPoint<A.Value>, _ v2: MinkowskiPoint<A.Value>
) -> ClosestPoints<A.Value> {
    typealias Point = MinkowskiPoint<A.Value>
    // Each pass adds at most one point to the hull, and there are at most
    // `maxEPAIterations` passes: two buffers that size, swapped each pass.
    let capacity = maxEPAIterations + 4
    return withUnsafeTemporaryAllocation(of: Point.self, capacity: 2 * capacity) { buffer in
        var hull = buffer.baseAddress!
        var next = hull + capacity
        hull.initialize(to: v0)
        (hull + 1).initialize(to: v1)
        (hull + 2).initialize(to: v2)
        var count = 3
        var iteration = 1

        while true {
            // The edge hull[i]→hull[i + 1] closest to the origin.
            var mini = 0
            var minDistance = A.Value.infinity
            var i = count - 1
            for j in 0..<count {
                let d = closestDistance(hull[i].ab, hull[j].ab)
                if d < minDistance {
                    minDistance = d
                    mini = i
                }
                i = j
            }

            let e0 = hull[mini]
            let e1 = hull[(mini + 1) % count]

            // A point of the difference beyond that edge?
            let p = context.support((e1.ab - e0.ab).perp)

            // Usually it is one of the edge's own: done. Quicker to check by
            // id than by area.
            let duplicate = p.id == e0.id || p.id == e1.id
            guard !duplicate && checkPointGreater(e0.ab, e1.ab, p.ab) && iteration < maxEPAIterations else {
                return closestPoints(e0, e1)
            }

            // The hull again, with p in it.
            next.initialize(to: p)
            var count2 = 1
            for k in 0..<count {
                let index = (mini + 1 + k) % count
                let h0 = next[count2 - 1].ab
                let h1 = hull[index].ab
                let h2 = (k + 1 < count ? hull[(index + 1) % count] : p).ab
                if checkPointGreater(h0, h2, h1) {
                    (next + count2).initialize(to: hull[index])
                    count2 += 1
                }
            }
            swap(&hull, &next)
            count = count2
            iteration += 1
        }
    }
}

// MARK: - GJK

/// The closest points of two shapes, walking an edge of their Minkowski
/// difference toward the origin; EPA once it is inside.
@inlinable
func gjkLoop<A: SupportShape, B: SupportShape>(
    _ context: SupportContext<A, B>, _ start0: MinkowskiPoint<A.Value>, _ start1: MinkowskiPoint<A.Value>
) -> ClosestPoints<A.Value> {
    var v0 = start0
    var v1 = start1
    var iteration = 1
    while true {
        if iteration > maxGJKIterations {
            return closestPoints(v0, v1)
        }
        if checkPointGreater(v1.ab, v0.ab, .zero) {
            // The origin is behind the edge: turn it round.
            swap(&v0, &v1)
            continue
        }
        let t = closestT(v0.ab, v1.ab)
        let n = (-1 < t && t < 1) ? (v1.ab - v0.ab).perp : -lerpT(v0.ab, v1.ab, t)
        let p = context.support(n)

        if checkPointGreater(p.ab, v0.ab, .zero) && checkPointGreater(v1.ab, p.ab, .zero) {
            // The triangle v0, p, v1 holds the origin: they overlap.
            return epa(context, v0, p, v1)
        }
        if checkAxis(v0.ab, v1.ab, p.ab, n) {
            // p is no closer: v0→v1 is the closest edge.
            return closestPoints(v0, v1)
        }
        // p is closer: keep it, and whichever end of the edge is nearer.
        if closestDistance(v0.ab, p.ab) < closestDistance(p.ab, v1.ab) {
            v1 = p
        } else {
            v0 = p
        }
        iteration += 1
    }
}

/// GJK, started from where the last step's ended (`id`) when there is one,
/// and leaving where this one ended in `id`.
@inlinable
func gjk<A: SupportShape, B: SupportShape>(_ context: SupportContext<A, B>, _ id: inout UInt32) -> ClosestPoints<A.Value> {
    let v0: MinkowskiPoint<A.Value>
    let v1: MinkowskiPoint<A.Value>
    if id != 0 {
        v0 = MinkowskiPoint(context.shape1.shapePoint(Int((id >> 24) & 0xFF)), context.shape2.shapePoint(Int((id >> 16) & 0xFF)))
        v1 = MinkowskiPoint(context.shape1.shapePoint(Int((id >> 8) & 0xFF)), context.shape2.shapePoint(Int(id & 0xFF)))
    } else {
        // No last step: the axis between the bounding boxes' centers.
        let axis = (context.shape1.bb.center - context.shape2.bb.center).perp
        v0 = context.support(axis)
        v1 = context.support(-axis)
    }
    let points = gjkLoop(context, v0, v1)
    id = points.id
    return points
}

// MARK: - Contact clipping

/// The contact points of two edges facing each other: each end of one
/// projected onto the other, kept where the two overlap.
@inlinable
func contactPoints<Value: MotionFloat>(
    _ e1: Edge<Value>, _ e2: Edge<Value>, _ points: ClosestPoints<Value>, _ info: inout CollisionInfo<Value>
) {
    let minDistance = e1.r + e2.r
    guard points.d <= minDistance else { return }

    let n = points.n
    info.n = n

    // Distances along the axis across n.
    let dE1a = e1.a.p.cross(n)
    let dE1b = e1.b.p.cross(n)
    let dE2a = e2.a.p.cross(n)
    let dE2b = e2.b.p.cross(n)

    let e1Denominator = 1 / (dE1b - dE1a + .leastNormalMagnitude)
    let e2Denominator = 1 / (dE2b - dE2a + .leastNormalMagnitude)

    do {
        let p1 = n * e1.r + e1.a.p.lerp(to: e1.b.p, ((dE2b - dE1a) * e1Denominator).clamped01)
        let p2 = n * -e2.r + e2.a.p.lerp(to: e2.b.p, ((dE1a - dE2a) * e2Denominator).clamped01)
        if (p2 - p1).dot(n) <= 0 {
            info.pushContact(p1, p2, hash: hashPair(e1.a.hash, e2.b.hash))
        }
    }
    do {
        let p1 = n * e1.r + e1.a.p.lerp(to: e1.b.p, ((dE2a - dE1a) * e1Denominator).clamped01)
        let p2 = n * -e2.r + e2.a.p.lerp(to: e2.b.p, ((dE1b - dE2a) * e2Denominator).clamped01)
        if (p2 - p1).dot(n) <= 0 {
            info.pushContact(p1, p2, hash: hashPair(e1.b.hash, e2.a.hash))
        }
    }
}

// MARK: - Pairs

@inlinable
func circleToCircle<Value: MotionFloat>(_ c1: CircleShape<Value>, _ c2: CircleShape<Value>, _ info: inout CollisionInfo<Value>) {
    let minDistance = c1.r + c2.r
    let delta = c2.tc - c1.tc
    let distanceSquared = delta.lengthSquared
    guard distanceSquared < minDistance * minDistance else { return }
    let distance = distanceSquared.squareRoot()
    let n = distance != 0 ? delta * (1 / distance) : SIMD2(1, 0)
    info.n = n
    info.pushContact(c1.tc + n * c1.r, c2.tc + n * -c2.r, hash: 0)
}

@inlinable
func circleToSegment<Value: MotionFloat>(_ circle: CircleShape<Value>, _ segment: SegmentShape<Value>, _ info: inout CollisionInfo<Value>) {
    let segA = segment.ta
    let segB = segment.tb
    let center = circle.tc

    // The point on the segment closest to the circle.
    let segDelta = segB - segA
    let closestT = (segDelta.dot(center - segA) / segDelta.lengthSquared).clamped01
    let closest = segA + segDelta * closestT

    let minDistance = circle.r + segment.r
    let delta = closest - center
    let distanceSquared = delta.lengthSquared
    guard distanceSquared < minDistance * minDistance else { return }

    let distance = distanceSquared.squareRoot()
    // Shapes right on top of each other: the segment's normal.
    let n = distance != 0 ? delta * (1 / distance) : segment.tn
    info.n = n

    // A hit on an end cap is dropped when a neighbor carries on from it.
    let rotation = segment.body.transform.x
    if (closestT != 0 || n.dot(segment.aTangent.rotated(by: rotation)) >= 0)
        && (closestT != 1 || n.dot(segment.bTangent.rotated(by: rotation)) >= 0) {
        info.pushContact(center + n * circle.r, closest + n * -segment.r, hash: 0)
    }
}

@inlinable
func segmentToSegment<Value: MotionFloat>(_ seg1: SegmentShape<Value>, _ seg2: SegmentShape<Value>, _ info: inout CollisionInfo<Value>) {
    let points = gjk(SupportContext(seg1, seg2), &info.id)
    let n = points.n
    let rotation1 = seg1.body.transform.x
    let rotation2 = seg2.body.transform.x

    // Close enough, and not on an end cap a neighbor carries on from.
    if points.d <= seg1.r + seg2.r
        && (points.a != seg1.ta || n.dot(seg1.aTangent.rotated(by: rotation1)) <= 0)
        && (points.a != seg1.tb || n.dot(seg1.bTangent.rotated(by: rotation1)) <= 0)
        && (points.b != seg2.ta || n.dot(seg2.aTangent.rotated(by: rotation2)) >= 0)
        && (points.b != seg2.tb || n.dot(seg2.bTangent.rotated(by: rotation2)) >= 0) {
        contactPoints(supportEdge(for: seg1, n), supportEdge(for: seg2, -n), points, &info)
    }
}

@inlinable
func polyToPoly<Value: MotionFloat>(_ poly1: PolyShape<Value>, _ poly2: PolyShape<Value>, _ info: inout CollisionInfo<Value>) {
    let points = gjk(SupportContext(poly1, poly2), &info.id)
    if points.d - poly1.r - poly2.r <= 0 {
        contactPoints(supportEdge(for: poly1, points.n), supportEdge(for: poly2, -points.n), points, &info)
    }
}

@inlinable
func segmentToPoly<Value: MotionFloat>(_ segment: SegmentShape<Value>, _ poly: PolyShape<Value>, _ info: inout CollisionInfo<Value>) {
    let points = gjk(SupportContext(segment, poly), &info.id)
    let n = points.n
    let rotation = segment.body.transform.x
    if points.d - segment.r - poly.r <= 0
        && (points.a != segment.ta || n.dot(segment.aTangent.rotated(by: rotation)) <= 0)
        && (points.a != segment.tb || n.dot(segment.bTangent.rotated(by: rotation)) <= 0) {
        contactPoints(supportEdge(for: segment, n), supportEdge(for: poly, -n), points, &info)
    }
}

@inlinable
func circleToPoly<Value: MotionFloat>(_ circle: CircleShape<Value>, _ poly: PolyShape<Value>, _ info: inout CollisionInfo<Value>) {
    let points = gjk(SupportContext(circle, poly), &info.id)
    if points.d <= circle.r + poly.r {
        let n = points.n
        info.n = n
        info.pushContact(points.a + n * circle.r, points.b + n * -poly.r, hash: 0)
    }
}

/// Collides `a` with `b`, their geometry as cached. The contacts' `r1`/`r2`
/// are absolute points, and the info's shapes are in kind order, which may
/// be `b` first.
@inlinable
func collide<Value: MotionFloat>(_ a: CollisionShape<Value>, _ b: CollisionShape<Value>, id: UInt32) -> CollisionInfo<Value> {
    var info = a.kind.rawValue > b.kind.rawValue
        ? CollisionInfo(a: b, b: a, id: id)
        : CollisionInfo(a: a, b: b, id: id)
    let first = info.a
    let second = info.b
    switch (first.kind, second.kind) {
    case (.circle, .circle):
        circleToCircle(unsafeDowncast(first, to: CircleShape<Value>.self), unsafeDowncast(second, to: CircleShape<Value>.self), &info)
    case (.circle, .segment):
        circleToSegment(unsafeDowncast(first, to: CircleShape<Value>.self), unsafeDowncast(second, to: SegmentShape<Value>.self), &info)
    case (.circle, .poly):
        circleToPoly(unsafeDowncast(first, to: CircleShape<Value>.self), unsafeDowncast(second, to: PolyShape<Value>.self), &info)
    case (.segment, .segment):
        segmentToSegment(unsafeDowncast(first, to: SegmentShape<Value>.self), unsafeDowncast(second, to: SegmentShape<Value>.self), &info)
    case (.segment, .poly):
        segmentToPoly(unsafeDowncast(first, to: SegmentShape<Value>.self), unsafeDowncast(second, to: PolyShape<Value>.self), &info)
    case (.poly, .poly):
        polyToPoly(unsafeDowncast(first, to: PolyShape<Value>.self), unsafeDowncast(second, to: PolyShape<Value>.self), &info)
    default:
        preconditionFailure("Internal error: shape kinds are not sorted.")
    }
    return info
}

/// The contacts of two shapes as a `ContactPointSet`, in the order asked.
@inlinable
func shapesCollide<Value: MotionFloat>(_ a: CollisionShape<Value>, _ b: CollisionShape<Value>) -> ContactPointSet<Value> {
    let info = collide(a, b, id: 0)
    // The collision may have taken them the other way round: flip back.
    let swapped = a !== info.a
    var points: [ContactPoint<Value>] = []
    points.reserveCapacity(info.count)
    for i in 0..<info.count {
        let p1 = info.contacts[i].r1
        let p2 = info.contacts[i].r2
        points.append(ContactPoint(
            pointA: swapped ? p2 : p1,
            pointB: swapped ? p1 : p2,
            distance: (p2 - p1).dot(info.n)
        ))
    }
    return ContactPointSet(normal: swapped ? -info.n : info.n, points: points)
}

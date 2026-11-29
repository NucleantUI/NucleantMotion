//
//  SpaceQuery.swift
//  NucleantMotion
//

extension Space {

    @inlinable
    func pointQuery(
        _ point: SIMD2<Value>, maxDistance: Value, filter: ShapeFilter,
        _ body: (PointQueryInfo<Value>) -> Void
    ) {
        let bb = BoundingBox(center: point, radius: Swift.max(maxDistance, 0))
        func visit(_ shape: CollisionShape<Value>) {
            guard !shape.filter.rejects(filter) else { return }
            let info = shape.pointQuery(point)
            if info.shape != nil && info.distance < maxDistance {
                body(info)
            }
        }
        lock()
        dynamicShapes.query(bb, visit)
        staticShapes.query(bb, visit)
        unlock(runPostStep: true)
    }

    @inlinable
    func pointQueryNearest(_ point: SIMD2<Value>, maxDistance: Value, filter: ShapeFilter) -> PointQueryInfo<Value>? {
        var nearest = PointQueryInfo<Value>(shape: nil, point: .zero, distance: maxDistance, gradient: .zero)
        let bb = BoundingBox(center: point, radius: Swift.max(maxDistance, 0))
        func visit(_ shape: CollisionShape<Value>) {
            guard !shape.filter.rejects(filter) && !shape.sensor else { return }
            let info = shape.pointQuery(point)
            if info.distance < nearest.distance {
                nearest = info
            }
        }
        dynamicShapes.query(bb, visit)
        staticShapes.query(bb, visit)
        return nearest.shape == nil ? nil : nearest
    }

    @inlinable
    func segmentQuery(
        from start: SIMD2<Value>, to end: SIMD2<Value>, radius: Value, filter: ShapeFilter,
        _ body: (SegmentQueryInfo<Value>) -> Void
    ) {
        func visit(_ shape: CollisionShape<Value>) -> Value {
            if !shape.filter.rejects(filter), let info = shape.segmentQuery(from: start, to: end, radius: radius) {
                body(info)
            }
            return 1
        }
        lock()
        staticShapes.segmentQuery(start, end, tExit: 1, visit)
        dynamicShapes.segmentQuery(start, end, tExit: 1, visit)
        unlock(runPostStep: true)
    }

    @inlinable
    func segmentQueryFirst(
        from start: SIMD2<Value>, to end: SIMD2<Value>, radius: Value, filter: ShapeFilter
    ) -> SegmentQueryInfo<Value>? {
        var first = SegmentQueryInfo<Value>(shape: nil, point: end, normal: .zero, alpha: 1)
        func visit(_ shape: CollisionShape<Value>) -> Value {
            if !shape.filter.rejects(filter) && !shape.sensor,
               let info = shape.segmentQuery(from: start, to: end, radius: radius),
               info.alpha < first.alpha {
                first = info
            }
            return first.alpha
        }
        staticShapes.segmentQuery(start, end, tExit: 1, visit)
        dynamicShapes.segmentQuery(start, end, tExit: first.alpha, visit)
        return first.shape == nil ? nil : first
    }

    @inlinable
    func boundingBoxQuery(_ bb: BoundingBox<Value>, filter: ShapeFilter, _ body: (CollisionShape<Value>) -> Void) {
        func visit(_ shape: CollisionShape<Value>) {
            if !shape.filter.rejects(filter) && bb.intersects(shape.bb) {
                body(shape)
            }
        }
        lock()
        dynamicShapes.query(bb, visit)
        staticShapes.query(bb, visit)
        unlock(runPostStep: true)
    }

    @inlinable
    func shapeQuery(_ shape: CollisionShape<Value>, _ body: (CollisionShape<Value>, ContactPointSet<Value>) -> Void) -> Bool {
        let bb = shape.update(shape.body.transform)
        var anyCollision = false
        func visit(_ other: CollisionShape<Value>) {
            if shape.filter.rejects(other.filter) || shape === other { return }
            let set = shapesCollide(shape, other)
            if set.count > 0 {
                body(other, set)
                anyCollision = !(shape.sensor || other.sensor)
            }
        }
        lock()
        dynamicShapes.query(bb, visit)
        staticShapes.query(bb, visit)
        unlock(runPostStep: true)
        return anyCollision
    }
}

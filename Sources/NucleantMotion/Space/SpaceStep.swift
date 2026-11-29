//
//  SpaceStep.swift
//  NucleantMotion
//

extension Space {

    // MARK: - Collision

    /// Takes an arbiter out of the pool, for a pair just found touching.
    @inlinable
    func arbiterFromPool(_ a: CollisionShape<Value>, _ b: CollisionShape<Value>) -> Arbiter<Value> {
        if let arbiter = pooledArbiters.popLast() {
            arbiter.reset(a, b, handler: defaultHandler)
            return arbiter
        }
        return Arbiter(a, b, handler: defaultHandler)
    }

    /// Whether two bodies have a constraint between them that says they do
    /// not collide.
    @inlinable
    func rejectsByConstraint(_ a: Body<Value>, _ b: Body<Value>) -> Bool {
        for constraint in a.constraints where !constraint.collideBodies {
            if (constraint.bodyA === a && constraint.bodyB === b) || (constraint.bodyA === b && constraint.bodyB === a) {
                return true
            }
        }
        return false
    }

    /// Whether a pair the broad phase found can be ruled out at once.
    @inlinable
    func rejects(_ a: CollisionShape<Value>, _ b: CollisionShape<Value>) -> Bool {
        // Boxes apart, the same body, filtered out, or a joint between them.
        !a.bb.intersects(b.bb)
            || a.body === b.body
            || a.filter.rejects(b.filter)
            || rejectsByConstraint(a.body, b.body)
    }

    /// The narrow phase for a pair the broad phase found, with its GJK id;
    /// gives back the new id.
    @inlinable
    func collideShapes(_ a: CollisionShape<Value>, _ b: CollisionShape<Value>, id: UInt32) -> UInt32 {
        if rejects(a, b) { return id }

        var info = collide(a, b, id: id)
        // Not touching.
        if info.count == 0 { return info.id }

        // The arbiter the pair had, or a new one: this is where contacts
        // persist from step to step.
        let key = ArbiterKey(info.a.hashid, info.b.hashid)
        let arbiter: Arbiter<Value>
        if let cached = cachedArbiters[key] {
            arbiter = cached
        } else {
            arbiter = arbiterFromPool(info.a, info.b)
            cachedArbiters[key] = arbiter
        }
        arbiter.update(&info, space: self)

        let handler = arbiter.handler

        // Begin, in the first step they touch.
        if arbiter.state == .firstCollision && !handler.begin(arbiter, self) {
            // Ignored until they part.
            arbiter.ignore()
        }

        if arbiter.state != .ignore
            && handler.preSolve(arbiter, self)
            // Ignored by pre-solve itself?
            && arbiter.state != .ignore
            // Sensors are reported, never solved.
            && !(a.sensor || b.sensor)
            // Nor are two infinite masses: kinematic and static bodies.
            && !(a.body.m == .infinity && b.body.m == .infinity) {
            arbiters.append(arbiter)
        } else {
            arbiter.count = 0
            // Arbiters are marked normal after post-solve, which sensors and
            // arbiters rejected by pre-solve never get.
            if arbiter.state != .ignore {
                arbiter.state = .normal
            }
        }

        // Used this step.
        arbiter.stamp = stamp
        return info.id
    }

    /// Whether a cached arbiter is kept: separate runs for one its shapes
    /// stopped touching, and one untouched for long enough goes back to the
    /// pool.
    @inlinable
    func keepsArbiter(_ arbiter: Arbiter<Value>) -> Bool {
        let ticks = stamp &- arbiter.stamp
        let a = arbiter.bodyA
        let b = arbiter.bodyB

        // Kept for sensors and rejected arbiters of sleeping bodies, so no
        // stray separate runs.
        if (a.bodyType == .static || a.sleepingRoot != nil) && (b.bodyType == .static || b.sleepingRoot != nil) {
            return true
        }

        // Touching in the step before, not in this one.
        if ticks >= 1 && arbiter.state != .cached {
            arbiter.state = .cached
            arbiter.handler.separate(arbiter, self)
        }

        if ticks >= collisionPersistence {
            arbiter.count = 0
            pooledArbiters.append(arbiter)
            return false
        }
        return true
    }

    // MARK: - Step

    @inlinable
    func step(_ dt: Value) {
        // No time, no step.
        if dt == 0 { return }

        stamp &+= 1

        let previousDt = currentDt
        currentDt = dt

        // The last step's arbiters, out of the contact graph.
        for arbiter in arbiters {
            arbiter.state = .normal
            // Unless a body is asleep, which keeps its arbiters.
            if arbiter.bodyA.sleepingRoot == nil && arbiter.bodyB.sleepingRoot == nil {
                arbiter.unthread()
            }
        }
        arbiters.removeAll(keepingCapacity: true)

        lock()
        do {
            // Positions.
            for body in dynamicBodies {
                if let update = body.positionUpdate {
                    update(body, dt)
                } else {
                    body.updatePosition(dt: dt)
                }
            }

            // The pairs that touch.
            dynamicShapes.forEach { $0.cacheBB() }
            dynamicShapes.reindexQuery { a, b, id in
                self.collideShapes(a, b, id: id)
            }
        }
        unlock(runPostStep: false)

        // The contact graph again, and the components that fall asleep.
        processComponents(dt)

        lock()
        do {
            // Separate callbacks, and old arbiters back to the pool.
            var dropped: [ArbiterKey] = []
            for (key, arbiter) in cachedArbiters where !keepsArbiter(arbiter) {
                dropped.append(key)
            }
            for key in dropped {
                cachedArbiters.removeValue(forKey: key)
            }

            // Prestep the arbiters and constraints.
            let slop = collisionSlop
            let biasCoefficient = 1 - Value.pow(collisionBias, dt)
            for arbiter in arbiters {
                arbiter.preStep(dt: dt, slop: slop, bias: biasCoefficient)
            }
            for constraint in constraints {
                constraint.preSolve?(constraint, self)
                constraint.preStep(dt: dt)
            }

            // Velocities.
            let damping = Value.pow(self.damping, dt)
            let gravity = self.gravity
            for body in dynamicBodies {
                if let update = body.velocityUpdate {
                    update(body, gravity, damping, dt)
                } else {
                    body.updateVelocity(gravity: gravity, damping: damping, dt: dt)
                }
            }

            // Last step's impulses, scaled to this step, to start from.
            let dtCoefficient = previousDt == 0 ? 0 : dt / previousDt
            for arbiter in arbiters {
                arbiter.applyCachedImpulse(dtCoefficient)
            }
            for constraint in constraints {
                constraint.applyCachedImpulse(dtCoefficient)
            }

            // The solver.
            for _ in 0..<iterations {
                for arbiter in arbiters {
                    arbiter.applyImpulse()
                }
                for constraint in constraints {
                    constraint.applyImpulse(dt: dt)
                }
            }

            // Post-solve callbacks.
            for constraint in constraints {
                constraint.postSolve?(constraint, self)
            }
            for arbiter in arbiters {
                arbiter.handler.postSolve(arbiter, self)
            }
        }
        unlock(runPostStep: true)
    }
}

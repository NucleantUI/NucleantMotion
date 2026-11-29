//
//  SpaceComponent.swift
//  NucleantMotion
//
//  Sleeping. Each step the bodies touching or joined to one another are
//  grouped into components through the contact graph; a component whose
//  bodies have all been still for the space's `sleepTimeThreshold` is put to
//  sleep: taken out of the step, its shapes moved to the static tree, its
//  arbiters kept aside. Anything touching it, or a change to one of its
//  bodies, wakes the whole component.
//

extension Space {

    /// Puts a woken body back into the step: its shapes, arbiters and
    /// constraints with it.
    @inlinable
    func activateBody(_ body: Body<Value>) {
        precondition(body.bodyType == .dynamic, "Internal error: Attempting to activate a non-dynamic body.")

        if locked != 0 {
            // Again once the space is unlocked.
            if !rousedBodies.containsIdentical(body) {
                rousedBodies.append(body)
            }
            return
        }

        assert(body.sleepingRoot == nil && body.sleepingNext == nil, "Internal error: Activating body non-nil node pointers.")
        dynamicBodies.append(body)

        for shape in body.shapes {
            staticShapes.remove(shape.handle)
            dynamicShapes.insert(shape.handle)
        }

        body.eachArbiter { arbiter in
            let bodyA = arbiter.bodyA
            // Arbiters are shared by two bodies woken together: put back
            // once, by body A — or by B when A is static, as static bodies
            // never sleep.
            if body === bodyA || bodyA.bodyType == .static {
                cachedArbiters[ArbiterKey(arbiter.a.hashid, arbiter.b.hashid)] = arbiter
                arbiter.stamp = stamp
                arbiters.append(arbiter)
            }
        }

        for constraint in body.constraints {
            let bodyA = constraint.bodyA
            if body === bodyA || bodyA.bodyType == .static {
                constraints.append(constraint)
            }
        }
    }

    /// Takes a body that falls asleep out of the step.
    @inlinable
    func deactivateBody(_ body: Body<Value>) {
        precondition(body.bodyType == .dynamic, "Internal error: Attempting to deactivate a non-dynamic body.")

        dynamicBodies.removeFirstIdentical(body)

        for shape in body.shapes {
            dynamicShapes.remove(shape.handle)
            staticShapes.insert(shape.handle)
        }

        body.eachArbiter { arbiter in
            let bodyA = arbiter.bodyA
            if body === bodyA || bodyA.bodyType == .static {
                // Out of the cache, so it does not time out; its contacts are
                // its own and stay with it.
                cachedArbiters.removeValue(forKey: ArbiterKey(arbiter.a.hashid, arbiter.b.hashid))
                arbiters.removeFirstIdentical(arbiter)
            }
        }

        for constraint in body.constraints {
            let bodyA = constraint.bodyA
            if body === bodyA || bodyA.bodyType == .static {
                constraints.swapRemoveFirst { $0.object == constraint.object }
            }
        }
    }

    /// Builds the contact graph for this step and puts to sleep the
    /// components that have been still long enough.
    @inlinable
    func processComponents(_ dt: Value) {
        let sleep = sleepTimeThreshold != .infinity

        #if DEBUG
        for body in dynamicBodies {
            assert(body.sleepingNext == nil, "Internal error: Dangling next pointer detected in contact graph.")
            assert(body.sleepingRoot == nil, "Internal error: Dangling root pointer detected in contact graph.")
        }
        #endif

        // How long each body has been still.
        if sleep {
            let dv = idleSpeedThreshold
            let dvsq = dv != 0 ? dv * dv : gravity.lengthSquared * dt * dt

            for body in dynamicBodies where body.bodyType == .dynamic {
                // Infinite masses would make the threshold infinite.
                let keThreshold = dvsq != 0 ? body.m * dvsq : 0
                body.idleTime = body.energy > keThreshold ? 0 : body.idleTime + dt
            }
        }

        // Wake what touches a sleeping body or a kinematic one, and thread
        // every arbiter into its bodies' lists.
        for arbiter in arbiters {
            let a = arbiter.bodyA
            let b = arbiter.bodyB
            if sleep {
                if b.bodyType == .kinematic || a.sleepingRoot != nil { a.activate() }
                if a.bodyType == .kinematic || b.sleepingRoot != nil { b.activate() }
            }
            pushArbiter(arbiter, onto: a)
            pushArbiter(arbiter, onto: b)
        }

        guard sleep else { return }

        // A body joined to a kinematic one stays awake.
        for constraint in constraints {
            let a = constraint.bodyA
            let b = constraint.bodyB
            if b.bodyType == .kinematic { a.activate() }
            if a.bodyType == .kinematic { b.activate() }
        }

        // The components, and the ones that fall asleep.
        var i = 0
        while i < dynamicBodies.count {
            let body = dynamicBodies[i]
            if body.sleepingRoot == nil {
                // Not in a component yet: flood fill one from it, as root.
                floodFillComponent(root: body, body)

                if !isComponentActive(body, threshold: sleepTimeThreshold) {
                    sleepingComponents.append(body)
                    body.eachInComponent { deactivateBody($0) }
                    // deactivateBody took the body out of the list: the next
                    // one is at the same index.
                    continue
                }
            }
            i += 1

            // Only sleeping bodies keep their component links.
            body.sleepingRoot = nil
            body.sleepingNext = nil
        }
    }

    @inlinable
    func pushArbiter(_ arbiter: Arbiter<Value>, onto body: Body<Value>) {
        assert(arbiter.thread(for: body).next == nil, "Internal error: Dangling contact graph pointers detected. (A)")
        assert(arbiter.thread(for: body).prev == nil, "Internal error: Dangling contact graph pointers detected. (B)")
        let next = body.arbiterList
        assert(next == nil || next!.thread(for: body).prev == nil, "Internal error: Dangling contact graph pointers detected. (C)")
        arbiter.setNext(next, for: body)
        next?.setPrev(arbiter, for: body)
        body.arbiterList = arbiter
    }

    @inlinable
    func addToComponent(root: Body<Value>, _ body: Body<Value>) {
        body.sleepingRoot = root
        if body !== root {
            body.sleepingNext = root.sleepingNext
            root.sleepingNext = body
        }
    }

    @inlinable
    func floodFillComponent(root: Body<Value>, _ body: Body<Value>) {
        // Kinematic bodies never sleep and keep what they touch awake;
        // static ones are always asleep, in effect.
        guard body.bodyType == .dynamic else { return }
        if let otherRoot = body.sleepingRoot {
            assert(otherRoot === root, "Internal error: Inconsistency detected in the contact graph.")
            return
        }
        addToComponent(root: root, body)
        body.eachArbiter { arbiter in
            floodFillComponent(root: root, body === arbiter.bodyA ? arbiter.bodyB : arbiter.bodyA)
        }
        for constraint in body.constraints {
            floodFillComponent(root: root, body === constraint.bodyA ? constraint.bodyB : constraint.bodyA)
        }
    }

    @inlinable
    func isComponentActive(_ root: Body<Value>, threshold: Value) -> Bool {
        var node: Body<Value>? = root
        while let body = node {
            if body.idleTime < threshold { return true }
            node = body.sleepingNext
        }
        return false
    }
}

extension Body {

    /// Wakes the body, and the component it sleeps in.
    @inlinable
    func activate() {
        guard bodyType == .dynamic else { return }
        idleTime = 0

        if let root = sleepingRoot, root.sleepingRoot != nil {
            assert(root.bodyType == .dynamic, "Internal error: Non-dynamic body component root detected.")
            let space = root.space
            var node: Body? = root
            while let body = node {
                let next = body.sleepingNext
                body.idleTime = 0
                body.sleepingRoot = nil
                body.sleepingNext = nil
                space?.activateBody(body)
                node = next
            }
            space?.sleepingComponents.removeFirstIdentical(root)
        }

        eachArbiter { arbiter in
            // What it touches stays awake a while too, not left hanging.
            let other = arbiter.bodyA === self ? arbiter.bodyB : arbiter.bodyA
            if other.bodyType != .static {
                other.idleTime = 0
            }
        }
    }

    /// Wakes the bodies touching this static one; only those touching
    /// `filter` when it is given.
    @inlinable
    func activateStatic(filter: ShapeHandle<Value>?) {
        precondition(bodyType == .static, "activateStatic() called on a non-static body.")
        eachArbiter { arbiter in
            if filter == nil || filter == arbiter.a || filter == arbiter.b {
                (arbiter.bodyA === self ? arbiter.bodyB : arbiter.bodyA).activate()
            }
        }
    }

    /// Puts the body to sleep now, in `group`'s component when given.
    @inlinable
    func putToSleep(group: Body?) {
        precondition(bodyType == .dynamic, "Non-dynamic bodies cannot be put to sleep.")
        guard let space else {
            preconditionFailure("A body must be in a space to be put to sleep.")
        }
        precondition(space.locked == 0, "Bodies cannot be put to sleep during a query or a call to step(). Put these calls into a post-step callback.")
        precondition(space.sleepTimeThreshold < .infinity, "Sleeping is not enabled on the space. You cannot sleep a body without setting a sleep time threshold on the space.")
        precondition(group == nil || group!.sleepingRoot != nil, "Cannot use a non-sleeping body as a group identifier.")

        if sleepingRoot != nil {
            precondition(sleepingRoot === group?.sleepingRoot, "The body is already sleeping and its group cannot be reassigned.")
            return
        }

        for shape in shapes {
            shape.handle.cacheBB()
        }
        space.deactivateBody(self)

        if let group, let root = group.sleepingRoot {
            sleepingRoot = root
            sleepingNext = root.sleepingNext
            idleTime = 0
            root.sleepingNext = self
        } else {
            sleepingRoot = self
            sleepingNext = nil
            idleTime = 0
            space.sleepingComponents.append(self)
        }

        space.dynamicBodies.removeFirstIdentical(self)
    }
}

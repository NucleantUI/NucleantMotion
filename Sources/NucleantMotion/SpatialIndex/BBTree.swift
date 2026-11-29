//
//  BBTree.swift
//  NucleantMotion
//
//  The broad phase: a tree of bounding boxes that finds which shapes may
//  touch, without testing every pair.
//
//  A space has two: one for static (and sleeping) shapes, one for the
//  moving ones, linked so the moving tree also finds its shapes' pairs with
//  the static ones. The moving tree grows each leaf's box by a little, and
//  by where the body is heading, so a leaf seldom has to move in the tree.
//  The pairs a leaf was found to overlap are kept until it does move: they
//  carry the GJK id each step starts from, and spare most of the queries.
//
//  Nodes and pairs link to one another without reference counting; the tree
//  owns every one it made in `allocatedNodes` / `allocatedPairs` and reuses
//  them from its pools.
//

/// A node of the tree: a leaf, holding a shape, or an inner node with two
/// children and the box around both.
@usableFromInline
final class BBTreeNode<Value: MotionFloat> {
    /// The shape of a leaf; nil for an inner node.
    @usableFromInline var obj: CollisionShape<Value>?
    @usableFromInline var bb: BoundingBox<Value>
    /// The parent; in the pool, the next pooled node.
    @usableFromInline unowned(unsafe) var parent: BBTreeNode?
    /// An inner node's children.
    @usableFromInline unowned(unsafe) var a: BBTreeNode?
    @usableFromInline unowned(unsafe) var b: BBTreeNode?
    /// When a leaf last moved in the tree.
    @usableFromInline var stamp: UInt = 0
    /// A leaf's list of pairs.
    @usableFromInline unowned(unsafe) var pairs: BBTreePair<Value>?
    /// Where a leaf is in its tree's `leafList`.
    @usableFromInline var leafIndex = -1

    @inlinable
    init() {
        bb = BoundingBox(lower: .zero, upper: .zero)
    }

    @inlinable
    var isLeaf: Bool { obj != nil }

    @inlinable
    func setA(_ value: BBTreeNode) {
        a = value
        value.parent = self
    }

    @inlinable
    func setB(_ value: BBTreeNode) {
        b = value
        value.parent = self
    }

    @inlinable
    func other(than child: BBTreeNode) -> BBTreeNode {
        a === child ? b! : a!
    }
}

/// A pair's links in one leaf's list of pairs.
@usableFromInline
struct BBTreeThread<Value: MotionFloat> {
    @usableFromInline unowned(unsafe) var prev: BBTreePair<Value>?
    @usableFromInline unowned(unsafe) var leaf: BBTreeNode<Value>?
    @usableFromInline unowned(unsafe) var next: BBTreePair<Value>?

    @inlinable
    init(prev: BBTreePair<Value>?, leaf: BBTreeNode<Value>?, next: BBTreePair<Value>?) {
        self.prev = prev
        self.leaf = leaf
        self.next = next
    }
}

/// Two leaves whose boxes overlap, in both leaves' lists, with the GJK id
/// of their shapes' last collision.
@usableFromInline
final class BBTreePair<Value: MotionFloat> {
    @usableFromInline var a = BBTreeThread<Value>(prev: nil, leaf: nil, next: nil)
    @usableFromInline var b = BBTreeThread<Value>(prev: nil, leaf: nil, next: nil)
    @usableFromInline var id: UInt32 = 0

    @inlinable
    init() {}
}

/// A bounding box tree of shapes, keyed by their `hashid`.
@usableFromInline
final class BBTree<Value: MotionFloat> {
    @usableFromInline typealias Node = BBTreeNode<Value>
    @usableFromInline typealias Pair = BBTreePair<Value>
    @usableFromInline typealias Thread = BBTreeThread<Value>
    /// What the narrow phase is handed: two shapes and their pair's GJK id,
    /// giving back the new id.
    @usableFromInline typealias Collide = (CollisionShape<Value>, CollisionShape<Value>, UInt32) -> UInt32

    /// Whether leaves grow toward where their body is heading: the moving
    /// shapes' tree.
    @usableFromInline let usesVelocity: Bool
    @usableFromInline var leaves: [Int: Node] = [:]
    /// The same leaves in the order they came, to visit them in an order
    /// that does not change from run to run.
    @usableFromInline var leafList: [Node] = []
    @usableFromInline unowned(unsafe) var root: Node?
    @usableFromInline unowned(unsafe) var pooledNodes: Node?
    @usableFromInline unowned(unsafe) var pooledPairs: Pair?
    @usableFromInline var allocatedNodes: [Node] = []
    @usableFromInline var allocatedPairs: [Pair] = []
    @usableFromInline var stamp: UInt = 0

    /// The static tree, for the dynamic one; the dynamic tree, for the
    /// static one. Both belong to the same space.
    @usableFromInline unowned(unsafe) var staticIndex: BBTree?
    @usableFromInline unowned(unsafe) var dynamicIndex: BBTree?

    /// The dynamic tree when `staticIndex` is given, linked to it.
    @inlinable
    init(staticIndex: BBTree?, usesVelocity: Bool) {
        self.usesVelocity = usesVelocity
        self.staticIndex = staticIndex
        if let staticIndex {
            precondition(staticIndex.dynamicIndex == nil, "This static index is already associated with a dynamic index.")
            staticIndex.dynamicIndex = self
        }
    }

    // MARK: - Misc

    /// The box a leaf for `shape` gets: its own, grown when the tree uses
    /// velocity.
    @inlinable
    func leafBB(_ shape: CollisionShape<Value>) -> BoundingBox<Value> {
        let bb = shape.bb
        guard usesVelocity else { return bb }
        let coefficient: Value = 0.1
        let grow = bb.size * coefficient
        let v = shape.body.v * 0.1
        return BoundingBox(
            lower: bb.lower + Value.lanewiseMin(-grow, v),
            upper: bb.upper + Value.lanewiseMax(grow, v)
        )
    }

    /// The tree that keeps the shared stamp and pair pool: the dynamic one.
    @inlinable
    var masterTree: BBTree { dynamicIndex ?? self }

    @inlinable
    func incrementStamp() {
        if let dynamicIndex {
            dynamicIndex.stamp &+= 1
        } else {
            stamp &+= 1
        }
    }

    // MARK: - Pairs

    @inlinable
    func recycle(_ pair: Pair) {
        // The pool is the master tree's, for both trees.
        let tree = masterTree
        pair.a.next = tree.pooledPairs
        tree.pooledPairs = pair
    }

    @inlinable
    func pairFromPool() -> Pair {
        let tree = masterTree
        if let pair = tree.pooledPairs {
            tree.pooledPairs = pair.a.next
            return pair
        }
        // Make more: keep the first, pool the rest.
        let batch = (0..<32).map { _ in Pair() }
        tree.allocatedPairs.append(contentsOf: batch)
        for pair in batch.dropFirst() {
            recycle(pair)
        }
        return batch[0]
    }

    @inlinable
    func unlink(_ thread: Thread) {
        let next = thread.next
        let prev = thread.prev
        if let next {
            if next.a.leaf === thread.leaf {
                next.a.prev = prev
            } else {
                next.b.prev = prev
            }
        }
        if let prev {
            if prev.a.leaf === thread.leaf {
                prev.a.next = next
            } else {
                prev.b.next = next
            }
        } else {
            thread.leaf!.pairs = next
        }
    }

    @inlinable
    func clearPairs(_ leaf: Node) {
        var pair = leaf.pairs
        leaf.pairs = nil
        while let current = pair {
            if current.a.leaf === leaf {
                let next = current.a.next
                unlink(current.b)
                recycle(current)
                pair = next
            } else {
                let next = current.b.next
                unlink(current.a)
                recycle(current)
                pair = next
            }
        }
    }

    @inlinable
    func insertPair(_ a: Node, _ b: Node) {
        let nextA = a.pairs
        let nextB = b.pairs
        let pair = pairFromPool()
        pair.a = Thread(prev: nil, leaf: a, next: nextA)
        pair.b = Thread(prev: nil, leaf: b, next: nextB)
        pair.id = 0
        a.pairs = pair
        b.pairs = pair

        if let nextA {
            if nextA.a.leaf === a {
                nextA.a.prev = pair
            } else {
                nextA.b.prev = pair
            }
        }
        if let nextB {
            if nextB.a.leaf === b {
                nextB.a.prev = pair
            } else {
                nextB.b.prev = pair
            }
        }
    }

    // MARK: - Nodes

    @inlinable
    func recycle(_ node: Node) {
        node.obj = nil
        node.parent = pooledNodes
        pooledNodes = node
    }

    @inlinable
    func nodeFromPool() -> Node {
        if let node = pooledNodes {
            pooledNodes = node.parent
            return node
        }
        let batch = (0..<32).map { _ in Node() }
        allocatedNodes.append(contentsOf: batch)
        for node in batch.dropFirst() {
            recycle(node)
        }
        return batch[0]
    }

    @inlinable
    func makeNode(_ a: Node, _ b: Node) -> Node {
        let node = nodeFromPool()
        node.obj = nil
        node.bb = a.bb.merged(with: b.bb)
        node.parent = nil
        node.setA(a)
        node.setB(b)
        return node
    }

    @inlinable
    func replaceChild(of parent: Node, _ child: Node, with value: Node) {
        assert(!parent.isLeaf, "Internal error: Cannot replace child of a leaf.")
        assert(child === parent.a || child === parent.b, "Internal error: Node is not a child of parent.")
        if parent.a === child {
            recycle(parent.a!)
            parent.setA(value)
        } else {
            recycle(parent.b!)
            parent.setB(value)
        }
        var node: Node? = parent
        while let current = node {
            current.bb = current.a!.bb.merged(with: current.b!.bb)
            node = current.parent
        }
    }

    // MARK: - Subtrees

    @inlinable
    func subtreeInsert(_ subtree: Node?, _ leaf: Node) -> Node {
        guard let subtree else { return leaf }
        if subtree.isLeaf {
            return makeNode(leaf, subtree)
        }
        let a = subtree.a!
        let b = subtree.b!
        var costA = b.bb.area + a.bb.mergedArea(with: leaf.bb)
        var costB = a.bb.area + b.bb.mergedArea(with: leaf.bb)
        if costA == costB {
            costA = a.bb.proximity(to: leaf.bb)
            costB = b.bb.proximity(to: leaf.bb)
        }
        if costB < costA {
            subtree.setB(subtreeInsert(b, leaf))
        } else {
            subtree.setA(subtreeInsert(a, leaf))
        }
        subtree.bb = subtree.bb.merged(with: leaf.bb)
        return subtree
    }

    @inlinable
    func subtreeQuery(_ subtree: Node, _ bb: BoundingBox<Value>, _ body: (CollisionShape<Value>) -> Void) {
        guard subtree.bb.intersects(bb) else { return }
        if let obj = subtree.obj {
            body(obj)
        } else {
            subtreeQuery(subtree.a!, bb, body)
            subtreeQuery(subtree.b!, bb, body)
        }
    }

    @inlinable
    func subtreeSegmentQuery(
        _ subtree: Node, _ a: SIMD2<Value>, _ b: SIMD2<Value>, _ tExit: Value,
        _ body: (CollisionShape<Value>) -> Value
    ) -> Value {
        if let obj = subtree.obj {
            return body(obj)
        }
        var tExit = tExit
        let childA = subtree.a!
        let childB = subtree.b!
        let tA = childA.bb.segmentQuery(from: a, to: b)
        let tB = childB.bb.segmentQuery(from: a, to: b)
        if tA < tB {
            if tA < tExit { tExit = Swift.min(tExit, subtreeSegmentQuery(childA, a, b, tExit, body)) }
            if tB < tExit { tExit = Swift.min(tExit, subtreeSegmentQuery(childB, a, b, tExit, body)) }
        } else {
            if tB < tExit { tExit = Swift.min(tExit, subtreeSegmentQuery(childB, a, b, tExit, body)) }
            if tA < tExit { tExit = Swift.min(tExit, subtreeSegmentQuery(childA, a, b, tExit, body)) }
        }
        return tExit
    }

    @inlinable
    func subtreeRemove(_ subtree: Node?, _ leaf: Node) -> Node? {
        if leaf === subtree {
            return nil
        }
        let parent = leaf.parent!
        if parent === subtree {
            let other = subtree!.other(than: leaf)
            other.parent = subtree!.parent
            recycle(subtree!)
            return other
        }
        replaceChild(of: parent.parent!, parent, with: parent.other(than: leaf))
        return subtree
    }

    // MARK: - Marking

    /// Pairs `leaf` with the leaves of `subtree` its box overlaps. `left`:
    /// the subtree is on the side already marked, so no collision yet;
    /// otherwise `collide` runs for each, and a pair is made where the other
    /// leaf has not moved since this one.
    @inlinable
    func markLeafQuery(_ subtree: Node, _ leaf: Node, left: Bool, collide: Collide) {
        guard leaf.bb.intersects(subtree.bb) else { return }
        if subtree.isLeaf {
            if left {
                insertPair(leaf, subtree)
            } else {
                if subtree.stamp < leaf.stamp {
                    insertPair(subtree, leaf)
                }
                _ = collide(leaf.obj!, subtree.obj!, 0)
            }
        } else {
            markLeafQuery(subtree.a!, leaf, left: left, collide: collide)
            markLeafQuery(subtree.b!, leaf, left: left, collide: collide)
        }
    }

    /// A leaf that moved this step finds its pairs again; one that did not
    /// runs `collide` for the pairs it keeps.
    @inlinable
    func markLeaf(_ leaf: Node, staticRoot: Node?, collide: Collide) {
        if leaf.stamp == masterTree.stamp {
            if let staticRoot {
                markLeafQuery(staticRoot, leaf, left: false, collide: collide)
            }
            var node = leaf
            while let parent = node.parent {
                if node === parent.a {
                    markLeafQuery(parent.b!, leaf, left: true, collide: collide)
                } else {
                    markLeafQuery(parent.a!, leaf, left: false, collide: collide)
                }
                node = parent
            }
        } else {
            var pair = leaf.pairs
            while let current = pair {
                if leaf === current.b.leaf {
                    current.id = collide(current.a.leaf!.obj!, leaf.obj!, current.id)
                    pair = current.b.next
                } else {
                    pair = current.a.next
                }
            }
        }
    }

    @inlinable
    func markSubtree(_ subtree: Node, staticRoot: Node?, collide: Collide) {
        if subtree.isLeaf {
            markLeaf(subtree, staticRoot: staticRoot, collide: collide)
        } else {
            markSubtree(subtree.a!, staticRoot: staticRoot, collide: collide)
            markSubtree(subtree.b!, staticRoot: staticRoot, collide: collide)
        }
    }

    // MARK: - Leaves

    @inlinable
    func makeLeaf(_ shape: CollisionShape<Value>) -> Node {
        let node = nodeFromPool()
        node.obj = shape
        node.bb = leafBB(shape)
        node.parent = nil
        node.stamp = 0
        node.pairs = nil
        return node
    }

    /// Moves `leaf` in the tree when its shape has grown out of its box.
    @inlinable
    @discardableResult
    func update(_ leaf: Node) -> Bool {
        let bb = leaf.obj!.bb
        guard !leaf.bb.contains(bb) else { return false }
        leaf.bb = leafBB(leaf.obj!)
        root = subtreeInsert(subtreeRemove(root, leaf), leaf)
        clearPairs(leaf)
        leaf.stamp = masterTree.stamp
        return true
    }

    @inlinable
    func addPairs(_ leaf: Node) {
        if let dynamicIndex {
            if let dynamicRoot = dynamicIndex.root {
                dynamicIndex.markLeafQuery(dynamicRoot, leaf, left: true) { _, _, id in id }
            }
        } else {
            markLeaf(leaf, staticRoot: staticIndex?.root, collide: { _, _, id in id })
        }
    }

    // MARK: - Index

    @inlinable
    var count: Int { leafList.count }

    @inlinable
    func forEach(_ body: (CollisionShape<Value>) -> Void) {
        for leaf in leafList {
            body(leaf.obj!)
        }
    }

    @inlinable
    func contains(_ shape: CollisionShape<Value>) -> Bool {
        leaves[shape.hashid] != nil
    }

    @inlinable
    func insert(_ shape: CollisionShape<Value>) {
        let leaf = makeLeaf(shape)
        leaves[shape.hashid] = leaf
        leaf.leafIndex = leafList.count
        leafList.append(leaf)

        root = subtreeInsert(root, leaf)
        leaf.stamp = masterTree.stamp
        addPairs(leaf)
        incrementStamp()
    }

    @inlinable
    func remove(_ shape: CollisionShape<Value>) {
        guard let leaf = leaves.removeValue(forKey: shape.hashid) else { return }
        let index = leaf.leafIndex
        let last = leafList.count - 1
        if index != last {
            leafList[index] = leafList[last]
            leafList[index].leafIndex = index
        }
        leafList.removeLast()
        leaf.leafIndex = -1

        root = subtreeRemove(root, leaf)
        clearPairs(leaf)
        recycle(leaf)
    }

    /// Updates every leaf, then runs `collide` for every pair of shapes
    /// whose boxes overlap, this tree's with each other and with the
    /// static tree's.
    @inlinable
    func reindexQuery(_ collide: Collide) {
        guard root != nil else { return }
        // `update` may change the root: read it after.
        for leaf in leafList {
            update(leaf)
        }
        markSubtree(root!, staticRoot: staticIndex?.root, collide: collide)
        incrementStamp()
    }

    @inlinable
    func reindex() {
        reindexQuery { _, _, id in id }
    }

    @inlinable
    func reindex(_ shape: CollisionShape<Value>) {
        guard let leaf = leaves[shape.hashid] else { return }
        if update(leaf) {
            addPairs(leaf)
        }
        incrementStamp()
    }

    /// Calls `body` with every shape whose leaf box overlaps `bb`.
    @inlinable
    func query(_ bb: BoundingBox<Value>, _ body: (CollisionShape<Value>) -> Void) {
        if let root {
            subtreeQuery(root, bb, body)
        }
    }

    /// Calls `body` with every shape whose leaf box the segment `a`→`b`
    /// reaches before `tExit`, nearest first; `body` gives back how far
    /// the search still needs to go.
    @inlinable
    func segmentQuery(_ a: SIMD2<Value>, _ b: SIMD2<Value>, tExit: Value, _ body: (CollisionShape<Value>) -> Value) {
        if let root {
            _ = subtreeSegmentQuery(root, a, b, tExit, body)
        }
    }
}

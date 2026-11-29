//
//  DebrisWorld.swift
//  Tetris
//
//  The cells of cleared lines, burst into blocks that fly apart, tumble,
//  bounce off the board's walls and floor and each other, and fade.
//
//  It runs in board units: a cell is 1 long, (0, 0) is the top left of the
//  visible board and y goes down, so the physics never hears of the window
//  or its size. The layers draw it through the board's matrix.
//

import NucleantMotion
import Observation

/// One block of debris: a body with a box on it, and how long it has left.
final class DebrisBlock: PhysicsBody {
    let base: Body<Double>
    let box: PolyShape<Double>
    let type: PieceType
    var timeLeft: Double

    init(type: PieceType, center: SIMD2<Double>, size: Double, lifetime: Double) {
        base = Body(mass: 1, moment: momentForBox(mass: 1, width: size, height: size))
        box = PolyShape(box: base, width: size, height: size)
        box.elasticity = 0.3
        box.friction = 0.5
        self.type = type
        timeLeft = lifetime
        position = center
    }

    /// Fully there, then fading out over its last half second.
    var opacity: Double { min(1, timeLeft / 0.5) }
}

@MainActor
@Observable
final class DebrisWorld: @MainActor PhysicsSpace {
    /// How long a block lasts.
    nonisolated static let lifetime = 1.5
    /// A block's side: a cell less its padding, as it is drawn.
    nonisolated static let blockSize = 0.88
    /// One physics step: steadier than stepping by the frame.
    nonisolated static let stepLength = 1.0 / 120

    @ObservationIgnored let base = Space<Double>()

    /// The blocks in flight.
    private(set) var blocks: [DebrisBlock] = []
    /// Counts the steps taken with blocks in flight: what a layer drawing
    /// them reads, to be drawn again each step.
    private(set) var frame = 0

    @ObservationIgnored private var pending = 0.0

    init() {
        // 1200 px/s² on a 34 px cell.
        base.gravity = SIMD2(0, 35)
        base.iterations = 10

        let board = SIMD2(Double(TetrisGame.columns), Double(TetrisGame.rows))
        let walls = [
            // Left and right: hold the debris in for a moment.
            (SIMD2<Double>(0, 0), SIMD2<Double>(0, board.y), 0.5),
            (SIMD2<Double>(board.x, 0), SIMD2<Double>(board.x, board.y), 0.5),
            // The floor.
            (SIMD2<Double>(0, board.y), SIMD2<Double>(board.x, board.y), 0.8),
        ]
        for (start, end, friction) in walls {
            let wall = SegmentShape(body: base.staticBody, from: start, to: end, radius: 0.03)
            wall.elasticity = 0.3
            wall.friction = friction
            base.add(wall)
        }
    }

    /// Bursts the cells of cleared lines: a block for each, thrown up and
    /// out, spinning. `rowOffset` is how many board rows lie above the
    /// visible ones.
    func burst(_ cells: [ClearedCell], rowOffset: Int) {
        for cell in cells {
            let row = Double(cell.row - rowOffset)
            guard row >= 0 else { continue }
            let block = DebrisBlock(
                type: cell.type,
                center: SIMD2(Double(cell.col) + 0.5, row + 0.5),
                size: Self.blockSize,
                lifetime: Self.lifetime
            )
            block.angle = .random(in: -0.3...0.3)
            add(block)
            add(block.box)
            // Up and to either side, in cells a second.
            block.applyImpulse(SIMD2(.random(in: -8.8...8.8), -17.6 + .random(in: -2.9...2.9)), atLocalPoint: .zero)
            block.angularVelocity = .random(in: -8...8)
            blocks.append(block)
        }
    }

    /// Moves the debris on by `dt` seconds, in fixed steps, and lets go of
    /// the blocks whose time is up.
    func advance(_ dt: Double) {
        guard !blocks.isEmpty else {
            pending = 0
            return
        }
        pending += dt
        while pending >= Self.stepLength {
            step(Self.stepLength)
            pending -= Self.stepLength
        }

        var kept: [DebrisBlock] = []
        for block in blocks {
            block.timeLeft -= dt
            if block.timeLeft > 0 {
                kept.append(block)
            } else {
                remove(block.box)
                remove(block)
            }
        }
        blocks = kept
        frame &+= 1
    }

    /// Takes every block away at once.
    func clear() {
        for block in blocks {
            remove(block.box)
            remove(block)
        }
        blocks = []
        pending = 0
    }
}

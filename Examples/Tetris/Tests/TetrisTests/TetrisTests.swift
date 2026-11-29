@testable import Tetris
import NucleantMotion
import Testing

@MainActor
@Suite("Tetris")
struct TetrisTests {

    /// A game dealing `pieces` over and over.
    private func game(_ pieces: [PieceType]) -> TetrisGame {
        TetrisGame(makeBag: { PieceBag(sequence: pieces) })
    }

    @Test func aFullRowClearsAndScores() {
        let game = game([.i, .i, .o])
        var cleared: [ClearedCell] = []
        game.onLinesCleared = { cleared += $0 }
        game.action()
        #expect(game.phase == .playing)
        #expect(game.active?.type == .i)
        #expect(game.next == .i)
        #expect(game.ghostRow == TetrisGame.totalRows - 1)

        // I over columns 0…3, I over 4…7, O over 8 and 9: the bottom row.
        for _ in 0..<3 { game.moveLeft() }
        game.hardDrop()
        game.moveRight()
        game.hardDrop()
        for _ in 0..<4 { game.moveRight() }
        game.hardDrop()

        #expect(game.lines == 1)
        #expect(cleared.count == TetrisGame.columns)
        #expect(cleared.allSatisfy { $0.row == TetrisGame.totalRows - 1 })
        // Two hard drops of 20 rows, one of 19, and a single line.
        #expect(game.score == (20 + 20 + 19) * TetrisGame.hardDropPoints + 100)
        // The O's top half came down into the bottom row.
        let bottom = game.grid[TetrisGame.totalRows - 1]
        #expect(bottom[8] == .o && bottom[9] == .o)
        #expect(bottom[0...7].allSatisfy { $0 == nil })
    }

    @Test func holdSwapsOncePerPiece() {
        let game = game([.t, .s, .z])
        game.action()
        #expect(game.active?.type == .t)
        game.hold()
        #expect(game.held == .t)
        #expect(game.active?.type == .s)
        // Used for this piece already.
        game.hold()
        #expect(game.active?.type == .s)

        game.hardDrop()
        #expect(game.active?.type == .z)
        game.hold()
        #expect(game.held == .z)
        #expect(game.active?.type == .t)
    }

    @Test func piecesTurnAndStayOnTheBoard() {
        let game = game([.t])
        game.action()
        game.rotateClockwise()
        #expect(game.active?.rotation == 1)
        game.rotateCounterclockwise()
        game.rotateCounterclockwise()
        #expect(game.active?.rotation == 3)
        for _ in 0..<10 { game.moveLeft() }
        #expect(game.active!.cells.allSatisfy { $0.col >= 0 })
        for _ in 0..<10 { game.moveRight() }
        #expect(game.active!.cells.allSatisfy { $0.col < TetrisGame.columns })

        let square = self.game([.o])
        square.action()
        square.rotateClockwise()
        #expect(square.active?.rotation == 0)
    }

    @Test func gravityDropsAndLocks() {
        let game = game([.o])
        game.action()
        let start = game.active!.row
        game.tick(1.0)
        #expect(game.active!.row == start + 1)
        // Down to the floor, then the lock delay.
        for _ in 0..<40 { game.tick(1.0) }
        #expect(game.grid[TetrisGame.totalRows - 1][4] == .o)
    }

    @Test func aFullBoardEndsTheGameAndSpaceStartsOver() {
        let game = game([.o])
        var restarted = false
        game.onRestart = { restarted = true }
        game.action()
        for _ in 0..<20 where game.phase == .playing {
            game.hardDrop()
        }
        #expect(game.phase == .gameOver)
        game.action()
        #expect(restarted)
        #expect(game.phase == .idle)
        #expect(game.score == 0)
        #expect(game.grid.allSatisfy { $0.allSatisfy { $0 == nil } })
    }

    @Test func debrisFliesUpStaysInTheWallsAndFades() {
        let debris = DebrisWorld()
        let row = (0..<TetrisGame.columns).map { ClearedCell(row: TetrisGame.totalRows - 1, col: $0, type: .t) }
        debris.burst(row, rowOffset: TetrisGame.spawnRows)
        #expect(debris.blocks.count == TetrisGame.columns)

        for _ in 0..<18 { debris.advance(1.0 / 60) }
        // Thrown up from the bottom row.
        #expect(debris.blocks.allSatisfy { $0.position.y < Double(TetrisGame.rows) - 0.5 })
        #expect(debris.blocks.allSatisfy { (0...Double(TetrisGame.columns)).contains($0.position.x) || $0.position.y < 0 })
        #expect(debris.frame == 18)

        for _ in 0..<60 { debris.advance(1.0 / 60) }
        #expect(debris.blocks.allSatisfy { $0.opacity < 1 })
        for _ in 0..<30 { debris.advance(1.0 / 60) }
        #expect(debris.blocks.isEmpty)
        var bodies = 0
        debris.forEachBody { _ in bodies += 1 }
        #expect(bodies == 0)
    }
}

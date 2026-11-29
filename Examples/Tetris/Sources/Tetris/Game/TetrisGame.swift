//
//  TetrisGame.swift
//  Tetris
//
//  The rules, and nothing else: the board, the falling piece, the timers,
//  scoring. Nothing here knows how it is drawn or that there is physics;
//  the layers read what they need from it, and the engine hands the
//  cells of cleared lines to the debris.
//

import Observation

/// Where a game is.
enum GamePhase {
    case idle
    case playing
    case gameOver
}

/// The falling piece: which, how turned, and where its origin is on the
/// board.
struct ActivePiece: Equatable {
    var type: PieceType
    var rotation: Int
    var row: Int
    var col: Int

    var offsets: [CellOffset] { type.rotations[rotation] }

    /// The board cells it covers.
    var cells: [CellOffset] {
        offsets.map { CellOffset(row + $0.row, col + $0.col) }
    }
}

/// A cell of a line that was cleared: where it was and what it was.
struct ClearedCell {
    var row: Int
    var col: Int
    var type: PieceType
}

@MainActor
@Observable
final class TetrisGame {
    // MARK: - Rules

    nonisolated static let columns = 10
    nonisolated static let rows = 20
    /// Rows above the visible board, where pieces come in.
    nonisolated static let spawnRows = 4
    nonisolated static let totalRows = rows + spawnRows

    nonisolated static let baseDropInterval = 1.0
    nonisolated static let minDropInterval = 0.05
    nonisolated static let softDropInterval = 0.05
    nonisolated static let lockDelay = 0.5
    /// How often moving or turning a landed piece puts off its locking.
    nonisolated static let lockMoveLimit = 15
    nonisolated static let linesPerLevel = 10

    nonisolated static let lineScores = [0, 100, 300, 500, 800]
    nonisolated static let tSpinScores = [400, 800, 1200, 1600]
    nonisolated static let softDropPoints = 1
    nonisolated static let hardDropPoints = 2

    // MARK: - State the views read

    /// Every cell of the board, `totalRows` rows of `columns`, top first;
    /// nil where it is empty.
    private(set) var grid: [[PieceType?]] = TetrisGame.emptyGrid()
    private(set) var active: ActivePiece?
    private(set) var next: PieceType
    private(set) var held: PieceType?
    private(set) var phase = GamePhase.idle
    private(set) var score = 0
    private(set) var level = 1
    private(set) var lines = 0

    // MARK: - Timers

    @ObservationIgnored private var bag: PieceBag
    private let makeBag: () -> PieceBag
    @ObservationIgnored private var dropTimer = 0.0
    @ObservationIgnored private var lockTimer = 0.0
    @ObservationIgnored private var lockMoves = 0
    @ObservationIgnored private var isLocking = false
    @ObservationIgnored private var softDropping = false
    @ObservationIgnored private var holdUsed = false
    @ObservationIgnored private var lastMoveWasTSpin = false

    /// Called with the cells of every line cleared.
    @ObservationIgnored var onLinesCleared: (([ClearedCell]) -> Void)?
    /// Called when a finished game is cleared for a new one.
    @ObservationIgnored var onRestart: (() -> Void)?

    /// A game dealing from `makeBag()`: shuffled bags of seven unless told
    /// otherwise.
    init(makeBag: @escaping () -> PieceBag = { PieceBag() }) {
        self.makeBag = makeBag
        bag = makeBag()
        next = bag.peek()
    }

    private static func emptyGrid() -> [[PieceType?]] {
        Array(repeating: Array(repeating: nil, count: columns), count: totalRows)
    }

    // MARK: - Board

    /// Whether `cells` are all on the board and empty; above it is fine.
    func fits(_ cells: [CellOffset]) -> Bool {
        for cell in cells {
            if cell.col < 0 || cell.col >= Self.columns || cell.row >= Self.totalRows { return false }
            if cell.row < 0 { continue }
            if grid[cell.row][cell.col] != nil { return false }
        }
        return true
    }

    func fits(_ piece: ActivePiece) -> Bool { fits(piece.cells) }

    /// The row the active piece would land on.
    var ghostRow: Int? {
        guard var piece = active else { return nil }
        while true {
            piece.row += 1
            if !fits(piece) { return piece.row - 1 }
        }
    }

    private var isOnGround: Bool {
        guard var piece = active else { return false }
        piece.row += 1
        return !fits(piece)
    }

    private var dropInterval: Double {
        max(Self.minDropInterval, Self.baseDropInterval - Double(level - 1) * 0.07)
    }

    // MARK: - Tick

    /// Moves the game on by `dt` seconds: gravity, and locking a landed piece.
    func tick(_ dt: Double) {
        guard phase == .playing, active != nil else { return }

        dropTimer += dt
        let interval = softDropping ? Self.softDropInterval : dropInterval
        if dropTimer >= interval {
            dropTimer = 0
            if move(rows: 1, cols: 0), softDropping {
                score += Self.softDropPoints
            }
            if isOnGround {
                if !isLocking {
                    isLocking = true
                    lockTimer = 0
                    lockMoves = 0
                }
            } else {
                isLocking = false
            }
        }

        if isLocking {
            lockTimer += dt
            if lockTimer >= Self.lockDelay {
                lockPiece()
            }
        }
    }

    // MARK: - Input

    func moveLeft() {
        guard phase == .playing, move(rows: 0, cols: -1) else { return }
        resetLockIfGrounded()
    }

    func moveRight() {
        guard phase == .playing, move(rows: 0, cols: 1) else { return }
        resetLockIfGrounded()
    }

    func rotateClockwise() { rotate(by: 1) }

    func rotateCounterclockwise() { rotate(by: -1) }

    func setSoftDrop(_ on: Bool) {
        softDropping = on
    }

    func hardDrop() {
        guard phase == .playing, active != nil else { return }
        var rows = 0
        while move(rows: 1, cols: 0) {
            rows += 1
        }
        score += rows * Self.hardDropPoints
        lockPiece()
    }

    func hold() {
        guard phase == .playing, !holdUsed, let current = active?.type else { return }
        holdUsed = true
        active = nil
        if let previous = held {
            held = current
            guard spawn(previous) else { return endGame() }
        } else {
            held = current
            // Still used: holding again waits for the next piece.
            spawnNext(freeingHold: false)
        }
    }

    /// Space: start, start over, or drop the piece.
    func action() {
        switch phase {
        case .idle:
            phase = .playing
            spawnNext()
        case .gameOver:
            restart()
        case .playing:
            hardDrop()
        }
    }

    // MARK: - Moves

    @discardableResult
    private func move(rows: Int, cols: Int) -> Bool {
        guard var piece = active else { return false }
        piece.row += rows
        piece.col += cols
        guard fits(piece) else { return false }
        active = piece
        return true
    }

    private func rotate(by direction: Int) {
        guard phase == .playing, let piece = active, piece.type != .o else { return }
        let to = (piece.rotation + direction + 4) % 4
        for kick in piece.type.kicks(from: piece.rotation, to: to) {
            let turned = ActivePiece(type: piece.type, rotation: to, row: piece.row + kick.drow, col: piece.col + kick.dcol)
            if fits(turned) {
                active = turned
                lastMoveWasTSpin = turned.type == .t && isTSpin(turned)
                resetLockIfGrounded()
                return
            }
        }
    }

    /// Three of the four corners round the T filled, walls counting.
    private func isTSpin(_ piece: ActivePiece) -> Bool {
        var filled = 0
        for corner in PieceType.tCorners {
            let row = piece.row + corner.row
            let col = piece.col + corner.col
            if row < 0 || row >= Self.totalRows || col < 0 || col >= Self.columns || grid[row][col] != nil {
                filled += 1
            }
        }
        return filled >= 3
    }

    private func resetLockIfGrounded() {
        guard isLocking, lockMoves < Self.lockMoveLimit else { return }
        lockTimer = 0
        lockMoves += 1
        if !isOnGround {
            isLocking = false
        }
    }

    // MARK: - Pieces

    private func spawnNext(freeingHold: Bool = true) {
        let type = bag.next()
        next = bag.peek()
        if freeingHold {
            holdUsed = false
        }
        if !spawn(type) {
            endGame()
        }
    }

    /// The piece at the top; false when there is no room for it.
    private func spawn(_ type: PieceType) -> Bool {
        let piece = ActivePiece(type: type, rotation: 0, row: Self.spawnRows - 1, col: Self.columns / 2 - 1)
        isLocking = false
        dropTimer = 0
        lastMoveWasTSpin = false
        guard fits(piece) else { return false }
        active = piece
        return true
    }

    private func lockPiece() {
        guard let piece = active else { return }
        var board = grid
        for cell in piece.cells where (0..<Self.totalRows).contains(cell.row) && (0..<Self.columns).contains(cell.col) {
            board[cell.row][cell.col] = piece.type
        }
        active = nil
        isLocking = false

        let full = board.indices.filter { row in board[row].allSatisfy { $0 != nil } }
        if !full.isEmpty {
            var cleared: [ClearedCell] = []
            for row in full {
                for col in 0..<Self.columns {
                    if let type = board[row][col] {
                        cleared.append(ClearedCell(row: row, col: col, type: type))
                    }
                }
            }
            for row in full.reversed() {
                board.remove(at: row)
            }
            board.insert(contentsOf: Array(repeating: Array(repeating: nil, count: Self.columns), count: full.count), at: 0)

            let count = full.count
            lines += count
            let points = lastMoveWasTSpin ? Self.tSpinScores[min(count, 3)] : Self.lineScores[min(count, 4)]
            score += points * level
            level = lines / Self.linesPerLevel + 1
            grid = board
            onLinesCleared?(cleared)
        } else {
            grid = board
        }

        // Something in the rows above the board: out of room.
        if grid[0..<Self.spawnRows].contains(where: { $0.contains { $0 != nil } }) {
            return endGame()
        }
        spawnNext()
    }

    private func endGame() {
        phase = .gameOver
        active = nil
    }

    private func restart() {
        bag = makeBag()
        grid = Self.emptyGrid()
        score = 0
        level = 1
        lines = 0
        held = nil
        holdUsed = false
        next = bag.peek()
        active = nil
        phase = .idle
        onRestart?()
    }
}

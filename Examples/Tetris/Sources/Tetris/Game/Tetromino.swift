//
//  Tetromino.swift
//  Tetris
//
//  The seven pieces: their cells in each of four rotations, the wall kicks
//  tried when a rotation is blocked, and the 7-bag they are dealt from.
//

/// A cell of a piece, as an offset from the piece's origin: `row` down,
/// `col` right.
struct CellOffset: Hashable {
    var row: Int
    var col: Int

    init(_ row: Int, _ col: Int) {
        self.row = row
        self.col = col
    }
}

/// The seven tetrominoes.
enum PieceType: Int, CaseIterable {
    case i = 1, o, t, s, z, j, l

    /// The four cells in rotation 0 (spawn), 1 (clockwise), 2 and 3.
    var rotations: [[CellOffset]] {
        switch self {
        case .i:
            return [
                [CellOffset(0, -1), CellOffset(0, 0), CellOffset(0, 1), CellOffset(0, 2)],
                [CellOffset(-1, 1), CellOffset(0, 1), CellOffset(1, 1), CellOffset(2, 1)],
                [CellOffset(1, -1), CellOffset(1, 0), CellOffset(1, 1), CellOffset(1, 2)],
                [CellOffset(-1, 0), CellOffset(0, 0), CellOffset(1, 0), CellOffset(2, 0)],
            ]
        case .o:
            let square = [CellOffset(0, 0), CellOffset(0, 1), CellOffset(1, 0), CellOffset(1, 1)]
            return [square, square, square, square]
        case .t:
            return [
                [CellOffset(0, -1), CellOffset(0, 0), CellOffset(0, 1), CellOffset(-1, 0)],
                [CellOffset(-1, 0), CellOffset(0, 0), CellOffset(1, 0), CellOffset(0, 1)],
                [CellOffset(0, -1), CellOffset(0, 0), CellOffset(0, 1), CellOffset(1, 0)],
                [CellOffset(-1, 0), CellOffset(0, 0), CellOffset(1, 0), CellOffset(0, -1)],
            ]
        case .s:
            return [
                [CellOffset(0, -1), CellOffset(0, 0), CellOffset(-1, 0), CellOffset(-1, 1)],
                [CellOffset(-1, 0), CellOffset(0, 0), CellOffset(0, 1), CellOffset(1, 1)],
                [CellOffset(1, -1), CellOffset(1, 0), CellOffset(0, 0), CellOffset(0, 1)],
                [CellOffset(-1, -1), CellOffset(0, -1), CellOffset(0, 0), CellOffset(1, 0)],
            ]
        case .z:
            return [
                [CellOffset(-1, -1), CellOffset(-1, 0), CellOffset(0, 0), CellOffset(0, 1)],
                [CellOffset(-1, 1), CellOffset(0, 0), CellOffset(0, 1), CellOffset(1, 0)],
                [CellOffset(0, -1), CellOffset(0, 0), CellOffset(1, 0), CellOffset(1, 1)],
                [CellOffset(-1, 0), CellOffset(0, -1), CellOffset(0, 0), CellOffset(1, -1)],
            ]
        case .j:
            return [
                [CellOffset(-1, -1), CellOffset(0, -1), CellOffset(0, 0), CellOffset(0, 1)],
                [CellOffset(-1, 0), CellOffset(-1, 1), CellOffset(0, 0), CellOffset(1, 0)],
                [CellOffset(0, -1), CellOffset(0, 0), CellOffset(0, 1), CellOffset(1, 1)],
                [CellOffset(-1, 0), CellOffset(0, 0), CellOffset(1, -1), CellOffset(1, 0)],
            ]
        case .l:
            return [
                [CellOffset(-1, 1), CellOffset(0, -1), CellOffset(0, 0), CellOffset(0, 1)],
                [CellOffset(-1, 0), CellOffset(0, 0), CellOffset(1, 0), CellOffset(1, 1)],
                [CellOffset(0, -1), CellOffset(0, 0), CellOffset(0, 1), CellOffset(1, -1)],
                [CellOffset(-1, -1), CellOffset(-1, 0), CellOffset(0, 0), CellOffset(1, 0)],
            ]
        }
    }

    /// The (column, row) shifts to try, in order, turning from rotation
    /// `from` to `to`: the Super Rotation System's kicks. The O piece does
    /// not turn.
    func kicks(from: Int, to: Int) -> [(dcol: Int, drow: Int)] {
        switch self {
        case .o:
            return [(0, 0)]
        case .i:
            switch (from, to) {
            case (0, 1): return [(0, 0), (-2, 0), (1, 0), (-2, 1), (1, -2)]
            case (1, 0): return [(0, 0), (2, 0), (-1, 0), (2, -1), (-1, 2)]
            case (1, 2): return [(0, 0), (-1, 0), (2, 0), (-1, -2), (2, 1)]
            case (2, 1): return [(0, 0), (1, 0), (-2, 0), (1, 2), (-2, -1)]
            case (2, 3): return [(0, 0), (2, 0), (-1, 0), (2, -1), (-1, 2)]
            case (3, 2): return [(0, 0), (-2, 0), (1, 0), (-2, 1), (1, -2)]
            case (3, 0): return [(0, 0), (1, 0), (-2, 0), (1, 2), (-2, -1)]
            case (0, 3): return [(0, 0), (-1, 0), (2, 0), (-1, -2), (2, 1)]
            default: return [(0, 0)]
            }
        default:
            switch (from, to) {
            case (0, 1), (2, 1): return [(0, 0), (-1, 0), (-1, -1), (0, 2), (-1, 2)]
            case (1, 0), (1, 2): return [(0, 0), (1, 0), (1, 1), (0, -2), (1, -2)]
            case (2, 3), (0, 3): return [(0, 0), (1, 0), (1, -1), (0, 2), (1, 2)]
            case (3, 2), (3, 0): return [(0, 0), (-1, 0), (-1, 1), (0, -2), (-1, -2)]
            default: return [(0, 0)]
            }
        }
    }

    /// The four corners round a T's center: three of them filled after a
    /// turn is a T-spin.
    static let tCorners = [CellOffset(-1, -1), CellOffset(-1, 1), CellOffset(1, 1), CellOffset(1, -1)]
}

/// Deals pieces from a shuffled bag of all seven, a new bag when it is
/// empty: no piece waits longer than twelve turns.
final class PieceBag {
    private var bag: [PieceType] = []
    /// Dealt over and over instead of shuffled bags, when given.
    private let sequence: [PieceType]?

    init(sequence: [PieceType]? = nil) {
        self.sequence = sequence
    }

    /// The next piece, taken out.
    func next() -> PieceType {
        refill()
        return bag.removeLast()
    }

    /// The next piece, left in.
    func peek() -> PieceType {
        refill()
        return bag[bag.count - 1]
    }

    private func refill() {
        if bag.isEmpty {
            bag = sequence.map { Array($0.reversed()) } ?? PieceType.allCases.shuffled()
        }
    }
}

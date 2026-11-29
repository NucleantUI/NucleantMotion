//
//  TetrisLayout.swift
//  Tetris
//

import NucleantSkia
import NucleantMotion

/// Where the board and the panels beside it go in a window of `size`: the
/// board centered, 85% of the height, the hold box to its left and the next
/// box and scores to its right. Every layer and the HUD work it out from
/// the same size, so they agree without telling each other anything.
struct TetrisLayout {
    let size: SIMD2<Double>
    /// One cell's side, in points.
    let cell: Double
    let boardOrigin: SIMD2<Double>
    let boardSize: SIMD2<Double>
    /// A cell's side in the next and hold boxes, which are 4 cells square.
    let previewCell: Double
    let nextOrigin: SIMD2<Double>
    let holdOrigin: SIMD2<Double>
    let labelFont: Double
    let valueFont: Double
    let messageFont: Double

    static let previewCells = 4.0

    init(size: SIMD2<Double>) {
        self.size = size
        let boardHeight = size.y * 0.85
        cell = boardHeight / Double(TetrisGame.rows)
        boardSize = SIMD2(cell * Double(TetrisGame.columns), boardHeight)
        boardOrigin = (size - boardSize) / 2
        previewCell = cell * 0.7
        nextOrigin = SIMD2(boardOrigin.x + boardSize.x + cell * 1.2, boardOrigin.y)
        holdOrigin = SIMD2(boardOrigin.x - cell * 1.2 - Self.previewCells * previewCell, boardOrigin.y)
        labelFont = size.y * 0.025
        valueFont = size.y * 0.035
        messageFont = size.y * 0.05
    }

    init(size: SIMD2<Float>) {
        self.init(size: SIMD2<Double>(size))
    }

    /// Puts the canvas in board units: a cell 1 long, (0, 0) the top left
    /// of the visible board.
    func enterBoard(_ canvas: borrowing SkCanvas) {
        canvas.translate(SIMD2<Float>(boardOrigin))
        canvas.scale(Float(cell))
    }
}

extension SkMatrix {
    /// A body's transform, as Skia takes it.
    init(_ transform: Transform2D<Double>) {
        self.init(
            scaleX: Float(transform.a), skewX: Float(transform.c), transX: Float(transform.tx),
            skewY: Float(transform.b), scaleY: Float(transform.d), transY: Float(transform.ty)
        )
    }
}

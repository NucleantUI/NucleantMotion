//
//  Layers.swift
//  Tetris
//
//  The three layers the game is drawn in, back to front, each a
//  `SkiaRenderContext` on its own `SkiaCanvasView`:
//
//  * the background: the sky, and the ghost of where the piece will land;
//  * the pieces: the board, its grid, and the blocks locked on it;
//  * the active layer: the falling piece, and the debris of cleared lines.
//
//  Each reads, in `update`, only what it shows — the ghost layer the falling
//  piece, the pieces layer the grid, the active layer the piece and the
//  debris' frame — so a change to the game draws again exactly then. What
//  they draw with is built once, in `onAppear`, in cell units; each block is
//  only moved there with the canvas matrix.
//

import NucleantSkia
import NucleantUI

/// The sky, and the ghost of the falling piece.
@MainActor
final class BackgroundLayer: @MainActor SkiaRenderContext {
    let game: TetrisGame

    private let sky = SkPaint()
    private let outline = BlockOutline(centered: false)
    private let ghostFills: [FlatFill]

    init(game: TetrisGame) {
        self.game = game
        ghostFills = PieceType.allCases.map { type in
            var color = type.color
            color.w = Palette.ghostAlpha
            return FlatFill(color)
        }
    }

    func onAppear(context: borrowing SkCanvas, size: SIMD2<Float>) {
        // A unit square, top to bottom, stretched over whatever the window is.
        if let shader = SkGradientShader.makeLinear(
            from: .zero, to: SIMD2(0, 1),
            colors: [Palette.backgroundTop, Palette.backgroundBottom]
        ) {
            sky.setShader(shader)
        }
    }

    func update(context: borrowing SkCanvas, size: SIMD2<Float>) {
        context.save()
        context.scale(size)
        context.drawRect(pos: .zero, size: SIMD2(1, 1), paint: sky)
        context.restore()

        guard let piece = game.active, let ghostRow = game.ghostRow else { return }
        let layout = TetrisLayout(size: size)
        context.save()
        layout.enterBoard(context)
        let fill = ghostFills[piece.type.rawValue - 1]
        for offset in piece.offsets {
            let row = ghostRow + offset.row - TetrisGame.spawnRows
            guard row >= 0 else { continue }
            context.save()
            context.translate(dx: Float(piece.col + offset.col), dy: Float(row))
            context.drawPath(outline, paint: fill)
            context.restore()
        }
        context.restore()
    }
}

/// The lines of the board's grid, in cell units.
final class BoardGrid: SkiaPath {
    private let path = SkPath()
    var base: OpaquePointer { path.base }

    init(columns: Int, rows: Int) {
        for column in 1..<columns {
            path.moveTo(x: Float(column), y: 0)
            path.lineTo(x: Float(column), y: Float(rows))
        }
        for row in 1..<rows {
            path.moveTo(x: 0, y: Float(row))
            path.lineTo(x: Float(columns), y: Float(row))
        }
    }
}

/// The board, its grid, and the blocks locked on it.
@MainActor
final class PiecesLayer: @MainActor SkiaRenderContext {
    let game: TetrisGame

    private let boardFill = FlatFill(Palette.board)
    private let grid = BoardGrid(columns: TetrisGame.columns, rows: TetrisGame.rows)
    private let gridPaint = SkPaint()
    private let outline = BlockOutline(centered: false)
    private let fills = BlockFills(centered: false)

    init(game: TetrisGame) {
        self.game = game
    }

    func onAppear(context: borrowing SkCanvas, size: SIMD2<Float>) {
        // Width 0: a hairline, one pixel at any scale.
        gridPaint.setStroke(true)
        gridPaint.setStrokeWidth(0)
        gridPaint.setColor4f(Palette.grid)
    }

    func update(context: borrowing SkCanvas, size: SIMD2<Float>) {
        let layout = TetrisLayout(size: size)
        context.save()
        layout.enterBoard(context)
        context.drawRect(pos: .zero, size: SIMD2(Float(TetrisGame.columns), Float(TetrisGame.rows)), paint: boardFill)
        context.drawPath(grid, paint: gridPaint)

        let board = game.grid
        for row in TetrisGame.spawnRows..<TetrisGame.totalRows {
            for column in 0..<TetrisGame.columns {
                guard let type = board[row][column] else { continue }
                context.save()
                context.translate(dx: Float(column), dy: Float(row - TetrisGame.spawnRows))
                context.drawPath(outline, paint: fills[type])
                context.restore()
            }
        }
        context.restore()
    }
}

/// The falling piece, and the debris flying off cleared lines.
@MainActor
final class ActiveLayer: @MainActor SkiaRenderContext {
    let game: TetrisGame
    let debris: DebrisWorld

    private let outline = BlockOutline(centered: false)
    private let fills = BlockFills(centered: false)
    /// Debris turns about its middle.
    private let debrisOutline = BlockOutline(centered: true)
    private let debrisFills = BlockFills(centered: true)

    init(game: TetrisGame, debris: DebrisWorld) {
        self.game = game
        self.debris = debris
    }

    func onAppear(context: borrowing SkCanvas, size: SIMD2<Float>) {}

    func update(context: borrowing SkCanvas, size: SIMD2<Float>) {
        let layout = TetrisLayout(size: size)
        context.save()
        layout.enterBoard(context)

        if let piece = game.active {
            let fill = fills[piece.type]
            for cell in piece.cells {
                let row = cell.row - TetrisGame.spawnRows
                guard row >= 0 else { continue }
                context.save()
                context.translate(dx: Float(cell.col), dy: Float(row))
                context.drawPath(outline, paint: fill)
                context.restore()
            }
        }

        // Read, so each physics step draws this again.
        _ = debris.frame
        for block in debris.blocks {
            let fill = debrisFills[block.type]
            fill.setAlphaf(Float(block.opacity))
            context.save()
            context.concat(SkMatrix(block.transform))
            context.drawPath(debrisOutline, paint: fill)
            context.restore()
            fill.setAlphaf(1)
        }

        context.restore()
    }
}

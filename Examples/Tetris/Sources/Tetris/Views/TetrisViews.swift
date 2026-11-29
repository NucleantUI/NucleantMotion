//
//  TetrisViews.swift
//  Tetris
//
//  The game on screen: three Skia layers stacked, the HUD over them, and
//  the keys.
//

import NucleantUI

@View
struct TetrisBackgroundView {
    @Environment(\.tetrisBackground) var bg

    var body: some View {
        SkiaCanvasView(context: bg)
    }
}

@View
struct TetrisPieces {
    @Environment(\.tetrisPieces) var pieces

    var body: some View {
        SkiaCanvasView(context: pieces)
    }
}

@View
struct TetrisActive {
    @Environment(\.tetrisActive) var active

    var body: some View {
        SkiaCanvasView(context: active)
    }
}

/// A piece in the next or hold box: its four blocks, lit like the board's.
@View
struct PiecePreview {
    let type: PieceType?
    let cell: Double

    var body: some View {
        let size = TetrisLayout.previewCells * cell
        ZStack(alignment: .topLeading) {
            if let type {
                let offsets = type.rotations[0]
                // Centered in the box.
                let rows = offsets.map(\.row)
                let columns = offsets.map(\.col)
                let width = Double(columns.max()! - columns.min()! + 1) * cell
                let height = Double(rows.max()! - rows.min()! + 1) * cell
                let left = (size - width) / 2 - Double(columns.min()!) * cell
                let top = (size - height) / 2 - Double(rows.min()!) * cell
                let pad = cell * 0.08
                ForEach(offsets, id: \.self) { offset in
                    RoundedRectangle(cornerRadius: cell * 0.12)
                        .fill(LinearGradient(
                            gradient: Gradient(stops: [
                                .init(color: color(type.highlight), location: 0),
                                .init(color: color(type.color), location: 0.4),
                                .init(color: color(type.shade), location: 1),
                            ]),
                            startPoint: .top, endPoint: .bottom
                        ))
                        .frame(width: cell - 2 * pad, height: cell - 2 * pad)
                        .position(
                            x: left + (Double(offset.col) + 0.5) * cell,
                            y: top + (Double(offset.row) + 0.5) * cell
                        )
                }
            }
        }
        .frame(width: size, height: size)
    }

    private func color(_ rgba: SIMD4<Float>) -> Color {
        Color(red: rgba.x, green: rgba.y, blue: rgba.z, opacity: rgba.w)
    }
}

/// A label and its value, one over the other, in a fixed width so a growing
/// score moves nothing.
@View
struct Stat {
    let label: String
    let value: Int
    let layout: TetrisLayout

    var body: some View {
        VStack(alignment: .leading, spacing: layout.labelFont * 0.3) {
            Text(label)
                .font(.system(size: layout.labelFont, weight: .bold))
                .foregroundStyle(Color(white: 160.0 / 255))
            Text("\(value)")
                .font(.system(size: layout.valueFont, weight: .bold, design: .monospaced))
                .foregroundStyle(Color.white)
                .lineLimit(1)
        }
        .frame(width: layout.cell * 6, alignment: .leading)
    }
}

/// The scores, the next and held pieces, and what to press — plain views
/// over the board.
@View
struct TetrisOnScreenDisplay {
    @Environment(\.tetrisInfo) var info

    var body: some View {
        GeometryReader { proxy in
            let layout = TetrisLayout(size: proxy.size)
            let box = TetrisLayout.previewCells * layout.previewCell
            let labelWidth = layout.cell * 6
            ZStack(alignment: .topLeading) {
                boxLabel("HOLD", layout: layout)
                    .position(x: layout.holdOrigin.x + labelWidth / 2, y: layout.holdOrigin.y - layout.labelFont)
                PiecePreview(type: info.held, cell: layout.previewCell)
                    .position(x: layout.holdOrigin.x + box / 2, y: layout.holdOrigin.y + box / 2)

                boxLabel("NEXT", layout: layout)
                    .position(x: layout.nextOrigin.x + labelWidth / 2, y: layout.nextOrigin.y - layout.labelFont)
                PiecePreview(type: info.phase == .gameOver ? nil : info.next, cell: layout.previewCell)
                    .position(x: layout.nextOrigin.x + box / 2, y: layout.nextOrigin.y + box / 2)

                let statsTop = layout.nextOrigin.y + box + layout.cell * 1.2
                let spacing = layout.valueFont * 2.5
                let stats = [("SCORE", info.score), ("LEVEL", info.level), ("LINES", info.lines)]
                ForEach(0..<stats.count) { index in
                    Stat(label: stats[index].0, value: stats[index].1, layout: layout)
                        .position(
                            x: layout.nextOrigin.x + labelWidth / 2,
                            y: statsTop + Double(index) * spacing + layout.valueFont
                        )
                }

                if let message {
                    Text(message)
                        .font(.system(size: layout.messageFont, weight: .bold))
                        .foregroundStyle(Color(red: 1, green: 1, blue: 80.0 / 255))
                        .multilineTextAlignment(.center)
                        .frame(width: layout.boardSize.x * 0.9)
                        .position(x: layout.boardOrigin.x + layout.boardSize.x / 2, y: layout.boardOrigin.y + layout.boardSize.y * 0.4)
                }
            }
            .frame(width: proxy.size.x, height: proxy.size.y, alignment: .topLeading)
        }
    }

    private var message: String? {
        switch info.phase {
        case .idle: "PRESS SPACE"
        case .gameOver: "GAME OVER\nPress Space"
        case .playing: nil
        }
    }

    private func boxLabel(_ text: String, layout: TetrisLayout) -> some View {
        Text(text)
            .font(.system(size: layout.labelFont, weight: .bold))
            .foregroundStyle(Color(white: 160.0 / 255))
            .frame(width: layout.cell * 6, alignment: .leading)
    }
}

/// The game: the three layers back to front, the HUD on top, and the keys.
///
/// ← → move, ↑ or X turns clockwise, Z counterclockwise, ↓ drops softly
/// while held, Space starts and drops, C holds the piece.
@View
struct TetrisGameView {
    @Environment(\.tetrisInfo) var game
    @FocusState private var focused: Bool

    var body: some View {
        ZStack {
            TetrisBackgroundView()
            ZStack {
                TetrisPieces()
                TetrisActive()
            }
            TetrisOnScreenDisplay()
        }
        .focusable()
        .focused($focused)
        .onAppear { focused = true }
        .onKeyPress(keys: [.leftArrow, .rightArrow, .upArrow, "x", "z"]) { press in
            switch press.key {
            case .leftArrow: game.moveLeft()
            case .rightArrow: game.moveRight()
            case .upArrow, "x": game.rotateClockwise()
            default: game.rotateCounterclockwise()
            }
            return .handled
        }
        .onKeyPress(keys: [.space, "c"], phases: .down) { press in
            if press.key == .space {
                game.action()
            } else {
                game.hold()
            }
            return .handled
        }
        .onKeyPress(.downArrow, phases: [.down, .up]) { press in
            game.setSoftDrop(press.phase == .down)
            return .handled
        }
    }
}

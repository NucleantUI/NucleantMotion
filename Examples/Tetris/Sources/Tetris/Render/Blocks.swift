//
//  Blocks.swift
//  Tetris
//
//  What every block on screen is drawn with, built once: its outline and
//  its fill, in cell units — a cell is 1 by 1. Where a block goes and how
//  it is turned is only ever the canvas matrix, so moving a piece, a
//  falling block or the whole board for a new window size changes no path
//  and no shader.
//

import NucleantSkia

/// A color from 0…255 channels, as (r, g, b, a) 0…1.
func rgb(_ r: Float, _ g: Float, _ b: Float, _ a: Float = 255) -> SIMD4<Float> {
    SIMD4(r, g, b, a) / 255
}

/// The colors of the board.
enum Palette {
    static let backgroundTop = rgb(15, 15, 30)
    static let backgroundBottom = rgb(25, 25, 50)
    static let grid = rgb(60, 60, 80, 80)
    static let board = rgb(20, 20, 35, 200)
    static let ghostAlpha: Float = 60.0 / 255
}

extension PieceType {
    /// The piece's own color.
    var color: SIMD4<Float> {
        switch self {
        case .i: rgb(0, 240, 240)
        case .o: rgb(240, 240, 0)
        case .t: rgb(160, 0, 240)
        case .s: rgb(0, 240, 0)
        case .z: rgb(240, 0, 0)
        case .j: rgb(0, 0, 240)
        case .l: rgb(240, 160, 0)
        }
    }

    /// Lighter, for the top of a block.
    var highlight: SIMD4<Float> { shifted(by: 60) }

    /// Darker, for its bottom.
    var shade: SIMD4<Float> { shifted(by: -40) }

    private func shifted(by amount: Float) -> SIMD4<Float> {
        let color = self.color
        let channels = (SIMD3(color.x, color.y, color.z) + amount / 255).clamped(lowerBound: .zero, upperBound: .one)
        return SIMD4(channels, color.w)
    }
}

/// A block's outline: a rounded square inset from its cell by a padding.
/// With its top left at the origin, it fills the cell at (0, 0); centered,
/// it turns about its middle, as a falling block of debris does.
final class BlockOutline: SkiaPath {
    static let padding: Float = 0.06
    static let cornerRadius: Float = 0.12

    private let path = SkPath()
    var base: OpaquePointer { path.base }

    init(centered: Bool) {
        let size = 1 - 2 * Self.padding
        let origin = centered ? SIMD2(repeating: -size / 2) : SIMD2(repeating: Self.padding)
        path.addRRect(pos: origin, size: SIMD2(repeating: size), radius: SIMD2(repeating: Self.cornerRadius))
    }
}

/// How a piece type's blocks are filled: its color, lit from above —
/// highlight to color to shade, down one cell.
final class BlockFill: SkiaPaint {
    private let paint = SkPaint()
    var base: OpaquePointer { paint.base }

    init(_ type: PieceType, centered: Bool) {
        let top: Float = centered ? -0.5 : 0
        if let shader = SkGradientShader.makeLinear(
            from: SIMD2(0, top), to: SIMD2(0, top + 1),
            colors: [type.highlight, type.color, type.shade],
            positions: [0, 0.4, 1]
        ) {
            paint.setShader(shader)
        }
    }
}

/// A flat fill of one color.
final class FlatFill: SkiaPaint {
    private let paint = SkPaint()
    var base: OpaquePointer { paint.base }

    init(_ color: SIMD4<Float>) {
        paint.setColor4f(color)
    }
}

/// The fills of every piece type, made once.
struct BlockFills {
    private let fills: [BlockFill]

    init(centered: Bool) {
        fills = PieceType.allCases.map { BlockFill($0, centered: centered) }
    }

    subscript(type: PieceType) -> BlockFill { fills[type.rawValue - 1] }
}

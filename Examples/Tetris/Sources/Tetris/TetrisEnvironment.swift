//
//  TetrisEnvironment.swift
//  Tetris
//
//  The layers and the game, handed down to the views that show them. The
//  defaults draw an empty board; the app sets its engine's in front of
//  everything (`TetrisRoot`).
//

import NucleantUI

private struct TetrisBackgroundKey: @MainActor EnvironmentKey {
    @MainActor static let defaultValue = BackgroundLayer(game: TetrisGame())
}

private struct TetrisPiecesKey: @MainActor EnvironmentKey {
    @MainActor static let defaultValue = PiecesLayer(game: TetrisGame())
}

private struct TetrisActiveKey: @MainActor EnvironmentKey {
    @MainActor static let defaultValue = ActiveLayer(game: TetrisGame(), debris: DebrisWorld())
}

private struct TetrisInfoKey: @MainActor EnvironmentKey {
    @MainActor static let defaultValue = TetrisGame()
}

@MainActor
extension EnvironmentValues {
    /// The layer behind the board: the sky and the ghost piece.
    var tetrisBackground: BackgroundLayer {
        get { self[TetrisBackgroundKey.self] }
        set { self[TetrisBackgroundKey.self] = newValue }
    }

    /// The board and its locked blocks.
    var tetrisPieces: PiecesLayer {
        get { self[TetrisPiecesKey.self] }
        set { self[TetrisPiecesKey.self] = newValue }
    }

    /// The falling piece and the debris.
    var tetrisActive: ActiveLayer {
        get { self[TetrisActiveKey.self] }
        set { self[TetrisActiveKey.self] = newValue }
    }

    /// The game itself: its scores and pieces, for the HUD, and its moves,
    /// for the keys.
    var tetrisInfo: TetrisGame {
        get { self[TetrisInfoKey.self] }
        set { self[TetrisInfoKey.self] = newValue }
    }
}

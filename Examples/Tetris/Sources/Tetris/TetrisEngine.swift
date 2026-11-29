//
//  TetrisEngine.swift
//  Tetris
//
//  Holds the two halves together and drives them: the game and its debris
//  on one side, the Skia layers that draw them on the other. A display
//  sync callback ticks both each frame; the layers draw again on their own,
//  as what they read changes.
//

import NucleantSync

@MainActor
final class TetrisEngine {
    let game = TetrisGame()
    let debris = DebrisWorld()

    let background: BackgroundLayer
    let pieces: PiecesLayer
    let active: ActiveLayer

    private var tickCallback: Int?

    init() {
        background = BackgroundLayer(game: game)
        pieces = PiecesLayer(game: game)
        active = ActiveLayer(game: game, debris: debris)

        let debris = self.debris
        game.onLinesCleared = { cells in
            debris.burst(cells, rowOffset: TetrisGame.spawnRows)
        }
        game.onRestart = {
            debris.clear()
        }
    }

    /// Ticks the game each frame of the display, at its own rate.
    func start() {
        guard tickCallback == nil else { return }
        tickCallback = DisplaySync.newCallback(fps: DisplaySync.maxFPS) { [weak self] dt in
            self?.tick(dt)
        }
    }

    func stop() {
        guard let tickCallback else { return }
        DisplaySync.destroyCallback(fps: DisplaySync.maxFPS, index: tickCallback)
        self.tickCallback = nil
    }

    func tick(_ dt: Double) {
        // A stall is not to be caught up on at once.
        let dt = min(dt, 0.05)
        debris.advance(dt)
        game.tick(dt)
    }
}

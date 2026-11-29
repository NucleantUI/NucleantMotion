//
//  TetrisApp.swift
//  Tetris
//
//  Tetris whose cleared lines burst into debris.
//
//  * The game (`TetrisGame`) is the rules alone, an `@Observable` model.
//  * The debris (`DebrisWorld`) is a NucleantMotion space in board units:
//    every cell of a cleared line becomes a block thrown up and out, which
//    tumbles, bounces off the walls, the floor and the other blocks, and
//    fades.
//  * Each is drawn by its own Skia layer (`Layers.swift`), a
//    `SkiaRenderContext` on a `SkiaCanvasView`. What a layer draws with is
//    built once in cell units, from custom classes on NucleantSkia's
//    protocols (`Blocks.swift`); a block is only ever moved there by the
//    canvas matrix, and the debris by each body's own transform.
//  * A layer reads what it shows from the models, so observation draws it
//    again when that changes; `DisplaySync` ticks the game and the debris
//    once a frame.
//
//  ← → move, ↑ or X turns, Z turns back, ↓ drops softly, Space starts and
//  drops, C holds.
//

import NucleantUI

/// Owns the engine and sets its layers and game in front of everything.
@View
struct TetrisRoot {
    @State private var engine = TetrisEngine()

    var body: some View {
        TetrisGameView()
            .environment(\.tetrisBackground, engine.background)
            .environment(\.tetrisPieces, engine.pieces)
            .environment(\.tetrisActive, engine.active)
            .environment(\.tetrisInfo, engine.game)
            .onAppear { engine.start() }
            .onDisappear { engine.stop() }
    }
}

@main
struct TetrisApp: NucleantApp {
    var body: some Scene {
        WindowGroup("Tetris") {
            TetrisRoot()
        }
        .defaultSize(width: 900, height: 800)
    }
}

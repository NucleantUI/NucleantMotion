// swift-tools-version: 6.3

import PackageDescription

// Tetris whose cleared lines burst into debris: the debris is a
// NucleantMotion space, everything is drawn with the Skia API through
// NucleantUI's SkiaCanvasView, and the game is ticked by NucleantApplication's
// DisplaySync.
//
// NucleantMotion is the enclosing checkout; the rest are their releases.
let package = Package(
    name: "Tetris",
    platforms: [.macOS(.v14), .iOS(.v17)],
    dependencies: [
        .package(path: "../.."),
        .package(url: "https://github.com/NucleantUI/NucleantUI.git", .upToNextMinor(from: "0.3.15")),
        .package(url: "https://github.com/NucleantUI/NucleantSkia.git", .upToNextMinor(from: "0.1.0")),
        .package(url: "https://github.com/NucleantUI/NucleantApplication.git", .upToNextMinor(from: "0.1.8")),
    ],
    targets: [
        .executableTarget(
            name: "Tetris",
            dependencies: [
                .product(name: "NucleantMotion", package: "NucleantMotion"),
                .product(name: "NucleantUI", package: "NucleantUI"),
                .product(name: "NucleantSkia", package: "NucleantSkia"),
                .product(name: "NucleantSync", package: "NucleantApplication"),
            ]
        ),
        .testTarget(
            name: "TetrisTests",
            dependencies: ["Tetris"]
        ),
    ]
)

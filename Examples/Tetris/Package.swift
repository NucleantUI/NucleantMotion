// swift-tools-version: 6.3

import Foundation
import PackageDescription

// Tetris whose cleared lines burst into debris: the debris is a
// NucleantMotion space, everything is drawn with the Skia API through
// NucleantUI's SkiaCanvasView, and the game is ticked by NucleantApplication's
// DisplaySync.
//
// NucleantMotion comes from the enclosing checkout. Under
// `NUCLEANT_LOCAL_DEV=1` NucleantUI, NucleantSkia and NucleantApplication are
// the sibling checkouts, as NucleantUI takes them itself then; otherwise
// GitHub's.
let localDev = ["1", "true", "yes"].contains(
    (ProcessInfo.processInfo.environment["NUCLEANT_LOCAL_DEV"] ?? "").lowercased()
)

let package = Package(
    name: "Tetris",
    platforms: [.macOS(.v14), .iOS(.v17)],
    dependencies: [
        .package(path: "../.."),
        localDev
            ? .package(path: "../../../NucleantUI")
            : .package(url: "https://github.com/NucleantUI/NucleantUI.git", branch: "master"),
        localDev
            ? .package(path: "../../../NucleantSkia")
            : .package(url: "https://github.com/NucleantUI/NucleantSkia.git", .upToNextMinor(from: "0.1.0")),
        localDev
            ? .package(path: "../../../NucleantApplication")
            : .package(url: "https://github.com/NucleantUI/NucleantApplication.git", .upToNextMinor(from: "0.1.8")),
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

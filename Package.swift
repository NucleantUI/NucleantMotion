// swift-tools-version: 6.3

import Foundation
import PackageDescription

/// Build against the sibling `../NucleantSIMD` checkout or its release on
/// GitHub.
///
/// GitHub unless `NUCLEANT_LOCAL_DEV=1` is in the environment: the sibling
/// checkout is used only when that turns it on, never just because it is
/// there. Every Nucleant package reads the same variable, so one setting
/// covers the whole chain.
let localDev = ["1", "true", "yes"].contains(
    (ProcessInfo.processInfo.environment["NUCLEANT_LOCAL_DEV"] ?? "").lowercased()
)

let package = Package(
    name: "NucleantMotion",
    platforms: [
        .macOS(.v14),
        .iOS(.v17),
    ],
    products: [
        // `import NucleantMotion`: 2D rigid body physics, generic over the
        // number it runs in (`Space<Float>`, `Space<Double>`).
        .library(
            name: "NucleantMotion",
            targets: ["NucleantMotion"]
        ),
    ],
    dependencies: [
        localDev
            ? .package(path: "../NucleantSIMD")
            : .package(url: "https://github.com/NucleantUI/NucleantSIMD.git", .upToNextMinor(from: "0.0.1")),
    ],
    targets: [
        .target(
            name: "NucleantMotion",
            dependencies: [
                .product(name: "NucleantSIMD", package: "NucleantSIMD"),
            ]
        ),
        .testTarget(
            name: "NucleantMotionTests",
            dependencies: ["NucleantMotion"]
        ),
    ],
    swiftLanguageModes: [.v6]
)

// swift-tools-version: 6.3

import PackageDescription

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
        .package(url: "https://github.com/NucleantUI/NucleantSIMD.git", .upToNextMinor(from: "0.0.1")),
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

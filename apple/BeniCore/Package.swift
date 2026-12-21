// swift-tools-version: 5.10
import PackageDescription

let package = Package(
    name: "BeniCore",
    platforms: [.macOS(.v14), .visionOS("2.0"), .iOS(.v17)],
    products: [.library(name: "BeniCore", targets: ["BeniCore"])],
    targets: [
        .target(name: "BeniCore"),
        .testTarget(name: "BeniCoreTests", dependencies: ["BeniCore"]),
    ]
)

// swift-tools-version: 5.9
import PackageDescription

let package = Package(
    name: "RoomScanRecorder",
    platforms: [
        .macOS(.v13),
        .iOS(.v16)
    ],
    products: [
        .library(
            name: "RoomScanRecorderCore",
            targets: ["RoomScanRecorderCore"]
        ),
        .executable(
            name: "RoomScanRecorderTests",
            targets: ["RoomScanRecorderTests"]
        )
    ],
    targets: [
        .target(
            name: "RoomScanRecorderCore",
            dependencies: []
        ),
        .executableTarget(
            name: "RoomScanRecorderTests",
            dependencies: ["RoomScanRecorderCore"]
        )
    ]
)

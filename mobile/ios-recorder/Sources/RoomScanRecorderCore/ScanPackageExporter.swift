import Foundation
import zlib

public enum CaptureMode: String, Codable {
    case lidar = "lidar"
    case rgbPose = "rgb_pose"
}

public struct SourceDeviceProvenance: Codable {
    public var source: String
    public var os: String
    public var app_version: String

    public init(source: String, os: String, appVersion: String) {
        self.source = source
        self.os = os
        self.app_version = appVersion
    }
}

public struct SyntheticProvenance: Codable {
    public var generator: String
    public var purpose: String?
    public var is_synthetic: Bool

    public init(generator: String, purpose: String? = nil, isSynthetic: Bool = true) {
        self.generator = generator
        self.purpose = purpose
        self.is_synthetic = isSynthetic
    }
}

public struct SourceProvenance: Codable {
    public var type: String // "real_device", "dataset_adapter", or "synthetic_generator"
    public var device: SourceDeviceProvenance?
    public var dataset_provenance: [String: AnyCodable]?
    public var synthetic_provenance: SyntheticProvenance?

    public init(
        type: String,
        device: SourceDeviceProvenance? = nil,
        datasetProvenance: [String: AnyCodable]? = nil,
        syntheticProvenance: SyntheticProvenance? = nil
    ) {
        self.type = type
        self.device = device
        self.dataset_provenance = datasetProvenance
        self.synthetic_provenance = syntheticProvenance
    }
}

public struct ScanPackageCapabilities: Codable {
    public var has_rgb: Bool
    public var has_depth: Bool
    public var has_pose: Bool
    public var has_imu: Bool
    public var has_video: Bool

    public init(hasRGB: Bool = true, hasDepth: Bool = true, hasPose: Bool = true, hasIMU: Bool = false, hasVideo: Bool = false) {
        self.has_rgb = hasRGB
        self.has_depth = hasDepth
        self.has_pose = hasPose
        self.has_imu = hasIMU
        self.has_video = hasVideo
    }
}

public struct ScanPackageCoordinateSystem: Codable {
    public var world_frame: String
    public var camera_frame: String
    public var pose_convention: String

    public init(
        worldFrame: String = "right_handed_z_up_gravity_aligned",
        cameraFrame: String = "pinhole_opencv_x_right_y_down_z_forward",
        poseConvention: String = "camera_to_world_4x4_rigid"
    ) {
        self.world_frame = worldFrame
        self.camera_frame = cameraFrame
        self.pose_convention = poseConvention
    }
}

public struct ScanPackageUnits: Codable {
    public var spatial_coordinates: String
    public var depth_values: String
    public var timestamps: String

    public init(spatialCoordinates: String = "meters", depthValues: String = "millimeters", timestamps: String = "seconds") {
        self.spatial_coordinates = spatialCoordinates
        self.depth_values = depthValues
        self.timestamps = timestamps
    }
}

public struct ScanPackageSynchronization: Codable {
    public var clock_type: String
    public var max_allowed_timestamp_diff_sec: Double

    public init(clockType: String = "monotonic_capture_session", maxAllowedTimestampDiffSec: Double = 0.05) {
        self.clock_type = clockType
        self.max_allowed_timestamp_diff_sec = maxAllowedTimestampDiffSec
    }
}

public struct ScanPackageDepthSpecification: Codable {
    public var depth_type: String
    public var depth_format: String
    public var depth_scale: Double
    public var invalid_depth_value: Int
    public var min_valid_depth_m: Double
    public var max_valid_depth_m: Double
    public var depth_registration: String

    public init(
        depthType: String = "axial_z",
        depthFormat: String = "uint16_mm",
        depthScale: Double = 1000.0,
        invalidDepthValue: Int = 0,
        minValidDepthM: Double = 0.1,
        maxValidDepthM: Double = 5.0,
        depthRegistration: String = "aligned_to_rgb"
    ) {
        self.depth_type = depthType
        self.depth_format = depthFormat
        self.depth_scale = depthScale
        self.invalid_depth_value = invalidDepthValue
        self.min_valid_depth_m = minValidDepthM
        self.max_valid_depth_m = maxValidDepthM
        self.depth_registration = depthRegistration
    }
}

public struct ScanPackageVideo: Codable {
    public var video_path: String
    public var codec: String
    public var duration_sec: Double
    public var fps: Double
    public var start_session_pts_sec: Double?
    public var timescale: Int?

    public init(
        videoPath: String,
        codec: String = "h264",
        durationSec: Double,
        fps: Double,
        startSessionPtsSec: Double? = nil,
        timescale: Int? = nil
    ) {
        self.video_path = videoPath
        self.codec = codec
        self.duration_sec = durationSec
        self.fps = fps
        self.start_session_pts_sec = startSessionPtsSec
        self.timescale = timescale
    }
}

public struct ScanPackageFrameEntry: Codable {
    public var frame_id: String
    public var timestamp: Double
    public var rgb_path: String
    public var depth_path: String?
    public var sha256: String?
    public var intrinsics: CameraIntrinsics
    public var pose_c2w: [[Double]]
    public var tracking_quality: String
    public var sensor_sync: SensorSyncEvidence
    public var video_pts_sec: Double?

    public init(
        frameId: String,
        timestamp: Double,
        rgbPath: String,
        depthPath: String? = nil,
        sha256: String? = nil,
        intrinsics: CameraIntrinsics,
        poseC2W: Matrix4x4,
        trackingQuality: String = "normal",
        sensorSync: SensorSyncEvidence,
        videoPtsSec: Double? = nil
    ) {
        self.frame_id = frameId
        self.timestamp = timestamp
        self.rgb_path = rgbPath
        self.depth_path = depthPath
        self.sha256 = sha256
        self.intrinsics = intrinsics
        self.pose_c2w = poseC2W.to2DArray()
        self.tracking_quality = trackingQuality
        self.sensor_sync = sensorSync
        self.video_pts_sec = videoPtsSec
    }
}

public struct ScanPackageManifest: Codable {
    public var version: String
    public var scan_id: String
    public var scene_id: String?
    public var created_at: String
    public var profile: String
    public var source: SourceProvenance
    public var capabilities: ScanPackageCapabilities
    public var coordinate_system: ScanPackageCoordinateSystem
    public var units: ScanPackageUnits
    public var synchronization: ScanPackageSynchronization
    public var depth_specification: ScanPackageDepthSpecification?
    public var video: ScanPackageVideo?
    public var frames: [ScanPackageFrameEntry]

    public init(
        scanId: String,
        sceneId: String? = nil,
        createdAt: String,
        profile: String = "synchronized_rgbd_pose_v1",
        source: SourceProvenance,
        capabilities: ScanPackageCapabilities = ScanPackageCapabilities(),
        synchronization: ScanPackageSynchronization = ScanPackageSynchronization(),
        depthSpecification: ScanPackageDepthSpecification? = ScanPackageDepthSpecification(),
        video: ScanPackageVideo? = nil,
        frames: [ScanPackageFrameEntry]
    ) {
        self.version = "1.0.0"
        self.scan_id = scanId
        self.scene_id = sceneId
        self.created_at = createdAt
        self.profile = profile
        self.source = source
        self.capabilities = capabilities
        self.coordinate_system = ScanPackageCoordinateSystem()
        self.units = ScanPackageUnits()
        self.synchronization = synchronization
        self.depth_specification = depthSpecification
        self.video = video
        self.frames = frames
    }
}

/// Helper for Codable dictionary values
public struct AnyCodable: Codable {
    public let value: Any

    public init(_ value: Any) {
        self.value = value
    }

    public init(from decoder: Decoder) throws {
        let container = try decoder.singleValueContainer()
        if let b = try? container.decode(Bool.self) { value = b }
        else if let i = try? container.decode(Int.self) { value = i }
        else if let d = try? container.decode(Double.self) { value = d }
        else if let s = try? container.decode(String.self) { value = s }
        else { value = "" }
    }

    public func encode(to encoder: Encoder) throws {
        var container = encoder.singleValueContainer()
        if let b = value as? Bool { try container.encode(b) }
        else if let i = value as? Int { try container.encode(i) }
        else if let d = value as? Double { try container.encode(d) }
        else if let s = value as? String { try container.encode(s) }
    }
}

public enum ScanPackageExportError: Error, LocalizedError {
    case nonFiniteManifestValue(String)
    case invalidArchiveSource(String)
    case emptyArchive(String)

    public var errorDescription: String? {
        switch self {
        case .nonFiniteManifestValue(let msg),
             .invalidArchiveSource(let msg),
             .emptyArchive(let msg):
            return msg
        }
    }
}

/// Exporter that serializes and writes complete standardized RoomScan capture packages.
public struct ScanPackageExporter {

    /// Prepares directory hierarchy for incremental disk streaming.
    public static func initializePackageDirectory(at destinationURL: URL, includeDepth: Bool = true) throws {
        let fm = FileManager.default
        try fm.createDirectory(at: destinationURL, withIntermediateDirectories: true)
        let rgbDir = destinationURL.appendingPathComponent("rgb")
        try fm.createDirectory(at: rgbDir, withIntermediateDirectories: true)
        if includeDepth {
            let depthDir = destinationURL.appendingPathComponent("depth")
            try fm.createDirectory(at: depthDir, withIntermediateDirectories: true)
        }
    }

    /// Writes individual encoded RGB+Depth frame files directly to disk.
    public static func streamFrameToDisk(
        destinationURL: URL,
        rgbFileName: String,
        rgbData: Data,
        depthFileName: String,
        depthData: Data
    ) throws {
        let rgbFile = destinationURL.appendingPathComponent("rgb").appendingPathComponent(rgbFileName)
        let depthFile = destinationURL.appendingPathComponent("depth").appendingPathComponent(depthFileName)
        try rgbData.write(to: rgbFile)
        try depthData.write(to: depthFile)
    }

    /// Writes individual encoded RGB frame directly to disk (used in RGB+Pose mode without depth).
    public static func streamRGBFrameToDisk(
        destinationURL: URL,
        rgbFileName: String,
        rgbData: Data
    ) throws {
        let rgbFile = destinationURL.appendingPathComponent("rgb").appendingPathComponent(rgbFileName)
        try rgbData.write(to: rgbFile)
    }

    private static func validateFiniteManifest(_ manifest: ScanPackageManifest) throws {
        guard !manifest.frames.isEmpty else {
            throw ScanPackageExportError.nonFiniteManifestValue("Manifest không có khung hình nào.")
        }
        var prevTimestamp: Double?
        for frame in manifest.frames {
            guard frame.timestamp.isFinite else {
                throw ScanPackageExportError.nonFiniteManifestValue("timestamp không hợp lệ ở \(frame.frame_id)")
            }
            if let prev = prevTimestamp, frame.timestamp <= prev {
                throw ScanPackageExportError.nonFiniteManifestValue("timestamp không tăng nghiêm ngặt ở \(frame.frame_id)")
            }
            prevTimestamp = frame.timestamp

            let k = frame.intrinsics
            guard k.width > 0, k.height > 0,
                  k.fx.isFinite, k.fx > 0,
                  k.fy.isFinite, k.fy > 0,
                  k.cx.isFinite, k.cy.isFinite else {
                throw ScanPackageExportError.nonFiniteManifestValue("intrinsics không hợp lệ ở \(frame.frame_id)")
            }
            guard frame.pose_c2w.count == 4,
                  frame.pose_c2w.allSatisfy({ $0.count == 4 && $0.allSatisfy(\.isFinite) }) else {
                throw ScanPackageExportError.nonFiniteManifestValue("pose_c2w không hữu hạn ở \(frame.frame_id)")
            }
        }
    }

    /// Writes finalized manifest.json to disk.
    public static func writeManifest(
        manifest: ScanPackageManifest,
        to destinationURL: URL
    ) throws {
        try validateFiniteManifest(manifest)
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted, .sortedKeys]
        let manifestData = try encoder.encode(manifest)
        let manifestURL = destinationURL.appendingPathComponent("manifest.json")
        try manifestData.write(to: manifestURL)
    }

    /// Packs `manifest.json` and `rgb/*.png` from `packageDirectory` directly at the root of a PKZIP archive (`zipURL`)
    /// with zero parent directory wrapper, no temp files, no symlinks, and atomic replacement.
    public static func writeZipArchive(
        from packageDirectory: URL,
        to zipURL: URL,
        allowedTopLevelEntries: Set<String> = ["manifest.json", "rgb"]
    ) throws {
        let fm = FileManager.default
        let resolvedSource = packageDirectory.resolvingSymlinksInPath()
        var entries: [(relativePath: String, data: Data)] = []

        func collectFiles(in dir: URL, relativePrefix: String) throws {
            let children = try fm.contentsOfDirectory(
                at: dir,
                includingPropertiesForKeys: [.isRegularFileKey, .isDirectoryKey, .isSymbolicLinkKey],
                options: [.skipsHiddenFiles]
            ).sorted { $0.lastPathComponent < $1.lastPathComponent }

            for item in children {
                let name = item.lastPathComponent
                if name == ".DS_Store" || name.hasPrefix("._") || name.hasSuffix(".tmp") {
                    continue
                }
                if relativePrefix.isEmpty && !allowedTopLevelEntries.contains(name) {
                    continue
                }
                let values = try item.resourceValues(forKeys: [.isRegularFileKey, .isDirectoryKey, .isSymbolicLinkKey])
                if values.isSymbolicLink == true {
                    throw ScanPackageExportError.invalidArchiveSource("Không cho phép symlink trong gói ZIP: \(name)")
                }
                let relPath = relativePrefix.isEmpty ? name : "\(relativePrefix)/\(name)"
                if values.isDirectory == true {
                    try collectFiles(in: item, relativePrefix: relPath)
                } else if values.isRegularFile == true {
                    let data = try Data(contentsOf: item)
                    entries.append((relativePath: relPath, data: data))
                }
            }
        }

        try collectFiles(in: resolvedSource, relativePrefix: "")
        guard entries.contains(where: { $0.relativePath == "manifest.json" }) else {
            throw ScanPackageExportError.emptyArchive("Thiếu manifest.json khi đóng gói ZIP.")
        }
        guard entries.contains(where: { $0.relativePath.hasPrefix("rgb/") && $0.relativePath.hasSuffix(".png") }) else {
            throw ScanPackageExportError.emptyArchive("Thiếu ảnh rgb/*.png khi đóng gói ZIP.")
        }

        let archiveData = try buildStoredZipData(entries: entries)
        let parentDir = zipURL.deletingLastPathComponent()
        try fm.createDirectory(at: parentDir, withIntermediateDirectories: true)
        let tmpZipURL = parentDir.appendingPathComponent(".\(zipURL.lastPathComponent).tmp.\(UUID().uuidString)")
        try archiveData.write(to: tmpZipURL, options: [.atomic])
        if fm.fileExists(atPath: zipURL.path) {
            try fm.removeItem(at: zipURL)
        }
        try fm.moveItem(at: tmpZipURL, to: zipURL)
    }

    private static func buildStoredZipData(entries: [(relativePath: String, data: Data)]) throws -> Data {
        func appendUInt16(_ buffer: inout Data, _ value: UInt16) {
            var le = value.littleEndian
            withUnsafeBytes(of: &le) { buffer.append(contentsOf: $0) }
        }
        func appendUInt32(_ buffer: inout Data, _ value: UInt32) {
            var le = value.littleEndian
            withUnsafeBytes(of: &le) { buffer.append(contentsOf: $0) }
        }

        // Fixed MS-DOS timestamp (2026-01-01 00:00:00) for deterministic archives
        let dosTime: UInt16 = 0
        let dosDate: UInt16 = ((2026 - 1980) << 9) | (1 << 5) | 1

        var output = Data()
        var centralDirectory = Data()

        for entry in entries {
            let nameData = Data(entry.relativePath.utf8)
            let fileData = entry.data
            guard fileData.count <= Int(UInt32.max), output.count <= Int(UInt32.max) else {
                throw ScanPackageExportError.invalidArchiveSource("Gói ZIP vượt giới hạn kích thước PKZIP 32-bit.")
            }

            let crc: UInt32 = fileData.withUnsafeBytes { rawBuffer -> UInt32 in
                guard let base = rawBuffer.bindMemory(to: UInt8.self).baseAddress else { return 0 }
                return UInt32(zlib.crc32(0, base, UInt32(fileData.count)))
            }
            let localHeaderOffset = UInt32(output.count)
            let size32 = UInt32(fileData.count)
            let nameLen = UInt16(nameData.count)

            // Local File Header
            appendUInt32(&output, 0x04034b50)
            appendUInt16(&output, 20)     // version needed: 2.0
            appendUInt16(&output, 0x0800) // UTF-8 filename flag
            appendUInt16(&output, 0)      // compression: STORED
            appendUInt16(&output, dosTime)
            appendUInt16(&output, dosDate)
            appendUInt32(&output, crc)
            appendUInt32(&output, size32)
            appendUInt32(&output, size32)
            appendUInt16(&output, nameLen)
            appendUInt16(&output, 0)      // extra len
            output.append(nameData)
            output.append(fileData)

            // Central Directory Header
            appendUInt32(&centralDirectory, 0x02014b50)
            appendUInt16(&centralDirectory, 0x0314) // Unix + 2.0
            appendUInt16(&centralDirectory, 20)
            appendUInt16(&centralDirectory, 0x0800)
            appendUInt16(&centralDirectory, 0)
            appendUInt16(&centralDirectory, dosTime)
            appendUInt16(&centralDirectory, dosDate)
            appendUInt32(&centralDirectory, crc)
            appendUInt32(&centralDirectory, size32)
            appendUInt32(&centralDirectory, size32)
            appendUInt16(&centralDirectory, nameLen)
            appendUInt16(&centralDirectory, 0)      // extra len
            appendUInt16(&centralDirectory, 0)      // comment len
            appendUInt16(&centralDirectory, 0)      // disk start
            appendUInt16(&centralDirectory, 0)      // internal attrs
            appendUInt32(&centralDirectory, 0o100644 << 16) // external attrs: regular file
            appendUInt32(&centralDirectory, localHeaderOffset)
            centralDirectory.append(nameData)
        }

        let cdOffset = UInt32(output.count)
        let cdSize = UInt32(centralDirectory.count)
        let entryCount = UInt16(entries.count)
        output.append(centralDirectory)

        // End of Central Directory Record
        appendUInt32(&output, 0x06054b50)
        appendUInt16(&output, 0)
        appendUInt16(&output, 0)
        appendUInt16(&output, entryCount)
        appendUInt16(&output, entryCount)
        appendUInt32(&output, cdSize)
        appendUInt32(&output, cdOffset)
        appendUInt16(&output, 0)
        return output
    }

    /// Exports a self-contained RoomScan capture package to destinationURL in batch mode.
    public static func exportPackage(
        manifest: ScanPackageManifest,
        frameRGBData: [String: Data],
        frameDepthData: [String: Data],
        to destinationURL: URL
    ) throws {
        try initializePackageDirectory(at: destinationURL)

        let rgbDir = destinationURL.appendingPathComponent("rgb")
        let depthDir = destinationURL.appendingPathComponent("depth")

        // Write RGB frames
        for (filename, data) in frameRGBData {
            let fileURL = rgbDir.appendingPathComponent(filename)
            try data.write(to: fileURL)
        }

        // Write Depth frames
        for (filename, data) in frameDepthData {
            let fileURL = depthDir.appendingPathComponent(filename)
            try data.write(to: fileURL)
        }

        // Write manifest.json
        try writeManifest(manifest: manifest, to: destinationURL)
    }
}

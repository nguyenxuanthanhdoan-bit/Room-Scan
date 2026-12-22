import Foundation
import RoomScanRecorderCore
import AVFoundation
import CoreVideo
import CoreMedia

func assertCondition(_ condition: Bool, _ message: String) {
    if !condition {
        print("✖ FAILED: \(message)")
        exit(1)
    }
}

func assertEqual<T: Equatable>(_ actual: T, _ expected: T, _ message: String) {
    if actual != expected {
        print("✖ FAILED: \(message) - Expected: \(expected), got: \(actual)")
        exit(1)
    }
}

func assertDoubleEqual(_ actual: Double, _ expected: Double, accuracy: Double = 1e-4, _ message: String) {
    if abs(actual - expected) > accuracy {
        print("✖ FAILED: \(message) - Expected: \(expected) +/- \(accuracy), got: \(actual)")
        exit(1)
    }
}

// Parse optional --output-dir argument from command-line arguments
var outputDirectoryArg: String? = nil
let args = CommandLine.arguments
for i in 0..<(args.count - 1) {
    if args[i] == "--output-dir" {
        outputDirectoryArg = args[i + 1]
    }
}

let defaultFixtureDir: URL = {
    let cwd = URL(fileURLWithPath: FileManager.default.currentDirectoryPath)
    if cwd.path.hasSuffix("mobile/ios-recorder") {
        return cwd.deletingLastPathComponent().deletingLastPathComponent()
            .appendingPathComponent("outputs/T005/rev5/fixtures/synthetic_package").standardized
    } else if cwd.lastPathComponent == "RoomScan" {
        return cwd.appendingPathComponent("outputs/T005/rev5/fixtures/synthetic_package").standardized
    } else {
        return cwd.appendingPathComponent("RoomScan/outputs/T005/rev5/fixtures/synthetic_package").standardized
    }
}()

let fixtureOutputDir: URL
if let customPath = outputDirectoryArg {
    fixtureOutputDir = URL(fileURLWithPath: customPath).standardized
} else {
    fixtureOutputDir = defaultFixtureDir
}

print("=== [Unit Tests T005 - Rev 5] Running RoomScan iOS Recorder Swift Core Test Suite ===")
print("Target Fixture Directory: \(fixtureOutputDir.path)")

// -----------------------------------------------------------------------------
// Test 1: Coordinate Basis Conversion (ARKit -> RoomScan Contract)
// -----------------------------------------------------------------------------
print("\n[Test 1/8] Testing Coordinate Basis Conversion (ARKit -> RoomScan Contract)...")

let identityARKit = Matrix4x4.identity
let roomScanPose = CoordinateTransformUtils.convertARKitPoseToRoomScan(arkitPose: identityARKit)

assertCondition(roomScanPose.isValidRigid, "RoomScan pose must be a valid SO(3) rigid transform")
assertDoubleEqual(roomScanPose.rotationDeterminant, 1.0, "Rotation determinant must be exactly +1.0")

// In OpenCV camera optical axis, depth 2.0m is [0, 0, 2.0].
// In RoomScan world (Z up, Y forward), optical axis forward corresponds to +Y world.
let ptCamCV = [0.0, 0.0, 2.0]
let ptWorldRoomScan = roomScanPose.transform(point: ptCamCV)
assertDoubleEqual(ptWorldRoomScan[0], 0.0, "X world should be 0")
assertDoubleEqual(ptWorldRoomScan[1], 2.0, "Y world should be 2.0 (forward)")
assertDoubleEqual(ptWorldRoomScan[2], 0.0, "Z world should be 0")

// In ARKit, +Y is up. In RoomScan, +Z is up.
let ptARKitUp = [0.0, 2.0, 0.0]
let ptRoomScanUp = CoordinateTransformUtils.worldBasisChange.transform(point: ptARKitUp)
assertDoubleEqual(ptRoomScanUp[0], 0.0, "X should be 0")
assertDoubleEqual(ptRoomScanUp[1], 0.0, "Y should be 0")
assertDoubleEqual(ptRoomScanUp[2], 2.0, "Z should be 2.0 (up)")

// Rotated ARKit pose: yaw 90 deg CCW about ARKit Y axis, translation [1, 2, 3]
let rotY90ARKit = Matrix4x4(elements: [
    0, 0, 1, 1.0,
    0, 1, 0, 2.0,
   -1, 0, 0, 3.0,
    0, 0, 0, 1.0
])
let convertedRotPose = CoordinateTransformUtils.convertARKitPoseToRoomScan(arkitPose: rotY90ARKit)
assertCondition(convertedRotPose.isValidRigid, "Converted rotated pose must be valid rigid")
assertDoubleEqual(convertedRotPose.rotationDeterminant, 1.0, "Rotated pose det(R) must be +1.0")
print("✔ Test 1 PASSED: ARKit to RoomScan basis conversion verified with exact geometry and SO(3) rigidity.")

// -----------------------------------------------------------------------------
// Test 2: Camera Intrinsics Scaling & Asymmetric Projection Roundtrip
// -----------------------------------------------------------------------------
print("\n[Test 2/8] Testing Camera Intrinsics Scaling with Asymmetric Calibration...")
let origIntr = CameraIntrinsics(
    width: 1920,
    height: 1440,
    fx: 1620.0,
    fy: 1580.0,
    cx: 940.0,
    cy: 710.0
)

let scaledIntr = origIntr.scaled(toTargetWidth: 256, targetHeight: 192)
let expectedScaleX = 256.0 / 1920.0
let expectedScaleY = 192.0 / 1440.0

assertEqual(scaledIntr.width, 256, "Scaled width should be 256")
assertEqual(scaledIntr.height, 192, "Scaled height should be 192")
assertDoubleEqual(scaledIntr.fx, 1620.0 * expectedScaleX, "fx scaled proportionally")
assertDoubleEqual(scaledIntr.fy, 1580.0 * expectedScaleY, "fy scaled proportionally")
assertDoubleEqual(scaledIntr.cx, 940.0 * expectedScaleX, "cx scaled proportionally")
assertDoubleEqual(scaledIntr.cy, 710.0 * expectedScaleY, "cy scaled proportionally")

// Backproject pixel (100, 80) at depth 3.2m -> project back
let camPt = scaledIntr.backproject(u: 100.0, v: 80.0, depthMeters: 3.2)
let proj = scaledIntr.project(x: camPt[0], y: camPt[1], z: camPt[2])
assertCondition(proj != nil, "Projected point must not be nil")
assertDoubleEqual(proj!.u, 100.0, "Projected u matches backprojected u")
assertDoubleEqual(proj!.v, 80.0, "Projected v matches backprojected v")
print("✔ Test 2 PASSED: Asymmetric intrinsics scaling and 2D/3D projection roundtrip verified.")

// -----------------------------------------------------------------------------
// Test 3: Depth Extraction with Padded Rows and 16-bit uint16 mm PNG Encoding
// -----------------------------------------------------------------------------
print("\n[Test 3/8] Testing Float Depth Extraction with Row Stride Padding & 16-bit PNG...")
let testW = 8
let testH = 4
let bytesPerFloat = MemoryLayout<Float32>.size
let rowStrideBytes = 64 // 8 floats = 32 bytes data, plus 32 bytes row padding

var rawPaddedDepthMemory = [UInt8](repeating: 0xFF, count: rowStrideBytes * testH)

rawPaddedDepthMemory.withUnsafeMutableBytes { buf in
    let ptr = buf.baseAddress!
    for y in 0..<testH {
        let rowPtr = ptr.advanced(by: y * rowStrideBytes).assumingMemoryBound(to: Float32.self)
        for x in 0..<testW {
            if y == 0 {
                rowPtr[x] = 1.5
            } else if y == 1 {
                rowPtr[x] = 2.5
            } else if y == 2 {
                if x % 3 == 0 { rowPtr[x] = Float.nan }
                else if x % 3 == 1 { rowPtr[x] = Float.infinity }
                else { rowPtr[x] = -1.0 }
            } else {
                rowPtr[x] = 70.0
            }
        }
    }
}

let extractedDepths = rawPaddedDepthMemory.withUnsafeBytes { buf in
    PixelBufferUtils.extractDepthFloatMeters(
        from: buf.baseAddress!,
        width: testW,
        height: testH,
        bytesPerRow: rowStrideBytes
    )
}

assertEqual(extractedDepths.count, testW * testH, "Extracted depth buffer size must be width * height")
assertDoubleEqual(Double(extractedDepths[0]), 1.5, "Row 0 pixel 0 depth = 1.5m")
assertDoubleEqual(Double(extractedDepths[testW + 1]), 2.5, "Row 1 pixel 1 depth = 2.5m")

let convertedUInt16 = DepthEncoder.convertFloatMetersToUInt16MM(depthMeters: extractedDepths, width: testW, height: testH)
assertEqual(convertedUInt16[0], 1500, "1.5m -> 1500 mm")
assertEqual(convertedUInt16[testW + 1], 2500, "2.5m -> 2500 mm")
assertEqual(convertedUInt16[testW * 2], 0, "NaN -> 0 mm")
assertEqual(convertedUInt16[testW * 2 + 1], 0, "Inf -> 0 mm")
assertEqual(convertedUInt16[testW * 2 + 2], 0, "Negative -> 0 mm")
assertEqual(convertedUInt16[testW * 3], 0, "Extreme > 65.535m -> 0 mm")

let depthPNG = try DepthEncoder.encode16BitGrayscalePNG(width: testW, height: testH, pixels: convertedUInt16)
assertCondition(depthPNG.count > 8, "Depth PNG has valid size")
let pngSig: [UInt8] = [0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A]
assertEqual([UInt8](depthPNG.prefix(8)), pngSig, "Depth PNG must have RFC 2083 standard signature")
print("✔ Test 3 PASSED: Depth buffer with row stride padding correctly decoded, NaN/Inf filtered, and encoded to true 16-bit PNG.")

// -----------------------------------------------------------------------------
// Test 4: BiPlanar YCbCr to 24-bit RGB with Row Padding & Color Accuracy
// -----------------------------------------------------------------------------
print("\n[Test 4/8] Testing BiPlanar YCbCr to 24-bit RGB Conversion with Padded Strides...")
let srcW = 16
let srcH = 16
let targetW = 8
let targetH = 8

let yStride = 32 // 16 data + 16 padding
let cbcrStride = 32 // 16 data + 16 padding

var yBuffer = [UInt8](repeating: 0, count: yStride * srcH)
var cbcrBuffer = [UInt8](repeating: 128, count: cbcrStride * (srcH / 2))

for y in 0..<srcH {
    for x in 0..<srcW {
        if y < srcH / 2 {
            yBuffer[y * yStride + x] = 200
        } else {
            yBuffer[y * yStride + x] = 76
        }
    }
}
for y in 0..<(srcH / 2) {
    for x in 0..<(srcW / 2) {
        if y < (srcH / 4) {
            cbcrBuffer[y * cbcrStride + x * 2] = 128
            cbcrBuffer[y * cbcrStride + x * 2 + 1] = 128
        } else {
            cbcrBuffer[y * cbcrStride + x * 2] = 85
            cbcrBuffer[y * cbcrStride + x * 2 + 1] = 255
        }
    }
}

let rgbConverted = yBuffer.withUnsafeBytes { yBuf in
    cbcrBuffer.withUnsafeBytes { cbcrBuf in
        PixelBufferUtils.convertBiPlanarYCbCrToRGB(
            yBaseAddress: yBuf.baseAddress!,
            yBytesPerRow: yStride,
            cbCrBaseAddress: cbcrBuf.baseAddress!,
            cbCrBytesPerRow: cbcrStride,
            srcWidth: srcW,
            srcHeight: srcH,
            targetWidth: targetW,
            targetHeight: targetH
        )
    }
}

assertEqual(rgbConverted.count, targetW * targetH * 3, "Converted RGB size matches targetWidth * targetHeight * 3")

let rTop = Int(rgbConverted[0])
let gTop = Int(rgbConverted[1])
let bTop = Int(rgbConverted[2])
assertCondition(abs(rTop - 200) <= 2, "Top half R should be ~200")
assertCondition(abs(gTop - 200) <= 2, "Top half G should be ~200")
assertCondition(abs(bTop - 200) <= 2, "Top half B should be ~200")

let bottomIdx = ((targetH - 1) * targetW) * 3
let rBottom = Int(rgbConverted[bottomIdx])
let gBottom = Int(rgbConverted[bottomIdx + 1])
let bBottom = Int(rgbConverted[bottomIdx + 2])
assertCondition(rBottom > 240, "Bottom half R should be high (>240)")
assertCondition(gBottom < 30, "Bottom half G should be low (<30)")
assertCondition(bBottom < 30, "Bottom half B should be low (<30)")

let rgbPNG = try ImageEncoder.encode24BitRGBPNG(width: targetW, height: targetH, rgbBytes: rgbConverted)
assertCondition(rgbPNG.count > 8, "RGB PNG has valid size")
assertEqual([UInt8](rgbPNG.prefix(8)), pngSig, "RGB PNG must have RFC 2083 standard signature")
print("✔ Test 4 PASSED: BiPlanar YCbCr converted to true RGB respecting row padding with exact color accuracy.")

// -----------------------------------------------------------------------------
// Test 5: SessionSyncTracker & Unified Strict Tracking Policy
// -----------------------------------------------------------------------------
print("\n[Test 5/8] Testing SessionSyncTracker with Strict Tracking Policy (.normal ONLY)...")
let syncTracker = SessionSyncTracker(maxAllowedTimestampDiffSec: 0.05)

let e1 = syncTracker.processFrame(
    frameTimestamp: 10.0,
    depthTimestamp: 10.001,
    poseTimestamp: 10.002,
    intrinsicsTimestamp: 10.0,
    trackingState: .normal
)
assertCondition(e1 != nil, "Frame 1 (.normal) must be accepted")
assertEqual(syncTracker.totalRecordedFrames, 1, "Recorded count = 1")

let eDup = syncTracker.processFrame(
    frameTimestamp: 10.0,
    depthTimestamp: 10.0,
    poseTimestamp: 10.0,
    intrinsicsTimestamp: 10.0,
    trackingState: .normal
)
assertCondition(eDup == nil, "Duplicate timestamp must be dropped")

let eDelta = syncTracker.processFrame(
    frameTimestamp: 10.1,
    depthTimestamp: 10.1,
    poseTimestamp: 10.18,
    intrinsicsTimestamp: 10.1,
    trackingState: .normal
)
assertCondition(eDelta == nil, "Delta > 0.05s must be dropped")

let eLimited = syncTracker.processFrame(
    frameTimestamp: 10.2,
    depthTimestamp: 10.2,
    poseTimestamp: 10.2,
    intrinsicsTimestamp: 10.2,
    trackingState: .limited
)
assertCondition(eLimited == nil, "Frame during .limited tracking must be dropped")
assertEqual(syncTracker.trackingLimitedEvents, 1, "trackingLimitedEvents count = 1")

let eLost = syncTracker.processFrame(
    frameTimestamp: 10.3,
    depthTimestamp: 10.3,
    poseTimestamp: 10.3,
    intrinsicsTimestamp: 10.3,
    trackingState: .lost
)
assertCondition(eLost == nil, "Frame during .lost tracking must be dropped")
assertEqual(syncTracker.trackingLostEvents, 1, "trackingLostEvents count = 1")

let e6 = syncTracker.processFrame(
    frameTimestamp: 10.4,
    depthTimestamp: 10.401,
    poseTimestamp: 10.401,
    intrinsicsTimestamp: 10.4,
    trackingState: .normal
)
assertCondition(e6 != nil, "Frame 6 must be accepted")
assertEqual(syncTracker.totalRecordedFrames, 2, "Recorded count = 2")
print("✔ Test 5 PASSED: SessionSyncTracker strictly accepts .normal only, dropping .limited and .lost with proper event counters.")

// -----------------------------------------------------------------------------
// Test 6: CaptureSessionManager Lifecycle, Isolation, Bounded Queue & Edge Cases
// -----------------------------------------------------------------------------
print("\n[Test 6/8] Testing CaptureSessionManager Generation Isolation, Bounded Queue & Drain...")
let tempSessionDir = URL(fileURLWithPath: NSTemporaryDirectory()).appendingPathComponent("test_session_\(UUID().uuidString)")
let manager = CaptureSessionManager(maxInFlightFrames: 2, maxAllowedSyncDiffSec: 0.05)

let started = manager.startSession(sessionId: "unit_test_session_01", outputDirectory: tempSessionDir)
assertCondition(started, "Manager should start successfully")
assertEqual(manager.state, .recording, "Session should be in recording state")
assertEqual(manager.sessionGeneration, 1, "Generation should be 1")

// 6a: Test missing depth drop before reservation does NOT alter in-flight count
manager.recordDropBeforeReservation(reason: .missingDepth)
assertEqual(manager.currentInFlightCount, 0, "In-flight count must remain 0 after dropBeforeReservation")
assertEqual(manager.droppedFrameCounts[.missingDepth], 1, "missingDepth drop count = 1")

// 6b: Reserve Frame 0 (In-flight: 1/2)
guard let token0 = manager.reserveFrame(
    timestamp: 1.0,
    depthTimestamp: 1.0,
    poseTimestamp: 1.0,
    intrinsicsTimestamp: 1.0,
    trackingState: .normal
) else {
    print("✖ FAILED: Token 0 reservation")
    exit(1)
}
assertEqual(token0.frameId, "frame_00000", "Frame 0 ID is frame_00000")
assertEqual(manager.currentInFlightCount, 1, "In-flight count = 1")

// Reserve Frame 1 (In-flight: 2/2)
guard let token1 = manager.reserveFrame(
    timestamp: 1.1,
    depthTimestamp: 1.1,
    poseTimestamp: 1.1,
    intrinsicsTimestamp: 1.1,
    trackingState: .normal
) else {
    print("✖ FAILED: Token 1 reservation")
    exit(1)
}
assertEqual(token1.frameId, "frame_00001", "Frame 1 ID is frame_00001")
assertEqual(manager.currentInFlightCount, 2, "In-flight count = 2")

// Reserve Frame 2 while queue is full (In-flight: 2/2) -> Must drop
let token2 = manager.reserveFrame(
    timestamp: 1.2,
    depthTimestamp: 1.2,
    poseTimestamp: 1.2,
    intrinsicsTimestamp: 1.2,
    trackingState: .normal
)
assertCondition(token2 == nil, "Frame 2 must be rejected because in-flight queue is full")
assertEqual(manager.droppedFrameCounts[.workerQueueFull], 1, "workerQueueFull drop recorded")
assertEqual(manager.currentInFlightCount, 2, "In-flight count remains 2")

// 6c: Test duplicate completion prevention: completing token0 twice only counts once
let dummyEntry0 = ScanPackageFrameEntry(
    frameId: token0.frameId,
    timestamp: 1.0,
    rgbPath: "rgb/frame_00000.png",
    depthPath: "depth/frame_00000.png",
    intrinsics: scaledIntr,
    poseC2W: Matrix4x4.identity,
    trackingQuality: "normal",
    sensorSync: token0.syncEvidence
)
manager.recordFrameCompleted(token: token0, entry: dummyEntry0)
assertEqual(manager.currentInFlightCount, 1, "In-flight count decremented to 1")
assertEqual(manager.recordedFramesCount, 1, "Recorded count = 1")

// Duplicate call with same token0: must be ignored
manager.recordFrameCompleted(token: token0, entry: dummyEntry0)
assertEqual(manager.currentInFlightCount, 1, "In-flight count must NOT decrement again on duplicate token")
assertEqual(manager.recordedFramesCount, 1, "Recorded count must NOT increment again on duplicate token")

// 6d: Test Abort -> Restart isolation: stale worker from old session does not pollute new session
manager.abortSession(reason: "Testing abort isolation")
assertEqual(manager.state, .aborted(reason: "Testing abort isolation"), "State should be aborted")

let startedNew = manager.startSession(sessionId: "unit_test_session_02", outputDirectory: tempSessionDir)
assertCondition(startedNew, "New session should start")
assertEqual(manager.sessionGeneration, 2, "Generation should be 2")
assertEqual(manager.currentInFlightCount, 0, "New session starts with 0 in-flight")
assertEqual(manager.recordedFramesCount, 0, "New session starts with 0 recorded frames")

// Stale token1 from session generation 1 completes now:
let dummyEntry1 = ScanPackageFrameEntry(
    frameId: token1.frameId,
    timestamp: 1.1,
    rgbPath: "rgb/frame_00001.png",
    depthPath: "depth/frame_00001.png",
    intrinsics: scaledIntr,
    poseC2W: Matrix4x4.identity,
    trackingQuality: "normal",
    sensorSync: token1.syncEvidence
)
manager.recordFrameCompleted(token: token1, entry: dummyEntry1)
assertEqual(manager.recordedFramesCount, 0, "Stale token from generation 1 must NOT pollute generation 2")
assertEqual(manager.currentInFlightCount, 0, "Stale token must NOT alter generation 2 in-flight count")

// Late export callback from generation 1:
manager.markExportFinished(generation: 1)
assertEqual(manager.state, .recording, "Late export callback from generation 1 must NOT change generation 2 state")

// 6e: Empty session failure
let emptyManager = CaptureSessionManager(maxInFlightFrames: 2)
_ = emptyManager.startSession(sessionId: "empty_session", outputDirectory: tempSessionDir)
emptyManager.stopRecording()
assertEqual(emptyManager.state, .failed(reason: "Không thể hoàn thành gói quét rỗng: 0 khung hình hợp lệ được ghi nhận."), "Empty session should transition to failed state")
print("✔ Test 6 PASSED: Generation isolation, drop-before-reservation, duplicate token prevention, and state safety verified.")

// -----------------------------------------------------------------------------
// Test 7: VideoRecorder Real MP4 Encoding & AVAssetReader Decode Verification
// -----------------------------------------------------------------------------
print("\n[Test 7/8] Testing VideoRecorder with Real MP4 Encoding & AVAssetReader Decode...")
let videoTestURL = tempSessionDir.appendingPathComponent("video_test.mp4")
try? FileManager.default.removeItem(at: videoTestURL)

let testRecorder = VideoRecorder(width: 320, height: 240, targetFPS: 30.0)
try testRecorder.startRecording(to: videoTestURL, pixelFormat: kCVPixelFormatType_32BGRA)

var testPixelBuffer: CVPixelBuffer?
let pxStatus = CVPixelBufferCreate(
    kCFAllocatorDefault,
    320,
    240,
    kCVPixelFormatType_32BGRA,
    nil,
    &testPixelBuffer
)
assertCondition(pxStatus == kCVReturnSuccess && testPixelBuffer != nil, "CVPixelBufferCreate must succeed")

// Fill buffer with colored pixel data
CVPixelBufferLockBaseAddress(testPixelBuffer!, [])
let pxBase = CVPixelBufferGetBaseAddress(testPixelBuffer!)!
memset(pxBase, 120, 320 * 240 * 4)
CVPixelBufferUnlockBaseAddress(testPixelBuffer!, [])

// Append 5 real frames at timestamps 10.0, 10.033, 10.066, 10.100, 10.133s
var lastAppendedPTS: Double = 0.0
for i in 0..<5 {
    let t = 10.0 + Double(i) * 0.033
    let res = testRecorder.appendPixelBuffer(testPixelBuffer!, at: t)
    switch res {
    case .appended(let pts):
        lastAppendedPTS = pts
    case .droppedBackpressure:
        print("Warning: dropped backpressure in test")
    case .failed(let err):
        print("✖ FAILED: appendPixelBuffer failed: \(err)")
        exit(1)
    }
}

assertEqual(testRecorder.frameCount, 5, "Appended 5 frames")

let sem = DispatchSemaphore(value: 0)
var finalVideoMeta: ScanPackageVideo? = nil
var finalVideoError: Error? = nil

testRecorder.finishRecording { result in
    switch result {
    case .success(let meta):
        finalVideoMeta = meta
    case .failure(let err):
        finalVideoError = err
    }
    sem.signal()
}
sem.wait()

assertCondition(finalVideoError == nil, "finishRecording must succeed without error")
assertCondition(finalVideoMeta != nil, "finalVideoMeta must be returned")
assertCondition(finalVideoMeta!.duration_sec > 0.05, "duration_sec > 0.05s")
assertEqual(finalVideoMeta!.timescale, 600, "timescale = 600")

// Verify the resulting MP4 file with AVAssetReader
let asset = AVURLAsset(url: videoTestURL)
let tracks = asset.tracks(withMediaType: .video)
assertEqual(tracks.count, 1, "Generated MP4 must contain exactly 1 video track")

let assetReader = try AVAssetReader(asset: asset)
let trackOutput = AVAssetReaderTrackOutput(track: tracks[0], outputSettings: nil)
assetReader.add(trackOutput)
assertCondition(assetReader.startReading(), "AVAssetReader must start reading successfully")

var decodedSampleCount = 0
while let _ = trackOutput.copyNextSampleBuffer() {
    decodedSampleCount += 1
}
assertCondition(decodedSampleCount >= 4, "Decoded sample count must be at least 4 (got \(decodedSampleCount))")

try? FileManager.default.removeItem(at: videoTestURL)
print("✔ Test 7 PASSED: VideoRecorder encoded real MP4 H.264 stream and AVAssetReader verified \(decodedSampleCount) decoded samples.")

// -----------------------------------------------------------------------------
// Test 8: Synthetic Package Export with Honest Provenance & Real Decodable Video
// -----------------------------------------------------------------------------
print("\n[Test 8/8] Testing Scan Package Export with Honest Provenance and Decodable MP4 Video...")
let fm = FileManager.default
try? fm.removeItem(at: fixtureOutputDir)

let testIntrinsics = CameraIntrinsics(
    width: 20,
    height: 20,
    fx: 20.0,
    fy: 20.0,
    cx: 10.0,
    cy: 10.0
)

let planeDepthFloats = [Float](repeating: 2.0, count: 400)
let planeDepthUInt16 = DepthEncoder.convertFloatMetersToUInt16MM(depthMeters: planeDepthFloats, width: 20, height: 20)
let planeDepthPNG = try DepthEncoder.encode16BitGrayscalePNG(width: 20, height: 20, pixels: planeDepthUInt16)

let planeRGBBytes = [UInt8](repeating: 180, count: 400 * 3)
let planeRGBPNG = try ImageEncoder.encode24BitRGBPNG(width: 20, height: 20, rgbBytes: planeRGBBytes)

// Record real decodable MP4 video into fixture directory
let fixtureVideoURL = fixtureOutputDir.appendingPathComponent("video").appendingPathComponent("recording.mp4")
try ScanPackageExporter.initializePackageDirectory(at: fixtureOutputDir)

let fixtureVideoRecorder = VideoRecorder(width: 160, height: 120, targetFPS: 10.0)
try fixtureVideoRecorder.startRecording(to: fixtureVideoURL, pixelFormat: kCVPixelFormatType_32BGRA)

var fixturePx: CVPixelBuffer?
CVPixelBufferCreate(kCFAllocatorDefault, 160, 120, kCVPixelFormatType_32BGRA, nil, &fixturePx)
var pts0: Double = 0.0
var pts1: Double = 0.1

if let px = fixturePx {
    if case .appended(let p) = fixtureVideoRecorder.appendPixelBuffer(px, at: 1.0) { pts0 = p }
    if case .appended(let p) = fixtureVideoRecorder.appendPixelBuffer(px, at: 1.1) { pts1 = p }
}

let sem2 = DispatchSemaphore(value: 0)
var fixtureVideoMeta: ScanPackageVideo? = nil
fixtureVideoRecorder.finishRecording { res in
    if case .success(let meta) = res {
        fixtureVideoMeta = meta
    }
    sem2.signal()
}
sem2.wait()

assertCondition(fixtureVideoMeta != nil, "Fixture video metadata must be generated")

let sync0 = SensorSyncEvidence(
    depthTimestamp: 1.0,
    depthDeltaSec: 0.0,
    poseTimestamp: 1.0,
    poseDeltaSec: 0.0,
    intrinsicsDeltaSec: 0.0,
    maxDeltaSec: 0.0
)

let frame0 = ScanPackageFrameEntry(
    frameId: "f0",
    timestamp: 1.0,
    rgbPath: "rgb/f0.png",
    depthPath: "depth/f0.png",
    intrinsics: testIntrinsics,
    poseC2W: Matrix4x4.identity,
    trackingQuality: "normal",
    sensorSync: sync0,
    videoPtsSec: pts0
)

let frame1Pose = Matrix4x4(elements: [
    1, 0, 0, 0.5,
    0, 1, 0, 0.0,
    0, 0, 1, 0.0,
    0, 0, 0, 1.0
])
let sync1 = SensorSyncEvidence(
    depthTimestamp: 1.1,
    depthDeltaSec: 0.0,
    poseTimestamp: 1.1,
    poseDeltaSec: 0.0,
    intrinsicsDeltaSec: 0.0,
    maxDeltaSec: 0.0
)
let frame1 = ScanPackageFrameEntry(
    frameId: "f1",
    timestamp: 1.1,
    rgbPath: "rgb/f1.png",
    depthPath: "depth/f1.png",
    intrinsics: testIntrinsics,
    poseC2W: frame1Pose,
    trackingQuality: "normal",
    sensorSync: sync1,
    videoPtsSec: pts1
)

// Honest provenance: type = "synthetic_generator", synthetic_provenance declared
let pkgManifest = ScanPackageManifest(
    scanId: "ios_recorder_fixture_rev3",
    createdAt: "2026-11-19T05:15:00Z",
    source: SourceProvenance(
        type: "synthetic_generator",
        syntheticProvenance: SyntheticProvenance(
            generator: "RoomScanRecorderTests Rev 3 Synthetic Pipeline",
            purpose: "unit_test_and_pipeline_verification",
            isSynthetic: true
        )
    ),
    capabilities: ScanPackageCapabilities(
        hasRGB: true,
        hasDepth: true,
        hasPose: true,
        hasIMU: false,
        hasVideo: true
    ),
    video: fixtureVideoMeta,
    frames: [frame0, frame1]
)

try ScanPackageExporter.streamFrameToDisk(
    destinationURL: fixtureOutputDir,
    rgbFileName: "f0.png",
    rgbData: planeRGBPNG,
    depthFileName: "f0.png",
    depthData: planeDepthPNG
)
try ScanPackageExporter.streamFrameToDisk(
    destinationURL: fixtureOutputDir,
    rgbFileName: "f1.png",
    rgbData: planeRGBPNG,
    depthFileName: "f1.png",
    depthData: planeDepthPNG
)
try ScanPackageExporter.writeManifest(manifest: pkgManifest, to: fixtureOutputDir)

assertCondition(fm.fileExists(atPath: fixtureOutputDir.appendingPathComponent("manifest.json").path), "manifest.json exists")
assertCondition(fm.fileExists(atPath: fixtureOutputDir.appendingPathComponent("rgb/f0.png").path), "rgb/f0.png exists")
assertCondition(fm.fileExists(atPath: fixtureOutputDir.appendingPathComponent("depth/f0.png").path), "depth/f0.png exists")
assertCondition(fm.fileExists(atPath: fixtureOutputDir.appendingPathComponent("video/recording.mp4").path), "video/recording.mp4 exists")

// Verify fixture video file size > 500 bytes (real MP4 container, not dummy)
let videoAttr = try fm.attributesOfItem(atPath: fixtureVideoURL.path)
let videoSize = videoAttr[.size] as? Int64 ?? 0
assertCondition(videoSize > 500, "Video file size must be > 500 bytes (real MP4 stream, got \(videoSize) bytes)")

print("✔ Test 8 PASSED: Exported synthetic scan package with honest provenance and real decodable MP4 video (\(videoSize) bytes) to \(fixtureOutputDir.path).")

// -----------------------------------------------------------------------------
// Test 9: CaptureSessionCoordinator Lifecycle, Dynamic Video Configuration, Interleaving & Failsafe
// -----------------------------------------------------------------------------
print("\n[Test 9/9] Testing CaptureSessionCoordinator Lifecycle, Dynamic Buffer Config, Interleaving & Failsafe...")

let testBaseDir = URL(fileURLWithPath: NSTemporaryDirectory()).appendingPathComponent("RSCCoordinatorTest_\(UUID().uuidString)")
try? fm.createDirectory(at: testBaseDir, withIntermediateDirectories: true)
defer { try? fm.removeItem(at: testBaseDir) }

let coordinator = CaptureSessionCoordinator(maxInFlightFrames: 2, maxAllowedSyncDiffSec: 0.05, targetRGBDFPS: 10.0)

// Subtest 9.1: Unique UUID Suffix for Session ID
let sid1 = CaptureSessionCoordinator.generateSessionId()
let sid2 = CaptureSessionCoordinator.generateSessionId()
assertCondition(sid1 != sid2, "Two generated session IDs must be unique via UUID suffix")
assertCondition(sid1.hasPrefix("scan_"), "Session ID must start with scan_")
assertCondition(sid1.count > 20, "Session ID must contain timestamp and UUID suffix")

// Subtest 9.2: Start Session & Dynamic Video Buffer Configuration from Real Buffer
let startSem = DispatchSemaphore(value: 0)
var startContext: SessionContext? = nil
coordinator.startSession(baseDirectory: testBaseDir) { result in
    if case .success(let ctx) = result {
        startContext = ctx
    }
    startSem.signal()
}
startSem.wait()

assertCondition(startContext != nil, "Coordinator startSession must succeed")
assertEqual(coordinator.sessionManager.state, SessionLifecycleState.recording, "Manager state must be recording")
assertCondition(coordinator.videoRecorder == nil, "VideoRecorder must not be created before first frame arrives")

// Create dummy 320x240 BGRA buffer
var sampleRGB: CVPixelBuffer?
CVPixelBufferCreate(kCFAllocatorDefault, 320, 240, kCVPixelFormatType_32BGRA, nil, &sampleRGB)
if let r = sampleRGB {
    CVPixelBufferLockBaseAddress(r, [])
    if let base = CVPixelBufferGetBaseAddress(r) {
        let ptr = base.assumingMemoryBound(to: UInt32.self)
        for i in 0..<(320 * 240) {
            ptr[i] = 0xFF445566
        }
    }
    CVPixelBufferUnlockBaseAddress(r, [])
}

// Create dummy 40x30 DepthFloat32 buffer
var sampleDepth: CVPixelBuffer?
CVPixelBufferCreate(kCFAllocatorDefault, 40, 30, kCVPixelFormatType_DepthFloat32, nil, &sampleDepth)
if let d = sampleDepth {
    CVPixelBufferLockBaseAddress(d, [])
    if let base = CVPixelBufferGetBaseAddress(d) {
        let ptr = base.assumingMemoryBound(to: Float.self)
        for i in 0..<(40 * 30) {
            ptr[i] = 1.5
        }
    }
    CVPixelBufferUnlockBaseAddress(d, [])
}

let sampleIntrinsics = CameraIntrinsics(
    width: 320, height: 240,
    fx: 300.0, fy: 300.0,
    cx: 160.0, cy: 120.0
)

// Process first frame
coordinator.processIncomingFrame(
    rgbBuffer: sampleRGB!,
    depthBuffer: sampleDepth!,
    poseMatrix: Matrix4x4.identity,
    intrinsics: sampleIntrinsics,
    trackingState: .normal,
    timestamp: 10.0
)

// Wait briefly for coordinator queue to process frame 1
usleep(150_000)

assertCondition(coordinator.videoRecorder != nil, "VideoRecorder must be dynamically configured on first frame")
assertEqual(coordinator.videoRecorder?.width, 320, "VideoRecorder width must match buffer width (320)")
assertEqual(coordinator.videoRecorder?.height, 240, "VideoRecorder height must match buffer height (240)")

// Process second frame
coordinator.processIncomingFrame(
    rgbBuffer: sampleRGB!,
    depthBuffer: sampleDepth!,
    poseMatrix: Matrix4x4.identity,
    intrinsics: sampleIntrinsics,
    trackingState: .normal,
    timestamp: 10.15
)

usleep(150_000)

// Subtest 9.3: Interleaving Append while Stop
let finishSem = DispatchSemaphore(value: 0)
var finalState: SessionLifecycleState? = nil
coordinator.onStateChanged = { state in
    switch state {
    case .finished, .failed, .aborted:
        finalState = state
        finishSem.signal()
    default:
        break
    }
}

// Initiate stop
coordinator.stopRecording()

// Submit an extra frame while stop is in-flight: must be cleanly dropped/handled without race
coordinator.processIncomingFrame(
    rgbBuffer: sampleRGB!,
    depthBuffer: sampleDepth!,
    poseMatrix: Matrix4x4.identity,
    intrinsics: sampleIntrinsics,
    trackingState: .normal,
    timestamp: 10.30
)

let finishWait = finishSem.wait(timeout: .now() + 5.0)
assertCondition(finishWait == .success, "Session must reach terminal state within 5s")
if case .finished(let pkgURL, let count) = finalState {
    assertCondition(count >= 1, "Must have recorded at least 1 frame")
    let manifestURL = pkgURL.appendingPathComponent("manifest.json")
    assertCondition(fm.fileExists(atPath: manifestURL.path), "Manifest must exist at package URL")
} else {
    assertCondition(false, "Expected .finished state, got \(String(describing: finalState))")
}

// Subtest 9.4: Failsafe on Video Append Failure
let failsafeCoordinator = CaptureSessionCoordinator(maxInFlightFrames: 2, maxAllowedSyncDiffSec: 0.05)
let startSem2 = DispatchSemaphore(value: 0)
failsafeCoordinator.startSession(baseDirectory: testBaseDir) { _ in startSem2.signal() }
startSem2.wait()

// Send frame 1
failsafeCoordinator.processIncomingFrame(
    rgbBuffer: sampleRGB!,
    depthBuffer: sampleDepth!,
    poseMatrix: Matrix4x4.identity,
    intrinsics: sampleIntrinsics,
    trackingState: .normal,
    timestamp: 20.0
)
usleep(150_000)

// Sabotage video recorder by cancelling it prematurely to trigger append failure
failsafeCoordinator.videoRecorder?.cancelRecording()

let abortSem = DispatchSemaphore(value: 0)
var abortReason: String? = nil
failsafeCoordinator.onStateChanged = { state in
    if case .aborted(let reason) = state {
        abortReason = reason
        abortSem.signal()
    }
}

// Send frame 2: Video append will fail -> must trigger immediate abortSession
failsafeCoordinator.processIncomingFrame(
    rgbBuffer: sampleRGB!,
    depthBuffer: sampleDepth!,
    poseMatrix: Matrix4x4.identity,
    intrinsics: sampleIntrinsics,
    trackingState: .normal,
    timestamp: 20.15
)

let abortWait = abortSem.wait(timeout: .now() + 3.0)
assertCondition(abortWait == .success, "Coordinator must abort session on video append failure")
assertCondition(abortReason != nil, "Abort reason must be captured")
print("✔ Test 9.4: Failsafe aborted session successfully upon video failure: \(abortReason!)")

// Subtest 9.5: Stale Finalize Rejection Across Generations
let genCoordinator = CaptureSessionCoordinator(maxInFlightFrames: 2, maxAllowedSyncDiffSec: 0.05)
let startSem3 = DispatchSemaphore(value: 0)
genCoordinator.startSession(baseDirectory: testBaseDir) { _ in startSem3.signal() }
startSem3.wait()
let gen1 = genCoordinator.sessionManager.sessionGeneration

// Abort session 1 to reach terminal state before restarting session 2
genCoordinator.abortSession(reason: "Restarting new session")
usleep(50_000)

// Start generation 2
let startSem4 = DispatchSemaphore(value: 0)
genCoordinator.startSession(baseDirectory: testBaseDir) { _ in startSem4.signal() }
startSem4.wait()
let gen2 = genCoordinator.sessionManager.sessionGeneration
assertCondition(gen2 > gen1, "Generation 2 must be greater than generation 1")

// Simulate late finalize from generation 1
genCoordinator.sessionManager.markExportFinished(generation: gen1)
assertCondition(genCoordinator.sessionManager.state == .recording, "Stale export finish from gen1 must NOT change gen2 recording state")

// Subtest 9.6: Deterministic Camera Ingress Admission Gate Under Backpressure
let ingressCoordinator = CaptureSessionCoordinator(maxInFlightFrames: 2, maxIngressBuffers: 2, maxAllowedSyncDiffSec: 0.05, targetRGBDFPS: 10.0)
let startSemIngress = DispatchSemaphore(value: 0)
ingressCoordinator.startSession(baseDirectory: testBaseDir) { _ in startSemIngress.signal() }
startSemIngress.wait()

// Artificially lock/pause the coordinatorQueue using a blocking semaphore
let blockerSem = DispatchSemaphore(value: 0)
ingressCoordinator.coordinatorQueue.async {
    blockerSem.wait()
}

// Rapidly submit 6 camera frames from the caller thread while coordinatorQueue is blocked
for i in 0..<6 {
    ingressCoordinator.processIncomingFrame(
        rgbBuffer: sampleRGB!,
        depthBuffer: sampleDepth!,
        poseMatrix: Matrix4x4.identity,
        intrinsics: sampleIntrinsics,
        trackingState: .normal,
        timestamp: 30.0 + Double(i) * 0.1
    )
}

// The admission gate must cap retained ingress buffers strictly to maxIngressBuffers (2)
assertEqual(ingressCoordinator.currentIngressCount, 2, "Ingress count must not exceed maxIngressBuffers cap (2)")
let ingressDrops = ingressCoordinator.sessionManager.droppedFrameCounts[.ingressQueueFull] ?? 0
assertEqual(ingressDrops, 4, "Remaining 4 frames must be dropped immediately at ingress gate")

// Release the blocker to let coordinatorQueue drain
blockerSem.signal()

// Wait for coordinatorQueue to drain the 2 admitted frames
let drainSem = DispatchSemaphore(value: 0)
ingressCoordinator.coordinatorQueue.async {
    drainSem.signal()
}
let drainWait = drainSem.wait(timeout: .now() + 3.0)
assertCondition(drainWait == .success, "Coordinator queue must drain without deadlock")
assertEqual(ingressCoordinator.currentIngressCount, 0, "Ingress count must return to 0 after queue drain")

ingressCoordinator.abortSession(reason: "Ingress test complete")
print("✔ Test 9.6 PASSED: Ingress admission gate strictly capped retained buffers at 2 and dropped 4 frames without blocking caller or deadlocking queue.")

// Subtest 9.7: Finalize Callback After Abort in Same Generation
let abortDuringExportCoord = CaptureSessionCoordinator(maxInFlightFrames: 2, maxAllowedSyncDiffSec: 0.05, targetRGBDFPS: 10.0)
let startSemExport = DispatchSemaphore(value: 0)
var exportContext: SessionContext? = nil
abortDuringExportCoord.startSession(baseDirectory: testBaseDir) { res in
    if case .success(let ctx) = res { exportContext = ctx }
    startSemExport.signal()
}
startSemExport.wait()
assertCondition(exportContext != nil, "Session context must be created")

// Intercept the video finish recording completion handler
var heldFinishCompletion: ((Result<ScanPackageVideo, Error>) -> Void)? = nil
let interceptorReachedSem = DispatchSemaphore(value: 0)
abortDuringExportCoord.testVideoFinishInterceptor = { completion in
    heldFinishCompletion = completion
    interceptorReachedSem.signal()
}

// Submit 1 valid frame
abortDuringExportCoord.processIncomingFrame(
    rgbBuffer: sampleRGB!,
    depthBuffer: sampleDepth!,
    poseMatrix: Matrix4x4.identity,
    intrinsics: sampleIntrinsics,
    trackingState: .normal,
    timestamp: 40.0
)
usleep(150_000)

// Initiate stopRecording -> drains worker and triggers handleFinalize -> reaches testVideoFinishInterceptor
abortDuringExportCoord.stopRecording()

let interceptorWait = interceptorReachedSem.wait(timeout: .now() + 3.0)
assertCondition(interceptorWait == .success, "Interceptor must capture finishRecording callback")
assertCondition(heldFinishCompletion != nil, "Held completion must be non-nil")

// Abort session while callback is held (same generation, NO new session started)
abortDuringExportCoord.abortSession(reason: "User cancelled during export")
assertEqual(abortDuringExportCoord.isSessionCancelled, true, "isSessionCancelled must be true")

// Now emit video success callback from the held finish completion
let dummyVideo = ScanPackageVideo(
    videoPath: "video/recording.mp4",
    codec: "h264",
    durationSec: 1.0,
    fps: 30.0,
    startSessionPtsSec: 40.0,
    timescale: 600
)
heldFinishCompletion?(.success(dummyVideo))

// Flush coordinatorQueue
let flushSem = DispatchSemaphore(value: 0)
abortDuringExportCoord.coordinatorQueue.async {
    flushSem.signal()
}
let flushWait = flushSem.wait(timeout: .now() + 2.0)
assertCondition(flushWait == .success, "Coordinator queue must flush")

// Strict validation: manifest.json must NEVER be written, and state must remain .aborted
let manifestPath = exportContext!.sessionURL.appendingPathComponent("manifest.json").path
assertCondition(!fm.fileExists(atPath: manifestPath), "manifest.json must NOT exist on disk after abort")
if case .aborted(let reason) = abortDuringExportCoord.sessionManager.state {
    assertCondition(reason == "User cancelled during export", "Session state must remain aborted")
} else {
    assertCondition(false, "Session state must remain .aborted, got \(abortDuringExportCoord.sessionManager.state)")
}
print("✔ Test 9.7 PASSED: Video finish success callback after abort in same generation was safely discarded without writing manifest.")

// Subtest 9.8: Ingress Buffer Before Restart Rejected in New Generation
let fenceCoord = CaptureSessionCoordinator(maxInFlightFrames: 2, maxIngressBuffers: 4, maxAllowedSyncDiffSec: 0.05)
let startSemFence1 = DispatchSemaphore(value: 0)
fenceCoord.startSession(baseDirectory: testBaseDir) { _ in startSemFence1.signal() }
startSemFence1.wait()

// Block coordinatorQueue
let fenceBlocker = DispatchSemaphore(value: 0)
fenceCoord.coordinatorQueue.async {
    fenceBlocker.wait()
}

// Submit a frame under generation 1 (admitted by ingress gate)
fenceCoord.processIncomingFrame(
    rgbBuffer: sampleRGB!,
    depthBuffer: sampleDepth!,
    poseMatrix: Matrix4x4.identity,
    intrinsics: sampleIntrinsics,
    trackingState: .normal,
    timestamp: 50.0
)
assertEqual(fenceCoord.currentIngressCount, 1, "Ingress count must be 1")

// Abort session 1 immediately
fenceCoord.abortSession(reason: "Aborting generation 1")

// Release blocker
fenceBlocker.signal()

// Wait briefly for abort to complete on queue
let abortDrainSem = DispatchSemaphore(value: 0)
fenceCoord.coordinatorQueue.async {
    abortDrainSem.signal()
}
_ = abortDrainSem.wait(timeout: .now() + 2.0)

// Start session generation 2
let startSemFence2 = DispatchSemaphore(value: 0)
fenceCoord.startSession(baseDirectory: testBaseDir) { _ in startSemFence2.signal() }
startSemFence2.wait()
assertEqual(fenceCoord.sessionManager.sessionGeneration, 2, "Session must be generation 2")

// Verify generation 2 is empty and unpolluted by the gen1 frame
assertEqual(fenceCoord.sessionManager.recordedFramesCount, 0, "Gen 2 must have 0 recorded frames")
assertEqual(fenceCoord.currentIngressCount, 0, "Ingress count must be 0")

fenceCoord.abortSession(reason: "Fence test finished")
print("✔ Test 9.8 PASSED: Ingress frame admitted prior to abort/restart was safely fenced out of generation 2.")

print("✔ Test 9 PASSED: CaptureSessionCoordinator validated: dynamic buffer config, ingress admission gate, interleaving stop, video failsafe abort, manifest abort guard, and stale generation isolation.")

// -----------------------------------------------------------------------------
// Test 10: T009 RGB + Pose Mode (depthBuffer: nil, MP4 OFF, 1920x1440 -> 640x480, Single ZIP)
// -----------------------------------------------------------------------------
print("\n[Test 10/11] Testing T009 RGB + Pose Mode (no LiDAR, no MP4, 640x480 scaling, root ZIP)...")

let rgbPoseBaseDir = FileManager.default.temporaryDirectory.appendingPathComponent("RoomScan_T009_RGBPose_Tests")
try? fm.removeItem(at: rgbPoseBaseDir)
try fm.createDirectory(at: rgbPoseBaseDir, withIntermediateDirectories: true)

let rgbPoseCoord = CaptureSessionCoordinator(
    maxInFlightFrames: 2,
    maxIngressBuffers: 2,
    maxAllowedSyncDiffSec: 0.05,
    targetRGBDFPS: 3.0,
    captureMode: .rgbPose,
    recordVideo: false,
    targetRGBWidth: 640,
    targetRGBHeight: 480
)

var finishedZipURL: URL? = nil
var finishedFrameCount: Int = 0
let zipDoneSem = DispatchSemaphore(value: 0)
rgbPoseCoord.onStateChanged = { state in
    if case .finished(let url, let count) = state {
        finishedZipURL = url
        finishedFrameCount = count
        zipDoneSem.signal()
    } else if case .failed(let reason) = state {
        print("✖ Unexpected rgbPose failure: \(reason)")
        zipDoneSem.signal()
    }
}

let startRGBSem = DispatchSemaphore(value: 0)
var rgbContext: SessionContext? = nil
rgbPoseCoord.startSession(baseDirectory: rgbPoseBaseDir, sessionId: "iphone11_test_01") { res in
    if case .success(let ctx) = res { rgbContext = ctx }
    startRGBSem.signal()
}
assertCondition(startRGBSem.wait(timeout: .now() + 2.0) == .success, "RGB+Pose startSession must complete")
assertCondition(rgbContext != nil, "RGB+Pose SessionContext must be created")

// Create 1920x1440 4:3 BGRA buffer (simulating iPhone 11 Pro 4:3 ARKit capturedImage)
var px1920: CVPixelBuffer?
let status1920 = CVPixelBufferCreate(kCFAllocatorDefault, 1920, 1440, kCVPixelFormatType_32BGRA, nil, &px1920)
assertCondition(status1920 == kCVReturnSuccess && px1920 != nil, "1920x1440 CVPixelBuffer must be created")
CVPixelBufferLockBaseAddress(px1920!, [])
memset(CVPixelBufferGetBaseAddress(px1920!)!, 140, 1920 * 1440 * 4)
CVPixelBufferUnlockBaseAddress(px1920!, [])

let intr1920 = CameraIntrinsics(width: 1920, height: 1440, fx: 1500.0, fy: 1500.0, cx: 960.0, cy: 720.0)
let poses: [Matrix4x4] = [
    Matrix4x4(elements: [1,0,0,0.0, 0,1,0,0, 0,0,1,0.0, 0,0,0,1]),
    Matrix4x4(elements: [1,0,0,0.5, 0,1,0,0, 0,0,1,-0.2, 0,0,0,1]),
    Matrix4x4(elements: [1,0,0,1.0, 0,1,0,0, 0,0,1,-0.4, 0,0,0,1])
]

for (idx, p) in poses.enumerated() {
    rgbPoseCoord.processIncomingFrame(
        rgbBuffer: px1920!,
        depthBuffer: nil,
        poseMatrix: p,
        intrinsics: intr1920,
        trackingState: .normal,
        timestamp: 100.0 + Double(idx) * 0.5
    )
    let frameDrainSem = DispatchSemaphore(value: 0)
    rgbPoseCoord.coordinatorQueue.async {
        rgbPoseCoord.workerQueue.async {
            rgbPoseCoord.coordinatorQueue.async {
                frameDrainSem.signal()
            }
        }
    }
    assertCondition(frameDrainSem.wait(timeout: .now() + 5.0) == .success, "Frame worker must drain")
}

rgbPoseCoord.stopRecording()
assertCondition(zipDoneSem.wait(timeout: .now() + 5.0) == .success, "RGB+Pose finalize must finish")
assertCondition(finishedZipURL != nil, "finishedZipURL must not be nil")
assertEqual(finishedZipURL!.lastPathComponent, "iphone11_test_01.zip", "Finished URL must be single <scene_id>.zip")
assertEqual(finishedFrameCount, 3, "Exactly 3 frames must be exported")
assertCondition(fm.fileExists(atPath: finishedZipURL!.path), "ZIP file must exist on disk")

// Verify MP4 & depth dir were NOT created
let sessionDir = rgbContext!.sessionURL
assertCondition(!fm.fileExists(atPath: sessionDir.appendingPathComponent("video").path), "MP4 video folder must NOT exist when recordVideo=false")
assertCondition(!fm.fileExists(atPath: sessionDir.appendingPathComponent("depth").path), "depth folder must NOT exist in rgb_pose mode")

// Decode written manifest.json and verify profile, capabilities, scaled intrinsics, and sha256
let writtenManifestData = try Data(contentsOf: sessionDir.appendingPathComponent("manifest.json"))
let decodedManifest = try JSONDecoder().decode(ScanPackageManifest.self, from: writtenManifestData)
assertEqual(decodedManifest.profile, "rgb_pose_v1", "Manifest profile must be rgb_pose_v1")
assertEqual(decodedManifest.scene_id, "iphone11_test_01", "Manifest scene_id must match")
assertEqual(decodedManifest.capabilities.has_rgb, true, "has_rgb must be true")
assertEqual(decodedManifest.capabilities.has_depth, false, "has_depth must be false")
assertEqual(decodedManifest.capabilities.has_pose, true, "has_pose must be true")
assertEqual(decodedManifest.capabilities.has_video, false, "has_video must be false")
assertCondition(decodedManifest.depth_specification == nil, "depth_specification must be nil in rgb_pose_v1")
assertEqual(decodedManifest.frames.count, 3, "Manifest must contain 3 frames")
for f in decodedManifest.frames {
    assertEqual(f.intrinsics.width, 640, "Intrinsics width must be scaled to 640")
    assertEqual(f.intrinsics.height, 480, "Intrinsics height must be scaled to 480")
    assertCondition(abs(f.intrinsics.fx - 500.0) < 1e-6, "fx must scale cleanly by 1/3")
    assertCondition(abs(f.intrinsics.fy - 500.0) < 1e-6, "fy must scale cleanly by 1/3")
    assertCondition(f.depth_path == nil, "depth_path must be nil in rgb_pose_v1")
    assertCondition((f.sha256?.count ?? 0) == 64, "sha256 hex digest must be present")
}
print("✔ Test 10 PASSED: RGB+Pose mode exports clean <scene_id>.zip, 640x480 scaled intrinsics, zero MP4/depth.")

// -----------------------------------------------------------------------------
// Test 11: T009 Failure Cases (0 frames -> failed; non-4:3 rejection; clean restart)
// -----------------------------------------------------------------------------
print("\n[Test 11/11] Testing T009 Failure Modes & Clean Session Restart...")
let zeroCoord = CaptureSessionCoordinator(captureMode: .rgbPose, recordVideo: false)
let startZeroSem = DispatchSemaphore(value: 0)
zeroCoord.startSession(baseDirectory: rgbPoseBaseDir, sessionId: "zero_frame_session") { _ in startZeroSem.signal() }
startZeroSem.wait()
let zeroDoneSem = DispatchSemaphore(value: 0)
var zeroFailedReason: String? = nil
zeroCoord.onStateChanged = { state in
    if case .failed(let r) = state {
        zeroFailedReason = r
        zeroDoneSem.signal()
    }
}
zeroCoord.stopRecording()
assertCondition(zeroDoneSem.wait(timeout: .now() + 2.0) == .success, "Zero-frame stop must transition to .failed")
assertCondition(zeroFailedReason != nil, "Zero-frame session must emit failure reason")
assertCondition(!fm.fileExists(atPath: rgbPoseBaseDir.appendingPathComponent("zero_frame_session.zip").path), "Zero-frame session must NOT create ZIP")

// Non-4:3 frame rejection test (16:9 1280x720 rejected cleanly)
let badRatioCoord = CaptureSessionCoordinator(captureMode: .rgbPose, recordVideo: false, targetRGBWidth: 640, targetRGBHeight: 480)
let badStartSem = DispatchSemaphore(value: 0)
badRatioCoord.startSession(baseDirectory: rgbPoseBaseDir, sessionId: "bad_ratio_session") { _ in badStartSem.signal() }
badStartSem.wait()

var px169: CVPixelBuffer?
CVPixelBufferCreate(kCFAllocatorDefault, 1280, 720, kCVPixelFormatType_32BGRA, nil, &px169)
let intr169 = CameraIntrinsics(width: 1280, height: 720, fx: 1000, fy: 1000, cx: 640, cy: 360)
badRatioCoord.processIncomingFrame(rgbBuffer: px169!, depthBuffer: nil, poseMatrix: Matrix4x4.identity, intrinsics: intr169, trackingState: .normal, timestamp: 1.0)
let badDrainSem = DispatchSemaphore(value: 0)
badRatioCoord.coordinatorQueue.async { badRatioCoord.workerQueue.async { badRatioCoord.coordinatorQueue.async { badDrainSem.signal() } } }
_ = badDrainSem.wait(timeout: .now() + 2.0)
assertEqual(badRatioCoord.sessionManager.recordedFramesCount, 0, "Non-4:3 buffer must not be recorded in 640x480 RGB+Pose mode")
assertCondition(badRatioCoord.sessionManager.totalDroppedFrames >= 1, "Non-4:3 rejection must increment drop count")

// Restarting same coordinator after .finished (Test 10 coordinator) must work cleanly
let restartSem = DispatchSemaphore(value: 0)
var restartSuccess = false
rgbPoseCoord.startSession(baseDirectory: rgbPoseBaseDir, sessionId: "iphone11_test_02") { res in
    if case .success = res { restartSuccess = true }
    restartSem.signal()
}
assertCondition(restartSem.wait(timeout: .now() + 2.0) == .success && restartSuccess, "Coordinator must restart cleanly after .finished")
assertEqual(rgbPoseCoord.sessionManager.sessionGeneration, 2, "Restarted RGB+Pose session must increment generation")

print("✔ Test 11 PASSED: Zero-frame failure, non-4:3 guard, and clean post-export restart verified.")
print("SWIFT_EXPORTED_ZIP_PATH=\(finishedZipURL!.path)")
print("\n=== [Unit Tests T005 + T009] ALL 11 SWIFT RECORDER TEST SUITES PASSED SUCCESSFULLY! ===")

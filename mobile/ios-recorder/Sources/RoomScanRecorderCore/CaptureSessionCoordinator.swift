import Foundation
import CoreVideo
import CoreMedia
import CryptoKit

#if canImport(AVFoundation)
import AVFoundation
#endif

/// Immutable snapshot of an active capture session generation.
public struct SessionContext: Equatable {
    public let generation: Int
    public let sessionId: String
    public let sessionURL: URL
    public let videoURL: URL
    public let zipURL: URL?
    public let createdAt: String
    public let sourceProvenance: SourceProvenance

    public init(
        generation: Int,
        sessionId: String,
        sessionURL: URL,
        videoURL: URL,
        zipURL: URL? = nil,
        createdAt: String,
        sourceProvenance: SourceProvenance
    ) {
        self.generation = generation
        self.sessionId = sessionId
        self.sessionURL = sessionURL
        self.videoURL = videoURL
        self.zipURL = zipURL
        self.createdAt = createdAt
        self.sourceProvenance = sourceProvenance
    }

    public static func == (lhs: SessionContext, rhs: SessionContext) -> Bool {
        return lhs.generation == rhs.generation &&
               lhs.sessionId == rhs.sessionId &&
               lhs.sessionURL == rhs.sessionURL &&
               lhs.videoURL == rhs.videoURL &&
               lhs.zipURL == rhs.zipURL &&
               lhs.createdAt == rhs.createdAt
    }
}

/// Central single-owner coordinator for the entire capture lifecycle, camera frame streaming,
/// dynamic video writer configuration, worker dispatch, and atomic package finalize.
/// All lifecycle transitions and frame submissions are serialized on a dedicated `coordinatorQueue`.
public class CaptureSessionCoordinator {
    public let sessionManager: CaptureSessionManager
    public private(set) var videoRecorder: VideoRecorder?
    public private(set) var activeContext: SessionContext?

    public let coordinatorQueue = DispatchQueue(label: "com.roomscan.recorder.coordinator", qos: .userInitiated)
    public let workerQueue = DispatchQueue(label: "com.roomscan.recorder.worker", qos: .userInitiated)

    public let maxIngressBuffers: Int
    private let ingressLock = NSRecursiveLock()
    private var _currentIngressCount: Int = 0
    private var _isAdmittingFrames: Bool = false
    private var _isSessionCancelled: Bool = false
    private var _currentGeneration: Int = 0

    public var currentIngressCount: Int {
        ingressLock.lock()
        defer { ingressLock.unlock() }
        return _currentIngressCount
    }

    public var isAdmittingFrames: Bool {
        ingressLock.lock()
        defer { ingressLock.unlock() }
        return _isAdmittingFrames
    }

    public var isSessionCancelled: Bool {
        ingressLock.lock()
        defer { ingressLock.unlock() }
        return _isSessionCancelled
    }

    public let captureMode: CaptureMode
    public let recordVideo: Bool
    public let targetRGBWidth: Int
    public let targetRGBHeight: Int
    public let targetRGBDFPS: Double
    private var lastCapturedTimestamp: Double = 0.0
    private var sessionStartTime: Double = 0.0
    private var configuredVideoFormat: (width: Int, height: Int, pixelFormat: OSType)?

    public var onStateChanged: ((SessionLifecycleState) -> Void)?
    public var onMetricsUpdated: ((_ recordedCount: Int, _ droppedCount: Int, _ durationSec: Double) -> Void)?
    public var onError: ((String) -> Void)?

    /// Test hook for deterministically intercepting and delaying the video finish completion callback.
    public var testVideoFinishInterceptor: ((@escaping (Result<ScanPackageVideo, Error>) -> Void) -> Void)?

    public init(
        maxInFlightFrames: Int = 2,
        maxIngressBuffers: Int = 2,
        maxAllowedSyncDiffSec: Double = 0.05,
        targetRGBDFPS: Double = 3.0,
        captureMode: CaptureMode = .lidar,
        recordVideo: Bool? = nil,
        targetRGBWidth: Int = 640,
        targetRGBHeight: Int = 480
    ) {
        self.sessionManager = CaptureSessionManager(maxInFlightFrames: maxInFlightFrames, maxAllowedSyncDiffSec: maxAllowedSyncDiffSec)
        self.maxIngressBuffers = maxIngressBuffers
        self.targetRGBDFPS = targetRGBDFPS
        self.captureMode = captureMode
        self.recordVideo = recordVideo ?? (captureMode == .lidar)
        self.targetRGBWidth = targetRGBWidth
        self.targetRGBHeight = targetRGBHeight

        setupManagerBridges()
    }

    private func setupManagerBridges() {
        sessionManager.onSessionStateChanged = { [weak self] state in
            self?.onStateChanged?(state)
        }

        sessionManager.onFinalizeRequired = { [weak self] manager, generation, packageURL, frames in
            self?.coordinatorQueue.async {
                self?.handleFinalize(manager: manager, generation: generation, packageURL: packageURL, frames: frames)
            }
        }
    }

    /// Generates a guaranteed unique session ID with date and 8-char lowercase UUID suffix.
    public static func generateSessionId(date: Date = Date()) -> String {
        let formatter = DateFormatter()
        formatter.dateFormat = "yyyyMMdd_HHmmss"
        let uuidSuffix = UUID().uuidString.prefix(8).lowercased()
        return "scan_\(formatter.string(from: date))_\(uuidSuffix)"
    }

    /// Prepares session directory and starts session on the coordinator queue.
    public func startSession(
        baseDirectory: URL,
        sessionId: String? = nil,
        sourceProvenance: SourceProvenance? = nil,
        completion: ((Result<SessionContext, Error>) -> Void)? = nil
    ) {
        coordinatorQueue.async { [weak self] in
            guard let self = self else { return }

            let sid = sessionId ?? Self.generateSessionId()
            let pkgDir = baseDirectory.appendingPathComponent(sid)
            let videoURL = pkgDir.appendingPathComponent("video").appendingPathComponent("recording.mp4")
            let zipURL = baseDirectory.appendingPathComponent("\(sid).zip")

            do {
                try ScanPackageExporter.initializePackageDirectory(at: pkgDir, includeDepth: self.captureMode == .lidar)
            } catch {
                let err = "Không thể khởi tạo cấu trúc thư mục gói quét: \(error.localizedDescription)"
                self.onError?(err)
                completion?(.failure(error))
                return
            }

            guard self.sessionManager.startSession(sessionId: sid, outputDirectory: pkgDir) else {
                let err = "CaptureSessionManager từ chối khởi động phiên mới từ trạng thái: \(self.sessionManager.state)"
                self.onError?(err)
                completion?(.failure(VideoRecorderError.cannotCreateWriter(err)))
                return
            }

            let isoFormatter = ISO8601DateFormatter()
            let defaultDeviceLabel = self.captureMode == .lidar ? "Apple LiDAR Device" : "Apple ARKit Device (RGB+Pose)"
            let prov = sourceProvenance ?? SourceProvenance(
                type: "real_device",
                device: SourceDeviceProvenance(
                    source: defaultDeviceLabel,
                    os: "iOS",
                    appVersion: "1.0.0"
                )
            )

            let context = SessionContext(
                generation: self.sessionManager.sessionGeneration,
                sessionId: sid,
                sessionURL: pkgDir,
                videoURL: videoURL,
                zipURL: zipURL,
                createdAt: isoFormatter.string(from: Date()),
                sourceProvenance: prov
            )

            self.activeContext = context
            self.videoRecorder = nil
            self.configuredVideoFormat = nil
            self.lastCapturedTimestamp = 0.0
            self.sessionStartTime = ProcessInfo.processInfo.systemUptime

            // Ingress Admission Gate initialization for new generation
            self.ingressLock.lock()
            self._currentGeneration = self.sessionManager.sessionGeneration
            self._isAdmittingFrames = true
            self._isSessionCancelled = false
            self._currentIngressCount = 0
            self.ingressLock.unlock()

            completion?(.success(context))
        }
    }

    /// Serialized entrypoint for incoming camera frames with fast non-blocking ingress admission gate.
    /// Drops frames immediately before closure creation or buffer retention if ingress queue is saturated.
    public func processIncomingFrame(
        rgbBuffer: CVPixelBuffer,
        depthBuffer: CVPixelBuffer?,
        poseMatrix: Matrix4x4,
        intrinsics: CameraIntrinsics,
        trackingState: TrackingStateStatus,
        timestamp: Double
    ) {
        // Ingress Admission Gate: Fast non-blocking check BEFORE async queue dispatch
        var admittedGen = 0
        self.ingressLock.lock()
        guard self._isAdmittingFrames, !self._isSessionCancelled else {
            self.ingressLock.unlock()
            self.sessionManager.recordDropBeforeReservation(reason: .sessionNotRecording)
            self.notifyMetrics(duration: max(0.0, ProcessInfo.processInfo.systemUptime - self.sessionStartTime))
            return
        }

        guard self._currentIngressCount < self.maxIngressBuffers else {
            self.ingressLock.unlock()
            self.sessionManager.recordDropBeforeReservation(reason: .ingressQueueFull)
            self.notifyMetrics(duration: max(0.0, ProcessInfo.processInfo.systemUptime - self.sessionStartTime))
            return
        }

        self._currentIngressCount += 1
        admittedGen = self._currentGeneration
        self.ingressLock.unlock()

        coordinatorQueue.async { [weak self] in
            guard let self = self else { return }
            defer {
                self.ingressLock.lock()
                self._currentIngressCount = max(0, self._currentIngressCount - 1)
                self.ingressLock.unlock()
            }

            // Session fence check: Ensure session is still admitting, not cancelled, and generation matches
            guard !self.isSessionCancelled,
                  self.isAdmittingFrames,
                  self.sessionManager.state == .recording,
                  let context = self.activeContext,
                  context.generation == admittedGen else {
                return
            }

            let currentUptime = ProcessInfo.processInfo.systemUptime
            let duration = max(0.0, currentUptime - self.sessionStartTime)

            let rgbW = CVPixelBufferGetWidth(rgbBuffer)
            let rgbH = CVPixelBufferGetHeight(rgbBuffer)
            let rgbFormat = CVPixelBufferGetPixelFormatType(rgbBuffer)

            // Dynamic Video Configuration & MP4 streaming (disabled by default in RGB + Pose mode)
            var currentVideoPTS: Double? = nil
            if self.recordVideo {
                if self.videoRecorder == nil {
                    let recorder = VideoRecorder(width: rgbW, height: rgbH, targetFPS: 30.0)
                    do {
                        try recorder.startRecording(to: context.videoURL, pixelFormat: rgbFormat)
                        self.videoRecorder = recorder
                        self.configuredVideoFormat = (rgbW, rgbH, rgbFormat)
                    } catch {
                        self.abortSession(reason: "Khởi tạo dynamic VideoRecorder thất bại: \(error.localizedDescription)")
                        return
                    }
                } else if let cfg = self.configuredVideoFormat {
                    if cfg.width != rgbW || cfg.height != rgbH || cfg.pixelFormat != rgbFormat {
                        self.abortSession(reason: "Định dạng frame thay đổi bất thường (gốc: \(cfg.width)x\(cfg.height), mới: \(rgbW)x\(rgbH))")
                        return
                    }
                }

                // Append camera frame to MP4 stream
                if let recorder = self.videoRecorder {
                    let res = recorder.appendPixelBuffer(rgbBuffer, at: timestamp)
                    switch res {
                    case .appended(let pts):
                        currentVideoPTS = pts
                    case .droppedBackpressure:
                        break
                    case .failed(let err):
                        // Failsafe session abort: never produce package with failed video
                        self.abortSession(reason: "Video append thất bại: \(err)")
                        return
                    }
                }
            }

            // Throttle geometry sampling to target FPS (e.g. 3 FPS)
            let minInterval = 1.0 / self.targetRGBDFPS
            if self.lastCapturedTimestamp > 0 && (timestamp - self.lastCapturedTimestamp) < minInterval {
                self.notifyMetrics(duration: duration)
                return
            }

            // Require depth only in LiDAR mode; allow depthBuffer == nil in RGB+Pose mode
            var validatedDepthBuf: CVPixelBuffer? = depthBuffer
            if self.captureMode == .lidar {
                guard let depthBuf = depthBuffer else {
                    self.sessionManager.recordDropBeforeReservation(reason: .missingDepth)
                    self.notifyMetrics(duration: duration)
                    return
                }
                validatedDepthBuf = depthBuf
            } else {
                validatedDepthBuf = nil
            }

            // Atomically check bounded queue and reserve frame slot
            guard let token = self.sessionManager.reserveFrame(
                timestamp: timestamp,
                depthTimestamp: self.captureMode == .lidar ? timestamp : nil,
                poseTimestamp: timestamp,
                intrinsicsTimestamp: timestamp,
                trackingState: trackingState
            ) else {
                self.notifyMetrics(duration: duration)
                return
            }

            self.lastCapturedTimestamp = timestamp
            let targetURL = context.sessionURL
            let currentGen = context.generation

            // Dispatch heavy encoding & disk streaming to background worker
            self.workerQueue.async { [weak self] in
                guard let self = self else { return }
                self.encodeAndStreamFrame(
                    token: token,
                    generation: currentGen,
                    rgbBuffer: rgbBuffer,
                    depthBuffer: validatedDepthBuf,
                    poseMatrix: poseMatrix,
                    intrinsics: intrinsics,
                    timestamp: timestamp,
                    videoPtsSec: currentVideoPTS,
                    destinationURL: targetURL,
                    duration: duration
                )
            }
        }
    }

    private func encodeAndStreamFrame(
        token: FrameReservationToken,
        generation: Int,
        rgbBuffer: CVPixelBuffer,
        depthBuffer: CVPixelBuffer?,
        poseMatrix: Matrix4x4,
        intrinsics: CameraIntrinsics,
        timestamp: Double,
        videoPtsSec: Double?,
        destinationURL: URL,
        duration: Double
    ) {
        // Basis conversion: ARKit -> RoomScan
        let roomScanPose = CoordinateTransformUtils.convertARKitPoseToRoomScan(arkitPose: poseMatrix)
        guard roomScanPose.isValidRigid,
              roomScanPose.to2DArray().allSatisfy({ $0.allSatisfy(\.isFinite) }) else {
            recordFailure(token: token, reason: .encodingFailed, duration: duration)
            return
        }

        let targetW: Int
        let targetH: Int
        var depthPNGData: Data? = nil

        if captureMode == .lidar {
            guard let depthBuf = depthBuffer else {
                recordFailure(token: token, reason: .missingDepth, duration: duration)
                return
            }
            // Lock & extract depth respecting bytesPerRow row stride
            CVPixelBufferLockBaseAddress(depthBuf, .readOnly)
            let depthW = CVPixelBufferGetWidth(depthBuf)
            let depthH = CVPixelBufferGetHeight(depthBuf)
            let depthBytesPerRow = CVPixelBufferGetBytesPerRow(depthBuf)
            guard let depthBase = CVPixelBufferGetBaseAddress(depthBuf) else {
                CVPixelBufferUnlockBaseAddress(depthBuf, .readOnly)
                recordFailure(token: token, reason: .encodingFailed, duration: duration)
                return
            }

            let depthFloats = PixelBufferUtils.extractDepthFloatMeters(
                from: depthBase,
                width: depthW,
                height: depthH,
                bytesPerRow: depthBytesPerRow
            )
            CVPixelBufferUnlockBaseAddress(depthBuf, .readOnly)

            let depthUInt16 = DepthEncoder.convertFloatMetersToUInt16MM(depthMeters: depthFloats, width: depthW, height: depthH)
            guard let encodedDepth = try? DepthEncoder.encode16BitGrayscalePNG(width: depthW, height: depthH, pixels: depthUInt16) else {
                recordFailure(token: token, reason: .encodingFailed, duration: duration)
                return
            }
            depthPNGData = encodedDepth
            targetW = depthW
            targetH = depthH
        } else {
            targetW = targetRGBWidth
            targetH = targetRGBHeight
        }

        // Lock & convert RGB buffer
        CVPixelBufferLockBaseAddress(rgbBuffer, .readOnly)
        let rgbW = CVPixelBufferGetWidth(rgbBuffer)
        let rgbH = CVPixelBufferGetHeight(rgbBuffer)
        let rgbFormat = CVPixelBufferGetPixelFormatType(rgbBuffer)

        if captureMode == .rgbPose {
            guard rgbW > 0, rgbH > 0,
                  rgbW * targetH == rgbH * targetW,
                  intrinsics.width > 0, intrinsics.height > 0,
                  intrinsics.width * targetH == intrinsics.height * targetW else {
                CVPixelBufferUnlockBaseAddress(rgbBuffer, .readOnly)
                recordFailure(token: token, reason: .encodingFailed, duration: duration)
                return
            }
        }

        var rgbBytes: [UInt8] = []

        if rgbFormat == kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange || rgbFormat == kCVPixelFormatType_420YpCbCr8BiPlanarFullRange {
            let yBytesPerRow = CVPixelBufferGetBytesPerRowOfPlane(rgbBuffer, 0)
            let cbCrBytesPerRow = CVPixelBufferGetBytesPerRowOfPlane(rgbBuffer, 1)

            guard let yBase = CVPixelBufferGetBaseAddressOfPlane(rgbBuffer, 0),
                  let cbCrBase = CVPixelBufferGetBaseAddressOfPlane(rgbBuffer, 1) else {
                CVPixelBufferUnlockBaseAddress(rgbBuffer, .readOnly)
                recordFailure(token: token, reason: .encodingFailed, duration: duration)
                return
            }

            rgbBytes = PixelBufferUtils.convertBiPlanarYCbCrToRGB(
                yBaseAddress: yBase,
                yBytesPerRow: yBytesPerRow,
                cbCrBaseAddress: cbCrBase,
                cbCrBytesPerRow: cbCrBytesPerRow,
                srcWidth: rgbW,
                srcHeight: rgbH,
                targetWidth: targetW,
                targetHeight: targetH
            )
        } else {
            // BGRA / 32-bit fallback
            guard let baseAddr = CVPixelBufferGetBaseAddress(rgbBuffer) else {
                CVPixelBufferUnlockBaseAddress(rgbBuffer, .readOnly)
                recordFailure(token: token, reason: .encodingFailed, duration: duration)
                return
            }
            let bytesPerRow = CVPixelBufferGetBytesPerRow(rgbBuffer)
            rgbBytes = PixelBufferUtils.convertBGRAToRGB(
                baseAddress: baseAddr,
                width: rgbW,
                height: rgbH,
                bytesPerRow: bytesPerRow,
                targetWidth: targetW,
                targetHeight: targetH
            )
        }
        CVPixelBufferUnlockBaseAddress(rgbBuffer, .readOnly)

        guard let rgbPNGData = try? ImageEncoder.encode24BitRGBPNG(width: targetW, height: targetH, rgbBytes: rgbBytes) else {
            recordFailure(token: token, reason: .encodingFailed, duration: duration)
            return
        }

        // Real camera intrinsics scaled cleanly to target RGB resolution
        let scaledIntr = intrinsics.scaled(toTargetWidth: targetW, targetHeight: targetH)
        guard scaledIntr.fx.isFinite, scaledIntr.fx > 0,
              scaledIntr.fy.isFinite, scaledIntr.fy > 0,
              scaledIntr.cx.isFinite, scaledIntr.cy.isFinite else {
            recordFailure(token: token, reason: .encodingFailed, duration: duration)
            return
        }

        // Stream files to disk
        let rgbFileName = "\(token.frameId).png"
        let depthFileName = "\(token.frameId).png"
        var rgbSha256: String? = nil

        do {
            if let depthData = depthPNGData {
                try ScanPackageExporter.streamFrameToDisk(
                    destinationURL: destinationURL,
                    rgbFileName: rgbFileName,
                    rgbData: rgbPNGData,
                    depthFileName: depthFileName,
                    depthData: depthData
                )
            } else {
                let digest = SHA256.hash(data: rgbPNGData)
                rgbSha256 = digest.map { String(format: "%02x", $0) }.joined()
                try ScanPackageExporter.streamRGBFrameToDisk(
                    destinationURL: destinationURL,
                    rgbFileName: rgbFileName,
                    rgbData: rgbPNGData
                )
            }
        } catch {
            recordFailure(token: token, reason: .diskWriteFailed, duration: duration)
            return
        }

        let frameEntry = ScanPackageFrameEntry(
            frameId: token.frameId,
            timestamp: timestamp,
            rgbPath: "rgb/\(rgbFileName)",
            depthPath: depthPNGData != nil ? "depth/\(depthFileName)" : nil,
            sha256: rgbSha256,
            intrinsics: scaledIntr,
            poseC2W: roomScanPose,
            trackingQuality: "normal",
            sensorSync: token.syncEvidence,
            videoPtsSec: videoPtsSec
        )

        coordinatorQueue.async { [weak self] in
            guard let self = self else { return }
            self.sessionManager.recordFrameCompleted(token: token, entry: frameEntry)
            self.notifyMetrics(duration: duration)
        }
    }

    private func recordFailure(token: FrameReservationToken, reason: FrameDropReason, duration: Double) {
        coordinatorQueue.async { [weak self] in
            guard let self = self else { return }
            self.sessionManager.recordFrameFailed(token: token, reason: reason)
            self.notifyMetrics(duration: duration)
        }
    }

    private func notifyMetrics(duration: Double) {
        let recorded = sessionManager.recordedFramesCount
        let dropped = sessionManager.totalDroppedFrames
        onMetricsUpdated?(recorded, dropped, duration)
    }

    /// Stops session and initiates drain of pending in-flight worker tasks.
    public func stopRecording() {
        ingressLock.lock()
        _isAdmittingFrames = false
        ingressLock.unlock()

        coordinatorQueue.async { [weak self] in
            guard let self = self else { return }
            self.sessionManager.stopRecording()
        }
    }

    /// Immediately aborts session, invalidates ingress admission synchronously,
    /// cancels video writer, and transitions to aborted state without stale manifest risk.
    public func abortSession(reason: String) {
        // Invalidate ingress admission gate immediately and synchronously
        ingressLock.lock()
        _isAdmittingFrames = false
        _isSessionCancelled = true
        ingressLock.unlock()

        // Transition manager immediately so state getters and guards see terminal state
        sessionManager.abortSession(reason: reason)

        coordinatorQueue.async { [weak self] in
            guard let self = self else { return }
            self.videoRecorder?.cancelRecording()
            self.videoRecorder = nil
            self.onError?(reason)
        }
    }

    private func handleFinalize(
        manager: CaptureSessionManager,
        generation: Int,
        packageURL: URL,
        frames: [ScanPackageFrameEntry]
    ) {
        // Drop stale or cancelled finalize before invoking finishRecording
        guard let context = activeContext,
              context.generation == generation,
              !isSessionCancelled,
              sessionManager.state == .exporting else {
            return
        }

        let sortedFrames = frames.sorted { $0.timestamp < $1.timestamp }

        let finalizeManifestAndPackage: (_ videoMeta: ScanPackageVideo?) -> Void = { [weak self] videoMeta in
            guard let self = self else { return }
            guard let curContext = self.activeContext,
                  curContext.generation == generation,
                  !self.isSessionCancelled,
                  self.sessionManager.state == .exporting else {
                return
            }

            let isRGBPose = (self.captureMode == .rgbPose)
            let manifest = ScanPackageManifest(
                scanId: curContext.sessionId,
                sceneId: isRGBPose ? curContext.sessionId : nil,
                createdAt: curContext.createdAt,
                profile: isRGBPose ? "rgb_pose_v1" : "synchronized_rgbd_pose_v1",
                source: curContext.sourceProvenance,
                capabilities: ScanPackageCapabilities(
                    hasRGB: true,
                    hasDepth: !isRGBPose,
                    hasPose: true,
                    hasIMU: false,
                    hasVideo: videoMeta != nil
                ),
                depthSpecification: isRGBPose ? nil : ScanPackageDepthSpecification(),
                video: videoMeta,
                frames: sortedFrames
            )

            do {
                try ScanPackageExporter.writeManifest(manifest: manifest, to: packageURL)
                if isRGBPose {
                    guard let zipURL = curContext.zipURL else {
                        self.sessionManager.markExportFailed(generation: generation, reason: "Thiếu đường dẫn file ZIP đầu ra.")
                        return
                    }
                    try ScanPackageExporter.writeZipArchive(
                        from: packageURL,
                        to: zipURL,
                        allowedTopLevelEntries: ["manifest.json", "rgb"]
                    )
                    self.sessionManager.markExportFinished(generation: generation, packageURL: zipURL)
                } else {
                    self.sessionManager.markExportFinished(generation: generation)
                }
            } catch {
                self.sessionManager.markExportFailed(generation: generation, reason: "Xuất gói thất bại: \(error.localizedDescription)")
            }
        }

        if !self.recordVideo {
            finalizeManifestAndPackage(nil)
            return
        }

        guard let recorder = self.videoRecorder else {
            self.sessionManager.markExportFailed(generation: generation, reason: "Thiếu VideoRecorder khi hoàn tất xuất gói.")
            return
        }

        let finishHandler: (Result<ScanPackageVideo, Error>) -> Void = { [weak self] result in
            guard let self = self else { return }
            self.coordinatorQueue.async {
                guard let curContext = self.activeContext,
                      curContext.generation == generation,
                      !self.isSessionCancelled,
                      self.sessionManager.state == .exporting else {
                    return
                }

                switch result {
                case .success(let videoMeta):
                    finalizeManifestAndPackage(videoMeta)
                case .failure(let err):
                    // Failsafe: Video failure strictly fails the session!
                    self.sessionManager.markExportFailed(generation: generation, reason: "Ghi video thất bại: \(err.localizedDescription)")
                }
            }
        }

        if let interceptor = self.testVideoFinishInterceptor {
            interceptor(finishHandler)
        } else {
            recorder.finishRecording(completion: finishHandler)
        }
    }
}

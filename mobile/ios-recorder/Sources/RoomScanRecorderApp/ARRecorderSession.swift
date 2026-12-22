#if canImport(ARKit) && canImport(UIKit)
import Foundation
import ARKit
import UIKit
import CoreVideo
import CoreMedia

#if canImport(RoomScanRecorderCore)
import RoomScanRecorderCore
#endif

public class ARRecorderSession: NSObject, ObservableObject, ARSessionDelegate {
    public let session = ARSession()

    @Published public private(set) var statusText: String = "Sẵn sàng"
    @Published public private(set) var trackingStatusText: String = "Đang khởi tạo..."
    @Published public private(set) var isLiDARSupported: Bool = false
    @Published public private(set) var isARSupported: Bool = false
    @Published public private(set) var isRGBPoseMode: Bool = false
    @Published public private(set) var captureMode: CaptureMode = .rgbPose
    @Published public private(set) var selectedVideoFormatText: String = ""
    @Published public private(set) var isRecording: Bool = false
    @Published public private(set) var isStopping: Bool = false
    @Published public private(set) var recordedFramesCount: Int = 0
    @Published public private(set) var droppedFramesCount: Int = 0
    @Published public private(set) var sessionDuration: Double = 0.0
    @Published public private(set) var finishedPackageURL: URL?
    @Published public private(set) var lastErrorMessage: String?

    public let coordinator: CaptureSessionCoordinator

    public init(preferredMode: CaptureMode? = nil) {
        let hasLiDAR = ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth)
        let resolvedMode = preferredMode ?? (hasLiDAR ? .lidar : .rgbPose)
        self.captureMode = resolvedMode
        self.isRGBPoseMode = (resolvedMode == .rgbPose)
        self.isLiDARSupported = hasLiDAR
        self.isARSupported = ARWorldTrackingConfiguration.isSupported
        self.coordinator = CaptureSessionCoordinator(
            maxInFlightFrames: 2,
            maxAllowedSyncDiffSec: 0.05,
            targetRGBDFPS: 3.0,
            captureMode: resolvedMode,
            recordVideo: (resolvedMode == .lidar),
            targetRGBWidth: 640,
            targetRGBHeight: 480
        )
        super.init()
        session.delegate = self
        checkSupport()
        setupCoordinatorBindings()
    }

    public func checkSupport() {
        let hasLiDAR = ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth)
        let hasAR = ARWorldTrackingConfiguration.isSupported
        isLiDARSupported = hasLiDAR
        isARSupported = hasAR

        if !hasAR {
            statusText = "Thiết bị không hỗ trợ ARKit World Tracking"
        } else if captureMode == .lidar && hasLiDAR {
            isRGBPoseMode = false
            statusText = "LiDAR Sẵn sàng"
        } else {
            isRGBPoseMode = true
            statusText = "RGB + Pose (Không LiDAR) Sẵn sàng"
        }
    }

    private func setupCoordinatorBindings() {
        coordinator.onStateChanged = { [weak self] state in
            DispatchQueue.main.async {
                guard let self = self else { return }
                switch state {
                case .idle, .ready:
                    self.isRecording = false
                    self.isStopping = false
                    self.statusText = "Sẵn sàng"
                case .recording:
                    self.isRecording = true
                    self.isStopping = false
                    self.statusText = "Đang quét..."
                case .stopping:
                    self.isRecording = false
                    self.isStopping = true
                    self.statusText = "Đang hoàn tất in-flight frames..."
                case .exporting:
                    self.isRecording = false
                    self.isStopping = true
                    self.statusText = self.isRGBPoseMode ? "Đang đóng gói ZIP & manifest..." : "Đang hoàn tất video & manifest..."
                case .finished(let url, let count):
                    self.isRecording = false
                    self.isStopping = false
                    self.finishedPackageURL = url
                    self.statusText = "Hoàn tất: \(count) frames"
                case .aborted(let reason):
                    self.isRecording = false
                    self.isStopping = false
                    self.lastErrorMessage = "Bị hủy: \(reason)"
                    self.statusText = "Bị hủy"
                case .failed(let reason):
                    self.isRecording = false
                    self.isStopping = false
                    self.lastErrorMessage = "Lỗi: \(reason)"
                    self.statusText = "Thất bại"
                }
            }
        }

        coordinator.onMetricsUpdated = { [weak self] recorded, dropped, duration in
            DispatchQueue.main.async {
                guard let self = self else { return }
                self.recordedFramesCount = recorded
                self.droppedFramesCount = dropped
                self.sessionDuration = duration
            }
        }

        coordinator.onError = { [weak self] errorMsg in
            DispatchQueue.main.async {
                guard let self = self else { return }
                self.lastErrorMessage = errorMsg
            }
        }
    }

    public func startSession() {
        checkSupport()
        guard isARSupported else { return }

        let state = coordinator.sessionManager.state
        if state != .recording && state != .stopping && state != .exporting {
            DispatchQueue.main.async { [weak self] in
                guard let self = self else { return }
                self.finishedPackageURL = nil
                self.lastErrorMessage = nil
                self.recordedFramesCount = 0
                self.droppedFramesCount = 0
                self.sessionDuration = 0.0
                self.statusText = self.isRGBPoseMode ? "RGB + Pose Sẵn sàng" : "LiDAR Sẵn sàng"
            }
        }

        let config = ARWorldTrackingConfiguration()
        if captureMode == .lidar && isLiDARSupported {
            config.frameSemantics.insert(.sceneDepth)
        } else {
            let formats4x3 = ARWorldTrackingConfiguration.supportedVideoFormats
                .filter { fmt in
                    let w = Int(fmt.imageResolution.width)
                    let h = Int(fmt.imageResolution.height)
                    return w >= 640 && h >= 480 && w * 3 == h * 4
                }
                .sorted { $0.imageResolution.width < $1.imageResolution.width }
            if let chosen = formats4x3.first {
                config.videoFormat = chosen
                let w = Int(chosen.imageResolution.width)
                let h = Int(chosen.imageResolution.height)
                DispatchQueue.main.async { [weak self] in
                    self?.selectedVideoFormatText = "\(w)x\(h) -> 640x480"
                }
            } else {
                let w = Int(config.videoFormat.imageResolution.width)
                let h = Int(config.videoFormat.imageResolution.height)
                DispatchQueue.main.async { [weak self] in
                    self?.selectedVideoFormatText = "\(w)x\(h)"
                }
            }
        }
        config.worldAlignment = .gravity
        config.isAutoFocusEnabled = true

        session.run(config, options: [.resetTracking, .removeExistingAnchors])
    }

    public func pauseSession() {
        session.pause()
        if coordinator.sessionManager.state == .recording {
            stopRecording()
        }
    }

    public func startRecording() {
        checkSupport()
        guard isARSupported else { return }
        if captureMode == .lidar && !isLiDARSupported { return }

        let docs = FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0]
        let scansDir = docs.appendingPathComponent("Scans")

        let prov = SourceProvenance(
            type: "real_device",
            device: SourceDeviceProvenance(
                source: UIDevice.current.name,
                os: "\(UIDevice.current.systemName) \(UIDevice.current.systemVersion)",
                appVersion: "1.0.0"
            )
        )

        coordinator.startSession(baseDirectory: scansDir, sourceProvenance: prov) { [weak self] res in
            DispatchQueue.main.async {
                guard let self = self else { return }
                switch res {
                case .success:
                    self.finishedPackageURL = nil
                    self.lastErrorMessage = nil
                case .failure(let err):
                    self.lastErrorMessage = "Khởi tạo phiên thất bại: \(err.localizedDescription)"
                }
            }
        }
    }

    public func stopRecording() {
        coordinator.stopRecording()
    }

    // MARK: - ARSessionDelegate
    public func session(_ session: ARSession, didUpdate frame: ARFrame) {
        // Update tracking UI text
        DispatchQueue.main.async { [weak self] in
            guard let self = self else { return }
            switch frame.camera.trackingState {
            case .normal:
                self.trackingStatusText = "Bình thường"
            case .limited(let r):
                self.trackingStatusText = "Hạn chế: \(r)"
            case .notAvailable:
                self.trackingStatusText = "Mất dấu (Not Available)"
            }
        }

        // Map camera tracking status
        let trackingStateStatus: TrackingStateStatus
        switch frame.camera.trackingState {
        case .normal:
            trackingStateStatus = .normal
        case .limited:
            trackingStateStatus = .limited
        case .notAvailable:
            trackingStateStatus = .lost
        }

        // Extract camera transform matrix
        let camTransform = frame.camera.transform
        let poseMatrix = Matrix4x4(elements: [
            Double(camTransform.columns.0.x), Double(camTransform.columns.1.x), Double(camTransform.columns.2.x), Double(camTransform.columns.3.x),
            Double(camTransform.columns.0.y), Double(camTransform.columns.1.y), Double(camTransform.columns.2.y), Double(camTransform.columns.3.y),
            Double(camTransform.columns.0.z), Double(camTransform.columns.1.z), Double(camTransform.columns.2.z), Double(camTransform.columns.3.z),
            Double(camTransform.columns.0.w), Double(camTransform.columns.1.w), Double(camTransform.columns.2.w), Double(camTransform.columns.3.w)
        ])

        // Extract camera intrinsics
        let intr = frame.camera.intrinsics
        let imgRes = frame.camera.imageResolution
        let cameraIntrinsics = CameraIntrinsics(
            width: Int(imgRes.width),
            height: Int(imgRes.height),
            fx: Double(intr.columns.0.x),
            fy: Double(intr.columns.1.y),
            cx: Double(intr.columns.2.x),
            cy: Double(intr.columns.2.y)
        )

        let depthPixelBuffer: CVPixelBuffer? = (captureMode == .lidar) ? frame.sceneDepth?.depthMap : nil

        // Hand over frame completely to coordinator single-queue owner
        coordinator.processIncomingFrame(
            rgbBuffer: frame.capturedImage,
            depthBuffer: depthPixelBuffer,
            poseMatrix: poseMatrix,
            intrinsics: cameraIntrinsics,
            trackingState: trackingStateStatus,
            timestamp: frame.timestamp
        )
    }

    // MARK: - ARSessionObserver & Interruption Handling
    public func sessionWasInterrupted(_ session: ARSession) {
        coordinator.abortSession(reason: "ARSession bị gián đoạn (cuộc gọi hoặc vào background).")
    }

    public func sessionInterruptionEnded(_ session: ARSession) {
        startSession()
    }

    public func session(_ session: ARSession, didFailWithError error: Error) {
        coordinator.abortSession(reason: error.localizedDescription)
    }
}
#endif

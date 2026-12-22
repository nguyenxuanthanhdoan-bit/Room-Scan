import Foundation

public enum SessionLifecycleState: Equatable {
    case idle
    case ready
    case recording
    case stopping
    case exporting
    case finished(packageURL: URL, frameCount: Int)
    case aborted(reason: String)
    case failed(reason: String)
}

public enum FrameDropReason: String, Codable {
    case workerQueueFull = "worker_queue_full"
    case ingressQueueFull = "ingress_queue_full"
    case nonMonotonicTimestamp = "non_monotonic_timestamp"
    case trackingLimited = "tracking_limited"
    case trackingLost = "tracking_lost"
    case syncDeltaExceeded = "sync_delta_exceeded"
    case missingDepth = "missing_depth"
    case encodingFailed = "encoding_failed"
    case diskWriteFailed = "disk_write_failed"
    case sessionNotRecording = "session_not_recording"
    case videoFailed = "video_failed"
}

/// Token representing a single granted in-flight reservation slot.
/// Guarantees that completions/failures are validated, completed exactly once,
/// and isolated across session generations.
public struct FrameReservationToken: Equatable {
    public let generation: Int
    public let frameIndex: Int
    public let frameId: String
    public let syncEvidence: SensorSyncEvidence

    public init(generation: Int, frameIndex: Int, frameId: String, syncEvidence: SensorSyncEvidence) {
        self.generation = generation
        self.frameIndex = frameIndex
        self.frameId = frameId
        self.syncEvidence = syncEvidence
    }
}

/// Central lifecycle and bounded queue controller ensuring thread safety, atomic frame reservation,
/// generation isolation, and predictable state transitions without memory accumulation or race conditions.
public class CaptureSessionManager {
    public let maxInFlightFrames: Int
    public let syncTracker: SessionSyncTracker

    private let stateLock = NSRecursiveLock()
    private var _state: SessionLifecycleState = .idle

    public var state: SessionLifecycleState {
        stateLock.lock()
        defer { stateLock.unlock() }
        return _state
    }

    public private(set) var sessionGeneration: Int = 0
    public private(set) var sessionId: String = ""
    public private(set) var sessionURL: URL?
    public private(set) var nextFrameIndex: Int = 0
    public private(set) var currentInFlightCount: Int = 0

    private var activeReservationIds = Set<String>()
    public private(set) var recordedFrames: [ScanPackageFrameEntry] = []
    public private(set) var droppedFrameCounts: [FrameDropReason: Int] = [:]

    public var totalDroppedFrames: Int {
        stateLock.lock()
        defer { stateLock.unlock() }
        return droppedFrameCounts.values.reduce(0, +)
    }

    public var recordedFramesCount: Int {
        stateLock.lock()
        defer { stateLock.unlock() }
        return recordedFrames.count
    }

    public var onFinalizeRequired: ((_ manager: CaptureSessionManager, _ generation: Int, _ packageURL: URL, _ frames: [ScanPackageFrameEntry]) -> Void)?
    public var onSessionStateChanged: ((SessionLifecycleState) -> Void)?

    public init(maxInFlightFrames: Int = 2, maxAllowedSyncDiffSec: Double = 0.05) {
        precondition(maxInFlightFrames > 0, "maxInFlightFrames must be positive")
        self.maxInFlightFrames = maxInFlightFrames
        self.syncTracker = SessionSyncTracker(maxAllowedTimestampDiffSec: maxAllowedSyncDiffSec)
    }

    private func transition(to newState: SessionLifecycleState) {
        self._state = newState
        onSessionStateChanged?(newState)
    }

    /// Prepares session for recording at specified output directory.
    /// Increments sessionGeneration to strictly isolate any in-flight workers from prior sessions.
    public func startSession(sessionId: String, outputDirectory: URL) -> Bool {
        stateLock.lock()
        defer { stateLock.unlock() }

        guard _state == .idle || _state == .ready || isTerminalState(_state) else {
            return false
        }

        self.sessionGeneration += 1
        self.sessionId = sessionId
        self.sessionURL = outputDirectory
        self.nextFrameIndex = 0
        self.currentInFlightCount = 0
        self.activeReservationIds.removeAll()
        self.recordedFrames.removeAll()
        self.droppedFrameCounts.removeAll()
        self.syncTracker.reset()

        transition(to: .recording)
        return true
    }

    private func isTerminalState(_ s: SessionLifecycleState) -> Bool {
        switch s {
        case .finished, .failed, .aborted:
            return true
        default:
            return false
        }
    }

    /// Records a frame drop before any in-flight slot is reserved.
    /// Strictly does NOT decrement currentInFlightCount or alter drain state.
    public func recordDropBeforeReservation(reason: FrameDropReason) {
        stateLock.lock()
        defer { stateLock.unlock() }

        droppedFrameCounts[reason, default: 0] += 1
    }

    /// Atomically validates sensor sync and reserves an in-flight slot and unique sequential frame index.
    /// Returns nil if queue is full, tracking is invalid, or session is not actively recording.
    public func reserveFrame(
        timestamp: Double,
        depthTimestamp: Double?,
        poseTimestamp: Double,
        intrinsicsTimestamp: Double,
        trackingState: TrackingStateStatus
    ) -> FrameReservationToken? {
        stateLock.lock()
        defer { stateLock.unlock() }

        guard _state == .recording else {
            droppedFrameCounts[.sessionNotRecording, default: 0] += 1
            return nil
        }

        // Bounded queue check: drop immediately if worker queue is saturated
        guard currentInFlightCount < maxInFlightFrames else {
            droppedFrameCounts[.workerQueueFull, default: 0] += 1
            return nil
        }

        // Tracking state check: strictly accept only .normal
        if trackingState == .limited {
            droppedFrameCounts[.trackingLimited, default: 0] += 1
            return nil
        } else if trackingState == .lost {
            droppedFrameCounts[.trackingLost, default: 0] += 1
            return nil
        }

        // Timestamp monotonicity and tolerance check
        guard let syncEvidence = syncTracker.processFrame(
            frameTimestamp: timestamp,
            depthTimestamp: depthTimestamp,
            poseTimestamp: poseTimestamp,
            intrinsicsTimestamp: intrinsicsTimestamp,
            trackingState: trackingState
        ) else {
            if let last = syncTracker.lastFrameTimestamp, timestamp <= last {
                droppedFrameCounts[.nonMonotonicTimestamp, default: 0] += 1
            } else {
                droppedFrameCounts[.syncDeltaExceeded, default: 0] += 1
            }
            return nil
        }

        // Reserve atomic slot
        let index = nextFrameIndex
        nextFrameIndex += 1
        currentInFlightCount += 1
        let frameId = String(format: "frame_%05d", index)
        activeReservationIds.insert(frameId)

        return FrameReservationToken(
            generation: self.sessionGeneration,
            frameIndex: index,
            frameId: frameId,
            syncEvidence: syncEvidence
        )
    }

    /// Called by async worker thread upon successful frame encoding and disk write.
    /// Validates generation token and ensures exactly-once resolution per reservation.
    public func recordFrameCompleted(token: FrameReservationToken, entry: ScanPackageFrameEntry) {
        stateLock.lock()
        defer { stateLock.unlock() }

        // Reject stale completions from prior session generations
        guard token.generation == self.sessionGeneration else { return }

        // Ensure this reservation is active and complete it exactly once
        guard activeReservationIds.remove(token.frameId) != nil else { return }

        currentInFlightCount = max(0, currentInFlightCount - 1)
        recordedFrames.append(entry)

        if _state == .stopping && currentInFlightCount == 0 {
            triggerFinalize()
        }
    }

    /// Called by async worker thread if frame encoding or disk writing fails.
    /// Validates generation token and ensures exactly-once resolution per reservation.
    public func recordFrameFailed(token: FrameReservationToken, reason: FrameDropReason) {
        stateLock.lock()
        defer { stateLock.unlock() }

        // Reject stale failures from prior session generations
        guard token.generation == self.sessionGeneration else { return }

        // Ensure this reservation is active and fail it exactly once
        guard activeReservationIds.remove(token.frameId) != nil else { return }

        currentInFlightCount = max(0, currentInFlightCount - 1)
        droppedFrameCounts[reason, default: 0] += 1

        if _state == .stopping && currentInFlightCount == 0 {
            triggerFinalize()
        }
    }

    /// Stops session and initiates drain of pending in-flight worker tasks.
    public func stopRecording() {
        stateLock.lock()
        defer { stateLock.unlock() }

        guard _state == .recording else { return }
        transition(to: .stopping)

        if currentInFlightCount == 0 {
            triggerFinalize()
        }
    }

    /// Aborts active recording due to external error or unrecoverable tracking reset.
    public func abortSession(reason: String) {
        stateLock.lock()
        defer { stateLock.unlock() }

        transition(to: .aborted(reason: reason))
    }

    private func triggerFinalize() {
        guard _state == .stopping, currentInFlightCount == 0 else { return }

        guard !recordedFrames.isEmpty else {
            transition(to: .failed(reason: "Không thể hoàn thành gói quét rỗng: 0 khung hình hợp lệ được ghi nhận."))
            return
        }

        guard let url = sessionURL else {
            transition(to: .failed(reason: "Thiếu đường dẫn thư mục xuất."))
            return
        }

        let gen = self.sessionGeneration
        transition(to: .exporting)

        if let finalizeHandler = onFinalizeRequired {
            finalizeHandler(self, gen, url, recordedFrames)
        } else {
            transition(to: .finished(packageURL: url, frameCount: recordedFrames.count))
        }
    }

    /// Marks the package export as successfully finished, guarded by session generation.
    public func markExportFinished(generation: Int, packageURL: URL? = nil) {
        stateLock.lock()
        defer { stateLock.unlock() }

        guard generation == self.sessionGeneration, _state == .exporting else { return }
        guard let url = packageURL ?? sessionURL else { return }

        transition(to: .finished(packageURL: url, frameCount: recordedFrames.count))
    }

    /// Marks the package export as failed, guarded by session generation.
    public func markExportFailed(generation: Int, reason: String) {
        stateLock.lock()
        defer { stateLock.unlock() }

        guard generation == self.sessionGeneration else { return }
        transition(to: .failed(reason: reason))
    }
}

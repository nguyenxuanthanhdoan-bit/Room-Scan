import Foundation

public struct SensorSyncEvidence: Codable, Equatable {
    public var depth_timestamp: Double?
    public var depth_delta_sec: Double?
    public var pose_timestamp: Double
    public var pose_delta_sec: Double
    public var intrinsics_delta_sec: Double
    public var max_delta_sec: Double

    public init(
        depthTimestamp: Double? = nil,
        depthDeltaSec: Double? = nil,
        poseTimestamp: Double,
        poseDeltaSec: Double,
        intrinsicsDeltaSec: Double,
        maxDeltaSec: Double
    ) {
        if let dt = depthTimestamp {
            precondition(dt.isFinite, "depth_timestamp must be finite")
        }
        if let dd = depthDeltaSec {
            precondition(dd.isFinite && dd >= 0, "depth_delta_sec must be non-negative finite")
        }
        precondition(poseTimestamp.isFinite, "pose_timestamp must be finite")
        precondition(poseDeltaSec.isFinite && poseDeltaSec >= 0, "pose_delta_sec must be non-negative finite")
        precondition(intrinsicsDeltaSec.isFinite && intrinsicsDeltaSec >= 0, "intrinsics_delta_sec must be non-negative finite")
        precondition(maxDeltaSec.isFinite && maxDeltaSec >= 0, "max_delta_sec must be non-negative finite")

        self.depth_timestamp = depthTimestamp
        self.depth_delta_sec = depthDeltaSec
        self.pose_timestamp = poseTimestamp
        self.pose_delta_sec = poseDeltaSec
        self.intrinsics_delta_sec = intrinsicsDeltaSec
        self.max_delta_sec = maxDeltaSec
    }
}

public enum TrackingStateStatus: String, Codable {
    case normal = "normal"
    case limited = "limited"
    case lost = "lost"
}

/// Tracks monotonic session time, calculates sensor synchronization deltas, and validates tolerance limits.
public class SessionSyncTracker {
    public let maxAllowedTimestampDiffSec: Double
    public private(set) var lastFrameTimestamp: Double?
    public private(set) var totalRecordedFrames: Int = 0
    public private(set) var totalDroppedFrames: Int = 0
    public private(set) var trackingLimitedEvents: Int = 0
    public private(set) var trackingLostEvents: Int = 0

    public init(maxAllowedTimestampDiffSec: Double = 0.05) {
        precondition(maxAllowedTimestampDiffSec > 0 && maxAllowedTimestampDiffSec.isFinite, "maxAllowedTimestampDiffSec must be positive finite")
        self.maxAllowedTimestampDiffSec = maxAllowedTimestampDiffSec
    }

    /// Validates frame timestamp monotonicity and computes sensor sync evidence.
    /// Returns nil if timestamp is non-monotonic (duplicate/inversion) or delta exceeds max allowed tolerance.
    public func processFrame(
        frameTimestamp: Double,
        depthTimestamp: Double?,
        poseTimestamp: Double,
        intrinsicsTimestamp: Double,
        trackingState: TrackingStateStatus
    ) -> SensorSyncEvidence? {
        guard frameTimestamp.isFinite, poseTimestamp.isFinite, intrinsicsTimestamp.isFinite else {
            totalDroppedFrames += 1
            return nil
        }
        if let dt = depthTimestamp, !dt.isFinite {
            totalDroppedFrames += 1
            return nil
        }

        // Monotonic check: timestamp must be strictly greater than previous
        if let prev = lastFrameTimestamp {
            guard frameTimestamp > prev else {
                totalDroppedFrames += 1
                return nil
            }
        }

        // Tracking state check: strictly accept only .normal tracking
        if trackingState == .limited {
            totalDroppedFrames += 1
            trackingLimitedEvents += 1
            return nil
        } else if trackingState == .lost {
            totalDroppedFrames += 1
            trackingLostEvents += 1
            return nil
        }

        let depthDelta = depthTimestamp.map { abs($0 - frameTimestamp) }
        let poseDelta = abs(poseTimestamp - frameTimestamp)
        let intrDelta = abs(intrinsicsTimestamp - frameTimestamp)
        let maxDelta = depthDelta.map { max($0, poseDelta, intrDelta) } ?? max(poseDelta, intrDelta)

        // Tolerance check
        guard maxDelta <= maxAllowedTimestampDiffSec else {
            totalDroppedFrames += 1
            return nil
        }

        let evidence = SensorSyncEvidence(
            depthTimestamp: depthTimestamp,
            depthDeltaSec: depthDelta,
            poseTimestamp: poseTimestamp,
            poseDeltaSec: poseDelta,
            intrinsicsDeltaSec: intrDelta,
            maxDeltaSec: maxDelta
        )

        lastFrameTimestamp = frameTimestamp
        totalRecordedFrames += 1
        return evidence
    }

    /// Resets the tracker for a new capture session
    public func reset() {
        lastFrameTimestamp = nil
        totalRecordedFrames = 0
        totalDroppedFrames = 0
        trackingLimitedEvents = 0
        trackingLostEvents = 0
    }
}

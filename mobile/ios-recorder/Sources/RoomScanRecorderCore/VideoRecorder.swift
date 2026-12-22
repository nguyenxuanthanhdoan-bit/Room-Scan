#if canImport(AVFoundation) && canImport(CoreMedia)
import Foundation
import AVFoundation
import CoreMedia
import CoreVideo

public enum VideoRecorderError: Error, LocalizedError {
    case cannotCreateWriter(String)
    case cannotAddInput
    case writerFailed(String)
    case emptyVideo(String)
    case notRecording

    public var errorDescription: String? {
        switch self {
        case .cannotCreateWriter(let s): return "Cannot create AVAssetWriter: \(s)"
        case .cannotAddInput: return "Cannot add input to AVAssetWriter"
        case .writerFailed(let s): return "AVAssetWriter failed: \(s)"
        case .emptyVideo(let s): return "Video recording is empty: \(s)"
        case .notRecording: return "Video recorder is not recording"
        }
    }
}

public enum VideoAppendResult: Equatable {
    case appended(ptsSec: Double)
    case droppedBackpressure
    case failed(String)
}

/// Records video stream from ARFrame / camera pixel buffers using AVAssetWriter and maps monotonic timestamps to zero-based normalized PTS.
public class VideoRecorder {
    private let writerLock = NSRecursiveLock()
    private var assetWriter: AVAssetWriter?
    private var writerInput: AVAssetWriterInput?
    private var pixelBufferAdaptor: AVAssetWriterInputPixelBufferAdaptor?

    private var _isRecording: Bool = false
    private var isFinishingOrCancelled: Bool = false

    public var isRecording: Bool {
        writerLock.lock()
        defer { writerLock.unlock() }
        return _isRecording
    }

    public private(set) var videoOutputURL: URL?
    public private(set) var firstFrameRawPTS: CMTime?
    public private(set) var lastFrameRawPTS: CMTime?
    public private(set) var lastFrameRelativePTS: CMTime?
    public private(set) var frameCount: Int = 0

    public let width: Int
    public let height: Int
    public let targetFPS: Double
    public let timescale: Int32 = 600

    public init(width: Int = 1920, height: Int = 1440, targetFPS: Double = 30.0) {
        self.width = width
        self.height = height
        self.targetFPS = targetFPS
    }

    /// Initializes and starts MP4 H.264 video writer at destination fileURL.
    public func startRecording(to fileURL: URL, pixelFormat: OSType? = nil) throws {
        writerLock.lock()
        defer { writerLock.unlock() }

        try? FileManager.default.removeItem(at: fileURL)
        let dir = fileURL.deletingLastPathComponent()
        try FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)

        let writer = try AVAssetWriter(outputURL: fileURL, fileType: .mp4)

        let videoSettings: [String: Any] = [
            AVVideoCodecKey: AVVideoCodecType.h264,
            AVVideoWidthKey: width,
            AVVideoHeightKey: height,
            AVVideoCompressionPropertiesKey: [
                AVVideoAverageBitRateKey: 8_000_000,
                AVVideoProfileLevelKey: AVVideoProfileLevelH264HighAutoLevel
            ]
        ]

        let input = AVAssetWriterInput(mediaType: .video, outputSettings: videoSettings)
        input.expectsMediaDataInRealTime = true

        let chosenFormat: OSType = pixelFormat ?? kCVPixelFormatType_32BGRA
        let sourceAttrs: [String: Any] = [
            kCVPixelBufferPixelFormatTypeKey as String: chosenFormat,
            kCVPixelBufferWidthKey as String: width,
            kCVPixelBufferHeightKey as String: height
        ]
        let adaptor = AVAssetWriterInputPixelBufferAdaptor(
            assetWriterInput: input,
            sourcePixelBufferAttributes: sourceAttrs
        )

        guard writer.canAdd(input) else {
            throw VideoRecorderError.cannotAddInput
        }
        writer.add(input)

        guard writer.startWriting() else {
            throw VideoRecorderError.cannotCreateWriter(writer.error?.localizedDescription ?? "startWriting returned false")
        }

        self.assetWriter = writer
        self.writerInput = input
        self.pixelBufferAdaptor = adaptor
        self.videoOutputURL = fileURL
        self.firstFrameRawPTS = nil
        self.lastFrameRawPTS = nil
        self.lastFrameRelativePTS = nil
        self.frameCount = 0
        self._isRecording = true
        self.isFinishingOrCancelled = false
    }

    /// Appends a video frame from CVPixelBuffer at frame timestamp in seconds.
    /// Normalizes presentation timestamps relative to the first captured frame at 0.0s.
    public func appendPixelBuffer(_ pixelBuffer: CVPixelBuffer, at timestampSec: Double) -> VideoAppendResult {
        writerLock.lock()
        defer { writerLock.unlock() }

        guard _isRecording, !isFinishingOrCancelled, let writer = assetWriter, let input = writerInput, let adaptor = pixelBufferAdaptor else {
            return .failed("Video recorder is not in recording state or is finishing/cancelled")
        }

        if writer.status == .failed {
            return .failed(writer.error?.localizedDescription ?? "Writer status is failed")
        }

        let rawPTS = CMTime(seconds: timestampSec, preferredTimescale: timescale)

        // Initialize zero-based presentation session on first frame
        if firstFrameRawPTS == nil {
            writer.startSession(atSourceTime: .zero)
            firstFrameRawPTS = rawPTS
        }

        guard let first = firstFrameRawPTS else {
            return .failed("Missing first frame PTS")
        }

        let relativePTS = CMTimeSubtract(rawPTS, first)
        let relativeSec = CMTimeGetSeconds(relativePTS)

        if !input.isReadyForMoreMediaData {
            var waitedUs = 0
            while !input.isReadyForMoreMediaData && waitedUs < 50_000 {
                usleep(5000)
                waitedUs += 5000
            }
            guard input.isReadyForMoreMediaData else {
                return .droppedBackpressure
            }
        }

        if adaptor.append(pixelBuffer, withPresentationTime: relativePTS) {
            frameCount += 1
            lastFrameRawPTS = rawPTS
            lastFrameRelativePTS = relativePTS
            return .appended(ptsSec: relativeSec)
        } else {
            let errMsg = writer.error?.localizedDescription ?? "Adaptor append failed"
            return .failed(errMsg)
        }
    }

    /// Finalizes MP4 video, validates non-empty frame count, and returns structured ScanPackageVideo metadata.
    public func finishRecording(completion: @escaping (Result<ScanPackageVideo, Error>) -> Void) {
        writerLock.lock()
        guard _isRecording, !isFinishingOrCancelled, let writer = assetWriter, let input = writerInput else {
            writerLock.unlock()
            completion(.failure(VideoRecorderError.notRecording))
            return
        }

        guard frameCount > 0 else {
            isFinishingOrCancelled = true
            _isRecording = false
            writer.cancelWriting()
            if let url = videoOutputURL {
                try? FileManager.default.removeItem(at: url)
            }
            writerLock.unlock()
            completion(.failure(VideoRecorderError.emptyVideo("Video frame count is 0")))
            return
        }

        isFinishingOrCancelled = true
        _isRecording = false
        input.markAsFinished()
        writerLock.unlock()

        writer.finishWriting { [weak self] in
            guard let self = self else { return }

            guard writer.status == .completed else {
                let err = writer.error ?? VideoRecorderError.writerFailed("Writer status is not completed (status=\(writer.status.rawValue))")
                completion(.failure(err))
                return
            }

            var durationSec = 0.0
            if let rel = self.lastFrameRelativePTS {
                durationSec = max(0.001, CMTimeGetSeconds(rel))
            }

            let startUptimeSec = self.firstFrameRawPTS != nil ? CMTimeGetSeconds(self.firstFrameRawPTS!) : 0.0
            let actualFPS = durationSec > 0 ? Double(self.frameCount) / durationSec : self.targetFPS
            let relativePath = "video/" + (self.videoOutputURL?.lastPathComponent ?? "recording.mp4")

            let videoMeta = ScanPackageVideo(
                videoPath: relativePath,
                codec: "h264",
                durationSec: durationSec,
                fps: actualFPS,
                startSessionPtsSec: startUptimeSec,
                timescale: Int(self.timescale)
            )
            completion(.success(videoMeta))
        }
    }

    /// Aborts and cancels writing immediately, cleaning up partial file.
    public func cancelRecording() {
        writerLock.lock()
        defer { writerLock.unlock() }

        guard _isRecording || isFinishingOrCancelled, let writer = assetWriter else { return }
        isFinishingOrCancelled = true
        _isRecording = false
        writer.cancelWriting()
        if let url = videoOutputURL {
            try? FileManager.default.removeItem(at: url)
        }
    }
}
#endif

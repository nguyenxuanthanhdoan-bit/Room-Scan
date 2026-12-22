import Foundation
import zlib
#if canImport(CoreVideo)
import CoreVideo
#endif

public enum DepthEncoderError: Error {
    case invalidDimensions
    case lockBaseAddressFailed
    case unsupportedPixelFormat
    case compressionFailed
}

/// Encodes metric depth maps to standard 16-bit grayscale PNG in millimeters (RoomScan Scan Package Contract v1.0).
public struct DepthEncoder {

    /// Converts an array of Float32 depth values (in meters) to uint16 millimeters.
    /// Values that are non-finite (NaN, Inf), negative, or exceed 65.535 meters are mapped strictly to 0.
    public static func convertFloatMetersToUInt16MM(
        depthMeters: [Float],
        width: Int,
        height: Int
    ) -> [UInt16] {
        precondition(depthMeters.count == width * height, "Depth buffer count must equal width * height")
        var uint16Array = [UInt16](repeating: 0, count: depthMeters.count)

        for i in 0..<depthMeters.count {
            let z = depthMeters[i]
            if !z.isFinite || z <= 0.0 || z > 65.535 {
                uint16Array[i] = 0
            } else {
                let mm = Int((Double(z) * 1000.0).rounded())
                uint16Array[i] = UInt16(clamping: mm)
            }
        }
        return uint16Array
    }

    #if canImport(CoreVideo)
    /// Converts a CVPixelBuffer of format kCVPixelFormatType_DepthFloat32 to uint16 millimeters.
    public static func convertPixelBufferToUInt16MM(
        pixelBuffer: CVPixelBuffer
    ) throws -> (pixels: [UInt16], width: Int, height: Int) {
        let status = CVPixelBufferLockBaseAddress(pixelBuffer, .readOnly)
        guard status == kCVReturnSuccess else {
            throw DepthEncoderError.lockBaseAddressFailed
        }
        defer { CVPixelBufferUnlockBaseAddress(pixelBuffer, .readOnly) }

        guard let baseAddress = CVPixelBufferGetBaseAddress(pixelBuffer) else {
            throw DepthEncoderError.lockBaseAddressFailed
        }

        let width = CVPixelBufferGetWidth(pixelBuffer)
        let height = CVPixelBufferGetHeight(pixelBuffer)
        let bytesPerRow = CVPixelBufferGetBytesPerRow(pixelBuffer)
        let format = CVPixelBufferGetPixelFormatType(pixelBuffer)

        guard format == kCVPixelFormatType_DepthFloat32 || format == kCVPixelFormatType_OneComponent32Float else {
            throw DepthEncoderError.unsupportedPixelFormat
        }

        var uint16Array = [UInt16](repeating: 0, count: width * height)
        let floatBuffer = baseAddress.assumingMemoryBound(to: UInt8.self)

        for row in 0..<height {
            let rowStart = floatBuffer.advanced(by: row * bytesPerRow)
            let rowFloats = UnsafeRawPointer(rowStart).assumingMemoryBound(to: Float.self)
            for col in 0..<width {
                let z = rowFloats[col]
                let idx = row * width + col
                if !z.isFinite || z <= 0.0 || z > 65.535 {
                    uint16Array[idx] = 0
                } else {
                    let mm = Int((Double(z) * 1000.0).rounded())
                    uint16Array[idx] = UInt16(clamping: mm)
                }
            }
        }

        return (uint16Array, width, height)
    }
    #endif

    /// Encodes an array of UInt16 millimeter depth pixels into a standard 16-bit single-channel PNG file.
    public static func encode16BitGrayscalePNG(
        width: Int,
        height: Int,
        pixels: [UInt16]
    ) throws -> Data {
        precondition(pixels.count == width * height, "Pixels count must equal width * height")
        precondition(width > 0 && height > 0, "Dimensions must be positive")

        var png = Data([0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A])

        // IHDR Chunk: 16-bit depth, color type 0 (grayscale)
        var ihdr = Data("IHDR".utf8)
        var w = UInt32(width).bigEndian
        var h = UInt32(height).bigEndian
        ihdr.append(Data(bytes: &w, count: 4))
        ihdr.append(Data(bytes: &h, count: 4))
        ihdr.append(contentsOf: [16, 0, 0, 0, 0]) // 16-bit, grayscale, deflate, filter 0, interlace 0
        let ihdrCRC = crc32Checksum(ihdr).bigEndian
        var ihdrLen = UInt32(ihdr.count - 4).bigEndian
        png.append(Data(bytes: &ihdrLen, count: 4))
        png.append(ihdr)
        var ihdrCrcData = ihdrCRC
        png.append(Data(bytes: &ihdrCrcData, count: 4))

        // Raw Scanlines: filter byte 0 followed by 16-bit big-endian pixels
        var rawScanlines = Data(capacity: height * (1 + width * 2))
        for row in 0..<height {
            rawScanlines.append(0) // filter type 0: None
            for col in 0..<width {
                var val = pixels[row * width + col].bigEndian
                rawScanlines.append(Data(bytes: &val, count: 2))
            }
        }

        // Deflate compression
        let compressed = try deflateData(rawScanlines)

        // IDAT Chunk
        var idat = Data("IDAT".utf8)
        idat.append(compressed)
        let idatCRC = crc32Checksum(idat).bigEndian
        var idatLen = UInt32(compressed.count).bigEndian
        png.append(Data(bytes: &idatLen, count: 4))
        png.append(idat)
        var idatCrcData = idatCRC
        png.append(Data(bytes: &idatCrcData, count: 4))

        // IEND Chunk
        let iend = Data("IEND".utf8)
        let iendCRC = crc32Checksum(iend).bigEndian
        var iendLen = UInt32(0).bigEndian
        png.append(Data(bytes: &iendLen, count: 4))
        png.append(iend)
        var iendCrcData = iendCRC
        png.append(Data(bytes: &iendCrcData, count: 4))

        return png
    }

    /// Helper computing CRC32 checksum for PNG chunks
    private static func crc32Checksum(_ data: Data) -> UInt32 {
        return UInt32(zlib.crc32(0, [UInt8](data), uInt(data.count)))
    }

    /// Compresses uncompressed scanline data using zlib deflate
    private static func deflateData(_ data: Data) throws -> Data {
        var stream = z_stream()
        let initStatus = deflateInit_(&stream, Z_DEFAULT_COMPRESSION, ZLIB_VERSION, Int32(MemoryLayout<z_stream>.size))
        guard initStatus == Z_OK else {
            throw DepthEncoderError.compressionFailed
        }
        defer { deflateEnd(&stream) }

        var compressed = Data(capacity: data.count / 2)
        let bufferSize = 16384
        var buffer = [UInt8](repeating: 0, count: bufferSize)

        try data.withUnsafeBytes { rawBytes in
            guard let baseIn = rawBytes.bindMemory(to: UInt8.self).baseAddress else {
                throw DepthEncoderError.compressionFailed
            }
            stream.next_in = UnsafeMutablePointer<UInt8>(mutating: baseIn)
            stream.avail_in = uInt(data.count)

            repeat {
                try buffer.withUnsafeMutableBytes { outBytes in
                    guard let baseOut = outBytes.bindMemory(to: UInt8.self).baseAddress else {
                        throw DepthEncoderError.compressionFailed
                    }
                    stream.next_out = baseOut
                    stream.avail_out = uInt(bufferSize)
                    let status = deflate(&stream, Z_FINISH)
                    guard status == Z_OK || status == Z_STREAM_END else {
                        throw DepthEncoderError.compressionFailed
                    }
                    let have = bufferSize - Int(stream.avail_out)
                    compressed.append(baseOut, count: have)
                }
            } while stream.avail_out == 0
        }

        return compressed
    }
}

import Foundation
import zlib
#if canImport(CoreVideo)
import CoreVideo
#endif

public enum ImageEncoderError: Error {
    case invalidDimensions
    case lockBaseAddressFailed
    case unsupportedPixelFormat
    case compressionFailed
}

/// Encodes RGB color images into standard 24-bit PNG files.
public struct ImageEncoder {

    /// Encodes an array of raw RGB UInt8 bytes (3 bytes per pixel: R, G, B) into a standard 24-bit RGB PNG file.
    public static func encode24BitRGBPNG(
        width: Int,
        height: Int,
        rgbBytes: [UInt8]
    ) throws -> Data {
        precondition(rgbBytes.count == width * height * 3, "rgbBytes count must equal width * height * 3")
        precondition(width > 0 && height > 0, "Dimensions must be positive")

        var png = Data([0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A])

        // IHDR Chunk: 8-bit depth, color type 2 (RGB truecolor)
        var ihdr = Data("IHDR".utf8)
        var w = UInt32(width).bigEndian
        var h = UInt32(height).bigEndian
        ihdr.append(Data(bytes: &w, count: 4))
        ihdr.append(Data(bytes: &h, count: 4))
        ihdr.append(contentsOf: [8, 2, 0, 0, 0]) // 8-bit, RGB, deflate, filter 0, interlace 0
        let ihdrCRC = crc32Checksum(ihdr).bigEndian
        var ihdrLen = UInt32(ihdr.count - 4).bigEndian
        png.append(Data(bytes: &ihdrLen, count: 4))
        png.append(ihdr)
        var ihdrCrcData = ihdrCRC
        png.append(Data(bytes: &ihdrCrcData, count: 4))

        // Raw Scanlines: filter byte 0 followed by RGB triples
        var rawScanlines = Data(capacity: height * (1 + width * 3))
        for row in 0..<height {
            rawScanlines.append(0) // filter type 0: None
            let start = row * width * 3
            let end = start + width * 3
            rawScanlines.append(contentsOf: rgbBytes[start..<end])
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

    #if canImport(CoreVideo)
    /// Converts a BGRA CVPixelBuffer into an array of RGB bytes (stripping alpha and swapping B and R).
    public static func convertBGRAPixelBufferToRGB(
        pixelBuffer: CVPixelBuffer
    ) throws -> (rgbBytes: [UInt8], width: Int, height: Int) {
        let status = CVPixelBufferLockBaseAddress(pixelBuffer, .readOnly)
        guard status == kCVReturnSuccess else {
            throw ImageEncoderError.lockBaseAddressFailed
        }
        defer { CVPixelBufferUnlockBaseAddress(pixelBuffer, .readOnly) }

        guard let baseAddress = CVPixelBufferGetBaseAddress(pixelBuffer) else {
            throw ImageEncoderError.lockBaseAddressFailed
        }

        let width = CVPixelBufferGetWidth(pixelBuffer)
        let height = CVPixelBufferGetHeight(pixelBuffer)
        let bytesPerRow = CVPixelBufferGetBytesPerRow(pixelBuffer)
        let format = CVPixelBufferGetPixelFormatType(pixelBuffer)

        guard format == kCVPixelFormatType_32BGRA else {
            throw ImageEncoderError.unsupportedPixelFormat
        }

        var rgbBytes = [UInt8](repeating: 0, count: width * height * 3)
        let bgraBuffer = baseAddress.assumingMemoryBound(to: UInt8.self)

        for row in 0..<height {
            let rowStart = bgraBuffer.advanced(by: row * bytesPerRow)
            for col in 0..<width {
                let bgraIdx = col * 4
                let b = rowStart[bgraIdx + 0]
                let g = rowStart[bgraIdx + 1]
                let r = rowStart[bgraIdx + 2]

                let rgbIdx = (row * width + col) * 3
                rgbBytes[rgbIdx + 0] = r
                rgbBytes[rgbIdx + 1] = g
                rgbBytes[rgbIdx + 2] = b
            }
        }

        return (rgbBytes, width, height)
    }
    #endif

    private static func crc32Checksum(_ data: Data) -> UInt32 {
        return UInt32(zlib.crc32(0, [UInt8](data), uInt(data.count)))
    }

    private static func deflateData(_ data: Data) throws -> Data {
        var stream = z_stream()
        let initStatus = deflateInit_(&stream, Z_DEFAULT_COMPRESSION, ZLIB_VERSION, Int32(MemoryLayout<z_stream>.size))
        guard initStatus == Z_OK else {
            throw ImageEncoderError.compressionFailed
        }
        defer { deflateEnd(&stream) }

        var compressed = Data(capacity: data.count / 2)
        let bufferSize = 16384
        var buffer = [UInt8](repeating: 0, count: bufferSize)

        try data.withUnsafeBytes { rawBytes in
            guard let baseIn = rawBytes.bindMemory(to: UInt8.self).baseAddress else {
                throw ImageEncoderError.compressionFailed
            }
            stream.next_in = UnsafeMutablePointer<UInt8>(mutating: baseIn)
            stream.avail_in = uInt(data.count)

            repeat {
                try buffer.withUnsafeMutableBytes { outBytes in
                    guard let baseOut = outBytes.bindMemory(to: UInt8.self).baseAddress else {
                        throw ImageEncoderError.compressionFailed
                    }
                    stream.next_out = baseOut
                    stream.avail_out = uInt(bufferSize)
                    let status = deflate(&stream, Z_FINISH)
                    guard status == Z_OK || status == Z_STREAM_END else {
                        throw ImageEncoderError.compressionFailed
                    }
                    let have = bufferSize - Int(stream.avail_out)
                    compressed.append(baseOut, count: have)
                }
            } while stream.avail_out == 0
        }

        return compressed
    }
}

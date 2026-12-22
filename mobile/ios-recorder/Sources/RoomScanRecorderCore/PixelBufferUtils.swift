import Foundation

/// Utilities for reading raw pixel buffers taking row padding (bytesPerRow) and pixel formats into account.
public struct PixelBufferUtils {

    /// Reads a 32-bit float depth map from memory, respecting row stride (bytesPerRow padding).
    /// Returns a contiguous 1D array of Float32 in meters with size (width * height).
    public static func extractDepthFloatMeters(
        from baseAddress: UnsafeRawPointer,
        width: Int,
        height: Int,
        bytesPerRow: Int
    ) -> [Float] {
        precondition(width > 0 && height > 0, "Width and height must be positive")
        precondition(bytesPerRow >= width * MemoryLayout<Float32>.size, "bytesPerRow is smaller than row width")

        var floats = [Float](repeating: 0.0, count: width * height)
        for y in 0..<height {
            let rowSource = baseAddress.advanced(by: y * bytesPerRow).assumingMemoryBound(to: Float32.self)
            let destOffset = y * width
            for x in 0..<width {
                floats[destOffset + x] = rowSource[x]
            }
        }
        return floats
    }

    /// Converts BiPlanar YCbCr (Y plane + interleaved CbCr plane) into 24-bit RGB pixels,
    /// resampled to target dimensions (targetWidth x targetHeight) and respecting row padding.
    /// Standard BT.601 conversion formula is applied with proper clamping to [0, 255].
    public static func convertBiPlanarYCbCrToRGB(
        yBaseAddress: UnsafeRawPointer,
        yBytesPerRow: Int,
        cbCrBaseAddress: UnsafeRawPointer,
        cbCrBytesPerRow: Int,
        srcWidth: Int,
        srcHeight: Int,
        targetWidth: Int,
        targetHeight: Int
    ) -> [UInt8] {
        precondition(srcWidth > 0 && srcHeight > 0, "Source dimensions must be positive")
        precondition(targetWidth > 0 && targetHeight > 0, "Target dimensions must be positive")
        precondition(yBytesPerRow >= srcWidth, "yBytesPerRow must be at least srcWidth")
        precondition(cbCrBytesPerRow >= (srcWidth / 2) * 2, "cbCrBytesPerRow must be at least srcWidth")

        var rgbBytes = [UInt8](repeating: 0, count: targetWidth * targetHeight * 3)

        let scaleX = Double(srcWidth) / Double(targetWidth)
        let scaleY = Double(srcHeight) / Double(targetHeight)

        for ty in 0..<targetHeight {
            let sy = min(srcHeight - 1, Int(Double(ty) * scaleY))
            let yRow = yBaseAddress.advanced(by: sy * yBytesPerRow).assumingMemoryBound(to: UInt8.self)
            
            // CbCr is subsampled 2x2: sy / 2
            let scbcrY = min((srcHeight / 2) - 1, sy / 2)
            let cbcrRow = cbCrBaseAddress.advanced(by: scbcrY * cbCrBytesPerRow).assumingMemoryBound(to: UInt8.self)

            let destRowOffset = ty * targetWidth * 3

            for tx in 0..<targetWidth {
                let sx = min(srcWidth - 1, Int(Double(tx) * scaleX))
                let yVal = Float(yRow[sx])

                // CbCr interleaved: index 2*(sx/2) is Cb, 2*(sx/2)+1 is Cr
                let scbcrX = min((srcWidth / 2) - 1, sx / 2)
                let cbVal = Float(cbcrRow[scbcrX * 2]) - 128.0
                let crVal = Float(cbcrRow[scbcrX * 2 + 1]) - 128.0

                // BT.601 standard conversion
                let rFloat = yVal + 1.402 * crVal
                let gFloat = yVal - 0.344136 * cbVal - 0.714136 * crVal
                let bFloat = yVal + 1.772 * cbVal

                let r = UInt8(max(0.0, min(255.0, round(rFloat))))
                let g = UInt8(max(0.0, min(255.0, round(gFloat))))
                let b = UInt8(max(0.0, min(255.0, round(bFloat))))

                let pxOffset = destRowOffset + tx * 3
                rgbBytes[pxOffset] = r
                rgbBytes[pxOffset + 1] = g
                rgbBytes[pxOffset + 2] = b
            }
        }

        return rgbBytes
    }

    /// Converts 32-bit BGRA buffer into 24-bit RGB pixels,
    /// resampled to target dimensions (targetWidth x targetHeight) and respecting bytesPerRow row padding.
    public static func convertBGRAToRGB(
        baseAddress: UnsafeRawPointer,
        width: Int,
        height: Int,
        bytesPerRow: Int,
        targetWidth: Int,
        targetHeight: Int
    ) -> [UInt8] {
        precondition(width > 0 && height > 0, "Source dimensions must be positive")
        precondition(targetWidth > 0 && targetHeight > 0, "Target dimensions must be positive")
        precondition(bytesPerRow >= width * 4, "bytesPerRow must be at least width * 4")

        var rgbBytes = [UInt8](repeating: 0, count: targetWidth * targetHeight * 3)

        let scaleX = Double(width) / Double(targetWidth)
        let scaleY = Double(height) / Double(targetHeight)

        for ty in 0..<targetHeight {
            let sy = min(height - 1, Int(Double(ty) * scaleY))
            let row = baseAddress.advanced(by: sy * bytesPerRow).assumingMemoryBound(to: UInt8.self)
            let destRowOffset = ty * targetWidth * 3

            for tx in 0..<targetWidth {
                let sx = min(width - 1, Int(Double(tx) * scaleX))
                let bgraOffset = sx * 4
                let b = row[bgraOffset]
                let g = row[bgraOffset + 1]
                let r = row[bgraOffset + 2]

                let pxOffset = destRowOffset + tx * 3
                rgbBytes[pxOffset] = r
                rgbBytes[pxOffset + 1] = g
                rgbBytes[pxOffset + 2] = b
            }
        }

        return rgbBytes
    }
}

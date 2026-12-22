import Foundation

/// Pinhole camera intrinsic parameters calibrated for a specific resolution.
public struct CameraIntrinsics: Codable, Equatable {
    public var width: Int
    public var height: Int
    public var fx: Double
    public var fy: Double
    public var cx: Double
    public var cy: Double

    public init(width: Int, height: Int, fx: Double, fy: Double, cx: Double, cy: Double) {
        precondition(width > 0 && height > 0, "Dimensions must be positive integers")
        precondition(fx > 0 && fy > 0, "Focal lengths must be positive")
        precondition(cx > 0 && cx < Double(width), "cx must be within (0, width)")
        precondition(cy > 0 && cy < Double(height), "cy must be within (0, height)")
        self.width = width
        self.height = height
        self.fx = fx
        self.fy = fy
        self.cx = cx
        self.cy = cy
    }

    /// Scales camera intrinsics from the current resolution to a target registered resolution (e.g. depth resolution).
    public func scaled(toTargetWidth targetW: Int, targetHeight targetH: Int) -> CameraIntrinsics {
        precondition(targetW > 0 && targetH > 0, "Target dimensions must be positive")
        let sx = Double(targetW) / Double(self.width)
        let sy = Double(targetH) / Double(self.height)

        return CameraIntrinsics(
            width: targetW,
            height: targetH,
            fx: self.fx * sx,
            fy: self.fy * sy,
            cx: self.cx * sx,
            cy: self.cy * sy
        )
    }

    /// Backprojects 2D pixel (u, v) with axial depth z (in meters) to 3D camera coordinate [x, y, z]
    public func backproject(u: Double, v: Double, depthMeters z: Double) -> [Double] {
        let x = (u - cx) * z / fx
        let y = (v - cy) * z / fy
        return [x, y, z]
    }

    /// Projects 3D camera coordinate [x, y, z] to 2D pixel (u, v)
    public func project(x: Double, y: Double, z: Double) -> (u: Double, v: Double)? {
        guard z > 1e-4 else { return nil }
        let u = fx * (x / z) + cx
        let v = fy * (y / z) + cy
        return (u, v)
    }
}

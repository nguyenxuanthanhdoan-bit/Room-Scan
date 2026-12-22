import Foundation
import simd

/// 4x4 Row-major Matrix for rigid spatial transformations.
public struct Matrix4x4: Equatable {
    /// 16 elements stored in row-major order: [r00, r01, r02, t0, r10, r11, r12, t1, r20, r21, r22, t2, 0, 0, 0, 1]
    public var elements: [Double]

    public init(elements: [Double]) {
        precondition(elements.count == 16, "Matrix4x4 requires exactly 16 elements")
        self.elements = elements
    }

    public static var identity: Matrix4x4 {
        return Matrix4x4(elements: [
            1, 0, 0, 0,
            0, 1, 0, 0,
            0, 0, 1, 0,
            0, 0, 0, 1
        ])
    }

    public subscript(row: Int, col: Int) -> Double {
        get { elements[row * 4 + col] }
        set { elements[row * 4 + col] = newValue }
    }

    /// Multiply two 4x4 matrices (C = A * B)
    public static func * (lhs: Matrix4x4, rhs: Matrix4x4) -> Matrix4x4 {
        var res = [Double](repeating: 0.0, count: 16)
        for i in 0..<4 {
            for j in 0..<4 {
                var sum = 0.0
                for k in 0..<4 {
                    sum += lhs[i, k] * rhs[k, j]
                }
                res[i * 4 + j] = sum
            }
        }
        return Matrix4x4(elements: res)
    }

    /// Transform a 3D point (homogenous [x, y, z, 1])
    public func transform(point: [Double]) -> [Double] {
        precondition(point.count == 3, "Point must have 3 coordinates [x, y, z]")
        let x = point[0]
        let y = point[1]
        let z = point[2]

        let tx = self[0, 0] * x + self[0, 1] * y + self[0, 2] * z + self[0, 3]
        let ty = self[1, 0] * x + self[1, 1] * y + self[1, 2] * z + self[1, 3]
        let tz = self[2, 0] * x + self[2, 1] * y + self[2, 2] * z + self[2, 3]
        return [tx, ty, tz]
    }

    /// Computes determinant of upper-left 3x3 rotation matrix
    public var rotationDeterminant: Double {
        let r00 = self[0, 0], r01 = self[0, 1], r02 = self[0, 2]
        let r10 = self[1, 0], r11 = self[1, 1], r12 = self[1, 2]
        let r20 = self[2, 0], r21 = self[2, 1], r22 = self[2, 2]
        return r00 * (r11 * r22 - r12 * r21) -
               r01 * (r10 * r22 - r12 * r20) +
               r02 * (r10 * r21 - r11 * r20)
    }

    /// Validates SO(3) rigidity: R^T * R = I and det(R) = +1
    public var isValidRigid: Bool {
        let det = rotationDeterminant
        if abs(det - 1.0) > 1e-3 { return false }

        // Check columns orthogonality
        for c1 in 0..<3 {
            for c2 in c1..<3 {
                let dot = self[0, c1] * self[0, c2] + self[1, c1] * self[1, c2] + self[2, c1] * self[2, c2]
                let expected = (c1 == c2) ? 1.0 : 0.0
                if abs(dot - expected) > 1e-3 { return false }
            }
        }
        return true
    }

    /// Converts to standard [[Double]] for JSON schema serialization
    public func to2DArray() -> [[Double]] {
        return [
            [self[0, 0], self[0, 1], self[0, 2], self[0, 3]],
            [self[1, 0], self[1, 1], self[1, 2], self[1, 3]],
            [self[2, 0], self[2, 1], self[2, 2], self[2, 3]],
            [self[3, 0], self[3, 1], self[3, 2], self[3, 3]]
        ]
    }
}

/// Change of Basis transformations between Apple ARKit runtime and RoomScan Contract.
public enum CoordinateTransformUtils {
    /// B_c: Camera basis transformation.
    /// Maps RoomScan optical camera frame (X right, Y down, Z forward) to ARKit camera frame (X right, Y up, Z back).
    /// B_c = diag(1, -1, -1, 1). Det = +1.0 (180 deg rotation about X).
    public static let cameraBasisChange = Matrix4x4(elements: [
        1,  0,  0, 0,
        0, -1,  0, 0,
        0,  0, -1, 0,
        0,  0,  0, 1
    ])

    /// B_w: World basis transformation.
    /// Maps ARKit world frame (Y up, X right, -Z forward) to RoomScan world frame (Z up, X right, Y forward).
    /// Det = +1.0 (90 deg rotation about X).
    public static let worldBasisChange = Matrix4x4(elements: [
        1, 0,  0, 0,
        0, 0, -1, 0,
        0, 1,  0, 0,
        0, 0,  0, 1
    ])

    /// Converts ARKit camera-to-world pose T_c2w(arkit) to RoomScan contract pose T_c2w(roomscan):
    /// T_c2w(roomscan) = B_w * T_c2w(arkit) * B_c
    public static func convertARKitPoseToRoomScan(arkitPose: Matrix4x4) -> Matrix4x4 {
        return worldBasisChange * arkitPose * cameraBasisChange
    }

    /// Helper converting simd_float4x4 (from ARFrame.camera.transform) to Matrix4x4
    public static func fromSimdFloat4x4(_ matrix: simd_float4x4) -> Matrix4x4 {
        // simd_float4x4 columns are matrix.columns.0, .1, .2, .3
        // RoomScan Matrix4x4 is row-major
        let c0 = matrix.columns.0
        let c1 = matrix.columns.1
        let c2 = matrix.columns.2
        let c3 = matrix.columns.3

        return Matrix4x4(elements: [
            Double(c0.x), Double(c1.x), Double(c2.x), Double(c3.x),
            Double(c0.y), Double(c1.y), Double(c2.y), Double(c3.y),
            Double(c0.z), Double(c1.z), Double(c2.z), Double(c3.z),
            Double(c0.w), Double(c1.w), Double(c2.w), Double(c3.w)
        ])
    }
}

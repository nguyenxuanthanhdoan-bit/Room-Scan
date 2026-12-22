# RoomScan AI — Scan Package Specification v1.0

Tài liệu đặc tả hợp đồng gói dữ liệu quét không gian (Scan Package Contract) cho RoomScan AI.
Đặc tả này kết nối giữa các ứng dụng thu thập dữ liệu (Mobile App Recorder) và động cơ tái dựng hình học không gian 3D (RoomScan 3D Reconstruction Engine).

---

## 1. Mục đích và Phạm vi (Scope & Purpose)

Gói quét (`Scan Package`) là một thư mục độc lập (self-contained folder) lưu trữ toàn bộ dữ liệu của một phiên quét phòng đơn lẻ.
Gói quét được thiết kế theo các nguyên tắc:
1. **Độc lập và Di động (Portable & Self-Contained):** Mọi đường dẫn tài nguyên (ảnh RGB, depth, video, v.v.) bên trong gói đều là đường dẫn tương đối trỏ từ thư mục gốc của gói. Gói có thể được nén (.zip), di chuyển, sao chép sang bất kỳ máy chủ hoặc đường dẫn thư mục nào mà không bị đứt gãy tham chiếu. Tuyệt đối cấm dùng đường dẫn tuyệt đối hoặc path traversal (`../`).
2. **Khớp nối theo Thời gian thực và Bằng chứng Đồng bộ (Timestamp & Sync Evidence):** Các khung hình RGB, bản đồ độ sâu (depth) và tư thế máy ảnh (camera pose) được liên kết chặt chẽ qua timestamp thực tế (tính bằng giây từ một clock đơn điệu), **tuyệt đối không ghép nối theo chỉ số mảng (file index) hoặc thứ tự sắp xếp tên file**. Mỗi khung hình lưu bằng chứng độ lệch thời gian (`sensor_sync`) và gói quy định dung sai tối đa (`max_allowed_timestamp_diff_sec`).
3. **Trung thực về Cảm biến (Sensor Truthfulness):** Khai báo rõ ràng năng lực cảm biến (`capabilities`). Nếu nguồn dữ liệu không có IMU hoặc Depth phần cứng, gói không được tự ý tạo dữ liệu giả mạo (no mock/fake data). Gói khai thiếu cảm biến sẽ được validator báo `CAPABILITY_UNSUPPORTED` và dừng an toàn; khai có mà thiếu dữ liệu sẽ bị từ chối là gói lỗi.
4. **Không phụ thuộc Backend/Cloud:** Cấu trúc JSON gọn nhẹ, tập trung thuần túy vào hình học và cảm biến của một phiên quét phòng, không chứa các trường logic người dùng/tài khoản.

---

## 2. Cấu trúc Thư mục Gói Quét (Package Layout)

Một gói quét chuẩn v1 có cấu trúc thư mục như sau:

```
<scan_package_directory>/
├── manifest.json              # File manifest chính, tuân thủ scan_package.v1.json
├── rgb/                       # Thư mục chứa các khung hình RGB (PNG hoặc JPEG)
│   ├── frame_000000.png
│   ├── frame_000001.png
│   └── ...
├── depth/                     # Thư mục chứa các bản đồ độ sâu (PNG uint16 trong milimét)
│   ├── frame_000000.png
│   ├── frame_000001.png
│   └── ...
├── video/                     # (Chỉ có khi capabilities.has_video=true) Video stream MP4/MOV
│   └── capture.mp4
└── metadata/                  # (Chỉ có khi capabilities.has_imu=true hoặc cảm biến phụ)
    └── imu.csv                # Luồng IMU thô (chỉ khi có phần cứng thật)
```

---

## 3. Hệ Quy Chiếu và Đơn Vị Đo (Coordinate Systems & Units)

### 3.1. Đơn vị đo (Units)
* **Khoảng cách và Tọa độ Không gian:** Mét ($m$).
* **Giá trị Chiều sâu (Depth):** Milimét ($mm$), lưu dưới dạng số nguyên không dấu 16-bit (`uint16`). Khi chuyển đổi sang mét: $z_{\text{meter}} = \text{pixel\_value} / 1000.0$. Khóa cố định `depth_scale = 1000.0` và `invalid_depth_value = 0` cho profile `uint16_mm`.
* **Thời gian (Timestamps):** Giây ($s$), lưu dưới dạng số thực dấu phẩy động độ chính xác kép (`float64`), tăng đơn điệu nghiêm ngặt từ một đồng hồ thu thập chuẩn (monotonic capture clock). Nghiêm cấm trùng lặp timestamp giữa các frame liên tiếp.
* **Gia tốc (IMU Accelerometer - nếu có):** $m/s^2$.
* **Vận tốc góc (IMU Gyroscope - nếu có):** $rad/s$.

### 3.2. Hệ quy chiếu Không gian (Coordinate Systems)

1. **Hệ tọa độ Thế giới (World Coordinate System):**
   * Hệ tọa độ Đề-các thuận tay phải (Right-handed Cartesian).
   * Căn chỉnh theo trọng lực (`right_handed_z_up_gravity_aligned`):
     * Trục $+Z$ hướng thẳng đứng lên trần nhà (chiều cao phòng).
     * Trục $+X$ và $+Y$ trải trên mặt phẳng sàn nằm ngang.
2. **Hệ tọa độ Máy ảnh (Camera Coordinate System):**
   * Mô hình máy ảnh lỗ kim tiêu chuẩn (`pinhole_opencv_x_right_y_down_z_forward`):
     * Tâm quang học tại $(c_x, c_y)$.
     * Trục $+X_{\text{cam}}$ hướng sang phải khung hình.
     * Trục $+Y_{\text{cam}}$ hướng xuống dưới khung hình.
     * Trục $+Z_{\text{cam}}$ hướng thẳng về phía trước theo trục quang học vào không gian (Axial Depth).
3. **Quy ước Tư thế Máy ảnh (Camera Pose Convention):**
   * Ma trận tư thế lưu trong gói là ma trận chuyển đổi từ hệ tọa độ máy ảnh sang hệ tọa độ thế giới: **`T_c2w` (Camera-to-World)** kích thước $4 \times 4$:
     $$P_{\text{world}} = R_{c \to w} \cdot P_{\text{cam}} + t_{c \to w}$$
   * Trong đó:
     * $R_{c \to w} \in SO(3)$ là ma trận quay trực giao ($R^T R = I_3$, $\det(R) = +1.0$).
     * $t_{c \to w} \in \mathbb{R}^3$ là vector vị trí tâm quang học của máy ảnh trong không gian thế giới tính bằng mét.
     * Hàng cuối cùng của ma trận $4 \times 4$ bắt buộc là `[0.0, 0.0, 0.0, 1.0]`.
   * Động cơ TSDF RoomScan sẽ tự động lấy ma trận nghịch đảo $T_{w \to c} = (T_{c \to w})^{-1}$ khi tích hợp vào thể tích TSDF.

---

## 4. Định nghĩa Độ Sâu, Đồng Bộ và Lọc Giới Hạn (Depth & Synchronization)

### 4.1. Bản chất Độ sâu (Depth Nature)
* **Loại độ sâu:** **`axial_z`** (khoảng cách trực giao dọc theo trục quang học $Z_{\text{cam}}$, không phải khoảng cách bán kính cầu Euclidean).
* **Định dạng:** Ảnh đơn kênh 16-bit (`uint16`).
* **Giá trị không hợp lệ:** $0$ đại diện cho pixel không đo được độ sâu, pixel bị che khuất hoặc vượt ngoài tầm đo.
* **Khoảng đo vật lý khai báo:** $[min\_valid\_depth\_m, max\_valid\_depth\_m]$ hữu hạn với $0 < min < max$.
* **Mối quan hệ với bộ lọc CLI của Engine:**
  Bộ lọc thực tế áp dụng trong engine được tính bằng giao giữa giới hạn gói và giới hạn CLI:
  $$\text{effective\_depth\_min} = \max(\text{package\_min}, \text{cli\_min})$$
  $$\text{effective\_depth\_max} = \min(\text{package\_max}, \text{cli\_max})$$
  Điều này bảo đảm CLI không thể mở rộng khoảng đo vượt quá giới hạn vật lý của cảm biến được khai báo trong gói. Dải hiệu lực này được tính toán một lần, sử dụng đồng nhất cho cả bước auto-bounds prepass và TSDF integration, và được lưu vết trong manifest kết quả. Nếu $\text{effective\_depth\_min} \ge \text{effective\_depth\_max}$ (giao rỗng), engine lập tức dừng với lỗi `ValueError` trước khi cấp phát tài nguyên. Mọi pixel ngoài khoảng hiệu dụng đều bị triệt tiêu về $0$.

### 4.2. Đăng ký Cảm biến (Sensor Registration)
* Bản đồ độ sâu phải được căn chỉnh đồng nhất với khung hình RGB tương ứng (`aligned_to_rgb`). Mỗi pixel $(u, v)$ trên ảnh depth tương ứng với pixel $(u, v)$ trên ảnh RGB và dùng chung thông số nội tại máy ảnh (Camera Intrinsics).

### 4.3. Bằng chứng Đồng bộ Thời gian (Sensor Synchronization Evidence)
* Gói phải khai báo trường `synchronization`:
  ```json
  "synchronization": {
    "clock_type": "monotonic_capture_session",
    "max_allowed_timestamp_diff_sec": 0.05
  }
  ```
* Mỗi khung hình phải cung cấp trường `sensor_sync` ghi nhận độ lệch thời gian thực tế giữa RGB, Depth và Pose:
  ```json
  "sensor_sync": {
    "depth_timestamp": 8098.954,
    "depth_delta_sec": 0.000,
    "pose_timestamp": 8098.950,
    "pose_delta_sec": 0.004,
    "intrinsics_delta_sec": 0.000,
    "max_delta_sec": 0.004
  }
  ```
* Nếu bất kỳ độ lệch nào $|\Delta t| > \text{max\_allowed\_timestamp\_diff\_sec}$ hoặc mang giá trị không hữu hạn (NaN, Inf), trình kiểm tra sẽ từ chối gói là dữ liệu lệch đồng bộ hoặc không hợp lệ. Đối với profile `synchronized_rgbd_pose_v1`, đối tượng `sensor_sync` cùng các trường độ lệch tương ứng là bắt buộc trên 100% khung hình. Khai báo timestamp gốc (`depth_timestamp`, `pose_timestamp`) nếu có phải nhất quán toán học với timestamp khung hình và delta tương ứng.

---

## 5. Các Cấu Hình (Profiles)

### Profile Hỗ trợ Thực tế: `synchronized_rgbd_pose_v1`
* **Mục đích:** Profile nạp dữ liệu duy nhất mà engine hiện tại hỗ trợ để dựng mesh 3D.
* **Năng lực bắt buộc:**
  * `has_rgb: true`
  * `has_depth: true`
  * `has_pose: true`
* **Dữ liệu Video / IMU:** Không bắt buộc (`has_video: false`, `has_imu: false` khi sử dụng adapter offline). Nếu khai `has_imu: true`, bắt buộc phải có file IMU thật trong metadata. Nếu khai `has_video: true`, bắt buộc phải có file video trong `video.video_path`.
* **Phạm vi kiểm chứng hình học:** Độ chính xác hình học được kiểm chứng qua các synthetic planar fixtures trong bộ unit test (sai số trung bình < 1 mm) và độ lệch median 1.48 cm đo đối chiếu với mesh tham chiếu LiDAR nội bộ của cùng scene ARKitScenes. Đây là kết quả kiểm chứng hình học trên dữ liệu chuẩn, không phải lời hứa bảo đảm độ chính xác tuyệt đối trên video quay tự do bằng điện thoại thực tế.

### Profile Dự thảo cho Thiết bị Thu thập: `app_recorder_video_pose_v1`
* **Mục đích:** Dự thảo đặc tả cho ứng dụng di động (Flutter / Native Recorder) ghi hình trực tiếp trên điện thoại thật ở giai đoạn sau (T005).
* **Năng lực dự kiến:** `has_video: true`, `has_pose: true`.
* **Tình trạng:** Hiện chưa được triển khai trong engine offline hiện tại (`PROFILE_NOT_IMPLEMENTED`).

---

## 6. Chính sách Xử lý Cảm biến (Sensor Capability Enforcement)

1. **Khai thiếu cảm biến (`has_depth=false` hoặc `has_pose=false`):**
   - Trình kiểm tra `scan_package_validator.py` xác nhận gói hợp lệ về mặt cấu trúc (`valid: true`), nhưng trả về trạng thái **`pipeline_compatible: false`** với mã **`CAPABILITY_UNSUPPORTED`**.
   - Động cơ tái dựng từ chối chạy và giải thích rõ nguyên nhân: cần có cảm biến đo sâu và tư thế để tái dựng hình học mét thật.
   - **Tuyệt đối không chạy pipeline stub, không tạo mesh hộp giả mạo, không bịa đặt dữ liệu depth/pose.**
2. **Khai có cảm biến nhưng thiếu dữ liệu thật:**
   - Nếu `has_depth=true` mà frame thiếu `depth_path` hoặc file không tồn tại: báo lỗi dữ liệu (`valid: false`).
   - Nếu `has_pose=true` mà frame thiếu `pose_c2w`: báo lỗi dữ liệu (`valid: false`).
   - Nếu `has_imu=true` mà thiếu file IMU: báo lỗi dữ liệu (`valid: false`).

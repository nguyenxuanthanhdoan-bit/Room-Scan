# RoomScan iOS LiDAR Recorder Prototype (Vòng 5)

Nguyên mẫu ứng dụng thu thập dữ liệu quét phòng chuẩn hóa cho RoomScan AI trên các thiết bị iOS/iPadOS trang bị cảm biến LiDAR.

---

## 1. Mục tiêu & Phạm vi

- **Thu thập dữ liệu đồng bộ:** Chụp RGB, Scene Depth (LiDAR raw), Video MP4 H.264, Camera Intrinsics thực từ cảm biến, và 6DoF Pose trên cùng phiên ARKit (`ARFrame`).
- **Chuẩn hóa hệ tọa độ:** Chuyển đổi trực tiếp từ quy ước ARKit sang chuẩn hợp đồng RoomScan AI (`right_handed_z_up_gravity_aligned` và camera pinhole OpenCV `+Z` forward) bảo toàn nhóm Lie $SO(3)$ với $\det(B_w) = +1.0, \det(B_c) = +1.0$.
- **Kiến trúc Single-Owner Coordinator ([CaptureSessionCoordinator.swift](file:///Users/test/Documents/SCIC/RoomScan/mobile/ios-recorder/Sources/RoomScanRecorderCore/CaptureSessionCoordinator.swift)):**
  - Quản lý toàn bộ vòng đời phiên ghi nhận trên một `coordinatorQueue` tuần tự duy nhất.
  - **Cổng tiếp nhận Ingress không khóa chặn (Camera Ingress Gate):** Kiểm tra dung lượng hàng đợi `_currentIngressCount < maxIngressBuffers` (mặc định 2) **trước khi** async vào queue, drop ngay lập tức khi đầy (`.ingressQueueFull`) mà không tạo closure giữ `CVPixelBuffer` trong RAM.
  - **Cấu hình Video động từ Buffer thực (Dynamic Buffer Config):** Tự động đọc kích thước và định dạng pixel từ buffer camera đầu tiên để mở writer tương thích (`420YpCbCr` hoặc `32BGRA`), kiểm soát chặt chẽ tính nhất quán giữa các frame.
  - **Khóa luồng đệ quy nội bộ & Fail-safe Video:** Đồng bộ tuyệt đối giữa `appendPixelBuffer`, `finishRecording` và `cancelRecording`. Mọi lỗi ghi video đều kích hoạt `abortSession` ngay lập tức, không bao giờ xuất gói video hỏng.
  - **Rào chắn thế hệ phiên (Generation Fence) & Ngăn ngừa ghi manifest khi Abort:** Đổi cờ `_isSessionCancelled = true` đồng bộ ngay lập tức khi abort; triple guard trong `handleFinalize` đảm bảo không bao giờ ghi `manifest.json` ra đĩa nếu phiên đã bị abort trong cùng thế hệ.
- **Xử lý pixel thực, không mock:**
  - Trích xuất depth float32 tôn trọng row stride padding (`bytesPerRow`), lọc an toàn $\le 0$, $> 65.535\text{m}$, $\text{NaN}, \pm\infty \to 0$.
  - Chuyển đổi biplanar YCbCr 420 (Plane 0 Y, Plane 1 CbCr) hoặc 32BGRA sang 24-bit RGB thực theo chuẩn BT.601, tôn trọng plane strides `yBytesPerRow` và `cbCrBytesPerRow`, resample chính xác về lưới depth ($256 \times 192$).
- **Mã hóa không phụ thuộc thư viện ngoài:** Tự sinh ảnh PNG 16-bit đơn kênh (uint16 mm) và PNG 24-bit RGB bằng thư viện hệ thống `zlib`.
- **Ghi Video MP4 H.264 đồng bộ:** Sử dụng `AVAssetWriter` ghi video stream trực tiếp từ camera, chuẩn hóa timestamp đơn điệu sang presentation timestamp (PTS) với epoch $0.0$s và timescale 600.
- **Quản lý hàng đợi giới hạn & Ghi trực tiếp xuống đĩa:**
  - Bounded in-flight queue (`maxInFlightFrames = 2`): khi worker bận, frame đến bị loại ngay trên luồng capture, không giữ `CVPixelBuffer` trong bộ nhớ.
  - Ghi streaming file ảnh xuống đĩa ngay khi mã hóa xong, không tích lũy buffer trong RAM.
  - Cơ chế drain trước khi finalize: chỉ ghi `manifest.json` sau khi toàn bộ in-flight frames và video writer hoàn tất.
  - Từ chối phiên quét rỗng (0 frames) hoặc phiên bị ngắt quãng (`sessionWasInterrupted`).
- **Chính sách tracking nghiêm ngặt:** Chỉ chấp nhận trạng thái `.normal`; loại bỏ toàn bộ frame khi `.limited` hoặc `.lost`/`notAvailable` kèm bộ đếm sự kiện chi tiết.
- **Provenance trung thực:** Gói fixture tổng hợp ghi rõ `source.type = "synthetic_generator"`; gói thiết bị thật ghi `source.type = "real_device"` kèm cấu hình phần cứng thực tế.

---

## 2. Cấu trúc thư mục & Xcode Project

```
RoomScan/mobile/ios-recorder/
├── Package.swift                             # SPM manifest (macOS CLI testing & iOS library)
├── RoomScanRecorder.xcodeproj/               # Xcode project file (valid OpenStep format, 2 targets, Embed Frameworks)
│   └── project.pbxproj
├── generate_xcodeproj.py                     # Script tái lập Xcode project tự động với Embed Frameworks & CodeSignOnCopy
├── test_xcodeproj_structure.py               # Script kiểm tra tự động 7 tiêu chí cấu trúc target/link/embed/rpath
├── Info.plist                                # Quyền Camera, Files sharing, ARKit capabilities
├── Sources/
│   ├── RoomScanRecorderCore/                 # Thuật toán & I/O cốt lõi (Framework Target)
│   │   ├── TransformUtils.swift              # Ma trận 4x4, basis change Bw & Bc, SO(3)
│   │   ├── IntrinsicsUtils.swift             # Mô hình pinhole, scaling ma trận K
│   │   ├── DepthEncoder.swift                # Float meters -> uint16 mm & 16-bit PNG
│   │   ├── ImageEncoder.swift                # 24-bit RGB PNG encoder
│   │   ├── PixelBufferUtils.swift            # Xử lý CVPixelBuffer padded rows & YCbCr/BGRA -> RGB
│   │   ├── SyncTracker.swift                 # Giám sát timestamp, delta <= 0.05s, strict tracking
│   │   ├── CaptureSessionManager.swift       # Bounded queue, atomic reservation, disk streaming, drain
│   │   ├── VideoRecorder.swift               # Ghi MP4 H.264 qua AVAssetWriter, thread-safe lock & PTS
│   │   ├── CaptureSessionCoordinator.swift   # Single owner queue, Ingress Gate, Dynamic Buffer, Abort Guard
│   │   └── ScanPackageExporter.swift         # Xuất manifest.json & gói tự chứa theo JSON schema
│   ├── RoomScanRecorderApp/                  # Ứng dụng SwiftUI / ARKit cho thiết bị thật (App Target)
│   │   ├── ARRecorderSession.swift           # ARSessionDelegate, hardware checking, adapter tới coordinator
│   │   ├── ContentView.swift                 # SwiftUI UI: status, metrics, record toggle, share sheet
│   │   └── RoomScanRecorderApp.swift         # Điểm vào ứng dụng iOS (@main)
│   └── RoomScanRecorderTests/                # Bộ kiểm thử tự động 9 suite độc lập
│       └── main.swift
└── README.md
```

---

## 3. Trạng thái kiểm chứng môi trường

- **Swift Core & SPM Test Runner (Host CLI):** `PASS 100%` (Apple Swift 6.2.3, macOS arm64, 9/9 Suites đạt).
- **Cấu trúc Xcode Project (Target/Link/Embed/Rpath):** `PASS 100%` qua `test_xcodeproj_structure.py`.
- **iOS App Target Build:** `PENDING_XCODE`  
  *Môi trường máy host hiện tại cài đặt `CommandLineTools` (`/usr/bin/swift`, `clang`), chưa có `Xcode.app` và `xcodebuild` trong `/Applications`. Dự án đã cấu hình hoàn chỉnh `RoomScanRecorder.xcodeproj` (2 target: Core Framework + App, liên kết `PBXCopyFilesBuildPhase` Embed Frameworks với `CodeSignOnCopy`).*
- **Quét phòng thực tế (Level B):** `PENDING_DEVICE`  
  *Cần thiết bị iPhone/iPad Pro có LiDAR vật lý và tài khoản Apple Developer để nạp ứng dụng và thu dữ liệu thật.*

---

## 4. Hướng dẫn kiểm thử Mức A trên Mac CLI

Chạy bộ kiểm thử 9 suite trực tiếp qua SPM (không phụ thuộc Xcode hay thiết bị):

```bash
cd RoomScan/mobile/ios-recorder
swift run --scratch-path /private/tmp/scic-t005-swift-build RoomScanRecorderTests \
  --output-dir /Users/test/Documents/SCIC/RoomScan/outputs/T005/rev5/fixtures/synthetic_package
```

Bộ kiểm thử sẽ thực thi 9 suite hoàn chỉnh:
1. Đổi hệ cơ sở ARKit sang RoomScan ($SO(3)$, $\det=+1.0$, optical $+Z \to$ world $+Y$).
2. Co giãn ma trận intrinsics bất đối xứng ($f_x \ne f_y, c_x \ne W/2$) và roundtrip chiếu 2D/3D.
3. Trích xuất buffer depth có row padding (`bytesPerRow > width * 4`), lọc NaN/Inf và mã hóa 16-bit PNG.
4. Chuyển đổi BiPlanar YCbCr / BGRA sang RGB có row padding, kiểm tra độ chính xác màu và mã hóa 24-bit PNG.
5. Giám sát đồng bộ `SessionSyncTracker` với chính sách nghiêm ngặt (chỉ chấp nhận `.normal`, loại bỏ `.limited` và `.lost`).
6. Điều phối vòng đời `CaptureSessionManager` (hàng đợi bounded 2 in-flight, token thế hệ phiên, drop trước reservation, drain trước finalize).
7. Bộ ghi video MP4 H.264 thực tế và decode kiểm chứng bằng `AVAssetReader` (giải mã thành công 9 samples).
8. Xuất gói fixture tổng hợp với provenance trung thực (`synthetic_generator`) và video MP4 thật.
9. **CaptureSessionCoordinator Lifecycle, Concurrency & Failsafe:**
   - 9.1: UUID suffix cho định danh phiên chống trùng lặp folder.
   - 9.2: Cấu hình video động từ buffer thực tế của frame đầu tiên.
   - 9.3: Interleaving stop và append an toàn không deadlock/crash.
   - 9.4: Failsafe video append error lập tức hủy phiên và writer.
   - 9.5: Stale finalize callback từ thế hệ cũ bị cô lập hoàn toàn.
   - 9.6: Cổng tiếp nhận Ingress khống chế chính xác dung lượng buffer giữ trong queue và drop các frame vượt ngưỡng.
   - 9.7: Video finalize success callback sau khi abort bị vô hiệu hóa hoàn toàn, không ghi file manifest ra đĩa.
   - 9.8: Ingress frame đến trước abort bị rào chắn thế hệ phiên loại bỏ khỏi generation mới.

### Kiểm tra gói xuất bằng Engine RoomScan (T004)

```bash
cd RoomScan
# 1. Kiểm định JSON schema và tính hợp lệ dữ liệu
python3 engine/scripts/scan_package_validator.py --package-dir outputs/T005/rev5/fixtures/synthetic_package --check-all-images

# 2. Dựng lưới 3D mesh qua TSDF volume
MPLCONFIGDIR=/private/tmp/roomscan-mpl python3 engine/scripts/mesh_from_scan_package.py \
  --package-dir outputs/T005/rev5/fixtures/synthetic_package \
  --output-dir outputs/T005/rev5/fixtures/synthetic_package_mesh \
  --voxel-length 0.04 --sdf-trunc 0.12
```

---

## 5. Hướng dẫn cài đặt lên thiết bị thật (Mức B)

Khi có máy Mac cài đặt đầy đủ `Xcode.app` và thiết bị iPhone/iPad Pro có LiDAR:

### Bước 1: Build no-signing kiểm tra trên máy có Xcode đầy đủ
```bash
xcodebuild -project RoomScan/mobile/ios-recorder/RoomScanRecorder.xcodeproj \
  -scheme RoomScanRecorder \
  -destination 'generic/platform=iOS' \
  CODE_SIGNING_ALLOWED=NO build
```
Kiểm tra gói `.app` sinh ra để xác nhận `RoomScanRecorderCore.framework` đã được embed:
```bash
find build -name "RoomScanRecorderCore.framework"
# Framework phải nằm trong: RoomScanRecorder.app/Frameworks/RoomScanRecorderCore.framework
```

### Bước 2: Cài đặt lên iPhone/iPad Pro
1. Mở `RoomScan/mobile/ios-recorder/RoomScanRecorder.xcodeproj` bằng Xcode.
2. Tại target `RoomScanRecorder`: vào tab **Signing & Capabilities**, chọn Team của bạn (Personal Team miễn phí hoặc Apple Developer Program).
3. Kết nối iPhone/iPad Pro vào máy qua cáp USB, mở khóa màn hình và tin cậy máy tính.
4. Tại Xcode, chọn thiết bị thật làm Run Destination.
5. Nhấn **Run (`Cmd+R`)** để build, ký và cài đặt app lên thiết bị.
   *(Nếu là lần đầu tiên, trên iPhone vào Settings -> General -> VPN & Device Management để Tin cậy chứng chỉ nhà phát triển).*

### Bước 3: Thu thập dữ liệu quét phòng thực tế
1. Mở app **RoomScanRecorder** trên iPhone/iPad Pro.
2. Cấp quyền truy cập Camera khi được nhắc.
3. Quan sát giao diện:
   - Đèn trạng thái LiDAR hiển thị xanh lá (**"LiDAR Sẵn sàng"**).
   - Trạng thái tracking hiển thị **"Bình thường"**.
4. Nhấn nút bắt đầu quét:
   - Di chuyển thiết bị chậm rãi quanh phòng với vận tốc $0.3 - 0.5\text{ m/s}$.
   - Quét đều các góc tường, sàn và các mảng không gian chính.
   - Duy trì phiên quay trong **30–60 giây** (thu thập $\ge 100$ khung hình RGB-D hợp lệ).
5. Nhấn **Dừng & Xuất Gói**:
   - Chờ app drain toàn bộ in-flight frames, hoàn tất video H.264 và ghi `manifest.json`.
   - Khi hoàn tất, app hiển thị tổng số frame và nút Chia sẻ.
6. Xuất gói quét:
   - Dùng nút **Chia sẻ** gửi gói qua **AirDrop** sang máy Mac, hoặc mở ứng dụng **Files (Tệp)** trên iPhone, vào mục `On My iPhone / RoomScanRecorder / Scans / <tên_gói>`, copy vào thư mục dự án `RoomScan/outputs/T005/scans/<tên_gói>`.

### Bước 4: Kiểm định gói quét thật và dựng 3D Mesh
Sau khi chép gói quét thật vào máy Mac:

```bash
cd RoomScan

# 1. Chạy validator kiểm tra toàn diện schema, ảnh và dữ liệu sensor
python3 engine/scripts/scan_package_validator.py \
  --package-dir outputs/T005/scans/<tên_gói> \
  --check-all-images

# 2. Tái dựng mô hình 3D mesh bằng TSDF volume
MPLCONFIGDIR=/private/tmp/roomscan-mpl python3 engine/scripts/mesh_from_scan_package.py \
  --package-dir outputs/T005/scans/<tên_gói> \
  --output-dir outputs/T005/scans/<tên_gói>_mesh \
  --voxel-length 0.04 --sdf-trunc 0.12
```

Đánh giá file `surface_mesh.ply` và ảnh `preview_mesh_multi_angle.png` để kiểm tra độ khép kín của vỏ phòng, độ phẳng của tường/sàn và độ chính xác kích thước không gian.

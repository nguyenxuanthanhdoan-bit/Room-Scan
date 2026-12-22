# RoomScan

Web local tích hợp RoomScan với AutoRoDe. Từ gói ảnh có thông số camera và pose, web dựng mesh, trích cấu trúc, nhận diện đồ đạc và cho sửa mặt bằng trước khi chuyển sang FormaCAD.

## Chạy demo

Từ thư mục `RoomScan/`, sau khi chuẩn bị môi trường và build giao diện theo [hướng dẫn local](docs/local_demo.md):

```sh
./scripts/start_demo.sh
```

Mở [AutoRoDe](http://127.0.0.1:8000). Chọn **iPhone** và ZIP của RoomScanRecorder hoặc **Mẫu**, rồi **Dựng & nhận diện**. Chọn **Sửa mặt bằng**, kiểm tra số đo và bấm **Sang thiết kế AI**. [LiDAR & PLY](http://127.0.0.1:8000/?view=rgbd) mở giao diện T007 cũ.

Nhánh không LiDAR dùng ZIP RGB + Pose 640 × 480, ước lượng độ sâu bằng stereo trên Mac hoặc nhập kết quả MapAnything từ Colab. Web chưa hỗ trợ MP4/MOV thuần. Bản tích hợp cần checkout AutoRoDe cùng cấp theo [hướng dẫn local](docs/local_demo.md). Khi thiếu môi trường AutoRoDe, script mặc định chỉ mở T007.

## Phạm vi kết quả

- Mesh tái dựng của toàn bộ lượt quét: PLY có màu, đúng world Z-up và đơn vị mét.
- Cấu trúc trong vùng đã chọn: sàn/tường/trần, footprint, diện tích/chiều cao/thể tích khi đủ bằng chứng; JSON và OBJ nếu có.
- `PARTIAL` hoặc `INSUFFICIENT_EVIDENCE` vẫn là kết quả xử lý hợp lệ. Số đo chưa xác định được giữ là chưa đủ dữ liệu.
- ROI áp dụng cho trích xuất cấu trúc, không cắt mesh toàn bộ lượt quét. Kết quả sơ bộ chưa chứng minh dung sai đo phòng độc lập hoặc recorder iOS đã chạy trên thiết bị thật.

## Thư mục

| Thư mục | Nội dung |
|---|---|
| `engine/` | Runner dùng chung CLI/API, validator, TSDF và geometry |
| `backend/` | FastAPI, một worker local, metadata/job/artifact trên đĩa |
| `web/` | React/Three.js viewer local |
| `contracts/` | Schema gói quét và cấu trúc phòng |
| `mobile/ios-recorder/` | Recorder ARKit hỗ trợ chế độ RGB + Pose trên iPhone không LiDAR |
| `outputs/T009/studio/` | Lượt quét và kết quả của web tích hợp, chỉ lưu cục bộ |
| `outputs/T007/` | Bằng chứng chạy, test và output job mới |

Hướng dẫn chi tiết: [demo local](docs/local_demo.md), [scan package](docs/scan_package_v1.md), [cấu trúc phòng](docs/room_structure_v1.md). Trạng thái điều phối và nghiệm thu nằm trong `../coordination/`; pitch cũ không tự trở thành yêu cầu triển khai nội thất, catalog, báo giá hoặc CAD sản xuất.

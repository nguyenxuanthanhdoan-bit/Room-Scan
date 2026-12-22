# RoomScan và AutoRoDe trên web local

Chạy `./scripts/start_demo.sh` từ `RoomScan/` để mở bản tích hợp theo [hướng dẫn](../docs/local_demo.md). Trang chính có nhập ZIP RGB + Pose, mẫu, PLY, nhận diện và sửa mặt bằng. `/?view=design` mở FormaCAD và thư viện nội thất. Giao diện T007 bên dưới vẫn có ở `/?view=rgbd&advanced=1`. Trang chính dùng chung các bước chọn dữ liệu, kiểm tra 3D và chỉnh mặt bằng cho cả hai chế độ LiDAR và không LiDAR. Web chưa nhận MP4 RGB thuần.

## Chạy

Từ `RoomScan/web/`, với Node >=20.19 hoặc >=22.12:

```sh
npm ci
npm run build
```

Backend FastAPI phục vụ `web/dist/` tại `http://127.0.0.1:8000/` sau khi build.
Xem hướng dẫn backend/root để khởi động API và cấu hình package/job root.
Khi phát triển UI riêng:

```sh
npm run dev
```

Mở URL Vite in ra (mặc định `http://127.0.0.1:5173`). `/api` được proxy tới API local
`http://127.0.0.1:8000`. Vite riêng chỉ mở giao diện T007. Dùng cổng 8000 sau khi build để kiểm tra Studio và FormaCAD.

## Dùng demo LiDAR T007

1. Chọn lượt quét và vùng xử lý được máy chủ công bố, bấm **Dựng mô hình**.
2. Các stage hiển thị từ job thật; chưa có phần trăm ước lượng giả.
3. **Lượt quét 3D** hiển thị toàn mesh TSDF có màu. **Vỏ phòng** hiển thị OBJ từ
   cấu trúc vùng đã chọn khi có đủ bằng chứng. Vùng xử lý chỉ áp dụng cho geometry
   structure, không cắt dữ liệu mesh quét.
4. Kéo chuột trái để xoay, cuộn để zoom, chuột phải để pan. Canvas nhận focus bằng Tab hoặc click; phím mũi tên cũng pan góc nhìn. Nút **Vừa khung mô hình**
   đưa camera về khung nhìn ban đầu. Checkbox **Mở mặt trên** ẩn phần cao nhất
   bằng clipping trong viewer để nhìn vào bên trong; không sửa tọa độ hoặc file tải.
5. Mặt bằng X/Y phân biệt quan sát, suy giao góc và khoảng chưa biết. Số đo thiếu
   hiển thị **Chưa đủ dữ liệu**, không lấy từ bounding box hoặc số mặc định.
6. Các link tải chỉ xuất hiện cho artifact có thật của job. Thiếu vỏ phòng sẽ nêu
   lý do. Chọn lại lịch sử job hoặc refresh URL `?job=<id>` để xem kết quả đã lưu.

## Ghi chú kỹ thuật

- React + Three.js, dependency được pin và khóa trong `package-lock.json`.
- PLYLoader đọc mesh binary/có màu; OBJLoader đọc vỏ phòng. Dùng Z-up, mét và
  grid nằm X/Y; viewer chỉ fit camera, không normalize/scale dữ liệu nguồn.
- Loader có trạng thái/lỗi; fetch được hủy khi đổi job. Geometry/material/controls/
  renderer được dispose khi thay mô hình hoặc đóng viewer, không giữ mesh của job cũ
  như kết quả job vừa tạo.
- API cùng origin: `/api/v1/sources`, `/api/v1/jobs`, `/api/v1/jobs/<id>`, artifact
  URL do API trả về. Job SUCCEEDED có thể có geometry PARTIAL/INSUFFICIENT_EVIDENCE.
- `npm run build` là kiểm tra biên dịch. Việc chạy workflow browser và bằng chứng
  UI do agent điều phối T007 ghi trong `coordination/reports/T007.md`.

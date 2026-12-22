# T008 — RGB, intrinsics và pose → mesh

Từ RoomScan/ dùng Python .venv-t007/bin/python cho các lệnh Mac. Demo T007 có entry point riêng.

## Chạy bốn gói mẫu trên Colab

Mở T008-Colab.ipynb bằng File → Upload notebook trong Google Colab. Chọn runtime GPU đang có (T4 hoặc L4), chạy các ô từ đầu. Chọn outputs/T008/T008-Colab-input.zip trong hộp upload. Bộ này chứa script inference và 4 ZIP RGB/camera. Notebook kiểm SHA-256, cài MapAnything tại commit đã cố định, resolve revision trọng số Apache và ghi revision cùng phiên bản CUDA, torch, bộ nhớ GPU và thời gian. Mỗi cửa sổ mặc định có 3 view, dùng một keyframe trước theo khoảng dịch chuyển. Mask dùng ngưỡng percentile 10 của model, valid axial Z trong [0.1,5] m. K đã resize/crop được dùng để ánh xạ depth và confidence về ảnh nguồn. Mỗi frame được fuse đúng một lần theo pose c2w gốc.

Giữ tab mở đến khi tải được T008-predictions.zip. Mang về Mac, trong RoomScan/ chạy:

    .venv-t007/bin/python engine/t008/finish.py ~/Downloads/T008-predictions.zip outputs/T008/colab-run-01

Chọn thư mục đích mới cho mỗi run. Bên trong có <scene>/mesh/surface_mesh.ply, metrics.json từng scene, ảnh 2 góc với mỗi tham chiếu và metrics.json tổng. Depth so tại pixel GT hợp lệ. Mesh so trên cùng hộp ROI T006 nếu có, nếu thiếu dùng AABB mesh TSDF LiDAR. Ghi bounds trong JSON. Hai chuẩn được chấm riêng bằng khoảng cách giữa các mẫu bề mặt đều theo diện tích. World frame lấy từ cùng scene ARKitScenes, không fit transform. Sai số so với 3dod bao gồm sai khác vốn có giữa hai lượt quét. Để đánh giá trên Colab, cần thêm checkout có dữ liệu GT, outputs/T006 và thư viện CPU như requirements-demo.txt, rồi gọi finish.py từ RoomScan/.

## Đưa clip riêng vào pipeline

Sidecar JSON chứa scene_id, coordinate_system và units như manifest trong ZIP mẫu. frames theo thứ tự giải mã, mỗi phần tử có frame_id, timestamp (PTS giây tính từ đầu clip), intrinsics (width, height, fx, fy, cx, cy theo pixel ảnh giải mã), pose_c2w (4×4 OpenCV c2w, world Z-up, mét). Ví dụ camera sidecar và video ngắn được tạo và kiểm trong test_local.py. Dùng clip đã chuẩn hóa orientation, đồng bộ một pose trên mỗi frame, mặc định sai số tối đa 5 ms.

    python engine/t008/package.py room.mov room.zip --camera camera.json
    python engine/t008/package.py existing-image-package/ room-images.zip
    python -m zipfile -e room.zip room-input
    python engine/t008/reconstruct.py room-input predictions --mode rgb_pose
    python engine/t008/reconstruct.py room-input mesh --mode rgb_pose --predictions predictions

Lệnh inference chạy trên Linux/NVIDIA đã cài môi trường notebook, lệnh fuse chạy trong checkout RoomScan có dependency T004. Để triển khai trên GPU khác, dùng code và version cài đặt ở ô đầu notebook. Với package T004 có LiDAR dùng reconstruct.py PACKAGE OUTPUT --mode lidar. Mặc định auto chọn theo has_depth. Không tái sử dụng output cũ khi chạy lại.

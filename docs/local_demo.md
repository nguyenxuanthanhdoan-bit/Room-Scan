# Demo local AutoRoDe và RoomScan

## Khởi động trên Mac của Đoàn

Từ `RoomScan/`, chạy `./scripts/start_demo.sh` và giữ cửa sổ Terminal mở. Vào [trang quét](http://127.0.0.1:8000/). Dừng bằng Ctrl+C. Chỉ mở trên máy Mac, dùng một tiến trình máy chủ. Sau khi sửa JSX/CSS, chạy `npm --prefix web run build` rồi tải lại trang.

## Từ bản quét đến thiết kế

1. **Chọn dữ liệu.** Trên [trang đầu](http://127.0.0.1:8000/), muốn tiếp tục bản cũ thì chọn **Mở lại phòng** theo giờ dựng. Để dựng mới, chọn ảnh trong **Phòng mẫu**, chọn **Có LiDAR** hoặc **Không LiDAR**, rồi bấm **Dựng mô hình 3D**. Các mẫu chỉ có ảnh và pose ở nhánh không LiDAR. Web dùng dự đoán khớp sẵn nếu có hoặc tính độ sâu trên máy.
2. **Kiểm tra 3D.** Chọn đúng phòng, đối chiếu với **Toàn cảnh**. Nếu biên đã kín, bấm **Chỉnh mặt bằng**. Nếu còn hở, dùng **Sửa phần thiếu**, chỉnh đường viền xanh và chiều cao rồi **Lưu và tiếp tục**. Khi thiếu cả sàn hoặc chưa thể vẽ biên, dùng **Nhập số đo thủ công** để tạo phòng chữ nhật. Với LiDAR, lần đầu chuyển có thể mất thời gian nhận diện đồ đạc.
3. **Chỉnh mặt bằng.** Kiểm tra số đo theo mm, thêm hoặc sửa cửa và vật cản. Vật thể cần đủ điểm quét để định vị trên mặt bằng. Kiểm tra riêng các cửa sát góc, tường chéo, chiều cao ước tính và đồ cần giữ. Bản nháp lưu theo thẻ và phòng. Có thể tải JSON về máy.
4. **Thiết kế AI.** Tải bản thiết kế hiện tại nếu cần giữ lại. Đánh dấu xác nhận rồi bấm **Sang thiết kế AI** để thay thiết kế đang mở. [Mở thiết kế đã lưu](http://127.0.0.1:8000/?view=design) mở dự án gần nhất. Kiểm tra lại mặt bằng rồi bấm **Chọn cách thiết kế**.

### Ba cách thiết kế trên cùng mặt bằng

- **AI tự thiết kế** — Kiểm tra công năng gợi ý theo tên phòng, chọn phong cách và xem danh sách đồ. Bấm **Tạo bố cục bằng AI**. Có thể tắt Ollama trong **Tùy chọn bố cục** để dùng bộ quy tắc.
- **Nhập prompt** — Viết yêu cầu tiếng Việt hoặc bấm **Dùng ví dụ**. Mỗi nhóm đồ nhận diện được gợi ý một món. Kiểm tra số lượng và vị trí đã hiểu trước khi bấm **Tạo bố cục từ mô tả**.
- **Thủ công** — Bấm **Mở thư viện và đặt đồ**, chọn mẫu rồi thêm vào phòng. Kéo món đồ trên mặt bằng 2D, xoay và chuyển sang phối cảnh 3D để kiểm tra.

Với phòng tắm và bếp, hãy **Đánh dấu vật cản trên mặt bằng** cho các thiết bị cố định nếu bản quét còn thiếu. Gợi ý hiện có cho hai loại phòng này chỉ gồm ghế đẩu và chậu cây. Cả ba cách đều dùng biên phòng đã chuyển sang FormaCAD và có thể xuất JSON/DXF.

### Dữ liệu riêng và tùy chọn nâng cao

- **ZIP iPhone** nhận một ZIP từ RoomScanRecorder chế độ RGB + Pose, 2–600 ảnh PNG 640 × 480 và `manifest.json` ở gốc. Quét cả sàn, chân tường, cửa, trần. Đi ngang chậm để tạo thị sai. AirDrop ZIP sang Mac. Web chưa nhận trực tiếp video Camera hoặc thu ARKit trong trình duyệt.
- **Nâng cao · Cách tính độ sâu** cho chọn MapAnything trên Mac nếu có, Stereo hoặc kết quả Colab. Stereo dùng ảnh, pose và thông số camera. Với Colab, tải notebook và bộ xử lý, chạy trên GPU Colab với ZIP iPhone rồi nạp thêm ZIP dự đoán đúng lượt. Chỉ dùng Colab khi đồng ý chuyển ảnh phòng sang dịch vụ đó.
- **Nâng cao · Bộ lọc và nhận diện** cho chọn bộ lọc, số góc nhìn hoặc chạy lại Grounding DINO. Mẫu có thể dùng kết quả nhận diện lưu sẵn khi ảnh khớp. ZIP iPhone chạy nhận diện mới.
- **Tệp PLY** chỉ phân tích hình học. [Giao diện T007](http://127.0.0.1:8000/?view=rgbd&advanced=1) vẫn cho xem PLY trực tiếp trong trình duyệt. **Thông tin và tệp gốc** nằm bên dưới kết quả.
- **Nâng cao · Biên và hậu kỳ** nằm dưới tên phòng tách tự động. Phần bù có thể sai. Hãy đối chiếu với phòng thật trước khi sử dụng số đo.

## Tách phòng tự động

Thử [phòng ngủ tối giản 41254400](http://127.0.0.1:8000/?view=rgbd&job=041f4a0d54a7487386bcdfa9e4456026). Khi có một cạnh xiên đáng ngờ trong một phòng bốn tường, web kiểm tra độ phủ của các điểm quét trên hai vách ứng viên trước khi cắt. Nếu chọn lại vách, web ghi rõ **Biên ước tính**. Chọn **Toàn cảnh** để so với lượt gốc. Tắt **Hậu kỳ mesh** để xem bản cắt theo biên mới trước khi bù sàn. Bản sửa thủ công lưu theo biên cũ được giữ riêng.

Với phòng thông thường, lớp bù sàn chỉ nối các điểm sàn cách nhau tối đa 65 cm và chênh cao dưới 5,5 cm. Phần thiếu trên đồ đạc có thể còn hở. Phòng có lối vào sát góc dùng cách bù riêng mô tả bên dưới. Phần bù chỉ để hiển thị và xuất PLY, không tham gia nhận diện.

Khi dựng mẫu LiDAR, web mặc định xử lý toàn bộ lượt quét. Nếu có vùng riêng, chọn trong **Nâng cao · Vùng quét** trước khi dựng.

- Chọn vùng tô màu trên sơ đồ hoặc bấm tên phòng để đổi phòng. Mặc định web chọn phòng lớn nhất trong nhóm có bề ngang từ 1,4 m. **Toàn cảnh** đưa bạn về kết quả gốc. Một lượt có sẵn vỏ của một phòng dùng trực tiếp vỏ đó.
- **Mô hình 3D** hiển thị phần mesh của phòng được chọn. **Vỏ phòng** hiển thị hình học suy ra từ tường và sàn. Tải riêng PLY màu, OBJ và JSON của phòng. PLY giữ tam giác trong biên, thường chừa thêm 10 cm cho bề dày tường. Mesh có thể còn lỗ do thiếu góc quét. Vỏ thiếu trần dùng cao độ đỉnh tường đã thấy, để trống chiều cao và thể tích trong số liệu.
- Web tìm các đường bao riêng từ những đoạn tường đã quan sát, cho phép kéo dài tối đa 22 cm tại mỗi góc. Phòng cần ít nhất 1,5 m², rộng từ 0,8 m, tường quan sát được phủ ít nhất 85% chu vi và có sàn hỗ trợ. Một khoảng hở 35–120 cm giữa hai đoạn của cùng vách chỉ được dùng làm ranh giới ảo khi cả hai phía tạo thành phòng. Vỏ hai bên giữ nguyên lối mở.
- Với phòng thiếu biên, dùng **Sửa phần thiếu** rồi lưu vỏ kín hoặc nhập kích thước đo thực ở **Chỉnh mặt bằng** để tạo phòng chữ nhật. Mỗi phòng có bản sửa riêng. Trình duyệt tính các phòng tách tự động khi mở lượt dựng. Ảnh nhận diện gốc và các file gốc vẫn thuộc toàn bộ lượt dựng.

### Phòng có lối vào sát góc và hậu kỳ

Tắt **Hậu kỳ mesh** để xem bản cắt thô. Chọn **Toàn cảnh** để xem cả hành lang. File PLY tải theo lựa chọn đang bật. OBJ là vỏ hình học riêng.

- Khi chưa tách được phòng theo quy tắc trên và biên toàn cảnh còn hở, web thử tìm một lối vào 50–120 cm giữa một đầu tường và tường gần vuông góc. Cần ít nhất bốn tường, có sàn, phần tường quan sát được chiếm ít nhất 78% chu vi và 92% khi trừ lối vào. Vùng hẹp dưới 1,4 m ở bước này cần chọn thủ công. Biên và diện tích là ước tính.
- Web chừa tối đa 3,5 cm qua ngưỡng cửa và 16 cm dọc các tường khác. Cả vỏ OBJ và lớp bù PLY đều để lối vào mở. JSON ghi lại cạnh mở trong `open_edges` và chiều rộng ước tính trong `inferred_entry_width_m`.
- **Hậu kỳ mesh** mặc định bật cho lối vào suy ra ở sát góc. Web bỏ các mảnh rời nhỏ, vá lỗ khép kín gần phẳng có đường kính tối đa 18 cm và bù sàn khi đủ điểm ngang gần cao độ sàn. Với lối vào sát góc, web còn bù mặt sau các đoạn tường có dữ liệu. Màu và độ cao lấy từ vùng quét lân cận. Các lớp bù là bề mặt ước tính để xem, có thể chồng lên mesh quét. JSON ghi các thay đổi ở `mesh_cleanup`. Dữ liệu nguồn vẫn giữ nguyên.

## Sửa phần thiếu

Với [Bếp nhiều tủ](http://127.0.0.1:8000/?view=rgbd&job=8ca3216865924a4cafb7985a39a2efa4), chọn **Sửa phần thiếu → Dựng vỏ phòng**, kiểm tra đường viền xanh và chiều cao rồi bấm **Lưu và tiếp tục**. Nếu đã lưu từ trước, dùng **Tiếp tục với biên đã lưu** trên thanh phía trên mesh trong cùng trình duyệt và địa chỉ web. **Vá tường** đếm riêng các khoảng hở gốc. Không cần nối hết để dùng đường viền đã khép.

Biên đã lưu cung cấp diện tích và thể tích ước tính, sơ đồ, vỏ OBJ và hình học để hiệu chỉnh. **Xem bản gốc** chỉ đổi phần hiển thị để đối chiếu. Khi chuyển sang thiết kế, kiểm tra dòng **Đã áp dụng bản sửa đã lưu**. Nếu còn thiếu cửa hoặc tủ cố định, thêm chúng trong phần hiệu chỉnh trước khi đồng ý thay thiết kế.

Trong **Mô hình 3D**, bấm **Sửa phần thiếu** phía trên mô hình. Công cụ cần xác định được mặt sàn và có khoảng hở hoặc biên sàn. Với file PLY riêng, dùng **Tệp PLY → Phân tích mesh** bên Studio trước.

- **Vá tường** cho phép chọn một nét đứt hoặc chọn theo chiều dài trong danh sách. Bấm **Nối thẳng** hoặc **Nối qua góc** rồi kéo chấm xanh. Dùng **Bỏ nối** để giữ lối mở.
- **Dựng vỏ phòng** lấy biên đã khép hoặc đề xuất biên từ vùng sàn đã thấy. Kéo góc, thêm hoặc xóa góc và đánh dấu cạnh muốn để hở. Chọn các mặt cần bổ sung. Muốn ghép sàn hoặc trần với tường đã vá, bỏ chọn **Tường** rồi chọn **Giữ các đoạn tường đã vá**.
- Đối chiếu chiều cao với số đo thực. Khi thiếu trần, giá trị ban đầu lấy từ đỉnh tường cao nhất so với sàn. Diện tích và thể tích theo bản sửa là ước tính.
- **Xem 3D** hiển thị màu xanh dương ở phần bổ sung. Tắt cắt trần để xem cả trần. **Lưu bản sửa** lưu theo lượt dựng trong trình duyệt trên máy này. **Xem bản gốc** dùng để đối chiếu. Mở lại công cụ để gỡ bản sửa hoặc tải **PLY đã ghép**, **OBJ bổ sung** và **JSON** chứa hình học đề xuất theo mét, trục Z hướng lên.

PLY đã ghép chứa lưới quét và các mặt thêm vào. Các mặt có thể chồng lên vùng đã quét. Khi nhận diện và thiết kế, web dùng biên đã lưu, các lối mở và điểm quét thật còn lại trong phòng. Phần bù để hiển thị không cung cấp bằng chứng nhận diện. Số liệu quét gốc giữ nguyên.

## Môi trường bản tích hợp

- Máy này đã chuẩn bị hai checkout cùng cấp `RoomScan/` và `AutoRoDe/`. Script chọn `AutoRoDe/.venv` cho web và nhận diện, `RoomScan/.venv-t007` cho runner LiDAR. Nếu chỉ thấy T007, kiểm tra hai thư mục và chạy đúng script thay vì lệnh uvicorn độc lập bên dưới.
- Dùng [AutoRoDe 9a46fc0](https://github.com/anhnguyenicyqs/AutoRoDe/tree/9a46fc0c2398b6aa8643fccbae00efe35f387bba). Trên checkout sạch của đúng phiên bản đó, chạy từ `RoomScan/` lệnh `git -C ../AutoRoDe apply ../RoomScan/scripts/autorode-live-scene.patch ../RoomScan/scripts/autorode-polygon.patch` một lần để hỗ trợ lượt quét mới và biên phòng đa giác. Máy Đoàn đã áp dụng.
- Trên Mac này, hai môi trường Python 3.13 kế thừa các thư viện hệ thống đã có. Cần các gói hình học trong `requirements-demo.txt`, các gói trong `../AutoRoDe/formacad/requirements.txt` và PyTorch, torchvision, transformers 4.57.6, timm 1.0.32 cho nhận diện. Grounding DINO Tiny dùng bản `a2bb814dd30d776dcf7e30523b00659f4f141c71` dưới `AutoRoDe/runs/hf/hub/models--IDEA-Research--grounding-dino-tiny/snapshots/`. Khi chạy, thư viện Hugging Face được đặt offline.
- `AutoRoDe/runs/ollama/ollama` chạy ở `127.0.0.1:11439`, trọng số trong `AutoRoDe/runs/models`. Mặc định `qwen3.5:2b` để vừa bộ nhớ Mac. Có thể đặt `OLLAMA_URL` và `OLLAMA_MODEL` cho Ollama đã cài riêng. Kiểm tra `/api/health` và nguồn kết quả mỗi lần tạo. Chế độ quy tắc hoạt động được khi không có AI.
- ZIP gốc, ảnh nhận diện và kết quả lưu trong `outputs/T009/studio/<id>/` trên máy. Bản thiết kế lưu tại `../AutoRoDe/runs/project.json`. Giữ riêng các tệp này khi chia sẻ mã. Bộ ZIP Colab được tạo bằng `.venv-t007/bin/python engine/t008/finish_single.py --make-colab-engine outputs/T009/t009-engine.zip`.
- Kiểm tra trình duyệt với Chrome, Playwright và một lượt Studio đã hoàn tất bằng `../AutoRoDe/.venv/bin/python scripts/check_studio_web.py`. Script chỉ kiểm tra và tải bản nháp trong phiên trình duyệt riêng.

# Phụ lục T007 độc lập

## Môi trường

Chạy các lệnh từ thư mục `RoomScan/`. Máy triển khai có Python 3.13.9 và Node 24.18.1. Bản T007 này chạy bằng CPU, dùng dữ liệu RGB-D/pose có sẵn; không tải thêm dataset hoặc model.

Môi trường đã tạo trên máy này là `.venv-t007`, kế thừa các thư viện hình học đang có bằng `--system-site-packages`. FastAPI và công cụ test được cài vào venv, không nâng cấp Python hệ thống:

```sh
python3 -m venv --system-site-packages .venv-t007
.venv-t007/bin/python -m pip install -r backend/requirements.txt
```

Để dựng môi trường sạch trên máy khác, dùng `python3 -m venv .venv-t007` rồi cài `requirements-demo.txt`. File này ghim dependency cần cho demo; không cài toàn bộ stack training của engine. Cần chuẩn bị các gói quét T004 trong package root; repo không tự tải dataset khi khởi động.

## Build giao diện và khởi động

```sh
npm --prefix web ci
npm --prefix web run build
PYTHONPATH=backend .venv-t007/bin/python -m uvicorn app.main:app --host 127.0.0.1 --port 8000
```

Sau khi đã chuẩn bị môi trường/build, có thể thay lệnh uvicorn bằng `./scripts/start_demo.sh`. Script dùng loopback và venv của checkout; `ROOMSCAN_PORT` đổi port khi cần.

Mở `http://127.0.0.1:8000`. FastAPI phục vụ cả API và `web/dist` cùng origin. Dừng bằng Ctrl+C; chỉ dùng một uvicorn worker. Không cần chạy `docker-compose.yml`.

Khi sửa giao diện, có thể chạy Vite riêng bằng `npm --prefix web run dev`; proxy `/api` tới API ở port 8000. Luồng production local ở trên dùng bản đã build và không cần Vite.

## Luồng dùng thử

1. Chọn **Lượt quét 41069043** và **Phòng chính**, bấm **Dựng mô hình**. Đây là một lần dựng mới từ package; đợi các stage thực hoàn tất.
2. Xoay/pan/zoom mesh, dùng nút vừa khung. Chuyển sang vỏ phòng khi có; xem footprint và số đo từ kết quả JSON.
3. Tải PLY, JSON/manifest hoặc OBJ thực sự có. Refresh trang hoặc chọn lịch sử để xem lại job.
4. Chọn **Lượt quét 42445173**, **Toàn bộ lượt quét** và dựng lượt mới. Hình học thiếu biên được báo rõ; vẫn xem được mesh, không tạo diện tích/shell giả.

Mesh PLY là bề mặt của toàn bộ lượt quét. Vùng xử lý chỉ áp dụng cho cấu trúc/vỏ phòng. Camera và lưới dùng Z-up, sàn X/Y, mét; vừa khung camera không đổi tọa độ hoặc tỷ lệ file.

## Cấu hình và dữ liệu

- `ROOMSCAN_PACKAGE_ROOT`: thư mục chứa các thư mục package, mặc định `outputs/T006/packages`.
- `ROOMSCAN_JOB_ROOT`: thư mục job và worker log, mặc định `outputs/T007/jobs`.
- `ROOMSCAN_REGIONS_CONFIG`: cấu hình vùng xử lý theo source ID, mặc định `backend/demo_regions.json`. ROI được lưu riêng cùng job và truy nguyên ở result manifest.
- `ROOMSCAN_JOB_TIMEOUT_SECONDS`: thời gian tối đa mỗi job, mặc định 300 giây.
- `ROOMSCAN_QUEUE_LIMIT`: số job chờ tối đa, mặc định 3. Chỉ một job chạy tại một thời điểm.
- `ROOMSCAN_WEB_DIST`: bản build giao diện, mặc định `web/dist`.
- `ROOMSCAN_PYTHON`: Python của worker, mặc định Python đang chạy backend.

Các đường dẫn mặc định được tính từ checkout, không phụ thuộc CWD. Dùng các thư mục output khác nhau khi thử; không đặt output trong package nguồn. Không chạy nhiều server chung một job root.

`QUEUED/RUNNING/SUCCEEDED/FAILED` là trạng thái xử lý. `COMPLETE/PARTIAL/INSUFFICIENT_EVIDENCE` là mức bằng chứng hình học; hai nhóm trạng thái có ý nghĩa riêng. Nếu engine lỗi/timeout/dữ liệu không hợp lệ, UI hiển thị thất bại và không công bố kết quả thay thế. Log chi tiết ở thư mục job. Khi server dừng, job chưa hoàn thành được ghi gián đoạn; kết quả đã hoàn thành vẫn được đọc lại từ đĩa.

MP4 RGB-only, upload ZIP, cloud hosting, tài khoản, nội thất, báo giá, nhận diện cửa/cửa sổ và CAD sản xuất chưa thuộc demo. T005 build/scan trên thiết bị thật vẫn tạm gác. Xem `../coordination/reports/T007.md` để biết kiểm tra đã chạy và trạng thái chờ review.

## Kiểm tra

```sh
.venv-t007/bin/python -m pip install -r backend/requirements-dev.txt
.venv-t007/bin/python -m unittest discover -s engine/tests -v
.venv-t007/bin/python -m unittest discover -s backend/tests -v
MPLCONFIGDIR=/private/tmp/roomscan-t007-mpl .venv-t007/bin/python engine/scripts/test_room_structure.py --output-dir outputs/my-t006-regression
npm --prefix web run build
```

Backend sử dụng POSIX process groups và file lock; T007 đã kiểm tra trên macOS/Python 3.13.9, chưa kiểm tra Windows. Kết quả test lifecycle có fixture worker riêng; các job demo ghi trong báo cáo được dựng mới bằng engine production từ package thật.

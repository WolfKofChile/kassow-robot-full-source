# Thiết kế: Gắp theo camera (căn tâm gripper bằng ảnh) — giai đoạn 1 "Tới vị trí gắp"

> **Sửa đổi 09/12 (đã duyệt):** đích kiểm tra là tâm camera và bước đo tỉ lệ dịch tới ±40 mm. Xem `2026-12-09-camera-centre-target-design.md`; phần đó thay cho mô tả tương ứng ở đây.
>
> **Sửa đổi 09/12 tối (đã duyệt):** tốc độ chạy do người vận hành chỉnh trong tab (mặc định = các hằng số cũ). Xem `2026-12-09-camera-pick-speeds-design.md`.

Ngày: 2026-12-08 · Trạng thái: **ĐÃ DUYỆT** (người vận hành, 2026-12-08) · Thay đổi ranh giới an toàn so với `docs/VISION.md` (vision từ nay được phép tạo điểm đích cho robot, chỉ qua đường đi mô tả ở đây).

## 1. Mục đích và lý do

Camera C920 gắn lệch tâm gripper ~75 mm trên tay KR810. Đĩa metal trên băng tải không dừng đúng một chỗ, nên điểm gắp dạy cố định (A) làm gripper lệch tâm. Người vận hành đã chứng minh bằng tay (07–08/12) quy trình sau cho gripper đồng tâm:

> về tư thế chụp → camera đo độ lệch của đĩa → dịch ngang ở độ cao chụp → chụp kiểm tra (≤ 1 mm) → chéo xuống điểm tiếp cận → hạ thẳng xuống điểm gắp.

Mục tiêu: **app robot tự làm đúng quy trình đó khi người vận hành ra lệnh**, thay cho việc đọc số trên app camera rồi nhập tay vào pendant.

Kết quả đo trên robot thật làm cơ sở (không phải kết quả offline):

| Hạng mục | Kết quả |
|---|---|
| Hiệu chuẩn pixel → BASE (4 ảnh ±10 mm) | sai số khớp 0,19 mm |
| Ảnh kiểm tra sau khi dịch | 0,17–0,24 mm khi ĐẠT; ảnh đầu sai 1,5–4,7 mm khi vật lệch 50–190 mm |
| Gắp bằng toạ độ Cartesian sau kiểm tra ĐẠT | đồng tâm (4 lần, vật lệch 20–193 mm) |
| Nguyên nhân các lần hỏng | robot không đứng đúng tư thế chụp / sai hướng tool khi chụp |

## 2. Phạm vi

**Mục tiêu (giai đoạn 1)**
- Nút **"Tới vị trí gắp (camera)"** trong app robot: chạy chu trình đo → kiểm tra → tiếp cận → hạ, **dừng ở điểm gắp**, gripper chưa đóng.
- App robot tự chạy camera + model trong một tiến trình con (cách A).
- Đọc hiệu chuẩn từ file runtime; hiển thị ảnh trực tiếp với tâm camera, tâm gripper giả định, trục robot.
- Mọi bước được ghi nhật ký + ảnh đã vẽ để xem lại.

**Không làm ở giai đoạn 1 (non-goals)**
- Tự đóng gripper, mang vật sang B, gắn vào chu trình EXPORT/MQTT (giai đoạn 2, sau ≥ 20 lần chạy giai đoạn 1 đạt).
- Điểm thả ở khuôn trạm B (giai đoạn 3).
- Trình hướng dẫn hiệu chuẩn trong app (giai đoạn 2; giai đoạn 1 nhập file hiệu chuẩn có sẵn).
- Dùng góc khớp do app tự tính (IK) để chạy robot.

**Thất bại dù "chạy được" (anti-goals)**
- Robot di chuyển dựa trên một số đo cũ, đo lúc robot chưa đứng yên, hoặc đo ở tư thế/hướng tool khác tư thế hiệu chuẩn.
- Một lỗi (camera treo, model không thấy đĩa, số vượt giới hạn) mà robot vẫn đi tiếp.
- Người vận hành không biết robot đang ở bước nào hoặc vì sao dừng.

## 3. Các cách đã cân nhắc

| Cách | Tóm tắt | Quyết định |
|---|---|---|
| **A. App robot chạy camera qua tiến trình con** | Worker trong `webserver/.venv` (torch/ultralytics), JSON qua stdin/stdout; app robot quyết định khi nào đo | **Chọn** (người vận hành, 08/12): một nơi duy nhất quyết định số đo có còn hợp lệ |
| B. App camera Tkinter chạy song song, app robot hỏi qua localhost | Dùng lại app quen | Bỏ: hai nơi giữ trạng thái, dễ dùng số cũ |
| C. Qua MQTT | | Bỏ: broker cho kết nối ẩn danh, ai gửi tin cũng thành điểm đích |
| D. Cài YOLO thẳng vào Python ROS | | Bỏ: vỡ NumPy 1.21 của ROS (VISION.md cấm) |
| Chạy robot bằng góc khớp từ IK của app | `to_joints.py` đạt 0,3 mm sau khi bù | Bỏ cho chuyển động: MoveLinear để bộ điều khiển tự tính IK (0 mm sai số đổi khớp, đi thẳng). IK chỉ dùng kiểm tra điểm kỳ dị |

## 4. Kiến trúc

```
RobotGUI ── tab "Camera gắp" ──────────────► RobotApplication.camera_pick_to_grip()
   ▲ ảnh xem trước (≤ 5 fps, signal Qt)            │ claim "task", ABORT epoch, cổng an toàn
   │                                               ▼
VisionWorkerClient (kr810_gui/vision/worker_client.py) ◄── CameraPickTask (kr810_gui/tasks/camera_pick.py)
   │ stdin/stdout JSON, timeout, kill + restart     │ chỉ dùng API motion công khai (move_joint/move_linear)
   ▼                                               │ toán + cổng: kr810_gui/camera_pick/ (thuần NumPy)
vision worker (webserver/.venv, python -I)          ▼
   camera C920 tìm theo TÊN, khoá focus, MJPG 1280×720, luồng đọc giữ khung mới nhất
   GraspPredictor (model + hậu xử lý của webserver/code), GPU nếu có
```

### 4.1 Vision worker (tiến trình con)
- File: `kr810_gui/vision/worker/camera_pick_worker.py`, chạy bằng `KR810_VISION_PYTHON` (mặc định `webserver/.venv/bin/python`) với `-I`; import `GraspPredictor` từ `KR810_VISION_CODE_DIR` (mặc định `webserver/code`).
- Sở hữu camera duy nhất: tìm C920 theo tên (`camera_device.py`), khoá focus = giá trị trong file hiệu chuẩn, MJPG 1280×720, `BUFFERSIZE=1`; một luồng đọc liên tục giữ **khung mới nhất kèm thời điểm chụp** (monotonic + wall).
- Lệnh (một dòng JSON mỗi lệnh, mỗi lệnh có `id`):
  - `hello` → phiên bản, model (GPU/CPU), camera, focus đã khoá.
  - `measure {not_before, frames}` → bỏ mọi khung chụp trước `not_before`, chạy model trên `frames` khung **mới** liên tiếp (mặc định 15), trả mỗi khung: `captured_at`, danh sách `picks` (pixel, source, conf, partial, disc_radius_px), kèm đường dẫn một ảnh đã lưu (khung giữa) để ghi nhật ký.
  - `preview {on, fps}` → gửi khung xem trước JPEG (đường dẫn tạm) cho GUI, ≤ 5 fps, chỉ để nhìn.
  - `quit`.
- Không tính toán robot, không biết toạ độ robot: chỉ trả pixel. Mọi log của ultralytics → stderr (file log).
- Lỗi camera/model → trả `ok:false` với lý do; worker không tự khởi động lại camera trong lúc `measure`.

### 4.2 Client trong app robot
- `VisionWorkerClient`: khởi động/dừng worker, timeout cho từng lệnh (`hello` 120 s khi nạp model, `measure` 5 s), worker không trả lời → **kill** và báo lỗi; lần sau mới khởi động lại. Không bao giờ dùng câu trả lời có `id` khác lệnh đang chờ.
- Chạy được không cần Qt (dùng trong task); GUI nhận ảnh xem trước qua signal Qt.

### 4.3 Toán và cổng (`kr810_gui/camera_pick/`, thuần NumPy, không I/O robot)
- `CameraPickCalibration` (đọc + kiểm tra file): `reference_pixel`, `mm_per_px` (2×2, định thức ≠ 0, tỉ lệ 0,2–0,6 mm/px), `capture_pose` (TCP + RPY + **góc khớp chính xác**), `pick_pose`, `approach_z_mm`, `focus_absolute`, `camera_name`, `image_size`, ngày tạo. Sai/thiếu → từ chối toàn bộ tính năng.
- `solve(pixel, robot_xy)`: `d = (R − C) + M·(ref − p)`; điểm kiểm tra `C + d`, tiếp cận/gắp `N + d` (như `webserver/robot_pick.py`, đã đối chiếu với các lần thử thật).
- `summarize(frames)`: lấy các khung có **đúng 1 đĩa nguyên vẹn** (không `partial`), `conf ≥ 0.5`; cần ≥ 10/15 khung hợp lệ; trung vị pixel; độ dao động (mm) ≤ 0,5 mm.

### 4.4 Task (`kr810_gui/tasks/camera_pick.py`)
Giống `PickPlaceTask`: nhận API motion của app, `aborted()`, `on_event()`; không import ROS/Qt/vision.

```
0. Kiểm tra đầu: tính năng bật, hiệu chuẩn hợp lệ, worker sẵn sàng, APP ENABLE, KORD trực tiếp
1. MoveJoint → góc khớp tư thế chụp (trong file hiệu chuẩn)
2. Đo: robot đứng yên + KORD + TCP đúng tư thế chụp (≤ 0,5 mm, hướng ≤ 0,5°)
       → measure(not_before = lúc đứng yên) → summarize → d
3. Giới hạn: |dX| ≤ LIMIT_X, |dY| ≤ LIMIT_Y (mặc định 120 / 25 mm, trần cứng 150 / 40)
4. Vòng kiểm tra (tối đa 3 lần):
       MoveLinear ngang ở Z chụp → C + d   (TCP đúng ≤ 0,5 mm, hướng đúng)
       đo lại → phần còn lệch r; r ≤ 1,0 mm → ĐẠT; r > 10 mm → LỖI (có gì sai); còn lại d ← d + r
5. MoveLinear → điểm tiếp cận (N + d, Z tiếp cận) — chéo xuống
6. MoveLinear → điểm gắp (N + d, Z gắp), tốc độ hạ thấp — DỪNG, báo "đã tới vị trí gắp"
```
- Hướng tool của mọi MoveLinear = hướng đo được ở tư thế chụp (sau MoveJoint), không lấy số RPY làm tròn trên pendant.
- Trước mỗi MoveLinear: kiểm tra điểm kỳ dị trên đoạn thẳng bằng `check_linear_step` hiện có (từ chối ở ≥ 30, giới hạn tốc độ từ 17).
- Tốc độ mặc định: MoveJoint 20 deg/s, ngang/chéo 40 mm/s, hạ 20 mm/s (thấp hơn trần hiện có).
- Bất kỳ cổng nào không đạt → **dừng tại chỗ**, không tự lùi, trạng thái LỖI với lý do rõ ràng.

### 4.5 Tích hợp vào app
- `RobotApplication.camera_pick_to_grip()`: claim kiểu "task" (một chủ sở hữu robot), dùng **abort epoch** như các task khác, bị từ chối khi EXPORT/IMPORT đang chờ/chạy, khi có jog, khi tính năng tắt.
- Cờ tính năng `KR810_CAMERA_PICK=1` (mặc định **tắt**); file hiệu chuẩn `KR810_CAMERA_PICK_CALIBRATION` (mặc định `~/.config/kr810_control/camera_pick.json`, dữ liệu runtime, không nằm trong repo; app không bao giờ ghi đè).
- Ranh giới kiến trúc (cập nhật test kiến trúc): chỉ `tasks/camera_pick.py` và `application/core.py` được import `camera_pick`; chỉ `application` được dùng `VisionWorkerClient`; `vision/` vẫn không import robot/application.
- Telemetry: mỗi lần chạy ghi các sự kiện (đo, giới hạn, kiểm tra, tới nơi/lỗi) + ảnh đã vẽ vào thư mục telemetry hiện có.

### 4.6 Giao diện (tab "Camera gắp")
- Trạng thái worker (model, GPU/CPU, camera, focus), hiệu chuẩn (ngày, tư thế chụp).
- Ảnh trực tiếp ≤ 5 fps với tâm camera ◇, tâm gripper giả định ⊕, trục +X/+Y robot, vật đang thấy (khung Camera ở giữa cửa sổ).
- Nút **"Tới vị trí gắp (camera)"** → hộp xác nhận một lần (giới hạn, tốc độ, "robot sẽ tự di chuyển") → chạy; danh sách bước ●/✓/✗ với số đo; nút DỪNG TÁC VỤ hiện có dùng được suốt chu trình.
- Không có nút đóng gripper tự động ở giai đoạn 1 (dùng nút gripper hiện có).

## 5. An toàn

| Rủi ro | Biện pháp |
|---|---|
| Số đo cũ / đo khi robot còn di chuyển | `not_before` = thời điểm KORD xác nhận đứng yên; khung chụp trước đó bị bỏ |
| Robot không đúng tư thế/hướng chụp (nguyên nhân lỗi 07–08/12) | So TCP + RPY với file hiệu chuẩn trước mỗi lần đo (≤ 0,5 mm / 0,5°) |
| Detect nhầm, nhiều đĩa, đĩa bị cắt | ≥ 10/15 khung có đúng 1 đĩa nguyên vẹn, dao động ≤ 0,5 mm |
| Ngoại suy xa | Giới hạn hộp + vòng kiểm tra bắt buộc + trần 3 vòng |
| Camera bị va / hiệu chuẩn sai | **Cổng so nền cố định** (thêm 2026-12-09, người vận hành duyệt): ở lần đo tại tư thế chụp, worker so dải máy móc phía trên ảnh với ảnh chuẩn trong file hiệu chuẩn (`background.image`, `background.rows`); dịch > 3 px hoặc độ khớp < 0,7 → LỖI. Lý do: 09/12 khung nhìn ở tư thế chụp đã lệch ~286 px so với ảnh chuẩn 07/12 mà vòng kiểm tra không phát hiện được. Ngoài ra: vòng kiểm tra không hội tụ hoặc r > 10 mm → LỖI |
| Worker treo/chết | Timeout + kill, task dừng |
| Va thanh chắn / điểm kỳ dị | Chỉ MoveLinear đoạn thẳng đã kiểm tra; tốc độ thấp; tư thế chụp bằng góc khớp đã dạy |
| Người vận hành không kịp phản ứng | Xác nhận trước khi chạy, dừng ở điểm gắp, gripper không đóng, E-stop + DỪNG TÁC VỤ |

Giữ nguyên mọi cổng hiện có: APP ENABLE, KORD xác nhận tới đích, một chủ sở hữu lệnh, ABORT epoch, dead-man jog. ABORT phần mềm không phải E-STOP.

## 6. Kiểm thử

- **Đơn vị**: toán `solve`/`summarize` với số liệu thật 07–08/12 (phải ra đúng các toạ độ đã gắp đồng tâm); đọc file hiệu chuẩn hỏng; client với worker giả (treo, trả sai `id`, trả lỗi).
- **Task trên backend offline** (như `spike_camera_pick/app_demo.py`): worker giả phát lại ảnh thật + tịnh tiến theo hiệu chuẩn; các ca: đúng chỗ, lệch 50 mm, vượt giới hạn, đĩa bị cắt, hai đĩa, worker treo, robot sai tư thế chụp, ABORT giữa chừng, vòng kiểm tra không hội tụ.
- **Kiến trúc**: test ranh giới import; khoá/luồng như các test hiện có.
- **Trên robot (người vận hành, có duyệt, Master Speed ≤ 25 %)** — thêm vào `docs/EXPERIMENT_PLAN.md` (T7):
  1. Chỉ đo (không chuyển động): so số với app camera Tkinter.
  2. Chạy tới điểm kiểm tra rồi dừng.
  3. Chạy tới điểm tiếp cận (Z 195) rồi dừng.
  4. Chạy đủ tới điểm gắp; 10 vị trí vật khác nhau; đánh giá đồng tâm.

## 7. Quyết định trước khi code (đã chốt 08/12)
1. **Tư thế chụp** (ghi bằng "Ghi tư thế", 16:40): TCP 142,03 / −707,97 / 390,03; RPY 179,85 / 0,02 / −106,99; J = −83,411 · 45,458 · −7,413 · 67,058 · 5,582 · 68,155 · −163,632.
2. **Giới hạn mặc định** (người vận hành chưa có số; quyết định của người viết thiết kế, chỉnh được trong file hiệu chuẩn, có trần cứng 200 / 40 mm):
   - **X ±120 mm**: đã gắp đồng tâm ở +118,6 và −193 mm (có kiểm tra); robot với tới X ≈ −63 ở Z 390, tức khoảng −205 mm so với tư thế chụp; ảnh còn chỗ ±200 mm.
   - **Y ±25 mm**: thử thật mới tới 16 mm; phía xa robot gần hết tầm với (mô hình: chỉ số kỳ dị ~25 ở −25 mm, Z 95).
3. Giai đoạn 1 **dừng ở điểm gắp**, gripper do người vận hành đóng.

## 8. Để người làm tự quyết
Tên lớp/hàm cụ thể, định dạng sự kiện telemetry, bố cục chi tiết của tab, cách vẽ lớp phủ (tái dùng `webserver/robot_pick.py` hoặc viết lại trong `ui/`).

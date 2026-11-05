# KR810 Control — Đánh giá kiến trúc & Lộ trình phát triển

> Ngày lập: 2026-10-31 · Trạng thái: **giai đoạn 0–4 đã triển khai phần mềm (nhánh `feature/roadmap-phases`); giai đoạn 1 chờ kiểm chứng vật lý**
> Cơ sở: đọc source code + chạy bộ test offline (118 test, OK trên máy lab).
> **Chưa có nội dung nào trong tài liệu này được kiểm chứng trên robot thật.**
> Quy tắc trong `AGENTS.md` và `docs/APP_OVERVIEW.md` luôn được ưu tiên.

---

## 1. Thành phần đã xây dựng tốt

| Thành phần | Lý do |
|---|---|
| Xác nhận chuyển động hai điều kiện | Lệnh chỉ hoàn tất khi có phản hồi service ROS **và** vị trí đo thực tế tới đích (dung sai + số mẫu ổn định). Đúng nguyên tắc cho robot thật. |
| Phân tầng rõ ràng | `PickPlaceTask` không phụ thuộc Qt/MQTT; `MotionController`, `GripperController` nhận phụ thuộc qua tham số (dependency injection) → test offline được. Visualization chỉ đọc. |
| Một route cho hai chiều | A→B (EXPORT) và B→A (IMPORT) dùng chung một trình tự → một chỗ kiểm chứng. |
| Nhiều lớp cổng an toàn phần mềm | APP ENABLE, hộp xác nhận mặc định "No", preflight (SystemState, KORD, service), kiểm tra hình học A/A' và B/B', từ chối MQTT retained, ABORT không bị lệnh thủ công xóa. |
| Dữ liệu vận hành tách khỏi source | Điểm dạy và luồng MQTT lưu ở `~/.config/kr810_control/`, ghi nguyên tử. |
| Contract test | Khóa các hành vi quan trọng: HOME, thứ tự bước, ranh giới GUI/MQTT. |

---

## 2. Vấn đề kỹ thuật cần ưu tiên

| Mức | Vấn đề | Vị trí | Nguyên nhân gốc | Tác động | Hướng xử lý |
|---|---|---|---|---|---|
| **P1** | Mất KORD giữa MoveJoint | `robot/motion.py` `MotionController.move_joint` | `kord.live()` chỉ kiểm tra trước khi gửi; khi chạy `current_joint` tự chuyển sang `/joint_states` | Xác nhận "đã tới đích" có thể dựa vào nguồn bị kiến trúc cấm | Kiểm tra KORD liên tục trong vòng chờ; mất KORD → dừng xác nhận, báo lỗi, chờ settle |
| **P1** | Jog không có deadman | `ros_node.py` `publish_jog` / `jog_joint` | Timer 100 Hz phát `jsvel` tới khi gọi `stop_jog()` | GUI mất sự kiện nhả nút → khớp tiếp tục quay | GUI gửi heartbeat khi giữ nút; quá ~250 ms không có heartbeat → tự `stop_jog()` |
| **P1** | Không kiểm tra tư thế xuất phát | `tasks/pick_place.py` bước 1 | MoveJoint từ vị trí bất kỳ tới A'/B', không có motion planning | Quỹ đạo khó đoán khi robot đang ở pose lạ | Gate: chỉ chạy khi robot gần HOME hoặc gần approach nguồn (ngưỡng góc khớp cấu hình được) |
| **P1** | Project chưa dùng Git | thư mục gốc | Không có `.git` dù AGENTS/README yêu cầu | Không có baseline để rollback/so sánh | `git init`, commit baseline, làm theo nhánh |
| **P1** | Trigger MQTT không xác thực | luồng MASTER/CONVOFF, broker | Payload text không có job ID/timestamp; broker không bật xác thực | Client bất kỳ trong mạng lab có thể khởi động quy trình đang arm | Bật auth + ACL cho Mosquitto (topic trigger chỉ ESP32 được publish) |
| P2 | `RosNode` quá lớn | `ros_node.py` (~1576 dòng) | Gộp ROS I/O, jog, lệnh thủ công, preflight, máy trạng thái MQTT, route | Khó test, khó mở rộng; trạng thái là chuỗi tự do trong dict | Tách module (mục 3) |
| P2 | Gripper không có phản hồi | `ros_node.py` `gripper_feedback_checker = None` | Chỉ có xung + thời gian chờ | Không biết đã kẹp được vật | Tích hợp phản hồi 3FG25 nếu Kassow/OnRobot cung cấp (giai đoạn 5) |
| P2 | Code chết | `mqtt/protocol.py`, `mqtt/validation.py`, `simulation/` | Chuỗi JSON interlock không còn được nối | Gây nhầm lẫn cho người/agent | Viết lại simulator theo luồng MASTER hoặc lưu trữ riêng |
| P2 | Biến dùng chung không có lock | `_motion_busy`, `_robot_state`, … | Đọc/ghi từ nhiều luồng | Hiếm gây lỗi, nhưng sai chuẩn đồng thời | Gom vào snapshot có lock |
| P2 | Status retained 5 Hz | `ros_node.py` `_emit_status` | Mỗi lần emit đều publish retained | Tải broker không cần thiết | Giảm tần suất, chỉ publish khi đổi |
| P2 | Khả năng tái lập build | `native/kord_joint_stream` (binary), `requirements.txt` | Binary nằm trong repo; phiên bản thư viện không cố định | Khó dựng lại trên máy khác | Build từ source, pin phiên bản, sửa `check_project.sh` |

---

## 3. Thành phần có thể cải thiện

### 3.1 Máy trạng thái tường minh
- `Enum` trạng thái + bảng chuyển trạng thái thuần trong module riêng.
- Lợi ích: test mọi chuyển hợp lệ/không hợp lệ; vẽ sơ đồ trạng thái cho luận văn.
- Đã cân nhắc: thư viện `transitions`, SMACH, Behavior Tree → **chọn tự viết** vì quy trình tuần tự, nhỏ, không thêm phụ thuộc, dễ trình bày hình thức.

### 3.2 Tách `RosNode`
- `ProcessCoordinator` (quy trình, preflight) · `MqttWorkflow` (trigger/completion) · `RosNode` mỏng (ROS I/O).
- Giữ nguyên API GUI đang dùng để không phá contract test.

### 3.3 Backend giả lập offline
- Fake ROS / KORD / gripper tại tầng controller (đã hỗ trợ dependency injection).
- Chạy GUI không cần robot: demo, quay video luận văn, test tích hợp.

### 3.4 Dọn code chết
- Đề xuất **viết lại simulator theo luồng MASTER** để làm công cụ thực nghiệm offline (thay vì xóa).

### 3.5 Khả năng tái lập
- Pin phiên bản thư viện, build binary KORD từ source, `check_project.sh` quét toàn bộ package.

---

## 4. Chức năng bổ sung cho luận văn

Mục tiêu: **đo và đánh giá các chức năng hiện có**, không mở rộng mục tiêu nghiên cứu.

| Chức năng | Cơ sở lý thuyết / chỉ số | Phương pháp kiểm chứng |
|---|---|---|
| Bộ ghi telemetry (JSONL mỗi chu trình) | Timestamp từng bước, mẫu khớp KORD, TCP, sự kiện MQTT, kết quả | Test offline với backend giả lập |
| Thời gian chu trình | T_cycle, thời gian từng bước, tỷ lệ MoveJoint / MoveLinear | N chu trình trên robot thật |
| Độ chính xác & độ lặp lại vị trí | **ISO 9283**: AP (accuracy) và RP = l̄ + 3·S_l tại A và B | Người vận hành chạy N chu trình |
| Độ trễ hệ thống | Cảm biến → `CONVOFF` → lệnh chuyển động đầu tiên; hoàn tất → `CONVON` | Timestamp tại app và broker |
| Độ tin cậy | Tỷ lệ chu trình thành công, phân loại lỗi theo bước | Test chèn lỗi offline + log thực tế |
| Script phân tích & màn hình lịch sử | Bảng, biểu đồ (pandas, matplotlib) cho chương "Kết quả" | Chạy trên dữ liệu đã ghi |

**Quyết định lưu trữ telemetry:**
- rosbag2: chuẩn ROS, nhưng không ghi sự kiện tầng ứng dụng và luồng KORD trực tiếp.
- SQLite: truy vấn tốt, nhưng phức tạp hơn mức cần.
- **Chọn JSONL append-only, xuất CSV**: đơn giản, an toàn khi crash, dễ phân tích. Bộ ghi chỉ **đọc** trạng thái, không ảnh hưởng điều khiển.

---

## 5. Lộ trình

| Giai đoạn | Nội dung | Ảnh hưởng phần cứng | Phê duyệt |
|---|---|---|---|
| **0. Nền tảng** (~0,5 ngày) | `git init` + commit baseline, sửa script kiểm tra, pin thư viện | Không | Duyệt kế hoạch |
| **1. An toàn & độ tin cậy** | Gate KORD liên tục, deadman jog, gate tư thế xuất phát, lock trạng thái dùng chung | **Có** — đổi hành vi chuyển động | **Có**, kèm kế hoạch thử vật lý cho từng thay đổi |
| **2. Kiến trúc** | Máy trạng thái tường minh, tách `RosNode`, backend giả lập, simulator theo luồng MASTER | Không (API giữ nguyên) | Duyệt kế hoạch |
| **3. Đo lường luận văn** | Telemetry, script phân tích, màn hình lịch sử chu trình | Không (chỉ đọc) | Duyệt kế hoạch |
| **4. Thực nghiệm** | Soạn quy trình thí nghiệm (ISO 9283, độ trễ, độ tin cậy); người vận hành chạy | Người vận hành thực hiện | Người vận hành |
| **5. Tùy chọn** | Phản hồi gripper 3FG25, auth/ACL broker | Có | Có |

**Thứ tự đề xuất:** 0 → 2 → 3 → 1 → 4.
Giai đoạn 2 và 3 không chạm vào điều khiển nên an toàn để làm trước; backend giả lập (giai đoạn 2) giúp kiểm thử offline kỹ trước khi sửa phần chuyển động (giai đoạn 1).

---

## 6. Quyết định cần chủ project xác nhận

1. Các giai đoạn được duyệt (đề xuất duyệt ngay **0, 2, 3**; giai đoạn 1 duyệt riêng sau khi có thiết kế chi tiết + kế hoạch thử vật lý).
2. Các chỉ số mục 4 có nằm trong phạm vi luận văn đã được duyệt không; nếu chỉ một phần, giai đoạn 3 sẽ thu hẹp tương ứng.

## 7. Nhật ký phê duyệt

| Ngày | Giai đoạn | Quyết định | Ghi chú |
|---|---|---|---|
| 2026-10-31 | 0, 2, 3, 1, 4 | Chủ project duyệt "thực hiện các đề xuất theo thứ tự đã nêu" | Giai đoạn 1 chỉ triển khai phần mềm + test offline; dùng sản xuất sau khi T1–T5 đạt |

## 8. Tình trạng triển khai

| Giai đoạn | Commit | Nội dung đã làm | Kiểm chứng |
|---|---|---|---|
| 0 | `Phase 0` | `.gitignore`, pin thư viện, `check_project.sh`, lịch sử Git (bundle + patch) | Offline |
| 2 | `Phase 2` | `RobotApplication` (lõi không phụ thuộc ROS), `RosNode` mỏng, FSM quy trình + FSM MQTT, chính sách status, backend offline + cell giả lập; sửa 4 lỗi hành vi (abort khi chờ, reset khi chờ, đồng hồ chu trình, abort "dính") | Offline, end-to-end trên cell giả lập |
| 3 | `Phase 3` | Telemetry JSONL, phân tích ISO 9283 / thời gian chu trình / độ trễ / độ tin cậy, CLI, tab Lịch sử | Offline (dữ liệu giả lập) |
| 1 | `Phase 1` | Gate KORD liên tục, deadman jog (keep-alive + `isDown` + mất focus), gate tư thế xuất phát | Offline — **chờ T1–T5 trên robot** |
| 4 | `Phase 4` | `EXPERIMENT_PLAN.md`, cập nhật APP_OVERVIEW / ARCHITECTURE / CONFIGURATION / MQTT_PROTOCOL / README / AGENTS | — |
| UI | `feature/ui-control-room` (`b882830`…`10ae42c`) | Giao diện "Control Room Console" (chỉ tầng UI): vùng Bắt đầu/RESET ghim, bảng Điều kiện chạy (chỉ phản ánh kiểm tra có sẵn), tiến trình 5 bước, chip ROS 2 / KORD / MQTT / TP, nhật ký có mức độ + bộ lọc, Lịch sử gọn, khung Camera chuẩn bị cho YOLO (chỉ quan sát). Thiết kế: `DESIGN.md`, `PRODUCT.md`; kế hoạch: `docs/superpowers/plans/2026-11-05-control-room-ui.md` | Offline: 283 test; ảnh chụp 1120×680 / 1280×720 / 1500×900 trên cell giả lập — **chưa xem trên máy lab có VTK thật** |

Còn mở: phản hồi gripper 3FG25, auth/ACL broker (giai đoạn 5, tùy chọn); chuỗi JSON interlock cũ vẫn giữ nhưng không dùng.

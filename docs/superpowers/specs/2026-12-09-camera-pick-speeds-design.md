# Thiết kế: Tốc độ chỉnh được cho "Tới vị trí gắp (camera)"

Ngày: 2026-12-09 · Trạng thái: **ĐÃ DUYỆT 09/12** (người vận hành: "duyệt, bắt đầu làm đi") · Sửa đổi `2026-12-08-camera-pick-design.md` (tốc độ là hằng số trong code, mục 4 và hộp xác nhận ở mục 5). Thiết kế đó đã được duyệt. Người vận hành đồng ý hướng sửa ngày 09/12: thêm 3 ô chỉnh tốc độ với các mức trần đề xuất ("đồng ý, cập nhật đặc tả trước đi").

## 1. Lý do

Tốc độ của chu trình hiện là hằng số trong `kr810_gui/settings/camera_pick.py`. Bảng "Tốc độ" ở tab quy trình không áp dụng cho chu trình này. Muốn đổi tốc độ, người vận hành chỉ có cách giảm Master Speed trên Teach Pendant, mà cách đó làm chậm mọi bước theo cùng tỉ lệ.

## 2. Phạm vi

**Làm:**
- Thêm mục **"Tốc độ"** trong tab "Camera gắp" với 3 ô chỉnh.
- Lưu giá trị qua các lần khởi động lại app.
- Hộp xác nhận hiện đúng tốc độ sẽ chạy.
- Telemetry ghi lại tốc độ đã dùng.

**Không làm:**
- Không đổi đường đi, thứ tự bước, đích, cổng tư thế hay cổng kiểm tra.
- Không đổi giới hạn gần điểm kỳ dị: từ chối khi chỉ số ≥ 30, giới hạn 10 mm/s từ chỉ số 17.
- Không đổi tốc độ của trình hiệu chỉnh: nâng, MoveJoint về tư thế chụp, đo tỉ lệ 10 mm/s.
- Không đổi file hiệu chuẩn, cờ `verified` hay file điểm đã dạy.
- Không gắn vào EXPORT/MQTT.

**Thất bại dù "chạy được":**
- Robot chạy với tốc độ khác số trong hộp xác nhận.
- Tốc độ ngoài phạm vi tới được lệnh robot, dù qua file lưu hỏng hay qua lệnh gọi không qua giao diện.
- Đổi ô chỉnh trong lúc đang chạy làm đổi tốc độ của lần đang chạy.

## 3. Ba ô chỉnh

| Ô chỉnh | Áp dụng cho bước | Phạm vi | Mặc định (= hiện tại) |
|---|---|---|---|
| MoveJoint về tư thế chụp | CAM_1 | 1–30 °/s | 20 |
| Dịch ngang và chéo xuống tiếp cận | CAM_4 (mọi lần kiểm tra), CAM_5 | 1–100 mm/s | 40 |
| Hạ xuống điểm gắp | CAM_6 | 1–50 mm/s | 20 |

- Mức trần 30 °/s và 100 mm/s bằng mức trần ở tab quy trình. Mức trần 50 mm/s cho bước hạ thấp hơn, vì đoạn đó ở sát vật.
- Bước 0.1, giá trị lẻ được làm tròn tới 0.1.
- Kiểu nhập giống tab quy trình: gõ số chỉ có hiệu lực khi bấm Enter hoặc rời ô.
- Master Speed trên Teach Pendant vẫn nhân thêm lên mọi tốc độ như trước.
- Giới hạn 10 mm/s gần điểm kỳ dị vẫn áp dụng. Tốc độ thực là giá trị nhỏ hơn giữa ô chỉnh và giới hạn đó.
- Các ô bị khoá khi chu trình đang chạy (trạng thái "starting" hoặc "running") và khi tính năng tắt.

## 4. Giá trị đã xác nhận là giá trị sẽ chạy

1. Bấm "Tới vị trí gắp (camera)" thì giao diện đọc 3 ô một lần và ghi đúng các số đó vào hộp xác nhận:
   - "1. MoveJoint về tư thế chụp (X °/s)";
   - "2. … dịch ngang và chụp kiểm tra (Y mm/s)";
   - "3. Chéo xuống điểm tiếp cận (Y mm/s), hạ thẳng xuống điểm gắp (Z mm/s)".
2. Bấm Yes thì giao diện gọi `camera_pick_to_grip(speeds)` với **chính bộ số đó**.
3. Core kiểm tra lại từng số: phải là số hữu hạn và nằm trong phạm vi ở mục 3. Số nào sai thì core từ chối chạy với lý do "tốc độ … ngoài phạm vi …", robot không di chuyển.
4. Gọi mà không truyền `speeds` (từ chỗ khác ngoài giao diện) thì core dùng giá trị đang lưu, sau khi kiểm tra như bước 3.
5. Task nhận bộ số cố định lúc tạo. Đổi ô chỉnh hay đổi file lưu sau đó không ảnh hưởng lần đang chạy.

## 5. Lưu giá trị

- File riêng `~/.config/kr810_control/camera_pick_speeds.json`, đổi được bằng biến `KR810_CAMERA_PICK_SPEEDS`. Nội dung: `{"joint_deg_s": 20, "linear_mm_s": 40, "descent_mm_s": 20}`.
- Không dùng file hiệu chuẩn, vì file đó chỉ trình hiệu chỉnh được ghi (có sao lưu) và đổi tốc độ không làm hiệu chuẩn mất kiểm chứng.
- Đổi một ô thì ghi lại cả file: ghi ra file tạm rồi đổi tên, để file không bao giờ nằm dở dang.
- Lúc khởi động, file thiếu thì dùng mặc định. File hỏng (JSON sai, thiếu khoá, số không hữu hạn hoặc ngoài phạm vi) thì dùng mặc định cho khoá hỏng và ghi một dòng cảnh báo vào log app. Không bao giờ kẹp một số ngoài phạm vi về phạm vi.
- Không ghi được file (thư mục chỉ đọc, đĩa đầy) thì giá trị mới vẫn dùng được trong phiên này và app báo "không lưu được tốc độ: …" trong log.

## 6. Telemetry

Dòng mở đầu lần chạy (`cycle_start`) ghi `joint_speed` / `linear_speed` / `descent_speed` bằng đúng số đã chạy và thêm `speeds: {"joint_deg_s", "linear_mm_s", "descent_mm_s"}`. Mỗi lệnh MoveLinear vẫn ghi tốc độ thực đã gửi, kể cả khi bị giới hạn gần điểm kỳ dị.

## 7. Kiến trúc

- `settings/camera_pick.py`: thêm đường dẫn file, mặc định và phạm vi, ví dụ `SPEED_LIMITS = {"joint_deg_s": (1, 30, 20), "linear_mm_s": (1, 100, 40), "descent_mm_s": (1, 50, 20)}`. Ba hằng số cũ chỉ còn là mặc định.
- `camera_pick/speeds.py` (mới, chỉ thư viện chuẩn): `validate_speeds(d) -> (dict | None, reason)`, `load_speeds(path) -> (dict, warnings)`, `save_speeds(path, d)`.
- `application/core.py`:
  - `camera_pick_speeds()` trả giá trị đang dùng;
  - `camera_pick_set_speeds(d)` kiểm tra và lưu, trả `(ok, reason)`;
  - `camera_pick_to_grip(speeds=None)` kiểm tra như mục 4 rồi truyền cho task.
- `tasks/camera_pick.py`: `CameraPickTask(..., speeds)` dùng `speeds` thay cho ba hằng số.
- `ui/camera_pick_panel.py`: thẻ "Tốc độ" với 3 `QDoubleSpinBox`, hộp xác nhận lấy số từ các ô.

## 8. Kiểm thử

**Đơn vị:**
- `validate_speeds` nhận đúng biên 1 / 30 / 100 / 50 và từ chối 0, 30.1, NaN, inf, chuỗi, khoá thiếu.
- `load_speeds` với file thiếu, JSON hỏng hoặc một khoá ngoài phạm vi trả mặc định cho khoá đó kèm cảnh báo, giữ nguyên các khoá đúng.
- `save_speeds` rồi `load_speeds` cho lại đúng giá trị.

**Task trên backend offline:**
- Tốc độ truyền vào xuất hiện đúng ở MoveJoint CAM_1, mọi MoveLinear CAM_4/CAM_5 và CAM_6.
- Đoạn gần điểm kỳ dị vẫn bị giới hạn 10 mm/s.

**Core:**
- `camera_pick_to_grip` với số ngoài phạm vi thì từ chối và không gửi lệnh nào.
- Không truyền số thì dùng giá trị đã lưu.
- Đổi giá trị sau khi task đã tạo thì không đổi tốc độ của task đó.
- Dòng `cycle_start` có `speeds`.

**Giao diện (offscreen):**
- Hộp xác nhận ghi đúng số trong các ô, và Yes truyền đúng bộ số đó.
- Các ô bị khoá khi đang chạy.

**Trên robot:** thêm vào `docs/EXPERIMENT_PLAN.md`:
- **T7.13:** đặt dịch ngang 20 mm/s, hạ 10 mm/s rồi chạy. Hộp xác nhận ghi 20 / 10, robot đi chậm thấy rõ, telemetry ghi đúng số.
- **T7.14:** khởi động lại app thì các ô giữ giá trị của T7.13.

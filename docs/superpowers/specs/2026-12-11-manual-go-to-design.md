# Thiết kế: "Đi tới" góc khớp J1–J7 và vị trí X, Y, Z trong tab Thủ công

Ngày: 2026-12-11 · Trạng thái: **ĐÃ DUYỆT 11/12** (người vận hành: "duyệt cả 2, bắt đầu làm đợt 1 đi") · Người vận hành đã chốt: tối đa 300 mm mỗi trục, Z đích thấp nhất 90 mm, đi 2 đoạn khi đổi cả Z lẫn X/Y, giao diện theo demo `demo_8_thu_cong_moi.png`.

## 1. Lý do

Tab Thủ công chỉ có nhấn giữ và dịch từng bước (tối đa 50 mm mỗi trục). Muốn tới một vị trí biết trước, người vận hành phải bấm nhiều lần.

## 2. Phạm vi

**Làm:**
- Ô nhập J1–J7 và X, Y, Z cùng hàng với nút jog, nút "Đi tới" và "Xóa".
- Hai hàm mới trong core: `go_to_joints`, `go_to_xyz`.

**Không làm:**
- Không đổi jog, dịch từng bước (vẫn tối đa 50 mm), HOME, chu trình A/B, Camera gắp.
- Không nhập hướng tool. XYZ luôn giữ hướng hiện tại.
- Mức sàn Z không áp dụng cho jog, dịch từng bước và đích J1–J7.
- Không phát MQTT. Không gắn vào EXPORT/IMPORT.
- Không hiệu chuẩn mô hình động học (mục 8).

**Thất bại dù "chạy được":**
- Robot tới đích khác với số trong hộp xác nhận.
- Ô không gõ mà trục/khớp đó vẫn đổi đích.
- Lệnh đi được khi ĐIỀU KHIỂN tắt, hoặc khi đang có tác vụ khác.
- Đoạn 2 vẫn chạy sau khi bấm DỪNG TÁC VỤ ở đoạn 1.

## 3. Nhập liệu

- Ô chưa gõ hiện giá trị robot đang báo về. Ô đã gõ thì viền xanh và **không bị giá trị thật ghi đè**; bên cạnh hiện mức thay đổi.
- Dấu phẩy và dấu chấm đều là dấu thập phân. XYZ 1 chữ số lẻ, góc khớp 2 chữ số lẻ.
- Lăn chuột không đổi số.
- Số sai thì ô viền đỏ, hiện lý do và khóa "Đi tới". Không bao giờ tự kẹp về giới hạn.

| Giá trị | Giới hạn |
|---|---|
| J1, J3, J5, J6, J7 | −360…360° |
| J2, J4 | −70…180° |
| X, Y, Z | cách vị trí hiện tại tối đa 300 mm mỗi trục |
| Z đích | ≥ 90 mm, kể cả khi ô Z không gõ |
| Tốc độ khớp | 1–30 °/s, mặc định 10 |
| Tốc độ XYZ | 1–50 mm/s, mặc định 20 (dùng chung với jog XYZ) |

- "Xóa", đổi trang Khớp/XYZ, hoặc đi tới nơi thành công thì các ô trở về giá trị thật. Lệnh thất bại thì giữ số đã gõ.

## 4. Xác nhận

1. Bấm "Đi tới" thì app chốt: đích (ô không gõ = giá trị lúc bấm), tốc độ, vị trí và góc khớp lúc bấm.
2. Hộp xác nhận, mặc định "Không", ghi giá trị cũ → mới, tốc độ, và với XYZ là thứ tự đoạn. Kèm:
   - Khớp: "MoveJoint không đi đường thẳng và không tránh va chạm."
   - XYZ: "App không biết vật cản trên đường đi."
   - Cả hai: "Robot đã chạy thì app không dừng giữa chừng được, hãy giữ E-STOP trong tầm tay."
3. Bấm "Có" thì core nhận **đúng bộ số đã chốt**.

## 5. Kiểm tra trong core trước khi gửi lệnh

Sai một điều thì từ chối, ghi lý do vào log, không gửi lệnh nào:

1. ĐIỀU KHIỂN bật; giành được quyền "manual" (không tác vụ, jog, lệnh khác hay EXPORT/IMPORT).
2. Mọi số hữu hạn và đúng giới hạn ở mục 3. Core tự kiểm tra lại, không tin giao diện.
3. Robot đứng yên, dữ liệu khớp còn mới, vị trí TCP không cũ hơn 0.5 s.
4. Robot chưa bị dời khỏi vị trí lúc bấm: lệch ≤ 1 mm (XYZ) hoặc ≤ 0.5° mỗi khớp.
5. Riêng XYZ: `check_linear_path` trên **cả các đoạn**, lấy mẫu 1 mm (nâng `max_samples` lên 600; mặc định 60 quá thưa với 300 mm). Từ chối khi chỉ số kỳ dị ≥ 30, vượt giới hạn khớp hoặc khớp nhảy > 5°. Chỉ số ≥ 17 thì tốc độ là min(đã chọn, 10 mm/s).

## 6. Chuyển động

**Khớp:** một lệnh MoveJoint qua `MotionController.move_joint`, giữ nguyên cổng KORD hiện có. Không dùng `move_point`, vì hàm đó phát MQTT "completed"/"fault".

**XYZ:** MoveLinear khung BASE, giữ hướng tool lúc bấm. Bộ điều khiển Kassow tự tính góc khớp; app không gửi góc khớp nào.

| Thay đổi | Các đoạn |
|---|---|
| Chỉ Z, hoặc chỉ X/Y | 1 đoạn |
| X/Y và Z giảm | X/Y trước, rồi hạ Z |
| X/Y và Z tăng | nâng Z trước, rồi X/Y |

- Thay đổi dưới 0.05 mm coi như không đổi.
- Cả hai đoạn nhắm vào đích và hướng tuyệt đối đã chốt, không cộng dồn sai số.
- Giữa hai đoạn: chờ robot đứng yên, kiểm tra lại DỪNG TÁC VỤ, ĐIỀU KHIỂN và mục 5.3, 5.5 từ vị trí thật.
- Mỗi đoạn xong khi lệch ≤ 0.75 mm và ≤ 1°. Không tiến thêm 30 s thì báo lỗi. Đoạn 1 lỗi thì không chạy đoạn 2.
- DỪNG TÁC VỤ, Dừng jog và tắt ĐIỀU KHIỂN **không dừng được đoạn đang chạy**. Muốn dừng ngay phải dùng Teach Pendant hoặc E-STOP.

## 7. Kiến trúc

- `settings/motion.py`: `GO_TO_MAX_AXIS_MM = 300.0`, `GO_TO_MIN_Z_MM = 90.0`, `GO_TO_MAX_XYZ_SPEED_MM_S = 50.0`, các dung sai ở mục 5.
- `robot/go_to.py` (mới, thuần tính toán): kiểm tra số nhập và `plan_legs(current, target)`.
- `application/core.py`: `go_to_joints(target, speed, start_joints)`, `go_to_xyz(target, speed, start_pose)`, trả `(ok, reason)` khi nhận hoặc từ chối.
- `ui/manual_panel.py` (mới): thẻ "Di chuyển" thay ba thẻ jog/bước hiện tại. `ui/speed_row.py` (mới): thanh tốc độ.

## 8. Về mô hình URDF

- URDF của app trùng kích thước với bản trên GitLab của Kassow (`kassowrobots/kassow-kord-driver`, do b-robotized bảo trì). Đó là kích thước thiết kế chung của KR810.
- So với 34 tư thế thật đã ghi, sau khi khớp độ lệch tool: trung vị 0.43 mm, rms 1.05 mm, lớn nhất 3.91 mm.
- Ở đây mô hình chỉ dùng cho mục 5.5, nên sai số cỡ mm chấp nhận được và không cần hiệu chuẩn.

## 9. Kiểm thử

**Đơn vị:** `plan_legs` đủ bốn trường hợp và ngưỡng 0.05 mm; biên 300 / 300.1 mm, Z 90 / 89.9, J2 −70 / −70.1; từ chối NaN, inf, sai số phần tử.

**Core (backend giả):** từng điều ở mục 5 bị vi phạm thì không có lệnh nào được gửi; đúng thứ tự và đích của hai đoạn, cùng một hướng; DỪNG TÁC VỤ ở đoạn 1 thì không có đoạn 2; đoạn 1 lỗi thì không có đoạn 2; gần kỳ dị thì 10 mm/s; không có MQTT.

**Giao diện (offscreen):** giá trị thật không ghi đè ô đang gõ; số sai khóa nút; hộp xác nhận mặc định "Không" và truyền đúng bộ số; lăn chuột không đổi số.

**Trên robot** (người vận hành làm, Master Speed thấp), thêm vào `docs/EXPERIMENT_PLAN.md`:
- **T7.15:** J7 +5°. Chỉ J7 quay, tới đúng số.
- **T7.16:** X +20 mm. Đi ngang một đoạn, Z và hướng tool không đổi.
- **T7.17:** X +20 và Z −20 ở chỗ trống. Dịch ngang rồi mới hạ. Làm ngược lại: nâng rồi mới dịch.
- **T7.18:** bấm DỪNG TÁC VỤ trong đoạn 1 của T7.17. Robot đi hết đoạn 1 rồi dừng.
- **T7.19:** nhập Z 89 và X xa hơn 300 mm. Nút bị khóa, robot không chạy.

# Thiết kế: Đích kiểm tra = tâm camera, đo tỉ lệ bằng đoạn dịch dài (camera pick, giai đoạn 2b)

Ngày: 2026-12-09 · Trạng thái: **ĐÃ DUYỆT 09/12** (người vận hành: "duyệt, bắt đầu làm đi") · Sửa đổi `2026-12-08-camera-pick-design.md` (mục 4.3–4.4, bước CAM_4) và `2026-12-09-camera-pick-wizard-design.md` (mục 3 bước 4, mục 5). Hai thiết kế đó đã được duyệt. Người vận hành đồng ý hướng sửa ngày 09/12 ("đồng ý cả 2").

## 1. Lý do (số đo thật ngày 09/12)

Dữ liệu lấy từ hiệu chuẩn tạo bằng trình hiệu chỉnh lúc 15:29 và lần chạy lúc 15:32 (telemetry `20261209_153206_XX_001`).

1. **Đích kiểm tra không phải tâm camera.** Vòng kiểm tra đưa đĩa về *pixel chuẩn* (639.4, 346.8), là chỗ đĩa hiện lên khi gripper đồng tâm. Pixel này cách tâm ảnh (640, 360) 13 px, khoảng 5 mm. Khi chạy xong, màn hình hiện "Vật so với tâm camera: X +0.3 Y −5.0 mm". Người vận hành thấy vậy và hiểu là robot "đưa tâm camera về tâm vật bị lệch", dù gắp vẫn đúng (còn lệch 0.13 mm).
2. **Lần kiểm tra đầu hụt khoảng 2 mm.** Đĩa lệch −109.4 / −9.1 mm. Ảnh kiểm tra 1 còn lệch 2.14 mm, lần 2 còn 0.13 mm. Nguyên nhân là bước đo tỉ lệ ±10 mm cho tỉ lệ trục X thấp hơn 1.7% (2.652 so với 2.698 px/mm) và góc trục lệch khoảng 0.9°. Số đúng được đo bằng các đoạn dịch dài 144 mm (X) và 80 mm (Y) lúc 15:08–15:15: trục lệch 0.20° / 0.24° so với hàng/cột ảnh, phần xoay trung bình khoảng 0°. Tính lại lần chạy 15:32 bằng tỉ lệ đo từ đoạn dài thì lỗi lần kiểm tra đầu chỉ còn 0.23 / 0.40 mm.

## 2. Phạm vi

**Làm:**
- Vòng kiểm tra (CAM_4) đưa **tâm vật về tâm ảnh**, sau đó đi tiếp cận và hạ như cũ.
- Bước "Đo tỉ lệ" của trình hiệu chỉnh dịch **tới ±40 mm**, tự rút ngắn khi tầm với hoặc vùng ảnh không cho phép.
- Gợi ý giới hạn tính theo đường đi mới.
- Telemetry, nhãn bước và tài liệu cập nhật theo.

**Không làm:**
- Không đổi định dạng file hiệu chuẩn, không đổi cách tính điểm gắp, không đổi tốc độ và các cổng an toàn hiện có.
- Không đổi hiển thị, vì màn hình đã xoay quanh tâm camera.
- Không gắn vào EXPORT/MQTT, không tự đóng gripper.

**Thất bại dù "chạy được":**
- Điểm gắp khác với cách tính cũ (hai cách phải cho cùng điểm gắp, sai khác ≤ 0.01 mm khi cùng số đo).
- Đoạn dịch đo tỉ lệ đi vào vùng gần điểm kỳ dị, hoặc làm đĩa ra khỏi ảnh.
- File hiệu chuẩn cũ (v4, chưa đo lại tỉ lệ) bị từ chối.

## 3. Đích kiểm tra = tâm camera

Ký hiệu:
- C, N: XY của tư thế chụp và điểm gắp chuẩn.
- ref: pixel chuẩn.
- M: ma trận mm/px.
- c₀: tâm ảnh = `image_size / 2`, là "TÂM CAMERA" đang vẽ trên màn hình.
- R: XY của robot lúc chụp.
- p: pixel tâm đĩa.

| Đại lượng | Hiện tại | Mới |
|---|---|---|
| Độ lệch đĩa `d` (dùng cho giới hạn và điểm gắp) | `(R − C) + M·(ref − p)` | **không đổi** |
| Phần còn lệch để xét ĐẠT (≤ 1 mm) / LỖI (> 10 mm) | `M·(ref − p)` | **`r = M·(c₀ − p)`**: tâm vật so với tâm camera, đúng con số đang hiện trên màn hình |
| Đích MoveLinear kiểm tra (Z chụp) | `C + d` | **`C + d + s`** với `s = M·(c₀ − ref)`, hằng số cho mỗi hiệu chuẩn |
| Điểm tiếp cận / gắp | `N + d` (Z tiếp cận / Z gắp), `d` lấy từ ảnh kiểm tra cuối | **không đổi** |

- Sau mỗi ảnh kiểm tra, `d` cập nhật theo đúng công thức cũ. Có thể chứng minh `d_mới = d_cũ + r`, nên vòng lặp hội tụ về chỗ **tâm vật trùng tâm camera**.
- Điểm gắp được tính như cũ: `N + d = R + T + r`, với **T = (N − C) + M·(ref − c₀)** là đoạn cố định "tâm camera → gripper". Hai cách là một về toán học; chỉ chỗ robot dừng để chụp kiểm tra là khác.
- Hiệu chuẩn 15:29: `s` = (+0.30, −4.83) mm và `T` = (−0.30, −62.85) mm. Robot chỉ dịch thêm khoảng 5 mm ở bước kiểm tra. Với file cũ v4, `s` ≈ 48 mm: vẫn chạy được, các bước kiểm tra tầm với hiện có vẫn áp dụng.
- Giới hạn (CAM_3) vẫn đặt trên `d`, nên ý nghĩa các con số giới hạn hiện có không đổi. Kiểm tra điểm kỳ dị trước mỗi MoveLinear (đã có) chạy trên đoạn thẳng mới.
- Nhãn bước CAM_4: "Dịch ngang: tâm camera về tâm vật + chụp kiểm tra (≤ 1 mm)". Kết quả hiện "tâm vật cách tâm camera … mm".
- Telemetry `camera_measurement` thêm `from_camera_mm` (= r) và `target: "camera_centre"`.

## 4. Đo tỉ lệ bằng đoạn dịch dài (trình hiệu chỉnh, bước 4)

**Cách chọn đoạn dịch.** Với mỗi hướng +X, −X, +Y, −Y, lấy đoạn **dài nhất trong 40, 30, 20, 10 mm** thoả cả hai điều kiện:
- (a) Đĩa dự đoán (`ref + A·Δ`, với A là ma trận px/mm hiện có, hoặc giá trị danh định khi chưa có) vẫn nằm trong ảnh, cách mép ≥ 90 px.
- (b) Đoạn đi rồi về từ góc khớp tư thế chụp qua được kiểm tra đường thẳng với chỉ số kỳ dị ≤ 27, cùng ngưỡng với gợi ý giới hạn.

Nếu một hướng không đạt ngay cả với 10 mm thì **từ chối** bước này và báo lý do. Ngoài ra không có gì khác so với hôm nay.

**Không đổi:**
- Tốc độ 10 mm/s, có hộp xác nhận (hộp ghi rõ độ dài từng đoạn và tổng thời gian ước tính, khoảng 45 s).
- Về tư thế chụp giữa các lần dịch, đo 15 khung mỗi chỗ.
- Các cổng: APP ENABLE, claim "task", ABORT epoch, KORD xác nhận tới đích, kiểm tra đường thẳng.

**Khớp và kiểm tra:**
- Bình phương tối thiểu như cũ. Tỉ lệ 0.2–0.6 mm/px và hai trục vuông góc ±10° như cũ.
- **Sai số khớp ≤ 1.5 px** (hiện tại ≤ 1 px). Lý do: đoạn dài đi qua vùng ảnh rộng hơn nên chịu méo ống kính nhiều hơn. Phép đo ngày 09/12 cho thấy độ méo giữa hai trục khoảng 0.4°, tức khoảng 0.75 px trên đoạn 108 px. 1.5 px tương đương khoảng 0.55 mm.

**Kiểm tra tầm với ở tư thế chụp hiện tại (theo mô hình):** đoạn ±40 mm đi rồi về cho chỉ số kỳ dị lớn nhất 11.5 (+X), 11.1 (−X), 11.1 (+Y), 13.5 (−Y), đều đạt.

**Lưu thêm:** `wizard.scale_moves_mm` (đoạn dịch thật đã dùng) vào file hiệu chuẩn, để xem lại. Không ảnh hưởng tới các trường đang có.

## 5. Gợi ý giới hạn theo tầm với (thay mục 5 của thiết kế trình hiệu chỉnh)

Cách quét như cũ (bước 5 mm, trần 200/40 mm, chỉ số ≤ 27, kiểm tra cả 4 góc). Ba đoạn được kiểm tra đổi thành:
1. dịch ngang ở Z chụp `C → C + d + s`;
2. chéo xuống `C + d + s → N + d` (Z tiếp cận);
3. hạ thẳng tới Z gắp.

Điều kiện "đĩa còn trong ảnh" ở tư thế chụp giữ nguyên.

## 6. Kiến trúc

- `kr810_gui/camera_pick/calibration.py`: `solve()` trả thêm `from_camera_mm` (r) và `verify_tcp = C + d + s`. Thêm hàm `camera_centre_shift(cal)` trả về `s`. `offset_mm`, `approach_tcp`, `pick_tcp` không đổi.
- `kr810_gui/tasks/camera_pick.py`: vòng kiểm tra xét ĐẠT/LỖI trên `from_camera_mm`.
- `kr810_gui/tasks/camera_pick_wizard.py`: `measure_scale` nhận danh sách đoạn dịch thay cho hằng `SCALE_MOVES_MM`.
- `kr810_gui/application/camera_pick_wizard.py`: chọn đoạn dịch theo mục 4 trước khi chạy; gợi ý giới hạn theo mục 5.
- `webserver/robot_pick.py`: phần chữ "Kiểm tra X Y" tính theo `C + d + s`, để app camera hiện cùng điểm kiểm tra với app robot. Chỉ là hiển thị.

## 7. Kiểm thử

**Đơn vị:**
- Với cùng pixel, điểm gắp mới bằng điểm gắp cũ (sai khác ≤ 0.01 mm), dùng hiệu chuẩn v3, v4 và bản 15:29.
- `verify_tcp − C − d = s`.
- Phát lại lần chạy 15:32 (pixel 929.84, 326.51 → 634.35, 349.49 → 639.30, 346.43): ra đúng các đích đã đi khi `s = 0`; khi có `s` thì đích dịch đúng bằng `s`.
- Vòng kiểm tra hội tụ về tâm ảnh với camera giả.

**Đo tỉ lệ:**
- Ma trận giả, đoạn ±40 mm có nhiễu 0.3 px: sai tỉ lệ < 0.3%, sai góc < 0.2°.
- Đĩa sát mép ảnh: hướng đó tự rút xuống 30/20/10 mm.
- Tầm với không cho 10 mm: từ chối, robot không di chuyển.
- ABORT giữa chừng: bản nháp giữ pixel chuẩn, chưa có tỉ lệ (như T7.9).

**Gợi ý giới hạn:** ba đoạn mới được kiểm tra; hiệu chuẩn 15:29 không bị thu hẹp quá mức so với giới hạn đang dùng.

**Trên robot (người vận hành, có duyệt), thêm vào `docs/EXPERIMENT_PLAN.md`:**
- T7.10: chạy "Đo tỉ lệ" ở tư thế chụp hiện tại. Kỳ vọng tỉ lệ X khoảng 2.70, Y khoảng 2.72 px/mm, trục lệch < 0.3°.
- T7.11: đĩa lệch xa (≈ 100 mm). Kỳ vọng ảnh kiểm tra 1 còn lệch ≤ 1 mm (ĐẠT ngay); khi dừng, màn hình hiện "Vật so với tâm camera" ≤ 1 mm; gripper đồng tâm.
- T7.12: đĩa gần đúng chỗ. Kỳ vọng robot dịch khoảng 5 mm ở bước kiểm tra, rồi gắp đồng tâm.

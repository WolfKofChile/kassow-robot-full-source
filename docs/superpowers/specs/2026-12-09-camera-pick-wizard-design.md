# Thiết kế: Hiệu chỉnh workspace trong app + hiển thị tâm mới (camera pick, giai đoạn 2a)

> **Sửa đổi 09/12 (đã duyệt):** đích kiểm tra là tâm camera và bước đo tỉ lệ dịch tới ±40 mm. Xem `2026-12-09-camera-centre-target-design.md`; phần đó thay cho mô tả tương ứng ở đây.

Ngày: 2026-12-09 · Trạng thái: **ĐÃ DUYỆT 09/12, đã cài đặt (chưa thử trên robot: T7.8–T7.9)** · Bổ sung cho `2026-12-08-camera-pick-design.md` (đã duyệt).

## 1. Mục đích

Hôm 09/12 workspace đổi hai lần (khung nhìn lệch ~286 px, rồi ~29 px); mỗi lần phải hiệu chuẩn tay qua app camera Tkinter và nhờ tính toán bên ngoài, và tỉ lệ pixel/mm cũ sai tới 4,7 mm. Người vận hành cần **tự hiệu chuẩn lại trong app robot** và **màn hình dễ hiểu hơn** (tâm ⊕ nằm lệch phải gây nhầm).

Quyết định của người vận hành (09/12): đo tỉ lệ bằng robot tự dịch ±10 mm (có xác nhận); cho phép đặt lại tư thế chụp; **bắt buộc** một lần gắp kiểm chứng sau khi lưu; hiển thị mới ở **cả hai app**.

## 2. Phạm vi

**Làm:** mục "Hiệu chỉnh workspace" trong tab "Camera gắp"; app được phép **ghi file hiệu chuẩn** (chỉ khi người vận hành bấm Lưu/Xác nhận, luôn sao lưu); cờ `verified`; gợi ý giới hạn theo tầm với; lớp hiển thị mới ở app robot và app camera Tkinter.

**Không làm:** gắn vào EXPORT/MQTT, điểm thả trạm B, tự đóng gripper.

**Thất bại dù "chạy được":** lưu một hiệu chuẩn mà robot/đĩa đã xê dịch giữa các bước; ghi đè file mà không sao lưu; chạy bình thường bằng hiệu chuẩn chưa kiểm chứng mà người vận hành không thấy cảnh báo.

## 3. Trình hiệu chỉnh (bản nháp → xem lại → lưu)

Mọi dữ liệu thu thập vào **bản nháp** trong RAM; file chỉ được ghi ở bước 6. Thoát giữa chừng = huỷ bản nháp.

| Bước | Ai làm | Nội dung và cổng |
|---|---|---|
| 0. Bắt đầu | Nút "Hiệu chỉnh workspace" | Tính năng bật, worker sẵn sàng, không có lệnh nào đang chạy. Bản nháp bắt đầu từ hiệu chuẩn hiện tại (nếu hợp lệ) |
| 1. *(Tuỳ chọn)* Đặt tư thế chụp | Người vận hành jog tới chỗ camera thấy rõ khu vực gắp, bấm "Đặt tư thế chụp = hiện tại" | Robot đứng yên, KORD trực tiếp, tool thẳng đứng (trục tool lệch phương thẳng đứng ≤ 2°), camera thấy **đúng 1 đĩa nguyên vẹn**. Lưu góc khớp + TCP + RPY. Đánh dấu **bắt buộc đo tỉ lệ** |
| 2. Lưu điểm gắp chuẩn | Người vận hành jog gripper **đồng tâm với đĩa ở độ cao gắp**, bấm "Lưu điểm gắp chuẩn" | Đứng yên, KORD, RPY khớp tư thế chụp (≤ 0,5°). Lưu TCP + góc khớp. Không có quy tắc chống trùng |
| 3. Chụp chuẩn | Nút "Về tư thế chụp và chụp chuẩn" + **hộp xác nhận** | MoveLinear thẳng lên Z tiếp cận (giữ X/Y) → MoveJoint về góc khớp tư thế chụp → đo 15 khung (không cổng so nền) → **pixel chuẩn** = trung vị; **ảnh nền** = khung giữa. Cần ≥ 10/15 khung có đúng 1 đĩa, dao động ≤ 0,5 mm |
| 4. Đo tỉ lệ (bắt buộc nếu bước 1 đã làm, tuỳ chọn nếu không) | Nút "Đo tỉ lệ" + **hộp xác nhận** | Ở Z chụp: dịch +10 X, −10 X, +10 Y, −10 Y (MoveLinear 10 mm/s, về tư thế chụp giữa các lần), đo 15 khung mỗi chỗ → bình phương tối thiểu cho ma trận px/mm; cần sai số khớp ≤ 1 px, tỉ lệ 0,2–0,6 mm/px, hai trục gần vuông góc (±10°) |
| 5. Xem lại | Tự động | Bảng cũ ↔ mới (pixel chuẩn, điểm gắp, tư thế chụp, tỉ lệ, góc trục); ảnh xem trước với lớp hiển thị mới; **giới hạn gợi ý** theo tầm với (mục 5) |
| 6. Lưu | Nút "Lưu hiệu chuẩn" + **hộp xác nhận** | Sao lưu file cũ (`.bak-<thời gian>`), chép ảnh nền, ghi file mới với `verified: false` |
| 7. Kiểm chứng | Người vận hành chạy "Tới vị trí gắp (camera)", nhìn gripper | Sau lần chạy hoàn tất: nút "Gripper đồng tâm — xác nhận" → ghi `verified: true` (có sao lưu). Không đồng tâm → làm lại trình hiệu chỉnh |

Chuyển động ở bước 3–4 đi qua đúng các cổng của chu trình gắp: APP ENABLE, claim "task", ABORT epoch, KORD xác nhận tới đích, kiểm tra điểm kỳ dị trên đoạn thẳng, tốc độ thấp. ABORT/DỪNG TÁC VỤ huỷ bước đang chạy, bản nháp giữ nguyên dữ liệu đã có.

## 4. Cờ kiểm chứng

- File hiệu chuẩn có `verified` (true/false). File cũ không có trường này được coi là `true` (đã kiểm chứng bằng tay 09/12).
- `verified: false`: nút chạy đổi thành **"Tới vị trí gắp (camera) — CHƯA KIỂM CHỨNG"**, hộp xác nhận nhắc rõ đây là lần gắp kiểm chứng; trạng thái tab hiển thị màu cảnh báo. Giai đoạn sau (EXPORT tự động) sẽ **từ chối** hiệu chuẩn chưa kiểm chứng.

## 5. Giới hạn gợi ý theo tầm với

Sau bước 3/4, app dùng mô hình động học (đã kiểm chứng trong vùng gắp ~0,6–0,9 mm) quét từng hướng −X, +X, −Y, +Y theo bước 5 mm tới trần cứng (200/40 mm): vị trí còn hợp lệ khi cả ba đoạn (dịch ngang ở Z chụp, chéo xuống tiếp cận, hạ thẳng) qua được kiểm tra điểm kỳ dị với chỉ số ≤ 27. Kết quả là giới hạn dạng `[min, max]`, kiểm tra thêm 4 góc; người vận hành có thể giảm trước khi lưu.

## 6. Hiển thị mới (cả hai app)

Sửa theo yêu cầu người vận hành 09/12 chiều (bỏ dấu trục gripper và điểm chuẩn; trục dạng đường mảnh; chiếu vật xuống hai trục):

- trục **X robot (đỏ) / Y robot (xanh)**: hai đường mảnh qua tâm camera, cắt hết ảnh (`x_axis` / `y_axis`), vạch mỗi 10 mm (dài hơn mỗi 50 mm), nhãn +X / +Y ở mép ảnh phía dương;
- tâm camera: vòng nhỏ (bán kính 4 px), không nhãn (hai trục cắt nhau ở đó); nhãn trục chỉ "+X" / "+Y" (sửa 09/12 tối);
- vật: vòng nhỏ (5 px), **hai đường nét đứt** chiếu xuống hai trục (`disc_on_x` = tâm + X·x_dir, `disc_on_y` = tâm + Y·y_dir); số **X** ghi ở chân trên trục X, số **Y** ở chân trên trục Y (phía bên kia trục so với vật); không còn đường nối hai tâm;
- khung thông tin: **"Tâm gripper so với tâm camera: X / Y mm"** = −[(N − C) + M·(ref − tâm ảnh)] (ở độ cao vật; v4: +4.6 / +63.6); **"Vật so với tâm camera: X / Y mm"** = M·(tâm ảnh − p), đúng cả ở ảnh kiểm tra; **GẮP: X Y Z**; **"Trục robot lệch trục ảnh: X … ° Y … °"** (`axes_tilt_deg`; v4: 0.6° / 0.5°, lệch ngược chiều nhau = độ méo ~1°, phần xoay trung bình chỉ ~0.06°); **"CHƯA KIỂM CHỨNG"** khi `verified: false`.

Hai cách vẽ (Qt trong app robot, OpenCV trong app camera) dùng **cùng một hàm tính** `overlay_points` (thuần NumPy).

Độ mượt (chỉ hiển thị): app camera vẽ chữ bằng mẫu đã dựng sẵn và chỉ pha màu vùng nhãn (lớp vẽ ~1.9 ms/khung thay vì ~7.2 ms), vị trí vật trên hình là trung vị 3 lần nhận dạng gần nhất khi vật đứng yên (dịch > 3 px thì làm mới), và ẩn dấu chữ thập to của mô hình khi bật trục robot; app robot xem trước 15 khung/giây, kiểm tra ảnh mới mỗi 30 ms, ghi xoay vòng 3 file.

Nhận dạng trực tiếp trong app robot (sửa 09/12 tối, **chỉ hiển thị**, không bao giờ thành đích robot): khi bật xem trước, worker chạy mô hình trên khung mới nhất (tối đa ~10 lần/giây, dùng chung một mô hình với bước đo; bước đo giữ khoá mô hình suốt lúc đo nên nhận dạng xem trước tạm dừng, không làm chậm hay lẫn vào số đo) và gửi kèm `pick` (đĩa nguyên đầu tiên) với mỗi khung xem trước. Panel làm mượt giống app camera (trung vị 3, làm mới khi dịch > 3 px, bỏ nhận dạng cũ hơn 1 s). Số mm (X/Y trên trục, GẮP) chỉ hiện khi robot đang ở **độ cao và hướng chụp** (dung sai như cổng tư thế chụp 0.5 mm / 0.5°); điểm GẮP tính theo XY robot hiện tại (đúng ở tư thế chụp và ở tư thế kiểm tra). Ngoài độ cao/hướng đó chỉ vẽ vòng tâm vật kèm dòng "robot không ở độ cao/hướng chụp: số mm không đúng, không hiện".

## 7. Kiến trúc

- `kr810_gui/camera_pick/`: thêm `storage.py` (ghi file có sao lưu, chép ảnh nền — dùng chung với `scripts/import_camera_pick_calibration.py`), `scale_fit.py` (khớp ma trận), `overlay.py` (toạ độ các điểm hiển thị). Vẫn chỉ NumPy + thư viện chuẩn.
- `application/core.py`: các lệnh trình hiệu chỉnh (bước 1–7), giới hạn gợi ý (dùng `check_linear_step`).
- `ui/camera_pick_panel.py`: mục hiệu chỉnh (các nút theo bước, bảng xem lại), lớp hiển thị mới.
- `webserver/robot_pick.py` + `metal_disc_tkinter.py`: vẽ theo cùng bố cục (app camera đọc cùng file hiệu chuẩn qua bản sao `robot_pick_calibration.json` → đổi sang đọc thẳng `~/.config/kr810_control/camera_pick.json`).

## 8. Kiểm thử

Đơn vị (khớp tỉ lệ từ số đo giả có nhiễu; ghi file có sao lưu; cờ verified; toạ độ hiển thị trùng với số đo 09/12: trục gripper (633, 564) ở v3); task/lệnh trình hiệu chỉnh trên backend offline với camera giả (đủ bước, ABORT giữa bước 4, đĩa bị che ở bước 3, RPY sai ở bước 2); giao diện offscreen. Thử trên robot: thêm T7.8 (chạy trình hiệu chỉnh đầy đủ ở workspace hiện tại, so với v4).

# Thiết kế: Quy trình tự ghép, Xuất hàng và Nhập hàng có camera

Ngày: 2026-12-11 · Trạng thái: **ĐÃ DUYỆT 11/12** (người vận hành: "duyệt cả 2, bắt đầu làm đợt 1 đi") · Người vận hành đã xem và đồng ý demo `demo_10`…`demo_13`. Thay cho quy trình cố định A, A', B, B'. Liên quan: `2026-12-11-manual-go-to-design.md` (Đi tới, đã duyệt), `2026-12-08-camera-pick-design.md`, `2026-12-09-camera-pick-wizard-design.md`.

Các mục đánh dấu **[đề xuất]** là quyết định của người viết, người vận hành chưa nói tới.

**Đã code 11/12** (đợt 2 và 3, thử offline); chờ người vận hành thử trên robot theo T8 trong `docs/EXPERIMENT_PLAN.md`. Người vận hành yêu cầu làm hết các đợt rồi test một lần.

## 1. Mục đích

- Người vận hành tự ghép quy trình từ các bước, lưu thành list, tạo mới hoặc mở lại list cũ.
- **Xuất hàng:** gọi mã, hàng theo băng tải tới cảm biến, băng tải dừng, robot dùng camera gắp hàng khỏi khuôn, đặt vào khay, về HOME, băng tải chạy tiếp.
- **Nhập hàng:** gọi mã, khuôn rỗng tới cảm biến, băng tải dừng, robot lấy hàng từ khay, thả vào khuôn nhờ camera, về HOME, băng tải chạy tiếp.

**Người vận hành đã chốt:** gripper mở ở đầu mọi quy trình; chờ cảm biến 3 phút; mã hàng chỉnh được trong app; khay chứa hàng giống nhau, dạy tay từng ô, không theo mã; mọi loại hàng cao bằng nhau; khuôn có góc trượt; Nhập hàng chụp khuôn trước rồi mới lấy hàng.

**Thất bại dù "chạy được":**
- Băng tải nhận lệnh chạy khi quy trình lỗi, bị dừng hoặc tay robot chưa về HOME.
- Robot tự chạy theo tín hiệu cũ, hoặc khi chưa có ai bấm nút.
- Gripper mở làm rơi vật đang cầm từ lần chạy trước.
- Robot di chuyển ngang khi vật còn trong khuôn hoặc trong khay.
- Robot thả vật vào khuôn đã có hàng, hoặc đặt vào ô khay đã có hàng.

**Không làm:**
- Rẽ nhánh, vòng lặp, chạy nhiều mã liên tiếp.
- Phát hiện kẹp hụt, đo lực, tránh vật cản.
- Theo dõi ô khay nào chứa mã nào.
- Đổi HOME, giới hạn chuyển động, cổng KORD, cổng tư thế bắt đầu 3°.

## 2. Các cách đã cân nhắc

| Cách | Được | Mất |
|---|---|---|
| **A. List các bước có sẵn (chọn)** | Tự ghép được; app kiểm tra được list có an toàn không trước khi chạy | Chỉ dùng được các loại bước app hỗ trợ |
| B. Hai quy trình Xuất/Nhập viết cứng | Nhanh nhất | Không tự ghép được, trái yêu cầu |
| C. Sơ đồ khối có rẽ nhánh | Linh hoạt nhất | Khó dùng, khó chứng minh an toàn |

## 3. List quy trình

- Mỗi list gồm: tên, loại (**Xuất / Nhập / Thường**), các bước và các điểm riêng của list.
- **Khay dùng chung** cho mọi list, vì Xuất và Nhập phải thấy cùng một khay. **[đề xuất]**
- Nút: Mới, Mở, Nhân bản, Lưu, Xóa (hỏi lại, file được dời vào thư mục `deleted/`).
- Chỉ chạy được list **đã lưu và hợp lệ**. Lần chạy dùng bản chụp lúc bấm nút; khi đang chờ hoặc đang chạy thì không sửa được.
- Có sẵn hai list "Xuất hàng" và "Nhập hàng".

### 3.1 Các loại bước

| Bước | Robot làm gì | Kết thúc ở |
|---|---|---|
| Mở / Đóng gripper | Xung DO như hiện tại | tại chỗ |
| Chờ … giây | 0.1–60 s | tại chỗ |
| Về HOME | MoveJoint | HOME |
| Tới điểm (khớp) | MoveJoint | điểm |
| Đi thẳng tới điểm | MoveLinear | điểm |
| Nâng lên | MoveLinear +Z, 10–300 mm, mặc định 100 | phía trên |
| Camera gắp vật | CAM_1–CAM_6 như hiện có, đóng gripper, nâng thẳng tới độ cao tiếp cận, MoveLinear về tư thế chụp | tư thế chụp |
| Camera tìm khuôn | CAM_1–CAM_4 với hiệu chuẩn khuôn, nhớ vị trí khuôn | trên khuôn, độ cao chụp |
| Lấy từ khay | MoveJoint trên ô, hạ thẳng, đóng gripper, nâng thẳng | trên ô |
| Đặt vào khay | MoveJoint trên ô, hạ thẳng, mở gripper, nâng thẳng | trên ô |
| Thả vào khuôn | mục 6 | tư thế chụp |

**Bước cố định** (không xóa, không dời): "Mở gripper" đầu mọi list. List Xuất/Nhập có thêm "Gửi mã, chờ cảm biến" ở vị trí 2 và "Cho băng tải chạy" ở cuối.

Hai list mặc định:
- **Xuất:** Mở gripper · Gửi mã, chờ cảm biến · Camera gắp vật · Đặt vào khay · Về HOME · Cho băng tải chạy.
- **Nhập:** Mở gripper · Gửi mã, chờ cảm biến · Camera tìm khuôn · Lấy từ khay · Thả vào khuôn · Về HOME · Cho băng tải chạy.

### 3.2 Kiểm tra list

App chỉ rõ bước sai và không cho chạy khi:

1. Sau "Đi thẳng tới điểm", hoặc sau một bước gripper đơn lẻ không ở HOME, mà bước chuyển động kế tiếp bắt đầu bằng MoveJoint. Phải có "Nâng lên" ở giữa, hoặc "Đi thẳng" tới điểm nằm ngay phía trên (theo `validate_vertical_pair`).
2. Đang cầm vật mà gặp "Camera gắp vật", "Camera tìm khuôn" hoặc "Lấy từ khay".
3. Không cầm vật mà gặp "Đặt vào khay" hoặc "Thả vào khuôn".
4. "Thả vào khuôn" mà trước đó không có "Camera tìm khuôn".
5. Kết thúc list mà còn cầm vật.
6. Bước chuyển động cuối của list không phải "Về HOME".
7. Bước dùng điểm chưa dạy hoặc khay chưa dạy ô nào.

"Cầm vật" ở đây suy từ thứ tự bước, không phải cảm biến.

## 4. Điểm và khay

- **Điểm:** đưa robot tới nơi, bấm "Lưu vị trí hiện tại". Lưu góc khớp và TCP khi robot đứng yên và dữ liệu còn mới. Dạy lại, chạy thử (có xác nhận), đổi tên, xóa (từ chối nếu có bước đang dùng).
- **Ô khay K1, K2, …:** hạ tới đúng độ cao kẹp rồi bấm "Lưu ô". App hỏi xác nhận, **nâng thẳng 100 mm** và lưu luôn tư thế phía trên. Nhờ vậy đường vào và ra luôn thẳng đứng và đã đi thử thật. **[đề xuất]**
- Dạy ô khay bằng **vật vừa kẹp từ khuôn**, hạ tới khi vật vừa chạm khay. Như vậy lúc nhập, robot kẹp đúng chỗ cũ trên vật.
- Trạng thái ô: **trống / có hàng / không rõ**. App chỉ nhớ, không nhìn thấy; người vận hành bấm vào ô để sửa.
  - Xuất chọn ô trống đầu tiên, Nhập chọn ô có hàng đầu tiên. Ô được chọn lúc bấm nút và ghi trong hộp xác nhận.
  - Mở gripper xong trên ô thì ô thành "có hàng"; đóng gripper xong thì thành "trống". Lỗi giữa chừng thì thành "không rõ". Ô "không rõ" không được dùng tới khi người vận hành sửa.
  - Không còn ô phù hợp thì từ chối chạy, trước khi gửi mã.

## 5. Chạy Xuất / Nhập

1. Chọn Xuất hoặc Nhập, mã, list, tốc độ. Bấm nút lớn.
2. Hộp xác nhận, mặc định "Không": mã, ô khay, tốc độ, "Gripper phải TRỐNG: app sẽ mở gripper ngay", "robot TỰ CHẠY khi cảm biến báo", "app không biết vật cản, giữ E-STOP trong tầm tay".
3. Kiểm tra, sai một điều thì từ chối và **chưa gửi gì**: ĐIỀU KHIỂN bật; không có tác vụ khác; không cần RESET; robot ở HOME (≤ 3°); list hợp lệ; có ô khay phù hợp; MQTT nối; camera sẵn sàng; hiệu chuẩn cần dùng **đã kiểm chứng**; không có ghi nhận "có thể đang cầm vật"; preflight như hiện tại.
4. Mở gripper. Lệnh không được xác nhận thì dừng ở đây.
5. Vào trạng thái chờ, **ngay sau đó** gửi mã. Gửi lỗi thì báo lỗi và thôi chờ.
6. Chờ `CONVOFF` mới, không retained, tối đa 180 s. Hết giờ thì lỗi.
7. Có `CONVOFF` thì kiểm tra lại ĐIỀU KHIỂN, DỪNG TÁC VỤ, HOME, preflight rồi chạy các bước.
8. Về tới HOME và mọi bước xong thì gửi `CONVON`. Lỗi hoặc bị dừng thì **không bao giờ** gửi.

**Băng tải chạy lại giữa chừng [đề xuất]:** khi robot đang làm mà app nhận `CONVON` (không retained) từ nơi khác, app dừng quy trình trước bước kế tiếp và báo lỗi.

**Chạy ngay [đề xuất]:** nút phụ, dùng khi hàng đã nằm sẵn ở cảm biến hoặc để chạy thử. Hỏi xác nhận, bỏ qua mã và cảm biến, không gửi bất kỳ lệnh MQTT nào, kể cả `CONVON`. List Thường luôn chạy kiểu này. Cần vì chạy lại bằng nút thường sẽ gọi thêm một món hàng.

**Tốc độ:** Chậm / Vừa / Nhanh, mặc định Chậm; mở chi tiết để chỉnh từng số.

| | Chậm | Vừa | Nhanh |
|---|---|---|---|
| MoveJoint | 10 °/s | 20 | 30 |
| MoveLinear | 20 mm/s | 40 | 80 |
| Hạ xuống | 10 mm/s | 20 | 40 |

Mọi MoveLinear được kiểm tra điểm kỳ dị trước khi gửi, gần kỳ dị thì tối đa 10 mm/s như hiện tại.

### 5.1 Mã hàng

- Bảng trong app: mã, nội dung gửi khi Xuất, nội dung gửi khi Nhập, và topic. Thêm, sửa, xóa được.
- **App gửi mã:** app gửi ở bước 5. **Kho tự gửi mã:** app chỉ chờ, và **phải bấm nút trước khi kho gửi mã**.
- Từ chối: mã trùng hoặc rỗng; topic sai quy tắc hiện có; cặp topic + nội dung trùng tín hiệu dừng hoặc chạy băng tải.
- Không gửi retained. Thời gian chờ chỉnh được 30–600 s.

### 5.2 Nhớ "có thể đang cầm vật"

- Ghi nhận trước khi gửi lệnh đóng gripper, xóa sau khi lệnh mở được xác nhận. Lưu ra file nên còn sau khi tắt app.
- Còn ghi nhận thì không chạy quy trình nào. Xóa bằng nút "Gripper đã trống" (hỏi lại) hoặc lệnh Mở gripper ở tab Thủ công.

### 5.3 Khi lỗi

Robot đứng tại chỗ, không tự nâng, không tự về HOME, không tự mở gripper. Màn hình nhắc: lấy vật ra nếu đang cầm, **nâng tay lên trước khi Về HOME**, kiểm tra ô khay, RESET. DỪNG TÁC VỤ không dừng được chuyển động đang chạy.

## 6. Nhập hàng: tìm khuôn và thả

### 6.1 Tìm khuôn

- Model đã có lớp `khuon nhua`; 2 ảnh mẫu khuôn rỗng nhận đúng, độ tin 0.97–0.98. **Chưa thử ở tư thế chụp thật.**
- Dùng chung các cổng của đo vật: ≥ 10/15 khung, mỗi khung đúng một khuôn, độ tin ≥ 0.5, dao động ≤ 0.5 mm, nền khớp, trong giới hạn X/Y, chụp kiểm tra ≤ 1 mm.
- Thêm: khuôn **phải rỗng**, không bị cắt ở mép ảnh, và tâm phải lấy từ miệng khuôn. Không bao giờ dùng tâm khay gỗ thay thế.

### 6.2 Hiệu chuẩn khuôn

Miệng khuôn thấp hơn mặt vật nên không dùng được hiệu chuẩn của vật. Tab Camera gắp thêm nút chuyển **Vật / Khuôn**; khuôn có file riêng `camera_pick_mold.json`, cùng tư thế chụp. Trình hiệu chỉnh:

1. Kẹp vật **đang nằm sát đáy khuôn**, bấm "Lưu điểm khuôn". Vật tự nằm đúng tâm nhờ khuôn.
2. Mở gripper, bấm cho robot nâng và về tư thế chụp.
3. Người vận hành lấy vật ra, **không xê dịch khuôn**, bấm "Chụp khuôn rỗng".
4. Đo tỉ lệ, lưu, như hiện có.
5. "Thử khuôn": robot không cầm vật, tới tâm khuôn và dừng. Người vận hành xác nhận đồng tâm thì mới thành "đã kiểm chứng".

### 6.3 Thả

1. MoveJoint về tư thế chụp, kiểm tra đúng vị trí (≤ 0.5 mm, ≤ 0.5°).
2. MoveLinear tới điểm tiếp cận trên khuôn, rồi hạ thẳng tới **Z thả + 20 mm**.
3. Hạ tiếp tới **Z thả**, 5 mm/s.
4. Mở gripper, nâng thẳng về điểm tiếp cận, MoveLinear về tư thế chụp.

**Z thả = Z lúc kẹp vật trong khuôn + khoảng cách đáy.** Khoảng cách mặc định 3 mm, chỉnh 0–10 mm. Với Z kẹp hiện tại 95 thì Z thả là 98.

**Thử độ cao:** cầm vật trên khuôn, hạ hoặc nâng từng 1 mm, bấm "Lưu độ cao này". Số ngoài 0–10 mm bị từ chối.

**Giới hạn cần biết:** app không cảm nhận được vật kẹt ở miệng khuôn. Cách tính chỉ đúng khi vật cao bằng nhau, khuôn luôn cùng độ cao và vật không trượt trong gripper.

**Đã đo 11/12:** ở Z 195 vật đã ra hẳn khỏi khuôn (người vận hành xác nhận).

## 7. Bỏ A, A', B, B'

- Bỏ thẻ điểm dạy, hộp thoại dạy điểm và nút A→B / B→A khỏi giao diện.
- `phase1_points.json` không bị đọc, sửa hay xóa.
- Lệnh MQTT từ xa `pick_place`, `pick_place_reverse` bị từ chối.
- Code chạy A/B cũ giữ lại, không có đường gọi từ giao diện, tới khi quy trình mới chạy ổn trên robot. **[đề xuất]**
- Cập nhật `AGENTS.md` (mục chuyển động, MQTT), `APP_OVERVIEW.md`, `MQTT_PROTOCOL.md`, `CONFIGURATION.md`.

## 8. Dữ liệu

Trong `~/.config/kr810_control/`, ghi file tạm rồi đổi tên. File hỏng thì báo lý do và không cho chạy; không tự sửa số.

| File | Nội dung |
|---|---|
| `processes/<tên>.json` | list: loại, bước, điểm |
| `tray.json` | tư thế các ô khay |
| `cell_state.json` | trạng thái ô khay, "có thể đang cầm vật" |
| `process_codes.json` | mã hàng, topic, kiểu gửi, thời gian chờ |
| `camera_pick_mold.json` | hiệu chuẩn khuôn, khoảng cách đáy |

Không ghi được `cell_state.json` thì từ chối chạy, vì mất ghi nhận cầm vật là nguy hiểm.

Telemetry mỗi lần chạy thêm: loại, tên list, mã, ô khay, vị trí khuôn, Z thả.

## 9. Kiến trúc

- `kr810_gui/processes/` (mới, thuần tính toán và file): `model.py` (bước, điểm, kiểm tra list), `store.py`, `tray.py`, `codes.py`, `cell_state.py`.
- `tasks/process.py` (mới): `ProcessTask` chạy các bước, chỉ dùng API chuyển động, gripper, camera.
- `tasks/camera_pick.py`: tách phần "định vị" (CAM_1–4) và "hạ xuống" (CAM_5–6) để dùng lại. "Tới vị trí gắp (camera)" giữ nguyên hành vi.
- `camera_pick/measurement.py` và vision worker: thêm đo khuôn từ `places`.
- `application/process_control.py` (mới): nhận lệnh, kiểm tra, mở gripper, gửi mã. Không viết thêm vào `core.py` ngoài phần nối.
- `application/mqtt_workflow.py`: bỏ gắn cứng A→B / B→A; giữ nguyên máy trạng thái và quy tắc retained.
- Giao diện: `ui/run_panel.py`, `ui/process_editor.py`, `ui/codes_panel.py`; tab mới "Quy trình".

## 10. Thứ tự làm

| Đợt | Nội dung | Dùng được gì |
|---|---|---|
| 1 | Giao diện rút gọn, thanh tốc độ, "Đi tới" (theo đặc tả riêng) | Thủ công |
| 2 | List, điểm, khay, mã MQTT, **Xuất hàng** | Xuất hàng thật |
| 3 | Hiệu chuẩn khuôn, thả, **Nhập hàng** | Nhập hàng thật |

Mỗi đợt thử offline xong rồi người vận hành thử trên robot trước khi sang đợt sau.

## 11. Kiểm thử

**Đơn vị:** từng quy tắc ở mục 3.2; lưu/mở/nhân bản/file hỏng; chọn ô khay và ba trạng thái; từ chối mã trùng tín hiệu băng tải; Z thả và biên 0/10 mm; đo khuôn từ chối khuôn có hàng, hai khuôn, khuôn bị cắt, chỉ thấy khay gỗ.

**Backend offline:** Xuất và Nhập chạy đúng thứ tự lệnh; từng điều kiện ở bước 3 mục 5 sai thì không có lệnh robot, gripper hay MQTT nào; vào chờ trước khi gửi mã; `CONVON` chỉ sau HOME; lỗi hoặc dừng ở **từng bước** đều không có `CONVON`; `CONVOFF` retained hoặc tới trước không làm robot chạy; `CONVON` lạ giữa chừng thì dừng; "đang cầm vật" còn sau khi khởi động lại.

**Giao diện (offscreen):** hộp xác nhận mặc định "Không", đúng mã và ô; list sai hoặc chưa lưu thì khóa nút; khóa sửa khi đang chạy.

**Trên robot** (người vận hành làm, tốc độ Chậm, Master Speed thấp), thêm vào `docs/EXPERIMENT_PLAN.md`:
- **T8.1:** dạy 2 ô khay, chạy thử từng ô không cầm vật.
- **T8.2:** Xuất bằng "Chạy ngay", hàng đặt sẵn ở cảm biến.
- **T8.3:** Xuất đầy đủ với mã, cảm biến, băng tải.
- **T8.4:** bấm DỪNG TÁC VỤ giữa chừng. Băng tải không chạy, lần sau bị chặn tới khi xác nhận gripper trống.
- **T8.5:** hiệu chuẩn khuôn và "Thử khuôn" ở 3 vị trí.
- **T8.6:** thử độ cao thả từng 1 mm.
- **T8.7:** Nhập bằng "Chạy ngay", khuôn rỗng ở 3 vị trí.
- **T8.8:** Nhập đầy đủ; rồi thử với khuôn đã có hàng, robot phải từ chối.

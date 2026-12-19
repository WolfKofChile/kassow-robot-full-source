# Kiểm tra hiệu chuẩn, hiệu chuẩn một lượt, hai kiểu kẹp — đặc tả

Ngày: 2026-12-16. Trạng thái: **đã duyệt, đã code (2026-12-16), kiểm chứng offline xong; chờ thử trên robot (T9.1–T9.9 trong
`docs/EXPERIMENT_PLAN.md`)**. Kế hoạch: `docs/superpowers/plans/2026-12-16-calibration-check-and-grips.md`.
Lựa chọn khi code: Thử Nhập dùng tốc độ của tab Camera gắp; Z chạm/Z thả lưu tuyệt đối kèm Z kẹp khuôn lúc dạy
(hiệu chuẩn khuôn đổi Z kẹp > 0.5 mm → phải dạy lại); "Thả vào khuôn" chỉ chạy sau "Lấy từ khay" trong cùng lượt;
ảnh "bây giờ" của thẻ so sánh = ảnh của lần Tại chỗ gần nhất.
Ảnh demo đã xem: `1_live_mold.png`, `1b_live_both.png`, `2_check.png`, `3_calib_tray.png` (ảnh dựng, không nối robot).
Liên quan: `2026-12-09-camera-pick-wizard-design.md`, `2026-12-09-camera-centre-target-design.md`,
`2026-12-11-process-lists-design.md`.

## 1. Vì sao

- Người vận hành cần **trình bày** (luận văn, bảo vệ) cách app hiệu chuẩn camera và chứng minh: khi camera bị
  xê dịch, app phát hiện được lệch bao nhiêu; hiệu chuẩn lại thì về đạt. Trình bày **trực tiếp trong app**,
  không xuất file làm báo cáo.
- Hiệu chuẩn hiện quá lâu: ngày 14/12 hiệu chuẩn lại 8 lần. Vật và khuôn có hai trình hiệu chỉnh riêng,
  bước "lưu điểm gắp" phải chỉnh đồng tâm bằng jog, và cùng một tư thế (kẹp vật nằm trong khuôn) bị dạy hai lần.
- Người vận hành quyết định: kẹp vật **trong khuôn** (Xuất) và kẹp vật **trên khay** (Nhập) là hai kiểu kẹp
  khác nhau, hiệu chuẩn riêng. Hiện ô khay chỉ có một Z và độ cao thả khi Nhập suy ra từ kiểu kẹp Xuất,
  nên sai khi hai kiểu kẹp khác nhau (có thể ép vật xuống khay).
- Dữ liệu thật: giữa các lần hiệu chuẩn ngày 14/12, tư thế chụp giống hệt nhưng dải nền lệch 2–17 px
  (≈1–6 mm), tỉ lệ px/mm gần như không đổi (±0.2 %). Chưa biết do gá camera hay do điểm dừng của robot.

## 2. Mục tiêu / không làm / phản mục tiêu

Mục tiêu:
1. Khung camera trực tiếp vẽ **tâm khuôn + tọa độ** mỗi khi model thấy khuôn (song song với đĩa).
2. Thẻ **Kiểm tra hiệu chuẩn**: tại chỗ (không chuyển động), tỉ lệ (có chuyển động), lặp lại tư thế chụp (có chuyển động).
3. Thẻ **So sánh khi camera lệch**: chồng ảnh nền, lịch sử hiệu chuẩn, hộp "Phương pháp" với số của hiệu chuẩn đang dùng.
4. **Hiệu chuẩn vật + khuôn một lượt**, có nút đóng gripper để tự định tâm.
5. **Hai kiểu kẹp** (cách B): ô khay có Z đặt / Z lấy, chênh lệch dạy một lần; độ cao thả khi Nhập dạy trực tiếp.

Không làm: xuất báo cáo/hình ra file cho luận văn (chỉ ghi nhật ký JSONL, xem §5.4); tự sửa hiệu chuẩn từ kết quả
kiểm tra; đo lực/cảm biến chạm; đổi gate an toàn hiện có.

Phản mục tiêu (coi là thất bại dù chạy được):
- Một bài kiểm tra làm thay đổi file hiệu chuẩn, ô khay hay trạng thái tế bào.
- Robot cử động mà người vận hành chưa bấm và xác nhận; gripper đóng/mở khi người vận hành không bấm
  (trừ bên trong một lần chạy quy trình đã xác nhận, như hiện nay).
- Xuất hàng thay đổi hành vi so với hiện nay.
- Số trên màn hình trông chính xác nhưng tính sai điều kiện (mm hiện ra khi robot không ở độ cao/hướng chụp).

## 3. Ràng buộc

Giữ nguyên mọi quy tắc trong `AGENTS.md`: ĐIỀU KHIỂN, xác nhận mặc định Không, gate tư thế xuất phát, KORD,
DỪNG TÁC VỤ, "có thể đang cầm vật" chặn mọi lần chạy, không MQTT trong chạy thử, không đọc/ghi
`phase1_points.json`. Tọa độ camera là đích robot mới chỉ trong §5.2 (đã có từ trước) và §5.3 (dùng lại);
không thêm loại đích mới nào. Ảnh/phép tương quan chạy trong bộ phận camera (venv vision); app (python ROS)
không import cv2 trên đường lệnh.

## 4. Các cách đã cân nhắc

| Vấn đề | Các cách | Chọn |
|---|---|---|
| Trình bày so sánh | (a) xem trực tiếp trong app; (b) xuất hình/bảng ra file | **(a)** — người vận hành chọn |
| Z lấy ở ô khay | (A) dạy Z lấy từng ô (8 lần dạy cho 4 ô); (B) dạy một lần chênh lệch "Z lấy − Z đặt" ở K1, áp cho mọi ô | **(B)** — người vận hành chọn; khay phẳng, vật giống nhau |
| Độ cao thả khi Nhập | (i) tự tính = Z kẹp trong khuôn + chênh lệch + khe hở; (ii) dạy trực tiếp bằng kiểu kẹp khay | **(ii)**, app hiện số (i) làm dự đoán và cảnh báo khi lệch > 2 mm |
| Hiệu chuẩn vật/khuôn | giữ hai trình riêng; gộp một lượt | **gộp một lượt làm mặc định**, giữ hai trình riêng để làm lại một phần |

## 5. Thiết kế

### 5.1 Khung trực tiếp: tâm khuôn

- Bộ phận camera, lúc xem trực tiếp có nhận dạng, gửi thêm `"place"`: khuôn **nằm trọn** mới nhất
  (x, y, cup_radius_px, conf, occupied), như `"pick"` của đĩa. Chỉ để hiển thị, không bao giờ là đích robot.
- Vẽ màu lam: vòng miệng khuôn, dấu tâm, nhãn `KHUÔN (x, y) px`, hai đường gạch xuống trục X/Y.
  Dòng trên cùng: `Khuôn so với tâm camera: X … Y … mm · pixel (…, …)`.
- **mm chỉ hiện khi** có hiệu chuẩn khuôn **và** robot ở độ cao + hướng chụp (cùng điều kiện đang dùng cho đĩa);
  ngược lại chỉ hiện pixel và một dòng lý do. Làm mượt giống đĩa (trung vị vài lần, xóa khi nhảy xa).
- Khi vật nằm trong khuôn (thấy cả hai): thêm dòng `Vật lệch tâm khuôn: … mm`.
- Vẽ cả đĩa lẫn khuôn ở cả hai lựa chọn Vật/Khuôn.

### 5.2 Hiệu chuẩn vật + khuôn (một lượt)

Thẻ mới đầu tab Camera gắp. Kiểu kẹp **Xuất**. Các bước (mỗi nút có chuyển động hỏi xác nhận, mặc định Không):

1. Người vận hành thả vật vào khuôn, đưa gripper đang mở xuống quanh vật (jog / "Đi tới").
   - **[Đóng gripper để tự định tâm]**: cùng lệnh với Thủ công → Đóng gripper (đặt ghi chú "có thể đang cầm vật").
   - **[Lưu điểm gắp]**: như bước "Lưu điểm gắp" hiện có (robot đứng yên, hướng tool như tư thế chụp,
     thấp hơn tư thế chụp > 20 mm). Dùng làm điểm gắp của **cả** vật và khuôn. Khuôn: tiếp cận = Z + 100 (ITEM_CLEAR_MM)
     phải thấp hơn tư thế chụp.
2. **[Mở gripper]** (lệnh thường) rồi **[Về tư thế chụp + chụp chuẩn]**: từ chối khi còn ghi chú cầm vật.
   Nâng thẳng tới Z tiếp cận → MoveJoint tư thế chụp → 15 ảnh. Cần mỗi ảnh có đúng một đĩa nằm trọn **và** đúng
   một khuôn nằm trọn (khuôn có hàng được chấp nhận ở bước này). Lưu: pixel chuẩn đĩa, ảnh nền đĩa.
3. **[Đo tỉ lệ]**: một lượt dịch như hiện nay (±40 mm, theo kế hoạch hiện có); mỗi ảnh đo cả đĩa và khuôn (có hàng)
   → hai ma trận px/mm, sai số khớp của mỗi cái ≤ 1.5 px.
4. Người vận hành lấy vật ra, **không xê dịch khuôn** → **[Chụp khuôn rỗng]** (không chuyển động; robot phải ở tư thế chụp):
   pixel chuẩn khuôn, ảnh nền khuôn.
5. **[Lưu hiệu chuẩn]**: ghi `camera_pick.json` và `camera_pick_mold.json` (sao lưu `.bak-<time>` cả hai, cả ảnh nền),
   cả hai "CHƯA KIỂM CHỨNG". Sau đó chạy thử + xác nhận như hiện nay.

Thẻ hiện: tâm vật, tâm khuôn (cùng ảnh), tỉ lệ vật/khuôn. DỪNG TÁC VỤ giữa chừng: bản nháp giữ những gì đã xong,
file không đổi. Hai trình hiệu chỉnh riêng hiện có vẫn giữ (thu gọn dưới "Hiệu chỉnh riêng").

### 5.3 Hai kiểu kẹp (cách B)

Dữ liệu mới `import_grip.json` trong thư mục quy trình (`KR810_PROCESS_DIR`):

```json
{"take_offset_mm": -4.5, "taught_slot": "K1", "taught_at": "…",
 "touch_z_mm": 96.2, "release_z_mm": 99.2, "drop_taught_with_offset_mm": -4.5}
```

- **Z đặt** = Z ô khay hiện có (dạy bằng vật kẹp kiểu Xuất, hạ tới khi chạm khay). File `tray.json` không đổi.
- **Z lấy** = Z đặt + `take_offset_mm`, cùng X/Y/hướng. Dùng chung mọi ô.
- **[Dạy kiểu kẹp khay ở <ô>]** (mặc định K1, không chuyển động): người vận hành đặt vật lên ô, đưa gripper xuống
  kẹp đúng như khi Nhập và **bấm Đóng gripper trước** (app đòi ghi chú cầm vật đang bật). Điều kiện: robot đứng yên,
  X/Y cách vị trí ô ≤ 2 mm, hướng ≤ 2°, |chênh lệch| ≤ 20 mm. Hộp xác nhận ghi chênh lệch.
  Đổi chênh lệch → độ cao thả khi Nhập mất hiệu lực (phải dạy lại).
- Ô khay có hai nút chạy thử: **Thử đặt** (tới Z đặt, như "Chạy thử" hiện nay) và **Thử lấy** (tới Z lấy). Không đụng gripper.

**Độ cao thả khi Nhập** (thẻ thay cho "Độ cao thả vào khuôn"; khe hở cũ `drop_clearance_mm` không còn dùng):

- Dự đoán Z chạm đáy = Z kẹp trong khuôn (hiệu chuẩn khuôn) + chênh lệch.
- **[Thử Nhập tới trên khuôn]**: một chuỗi cố định (không phụ thuộc list nào, cùng gate như "Chạy ngay"). Mở gripper → camera tìm khuôn rỗng → lấy vật ở ô có hàng
  (tới Z lấy, đóng gripper, ô thành "trống") → tới trên khuôn → hạ tới **dự đoán + 10 mm** rồi **DỪNG, vẫn cầm vật**
  (ghi chú cầm vật bật). Không gửi MQTT, không cần mã. Cần: chênh lệch đã dạy, một ô có hàng, hiệu chuẩn khuôn đã kiểm chứng.
- **[Hạ 1 mm] / [Nâng 1 mm]**: như nút hiện có; giới hạn dưới = dự đoán − 5 mm (không dưới 90), trên = Z tiếp cận.
- **[Lưu Z chạm đáy]**: Z hiện tại, phải trong dự đoán ± 5 mm. **[Lưu Z thả]**: Z hiện tại, chạm đáy ≤ Z thả ≤ chạm đáy + 10.
  Lệch dự đoán > 2 mm → cảnh báo vàng (vẫn lưu được).
- Sau đó người vận hành tự mở gripper (vật rơi vào khuôn), nâng, Về HOME như hiện nay.

**Khi chạy Nhập:** lấy ở Z lấy; thả ở Z thả đã dạy (đoạn cuối hạ chậm như hiện nay, `DROP_SLOW_MM` / `DROP_SLOW_SPEED_MM_S`); mọi độ cao an toàn
khi đang cầm vật kiểu khay cộng thêm max(0, chênh lệch). Nhập bị chặn với lý do rõ ràng khi: chưa dạy kiểu kẹp khay;
chưa dạy Z thả; Z thả được dạy với chênh lệch khác chênh lệch hiện tại. **Xuất không đổi.**

### 5.4 Kiểm tra hiệu chuẩn

Thẻ mới, chọn Vật/Khuôn. Không bài nào ghi vào file hiệu chuẩn. Mỗi lần kiểm tra ghi một dòng JSON vào
`~/.local/share/kr810_control/calibration_checks/<ngày>.jsonl` (biến `KR810_CALIBRATION_CHECK_DIR`), cùng ảnh đã dùng,
để xem lại; chỉ quan sát, không ảnh hưởng điều khiển. Thẻ hiện kết quả lần gần nhất của mỗi bài.

1. **Tại chỗ** (không chuyển động): robot phải ở tư thế chụp (≤ 0.5 mm / 0.5°) và đứng yên. 15 ảnh. Hiện:
   - nền so với ảnh hiệu chuẩn: dịch (px, ≈mm), độ khớp — ĐẠT khi ≤ 3 px và ≥ 0.7 (cùng ngưỡng lúc chạy);
   - robot so với tư thế chụp lúc hiệu chuẩn: mm / độ (từ KORD + TCP bộ điều khiển);
   - trục robot lệch trục ảnh (từ hiệu chuẩn);
   - vật/khuôn thấy được (không bắt buộc — bài vẫn chạy khi không có gì trong ảnh): số ảnh hợp lệ, dao động mm,
     vị trí mm so với tâm camera.
2. **Tỉ lệ** (có chuyển động): cần vật/khuôn đứng yên trong ảnh. Từ tư thế chụp, MoveLinear ở Z chụp: +20 X, về, +20 Y, về
   (cùng tốc độ và kiểm tra singularity như "Đo tỉ lệ"). Mỗi điểm: pixel dự đoán = pixel lúc đầu + A·d; sai số
   = ‖M·(đo − dự đoán)‖ mm. ĐẠT khi ≤ 1.0 mm (cùng ngưỡng kiểm tra của lần gắp).
3. **Lặp lại tư thế chụp** (có chuyển động): 5 lần HOME → tư thế chụp (MoveJoint, tốc độ "Về tư thế chụp"). Mỗi lần:
   khớp + TCP, dịch nền so với ảnh hiệu chuẩn và so với lần 1. Hiện: dao động nền lớn nhất (px, ≈mm), dao động TCP (mm, độ),
   và một dòng kết luận: TCP dao động ≤ 0.1 mm / 0.05° mà nền dao động > 1 px → "gá camera xê dịch"; nền dịch theo TCP →
   "điểm dừng của robot". Bắt đầu ở HOME hoặc tư thế chụp.

Gate của bài 2–3: như "Về tư thế chụp" + từ chối khi có ghi chú cầm vật. DỪNG TÁC VỤ dừng trước lần di chuyển kế tiếp.

### 5.5 So sánh khi camera lệch

- **Chồng ảnh nền**: dải nền (hàng hiệu chuẩn, mặc định 0–105) của ảnh lúc hiệu chuẩn (ĐỎ) chồng ảnh bây giờ (XANH):
  ảnh bây giờ = ảnh của lần "Tại chỗ" gần nhất, chưa có thì ảnh nền hiện tại. Hiện dịch X/Y px, độ khớp, ĐẠT/TRƯỢT.
  Nút "Xem cả ảnh" chồng cả khung hình.
- **Lịch sử**: mọi bản `camera_pick*.json.bak-*` + bản đang dùng, mỗi hiệu chuẩn một dòng (theo `created`):
  tạo lúc, pixel chuẩn, px/mm X/Y, sai số khớp tỉ lệ, đã kiểm chứng, **nền so với hiện tại** (dịch px, ✓ ≤ 3 px / ✗).
  Nhiều bản cùng `created` (chỉ khác cờ kiểm chứng) gộp thành một dòng, lấy trạng thái của bản mới nhất.
  Ảnh nền của một hiệu chuẩn = bản `.bak` có mốc thời gian là lần lưu kế tiếp (bản đang dùng = ảnh hiện tại).
  Chỉ đọc. Không bao giờ khôi phục bản cũ từ đây.
- **Phương pháp** (thu gọn được): mô hình đang dùng với số thật (đúng như `camera_pick` đang tính): lệch vật d = M·(p − p_chuẩn), điểm gắp = N + d,
  M = A⁻¹ với A khớp bình phương nhỏ nhất từ các lần dịch (sai số …px), tâm gripper so với tâm camera, cổng nền 3 px / 0.7,
  vòng kiểm tra ≤ 1 mm.
- Phép tương quan pha do bộ phận camera tính (lệnh mới `compare`: ảnh chuẩn + danh sách ảnh + hàng → dịch/khớp; chỉ pixel).

## 6. Dữ liệu và file

| File | Thay đổi |
|---|---|
| `camera_pick.json`, `camera_pick_mold.json` | không đổi định dạng; §5.2 ghi cả hai (sao lưu trước) |
| `tray.json` | không đổi (Z hiện có = Z đặt) |
| `import_grip.json` (mới, thư mục quy trình) | chênh lệch kẹp khay, Z chạm đáy, Z thả |
| `calibration_checks/<ngày>.jsonl` + ảnh (mới) | nhật ký kiểm tra, chỉ quan sát |

File hỏng → báo lỗi và chặn Nhập, không tự sửa. Không đọc `phase1_points.json`.

## 7. Thứ tự làm

Code hết rồi người vận hành thử một buổi (như yêu cầu ngày 11/12). Thứ tự code: (1) §5.1 + §5.4 bài 1 + §5.5
(không chuyển động); (2) §5.4 bài 2–3; (3) §5.2; (4) §5.3. Mỗi phần chứng minh trên backend offline trước.

## 8. Kiểm chứng

Offline (camera giả, thư mục tạm): khuôn vẽ đúng/không có mm khi lệch độ cao; tại chỗ báo đúng dịch nền khi thay ảnh;
tỉ lệ dự đoán khớp; lặp lại phân biệt được hai nguyên nhân với dữ liệu giả; một lượt ghi đúng hai file + sao lưu;
chênh lệch đổi → Nhập bị chặn; Nhập lấy ở Z lấy, thả ở Z thả; Xuất giống hệt trước (so lệnh chuyển động); không bài
kiểm tra nào ghi file hiệu chuẩn. Ảnh thật: lịch sử tính lại đúng các số đã đo ngày 16/12 (ví dụ 20:19 → 0.2 px).

Trên robot (người vận hành, Master Speed thấp, tay ở E-STOP), thêm vào `docs/EXPERIMENT_PLAN.md`:

| ID | Thao tác | Đạt khi |
|---|---|---|
| T9.1 | Xem trực tiếp, khuôn rỗng ở 3 chỗ; rồi vật trong khuôn | Tâm khuôn + tọa độ đúng; thấy cả hai khi có vật |
| T9.2 | Tại chỗ ngay sau hiệu chuẩn | ĐẠT, nền ≤ 1 px |
| T9.3 | Tỉ lệ, vật/khuôn đứng yên | Sai số ≤ 1 mm |
| T9.4 | Lặp lại 5 lần | Ghi dao động nền và TCP; đọc kết luận |
| T9.5 | Xoay nhẹ gá camera → Tại chỗ → hiệu chuẩn một lượt → Tại chỗ | TRƯỢT → (hiệu chuẩn) → ĐẠT; lịch sử có dòng mới |
| T9.6 | Hiệu chuẩn một lượt đầy đủ, chạy thử vật + khuôn, xác nhận | Hai file mới; thời gian ghi lại so với 14/12 |
| T9.7 | Dạy kiểu kẹp khay ở K1; Thử lấy ở K1, K2 | Chênh lệch hợp lý; gripper dừng đúng chỗ kẹp |
| T9.8 | Thử Nhập tới trên khuôn → hạ tới chạm → lưu → mở gripper bằng tay | Vật rơi gọn về tâm |
| T9.9 | Nhập đầy đủ ("Chạy ngay") rồi Xuất | Nhập thả đúng độ cao; Xuất như trước |

## 9. Quy ước dấu (kiểm lại khi code)

Vật nằm trên mặt phẳng ở Z = S. Kẹp Xuất: TCP = Z đặt → phần vật dưới TCP h_X = Z đặt − S. Kẹp khay: TCP = Z lấy →
h_N = Z lấy − S = h_X + chênh lệch. Vậy chênh lệch **dương** = vật thò xuống dưới **nhiều hơn** → các độ cao an toàn
cộng thêm chênh lệch; chạm đáy khuôn khi Nhập ≈ Z kẹp trong khuôn + chênh lệch.

## 10. Để lại cho người làm

Bố cục chi tiết trong cột 372 px (theo ảnh demo), tên hàm/lệnh, cách chia `CameraPickWizard` cho chế độ một lượt,
định dạng dòng JSONL, số ảnh/khung cho "Xem cả ảnh". Mọi ngưỡng ở trên là hằng số trong `settings/` (không phải biến môi trường).

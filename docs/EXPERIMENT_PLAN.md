# KR810 Control — Kế hoạch thử nghiệm vật lý & thực nghiệm luận văn

> Trạng thái: **chuẩn bị, chưa thực hiện**. Mọi bài thử trong tài liệu này do
> **người vận hành** thực hiện trên robot thật, theo quy tắc an toàn của
> `AGENTS.md`. Agent/phần mềm không tự chạy bất kỳ bài thử nào.
>
> Kết quả offline (giả lập) và kết quả robot thật phải được báo cáo **tách riêng**.
> Bộ phân tích lọc theo backend: `--backend "ROS 2"` (robot) hoặc `"OFFLINE SIMULATION"`.

---

## 0. Điều kiện chung trước mọi bài thử

| # | Kiểm tra | Đạt |
|---|---|---|
| 0.1 | Vùng làm việc đã rào/đánh dấu, không có người trong tầm với robot | ☐ |
| 0.2 | Người vận hành cầm Teach Pendant, biết vị trí E-STOP; người thứ hai quan sát | ☐ |
| 0.3 | Master Speed trên TP **≤ 25 %** cho lần chạy đầu của mỗi bài thử | ☐ |
| 0.4 | Bản phần mềm đang chạy: nhánh `feature/roadmap-phases`, ghi lại commit (`git log -1 --oneline`) | ☐ |
| 0.5 | Bộ test offline đã qua trên máy lab: `bash scripts/check_project.sh` | ☐ |
| 0.6 | Điểm dạy A', A, B', B còn đúng (kiểm tra trên GUI, không chỉnh sửa file) | ☐ |
| 0.7 | Gripper rỗng hoặc dùng vật mẫu nhẹ, an toàn khi rơi | ☐ |
| 0.8 | Telemetry bật (mặc định) — thư mục `~/.local/share/kr810_control/telemetry/` | ☐ |

Dừng ngay (E-STOP) nếu robot đi khác quỹ đạo dự kiến, có tiếng/rung bất thường hoặc
GUI báo trạng thái không khớp thực tế. Ghi lại thời điểm, ảnh màn hình nhật ký.

---

## Phần A — Kiểm chứng các gate an toàn giai đoạn 1

Các thay đổi này đã qua test offline (`tests/test_safety_gates.py`) nhưng **chưa
được kiểm chứng trên robot**. Chưa dùng cho vận hành sản xuất trước khi T1–T5 đạt.

### T1 — Gate KORD liên tục trong MoveJoint

**Mục tiêu:** khi phản hồi KORD trực tiếp mất trong lúc MoveJoint, ứng dụng không
xác nhận "tới đích" bằng `/joint_states`, không gửi bước tiếp theo, và báo lỗi.

**Cách tạo lỗi an toàn:** tạm dừng tiến trình helper KORD (không giết, không chạm
controller robot):

```bash
pgrep -af kord_joint_stream          # xác nhận PID helper
pkill -STOP -f kord_joint_stream     # tạm dừng: KORD ngừng gửi mẫu
pkill -CONT -f kord_joint_stream     # cho chạy lại
```

| Bước | Thao tác | Kỳ vọng | Đạt |
|---|---|---|---|
| T1.1 | Master Speed 10 %, chạy chu trình A→B ("Chạy ngay") | Bước 1 MoveJoint bắt đầu | ☐ |
| T1.2 | Trong lúc robot đang đi tới A': `pkill -STOP` | Nhật ký: *"direct KORD feedback lost during MoveJoint"*; robot vẫn hoàn tất lệnh đã nhận (controller tự chạy) | ☐ |
| T1.3 | Chờ robot dừng + ≥ 2 s | Trạng thái **ERROR**, lý do *"KORD feedback lost … physical arrival could not be confirmed"*; **không** có MoveLinear xuống A | ☐ |
| T1.4 | `pkill -CONT`, nhấn RESET | KORD live lại, trạng thái IDLE | ☐ |
| T1.5 | Lặp lại nhưng `-CONT` sau < 1 s (trước khi robot tới đích) | Chu trình tiếp tục bình thường, DONE | ☐ |

### T2 — Deadman cho jog

| Bước | Thao tác | Kỳ vọng | Đạt |
|---|---|---|---|
| T2.1 | Tab Thủ công, giữ nút J1 + | J1 quay; nhả nút → dừng ngay | ☐ |
| T2.2 | Giữ J1 +, nhấn Alt+Tab sang cửa sổ khác | Jog dừng ngay (mất focus) | ☐ |
| T2.3 | Giữ J1 +, kéo chuột ra ngoài nút rồi mới nhả | Jog dừng | ☐ |
| T2.4 | Giữ J1 + ≥ 3 s liên tục | Jog chạy liên tục, **không** bị ngắt quãng (keep-alive đủ nhanh) | ☐ |
| T2.5 | Đo khoảng dừng: góc J1 khi nhả so với khi robot đứng yên (nhật ký/telemetry) | ≤ vận tốc jog × 0,3 s + quán tính | ☐ |

### T3 — Gate tư thế xuất phát

| Bước | Thao tác | Kỳ vọng | Đạt |
|---|---|---|---|
| T3.1 | Robot ở HOME, bấm chạy A→B | Cho phép (hộp xác nhận hiện) | ☐ |
| T3.2 | Jog J1 lệch HOME ~5°, bấm chạy | Cảnh báo *"Robot chưa ở vị trí xuất phát"*, robot **không** chuyển động | ☐ |
| T3.3 | Như T3.2 nhưng ở chế độ "Chờ tín hiệu MQTT" | Không cho kích hoạt EXPORT | ☐ |
| T3.4 | Về HOME bằng nút Về HOME, chạy lại | Cho phép | ☐ |
| T3.5 | Đưa robot tới B' (Test MoveJoint B'), chạy B→A | Cho phép (bắt đầu từ approach nguồn) | ☐ |

### T4 — Hồi quy chu trình đầy đủ (sau tái cấu trúc giai đoạn 2)

| Bước | Thao tác | Kỳ vọng | Đạt |
|---|---|---|---|
| T4.1 | 3 chu trình A→B, 3 chu trình B→A ở 25 % | Thứ tự bước như `docs/ROBOT_TASK.md`, kết thúc tại HOME, DONE | ☐ |
| T4.2 | ABORT giữa bước 3, sau đó bấm Về HOME | HOME bị từ chối khi tác vụ chưa dừng; trạng thái ABORTED; không có bước tiếp theo | ☐ |
| T4.3 | Tab Lịch sử | Có đủ 6 + 1 chu trình, kết quả đúng | ☐ |

### T5 — Hồi quy luồng MQTT

| Bước | Thao tác | Kỳ vọng | Đạt |
|---|---|---|---|
| T5.1 | EXPORT, đặt vật trước cảm biến ESP32 | `CONVOFF` → A→B → `CONVON` (theo dõi `mosquitto_sub -v -t MASTER`) | ☐ |
| T5.2 | Kích hoạt EXPORT rồi bấm DỪNG TÁC VỤ khi đang chờ | Trạng thái **ABORTED** (thay đổi so với bản cũ: trước đây vẫn hiện "đang chờ"); phải RESET | ☐ |
| T5.3 | Kích hoạt EXPORT rồi bấm RESET khi đang chờ | Luồng bị hủy; đặt vật sau đó **không** làm robot chạy | ☐ |
| T5.4 | Chu trình lỗi (ví dụ T1) trong chế độ MQTT | **Không** có `CONVON` | ☐ |
| T5.5 | Tần suất `warehouse/robot/status` | ~1 Hz khi đứng yên, cập nhật ngay khi trạng thái đổi | ☐ |

### T6 — Điều khiển XYZ (S3–S5) — chỉ chạy khi đã được phê duyệt

Master Speed thấp (≤ 25 %), vùng làm việc trống, tay trên E-stop. Kết quả offline
(`tests/test_offline_xyz.py`) **không** phải số đo trên robot.

| Bước | Thao tác | Kỳ vọng | Đạt |
|---|---|---|---|
| T6.1 | Gần HOME, bước XYZ Z+ 5 mm (MoveLinear) ×3 liên tiếp | Mỗi bước tới đích; hướng tool **không** đổi giữa các bước (log `Cartesian BASE step`); nút XYZ mờ khi đang chạy | ☐ |
| T6.2 | Bấm Z+ khi robot vừa được jog bằng Teach Pendant (chưa đứng yên) | Từ chối *"not settled"*, không có MoveLinear | ☐ |
| T6.3 | Đưa robot (bằng Teach Pendant) gần tư thế duỗi thẳng, bấm bước hướng ra xa thêm | Từ chối *"singularity guard"* hoặc giới hạn 10 mm/s kèm cảnh báo; **không** còn tiếng "click" | ☐ |
| T6.4 | Chỉ sau khi S2 PASS và đặt `KR810_TOOL_OFFSET_MM`: chọn "MoveJoint qua IK", bước X+ 2 mm | MoveJoint ≤ 10 deg/s; TCP thực lệch đích ≤ 2 mm; nếu lệch hơn → chế độ tự tắt | ☐ |
| T6.5 | Jog TCP X+ (giữ 1 s), nhả | Khung BASE được xác nhận trước (log), robot chạy theo X của BASE, dừng khi nhả | ☐ |
| T6.6 | Giữ jog TCP rồi Alt+Tab / kéo chuột ra khỏi nút | Jog dừng (dead-man) | ☐ |
| T6.7 | Trên Teach Pendant chọn khung jog TCP, rồi jog TCP X+ trong ứng dụng | Ứng dụng chọn lại BASE trước khi chạy; hướng chuyển động theo BASE | ☐ |
| T6.8 | Jog TCP về phía tư thế duỗi thẳng | Tốc độ giảm dần, jog dừng ở condition ≥ 30 với thông báo dùng jog khớp | ☐ |

---

## Phần B — Thực nghiệm phục vụ luận văn

Chỉ tiến hành sau khi Phần A đạt. Giữ nguyên điều kiện giữa các lần lặp và ghi
vào bảng "Điều kiện" bên dưới.

| Điều kiện | Giá trị |
|---|---|
| Commit phần mềm | |
| Master Speed (TP) | |
| MoveJoint TT_VEL (deg/s) | |
| MoveLinear TT_VEL (mm/s) | |
| Tải (vật mẫu, khối lượng) | |
| Nhiệt độ phòng / thời gian robot đã chạy | |

### E1 — Thời gian chu trình

- **Chỉ số:** `T_cycle` (cycle_start → cycle_end), thời gian 5 bước, độ lệch chuẩn, p95.
- **Thiết kế:** 30 chu trình A→B + 30 chu trình B→A, cùng tốc độ.
- **Biến thể (tùy chọn, nếu nằm trong phạm vi đề tài):** MoveJoint 10/20/30 deg/s × MoveLinear 20/50/100 mm/s.
- **Lưu ý:** Master Speed trên TP nhân trực tiếp vào vận tốc thực; ghi lại giá trị (cột `master_speed_pct` trong metadata).

### E2 — Độ chính xác / độ lặp lại vị trí tại trạm (ISO 9283)

- **Chỉ số:** AP (độ chính xác vị trí) và RP = l̄ + 3·S_l (độ lặp lại) tại A và B; AP_a, ±3·S_a cho hướng.
- **Thiết kế:** ≥ 30 lần tới mỗi trạm theo cùng hướng tiếp cận (A'→A, B'→B), cùng tốc độ và tải.
- **Nguồn đo:** TCP do controller báo (`/kr/system/state`) ngay sau khi MoveLinear được xác nhận tới đích.
- **Hạn chế bắt buộc nêu trong luận văn:** ISO 9283 yêu cầu thiết bị đo ngoài; số liệu này là
  độ lặp lại **theo cảm biến của robot**. Nếu có điều kiện, kiểm chứng chéo bằng đồng hồ so
  (dial indicator) gắn cố định tại trạm A cho 10 lần lặp và so sánh.

### E3 — Độ trễ hệ thống MQTT

- **Chỉ số (phần mềm, tự ghi):** trigger nhận → lệnh chuyển động đầu tiên; robot xong → `CONVON` gửi; trigger → `CONVON`.
- **Chỉ số đầu-cuối (tùy chọn):** cảm biến phát hiện → broker. Cần timestamp từ ESP32 (firmware hiện
  không gửi) hoặc ghi song song bằng máy thứ hai:
  ```bash
  mosquitto_sub -h <broker> -t MASTER -v | while read -r line; do echo "$(date +%s.%N) $line"; done
  ```
  (chỉ đăng ký nghe, không publish).
- **Thiết kế:** 30 chu trình EXPORT/IMPORT liên tiếp.

### E4 — Độ tin cậy

- **Chỉ số:** tỷ lệ chu trình thành công, phân loại lỗi theo bước (`failures_by_step`).
- **Thiết kế:** ≥ 100 chu trình (có thể gộp dữ liệu E1–E3), ghi mọi can thiệp của người vận hành.

### Kiểm chứng phương pháp đo trước (offline, không cần robot)

```bash
python3 scripts/offline_experiment.py --cycles 30 --mode mqtt --out ~/kr810_offline_check
```

Báo cáo được gắn nhãn "OFFLINE SIMULATION RESULTS — not robot measurements" và chỉ dùng để chứng
minh chuỗi đo/phân tích hoạt động đúng.

---

## Phần C — Thu thập và phân tích dữ liệu

```bash
# 1. Sau mỗi buổi thử, sao lưu dữ liệu thô (không sửa file gốc)
cp -r ~/.local/share/kr810_control/telemetry ~/kr810_data/$(date +%Y%m%d)_raw

# 2. Phân tích chỉ dữ liệu robot thật
python3 scripts/analyze_telemetry.py ~/kr810_data/20261105_raw \
    --backend "ROS 2" --out ~/kr810_data/20261105_report --plots
```

Đầu ra: `report.md` (bảng thời gian chu trình, bước, ISO 9283, độ trễ, lỗi),
`cycles.csv`, `stations.csv`, và biểu đồ PNG (nếu cài matplotlib).

Mỗi file chu trình (`<ngày>/<cycle_id>.jsonl`) chứa: metadata (chiều, chế độ, job, tốc độ, điểm
dạy, HOME, route MQTT), sự kiện bước, kết quả từng MoveJoint/MoveLinear (mục tiêu, phản hồi đo,
sai số, thời gian), gripper, mốc MQTT và mẫu khớp/TCP 20 Hz.

## T7 — Gắp theo camera, giai đoạn 1 (dừng ở điểm gắp)

Điều kiện: `KR810_CAMERA_PICK=1`, đã cài hiệu chuẩn (`scripts/import_camera_pick_calibration.py`),
app camera Tkinter đã tắt (chỉ một chương trình được mở camera), Master Speed ≤ 25 %, E-stop trong tầm
tay, gripper rỗng. Kết quả offline không phải số đo trên robot.

| Bước | Thao tác | Kỳ vọng | Đạt |
|---|---|---|---|
| T7.1 | Mở tab "Camera gắp", bật "Xem camera trực tiếp" (không chạy) | Trạng thái camera "ready"; ảnh có hai đường mảnh trục X/Y robot cắt qua tâm camera, dòng "Tâm gripper so với tâm camera", "Trục robot lệch trục ảnh"; hình chạy đều (~10 khung/giây). Ở app camera: vật có hai đường nét đứt chiếu xuống hai trục, số X/Y ở chân — trùng số với app robot | ☐ |
| T7.2 | Robot ở tư thế khác HOME/tư thế chụp > 3°, bấm nút | Bị từ chối "not at a known start pose", robot đứng yên | ☐ |
| T7.3 | Đĩa đúng chỗ chuẩn, chạy; bấm DỪNG TÁC VỤ ngay khi tới tư thế chụp | Dừng (ABORTED), không có MoveLinear nào sau đó | ☐ |
| T7.4 | Đĩa lệch ~15 mm; chạy đủ | Kiểm tra ≤ 1 mm sau ≤ 3 lần; dừng ở Z 95 đồng tâm (nhìn bằng mắt); gripper không đóng | ☐ |
| T7.5 | Đĩa lệch > 120 mm theo X (hoặc > 25 mm theo Y) | Dừng ở CAM_3_LIMITS tại tư thế chụp | ☐ |
| T7.6 | Che hoặc lấy đĩa đi rồi chạy | Dừng ở CAM_2_MEASURE "only n/15 fresh frames…", robot ở tư thế chụp | ☐ |
| T7.6b | Xoay nhẹ gá camera (hoặc đưa robot lệch tư thế chụp vài mm bằng pendant rồi để app tự MoveJoint) — hoặc dùng ảnh nền chuẩn cũ | Dừng ở CAM_2_MEASURE "fixed background differs…", robot đứng ở tư thế chụp | ☐ |
| T7.7 | 10 vị trí đĩa khác nhau trong giới hạn | Ghi độ lệch còn lại và đánh giá đồng tâm từng lần vào nhật ký | ☐ |
| T7.8 | Trình "Hiệu chỉnh workspace" đầy đủ ở workspace hiện tại (giữ tư thế chụp): lưu điểm gắp chuẩn → chụp chuẩn → đo tỉ lệ → lưu; rồi 1 lần gắp kiểm chứng → xác nhận | Pixel chuẩn trong ~3 px và tỉ lệ trong ~2 % so với v4; giới hạn gợi ý một phía (+X nhỏ, −X lớn); nút chạy hiện "CHƯA KIỂM CHỨNG" tới khi xác nhận; file cũ có bản `.bak-*` | ☐ |
| T7.9 | Trong T7.8 bấm DỪNG TÁC VỤ giữa lúc đo tỉ lệ | Robot dừng, bản nháp giữ pixel chuẩn, chưa có tỉ lệ, file hiệu chuẩn không đổi | ☐ |
| T7.10 | Trình hiệu chỉnh → "Đo tỉ lệ" ở tư thế chụp hiện tại (J7 −164.38); đọc hộp xác nhận trước khi chạy | Hộp hiện các đoạn dịch (mong đợi ±40 mm mỗi hướng) và thời gian ~45 s; tỉ lệ X ≈ 2.70, Y ≈ 2.72 px/mm; "Trục robot lệch trục ảnh" < 0.3°; sai số khớp ≤ 1.5 px | ☐ |
| T7.11 | Lưu + xác nhận hiệu chuẩn của T7.10; đĩa lệch xa (≈ 100 mm theo X); chạy "Tới vị trí gắp (camera)" | Ảnh kiểm tra 1 đã ĐẠT (tâm vật cách tâm camera ≤ 1 mm); khi dừng ở điểm gắp gripper đồng tâm | ☐ |
| T7.12 | Đĩa gần đúng chỗ chuẩn; chạy | Bước kiểm tra dịch ~5 mm; ảnh kiểm tra: "Vật so với tâm camera" ≤ 1 mm trên màn hình; gắp đồng tâm | ☐ |
| T7.13 | Tab "Camera gắp" → "Tốc độ": dịch ngang 20 mm/s, hạ 10 mm/s; chạy | Hộp xác nhận ghi 20 / 10 mm/s; robot đi chậm thấy rõ; telemetry `cycle_start` có `speeds` đúng số | ☐ |
| T7.14 | Khởi động lại app sau T7.13 | Các ô tốc độ giữ 20 / 10; log không có cảnh báo tốc độ | ☐ |

**Thủ công → "Đi tới"** (đặc tả `docs/superpowers/specs/2026-12-11-manual-go-to-design.md`). Master Speed thấp, chỗ trống, tay ở E-STOP. DỪNG TÁC VỤ **không dừng được đoạn đang chạy**.

| ID | Thao tác | Kết quả mong đợi | Đạt |
|---|---|---|---|
| T7.15 | Trang "Khớp J1–J7": gõ J7 = giá trị đang hiện + 5; Đi tới; đọc hộp xác nhận; Có | Hộp chỉ liệt kê J7, cũ → mới; chỉ J7 quay, dừng đúng số (± 0.5°); ô trở về giá trị thật | ☐ |
| T7.16 | Trang "X Y Z", 20 mm/s: gõ X = giá trị đang hiện + 20 | Đi ngang một đoạn; X tới đúng số (± 0.75 mm); Z và hướng tool không đổi | ☐ |
| T7.17 | Gõ X + 20 **và** Z − 20 (Z đích ≥ 90); rồi gõ ngược lại X − 20, Z + 20 | Lần 1: dịch ngang rồi mới hạ. Lần 2: nâng rồi mới dịch ngang | ☐ |
| T7.18 | Lặp lại lần 1 của T7.17 với X + 60; bấm DỪNG TÁC VỤ khi đang dịch ngang | Robot đi hết đoạn ngang rồi dừng, **không hạ**; tab báo lỗi và giữ số đã gõ | ☐ |
| T7.19 | Gõ Z = 89; Xóa; gõ X xa hơn 300 mm | Ô đỏ, hiện lý do, nút "Đi tới" bị khóa; robot không chạy | ☐ |
| T7.20 | Bộ gõ Unikey đang bật: gõ số vào ô J1–J7 và X/Y/Z trong lúc robot đứng yên (số khớp nhảy nhẹ) | Số gõ vào giữ nguyên, không bị ghi đè | ☐ |
| T7.21 | Camera gắp → "Về tư thế chụp" từ HOME; đọc hộp xác nhận; Có | Chỉ một MoveJoint tới tư thế chụp rồi dừng; không chụp ảnh, gripper không động | ☐ |

## T8 — Quy trình Xuất / Nhập (đặc tả `docs/superpowers/specs/2026-12-11-process-lists-design.md`)

Chạy **một buổi** theo đúng thứ tự: T7.15–T7.19 → T7.10–T7.14 → T8.1 → … → T8.8; mục sau cần kết quả của mục trước.
Điều kiện chung như T7; tốc độ Chậm. Đây là thử nghiệm có chuyển động thật, chỉ người vận hành thực hiện.

| ID | Thao tác | Kết quả mong đợi | Đạt |
|---|---|---|---|
| T8.1 | Gắp vật từ khuôn ("Tới vị trí gắp", Đóng gripper, nâng), đưa tới khay, hạ tới khi vật vừa chạm khay. Tab Quy trình → "Lưu ô". Làm 2 ô. Hạ lại, Mở gripper, nâng, Về HOME; lấy vật ra rồi "Chạy thử" từng ô | Lưu ô: robot nâng thẳng 100 mm. Chạy thử: tới trên ô, hạ đúng chỗ, nâng thẳng; gripper không động | ☐ |
| T8.2 | Vận hành → XUẤT HÀNG, ô khay "trống", hàng đặt sẵn ở cảm biến → "Chạy ngay" | Hộp xác nhận đúng ô, mặc định Không. Mở gripper → gắp → đặt đúng ô → HOME; ô thành "có hàng"; **không** có lệnh MQTT | ☐ |
| T8.3 | MQTT → Kho: trạm G/7, topic MASTER. XUẤT HÀNG đầy đủ | Mở gripper rồi mới gửi lệnh lấy khuôn (export); robot đứng yên tới khi có CONVOFF; RFID, import rồi CONVON chỉ khi đã làm xong list | ☐ |
| T8.4 | Xuất "Chạy ngay", bấm DỪNG TÁC VỤ khi vật đã kẹp và đang nâng; RESET; bấm chạy lại. Lấy vật ra, "Gripper đã trống" | Không có CONVON; nút chạy bị khóa tới khi xác nhận; ô đang dùng không bị ghi "có hàng" | ☐ |
| T8.5 | Camera gắp → Khuôn: hiệu chỉnh 5 bước; "Thử khuôn" ở 3 vị trí; xác nhận | Dừng đồng tâm với khuôn rỗng cả 3 lần; gripper không đóng | ☐ |
| T8.6 | ~~Độ cao thả theo khe hở~~ — thay bằng T9.8 (độ cao thả dạy riêng cho kiểu kẹp khay) | — | — |
| T8.7 | Nhập "Chạy ngay", ô khay có hàng, khuôn rỗng ở 3 vị trí | Chụp khuôn → lấy hàng → thả vào khuôn → HOME; ô thành "trống" | ☐ |
| T8.8 | Nhập đầy đủ; rồi "Chạy ngay" với khuôn **đã có hàng** | Lần 1 xong, có CONVON. Lần 2 robot dừng ở tư thế chụp, không tới khay | ☐ |

## T9 — Kiểm tra hiệu chuẩn, hiệu chuẩn một lượt, hai kiểu kẹp (đặc tả `docs/superpowers/specs/2026-12-16-calibration-check-and-grips-design.md`)

Điều kiện như T7/T8; Master Speed thấp, tay ở E-STOP, tốc độ Chậm. Kiểm tra hiệu chuẩn **không** ghi file hiệu
chuẩn; mỗi lần kiểm tra ghi một dòng vào `~/.local/share/kr810_control/calibration_checks/<ngày>.jsonl` kèm ảnh.

| ID | Thao tác | Kết quả mong đợi | Đạt |
|---|---|---|---|
| T9.1 | Camera gắp → Xem trực tiếp, robot ở tư thế chụp. Khuôn rỗng ở 3 chỗ; rồi đặt vật vào khuôn | Vòng xanh lơ + chữ thập ở miệng khuôn, nhãn `KHUÔN (x, y) px`, dòng "Khuôn so với tâm camera: X … Y … mm". Robot không ở độ cao chụp → chỉ pixel + lý do. Có vật: thấy cả vật và khuôn, dòng "Vật lệch tâm khuôn" | ☐ |
| T9.2 | Ngay sau hiệu chuẩn, robot ở tư thế chụp: Kiểm tra hiệu chuẩn → Tại chỗ (Vật, rồi Khuôn) | ĐẠT, nền ≤ 0.4 mm; dải so sánh đỏ/xanh gần như xám; robot không chạy | ☐ |
| T9.3 | Tỉ lệ (vật nằm yên; rồi Khuôn với khuôn rỗng nằm yên); đọc hộp xác nhận | +20 X, về, +20 Y, về; sai lệch ≤ 1 mm → ĐẠT | ☐ |
| T9.4 | Lặp lại (từ HOME hoặc tư thế chụp), 5 lần HOME ↔ tư thế chụp | Ghi lại "nền dao động … px, TCP … mm" và kết luận (lặp lại tốt / gá camera xê dịch / điểm dừng robot) | ☐ |
| T9.5 | Xoay nhẹ gá camera → Tại chỗ → hiệu chuẩn một lượt → Tại chỗ | TRƯỢT (nền lệch > 1 mm) → … → ĐẠT; bảng Lịch sử có dòng mới, cột Nền của dòng cũ lớn | ☐ |
| T9.6 | Hiệu chuẩn vật + khuôn (một lượt): vật trong khuôn → 1 Đóng gripper → 2 Lưu điểm gắp → 3 Mở gripper → 4 Chụp chuẩn → 5 Đo tỉ lệ → lấy vật ra → 6 Chụp khuôn rỗng → 7 Lưu. Rồi "Tới vị trí gắp" (Vật) và "Thử khuôn" (Khuôn), xác nhận từng cái | Hai file mới, cả hai CHƯA KIỂM CHỨNG tới khi xác nhận; ghi thời gian cả lượt (so với 14/12) | ☐ |
| T9.7 | Đặt vật lên K1, hạ gripper tới chỗ kẹp kiểu Nhập, Đóng gripper → tab Quy trình → ô K1 → "Dạy kiểu kẹp khay ở K1" (đọc số trong hộp). Mở gripper, lấy vật ra, nâng; "Thử lấy" ở K1, K2 | Chênh lệch hợp lý (vài mm); Thử lấy dừng đúng chỗ kẹp; gripper không động | ☐ |
| T9.8 | K1 có hàng, khuôn rỗng, robot ở HOME: Camera gắp → Khuôn → "Thử Nhập tới trên khuôn" → Hạ 1 mm tới khi vật chạm đáy → "Lưu Z chạm đáy" → Nâng 1–3 mm → "Lưu Z thả" → Mở gripper bằng tay | Robot dừng cao hơn dự đoán 10 mm, vẫn cầm vật, không có MQTT; vật rơi gọn về tâm khuôn | ☐ |
| T9.9 | Nhập "Chạy ngay" (ô có hàng, khuôn rỗng), rồi Xuất "Chạy ngay" | Nhập lấy ở Z lấy, thả ở Z thả đã dạy; Xuất như trước | ☐ |

## T10 — Gửi MQTT thử, đổi broker trong app (đặc tả `docs/superpowers/specs/2026-12-18-mqtt-test-send-broker-copy-design.md`)

Robot ở HOME, không có quy trình nào chạy hoặc chờ. Băng tải và ESP32 đã nối broker `10.60.227.155`.
Mở thêm `mosquitto_sub -h 10.60.227.155 -t MASTER -v` để đối chiếu.

| ID | Thao tác | Kết quả mong đợi | Đạt |
|---|---|---|---|
| T10.1 | Tab MQTT → bấm nút CONVON → Gửi | `MASTER CONVON` trên mosquitto_sub, băng tải chạy, dòng ✓ trong lịch sử gửi; robot không động | ☐ |
| T10.2 | Nút CONVOFF → Gửi | `MASTER CONVOFF`, băng tải dừng; robot không động (không có quy trình đang chờ) | ☐ |
| T10.3 | Bấm XUẤT (chờ cảm biến), sang tab MQTT | Ô gửi, nút CONVON/CONVOFF và "Kết nối" bị khoá; RESET/ABORT xong thì mở lại | ☐ |
| T10.4 | Đổi IP sang một địa chỉ sai (vd 10.60.227.1) → Kết nối → Có | Chip "Mất kết nối", app vẫn phản hồi; gửi thử báo "chưa kết nối broker" | ☐ |
| T10.5 | Đổi lại `10.60.227.155` → Kết nối; tắt và mở lại app | "Đã kết nối"; sau khi mở lại vẫn dùng `10.60.227.155` (file `mqtt_broker.json`) | ☐ |
| T10.6 | Mở app lần đầu sau bản cập nhật → tab MQTT → Kho | Chữ trạm G, số trạm 7, topic MASTER, chờ 180 s; tab Vận hành có dòng "Ô kho" | ☐ |
| T10.7 | Không cho băng tải chạy. XUẤT HÀNG, ô Phải 70 → Có, xem mosquitto_sub → DỪNG TÁC VỤ | Đúng một tin `MASTER 0720GR700000` sau khi gripper mở; robot đứng yên | ☐ |
| T10.8 | Như T10.7 nhưng NHẬP HÀNG | Cũng đúng một tin `MASTER 0720GR700000` (kho đưa khuôn trống ra); không có RFID/import lúc đầu | ☐ |
| T10.9 | Hỏi phía kho/AGV | Kho nhận đủ RFID và lệnh nhập/xuất, đúng ô; ghi lại tin phản hồi (bắt đầu bằng `1`) nếu có | ☐ |
| T10.10 | Chạy đủ một lần XUẤT (rồi một lần NHẬP), ô Phải 70, có kho thật | Đầu: `0720GR700000`, khuôn ra, CONVOFF; robot làm xong về HOME; rồi `0000GR700000`, ~0,5 s `07100000GR70`, rồi `CONVON`; khuôn qua đầu đọc RFID vào lại ô GR70 | ☐ |
| T10.11 | XUẤT ô Phải 70, bấm DỪNG TÁC VỤ khi robot đang làm list | Không có RFID, import hay CONVON; khuôn nằm yên trên băng tải; trạng thái ABORTED | ☐ |

## Nhật ký thực hiện

| Ngày | Bài thử | Người vận hành | Commit | Kết quả | Ghi chú |
|---|---|---|---|---|---|
| | | | | | |

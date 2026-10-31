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

## Nhật ký thực hiện

| Ngày | Bài thử | Người vận hành | Commit | Kết quả | Ghi chú |
|---|---|---|---|---|---|
| | | | | | |

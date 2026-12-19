# Lấy khuôn ra rồi trả khuôn về kho — thiết kế ngắn (2026-12-19)

Sửa thiết kế 2026-12-18-warehouse-cell-commands-design.md (định dạng lệnh giữ nguyên).

## Vì sao

Thử thật cho thấy lệnh RFID và import **không** làm kho đưa khuôn ra, nên NHẬP gửi RFID + import lúc
đầu thì robot chờ mãi. Kho chỉ đưa khuôn ra khi nhận **export**, và chỉ cất khuôn vào khi nhận
**RFID + import** (khuôn đi qua đầu đọc RFID rồi mới vào kho). Mục tiêu: mỗi lần chạy, khuôn ra
đúng ô và quay về đúng ô đó.

## Quy trình mới (NHẬP và XUẤT cùng khung)

```
1 Mở gripper
2 Gửi export ô đã chọn (0720GR700000) → kho đưa khuôn ra → chờ cảm biến (CONVOFF)
3 Robot làm list: NHẬP = thả vật vào khuôn trống · XUẤT = gắp vật ra khỏi khuôn
4 Trả khuôn, cho băng tải chạy: gửi RFID (0000GR700000), 0,5 s sau import (07100000GR70), rồi CONVON
```

## Quy tắc

- Cả XUẤT và NHẬP: đầu quy trình gửi đúng 1 lệnh export; cuối quy trình gửi RFID → import → CONVON.
- Khuôn trả về **đúng ô đã lấy ra** (một ô chọn cho cả lần chạy).
- Thứ tự cuối là RFID → import → CONVON. Người vận hành xác nhận đầu đọc RFID ở xa chỗ gắp, nên
  thứ tự này không gây đua; chọn kiểu này vì kho có đủ lệnh trước khi khuôn chạy.
- Chỉ gửi lệnh trả khuôn khi robot làm **xong** cả list. Robot lỗi hoặc bấm DỪNG TÁC VỤ thì không gửi
  gì (khuôn nằm yên để người vận hành xử lý tay), như CONVON hiện nay.
- Bấm DỪNG TÁC VỤ giữa RFID và import: không gửi import, không gửi CONVON, trạng thái ABORTED.
- Gửi lệnh trả khuôn thất bại: dừng, không gửi CONVON, trạng thái ERROR, nhật ký ghi rõ
  "chưa trả khuôn về kho" và đã gửi được mấy lệnh.
- "Kho tự gửi lệnh" và "Chạy ngay": giữ nguyên (app không gửi lệnh kho nào; Chạy ngay không gửi gì).
- Hộp xác nhận và dòng xem trước ghi đủ lệnh đầu và lệnh cuối.
- Lệnh nào (đầu hoặc cuối) trùng tín hiệu băng tải thì từ chối chạy, như hiện nay.

## Không làm

- Không đọc phản hồi của kho (tin bắt đầu bằng `1`).
- Không cho chọn ô trả khác ô lấy.
- Không đổi định dạng lệnh, khoảng 0,5 s, cảm biến hay chế độ Kho tự gửi lệnh.

## Cách làm đã cân nhắc

1. **Tách lệnh thành "lấy khuôn" và "trả khuôn", gửi phần trả trong bước cuối, trước CONVON** — chọn.
   Ít đụng nhất: luồng chờ cảm biến giữ nguyên, CONVON vẫn đi qua workflow như cũ.
2. Gửi trả khuôn sau CONVON (workflow đã DONE) — loại: lỗi gửi lệnh lúc đó không còn chặn được gì
   và trạng thái DONE nói sai rằng mọi thứ đã xong.
3. Thêm một bước "Trả khuôn" riêng vào list người dùng sửa được — loại: người dùng có thể xoá hoặc
   đặt sai chỗ; bước cố định an toàn hơn.

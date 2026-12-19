# Bảng rút gọn chữ trong app (đã duyệt 2026-12-18, đã áp dụng)

Khác bảng: chú thích dưới DỪNG TÁC VỤ thêm "Giữ E-STOP trong tầm tay." (câu E-stop đã bỏ khỏi mọi hộp xác nhận); hộp chạy thử gắp giữ 3 tốc độ; hộp Đi tới XYZ giữ "Không tránh va chạm."; dòng 40–46, 62–64, 71–72 vốn đã là tooltip nên chỉ rút ngắn; dòng 70 giữ nguyên (đã thu gọn sẵn).

Spec: `2026-12-18-mqtt-test-send-broker-copy-design.md` (mục Shorter copy).

**Quy tắc:** bỏ đoạn hướng dẫn hiện cố định; hộp xác nhận vẫn giữ nhưng còn 1–2 dòng; câu an toàn chỉ
rút ngắn; thông báo lỗi và dòng "tiếp: …" của các bước hiệu chuẩn giữ nguyên (chúng chỉ cách làm).
`{…}` = số app tự điền. Bạn có thể gạch dòng nào muốn giữ, hoặc sửa cột "Mới".

Loại: **bỏ** · **gọn** (rút ngắn) · **tooltip** (chuyển thành chữ hiện khi rê chuột)

## Đầu trang / chung

| # | Chỗ | Cũ | Mới | Loại |
|---|---|---|---|---|
| 1 | Nút ĐIỀU KHIỂN (tooltip) | Cổng phần mềm cho phép ứng dụng gửi lệnh chuyển động. Không phải enable an toàn của robot. Tắt sẽ dừng jog và chặn bước tiếp theo. | Cho phép app gửi lệnh chuyển động. Không phải enable an toàn. | gọn |
| 2 | Nút DỪNG TÁC VỤ (tooltip) | Chặn mọi bước tiếp theo của tác vụ và dừng jog. KHÔNG phải dừng khẩn cấp — dùng nút E-STOP của robot khi nguy hiểm. | Chặn bước tiếp theo, dừng jog. Không phải E-STOP. | gọn |
| 3 | Chip GIẢ LẬP (tooltip) | Robot, KORD và broker đều là giả lập trong máy. Không có lệnh nào tới robot thật. | Mọi thứ là giả lập, không có lệnh tới robot thật. | gọn |
| 4 | Nhật ký lúc mở app | Giao diện sẵn sàng. Lệnh chuyển động bị khóa cho tới khi bật ĐIỀU KHIỂN. | Sẵn sàng. Bật ĐIỀU KHIỂN để chạy. | gọn |
| 5 | Ô 3D (tooltip) | Cập nhật mô hình 3D theo vị trí khớp thực tế | — | bỏ |
| 6 | Điều kiện chạy: ĐIỀU KHIỂN | Cổng phần mềm, không phải enable an toàn của robot. | Không phải enable an toàn. | gọn |
| 7 | Điều kiện chạy: KORD | Sẽ thử kết nối lại khi bắt đầu. Preflight chờ KORD tối đa vài giây; MoveJoint tự động không chạy nếu KORD không live. | Sẽ thử lại khi bắt đầu; không có KORD thì không chạy. | gọn |
| 8 | Điều kiện chạy: cầm vật | Theo ghi nhận của app, không phải cảm biến. | — | bỏ |
| 9 | Điều kiện chạy: dịch vụ | Chỉ được kiểm tra trong preflight sau khi xác nhận chạy. | Kiểm tra khi bắt đầu chạy. | gọn |
| 10 | Kết nối: Master Speed (tooltip) | Master Speed trên Teach Pendant (chỉ hiển thị, không phải giới hạn của ứng dụng). | Master Speed trên Teach Pendant. | gọn |
| 11 | Kết nối: KORD (tooltip) | Phản hồi khớp trực tiếp từ robot (bắt buộc cho MoveJoint tự động). Nguồn hiển thị khớp: {…} · mẫu mới nhất {…} | Phản hồi khớp trực tiếp: {…} · mẫu mới nhất {…} | gọn |
| 12 | Camera (chưa cấu hình) | Camera chưa được cấu hình. Ảnh và kết quả nhận dạng chỉ quan sát, không điều khiển robot. | Camera chưa được cấu hình. | gọn |
| 13 | Vision (tooltip) | Nguồn: {…} · detector: {…} Suy luận {…} ms · độ trễ {…} ms · bỏ {…} khung Chỉ quan sát — không điều khiển robot. | Nguồn: {…} · detector: {…} · {…} ms · trễ {…} ms · bỏ {…} khung | gọn |

## Vận hành

| # | Chỗ | Cũ | Mới | Loại |
|---|---|---|---|---|
| 14 | Dòng cảnh báo cố định | App không biết vật cản, hãy giữ E-STOP trong tầm tay. DỪNG TÁC VỤ không dừng được chuyển động đang chạy. | Giữ E-STOP trong tầm tay. DỪNG TÁC VỤ không dừng đoạn đang chạy. | gọn (an toàn) |
| 15 | Khi lỗi (gợi ý) | Lấy vật ra nếu đang cầm, nâng tay lên trước khi Về HOME, kiểm tra ô khay rồi RESET. | Lấy vật ra, nâng tay lên, Về HOME, rồi RESET. | gọn |
| 16 | "Chạy ngay" (tooltip) | Bỏ qua mã và cảm biến, không gửi lệnh MQTT nào. Dùng khi hàng hoặc khuôn đã nằm sẵn. | Bỏ qua mã, cảm biến và MQTT. | gọn |
| 17 | RESET (tooltip) | Xác nhận lỗi / dừng để quay về trạng thái sẵn sàng. Kiểm tra robot và Teach Pendant trước khi RESET. | Xoá lỗi, về sẵn sàng. | gọn |
| 18 | Hộp xác nhận chạy (dòng chế độ) | Robot TỰ CHẠY khi cảm biến báo băng tải đã dừng (chờ tối đa {…} giây). | Robot tự chạy khi có CONVOFF (chờ ≤ {…} s). | gọn |
| 19 | Hộp xác nhận "Chạy ngay" | Không gửi mã, không chờ cảm biến, không cho băng tải chạy lại. | Không gửi mã, không chờ cảm biến, không gửi CONVON. | gọn |
| 20 | Hộp xác nhận chạy (thân) | {…} Gripper phải TRỐNG: app mở gripper ngay sau khi xác nhận. List "{…}": {…} Tốc độ: {…} Chạy? | {…} Gripper sẽ MỞ ngay. List "{…}" · {…}. Chạy? | gọn |

## Quy trình

| # | Chỗ | Cũ | Mới | Loại |
|---|---|---|---|---|
| 21 | Dòng cảnh báo cố định | App không biết vật cản, hãy giữ E-STOP trong tầm tay. | Giữ E-STOP trong tầm tay. | gọn (an toàn) |
| 22 | Khay: chú thích cố định | Dạy ô bằng vật vừa kẹp từ khuôn, hạ tới khi vật vừa chạm khay. | — (đưa vào tooltip nút "Dạy ô") | tooltip |
| 23 | Xác nhận "Đi tới điểm" | Robot sẽ MoveJoint tới "{…}" ({…}°/s), đường đi cong. {…} Chạy? | MoveJoint tới "{…}" ({…}°/s)? | gọn |
| 24 | Xác nhận dạy ô | {…} Robot phải đang ở ĐÚNG độ cao kẹp/thả trong ô. Robot sẽ NÂNG THẲNG {…} mm ({…} mm/s) rồi lưu. Gripper không đóng mở: đang kẹp vật thì vật đi theo. {…} Chạy? | {…} Robot đang ở đúng độ cao kẹp? Robot nâng thẳng {…} mm rồi lưu. Chạy? | gọn |
| 25 | Xác nhận "Thử đặt/lấy" | Robot sẽ tới trên ô ({…}°/s), hạ thẳng tới {…} rồi nâng thẳng ({…} mm/s). Gripper không đóng mở. Ô nên để trống, gripper mở và không cầm vật. {…} Chạy? | Tới trên ô, hạ tới {…}, nâng lên. Gripper không động. Chạy? | gọn |
| 26 | Xác nhận dạy kiểu kẹp khay | Kiểu kẹp khi lấy từ khay (Nhập) ở ô {…}: Z lấy = Z đặt {…} mm ({…} so với kiểu kẹp Xuất). Không chạy robot, chỉ lưu con số này.{…} Lưu? | Ô {…}: Z lấy = Z đặt {…} mm. Lưu?{…} | gọn |
| 27 | Xoá ô | Xóa ô {…} khỏi khay? Mọi list đều dùng chung khay này. | Xóa ô {…} (dùng chung cho mọi list)? | gọn |
| 28 | Xoá list | Xóa list "{…}"? File được chuyển vào thư mục deleted. | Xóa list "{…}"? | gọn |

## Thủ công

| # | Chỗ | Cũ | Mới | Loại |
|---|---|---|---|---|
| 29 | Dòng cảnh báo cố định | Robot đã chạy thì app không dừng giữa chừng được, hãy giữ E-STOP trong tầm tay. | Giữ E-STOP trong tầm tay. | gọn (an toàn) |
| 30 | Về HOME (tooltip) | MoveJoint về HOME với tốc độ MoveJoint ở tab Vận hành. | — | bỏ |
| 31 | Gripper (tooltip) | Lệnh gripper xong không đồng nghĩa đã kẹp được vật. | — | bỏ |
| 32 | Đi tới (2 dòng chú thích) | MoveJoint không đi đường thẳng và không tránh va chạm. / App không biết vật cản trên đường đi. | MoveJoint đi cong, không tránh va chạm. | gọn |

## MQTT

| # | Chỗ | Cũ | Mới | Loại |
|---|---|---|---|---|
| 33 | Áp dụng (tooltip) | Không dùng + hoặc #, không dùng topic {…}/…; tin hoàn tất phải khác tin kích hoạt. | — | bỏ (lỗi đã báo khi bấm) |
| 34 | Mặc định (tooltip) | Điền lại MASTER = CONVOFF / MASTER = CONVON (chưa lưu) | — | bỏ |
| 35 | Lệnh từ xa (tooltip) | Nhận trên {…}/command. Lệnh status và abort luôn được nhận. | Topic {…}/command | gọn |
| 36 | Sau "Mặc định" | Đã điền giá trị mặc định. Nhấn "Áp dụng & lưu" để dùng. | Đã điền mặc định, chưa lưu. | gọn |
| 37 | Xác nhận đổi luồng | Luồng mới: Nhận … Gửi … Từ lần EXPORT/IMPORT tiếp theo robot sẽ chờ tin nhận ở trên. | Nhận … / Gửi … — Lưu? | gọn |
| 38 | Mã hàng: kho tự gửi | Kho tự gửi mã: phải bấm nút chạy TRƯỚC khi kho gửi mã. Chưa lưu. | Kho tự gửi mã: bấm chạy trước khi kho gửi. Chưa lưu. | gọn |

## Camera gắp

| # | Chỗ | Cũ | Mới | Loại |
|---|---|---|---|---|
| 39 | Hiệu chuẩn một lượt: đoạn đầu thẻ | Dùng tư thế chụp của hiệu chuẩn vật hiện có. Điểm gắp, ảnh chuẩn và tỉ lệ của vật và khuôn đo trong cùng một lượt. | — | bỏ |
| 40–46 | Hiệu chuẩn một lượt: chú thích 7 bước (hiện cố định dưới mỗi nút) | vd "Vật nằm trong khuôn: đóng gripper để vật tự định tâm theo ngón (lệnh đóng gripper bình thường)." | chuyển thành tooltip của từng nút, ≤ 60 ký tự, vd "Đóng gripper để vật tự định tâm." | tooltip |
| 47 | Xác nhận đóng gripper | Vật đã nằm trong khuôn, ngón gripper bao quanh vật? Gripper sẽ ĐÓNG (vật tự định tâm). App ghi nhận 'có thể đang cầm vật'. Đóng? | Vật trong khuôn, ngón bao quanh vật? Đóng gripper? | gọn |
| 48 | Xác nhận về tư thế chụp | Robot sẽ nhấc THẲNG lên rồi MoveJoint về tư thế chụp, chụp 15 ảnh. Vật vẫn nằm trong khuôn, gripper đã mở. Không đụng gripper. Giữ E-stop trong tầm tay. Chạy? | Nhấc thẳng lên, về tư thế chụp, chụp 15 ảnh. Gripper đã mở? Chạy? | gọn |
| 49 | Xác nhận đo tỉ lệ (một lượt) | Robot sẽ MoveLinear ở độ cao chụp, đi và về: {…} mm (~{…} s), chụp ở mỗi điểm. Vật và khuôn phải nằm yên. Giữ E-stop trong tầm tay. Chạy? | Dịch {…} mm ở độ cao chụp (~{…} s). Chạy? | gọn |
| 50 | Xác nhận chụp khuôn rỗng | Đã LẤY VẬT RA và khuôn KHÔNG bị xê dịch? Robot không chạy, chỉ chụp. Chụp? | Đã lấy vật ra, khuôn không xê dịch? Chụp? | gọn |
| 51 | Xác nhận lưu (một lượt) | Ghi đè CẢ HAI hiệu chuẩn (vật và khuôn); file cũ được sao lưu. Cả hai sẽ CHƯA KIỂM CHỨNG: chạy thử từng cái rồi bấm xác nhận. Lưu? | Ghi đè hiệu chuẩn vật và khuôn (có sao lưu)? | gọn |
| 52 | Xác nhận về tư thế chụp (tab) | Robot sẽ MoveJoint thẳng tới tư thế chụp ({…}°/s) rồi DỪNG. Không chụp ảnh, không đụng gripper. Đường đi không được kiểm tra va chạm: nếu tay đang ở sát vật, khuôn hay khay, nâng lên trước. Giữ E-stop trong tầm tay; DỪNG TÁC VỤ không dừng được đoạn đang chạy. Đi? | MoveJoint tới tư thế chụp ({…}°/s). Tay đang sát vật/khuôn/khay thì nâng lên trước. Đi? | gọn |
| 53 | Nút tư thế chụp (tooltip) | Chỉ MoveJoint tới tư thế chụp rồi dừng: không chụp, không đụng gripper. | — | bỏ |
| 54 | Xác nhận chạy thử gắp | Robot sẽ tự di chuyển: 1. MoveJoint về tư thế chụp 2. Đo đĩa, dịch ngang và chụp kiểm tra 3. Chéo xuống điểm tiếp cận, hạ thẳng xuống điểm gắp và DỪNG. + Lưu ý: gripper KHÔNG tự đóng. Giữ E-stop… Chạy? | Về tư thế chụp → đo → hạ xuống điểm gắp và DỪNG (gripper không đóng). Chạy? | gọn |
| 55 | Xác nhận đồng tâm | Bạn đã nhìn thấy gripper ĐỒNG TÂM với {…} ở lần chạy vừa rồi? Hiệu chuẩn sẽ được đánh dấu ĐÃ KIỂM CHỨNG (file cũ được sao lưu). | Gripper đồng tâm với {…}? Đánh dấu ĐÃ KIỂM CHỨNG? | gọn |
| 56 | Hiệu chỉnh riêng: 3 xác nhận dài (chụp chuẩn, về chụp khuôn, đo tỉ lệ) | "Robot sẽ tự di chuyển: 1. MoveLinear thẳng lên … 2. MoveJoint … 3. Chụp 15 khung … Giữ E-stop trong tầm tay. Chạy?" | 1 dòng mỗi cái, vd "Nhấc lên, về tư thế chụp, chụp 15 khung. Chạy?" | gọn |
| 57 | Hiệu chỉnh riêng: lưu | Ghi hiệu chuẩn mới (file cũ được sao lưu). Sau khi lưu, hiệu chuẩn ở trạng thái CHƯA KIỂM CHỨNG cho tới khi bạn chạy một lần nút chạy thử ở đầu tab này và xác nhận gripper đồng tâm. Lưu? | Ghi hiệu chuẩn mới (có sao lưu, CHƯA KIỂM CHỨNG)? | gọn |
| 58 | Độ cao thả Nhập: chú thích thẻ | Vật cầm theo kiểu kẹp khay thò xuống khác kiểu kẹp Xuất: dạy Z chạm đáy và Z thả riêng cho Nhập. | — | bỏ |
| 59 | Độ cao thả Nhập: xác nhận thử | Robot đang ở HOME. Chuỗi cố định, không gửi MQTT: 1. Mở gripper 2. Camera tìm khuôn RỖNG 3. Lấy vật ở ô {…} … 4. Tới trên khuôn, hạ tới Z {…} … rồi DỪNG, VẪN CẦM VẬT. Sau đó dùng Hạ/Nâng 1 mm. Giữ E-stop trong tầm tay. Chạy? | Lấy vật ở ô {…}, tới trên khuôn rỗng, hạ tới Z {…} rồi DỪNG (vẫn cầm vật). Chạy? | gọn |
| 60 | Độ cao thả Nhập: Hạ/Nâng 1 mm | Mỗi lần bấm, robot hạ hoặc nâng {…} mm ({…} mm/s), trong khoảng dự đoán − 5 mm tới Z tiếp cận. App không cảm nhận được vật chạm hay kẹt: nhìn kỹ, giữ E-stop trong tầm tay. Chạy? | Hạ/nâng {…} mm. App không biết vật chạm hay kẹt, nhìn kỹ. Chạy? | gọn |

## Kiểm tra hiệu chuẩn

| # | Chỗ | Cũ | Mới | Loại |
|---|---|---|---|---|
| 61 | Chú thích thẻ | Không ghi đè hiệu chuẩn. Mỗi lần kiểm tra được lưu vào nhật ký. | — | bỏ |
| 62–64 | Chú thích 3 nút (Tại chỗ / Tỉ lệ / Lặp lại) | vd "Robot đứng ở tư thế chụp: chỉ chụp 15 ảnh, không chạy." | chuyển thành tooltip | tooltip |
| 65 | Dải so sánh (chưa có ảnh) | Bấm 'Tại chỗ' để có ảnh hiện tại. Đỏ = lúc hiệu chuẩn, xanh = bây giờ. | Bấm Tại chỗ để so sánh. | gọn |
| 66 | Dải so sánh (kết quả) | {…} · nền lệch {…} mm (dx {…} px, dy {…} px), khớp {…} (ngưỡng ≤ {…} mm, ≥ {…}) · {…}. Đỏ = lúc hiệu chuẩn, xanh = bây giờ, xám = trùng nhau. | {…} · nền lệch {…} mm, khớp {…} · {…} (đỏ = cũ, xanh = nay) | gọn |
| 67 | Xác nhận Tỉ lệ | Robot đang ở tư thế chụp. Robot sẽ MoveLinear +{…} mm X, về, +{…} mm Y, về (ở độ cao chụp, chậm), chụp ở mỗi điểm. {…} phải nằm yên dưới camera. Không đụng gripper, không ghi hiệu chuẩn. Giữ E-stop trong tầm tay. Chạy? | Dịch +{…} X, +{…} Y rồi về, chụp mỗi điểm. Chạy? | gọn |
| 68 | Xác nhận Lặp lại | Robot sẽ chạy {…} lần: MoveJoint về HOME rồi MoveJoint về tư thế chụp, chụp mỗi lần. Đường đi không được kiểm tra va chạm: để trống vùng giữa HOME và tư thế chụp. Không đụng gripper, không ghi hiệu chuẩn. Giữ E-stop trong tầm tay. Chạy? | {…} lần HOME ↔ tư thế chụp. Để trống đường đi. Chạy? | gọn |
| 69 | Lịch sử (tooltip + chú thích) | Pixel = pixel chuẩn …; KC = đã kiểm chứng; Nền = … / ● = đang dùng. Nền = … | Chỉ giữ tooltip trên tiêu đề cột | gọn |
| 70 | Hộp "Phương pháp" | (đoạn 5 ý, công thức) | giữ nguyên chữ, **thu gọn mặc định** (bấm để mở) | thu gọn |

## Động học

| # | Chỗ | Cũ | Mới | Loại |
|---|---|---|---|---|
| 71 | Hướng dẫn ghi tư thế | Di chuyển robot bằng Teach Pendant tới một tư thế mới, buông tay để robot đứng yên, rồi bấm "Ghi tư thế". Ứng dụng chỉ đọc … Nên ghi khoảng 10 tư thế … python3 scripts/validate_kinematics.py <thư mục ghi> | Jog bằng Teach Pendant, để robot đứng yên rồi bấm Ghi tư thế (~10 tư thế). | gọn |
| 72 | 5 dòng ghi chú bảng DH | Quy ước DH chuẩn … / Giá trị danh nghĩa … / Mặt bích nằm ở khung 7 … / Góc 0 … chưa xác minh. / Chỉ hiển thị … | 1 dòng: "DH danh nghĩa, chưa hiệu chuẩn; mặt bích = khung 7, chưa gồm dụng cụ." | gọn |

## Giữ nguyên (không liệt kê từng dòng)

- Thông báo lỗi và lý do từ chối (khoảng 150 câu trong `application/`, `processes/`, `tasks/`): chúng nói vì sao và cách xử lý.
- Dòng tiến trình "… xong; tiếp: …" của các bước hiệu chuẩn.
- Câu xác nhận "Bạn đã nhìn thấy gripper KHÔNG cầm vật nào? … nếu còn vật, vật sẽ rơi." (an toàn).
- Thông báo Preflight, nhãn trạng thái, số đo.

# Xưởng tính năng CVAT · Cá nhân Nguyễn Hồng Sơn (2A202603098)

Chỉ ghi số tổng hợp từ `data/sequence_01..04` (không động tới `sequence_05`, không dán ảnh hay nhãn gốc).

## Nhật ký chỗ đau khi dùng CVAT (bản Community ≥ v2.84)

| # | Đang làm gì | Tốn bao nhiêu (click / giây / frame phải lướt) | Mong CVAT làm gì | Bản trả phí có chưa? |
| --- | --- | --- | --- | --- |
| 1 | Tìm frame bắt đầu lệch calibration giữa 3 camera × 20 frame | Phải lướt 20 frame × 3 góc nhìn = 60 khung ảnh/sequence (~120–180 giây, tốn quỹ mở ảnh nếu xem mò) | Hiển thị thanh "Đèn tín hiệu camera" (xanh/vàng/đỏ theo độ lệch hình chiếu) ngay trên timeline | Không (bản Enterprise có Quality Analytics nhưng không có heatmap hình chiếu 3D→2D đa camera) |
| 2 | Phân biệt camera lệch góc (calibration) hay lệch đồng bộ thời gian | Phải tự so bằng mắt nhiều xe đỗ và xe chạy rồi đổi sang script ngoài tính hồi quy (~90 giây/camera) | Tự tách xe đỗ/xe chạy, ước lượng góc xoay bù (°) hoặc độ trễ Δt (ms) ngay trong panel thông tin camera | Không |
| 3 | Kiểm tra kích thước trôi, lật hướng 180°, và box ma không có điểm LiDAR | Phải xoay camera 3D từng frame để đếm điểm LiDAR và kiểm mũi tên yaw (~15–20 click/track) | Cảnh báo tức thời khi số điểm LiDAR = 0, kích thước lệch cụm điểm LiDAR > 0.8 m, hoặc yaw nhảy 180° kèm nút 1-click sửa | Không (kiểm tra vật lý/LiDAR chưa có ở cả bản Enterprise) |
| 4 | Lập lịch xác nhận 15 cờ trong quỹ giới hạn 30 lượt mở ảnh | Xem rời rạc 1 cờ = 1 lượt tốn 15 lượt trên seq 01–04, dễ đụng trần 3 lượt/track | Gom nhóm các cờ nhìn thấy cùng 1 khung `(seq, frame, cam)` để gợi ý thứ tự mở ảnh ít lượt nhất | Không |

## Thẻ 1 · Đèn tín hiệu Camera + Bác sĩ Xe đỗ/Xe chạy & Tự hiệu chỉnh góc/độ trễ

| Mục | Nội dung |
| --- | --- |
| Nguồn | Lỗi thật + chỗ đau số 1 và số 2 trong nhật ký |
| Lỗi thật hoặc chỗ đau hôm nay | `seq01 · cam03 · f08–19`: độ lệch nhảy bậc từ `1.4 px` lên `18.7 px` (xe đỗ) và `20.5 px` (xe chạy), xoay `0.90°`; `seq03 · cam05 · f00–19`: xe đỗ khớp `2.08 px` nhưng xe chạy lệch `9.59 px`, hệ số dốc `a = +1.98 px/(m/s)`, độ trễ `|Δt| ≈ 242 ms` |
| Họ lỗi | Calibration (`SNS`) & Đồng bộ thời gian (`SNS`/`PRC`) |
| Người gán nhãn đang khổ ở đâu | Khi thấy hộp chiếu lệch trên ảnh camera trong CVAT, người gán nhãn dễ sửa nhầm cuboid 3D hoặc phải lướt hàng chục frame để đoán lệch bắt đầu từ đâu và do xoay camera hay trễ thời gian. |
| Hành vi mong muốn trong CVAT | Khi mở task 3D có sidecar calibration, CVAT hiển thị lưới màu xanh/vàng/đỏ theo `frame × camera` và một nhãn chẩn đoán tự động (lệch góc bao nhiêu độ trên xe đỗ hay lệch bao nhiêu ms trên xe chạy), để người gán nhãn dừng sửa nhãn và chuyển đúng ticket cho đội cảm biến. |
| CVAT hiện có | Từ v2.84.0 đã chiếu được cuboid 3D lên ảnh ngữ cảnh (`cvat-image-meta`), nhưng chỉ hiển thị trực quan từng frame một. |
| Còn thiếu | Chưa có biểu đồ độ lệch hình chiếu theo thời gian, chưa hỗ trợ chẩn đoán đa camera tự động ([cvat#11396](https://github.com/cvat-ai/cvat/issues/11396), [cvat#5227](https://github.com/cvat-ai/cvat/issues/5227)). |
| Tier | ⭐⭐⭐ (ghép Đèn tín hiệu ⭐ + Bác sĩ xe đỗ/xe chạy ⭐⭐ + Tự hiệu chỉnh góc & Ước lượng độ trễ ⭐⭐⭐) |

## Thẻ 2 · Khóa kích thước theo cụm điểm LiDAR, Chống lật hướng & Máy dò bóng ma

| Mục | Nội dung |
| --- | --- |
| Nguồn | Lỗi thật + chỗ đau số 3 trong nhật ký |
| Lỗi thật hoặc chỗ đau hôm nay | `seq01 · T3 · f10–19`: `l` trôi `+25%` (`4.35 → 5.44 m`) dù cụm điểm LiDAR dài `4.35 m`; `seq03 · T2 · f06–09`: `yaw` nhảy `180°`; `seq04 · T5 · f00–19`: box `l = 9.50 m` trong khi LiDAR chỉ dài `4.77 m`; `seq04 · T90 · f04–11`: `0` điểm LiDAR suốt 8 frame (`IoU 2D–3D = 0.04`) |
| Họ lỗi | Size drift / Size plausible / Yaw flip / Ghost (`LBL`/`MDL`) |
| Người gán nhãn đang khổ ở đâu | Khi nội suy track 3D qua 20 frame, một thao tác kéo nhầm chiều dài, xoay ngược đầu xe hoặc hộp pre-label rỗng nằm ở rìa cảnh rất khó nhìn ra nếu không xoay 3D kiểm từng frame. |
| Hành vi mong muốn trong CVAT | Khi người gán nhãn kéo hoặc nội suy cuboid 3D, CVAT tự động tính số điểm LiDAR trong box, so chiều dài cụm điểm với kích thước box và kiểm tra bước nhảy `yaw > 120°`, để cảnh báo ngay và gợi ý nút "Khóa kích thước / Lật lại 180° / Xóa box rỗng". |
| CVAT hiện có | Nội suy tuyến tính cuboid 3D giữa các keyframe trong Standard 3D workspace. |
| Còn thiếu | Chưa có ràng buộc vật lý/điểm hỗ trợ LiDAR thời gian thực (ngay cả bản trả phí cũng chưa có kiểm tra vật lý 3D) và chưa kết hợp đối chiếu 2D–3D ([cvat#6417](https://github.com/cvat-ai/cvat/issues/6417)). |
| Tier | ⭐⭐ (ghép Khóa kích thước ⭐ + Chống lật hướng ⭐ + Máy dò bóng ma ⭐⭐) |

## Thẻ 3 · Bộ định tuyến lượt mở ảnh tối ưu (Set-Cover CVAT View Router)

| Mục | Nội dung |
| --- | --- |
| Nguồn | Chỗ đau số 4 trong nhật ký (ngân sách 30 lượt mở ảnh, ≤ 3 lượt/track) |
| Lỗi thật hoặc chỗ đau hôm nay | Trên `seq 01–04` có 15 cờ từ 11 luật trên tổng `240` khung camera (`4 seq × 20 frame × 3 cam`); nếu mở rời từng cờ mất `15` lượt (mất 50% quỹ trước cả khi kiểm hold-out `seq05`). |
| Họ lỗi | Thao tác QC / tối ưu hóa ngân sách mắt người |
| Người gán nhãn đang khổ ở đâu | Người duyệt QC phải mở lặp lại nhiều khung ảnh gần nhau để kiểm các cờ khác nhau dù một khung ảnh đã nhìn thấy đồng thời nhiều cờ. |
| Hành vi mong muốn trong CVAT | Khi nhập tệp cờ auto-QC, CVAT chạy thuật toán phủ tập (Greedy Set-Cover) và tạo danh sách phát (review queue) các cặp `(frame, camera)` ít nhất phủ đủ 100% cờ, để reviewer kiểm xong toàn bộ lỗi với ít lượt mở ảnh nhất. |
| CVAT hiện có | Chức năng lọc frame thủ công và tab Issues (nhưng tab Issues ở v2.85.0 chỉ hiện trên job ảnh 2D, chưa hiện trong workspace 3D). |
| Còn thiếu | Chưa có hàng đợi duyệt (Review Queue) tối ưu theo mức độ bao phủ đa cờ cho task 3D. |
| Tier | ⭐⭐ (Bộ định tuyến lượt mở ảnh tối ưu) |

---

## Tính năng đã làm thật: Ghép cả 3 thẻ thành **Fusion Audit Cockpit** (`ket-qua/tinh-nang/fusion_audit_cockpit.py`)

**Chạy lại (1 dòng lệnh từ gốc repo, chỉ chạy trên `sequence_01..04`):**

```bash
python ket-qua/tinh-nang/fusion_audit_cockpit.py --data data --flags-dir ket-qua --out ket-qua/tinh-nang/cockpit_report.html
```

**Đầu ra:**
- In tóm tắt chẩn đoán và lịch mở ảnh tối ưu ngay trên terminal.
- Xuất trang HTML tĩnh tự chứa [ket-qua/tinh-nang/cockpit_report.html](ket-qua/tinh-nang/cockpit_report.html) (mở bằng bất kỳ trình duyệt nào, không nhúng ảnh camera):
  1. Bảng Đèn tín hiệu Camera (`frame × camera`) tô xanh/vàng/đỏ kèm chẩn đoán góc bù tự động (`seq01 cam03`: góc bù **`-0.90°`** kéo độ lệch xe đỗ từ **`18.7 px` → `2.2 px`**) và độ trễ đồng bộ (`seq03 cam05`: **`a = +1.98 px/(m/s)`**, **`|Δt| ≈ 242 ms`**).
  2. Bảng đề xuất sửa tự động cho từng track lỗi (`seq01 T3 → khóa l = 4.35 m`, `seq03 T2 → bù 180° giữ yaw = -180°`, `seq03 T4/T6 → đổi lại ID từ f12`, `seq04 T5 → khóa l = 4.77 m`, `seq04 T90 → xóa ghost f4–11`).
  3. Bảng Bộ định tuyến lượt mở ảnh tối ưu phủ `15/15` cờ.

**Số đo trước / sau (có mẫu số, trên `sequence_01..04`):**

| Sequence | Trước (cách duyệt thủ công / 1 cờ = 1 lượt) | Sau (có Fusion Audit Cockpit) | Ghi chú |
| --- | --- | --- | --- |
| `01` | 60 khung camera (hoặc 4 lượt cho 4 cờ); độ lệch `cam03` f8–19 = `18.7 px` | **1 lượt** phủ `4/4` cờ; quét góc bù `-0.90°` hạ lệch `18.7 → 2.2 px` | Giảm 75% lượt cờ; định lượng chính xác lỗi góc `0.90°` |
| `02` | 60 khung camera cần lướt để chắc chắn sạch | **0 lượt** bắt buộc (60/60 ô xanh `≤ 4.1 px`, 0 đề xuất sửa) | Xác nhận nhanh sequence sạch không tốn lượt mở ảnh |
| `03` | 60 khung camera (hoặc 7 lượt cho 7 cờ); luật cũ `moving_only` chỉ thấy `10/20` frame | **3 lượt** phủ `7/7` cờ; ước lượng `|Δt| = 242 ms` trên trọn `20/20` frame | Giảm 57% lượt cờ; gấp đôi độ phủ frame đồng bộ |
| `04` | 60 khung camera (hoặc 4 lượt cho 4 cờ) | **2 lượt** phủ `4/4` cờ; tự gợi ý `l = 4.77 m` (T5) và xóa ghost (T90) | Giảm 50% lượt cờ; tách rõ box quá khổ vs xe tải |
| **Tổng (01–04)** | **240 khung camera / 15 lượt rời cho 15 cờ (`1.00 cờ/lượt`)** | **6 lượt tối ưu phủ `15/15` cờ (`2.50 cờ/lượt`)** | **Giảm 60.0% lượt mở cờ (6/15) và 97.5% khung camera (6/240)** |

**Giới hạn đã biết:**
- Hàm quét góc `scan_yaw_correction()` chỉ quét 1 trục yaw (quanh trục đứng camera), chưa xử lý đồng thời sai lệch pitch/roll hoặc méo ống kính ở sát mép ảnh.
- Ước lượng `|Δt|` dựa vào `detections_2d.json` (bản mô phỏng nhiễu ~1 px); trên detector 2D thật ngoài thực tế có thể nhiễu hơn khi xe bị che khuất một phần.
- Thuật toán phủ tập chọn điểm tối ưu toán học (6 lượt); khi kiểm thực tế vẫn nên thêm 2–4 lượt đối chứng (ví dụ frame trước bước nhảy `seq01 f07 cam03` và frame sau đổi ID `seq03 f12`) để đảm bảo bằng chứng đối chiếu hai đầu.

**Dùng AI?** Có: dùng trợ lý AI chỉ trên mã nguồn Python và số liệu CSV/JSON/PCD (không đưa ảnh camera vào); đã tự chạy lại script trên `data/sequence_01..04`, đối chiếu chéo góc bù `-0.90°` với ma trận `calib_log.json` (`0.900°`), và kiểm tra `cockpit_report.html` bằng trình duyệt cục bộ.

**Tốn lượt mở ảnh?** Không (`0` lượt — toàn bộ báo cáo HTML sinh từ hình chiếu số học và point cloud, không mở hay nhúng ảnh camera).

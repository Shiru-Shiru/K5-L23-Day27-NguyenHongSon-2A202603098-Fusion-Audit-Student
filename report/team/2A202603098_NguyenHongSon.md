# Báo cáo cá nhân — NguyenHongSon-2A202603098

## 1. Thông tin thành viên

- Họ tên: Nguyễn Hồng Sơn
- MSSV: 2A202603098
- Email: 0917077890son@gmail.com
- Bí danh & vai trò trong nhóm: `P1` — Thực hiện cá nhân, kiêm toàn bộ 5 vai (Trưởng guideline, Người chạy lệnh, Trưởng nhật ký, Trưởng QC, Điều phối)

## 2. Phần việc phụ trách và đóng góp cụ thể

- Ngưỡng đã đề xuất và con số làm căn cứ:
  - Giữ nguyên `calib_deg: 0.5` theo tiêu chí lô (`≈ 9 px` tại tâm ảnh với `fx = 1000 px`).
  - Hạ `v_max_car_ms` từ `50` xuống `35 m/s` vì 39/41 track thường trên `seq 01–04` có tốc độ bước lớn nhất chỉ `14.07 m/s`, còn 2 track đổi ID (`seq03:T4, T6`) vọt lên `84.45 m/s` — ngưỡng `35 m/s` vừa sạch 0 cờ sai trên `seq02` vừa bắt được ID swap ở cự ly gần (`≥ 3.5 m`) trên hold-out.
  - Chọn `moving_px: 5.5` và `calib_min_frames: 3` vì trên 11/12 camera sạch (kể cả `seq02`), `max(moving-static)` đơn khung chỉ `4.48 px` (`0` frame `> 5.0 px`), còn `seq03 cam05` đạt `6.5–13.8 px` (trung vị `9.7 px`).
  - Viết thêm 5 luật Nhánh C trong `scripts/fusion_checks_l2.py` (`calib_cusum`, `sync_regression`, `lidar_span_mismatch`, `iou_2d_3d_drop`, `physics_continuity`), đạt 0 cờ sai trên `seq02` sạch.
- Một cờ đã xem trên CVAT (seq / frame / track / camera, đúng hay sai, vì sao): `sequence_01 / frame 8 / Track 4 / cam03` (`calib_step` & `calib_cusum`): **đúng** — so với frame 7 ôm khít, sang frame 8 toàn bộ hình chiếu cuboid trên `cam03` dịch hẳn sang phải (~19–24 px) ở cả xe đỗ `T4` lẫn xe chạy trong khi `cam01`/`cam05` vẫn khớp, xác nhận lỗi calibration `SNS`. Tổng cộng đã xác nhận mắt đủ **`21/21` cờ** (15 cờ trên `seq01–04` + 6 cờ hold-out `seq05`: `cam01 f12` lệch trái `13 px` và `T3↔T8 f14→15` tráo ID) chỉ với **`13/30` lượt CVAT**.
- Một lần đổi ý khi thấy số liệu mới: Ban đầu dự định dùng luật gia tốc vật lý `a > 10 m/s²` và luật chồng lấn BEV cho Nhánh C; nhưng khi đo trên `sequence_02` sạch thấy nhiễu vị trí nhỏ ở `dt = 0.1 s` gây gia tốc đến `25.8 m/s²` và hai xe chạy `T7`/`T9` có lúc đi sát `1.28 m` → đã đổi sang ngưỡng gia tốc `80 m/s²` và bổ sung luật `lidar_span_mismatch` (độ hở tối đa trên xe sạch = `0.00 m`) để tránh cờ sai. Ngoài ra, trên `seq03 cam05`, luật `moving_only` chỉ báo `f0–9` nên ban đầu tưởng lỗi hết ở f9, nhưng khi ước lượng `|Δt| = px / v_img` thì phát hiện độ trễ `~242 ms` thực chất kéo dài suốt cả `f0–19` (chỉ giảm pixel do xe đi xa dần).
- Dấu hiệu tin nhất để phân biệt calibration và đồng bộ: So sánh đồng thời xe đỗ và xe chạy kết hợp hồi quy `residual = a × speed + b`: calibration làm **cả xe đỗ lẫn xe chạy lệch nhảy bậc giống nhau** (`seq01 cam03 f8–19`: xe đỗ `18.71 px`, xe chạy `20.53 px`, `a ≈ 0`, `b` nhảy từ `1.86` lên `20.70 px`, `CUSUM = f8`), còn đồng bộ thời gian **xe đỗ vẫn khớp** nhưng **xe chạy lệch tỷ lệ thuận tốc độ** (`seq03 cam05`: xe đỗ `2.08 px`, xe chạy `9.59 px`, `a = +1.981 px/(m/s)`, `b = 1.28 px`, `|Δt| ≈ 242 ms`).

## 3. Bằng chứng

- Toàn bộ hồ sơ kỹ thuật tự phụ trách trong `ket-qua/`: `track_health_01..04.csv`, `thresholds.yaml`, `flags_01..04.csv`, `flags_holdout.csv`, `audit_log.csv` (`13/30` lượt), `check_report.md`, `qc6.csv` (15 dòng), `decision.md`, `present.pdf` (6 slide), `cvat_features.md`, `tinh-nang/fusion_audit_cockpit.py`, `tinh-nang/cockpit_report.html`, và 5 luật mở rộng trong `scripts/fusion_checks_l2.py`.

## 4. Exit ticket (3 câu)

1. **Xe đỗ khớp ảnh nhưng xe chạy lệch 10 px. Lỗi nhiều khả năng ở đâu, mã nguyên nhân gì?**
   - Trả lời: Lỗi nhiều khả năng là **lệch đồng bộ thời gian (time-sync offset)** giữa camera và LiDAR/nhãn. Vì xe đỗ có vận tốc `v ≈ 0` nên dù thời điểm chụp ảnh lệch `Δt` so với frame LiDAR thì vị trí vật vẫn không đổi nên hình chiếu vẫn khớp; ngược lại, xe đang chạy đã di chuyển thêm quãng đường `v · Δt` trong khoảng trễ đó nên cuboid chiếu trượt khỏi thân xe theo phương chuyển động. Mã nguyên nhân gốc là **`SNS`** (lỗi đồng bộ từ hệ cảm biến/trigger) hoặc **`PRC`** (lỗi ghép timestamp trong pipeline xử lý dữ liệu).
2. **Vì sao phải khóa ngưỡng trước khi chạy sequence 05?**
   - Trả lời: `sequence_05` là tập kiểm tra độc lập (**hold-out**) dùng để đo khả năng tổng quát hóa thật sự của bộ ngưỡng và bộ luật trên dữ liệu chưa từng thấy. Nếu xem kết quả `sequence_05` rồi mới chỉnh lại ngưỡng sẽ gây **rò rỉ dữ liệu / quá khớp (data leakage / overfitting)** — con số precision/recall lúc đó bị làm đẹp giả tạo và không phản ánh hiệu năng thật khi triển khai bộ QC lên các lô dữ liệu mới ngoài thực tế. Khóa bằng `git tag lock-d27` giúp chứng minh mốc ngưỡng cố định trước khi nhận `sequence_05`.
3. **Cờ `implied_speed` báo 80 m/s ở một xe con. Hai nguyên nhân có thể, và một lượt mở ảnh để phân biệt.**
   - Trả lời:
     - **Hai nguyên nhân có thể:** (1) **Đổi ID (ID swap)** giữa hai xe ở 2 vị trí cách nhau `~8 m` giữa hai frame liền nhau (`8 m / 0.1 s = 80 m/s`, giống trường hợp `seq03 T4 ↔ T6` ở `f11→12`, mã `LBL`), hoặc (2) **Hộp bị nhảy/gán sai vị trí (hoặc nối track qua khoảng mất dữ liệu / box ma)** làm tâm cuboid của cùng một `track_id` bật sang vị trí trống/sai vật (mã `LBL` hoặc `PRC`).
     - **Một lượt mở ảnh để phân biệt:** Mở **frame xảy ra cú nhảy** (`frame_to`, nơi cuboid mới vừa dịch chuyển) trên camera nhìn rõ cả hai vị trí cũ–mới. Nếu thấy cuboid vẫn ôm khít một chiếc xe thật thứ hai (và chiếc xe cũ vừa đổi sang `track_id` khác) → **ID swap**; nếu thấy cuboid nằm lệch khỏi thân xe hoặc trôi sang vùng không có xe/điểm LiDAR (hoặc chiếc xe thật vẫn ở vị trí cũ không có track khác thay thế) → **lỗi đặt box sai vị trí / nối track lỗi**.

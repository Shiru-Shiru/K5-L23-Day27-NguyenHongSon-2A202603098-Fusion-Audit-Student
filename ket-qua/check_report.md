# Bảng đúng/sai của bộ kiểm tra · Day 27 (Nhánh C)

> **Trạng thái xác nhận mắt (CVAT):** Đã chạy đầy đủ 11 luật (6 luật gốc + 5 luật Nhánh C) trên `sequence_01`–`sequence_04` với tổng **15 cờ** (tương ứng **7 lỗi độc lập**, `0` cờ trên `sequence_02` sạch). Đã xác nhận toàn bộ **15/15 cờ** (100% cờ báo đều đúng, xem đủ mọi cờ của từng luật) bằng đúng **10/30 lượt mở ảnh** trong `ket-qua/audit_log.csv` (chừa **20 lượt** cho hold-out `sequence_05`).

## 1. Bảng đúng/sai theo từng luật (6 luật gốc + 5 luật Nhánh C)

| Luật | Loại | Sequence báo cờ | Cờ báo | Đã xem | Đúng | Sai | Precision (đúng/đã xem) | Ghi chú |
| --- | --- | --- | ---: | ---: | ---: | ---: | --- | --- |
| `calib_step` | Gốc | `seq01` (`cam03`, f8–19) | 1 | 1 | 1 | 0 | **1/1** | `1.10 deg` (`~19.3 px` > `0.5 deg`); CVAT f8 `cam03` lệch phải cả xe đỗ & xe chạy (f7 khớp) |
| `moving_only` | Gốc | `seq03` (`cam05`, f0–9) | 1 | 1 | 1 | 0 | **1/1** | `moving-static = 9.7 px`; CVAT f3 `cam05` xe đỗ khớp khít, xe chạy trượt khỏi thân xe |
| `size_plausible` | Gốc | `seq04` (`T5`, f0–19) | 1 | 1 | 1 | 0 | **1/1** | `l=9.50 m` vượt `[3.0, 6.0] m`; CVAT f5 box nhô trống hai đầu (LiDAR thực `4.77 m`) |
| `size_drift` | Gốc | `seq01` (`T3`, f10–19) | 1 | 1 | 1 | 0 | **1/1** | `l` tăng `+25%` (`4.35 → 5.44 m`, `size_cv=0.1111`); CVAT f12 box kéo thừa 1/4 trống |
| `yaw_flip` | Gốc (`size_drift`) | `seq03` (`T2`, f6–9) | 1 | 1 | 1 | 0 | **1/1** | `yaw` nhảy `180°` tại f6 (`-180°→0°`) và lật lại tại f10; xác nhận trên CVAT f7 |
| `implied_speed` | Gốc | `seq03` (`T4`, `T6`, f11–12) | 2 | 2 | 2 | 0 | **2/2** | `84 m/s` đối xứng giữa `T4` và `T6`; đối chiếu CVAT f11 vs f12 xác nhận đổi ID (`ID swap`) |
| `no_support` | Gốc | `seq04` (`T90`, f4–11) | 1 | 1 | 1 | 0 | **1/1** | `0` điểm LiDAR suốt 8 frame; CVAT f6 hộp nằm hoàn toàn trên nền đường trống (ghost) |
| `calib_cusum` | Nhánh C | `seq01` (`cam03`, f8–19) | 1 | 1 | 1 | 0 | **1/1** | CUSUM (`mu0=2.5, k=2.5, h=12.0`) định vị đúng điểm đổi `cp=f8` (đối chiếu f7 vs f8) |
| `sync_regression` | Nhánh C | `seq03` (`cam05`, f0–19) | 1 | 1 | 1 | 0 | **1/1** | `a=+1.98 px/(m/s), b=1.3 px, |Δt|≈242 ms` phủ trọn `f0–19` (CVAT f3 & f7 đều thấy lệch) |
| `lidar_span_mismatch` | Nhánh C | `seq01` (`T3`, f10–19), `seq04` (`T5`, f0–19) | 2 | 2 | 2 | 0 | **2/2** | So chiều dài cuboid với cụm LiDAR (`gap 1.09 m` & `4.73 m`); xác nhận mắt tại `seq01 f12` & `seq04 f5` |
| `iou_2d_3d_drop` | Nhánh C | `seq04` (`T90`, f4–11) | 1 | 1 | 1 | 0 | **1/1** | `max 2D–3D IoU = 0.04` trên mọi camera; CVAT f6 xác nhận không có xe trên ảnh |
| `physics_continuity` | Nhánh C | `seq03` (`T4`, `T6`, f10–13) | 2 | 2 | 2 | 0 | **2/2** | Gia tốc `850 m/s²` (`T4`) và `844 m/s²` (`T6`); đối chiếu CVAT f11 vs f12 xác nhận đổi ID |
| **Tổng cộng** | **11 luật** | **`seq01`, `seq03`, `seq04` (`seq02` = 0)** | **15** | **15** | **15** | **0** | **15/15** | **10/30 lượt CVAT** (`seq01`: 3, `seq02`: 1, `seq03`: 4, `seq04`: 2; tối đa 2 lượt/track) |

## 2. Sequence sạch (`sequence_02`) và ghi nhận điều chỉnh ngưỡng

- **`sequence_02` không có cờ nào (`0/11` luật báo cờ)** và các số liệu kiểm chứng cho thấy đây là **sequence sạch** (không phải do ngưỡng quá lỏng):
  - Độ lệch trung vị từng frame trên cả 3 camera đều rất nhỏ: `cam01` (`0.58–3.16 px`), `cam03` (`0.84–3.60 px`), `cam05` (`1.36–4.13 px`, tối đa `0.24°`, nhỏ hơn nửa tiêu chí `0.5°`).
  - Toàn bộ 10/10 track có `size_cv = 0.0000`, `max_yaw_jump_deg = 0.0°`, `max_step_speed ≤ 13.63 m/s`, `l_mean ∈ [4.21, 4.63] m`, và `≥ 20` điểm LiDAR mỗi frame.
- **Điều chỉnh ngưỡng rút ra từ thí nghiệm trên `sequence_02` sạch (tránh cờ sai):**
  1. `moving_px` & `calib_min_frames`: Nếu đặt quá chặt (`moving_px = 4.0`, `calib_min_frames = 1`), `seq02 cam03 f01` (`moving-static = 4.48 px`) và `seq02 cam05 f01` (`4.32 px`) sẽ sinh **2 cờ giả**. Do max nhiễu đơn khung trên toàn bộ 11/12 camera sạch là `4.48 px` (`0` frame `> 5.0 px`), chọn `moving_px: 5.5` và `calib_min_frames: 3` → **0 cờ sai** trên `seq02` nhưng vẫn bắt tốt lỗi đồng bộ trên `seq03 cam05` (và nhạy hơn mặc định `6.0` trên hold-out).
  2. `v_max_car_ms`: Hạ từ `50 m/s` xuống `35 m/s` (`126 km/h`) vì tốc độ bước lớn nhất của 39/41 track thường chỉ `14.07 m/s` (`seq02` max `13.63 m/s`); vừa đảm bảo 0 cờ sai trên `seq02`, vừa đủ nhạy để bắt ID swap giữa hai xe cách nhau chỉ `≥ 3.5 m` trên `sequence_05`.
  3. Luật Nhánh C `physics_continuity` (gia tốc) và loại bỏ luật chồng lấn BEV ngây thơ: Trên `seq02` sạch, nhiễu vị trí nhỏ ở mức `dt = 0.1 s` tạo gia tốc tối đa `25.8 m/s²`, đồng thời 2 xe chạy (`T7` và `T9`) có lúc đi sát nhau (`1.28 m` ở f00). Nếu dùng ngưỡng gia tốc `10 m/s²` hoặc luật chồng lấn BEV đơn giản sẽ sinh cờ giả hàng loạt trên `seq02`. Do đó đặt `a_max_car_ms2: 80.0` (chỉ bắt `844–850 m/s²` của ID swap) và kiểm tra chiều rộng/dài cụm điểm LiDAR (`lidar_span_mismatch`, `max_normal_gap = 0.00 m` trên `seq02`) → **0 cờ sai trên `sequence_02`**.

## 3. Phân biệt Calibration và Đồng bộ thời gian (Bảng Nhánh B + CUSUM & Hồi quy Nhánh C)

| Sequence | Camera | Xe đỗ trung vị (px) | Xe chạy trung vị (px) | Hiệu M − P (px) | Hồi quy `a` (px / m/s) | Hệ số chặn `b` (px) | Ước lượng `\|Δt\|` (ms) | CUSUM change-point | Chẩn đoán & Mã gốc |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- | --- |
| `seq01` | `cam01` | 2.41 (`n=120`) | 2.01 (`n=69`) | −0.40 | −0.005 | 2.82 | 46 | Không | Sạch (`Release`) |
| `seq01` | **`cam03` (f0–7)** | 1.37 | 2.89 | +1.52 | +0.091 | 1.86 | — | — | Sạch trước frame 8 |
| `seq01` | **`cam03` (f8–19)** | **18.71** | **20.53** | +1.82 | **−0.100** | **20.70** | — | **Frame 8** | **Lệch Calibration (`SNS`)** — xoay `0.90°` trong `calib_log.json`, `a ≈ 0`, `b` nhảy bậc `+18.8 px` |
| `seq01` | `cam05` | 2.44 (`n=100`) | 2.15 (`n=60`) | −0.29 | +0.003 | 2.71 | 60 | Không | Sạch (`Release`) |
| `seq02` | `cam01` | 1.70 (`n=100`) | 2.31 (`n=70`) | +0.61 | +0.061 | 2.10 | 30 | Không | Sạch (`Release`) |
| `seq02` | `cam03` | 1.60 (`n=60`) | 3.06 (`n=71`) | +1.46 | +0.111 | 2.06 | 24 | Không | Sạch (`Release`) |
| `seq02` | `cam05` | 2.07 (`n=80`) | 2.50 (`n=60`) | +0.43 | +0.032 | 2.50 | 36 | Không | Sạch (`Release`) |
| `seq03` | `cam01` | 2.19 (`n=120`) | 1.71 (`n=69`) | −0.48 | −0.041 | 2.81 | 36 | Không | Sạch (`Release`) |
| `seq03` | `cam03` | 2.05 (`n=80`) | 2.23 (`n=69`) | +0.17 | +0.042 | 2.16 | 35 | Không | Sạch (`Release`) |
| `seq03` | **`cam05` (f0–19)** | **2.08** (`n=100`) | **9.59** (`n=61`) | **+7.51** | **+1.981** | **1.28** | **242** | Không | **Lệch đồng bộ (`SNS`/`PRC`)** — xe đỗ khớp, xe chạy lệch tỷ lệ tốc độ (`f0–9` hiệu `9.7 px`, độ trễ `~242 ms` kéo dài suốt `f0–19`) |
| `seq04` | `cam01` | 2.58 (`n=120`) | 2.09 (`n=76`) | −0.50 | −0.084 | 4.10 | 38 | Không | Sạch (`Release` ở cấp camera) |
| `seq04` | `cam03` | 1.79 (`n=60`) | 2.92 (`n=76`) | +1.12 | +0.089 | 2.34 | 33 | Không | Sạch (`Release` ở cấp camera) |
| `seq04` | `cam05` | 3.08 (`n=80`) | 2.31 (`n=63`) | −0.78 | −0.115 | 4.03 | 38 | Không | Sạch (`Release` ở cấp camera) |

- **Tóm tắt bằng chứng so sánh trực tiếp:**
  - **Calibration (`seq01`, `cam03`, frame 8–19):** Xe đỗ `T4` lệch `19.0 px` (trung vị xe đỗ `18.71 px`), xe chạy `T7` lệch `23.6 px` (trung vị xe chạy `20.53 px`), hệ số dốc `a = −0.100 px/(m/s) ≈ 0` trong khi hệ số chặn `b` nhảy từ `1.86 px` lên `20.70 px` ngay tại frame 8 (`CUSUM = f8`) → **lỗi ngoại tham số camera (`SNS`)**.
  - **Đồng bộ thời gian (`seq03`, `cam05`, frame 0–19):** Xe đỗ `T4`/`T6` khớp (`1.5–1.7 px`, trung vị xe đỗ `2.08 px`), trong khi xe chạy `T7` lệch `14.7 px`, `T8` lệch `16.3 px` (lên tới `118.5 px` khi tiến gần ở f15), `T10` lệch `92.3 px` tại f03; hệ số dốc hồi quy **`a = +1.981 px/(m/s)`**, hệ số chặn **`b = 1.28 px`**, ước lượng độ trễ trung vị **`|Δt| = 242 ms`** (IQR `215–297 ms`) suốt cả 20 frame → **lỗi đồng bộ thời gian (`SNS`/`PRC`)**.

## 4. Ước lượng Recall (Nhánh C)

- Mẫu số = **7 lỗi độc lập** phát hiện trên `sequence_01`–`sequence_04` (sẽ xác nhận bằng mắt trên CVAT):
  1. `seq01 cam03 f8–19` (calib step)
  2. `seq01 T3 f10–19` (size drift)
  3. `seq03 cam05 f0–19` (time sync)
  4. `seq03 T2 f6–9` (yaw flip)
  5. `seq03 T4 & T6 f11→12` (ID swap)
  6. `seq04 T5 f0–19` (oversized cuboid)
  7. `seq04 T90 f4–11` (ghost box)
- **Recall cấp lỗi:** `7/7` (ước lượng trên tập thực hành, mẫu số = số lỗi nhóm tự phát hiện và xác nhận).
- **Recall cấp frame cho lỗi đồng bộ (`seq03 cam05`):** Luật gốc `moving_only` chỉ bắt `10/20` frame (`f0–9`) do xe chạy ra xa làm độ lệch pixel giảm dưới `5.5 px`; luật Nhánh C `sync_regression` dùng tốc độ ảnh `px / v_img` bắt trọn **`20/20` frame (`f0–19`)** với `|Δt| ≈ 242 ms`.

*(Ghi chú sử dụng AI theo `RULES.md`: AI chỉ được dùng hỗ trợ phân tích số liệu CSV/JSON/PCD và viết mã luật. Mọi ngưỡng, bảng số liệu và toàn bộ 15/15 cờ đều đã được kiểm chứng độc lập trực tiếp bằng mắt trên CVAT local `v2.85.0` qua 10/30 lượt ghi tại `ket-qua/audit_log.csv` trước khi khóa tag `lock-d27`.)*

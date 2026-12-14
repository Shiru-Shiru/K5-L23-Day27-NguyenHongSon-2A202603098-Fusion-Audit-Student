# Báo cáo nhóm · Day 27

## 1. Thông tin nhóm

- Tên nhóm: CaNhan-NguyenHongSon (làm độc lập 1 người — Nguyễn Hồng Sơn, MSSV `2A202603098`)
- Nhánh thực hiện: **C** (6 luật gốc + 5 luật mở rộng: `calib_cusum`, `sync_regression`, `lidar_span_mismatch`, `iou_2d_3d_drop`, `physics_continuity`, kèm phân tích CUSUM, hồi quy theo vận tốc, ước lượng độ trễ `|Δt|` và Xưởng tính năng CVAT)
- Danh sách thành viên, MSSV và phân công vai: xem [TEAM.md](../../TEAM.md)

## 2. Tóm tắt ngưỡng và kết quả kiểm định

- Bảng ngưỡng (khóa tại tag `lock-d27`): xem [ket-qua/thresholds.yaml](../../ket-qua/thresholds.yaml) — giữ nguyên tiêu chí lô `calib_deg: 0.5`, điều chỉnh `moving_px: 5.5`, `moving_speed_ms: 1.5`, `v_max_car_ms: 35` dựa trên phân bố 41 track của `sequence_01..04` và kiểm thử 0 cờ sai trên `sequence_02` sạch.
- Bảng đúng/sai bộ kiểm tra và tách calibration vs đồng bộ: xem [ket-qua/check_report.md](../../ket-qua/check_report.md).
  - **Calibration (`SNS`):** `sequence_01 · cam03 · f08–19` — CUSUM định vị đúng `f8`, xoay `0.90°`, xe đỗ lệch `18.71 px`, xe chạy lệch `20.53 px`, hồi quy `a = -0.100 px/(m/s) ≈ 0`, `b` nhảy từ `1.86` lên `20.70 px`.
  - **Đồng bộ thời gian (`SNS`/`PRC`):** `sequence_03 · cam05 · f00–19` — xe đỗ khớp `2.08 px`, xe chạy lệch `9.59 px` (`f0–9` hiệu `9.7 px`), hồi quy `a = +1.981 px/(m/s)`, `b = 1.28 px`, ước lượng độ trễ `|Δt| ≈ 242 ms`.
  - **Lỗi nhãn / tiền gán nhãn (`LBL`/`MDL`):** `seq01:T3` (`size_drift +25%`, f10–19), `seq03:T2` (`yaw_flip 180°`, f6–9), `seq03:T4 & T6` (`ID swap 84 m/s`, f11→12), `seq04:T5` (`size_plausible l=9.50 m` vs LiDAR `4.77 m`, f0–19), `seq04:T90` (`no_support 0 pts`, `IoU=0.04`, f4–11).
  - **Sequence sạch:** `sequence_02` có `0/11` luật báo cờ, max độ lệch trung vị theo frame `4.13 px` (`0.24°`).
- Quỹ lượt mở ảnh đã dùng (tổng cả 5 sequence): **`13 / 30` lượt** (`seq01`: 3, `seq02`: 1, `seq03`: 4, `seq04`: 2, `seq05`: 3; tối đa 2 lượt/track; xác nhận đúng **21/21 cờ** gồm 15 cờ thực hành + 6 cờ hold-out; chi tiết trong [ket-qua/audit_log.csv](../../ket-qua/audit_log.csv)).

## 3. Kết quả sequence kiểm tra (sequence 05)

Chạy **đúng 1 lần** sau khi đẩy tag `lock-d27` (không thay đổi ngưỡng hay luật), kết quả trong [ket-qua/flags_holdout.csv](../../ket-qua/flags_holdout.csv) phát hiện **6/6 cờ đúng (0 cờ sai)**, tương ứng **2 lỗi độc lập** đã xác nhận trực tiếp trên CVAT (`3` lượt mở ảnh):

1. **Lệch Calibration (`SNS`) — `cam01`, frame `12–19`:** `calib_step = 0.75°` và `calib_cusum` định vị chính xác **`cp = f12`** (`13.0 px`). Xe đỗ nhảy từ `2.31 → 13.40 px`, xe chạy từ `2.08 → 12.41 px` (`a = -0.27 ≈ 0`, `b` nhảy `3.27 → 14.76 px`), `calib_log.json` xoay `0.70°`; ảnh CVAT `f12` thấy toàn bộ cuboid trên `cam01` lệch trái trong khi `cam03`/`cam05` vẫn khớp.
2. **Đổi ID (`LBL`) — `Track 3` ↔ `Track 8`, tại `f14→15` (`f15–19` bị tráo):** `implied_speed = 95 / 91 m/s` và `physics_continuity = 947 / 943 m/s²`. Xe đỗ `T3` `(18.91, -6.07)` và xe chạy `T8` `(14.28, 1.79)` tráo ID kèm kích thước (`4.40 ↔ 4.31 m`), đã đối chiếu `f14` vs `f15` trên `cam05`.

## 4. Quyết định bàn giao và điều kiện

Tổng hợp quyết định theo đơn vị nhỏ nhất (chi tiết trong [ket-qua/qc6.csv](../../ket-qua/qc6.csv) và [ket-qua/decision.md](../../ket-qua/decision.md)):

- **Release:** Toàn bộ `sequence_02` (3/3 camera, 10/10 track); `seq01` (`cam01`, `cam05`, 9/10 track); `seq03` (`cam01`, `cam03`, 7/10 track); `seq04` (3/3 camera, 9/11 track); `seq05` (`cam03`, `cam05`, `cam01` f0–11 & 8/10 track).
- **Rework:** `seq01 cam03 f8–19` (`SNS` — hiệu chuẩn lại `-0.90°`); `seq01 T3 f10–19` (`LBL` — khóa `l = 4.35 m`); `seq03 cam05 f0–19` (`SNS`/`PRC` — đồng bộ lại `~242 ms`); `seq03 T2 f6–9` (`LBL` — lật lại yaw `180°`); `seq03 T4 & T6 f12–19` (`LBL` — tráo lại ID); `seq04 T5 f0–19` (`LBL` — thu gọn `l` về `4.77 m`); `seq04 T90 f4–11` (`MDL`/`LBL` — xóa box ma); **`seq05 cam01 f12–19`** (`SNS` — hiệu chuẩn lại `0.70°`); **`seq05 T3 & T8 f15–19`** (`LBL` — đổi lại ID giữa xe đỗ và xe chạy).
- **Hold:** Không còn mục nào chưa kiểm (`0/15` dòng Hold sau khi hoàn tất hold-out `sequence_05`).

## 5. Tổng hợp đóng góp và phần nâng cao

- Báo cáo cá nhân và 3 câu Exit ticket: [report/team/2A202603098_NguyenHongSon.md](2A202603098_NguyenHongSon.md).
- Phần cộng điểm **Xưởng tính năng CVAT (+10đ)**: xem [ket-qua/cvat_features.md](../../ket-qua/cvat_features.md) và công cụ chạy thực tế [ket-qua/tinh-nang/fusion_audit_cockpit.py](../../ket-qua/tinh-nang/fusion_audit_cockpit.py) (xuất [cockpit_report.html](../../ket-qua/tinh-nang/cockpit_report.html), giảm số lượt duyệt từ `15` xuống `6` lượt phủ `15/15` cờ và tự khôi phục góc lệch `-0.90°` của `seq01 cam03`).

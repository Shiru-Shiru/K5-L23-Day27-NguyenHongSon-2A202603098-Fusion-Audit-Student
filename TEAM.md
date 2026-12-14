# Team · Day 27

## Thông tin nhóm

- Tên nhóm (mã nhóm): CaNhan-NguyenHongSon (làm độc lập 1 người)
- Lớp / Level: L23
- Nhánh thực hiện: C (đầy đủ 6 luật gốc + 5 luật mở rộng, CUSUM, hồi quy theo vận tốc, và Xưởng tính năng CVAT)
- Repo nhóm: `K5-L23-Day27-NguyenHongSon-2A202603098-Fusion-Audit-Student`

## Thành viên

Bài thực hiện cá nhân (1 thành viên kiêm toàn bộ vai trò, dùng bí danh `P1` trong cột `reviewer` của `ket-qua/audit_log.csv`).

| STT | Họ tên | MSSV | Email | Bí danh | Vai trò |
| --: | ------ | ---- | ----- | ------- | ------- |
|   1 | Nguyễn Hồng Sơn | 2A202603098 | 0917077890son@gmail.com | P1 | Kiêm toàn bộ 5 vai: Trưởng guideline (`thresholds.yaml`), Người chạy lệnh (`labkit`, `fusion_checks_l2.py`), Trưởng nhật ký (`audit_log.csv`, giữ quỹ 30 lượt), Trưởng QC (`qc6.csv`, `decision.md`), Điều phối (5 slide + demo) |

Toàn bộ các sequence thực hành (`sequence_01`–`sequence_04`) và hold-out (`sequence_05`) chạy trên 1 máy CVAT local duy nhất (`http://localhost:8080`) và tự ghi `ket-qua/audit_log.csv` để đảm bảo không vượt quỹ 30 lượt (≤ 3 lượt/track, ≤ 10 lượt/sequence).

## Ghi nhận T1 · Ba nhân chứng (frame 0, sequence 01)

- Xe đỗ track: `Track 1` (`speed_ms = 0.58 m/s`, `l = 4.23 m`; độ lệch hình chiếu tại frame 0 trên `cam01` = `1.0 px`, `cam05` = `1.4 px`) và `Track 2` (`cam01` = `0.9 px`, `cam03` = `1.1 px`).
- Xe chạy track: `Track 7` (`speed_ms = 13.05 m/s`, `l = 4.78 m`; độ lệch hình chiếu tại frame 0 trên `cam01` = `0.8 px`, `cam03` = `3.0 px`, `cam05` = `2.3 px`).
- Nhân chứng đang bất đồng (nếu có): Tại frame 0 của `sequence_01`, cả ba nhân chứng (điểm LiDAR, cuboid 3D, hình chiếu trên ảnh `cam01`/`cam03`/`cam05`) **đồng ý** (độ lệch trung vị toàn khung chỉ `1.2–1.5 px`). Đã đối chiếu mắt trên CVAT `D27-NHS-seq01`: khung hình khớp đến hết frame 7, bất đồng calibration trên `cam03` bắt đầu nhảy bậc dịch sang phải từ **frame 8**.

## Cá nhân

Báo cáo cá nhân nộp tại:

```text
report/team/2A202603098_NguyenHongSon.md
```

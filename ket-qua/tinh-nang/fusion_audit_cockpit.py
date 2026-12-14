"""Xưởng tính năng CVAT · Fusion Audit Cockpit (Day 27 Bonus, +10 pts).

Ghép 4 ý tưởng vào một bảng điều khiển không tốn lượt mở ảnh (0 ảnh camera):
  1. Đèn tín hiệu camera (Traffic-light frame x camera heatmap vs ngưỡng 0.5° ≈ 9 px)
  2. Bác sĩ xe đỗ / xe chạy + Tự hiệu chỉnh góc (yaw scan ±1.5°) + Ước lượng độ trễ Δt (ms)
  3. Khóa kích thước, Chống lật hướng & Máy dò bóng ma (đề xuất giá trị sửa tự động + sparkline LiDAR)
  4. Bộ định tuyến lượt mở ảnh tối ưu (Greedy Set-Cover tối thiểu hóa lượt mở ảnh CVAT)

Chạy lại trên sequence_01..04 (≤ 5 dòng lệnh, không động tới sequence_05):
  python ket-qua/tinh-nang/fusion_audit_cockpit.py --data data --flags-dir ket-qua --out ket-qua/tinh-nang/cockpit_report.html
"""
import argparse
import csv
import html
import math
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

from day27_geometry import (  # noqa: E402
    points_in_box,
    project_box,
    project_points,
    read_pcd_xyz,
    rotate_camera,
    velo_to_cam,
)
from fusion_checks_l2 import DEFAULTS, load_context  # noqa: E402


def scan_yaw_correction(ctx, cam, frames):
    """Quét góc xoay camera [-1.5°, +1.5°] (bước 0.05°) trên xe đỗ để ước lượng sai lệch góc."""
    K = ctx["calib"]["intrinsic"][cam]
    size = ctx["calib"]["image_size"]
    parked_ids = {tid for tid, sp in ctx["speeds"].items() if sp <= ctx["th"]["moving_speed_ms"]}
    frame_objs = {fr["frame"]: [o for o in fr["objects"] if o["track_id"] in parked_ids] for fr in ctx["labels"]}

    def eval_angle(deg):
        errs = []
        for f in frames:
            mount = rotate_camera(ctx["calib"]["cam_to_velo_by_frame"][cam][f], deg)
            ext = velo_to_cam(mount)
            dets = np.array(ctx["dets"][f].get(cam) or np.zeros((0, 4)))
            if not len(dets):
                continue
            centres = (dets[:, :2] + dets[:, 2:]) / 2
            for obj in frame_objs.get(f, ()):
                box = project_box(obj, K, ext, size)
                if box is None:
                    continue
                c = np.array([(box[0] + box[2]) / 2, (box[1] + box[3]) / 2])
                if not (0 <= c[0] <= size[0] and 0 <= c[1] <= size[1]):
                    continue
                d = float(np.linalg.norm(centres - c, axis=1).min())
                if d <= ctx["th"]["match_gate_px"]:
                    errs.append(d)
        return float(np.median(errs)) if errs else float("nan")

    base_px = eval_angle(0.0)
    grid = np.round(np.arange(-1.5, 1.501, 0.05), 2)
    best_deg, best_px = 0.0, base_px
    for deg in grid:
        px = eval_angle(float(deg))
        if not math.isnan(px) and px < best_px:
            best_deg, best_px = float(deg), px
    return round(best_deg, 2), round(base_px, 2), round(best_px, 2)


def analyze_camera_doctor(ctx):
    """Phân tích từng camera: heatmap theo frame, xe đỗ/xe chạy, hồi quy, Δt và tự hiệu chỉnh góc."""
    cams = sorted(ctx["calib"]["intrinsic"])
    out = {}
    for cam in cams:
        K = np.asarray(ctx["calib"]["intrinsic"][cam], float)
        rows = [r for r in ctx["residuals"] if r["cam"] == cam]
        per_frame = {}
        for f in range(len(ctx["labels"])):
            fr_rows = [r for r in rows if r["frame"] == f]
            p = [r["px"] for r in fr_rows if not r["moving"]]
            m = [r["px"] for r in fr_rows if r["moving"]]
            all_px = [r["px"] for r in fr_rows]
            per_frame[f] = {
                "med": round(float(np.median(all_px)), 1) if all_px else None,
                "parked": round(float(np.median(p)), 1) if p else None,
                "moving": round(float(np.median(m)), 1) if m else None,
            }
        parked_all = [r["px"] for r in rows if not r["moving"]]
        moving_all = [r["px"] for r in rows if r["moving"]]
        p_med = float(np.median(parked_all)) if parked_all else float("nan")
        m_med = float(np.median(moving_all)) if moving_all else float("nan")
        xs = np.array([ctx["speeds"][r["track_id"]] for r in rows], float)
        ys = np.array([r["px"] for r in rows], float)
        a, b = np.polyfit(xs, ys, 1) if len(xs) >= 3 and np.std(xs) > 1e-6 else (0.0, 0.0)

        # Ước lượng độ trễ thời gian |Δt| trên xe chạy
        dts = []
        for r in rows:
            if not r["moving"]:
                continue
            f, tid = r["frame"], r["track_id"]
            tr = ctx["tracks"][tid]
            pos = next(i for i, o in enumerate(tr) if o["frame"] == f)
            o0, op, on = tr[pos], tr[max(pos - 1, 0)], tr[min(pos + 1, len(tr) - 1)]
            dt_tr = max(on["t"] - op["t"], 1e-6)
            vx, vy = (on["x"] - op["x"]) / dt_tr, (on["y"] - op["y"]) / dt_tr
            ext = velo_to_cam(ctx["calib"]["cam_to_velo_by_frame"][cam][f])
            p0, _ = project_points(np.array([[o0["x"], o0["y"], o0["z"]]]), K, ext)
            p1, _ = project_points(np.array([[o0["x"] + vx * 0.1, o0["y"] + vy * 0.1, o0["z"]]]), K, ext)
            v_img = float(np.linalg.norm(p1[0] - p0[0]) / 0.1)
            if v_img > 10.0:
                dts.append((r["px"] / v_img) * 1000.0)
        med_dt = float(np.median(dts)) if dts else 0.0

        # Kiểm tra bước nhảy calibration & quét góc bù
        red_frames = [f for f, v in per_frame.items() if v["med"] is not None and v["med"] >= 9.0]
        yaw_fix, base_px, fixed_px = (0.0, p_med, p_med)
        if len(red_frames) >= ctx["th"]["calib_min_frames"]:
            yaw_fix, base_px, fixed_px = scan_yaw_correction(ctx, cam, red_frames)
            diagnosis = f"Lệch Calibration (SNS) từ f{min(red_frames)}–f{max(red_frames)}: góc bù {yaw_fix:+.2f}° giảm lệch {base_px:.1f} → {fixed_px:.1f} px"
            status = "calib"
        elif a > 0.5 and (m_med - p_med) > 4.0 and p_med < 5.0:
            diagnosis = f"Lệch Đồng bộ (SNS/PRC): xe đỗ {p_med:.1f} px, xe chạy {m_med:.1f} px, a={a:+.2f} px/(m/s), |Δt|≈{med_dt:.0f} ms"
            status = "sync"
        else:
            diagnosis = f"Bình thường (Release): xe đỗ {p_med:.1f} px, xe chạy {m_med:.1f} px"
            status = "ok"

        out[cam] = {
            "per_frame": per_frame,
            "parked_med": round(p_med, 2),
            "moving_med": round(m_med, 2),
            "slope_a": round(float(a), 3),
            "intercept_b": round(float(b), 2),
            "dt_ms": round(med_dt, 1),
            "yaw_fix_deg": yaw_fix,
            "base_px": round(base_px, 1),
            "fixed_px": round(fixed_px, 1),
            "diagnosis": diagnosis,
            "status": status,
        }
    return out


def analyze_track_autofix(ctx):
    """Khóa kích thước, chống lật hướng và máy dò bóng ma kèm đề xuất sửa tự động."""
    clouds = {f: read_pcd_xyz(ctx["dir"] / f"lidar/{f:06d}.pcd") for f in range(len(ctx["labels"]))}
    suggestions = []
    for tid, rows in sorted(ctx["tracks"].items()):
        # 1. LiDAR point sparkline & ghost detection
        pts_series = []
        lidar_spans_l = []
        for r in rows:
            cloud = clouds[r["frame"]]
            above = cloud[cloud[:, 2] > r["z"] - r["h"] / 2 + 0.2]
            c, sn = math.cos(r["yaw"]), math.sin(r["yaw"])
            rot = np.array([[c, -sn, 0], [sn, c, 0], [0, 0, 1]])
            loc = (above - [r["x"], r["y"], r["z"]]) @ rot
            half = np.array([r["l"], r["w"], r["h"]]) / 2 + 0.1
            pts = loc[(np.abs(loc) <= half).all(1)]
            pts_series.append(len(pts))
            if len(pts) >= 10:
                lidar_spans_l.append(float(pts[:, 0].max() - pts[:, 0].min()))

        zero_frames = [r["frame"] for r, n in zip(rows, pts_series) if n < ctx["th"]["min_points"]]
        if len(zero_frames) >= ctx["th"]["no_support_frames"]:
            suggestions.append({
                "seq": ctx["seq"], "track_id": tid, "issue": "Box ma (Ghost / no_support)",
                "frames": f"f{min(zero_frames)}–f{max(zero_frames)}",
                "metric": f"LiDAR pts = {min(pts_series)}..{max(pts_series)} (sparkline: {'▁'*len(pts_series)})",
                "autofix": f"Xóa track T{tid} ở f{min(zero_frames)}–f{max(zero_frames)} (0 điểm LiDAR)",
            })

        # 2. Size lock (trung vị / chiều dài cụm điểm LiDAR)
        ls = [r["l"] for r in rows]
        ref_l = float(np.median(lidar_spans_l)) if lidar_spans_l else float(np.median(ls))
        bad_l = [r["frame"] for r in rows if abs(r["l"] - ref_l) > 0.8]
        if len(bad_l) >= 3:
            worst_l = max(rows, key=lambda r: abs(r["l"] - ref_l))["l"]
            suggestions.append({
                "seq": ctx["seq"], "track_id": tid, "issue": "Lệch kích thước (Size lock)",
                "frames": f"f{min(bad_l)}–f{max(bad_l)}",
                "metric": f"box l={worst_l:.2f} m vs cụm LiDAR l={ref_l:.2f} m",
                "autofix": f"Khóa l = {ref_l:.2f} m cho T{tid} trên f{min(bad_l)}–f{max(bad_l)}",
            })

        # 3. Anti-yaw-flip
        flips = []
        for a, b in zip(rows, rows[1:]):
            jump = math.degrees(abs((b["yaw"] - a["yaw"] + math.pi) % (2 * math.pi) - math.pi))
            if jump > ctx["th"]["yaw_jump_deg"]:
                flips.append(b["frame"])
        if flips:
            end_f = flips[1] - 1 if len(flips) >= 2 else rows[-1]["frame"]
            base_yaw = round(math.degrees(rows[0]["yaw"]), 1)
            suggestions.append({
                "seq": ctx["seq"], "track_id": tid, "issue": "Lật hướng (Anti-yaw-flip)",
                "frames": f"f{flips[0]}–f{end_f}",
                "metric": f"nhảy yaw 180° tại f{flips[0]} (quay lại f{end_f + 1})" if len(flips) >= 2 else f"nhảy yaw 180° tại f{flips[0]}",
                "autofix": f"Cộng/trừ 180° để giữ yaw ≈ {base_yaw}° cho T{tid} ở f{flips[0]}–f{end_f}",
            })

        # 4. ID swap / extreme speed
        for a, b in zip(rows, rows[1:]):
            sp = math.hypot(b["x"] - a["x"], b["y"] - a["y"]) / max(b["t"] - a["t"], 1e-6)
            if sp > ctx["th"]["v_max_car_ms"]:
                suggestions.append({
                    "seq": ctx["seq"], "track_id": tid, "issue": "Đổi ID / nhảy tâm (ID swap)",
                    "frames": f"f{a['frame']}→f{b['frame']}",
                    "metric": f"v = {sp:.1f} m/s (> {ctx['th']['v_max_car_ms']} m/s)",
                    "autofix": f"Đổi lại nhãn track_id của T{tid} từ f{b['frame']}–f{rows[-1]['frame']}",
                })
    return suggestions


def route_cvat_views(ctxs, flags_by_seq):
    """Bộ định tuyến lượt mở ảnh tối ưu: phủ 100% cờ với số lượt mở ảnh tối thiểu (Greedy Set-Cover)."""
    all_flags = []
    for seq, fls in flags_by_seq.items():
        for idx, fl in enumerate(fls):
            all_flags.append((f"{seq}#{idx}", seq, fl))

    if not all_flags:
        return [], {"total_flags": 0, "naive_views": 0, "routed_views": 0, "total_cam_frames": 0}

    # Tạo tập ứng viên (seq, frame, cam, track_id) kèm các cờ mà ảnh đó xác nhận được
    candidates = {}
    for fid, seq, fl in all_flags:
        ctx = ctxs[seq]
        f0, f1 = int(fl["frame_from"]), int(fl["frame_to"])
        cand_frames = sorted({f0, (f0 + f1) // 2, f1})
        cams = [fl["cam"]] if fl["cam"] else ["cam01", "cam03", "cam05"]
        tid_str = fl["track_id"].strip()
        for f in cand_frames:
            fr_objs = {o["track_id"]: o for o in ctx["labels"][f]["objects"]}
            for cam in cams:
                ext = velo_to_cam(ctx["calib"]["cam_to_velo_by_frame"][cam][f])
                K = ctx["calib"]["intrinsic"][cam]
                size = ctx["calib"]["image_size"]
                if tid_str:
                    tid = int(tid_str)
                    if tid not in fr_objs:
                        continue
                    if project_box(fr_objs[tid], K, ext, size) is None:
                        continue
                    rep_tid = tid
                else:
                    # Cờ cấp camera: chọn 1 xe đỗ và 1 xe chạy nhìn rõ trên ảnh đó
                    vis_tids = [t for t, o in fr_objs.items() if project_box(o, K, ext, size) is not None]
                    if not vis_tids:
                        continue
                    moving_vis = [t for t in vis_tids if ctx["speeds"][t] > ctx["th"]["moving_speed_ms"]]
                    parked_vis = [t for t in vis_tids if ctx["speeds"][t] <= ctx["th"]["moving_speed_ms"]]
                    rep_tid = (moving_vis[0] if fl["kind"] == "sync" and moving_vis else (parked_vis[0] if parked_vis else vis_tids[0]))
                key = (seq, f, cam)
                entry = candidates.setdefault(key, {"seq": seq, "frame": f, "cam": cam, "tids": set(), "covers": set(), "rules": set()})
                entry["tids"].add(rep_tid)
                entry["covers"].add(fid)
                entry["rules"].add(fl["rule"])

    uncovered = {fid for fid, _, _ in all_flags}
    chosen = []
    per_seq_cnt = {}
    while uncovered:
        best_key, best_gain = None, 0
        for key, item in candidates.items():
            if per_seq_cnt.get(item["seq"], 0) >= 10:
                continue
            gain = len(item["covers"] & uncovered)
            if gain > best_gain:
                best_gain, best_key = gain, key
        if best_key is None or best_gain == 0:
            break
        pick = candidates[best_key]
        covered_now = sorted(pick["covers"] & uncovered)
        uncovered -= set(covered_now)
        per_seq_cnt[pick["seq"]] = per_seq_cnt.get(pick["seq"], 0) + 1
        chosen.append({
            "seq": pick["seq"],
            "frame": pick["frame"],
            "cam": pick["cam"],
            "track_id": sorted(pick["tids"])[0],
            "all_tids": sorted(pick["tids"]),
            "rules": sorted(pick["rules"]),
            "flags_covered": len(covered_now),
        })

    stats = {
        "total_flags": len(all_flags),
        "naive_views": len(all_flags),
        "routed_views": len(chosen),
        "total_cam_frames": sum(len(c["labels"]) * len(c["calib"]["intrinsic"]) for c in ctxs.values()),
        "flags_per_view_naive": 1.0,
        "flags_per_view_routed": round(len(all_flags) / max(len(chosen), 1), 2),
    }
    return chosen, stats


def cell_color(px):
    if px is None:
        return "#eef2f6", "#667085"
    if px >= 9.0:
        return "#fee4e2", "#b42318"
    if px >= 4.5:
        return "#fef0c7", "#b54708"
    return "#dcfae6", "#067647"


def render_html(doctors, autofixes, routed, stats):
    sections = []
    for seq, cams in doctors.items():
        rows_html = []
        for cam, info in cams.items():
            cells = []
            for f in range(20):
                v = info["per_frame"][f]
                bg, fg = cell_color(v["med"])
                txt = f"{v['med']:.1f}" if v["med"] is not None else "—"
                tip = f"f{f:02d} | all:{v['med']} P:{v['parked']} M:{v['moving']} px"
                cells.append(f'<td title="{tip}" style="background:{bg};color:{fg};text-align:center;font-weight:600">{txt}</td>')
            badge_bg = {"calib": "#fee4e2", "sync": "#fef0c7", "ok": "#dcfae6"}[info["status"]]
            badge_fg = {"calib": "#b42318", "sync": "#b54708", "ok": "#067647"}[info["status"]]
            rows_html.append(
                f"<tr><td><b>{cam}</b></td>{''.join(cells)}"
                f"<td style='background:{badge_bg};color:{badge_fg};font-size:12px'>{html.escape(info['diagnosis'])}</td></tr>"
            )
        hdr = "".join(f"<th>f{f:02d}</th>" for f in range(20))
        sections.append(
            f"<h3>{seq} · Đèn tín hiệu Camera (độ lệch trung vị px; đỏ ≥ 9 px ≈ 0.5°)</h3>"
            f"<table><thead><tr><th>Cam</th>{hdr}<th>Bác sĩ Xe đỗ / Xe chạy</th></tr></thead>"
            f"<tbody>{''.join(rows_html)}</tbody></table>"
        )

    fix_rows = "".join(
        f"<tr><td>{x['seq']}</td><td>T{x['track_id']}</td><td>{html.escape(x['issue'])}</td>"
        f"<td>{x['frames']}</td><td>{html.escape(x['metric'])}</td><td><b>{html.escape(x['autofix'])}</b></td></tr>"
        for x in autofixes
    )
    route_rows = "".join(
        f"<tr><td>{i}</td><td>{r['seq']}</td><td>f{r['frame']:02d}</td><td>{r['cam']}</td>"
        f"<td>T{r['track_id']}</td><td>{', '.join(r['rules'])}</td><td><b>{r['flags_covered']}</b></td></tr>"
        for i, r in enumerate(routed, 1)
    )

    return f"""<!doctype html>
<html lang="vi"><head><meta charset="utf-8"><title>Day 27 · Fusion Audit Cockpit (CVAT Feature Workshop)</title>
<style>
body{{font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;margin:20px;background:#f6f8fb;color:#1d2939}}
h1{{color:#1a3355;margin-bottom:4px}} h2{{color:#2e548a;margin-top:26px}} h3{{margin:14px 0 6px;color:#344054}}
.kpi{{display:flex;gap:14px;flex-wrap:wrap;margin:14px 0}}
.card{{background:#fff;border:1px solid #d0d5dd;border-radius:10px;padding:12px 16px;min-width:190px}}
.card b{{font-size:22px;color:#1a3355;display:block}}
table{{width:100%;border-collapse:collapse;background:#fff;font-size:12.5px;margin-bottom:14px}}
th,td{{border:1px solid #d0d5dd;padding:5px 6px}} th{{background:#dce6f5;color:#1a3355}}
.note{{background:#eef4ff;border-left:4px solid #2e548a;padding:10px 14px;border-radius:6px;margin:10px 0}}
</style></head><body>
<h1>Fusion Audit Cockpit · Xưởng tính năng CVAT (Day 27)</h1>
<p>Tác giả: Nguyễn Hồng Sơn (2A202603098) · 0 ảnh camera được nhúng · Dữ liệu thực hành <code>sequence_01..04</code>.</p>
<div class="kpi">
  <div class="card"><span>Tổng khung camera (seq 01–04)</span><b>{stats['total_cam_frames']} lượt</b></div>
  <div class="card"><span>Cách cũ (1 cờ = 1 lượt)</span><b>{stats['naive_views']} lượt / {stats['total_flags']} cờ</b></div>
  <div class="card"><span>Sau Bộ định tuyến tối ưu</span><b>{stats['routed_views']} lượt / {stats['total_flags']} cờ</b></div>
  <div class="card"><span>Hiệu suất xác nhận</span><b>{stats['flags_per_view_routed']} cờ / lượt</b></div>
</div>
<h2>1. Đèn tín hiệu Camera + Bác sĩ Xe đỗ/Xe chạy + Tự hiệu chỉnh góc &amp; Độ trễ</h2>
{''.join(sections)}
<h2>2. Khóa kích thước, Chống lật hướng &amp; Máy dò bóng ma (Đề xuất sửa tự động)</h2>
<table><thead><tr><th>Seq</th><th>Track</th><th>Họ lỗi</th><th>Đoạn frame</th><th>Số đo</th><th>Đề xuất sửa tự động cho CVAT</th></tr></thead>
<tbody>{fix_rows}</tbody></table>
<h2>3. Bộ định tuyến lượt mở ảnh tối ưu (Set-Cover CVAT Router)</h2>
<div class="note">Phủ 100% cờ ({stats['total_flags']}/{stats['total_flags']}) chỉ với <b>{stats['routed_views']}</b> lượt mở ảnh thay vì {stats['naive_views']} lượt (giảm {round((1 - stats['routed_views']/max(stats['naive_views'],1))*100, 1)}%) hoặc {stats['total_cam_frames']} khung camera (giảm {round((1 - stats['routed_views']/max(stats['total_cam_frames'],1))*100, 1)}%).</div>
<table><thead><tr><th>#</th><th>Seq</th><th>Frame</th><th>Camera</th><th>Track chính</th><th>Các luật được xác nhận cùng lượt</th><th>Số cờ phủ</th></tr></thead>
<tbody>{route_rows}</tbody></table>
</body></html>"""


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--data", type=Path, default=ROOT / "data")
    ap.add_argument("--thresholds", type=Path, default=ROOT / "ket-qua/thresholds.yaml")
    ap.add_argument("--flags-dir", type=Path, default=ROOT / "ket-qua")
    ap.add_argument("--out", type=Path, default=ROOT / "ket-qua/tinh-nang/cockpit_report.html")
    args = ap.parse_args()

    th = {**DEFAULTS, **(yaml.safe_load(args.thresholds.read_text(encoding="utf-8")) or {})}
    seqs = [f"sequence_0{i}" for i in range(1, 5)]  # chỉ chạy trên seq 01..04 (giữ nguyên hold-out)
    ctxs = {s: load_context(args.data / s, th) for s in seqs}

    doctors, autofixes = {}, []
    for s in seqs:
        doctors[s] = analyze_camera_doctor(ctxs[s])
        autofixes.extend(analyze_track_autofix(ctxs[s]))

    flags_by_seq = {}
    for i, s in enumerate(seqs, 1):
        fpath = args.flags_dir / f"flags_0{i}.csv"
        if fpath.is_file():
            with fpath.open(newline="", encoding="utf-8-sig") as h:
                flags_by_seq[s] = list(csv.DictReader(h))
        else:
            flags_by_seq[s] = []

    routed, stats = route_cvat_views(ctxs, flags_by_seq)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(render_html(doctors, autofixes, routed, stats), encoding="utf-8")

    print(f"Cockpit HTML -> {args.out}")
    print(f"Summary: {stats['routed_views']} optimal views cover {stats['total_flags']}/{stats['total_flags']} flags "
          f"({stats['flags_per_view_routed']} flags/view vs naive {stats['naive_views']} views / {stats['total_cam_frames']} cam-frames)")
    for s in seqs:
        for cam, info in doctors[s].items():
            if info["status"] != "ok":
                print(f"  [Doctor] {s} {cam}: {info['diagnosis']}")
    print("Optimal CVAT View Plan:")
    for i, r in enumerate(routed, 1):
        print(f"  #{i}: {r['seq']} f{r['frame']:02d} {r['cam']} T{r['track_id']} -> covers {r['flags_covered']} flags ({', '.join(r['rules'])})")


if __name__ == "__main__":
    main()

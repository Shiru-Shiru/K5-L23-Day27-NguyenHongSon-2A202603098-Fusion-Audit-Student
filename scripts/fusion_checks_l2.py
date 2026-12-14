"""Day 27 Level 2 checker: camera-LiDAR cross-checks and 3D cuboid QC on one sequence.

Usage:
  python fusion_checks_l2.py --seq data_day27/sequence_01 --thresholds thresholds.yaml --out flags_01.csv
  python fusion_checks_l2.py --seq ... --thresholds ... --health track_health_01.csv   # track table only

Branch A: only edit thresholds.yaml. Branch B: copy rule_template() to add rules.
The residual uses the same cuboid projection as CVAT >= v2.84 (see day27_geometry.py), so a
large residual here is what you will see as an offset cuboid outline in CVAT.
"""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
import yaml

from day27_geometry import points_in_box, project_box, project_points, read_pcd_xyz, velo_to_cam

DEFAULTS = {
    "calib_deg": 0.5, "calib_min_frames": 3, "moving_px": 6.0, "moving_speed_ms": 1.0,
    "size_cv": 0.05, "yaw_jump_deg": 120, "v_max_car_ms": 50, "no_support_frames": 3,
    "min_points": 10, "match_gate_px": 120,
    "car_size_range": {"l": [3.0, 6.0], "w": [1.4, 2.3], "h": [1.2, 2.2]},
    "rules_on": ["calib_step", "moving_only", "size_plausible", "size_drift", "implied_speed", "no_support"],
}
RULES = {}


def rule(name):
    """Register a rule function under `name` so thresholds.yaml can turn it on."""
    def wrap(func):
        RULES[name] = func
        return func
    return wrap


def flag(ctx, kind, rule_name, value, cam="", track_id="", frame_from="", frame_to=""):
    return {"seq": ctx["seq"], "kind": kind, "cam": cam, "track_id": track_id,
            "frame_from": frame_from, "frame_to": frame_to, "rule": rule_name, "value": value,
            "checked": "", "correct": ""}


def runs(frames, min_len=1):
    """Group sorted frame numbers into consecutive runs of at least min_len."""
    out, start, prev = [], None, None
    for frame in sorted(frames):
        if start is None or frame != prev + 1:
            if start is not None and prev - start + 1 >= min_len:
                out.append((start, prev))
            start = frame
        prev = frame
    if start is not None and prev - start + 1 >= min_len:
        out.append((start, prev))
    return out


def load_context(seq_dir, th):
    seq_dir = Path(seq_dir)
    labels = json.loads((seq_dir / "labels.json").read_text(encoding="utf-8"))["frames"]
    calib = json.loads((seq_dir / "calib_log.json").read_text(encoding="utf-8"))
    dets = {f["frame"]: f["cameras"] for f in json.loads((seq_dir / "detections_2d.json").read_text(encoding="utf-8"))["frames"]}
    tracks = {}
    for frame in labels:
        for obj in frame["objects"]:
            tracks.setdefault(obj["track_id"], []).append({**obj, "frame": frame["frame"], "t": frame["timestamp"]})
    speeds = {}
    for tid, rows in tracks.items():
        steps = [math.hypot(b["x"] - a["x"], b["y"] - a["y"]) / max(b["t"] - a["t"], 1e-6)
                 for a, b in zip(rows, rows[1:]) if b["frame"] == a["frame"] + 1]
        speeds[tid] = float(np.median(steps)) if steps else 0.0
    ctx = {"seq": seq_dir.name, "dir": seq_dir, "labels": labels, "calib": calib, "dets": dets,
           "tracks": tracks, "speeds": speeds, "th": th}
    ctx["residuals"] = residuals(ctx)
    return ctx


def residuals(ctx):
    """Per (frame, cam, track): pixel distance between projected cuboid centre and nearest 2D detection."""
    rows, size = [], ctx["calib"]["image_size"]
    for frame in ctx["labels"]:
        idx = frame["frame"]
        for cam, mounts in ctx["calib"]["cam_to_velo_by_frame"].items():
            extrinsic = velo_to_cam(mounts[idx])
            intrinsic = ctx["calib"]["intrinsic"][cam]
            dets = np.array(ctx["dets"][idx].get(cam) or np.zeros((0, 4)))
            centres = (dets[:, :2] + dets[:, 2:]) / 2 if len(dets) else dets
            for obj in frame["objects"]:
                box = project_box(obj, intrinsic, extrinsic, size)
                if box is None:
                    continue
                centre = np.array([(box[0] + box[2]) / 2, (box[1] + box[3]) / 2])
                if not (0 <= centre[0] <= size[0] and 0 <= centre[1] <= size[1]) or not len(centres):
                    continue
                dist = np.linalg.norm(centres - centre, axis=1)
                if dist.min() <= ctx["th"]["match_gate_px"]:
                    rows.append({"frame": idx, "cam": cam, "track_id": obj["track_id"], "px": float(dist.min()),
                                 "moving": ctx["speeds"][obj["track_id"]] > ctx["th"]["moving_speed_ms"]})
    return rows


@rule("calib_step")
def calib_step(ctx):
    """A camera whose median residual over all objects exceeds the calibration tolerance for N frames."""
    th, out = ctx["th"], []
    for cam, intrinsic in ctx["calib"]["intrinsic"].items():
        focal = intrinsic[0][0]
        per_frame = {}
        for row in ctx["residuals"]:
            if row["cam"] == cam:
                per_frame.setdefault(row["frame"], []).append(row["px"])
        deg = {f: math.degrees(math.atan(np.median(v) / focal)) for f, v in per_frame.items()}
        bad = [f for f, d in deg.items() if d > th["calib_deg"]]
        for start, end in runs(bad, th["calib_min_frames"]):
            value = np.median([deg[f] for f in range(start, end + 1)])
            out.append(flag(ctx, "calib", "calib_step", f"{value:.2f} deg", cam, "", start, end))
    return out


@rule("moving_only")
def moving_only(ctx):
    """Moving objects offset much more than parked ones on the same camera: time-sync signature."""
    th, out = ctx["th"], []
    for cam in ctx["calib"]["intrinsic"]:
        gaps = {}
        for frame in {r["frame"] for r in ctx["residuals"] if r["cam"] == cam}:
            rows = [r for r in ctx["residuals"] if r["cam"] == cam and r["frame"] == frame]
            moving = [r["px"] for r in rows if r["moving"]]
            static = [r["px"] for r in rows if not r["moving"]]
            if moving and static:
                gaps[frame] = float(np.median(moving) - np.median(static))
        bad = [f for f, g in gaps.items() if g > th["moving_px"]]
        for start, end in runs(bad, th["calib_min_frames"]):
            value = np.median([gaps[f] for f in range(start, end + 1)])
            out.append(flag(ctx, "sync", "moving_only", f"moving-static {value:.1f} px", cam, "", start, end))
    return out


@rule("size_plausible")
def size_plausible(ctx):
    """Cuboid dimensions outside the plausible range for the class."""
    out, ranges = [], ctx["th"]["car_size_range"]
    for tid, rows in ctx["tracks"].items():
        bad = [r["frame"] for r in rows if any(not lo <= r[k] <= hi for k, (lo, hi) in ranges.items())]
        for start, end in runs(bad):
            worst = max((r for r in rows if start <= r["frame"] <= end), key=lambda r: r["l"])
            out.append(flag(ctx, "label", "size_plausible",
                            f"l={worst['l']:.2f} w={worst['w']:.2f} h={worst['h']:.2f}", "", tid, start, end))
    return out


@rule("size_drift")
def size_drift(ctx):
    """Size changing inside a track (vs its first 3 frames) and heading flips between frames."""
    th, out = ctx["th"], []
    for tid, rows in ctx["tracks"].items():
        ref = {k: np.median([r[k] for r in rows[:3]]) for k in ("l", "w", "h")}
        bad = [r["frame"] for r in rows if max(abs(r[k] - ref[k]) / ref[k] for k in ref) > 2 * th["size_cv"]]
        for start, end in runs(bad):
            change = max(abs(r["l"] - ref["l"]) / ref["l"] for r in rows if start <= r["frame"] <= end)
            out.append(flag(ctx, "label", "size_drift", f"{change:.0%} vs first frames", "", tid, start, end))
        flips = []
        for prev, cur in zip(rows, rows[1:]):
            jump = abs((cur["yaw"] - prev["yaw"] + math.pi) % (2 * math.pi) - math.pi)
            if math.degrees(jump) > th["yaw_jump_deg"]:
                flips.append(cur["frame"])
        for prev_flip, next_flip in zip(flips[::2], flips[1::2] + [None]):
            end = next_flip - 1 if next_flip is not None else rows[-1]["frame"]
            out.append(flag(ctx, "label", "yaw_flip", "heading jump > threshold", "", tid, prev_flip, end))
    return out


@rule("implied_speed")
def implied_speed(ctx):
    """Track centre moving faster than a car can between consecutive frames (often an ID switch)."""
    th, out = ctx["th"], []
    for tid, rows in ctx["tracks"].items():
        for prev, cur in zip(rows, rows[1:]):
            dt = max(cur["t"] - prev["t"], 1e-6)
            speed = math.hypot(cur["x"] - prev["x"], cur["y"] - prev["y"]) / dt
            if speed > th["v_max_car_ms"]:
                out.append(flag(ctx, "label", "implied_speed", f"{speed:.0f} m/s", "", tid, prev["frame"], cur["frame"]))
    return out


@rule("no_support")
def no_support(ctx):
    """Cuboid with almost no LiDAR points inside for several consecutive frames."""
    th, out = ctx["th"], []
    clouds = {}
    for tid, rows in ctx["tracks"].items():
        bad = []
        for row in rows:
            if row["frame"] not in clouds:
                clouds[row["frame"]] = read_pcd_xyz(ctx["dir"] / f"lidar/{row['frame']:06d}.pcd")
            cloud = clouds[row["frame"]]
            above_floor = cloud[cloud[:, 2] > row["z"] - row["h"] / 2 + 0.2]  # ignore road points
            if points_in_box(above_floor, row) < th["min_points"]:
                bad.append(row["frame"])
        for start, end in runs(bad, th["no_support_frames"]):
            out.append(flag(ctx, "support", "no_support", f"< {th['min_points']} pts", "", tid, start, end))
    return out


def rule_template(ctx):
    """Copy me (branch B). Rename, add @rule("your_name") above, add the name to rules_on.

    ctx["tracks"][tid] -> list of per-frame dicts (x y z l w h yaw frame t);
    ctx["residuals"] -> list of {frame, cam, track_id, px, moving}; ctx["th"] -> thresholds.
    Return a list of flag(ctx, kind, rule_name, value, cam, track_id, frame_from, frame_to).
    Example idea: cuboid bottom floating > 0.3 m above the ground plane z = -1.8.
    """
    out = []
    for tid, rows in ctx["tracks"].items():
        bad = [r["frame"] for r in rows if (r["z"] - r["h"] / 2) - (-1.8) > 0.3]
        for start, end in runs(bad):
            out.append(flag(ctx, "label", "floating", "bottom > 0.3 m above ground", "", tid, start, end))
    return out


def _iou2d(a, b):
    x0, y0 = max(a[0], b[0]), max(a[1], b[1])
    x1, y1 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, x1 - x0) * max(0.0, y1 - y0)
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / ua if ua > 0 else 0.0


@rule("calib_cusum")
def calib_cusum(ctx):
    """Branch C: one-sided CUSUM on per-camera median residuals to detect exact calibration change-point."""
    th, out = ctx["th"], []
    mu0 = float(th.get("cusum_mu0", 2.5))
    k = float(th.get("cusum_k", 2.5))
    h = float(th.get("cusum_h", 12.0))
    for cam, intrinsic in ctx["calib"]["intrinsic"].items():
        focal = intrinsic[0][0]
        cam_rows = [r for r in ctx["residuals"] if r["cam"] == cam]
        per_frame = {}
        for r in cam_rows:
            per_frame.setdefault(r["frame"], []).append(r["px"])
        frames = sorted(per_frame)
        if not frames:
            continue
        meds = [float(np.median(per_frame[f])) for f in frames]
        s_val, start_cand, hit_start = 0.0, None, None
        for f, m in zip(frames, meds):
            inc = (m - mu0) - k
            if s_val == 0.0 and inc > 0.0:
                start_cand = f
            s_val = max(0.0, s_val + inc)
            if s_val == 0.0:
                start_cand = None
            if hit_start is None and s_val > h:
                hit_start = start_cand if start_cand is not None else f
        if hit_start is None:
            continue
        post_frames = [f for f in frames if f >= hit_start]
        if len(post_frames) < th["calib_min_frames"]:
            continue
        post_parked = [r["px"] for r in cam_rows if r["frame"] >= hit_start and not r["moving"]]
        if post_parked and float(np.median(post_parked)) < 5.0:
            continue  # parked cars aligned -> time-sync, not calibration
        post_med_px = float(np.median([np.median(per_frame[f]) for f in post_frames]))
        post_deg = math.degrees(math.atan(post_med_px / focal))
        if post_deg > th["calib_deg"]:
            out.append(flag(ctx, "calib", "calib_cusum",
                            f"cp=f{hit_start}, {post_deg:.2f} deg ({post_med_px:.1f} px)",
                            cam, "", hit_start, post_frames[-1]))
    return out


@rule("sync_regression")
def sync_regression(ctx):
    """Branch C: linear regression residual = a*speed + b and image-velocity lag estimate for time-sync."""
    th, out = ctx["th"], []
    slope_min = float(th.get("sync_slope_min", 0.5))
    dt_ms_min = float(th.get("sync_dt_ms_min", 80.0))
    for cam, intrinsic in ctx["calib"]["intrinsic"].items():
        cam_rows = [r for r in ctx["residuals"] if r["cam"] == cam]
        parked = [r["px"] for r in cam_rows if not r["moving"]]
        moving = [r["px"] for r in cam_rows if r["moving"]]
        if len(parked) < 6 or len(moving) < 6:
            continue
        p_med, m_med = float(np.median(parked)), float(np.median(moving))
        if p_med >= 5.0 or (m_med - p_med) <= 4.0:
            continue
        xs = np.array([ctx["speeds"][r["track_id"]] for r in cam_rows], float)
        ys = np.array([r["px"] for r in cam_rows], float)
        if np.std(xs) <= 1e-6:
            continue
        slope, intercept = np.polyfit(xs, ys, 1)
        if slope <= slope_min:
            continue
        K = np.asarray(intrinsic, float)
        dts, hit_frames = [], set()
        for r in cam_rows:
            if not r["moving"]:
                continue
            f, tid = r["frame"], r["track_id"]
            tr = ctx["tracks"][tid]
            pos = next(i for i, o in enumerate(tr) if o["frame"] == f)
            o0 = tr[pos]
            o_prev, o_next = tr[max(pos - 1, 0)], tr[min(pos + 1, len(tr) - 1)]
            dt_tr = max(o_next["t"] - o_prev["t"], 1e-6)
            vx, vy = (o_next["x"] - o_prev["x"]) / dt_tr, (o_next["y"] - o_prev["y"]) / dt_tr
            ext = velo_to_cam(ctx["calib"]["cam_to_velo_by_frame"][cam][f])
            p0, _ = project_points(np.array([[o0["x"], o0["y"], o0["z"]]]), K, ext)
            p1, _ = project_points(np.array([[o0["x"] + vx * 0.1, o0["y"] + vy * 0.1, o0["z"]]]), K, ext)
            v_img = float(np.linalg.norm(p1[0] - p0[0]) / 0.1)
            if v_img > 10.0:
                dt_ms = (r["px"] / v_img) * 1000.0
                dts.append(dt_ms)
                if dt_ms >= dt_ms_min:
                    hit_frames.add(f)
        med_dt = float(np.median(dts)) if dts else 0.0
        if med_dt >= dt_ms_min and len(hit_frames) >= th["calib_min_frames"]:
            out.append(flag(ctx, "sync", "sync_regression",
                            f"a={slope:.2f} px/(m/s), b={intercept:.1f} px, dt~{med_dt:.0f} ms",
                            cam, "", min(hit_frames), max(hit_frames)))
    return out


@rule("lidar_span_mismatch")
def lidar_span_mismatch(ctx):
    """Branch C: cuboid length/width greatly exceeds actual LiDAR point cloud extent inside the box."""
    th, out = ctx["th"], []
    gap_l_th = float(th.get("span_gap_l", 0.8))
    gap_w_th = float(th.get("span_gap_w", 0.5))
    clouds = {}
    for tid, rows in ctx["tracks"].items():
        bad = {}
        for row in rows:
            f = row["frame"]
            if f not in clouds:
                clouds[f] = read_pcd_xyz(ctx["dir"] / f"lidar/{f:06d}.pcd")
            cloud = clouds[f]
            above = cloud[cloud[:, 2] > row["z"] - row["h"] / 2 + 0.2]
            c, sn = math.cos(row["yaw"]), math.sin(row["yaw"])
            rot = np.array([[c, -sn, 0], [sn, c, 0], [0, 0, 1]])
            loc = (above - [row["x"], row["y"], row["z"]]) @ rot
            half = np.array([row["l"], row["w"], row["h"]]) / 2 + 0.1
            pts = loc[(np.abs(loc) <= half).all(1)]
            if len(pts) < th["min_points"]:
                continue
            gap_l = row["l"] - float(pts[:, 0].max() - pts[:, 0].min())
            gap_w = row["w"] - float(pts[:, 1].max() - pts[:, 1].min())
            if gap_l > gap_l_th or gap_w > gap_w_th:
                bad[f] = max(gap_l, gap_w)
        for start, end in runs(bad.keys(), 3):
            peak = max(bad[f] for f in range(start, end + 1))
            out.append(flag(ctx, "label", "lidar_span_mismatch", f"box-lidar gap {peak:.2f} m", "", tid, start, end))
    return out


@rule("iou_2d_3d_drop")
def iou_2d_3d_drop(ctx):
    """Branch C: projected 3D cuboid has near-zero 2D IoU across ALL visible cameras (ghost / misplaced box)."""
    th, out = ctx["th"], []
    min_iou = float(th.get("min_iou_2d3d", 0.25))
    size = ctx["calib"]["image_size"]
    for tid, rows in ctx["tracks"].items():
        bad = {}
        for row in rows:
            f = row["frame"]
            cam_ious = []
            for cam, mounts in ctx["calib"]["cam_to_velo_by_frame"].items():
                ext = velo_to_cam(mounts[f])
                box = project_box(row, ctx["calib"]["intrinsic"][cam], ext, size)
                if box is None:
                    continue
                dets = ctx["dets"][f].get(cam) or []
                cam_ious.append(max((_iou2d(box, d) for d in dets), default=0.0))
            if cam_ious and max(cam_ious) < min_iou:
                bad[f] = max(cam_ious)
        for start, end in runs(bad.keys(), 3):
            med_iou = float(np.median([bad[f] for f in range(start, end + 1)]))
            out.append(flag(ctx, "support", "iou_2d_3d_drop", f"max 2D-3D IoU={med_iou:.2f}", "", tid, start, end))
    return out


@rule("physics_continuity")
def physics_continuity(ctx):
    """Branch C: physics & track continuity checks (track frame gaps, extreme acceleration, floating cuboid)."""
    th, out = ctx["th"], []
    a_max = float(th.get("a_max_car_ms2", 80.0))
    ground_tol = float(th.get("ground_tol_m", 0.35))
    for tid, rows in ctx["tracks"].items():
        # 1. Track missing-frame holes
        for a, b in zip(rows, rows[1:]):
            if b["frame"] > a["frame"] + 1:
                out.append(flag(ctx, "label", "physics_continuity",
                                f"missing {b['frame'] - a['frame'] - 1} frames", "", tid, a["frame"], b["frame"]))
        # 2. Extreme acceleration over 3 consecutive frames (ID swap / jump)
        vs = [((b["x"] - a["x"]) / max(b["t"] - a["t"], 1e-6),
               (b["y"] - a["y"]) / max(b["t"] - a["t"], 1e-6), a["frame"], b["frame"])
              for a, b in zip(rows, rows[1:]) if b["frame"] == a["frame"] + 1]
        peak_acc = None
        for v1, v2 in zip(vs, vs[1:]):
            if v2[2] == v1[3]:
                acc = math.hypot(v2[0] - v1[0], v2[1] - v1[1]) / 0.1
                if acc > a_max and (peak_acc is None or acc > peak_acc[0]):
                    peak_acc = (acc, v1[2], v2[3])
        if peak_acc is not None:
            out.append(flag(ctx, "label", "physics_continuity",
                            f"accel {peak_acc[0]:.0f} m/s2", "", tid, peak_acc[1], peak_acc[2]))
        # 3. Cuboid floating/sinking far from nominal ground plane z = -1.8 m
        bad_z = [r["frame"] for r in rows if abs((r["z"] - r["h"] / 2) - (-1.8)) > ground_tol]
        for start, end in runs(bad_z, 3):
            out.append(flag(ctx, "label", "physics_continuity",
                            f"|z_bot+1.8| > {ground_tol:.2f} m", "", tid, start, end))
    return out


def track_health(ctx, path):
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["seq", "track_id", "frames", "speed_ms", "l_mean", "size_cv", "max_yaw_jump_deg",
                         "median_residual_px"])
        for tid, rows in sorted(ctx["tracks"].items()):
            dims = np.array([[r["l"], r["w"], r["h"]] for r in rows])
            cv = float((dims.std(0) / dims.mean(0)).max())
            yaw_jumps = [abs((b["yaw"] - a["yaw"] + math.pi) % (2 * math.pi) - math.pi) for a, b in zip(rows, rows[1:])]
            res = [r["px"] for r in ctx["residuals"] if r["track_id"] == tid]
            writer.writerow([ctx["seq"], tid, len(rows), round(ctx["speeds"][tid], 2), round(dims[:, 0].mean(), 2),
                             round(cv, 4), round(math.degrees(max(yaw_jumps, default=0)), 1),
                             round(float(np.median(res)), 1) if res else ""])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--seq", required=True)
    parser.add_argument("--thresholds", required=True)
    parser.add_argument("--out")
    parser.add_argument("--health")
    args = parser.parse_args()
    th = {**DEFAULTS, **(yaml.safe_load(Path(args.thresholds).read_text(encoding="utf-8")) or {})}
    ctx = load_context(args.seq, th)
    if args.health:
        track_health(ctx, args.health)
    if args.out:
        unknown = [name for name in th["rules_on"] if name not in RULES]
        if unknown:
            raise SystemExit(f"unknown rules in rules_on: {unknown}; available: {sorted(RULES)}")
        flags = [f for name in th["rules_on"] for f in RULES[name](ctx)]
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        with open(args.out, "w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(flag(ctx, "", "", "").keys()))
            writer.writeheader()
            writer.writerows(flags)
        print(f"{ctx['seq']}: {len(flags)} flags -> {args.out}")


if __name__ == "__main__":
    main()

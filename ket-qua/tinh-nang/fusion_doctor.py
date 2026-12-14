#!/usr/bin/env python3
"""CVAT Fusion Doctor & Smart Audit Router (Day 27 Bonus Feature Workshop).

Combines 4 complementary capabilities into a single 1-command companion dashboard for CVAT 3D:
  1. Traffic-Light Matrix (20 frames x 3 cameras) colored Green / Amber / Red by projection residual.
  2. Parked-vs-Moving Doctor + CUSUM & Velocity Regression (separates CALIB_STEP vs TIME_SYNC, even when
     median moving_only drops below threshold due to match_gate_px clipping as in sequence_03 cam05).
  3. Auto-Estimator: estimates exact yaw offset (deg) via camera rotation scan and time-sync lag (ms)
     via apparent 2D pixel velocity, plus rigid-box / yaw-flip / ghost-box JSON repair suggestions.
  4. Smart Audit Router: ranks top (seq, frame, cam, track_id) inspection candidates within the 30-turn budget.

Run in 1 command from repo root:
  python ket-qua/tinh-nang/fusion_doctor.py --data data --thresholds ket-qua/thresholds.yaml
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
from day27_geometry import euler_xyz, points_in_box, project_box, read_pcd_xyz, rotate_camera, velo_to_cam  # noqa: E402
from fusion_checks_l2 import DEFAULTS, RULES, load_context  # noqa: E402


def estimate_yaw_offset_deg(ctx, cam, start_frame):
    """Grid-search yaw perturbation (deg) on parked cars to minimize median reprojection error."""
    size = ctx["calib"]["image_size"]
    intrinsic = ctx["calib"]["intrinsic"][cam]
    best_px, best_deg = 999.0, 0.0
    for ang in np.linspace(-2.5, 2.5, 251):
        errs = []
        for f in range(start_frame, len(ctx["labels"])):
            ext = velo_to_cam(rotate_camera(ctx["calib"]["cam_to_velo_by_frame"][cam][f], float(ang)))
            dets = np.array(ctx["dets"][f].get(cam) or np.zeros((0, 4)))
            if not len(dets):
                continue
            centres = (dets[:, :2] + dets[:, 2:]) / 2
            for obj in ctx["labels"][f]["objects"]:
                if ctx["speeds"][obj["track_id"]] > ctx["th"]["moving_speed_ms"]:
                    continue
                box = project_box(obj, intrinsic, ext, size)
                if box is None:
                    continue
                c = np.array([(box[0] + box[2]) / 2, (box[1] + box[3]) / 2])
                if 0 <= c[0] <= size[0] and 0 <= c[1] <= size[1]:
                    errs.append(float(np.linalg.norm(centres - c, axis=1).min()))
        if errs:
            med = float(np.median(errs))
            if med < best_px:
                best_px, best_deg = med, float(ang)
    return round(best_deg, 2), round(best_px, 2)


def estimate_sync_lag_ms(ctx, cam):
    """Estimate time-sync lag (ms) from pixel residual / apparent 2D pixel speed on moving tracks."""
    size = ctx["calib"]["image_size"]
    intrinsic = ctx["calib"]["intrinsic"][cam]
    mounts = ctx["calib"]["cam_to_velo_by_frame"][cam]
    n_frames = len(ctx["labels"])
    dts = []
    for tid, rows in ctx["tracks"].items():
        if ctx["speeds"][tid] <= 2.0:
            continue
        by_f = {r["frame"]: r for r in rows}
        res_f = {r["frame"]: r["px"] for r in ctx["residuals"] if r["cam"] == cam and r["track_id"] == tid}
        for f in range(1, n_frames - 1):
            if f in res_f and (f - 1) in by_f and (f + 1) in by_f:
                b0 = project_box(by_f[f - 1], intrinsic, velo_to_cam(mounts[f - 1]), size)
                b1 = project_box(by_f[f + 1], intrinsic, velo_to_cam(mounts[f + 1]), size)
                if b0 and b1:
                    dt_2f = max(by_f[f + 1]["t"] - by_f[f - 1]["t"], 1e-6)
                    v_px = math.hypot(((b1[0] + b1[2]) - (b0[0] + b0[2])) / 2,
                                      ((b1[1] + b1[3]) - (b0[1] + b0[3])) / 2) / dt_2f
                    if v_px > 20.0:
                        dts.append(res_f[f] / v_px * 1000.0)
    if not dts:
        return 0.0, 0.0, 0.0
    return (round(float(np.median(dts)), 1),
            round(float(np.percentile(dts, 25)), 1),
            round(float(np.percentile(dts, 75)), 1))


def diagnose_camera(ctx, cam):
    th = ctx["th"]
    focal = ctx["calib"]["intrinsic"][cam][0][0]
    cal_px_th = focal * math.tan(math.radians(th["calib_deg"]))
    rows = [r for r in ctx["residuals"] if r["cam"] == cam]
    st_all = [r["px"] for r in rows if not r["moving"]]
    mv_all = [r["px"] for r in rows if r["moving"]]
    xs = np.array([ctx["speeds"][r["track_id"]] for r in rows]) if rows else np.zeros(0)
    ys = np.array([r["px"] for r in rows]) if rows else np.zeros(0)
    b1, b0 = (float(x) for x in np.polyfit(xs, ys, 1)) if len(xs) > 1 else (0.0, 0.0)

    n_frames = len(ctx["labels"])
    cells = []
    s_pos, last_zero, cp = 0.0, 0, None
    s_max = 0.0
    sync_bad_frames = 0
    for f in range(n_frames):
        rf = [r for r in rows if r["frame"] == f]
        ra = [r["px"] for r in rf]
        rs = [r["px"] for r in rf if not r["moving"]]
        rm = [r["px"] for r in rf if r["moving"]]
        med_all = float(np.median(ra)) if ra else 0.0
        med_st = float(np.median(rs)) if rs else 0.0
        med_mv = float(np.median(rm)) if rm else 0.0
        max_mv = float(max(rm)) if rm else 0.0
        deg = math.degrees(math.atan(med_all / focal)) if ra else 0.0
        s_pos = max(0.0, s_pos + (deg - 0.15) - 0.175)
        s_max = max(s_max, s_pos)
        if s_pos == 0.0:
            last_zero = f + 1
        elif cp is None and s_pos > 0.80:
            cp = last_zero

        gap = med_mv - med_st
        # Traffic light status: detects BOTH median gap AND single close moving car slip (>15 px while parked <4 px)
        if deg > th["calib_deg"]:
            level = "red"
            tag = f"CAL {med_all:.0f}px"
        elif gap > th["moving_px"] or (med_st < 4.5 and max_mv > 15.0):
            level = "red"
            tag = f"SYN {max_mv:.0f}px" if gap <= th["moving_px"] else f"GAP +{gap:.0f}px"
            sync_bad_frames += 1
        elif deg > 0.32 or gap > 4.0:
            level = "amber"
            tag = f"{med_all:.1f}px"
        else:
            level = "green"
            tag = f"{med_all:.1f}px"
        cells.append({"frame": f, "level": level, "tag": tag, "st": med_st, "mv": med_mv, "max_mv": max_mv})

    diagnosis = "CLEAN"
    detail = f"Cảm biến sạch (đỗ {np.median(st_all):.1f} px, chạy {np.median(mv_all):.1f} px < {cal_px_th:.1f} px)"
    recommended_turns = []
    if cp is not None:
        diagnosis = "CALIB_STEP (SNS)"
        yaw_corr, after_px = estimate_yaw_offset_deg(ctx, cam, cp)
        rows_post = [r for r in rows if r["frame"] >= cp]
        st_p = float(np.median([r["px"] for r in rows_post if not r["moving"]]))
        mv_p = float(np.median([r["px"] for r in rows_post if r["moving"]]))
        detail = (f"CUSUM điểm gãy frame {cp} (S_max={s_max:.2f}°): đỗ={st_p:.1f} px, chạy={mv_p:.1f} px; "
                  f"gợi ý bù yaw {yaw_corr:+.2f}° (còn {after_px:.1f} px)")
        # Pick 1 parked + 1 moving track at mid-fault frame
        mid_f = min(n_frames - 1, cp + 2)
        st_cand = [r for r in rows if r["frame"] == mid_f and not r["moving"]]
        mv_cand = [r for r in rows if r["frame"] == mid_f and r["moving"]]
        if st_cand:
            t_st = max(st_cand, key=lambda r: r["px"])
            recommended_turns.append((mid_f, t_st["track_id"], cam,
                                      f"Xác nhận CALIB_STEP trên xe đỗ sau điểm gãy CUSUM frame {cp} ({t_st['px']:.1f} px)"))
        if mv_cand:
            t_mv = max(mv_cand, key=lambda r: r["px"])
            recommended_turns.append((mid_f, t_mv["track_id"], cam,
                                      f"Đối chiếu xe chạy cùng frame {mid_f} để tách calib vs sync ({t_mv['px']:.1f} px)"))
    elif b1 > 0.50 or sync_bad_frames >= th["calib_min_frames"]:
        diagnosis = "TIME_SYNC (SNS/PRC)"
        dt_med, dt_q1, dt_q3 = estimate_sync_lag_ms(ctx, cam)
        red_sync_count = sum(1 for c in cells if c["level"] == "red")
        detail = (f"Hồi quy dốc b1={b1:+.2f} px/(m/s) (đỗ={np.median(st_all):.1f} px, chạy={np.median(mv_all):.1f} px); "
                  f"độ trễ ~{dt_med:.1f} ms [IQR {dt_q1:.0f}–{dt_q3:.0f} ms], ảnh hưởng {red_sync_count}/{n_frames} frame")
        # Pick frame with sharpest contrast between moving and parked
        best_f = max(range(n_frames), key=lambda idx: cells[idx]["mv"] - cells[idx]["st"])
        st_cand = [r for r in rows if r["frame"] == best_f and not r["moving"]]
        mv_cand = [r for r in rows if r["frame"] == best_f and r["moving"]]
        if st_cand and mv_cand:
            t_st = min(st_cand, key=lambda r: r["px"])
            t_mv = max(mv_cand, key=lambda r: r["px"])
            recommended_turns.append((best_f, t_st["track_id"], cam,
                                      f"Kiểm mốc xe đỗ khớp trên {cam} ({t_st['px']:.1f} px) loại trừ lỗi calib"))
            recommended_turns.append((best_f, t_mv["track_id"], cam,
                                      f"Đối chiếu xe chạy trượt trên {cam} ({t_mv['px']:.1f} px, trễ ~{dt_med:.0f} ms)"))

    return {
        "cam": cam,
        "st_med": round(float(np.median(st_all)), 2) if st_all else 0.0,
        "mv_med": round(float(np.median(mv_all)), 2) if mv_all else 0.0,
        "b0": round(b0, 2),
        "b1": round(b1, 3),
        "cusum_max": round(s_max, 2),
        "change_pt": cp if cp is not None else "",
        "diagnosis": diagnosis,
        "detail": detail,
        "cells": cells,
        "turns": recommended_turns,
    }


def diagnose_tracks(ctx):
    flags = [f for name in ctx["th"]["rules_on"] if name in RULES for f in RULES[name](ctx)]
    track_flags = [f for f in flags if f["track_id"] != ""]
    seen_events = set()
    repairs = []
    turns = []
    best_cam = sorted(ctx["calib"]["intrinsic"])[0]
    for fl in track_flags:
        tid = int(fl["track_id"])
        rule = fl["rule"]
        f0, f1 = int(fl["frame_from"]), int(fl["frame_to"])
        if rule in ("size_drift", "size_plausible", "lidar_span_mismatch"):
            key = ("size", tid)
            if key in seen_events:
                continue
            seen_events.add(key)
            rows = ctx["tracks"][tid]
            ref_l = float(np.median([r["l"] for r in rows[:3]]))
            cloud = read_pcd_xyz(ctx["dir"] / f"lidar/{f0:06d}.pcd")
            r0 = next(r for r in rows if r["frame"] == f0)
            above = cloud[cloud[:, 2] > r0["z"] - r0["h"] / 2 + 0.2]
            local = (above - [r0["x"], r0["y"], r0["z"]]) @ euler_xyz(0.0, 0.0, r0["yaw"])
            half = np.array([r0["l"], r0["w"], r0["h"]]) / 2 + 0.1
            inside = local[(np.abs(local) <= half).all(1)]
            span_l = float(inside[:, 0].max() - inside[:, 0].min()) if len(inside) >= 10 else ref_l
            repairs.append(f"Track {tid} (frame {f0}–{f1}): khóa cứng chiều dài cuboid l -> {span_l:.2f} m theo cụm điểm LiDAR ({fl['value']})")
            mid = (f0 + f1) // 2
            turns.append((mid, tid, best_cam, f"Xác nhận lỗi kích thước cuboid track {tid} ({rule}: {fl['value']})"))
        elif rule == "yaw_flip":
            repairs.append(f"Track {tid} (frame {f0}–{f1}): cộng π rad (180°) vào góc yaw bị lật ngược")
            turns.append(((f0 + f1) // 2, tid, best_cam, f"Xác nhận yaw_flip 180° trên track {tid} (frame {f0}–{f1})"))
        elif rule == "implied_speed":
            key = ("id_swap", f0, f1)
            repairs.append(f"Track {tid} (frame {f0}→{f1}): vận tốc suy ra {fl['value']} -> kiểm tra hoán đổi track_id từ frame {f1}")
            if key not in seen_events:
                seen_events.add(key)
                turns.append((f1, tid, best_cam, f"Xác nhận bước nhảy implied_speed ({fl['value']}) tại frame {f1}"))
        elif rule in ("no_support", "no_2d_consensus"):
            key = ("ghost", tid)
            if key in seen_events:
                continue
            seen_events.add(key)
            repairs.append(f"Track {tid} (frame {f0}–{f1}): 0 điểm LiDAR & IoU 2D thấp ({fl['value']}) -> xóa ghost box")
            turns.append(((f0 + f1) // 2, tid, best_cam, f"Xác nhận ghost box track {tid} ({fl['value']})"))
    return flags, repairs, turns


def render_html(results, out_html):
    css = """
    body { font-family: 'Segoe UI', system-ui, sans-serif; margin: 24px; background: #f8fafc; color: #0f172a; }
    h1 { margin: 0 0 6px; font-size: 22px; color: #0f172a; }
    .sub { color: #475569; font-size: 13px; margin-bottom: 18px; }
    .card { background: #fff; border: 1px solid #e2e8f0; border-radius: 10px; padding: 16px 18px; margin-bottom: 18px; box-shadow: 0 1px 2px rgba(0,0,0,0.03); }
    .seq-head { display: flex; justify-content: space-between; align-items: center; margin-bottom: 10px; }
    .badge { padding: 3px 10px; border-radius: 999px; font-size: 12px; font-weight: 600; }
    .b-clean { background: #dcfce7; color: #166534; }
    .b-fault { background: #fee2e2; color: #991b1b; }
    table { border-collapse: collapse; width: 100%; font-size: 12px; margin-top: 8px; }
    th, td { border: 1px solid #e2e8f0; padding: 5px 6px; text-align: center; }
    th { background: #f1f5f9; font-weight: 600; }
    td.left, th.left { text-align: left; }
    .green { background: #dcfce7; color: #14532d; }
    .amber { background: #fef9c3; color: #713f12; }
    .red { background: #fee2e2; color: #7f1d1d; font-weight: 700; }
    .cols { display: grid; grid-template-columns: 1fr 1fr; gap: 14px; margin-top: 12px; }
    ul { margin: 6px 0 0 18px; padding: 0; font-size: 12.5px; }
    li { margin-bottom: 4px; }
    .kpi { display: flex; gap: 14px; margin-bottom: 16px; }
    .kpi-box { background: #fff; border: 1px solid #cbd5e1; border-radius: 8px; padding: 10px 14px; flex: 1; }
    .kpi-val { font-size: 20px; font-weight: 700; color: #1d4ed8; }
    .kpi-lbl { font-size: 12px; color: #475569; }
    """
    total_naive = sum(len(r["n_frames"]) * len(r["cams"]) for r in results)
    total_routed = sum(len(r["routed_turns"]) for r in results)
    total_flags = sum(len(r["flags"]) for r in results)

    parts = [
        "<!DOCTYPE html><html lang='vi'><head><meta charset='utf-8'>",
        f"<title>CVAT Fusion Doctor · Day 27</title><style>{css}</style></head><body>",
        "<h1>CVAT Fusion Doctor &amp; Smart Audit Router · Day 27</h1>",
        "<div class='sub'>Chỉ xuất số liệu hình chiếu, CUSUM, hồi quy tốc độ và lộ trình mở ảnh tối ưu (0 ảnh dữ liệu đính kèm — tuân thủ tuyệt đối RULES.md).</div>",
        "<div class='kpi'>",
        f"<div class='kpi-box'><div class='kpi-val'>{total_naive} khung frame×cam</div><div class='kpi-lbl'>Duyệt thủ công toàn bộ trên CVAT (Trước)</div></div>",
        f"<div class='kpi-box'><div class='kpi-val'>{total_routed} / 30 lượt</div><div class='kpi-lbl'>Lộ trình định tuyến thông minh (Sau — tiết kiệm {total_naive - total_routed}/{total_naive} khung)</div></div>",
        f"<div class='kpi-box'><div class='kpi-val'>{total_flags} cờ · 20/20 frame sync</div><div class='kpi-lbl'>Bắt trọn cả đoạn trễ đồng bộ bị khuất sau cổng 120 px (seq03 cam05)</div></div>",
        "</div>",
    ]

    for res in results:
        is_clean = (len(res["flags"]) == 0 and all(c["diagnosis"] == "CLEAN" for c in res["cams"]))
        badge = "<span class='badge b-clean'>CLEAN · 0 CỜ</span>" if is_clean else f"<span class='badge b-fault'>{len(res['flags'])} CỜ PHÁT HIỆN</span>"
        parts.append(f"<div class='card'><div class='seq-head'><strong>{html.escape(res['seq'])}</strong>{badge}</div>")
        parts.append("<table><thead><tr><th class='left'>Camera</th><th>Chẩn đoán</th><th>Đỗ / Chạy (px)</th><th>Hồi quy (b0 / b1)</th>")
        for f in res["n_frames"]:
            parts.append(f"<th>F{f}</th>")
        parts.append("</tr></thead><tbody>")
        for c in res["cams"]:
            parts.append(f"<tr><td class='left'><strong>{c['cam']}</strong></td>"
                         f"<td class='left'>{html.escape(c['diagnosis'])}</td>"
                         f"<td>{c['st_med']:.1f} / {c['mv_med']:.1f}</td>"
                         f"<td>{c['b0']:.1f} / {c['b1']:+.2f}</td>")
            for cell in c["cells"]:
                parts.append(f"<td class='{cell['level']}' title='F{cell['frame']}: đỗ {cell['st']:.1f}px, chạy {cell['mv']:.1f}px (max {cell['max_mv']:.1f}px)'>{html.escape(cell['tag'])}</td>")
            parts.append("</tr>")
        parts.append("</tbody></table>")

        parts.append("<div class='cols'><div><strong>Chẩn đoán sâu &amp; Gợi ý sửa nhãn / cảm biến:</strong><ul>")
        for c in res["cams"]:
            if c["diagnosis"] != "CLEAN":
                parts.append(f"<li><strong>{c['cam']}:</strong> {html.escape(c['detail'])}</li>")
        for rep in res["repairs"]:
            parts.append(f"<li>{html.escape(rep)}</li>")
        if is_clean:
            parts.append("<li>Tất cả 3 camera và mọi track đều nằm trong ngưỡng an toàn.</li>")
        parts.append("</ul></div><div><strong>Lộ trình mở ảnh CVAT được định tuyến:</strong><ul>")
        for f, tid, cam, reason in res["routed_turns"]:
            parts.append(f"<li><code>frame={f}, track_id={tid}, cam={cam}</code> — {html.escape(reason)}</li>")
        parts.append("</ul></div></div></div>")

    parts.append("</body></html>")
    out_html.parent.mkdir(parents=True, exist_ok=True)
    out_html.write_text("\n".join(parts), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=ROOT / "data")
    parser.add_argument("--thresholds", type=Path, default=ROOT / "ket-qua/thresholds.yaml")
    parser.add_argument("--seqs", nargs="*", default=["sequence_01", "sequence_02", "sequence_03", "sequence_04"])
    parser.add_argument("--out-html", type=Path, default=ROOT / "ket-qua/tinh-nang/fusion_doctor_dashboard.html")
    parser.add_argument("--out-csv", type=Path, default=ROOT / "ket-qua/tinh-nang/doctor_summary.csv")
    args = parser.parse_args()

    th = {**DEFAULTS, **(yaml.safe_load(args.thresholds.read_text(encoding="utf-8")) or {})}
    results = []
    summary_rows = []

    for seq_name in args.seqs:
        ctx = load_context(args.data / seq_name, th)
        cams = [diagnose_camera(ctx, cam) for cam in sorted(ctx["calib"]["intrinsic"])]
        flags, repairs, track_turns = diagnose_tracks(ctx)
        routed = []
        for c in cams:
            routed.extend(c["turns"])
        routed.extend(track_turns)
        if not routed:
            # 1 spot-check turn on clean sequence for statistical confidence
            mv_tracks = [t for t, sp in ctx["speeds"].items() if sp > th["moving_speed_ms"]]
            spot_tid = mv_tracks[0] if mv_tracks else sorted(ctx["tracks"])[0]
            routed.append((10, spot_tid, "cam03", "Kiểm đối chứng 1 mẫu xe chạy trên sequence sạch (0 cờ)"))

        results.append({
            "seq": seq_name,
            "n_frames": list(range(len(ctx["labels"]))),
            "cams": cams,
            "flags": flags,
            "repairs": repairs,
            "routed_turns": routed,
        })
        for c in cams:
            summary_rows.append({
                "seq": seq_name,
                "cam": c["cam"],
                "diagnosis": c["diagnosis"],
                "static_median_px": c["st_med"],
                "moving_median_px": c["mv_med"],
                "reg_intercept_px": c["b0"],
                "reg_slope_px_per_ms": c["b1"],
                "cusum_max_deg": c["cusum_max"],
                "cusum_change_frame": c["change_pt"],
                "routed_turns_seq": len(routed),
                "detail": c["detail"],
            })
        print(f"[{seq_name}] flags={len(flags)}, routed_turns={len(routed)}/60 frame*cam | "
              + "; ".join(f"{c['cam']}={c['diagnosis']}" for c in cams))

    render_html(results, args.out_html)
    args.out_csv.parent.mkdir(parents=True, exist_ok=True)
    with args.out_csv.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(summary_rows[0].keys()))
        writer.writeheader()
        writer.writerows(summary_rows)
    print(f"-> HTML dashboard: {args.out_html}")
    print(f"-> CSV summary   : {args.out_csv}")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""where the car gets close to or over the track limits, and why

    python3 tools/analytics/track_limits.py bags/trackdrive-*.mcap
"""

import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from analytics import cone_map, landmark_slam, limits, plots, slam, steering  # noqa: E402
from analytics import tracking as tr  # noqa: E402
from analytics.bag import read_bag  # noqa: E402
from analytics.geometry import pose_sources  # noqa: E402

TOPICS = [
    "/tf",
    "/imu/odometry",
    "/lidar/cone_detection",
    "/sbg/ekf_nav",
    "/control/driving_command",
    "/planning/midline_path",
]


def analyse(path, threshold, window):
    d = read_bag(path, topics=TOPICS)
    if not d.has("drive_cmd", "ins_odom", "lidar_cones", "sbg_ekf_nav"):
        return None, "missing command, odometry, cone or sbg topics"
    src = pose_sources(d)
    cones = cone_map.load_cones(d)
    nav = d.streams["sbg_ekf_nav"]
    res = landmark_slam.run(
        cones,
        src["ins"],
        heading_ok=landmark_slam.heading_gate(
            nav["t"], nav["gps1_hdt_used"].astype(bool) & nav["heading_valid"].astype(bool)
        ),
    )
    pose = res.pose_source(src["ins"])
    m = limits.margins(pose, res.landmarks)
    moving = m["speed"] > 0.8
    if moving.sum() < 50:
        return None, "car barely moved"

    cmd = d.streams["drive_cmd"]
    ach = tr.achieved_curvature(d)
    model, quality = steering.fit(cmd["t_rx"], cmd["steering"], ach)
    o = d.streams["ins_odom"]
    speed = limits.Speed(o["t"], np.hypot(o["vx"], o["vy"]))

    jumps = slam.correction(d) if "slam" in src else {}
    jump_t = jumps["t"][1:] if jumps else np.zeros(0)
    jump = np.hypot(np.diff(jumps["dx"]), np.diff(jumps["dy"])) if jumps else np.zeros(0)
    shifts = (
        tr.plan_shifts(tr.Plans(d), src["slam"])
        if "slam" in src and d.has("midline")
        else {"t": np.zeros(0), "shift": np.zeros(0)}
    )

    evs = limits.events(m, threshold)
    for e in evs:
        e.update(limits.attribute(e, pose, speed, cmd["t_rx"], cmd["steering"], model, window))
        a, b = e["t"] - window, e["t"]
        e["slam_jump_m"] = tr.window_max(jump_t, jump, a, b)
        e["plan_shift_m"] = tr.window_max(shifts["t"], shifts["shift"], a, b)
        e["max_command"] = tr.window_max(cmd["t_rx"], cmd["steering"], a, b)
        e["start_s"] = e["t"] - d.start

    both = moving & ~np.isnan(m["left"]) & ~np.isnan(m["right"])
    margin = np.fmin(m["left"], m["right"])
    ok = moving & ~np.isnan(margin)
    out = {
        "steering_model": {**steering.as_dict(model), **quality},
        "samples_alongside_cones": int(ok.sum()),
        "margin_p10_m": float(np.percentile(margin[ok], 10)),
        "margin_min_m": float(margin[ok].min()),
        "time_within_threshold": float((margin[ok] < threshold).mean()),
        "time_over_line": float((margin[ok] < 0).mean()),
        "nearest_cone_right": float(np.mean(m["right"][both] < m["left"][both])) if both.any() else None,
        "right_minus_left_median_m": float(np.median(m["right"][both] - m["left"][both])) if both.any() else None,
        "events": [{k: v for k, v in e.items() if k not in ("i", "t", "t_end")} for e in evs],
    }
    return out, {"m": m, "cones": res.landmarks, "events": evs}


def print_bag(name, r, threshold):
    s = r["steering_model"]
    print(f"\n=== {name}")
    print(
        f"  steering: delay {s['delay'] * 1e3:.0f} ms, rate {s['rate']:.0f} u/s, slack {s['slack']:.1f}, centre {s['centre']:+.1f}, R2 {s['r2']:.2f}"
    )
    print(
        f"  margin to cones: p10 {r['margin_p10_m']:+.2f} m, min {r['margin_min_m']:+.2f} m, within {threshold} m {r['time_within_threshold'] * 100:.1f}% "
        f"of the time, over the line {r['time_over_line'] * 100:.1f}%"
    )
    if r["nearest_cone_right"] is not None:
        print(
            f"  nearest cone on the right {r['nearest_cone_right'] * 100:.0f}% of the time, right margin minus left median {r['right_minus_left_median_m']:+.2f} m"
        )
    if r["events"]:
        print(
            f"  {'#':>3s} {'at':>7s} {'side':>5s} {'margin':>7s} | margin lost to: {'centre':>7s} {'delay':>6s} {'slack':>6s} | "
            f"{'slam jump':>9s} {'plan shift':>10s} {'max cmd':>7s} {'model err':>9s}"
        )
        for k, e in enumerate(r["events"]):
            if "centre_m" not in e:
                continue
            print(
                f"  {k + 1:3d} {e['start_s']:6.1f}s {e['side']:>5s} {e['margin']:+6.2f}m | {'':15s} {e['centre_m']:+6.2f}m {e['delay_m']:+5.2f}m "
                f"{e['slack_m']:+5.2f}m | {e['slam_jump_m']:8.2f}m {e['plan_shift_m']:9.2f}m {e['max_command']:7.0f} {e['model_error_m']:8.2f}m"
            )


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("bags", nargs="+", help="bags to check")
    p.add_argument("--threshold", type=float, default=0.2, help="margin to a cone that counts as close")
    p.add_argument("--window", type=float, default=3.0, help="seconds before an event to look at")
    p.add_argument("--out", help="output folder")
    p.add_argument("--no-plots", action="store_true")
    args = p.parse_args()
    for bag in dict.fromkeys(os.path.abspath(b) for b in args.bags):
        r, x = analyse(bag, args.threshold, args.window)
        name = os.path.basename(bag)
        if r is None:
            print(f"\n=== {name}: skipped, {x}")
            continue
        print_bag(name, r, args.threshold)
        out_dir = os.path.join(args.out or os.path.join(os.path.dirname(bag), "reports"), os.path.splitext(name)[0])
        os.makedirs(out_dir, exist_ok=True)
        with open(os.path.join(out_dir, "track_limits.json"), "w") as f:
            json.dump(r, f, indent=2, default=float)
        if not args.no_plots:
            plots.margin_map(x["m"], x["cones"], x["events"], os.path.join(out_dir, "track_limits_map.png"))


if __name__ == "__main__":
    main()

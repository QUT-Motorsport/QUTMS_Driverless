#!/usr/bin/env python3
"""where the car leaves the planned path and why

    python3 tools/analytics/path_tracking.py bags/trackdrive-*.mcap
"""

import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from analytics import carconfig, cone_map, plots, slam  # noqa: E402
from analytics import tracking as tr  # noqa: E402
from analytics.bag import read_bag  # noqa: E402
from analytics.geometry import pose_sources  # noqa: E402

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
TOPICS = [
    "/tf",
    "/imu/odometry",
    "/lidar/cone_detection",
    "/control/nav_cmd_vel",
    "/control/driving_command",
    "/planning/midline_path",
]


def analyse(path, control_ref, threshold):
    d = read_bag(path, topics=TOPICS)
    commit = carconfig.load(REPO, control_ref, d.start, d)["commit"]
    cfg = tr.ControlConfig.from_git(REPO, commit)
    cfg.source = f"{control_ref} at {commit}"
    if not d.has("midline", "drive_cmd", "cmd_vel", "ins_odom", "tf_track_odom"):
        return None, "missing path, command, slam or odometry topics"
    src = pose_sources(d)
    plans = tr.Plans(d)
    view = tr.controller_view(src["slam"], plans)
    phys = tr.physical_view(cone_map.load_cones(d))
    steer = tr.reconstruct_command(d, view, cfg)
    ach = tr.achieved_curvature(d)
    if len(ach["t"]) < 100:
        return None, "car barely moved"
    cmd = d.streams["drive_cmd"]
    model = tr.steering_model(cmd["t_rx"], cmd["steering"], ach)
    steer["straight_at"] = model["straight_at_command"]
    resid = tr.model_residual(cmd["t_rx"], cmd["steering"], ach, model)

    corr = slam.correction(d)
    jump = corr["car_step_m"]
    shifts = tr.plan_shifts(plans, src["slam"])
    jumps = {"t": corr["t"][1:], "size": jump, "plan_t": shifts["t"], "plan_size": shifts["shift"]}
    after_jump = tr.steering_response(cmd["t_rx"], cmd["steering"], jumps["t"], jump)
    after_shift = tr.steering_response(cmd["t_rx"], cmd["steering"], shifts["t"], shifts["shift"])

    lv = ~np.isnan(view["lateral"])
    moving = np.interp(view["t"], ach["t"], ach["speed"], left=0, right=0) > 0.8
    straight = moving & (np.abs(view["path_kappa"]) < 0.01)
    lat_at_phys = np.interp(phys["t"], view["t"][lv], view["lateral"][lv])
    hard = np.abs(resid) > np.percentile(np.abs(resid), 90)

    rows = []
    for a, b, peak in tr.episodes(view["t"][lv], view["lateral"][lv], threshold):
        rows.append(
            {
                "start_s": a - view["t"][0],
                "duration_s": b - a,
                "peak_m": peak,
                "cones_view_peak_m": tr.window_max(phys["t"], phys["offset"], a, b),
                "slam_jump_m": tr.window_max(jumps["t"], jump, a - 2, b),
                "plan_shift_m": tr.window_max(shifts["t"], shifts["shift"], a - 2, b),
                "lateral_steer": tr.window_max(steer["t"], steer["lateral_part"], a - 2, b),
                "steering_off_model": float(hard[(ach["t"] >= a - 2) & (ach["t"] <= b)].mean())
                if ((ach["t"] >= a - 2) & (ach["t"] <= b)).any()
                else 0.0,
                "t_bag": a,
            }
        )
    out = {
        "controller": {k: v for k, v in steer.items() if not isinstance(v, np.ndarray)},
        "steering_model": model,
        "slack": tr.slack(cmd["t_rx"], cmd["steering"], ach, model),
        "offset_on_straights_m": float(np.nanmedian(view["lateral"][straight])) if straight.any() else None,
        "offset_moving_p90_m": float(np.nanpercentile(np.abs(view["lateral"][moving]), 90)),
        "cones_view_median_m": float(np.median(phys["offset"])),
        "views_correlation": float(np.corrcoef(lat_at_phys, phys["offset"])[0, 1]),
        "after_slam_jump": {k: v for k, v in after_jump.items() if k != "rows"},
        "after_plan_shift": {k: v for k, v in after_shift.items() if k != "rows"},
        "episodes": rows,
    }
    extras = {"view": view, "phys": phys, "jumps": jumps, "steer": steer, "ach": ach, "predicted": ach["kappa"] - resid}
    return out, extras


def fmt(v, spec="{:+.2f}"):
    return "–" if v is None else spec.format(v)


def print_bag(name, m):
    c, s, sl = m["controller"], m["steering_model"], m["slack"]
    f = c["fitted"]
    print(f"\n=== {name}")
    print(
        f"  controller: {c['source']} formula match R2 {c['repo_r2']:.2f}; best fit command = {f['turn_gain']:+.2f} x turn "
        f"{f['lateral_gain']:+.2f} x lateral {f['offset']:+.1f} (R2 {f['r2']:.2f})"
    )
    print(
        f"  steering: delay {s['delay_s'] * 1e3:.0f} ms, drives straight at command {fmt(s['straight_at_command'], '{:+.1f}')}, "
        f"fit R2 {s['r2']:.2f}, slack {fmt(sl.get('width_command'), '{:.1f}')} command units"
    )
    print(
        f"  position: {fmt(m['offset_on_straights_m'])} m from path on straights, p90 |error| {m['offset_moving_p90_m']:.2f} m; "
        f"cones view median {m['cones_view_median_m']:+.2f} m, views agree r={m['views_correlation']:.2f}"
    )
    j, p = m["after_slam_jump"], m["after_plan_shift"]
    print(
        f"  steering change within 1 s: after {j['events']} slam jumps {fmt(j['change_per_m_median'], '{:.0f}')}/m, "
        f"after {p['events']} plan shifts {fmt(p['change_per_m_median'], '{:.0f}')}/m (typical step {j['typical_step']:.1f})"
    )
    if m["episodes"]:
        print(
            f"  {'off path at':>12s} {'for':>5s} {'peak':>6s} {'cones':>6s} {'slam jump':>9s} {'plan shift':>10s} {'lat steer':>9s} {'off model':>9s}"
        )
        for e in sorted(m["episodes"], key=lambda e: -e["peak_m"])[:8]:
            print(
                f"  {e['start_s']:10.1f} s {e['duration_s']:4.1f}s {e['peak_m']:5.2f}m {e['cones_view_peak_m']:5.2f}m "
                f"{e['slam_jump_m']:8.2f}m {e['plan_shift_m']:9.2f}m {e['lateral_steer']:9.1f} {e['steering_off_model'] * 100:8.0f}%"
            )


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("bags", nargs="+", help="bags to check")
    p.add_argument("--threshold", type=float, default=0.6, help="distance from path that counts as off path")
    p.add_argument("--out", help="output folder")
    p.add_argument("--control-ref", default="origin/dev/nav-review", help="branch the car's controller came from")
    p.add_argument("--no-plots", action="store_true")
    args = p.parse_args()

    for bag in dict.fromkeys(os.path.abspath(b) for b in args.bags):
        m, x = analyse(bag, args.control_ref, args.threshold)
        name = os.path.basename(bag)
        if m is None:
            print(f"\n=== {name}: skipped, {x}")
            continue
        print_bag(name, m)
        stem = os.path.splitext(name)[0]
        out_dir = os.path.join(args.out or os.path.join(os.path.dirname(bag), "reports"), stem)
        os.makedirs(out_dir, exist_ok=True)
        with open(os.path.join(out_dir, "path_tracking.json"), "w") as f:
            json.dump(m, f, indent=2, default=float)
        if not args.no_plots:
            plots.tracking_map(x["view"], os.path.join(out_dir, "tracking_map.png"))
            spans = [(e["t_bag"], e["t_bag"] + e["duration_s"], e["peak_m"]) for e in m["episodes"]]
            plots.tracking_timeline(
                x["view"], x["phys"], x["jumps"], spans, x["steer"], os.path.join(out_dir, "tracking_timeline.png")
            )
            plots.steering_fit(x["ach"], x["predicted"], os.path.join(out_dir, "steering_fit.png"))


if __name__ == "__main__":
    main()

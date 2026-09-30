#!/usr/bin/env python3
"""score sim runs like real bags: distance from the path and margin to the cones

    python3 tools/analytics/sim_eval.py bags/sims/<track>.npz bags/sims/<track>-<label>-*
"""

import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from analytics import limits  # noqa: E402
from analytics import tracking as tr  # noqa: E402
from analytics.bag import read_bag  # noqa: E402
from analytics.geometry import PoseSource  # noqa: E402


def score(pose, plans, cones, cmd_t, cmd):
    view = tr.controller_view(pose, plans)
    m = limits.margins(pose, cones)
    moving = m["speed"] > 0.8
    margin = np.fmin(m["left"], m["right"])
    ok = moving & ~np.isnan(margin)
    both = moving & ~np.isnan(m["left"]) & ~np.isnan(m["right"])
    vmoving = np.interp(view["t"], m["t"], m["speed"]) > 0.8
    straight = vmoving & (np.abs(view["path_kappa"]) < 0.01)
    lat = view["lateral"]
    return {
        "path_offset_straights_m": float(np.nanmedian(lat[straight])) if straight.any() else None,
        "path_error_p90_m": float(np.nanpercentile(np.abs(lat[vmoving]), 90)),
        "margin_p10_m": float(np.percentile(margin[ok], 10)) if ok.any() else None,
        "margin_min_m": float(margin[ok].min()) if ok.any() else None,
        "time_within_0.2m": float((margin[ok] < 0.2).mean()) if ok.any() else None,
        "nearest_cone_right": float(np.mean(m["right"][both] < m["left"][both])) if both.any() else None,
        "command_median": float(np.median(cmd[np.interp(cmd_t, m["t"], m["speed"]) > 0.8])),
        "distance_m": float(np.sum(np.hypot(np.diff(pose.x), np.diff(pose.y)))),
    }


def fmt(v, spec):
    return "–" if v is None else spec.format(v)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("track", help="sim track npz")
    p.add_argument("runs", nargs="+", help="sim recordings")
    args = p.parse_args()
    cones = np.load(args.track)["cones"]
    rows = []
    for run in args.runs:
        d = read_bag(run, topics=["/sim/truth", "/planning/midline_path", "/control/driving_command"])
        if not d.has("sim_truth", "midline", "drive_cmd"):
            print(f"{run}: missing topics")
            continue
        s = d.streams["sim_truth"]
        pose = PoseSource("truth", "sim truth", s["t"], s["x"], s["y"], s["yaw"])
        c = d.streams["drive_cmd"]
        rows.append((os.path.basename(run.rstrip("/")), score(pose, tr.Plans(d), cones, c["t_rx"], c["steering"])))
    cols = [
        ("path_offset_straights_m", "offset on straights", "{:+.2f} m"),
        ("path_error_p90_m", "path error p90", "{:.2f} m"),
        ("margin_p10_m", "cone margin p10", "{:+.2f} m"),
        ("margin_min_m", "cone margin min", "{:+.2f} m"),
        ("time_within_0.2m", "time within 0.2 m", "{:.1%}"),
        ("nearest_cone_right", "nearest cone right", "{:.0%}"),
        ("command_median", "median command moving", "{:+.1f}"),
        ("distance_m", "distance", "{:.0f} m"),
    ]
    width = max(len(n) for n, _ in rows) + 2
    print(f"{'':22s}" + "".join(f"{n[:width]:>{width}s}" for n, _ in rows))
    for key, label, spec in cols:
        print(f"{label:22s}" + "".join(f"{fmt(r[key], spec):>{width}s}" for _, r in rows))


if __name__ == "__main__":
    main()

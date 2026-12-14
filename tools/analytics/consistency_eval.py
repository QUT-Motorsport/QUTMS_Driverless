#!/usr/bin/env python3
"""pose consistency with cone maps and planned boundaries

    python3 tools/analytics/consistency_eval.py bags/<bag>.mcap bags/replay-*
"""

import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from analytics import consistency  # noqa: E402
from analytics.bag import read_bag  # noqa: E402
from analytics.geometry import PoseSource, slam_pose  # noqa: E402

TOPICS = [
    "/tf",
    "/recorded/tf",
    "/slam/cone_detection",
    "/recorded/slam/cone_detection",
    "/landmark_slam/cone_detection",
    "/landmark_slam/pose",
    "/imu/odometry",
    "/planning/blue_bounds",
    "/planning/yellow_bounds",
    "/recorded/planning/blue_bounds",
    "/recorded/planning/yellow_bounds",
]


def traces(d):
    """estimator name, its pose, its map"""
    s = d.streams
    replay = d.has("rec_tf_track_odom")
    out = []
    if replay and d.has("rec_tf_odom_base", "rec_slam_map"):
        out.append(("car on the day", slam_pose(s["rec_tf_odom_base"], s["rec_tf_track_odom"]), s["rec_slam_map"]))
    if d.has("tf_track_odom", "tf_odom_base", "slam_map"):
        out.append(
            (
                "slam_toolbox live" if replay else "car on the day",
                slam_pose(s["tf_odom_base"], s["tf_track_odom"]),
                s["slam_map"],
            )
        )
    if d.has("landmark_pose", "landmark_map"):
        lp = s["landmark_pose"]
        out.append(
            ("landmark slam", PoseSource("landmark", "", lp["t"], lp["x"], lp["y"], lp["yaw"]), s["landmark_map"])
        )
    return [(n, p, m) for n, p, m in out if p is not None]


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("bags", nargs="+", help="bags or replay recordings")
    p.add_argument("--out", help="results json")
    args = p.parse_args()
    results = {}
    print(f"{'run':44s} {'estimator':18s} {'outside':>8s} {'coverage':>9s} {'margin p10':>10s} {'unknown':>8s}")
    for bag in args.bags:
        d = read_bag(bag, topics=TOPICS)
        name = os.path.basename(bag.rstrip("/"))
        results[name] = {}
        for label, pose, stream in traces(d):
            prefix = "rec_" if label == "car on the day" and d.has("rec_tf_track_odom") else ""
            boundaries = None
            if label != "landmark slam" and d.has(prefix + "blue_bounds", prefix + "yellow_bounds"):
                boundaries = tuple(
                    consistency.Maps(d.streams[prefix + c], d.streams.get(prefix + c + "_frames"))
                    for c in ("blue_bounds", "yellow_bounds")
                )
            motion = None
            if d.has("ins_odom"):
                ins = d.streams["ins_odom"]
                motion = (ins["t"], np.hypot(ins["vx"], ins["vy"]))
            r = consistency.summary(
                consistency.corridor(pose, consistency.Maps(stream), boundaries=boundaries, motion=motion)
            )
            results[name][label] = r
            fmt = lambda v, spec: "–" if v is None else spec.format(v)  # noqa: E731
            print(
                f"{name:44s} {label:18s} {fmt(r['outside'], '{:.1%}'):>8s} {fmt(r['coverage_fraction'], '{:.1%}'):>9s} "
                f"{fmt(r['margin_p10_m'], '{:+.2f} m'):>10s} {r['unknown_samples']:8d}"
            )
    out = args.out or os.path.join(
        os.path.dirname(os.path.abspath(args.bags[0])), "reports", "consistency_eval_v2.json"
    )
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w") as f:
        json.dump(results, f, indent=2)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""make a sim track from a bag: cone map, speed profile and steering model

    python3 tools/analytics/sim_track.py bags/<bag>.mcap bags/sims/<name>.npz
"""

import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from analytics import cone_map, landmark_slam, steering  # noqa: E402
from analytics import tracking as tr  # noqa: E402
from analytics.bag import read_bag  # noqa: E402
from analytics.geometry import compose, pose_sources  # noqa: E402
from analytics.landmark_slam import _inverse  # noqa: E402


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("bag")
    p.add_argument("out")
    args = p.parse_args()

    d = read_bag(
        args.bag, topics=["/imu/odometry", "/lidar/cone_detection", "/sbg/ekf_nav", "/control/driving_command"]
    )
    src = pose_sources(d)
    nav = d.streams["sbg_ekf_nav"]
    res = landmark_slam.run(
        cone_map.load_cones(d),
        src["ins"],
        heading_ok=landmark_slam.heading_gate(
            nav["t"], nav["gps1_hdt_used"].astype(bool) & nav["heading_valid"].astype(bool)
        ),
    )
    pose = res.pose_source(src["ins"])

    # start where the car first moves, as the origin
    speed = pose.speed(pose.t)
    i0 = int(np.argmax(speed > 0.3))
    t0 = pose.t[max(i0 - 10, 0)]
    sx, sy, syaw, _ = pose.at(np.array([t0]))
    origin = _inverse((sx[0], sy[0], syaw[0]))
    cx, cy, _ = compose(origin, (res.landmarks[:, 0], res.landmarks[:, 1], 0.0))
    keep = pose.t >= t0
    px, py, _ = compose(origin, (pose.x[keep], pose.y[keep], 0.0))

    o = d.streams["ins_odom"]
    order = np.argsort(o["t"])
    ot, v = o["t"][order], np.hypot(o["vx"], o["vy"])[order]
    moving = ot >= t0
    ds = np.r_[0, np.cumsum(v[moving][1:] * np.diff(ot[moving]))]

    cmd = d.streams["drive_cmd"]
    model, quality = steering.fit(cmd["t_rx"], cmd["steering"], tr.achieved_curvature(d))
    names = list(steering.as_dict(model))
    np.savez(
        args.out,
        cones=np.c_[cx, cy],
        speed_distance=ds,
        speed=v[moving],
        steering_names=np.array(names),
        steering_values=np.array([getattr(model, n) for n in names]),
        start_time=t0,
        path=np.c_[px, py],
        path_t=pose.t[keep],
    )
    print(f"{len(cx)} cones, {ds[-1]:.0f} m, steering {model} (R2 {quality['r2']:.2f}) -> {args.out}")


if __name__ == "__main__":
    main()

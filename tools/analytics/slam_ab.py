#!/usr/bin/env python3
"""compare slam_toolbox with landmark slam on bags

    python3 tools/analytics/slam_ab.py bags/trackdrive-*.mcap
    python3 tools/analytics/slam_ab.py bags/<bag>.mcap --set meas_sigma=0.1 --set gate=13.8
"""

import argparse
from dataclasses import asdict
from importlib.metadata import version
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from analytics import cone_map, landmark_slam, plots, slam  # noqa: E402
from analytics.bag import read_bag  # noqa: E402
from analytics.geometry import PoseSource, pose_sources  # noqa: E402
from analytics.gtsam_slam import GtsamConfig  # noqa: E402

TOPICS = ["/imu/odometry", "/tf", "/lidar/cone_detection", "/sbg/ekf_nav"]
ROWS = [
    ("jumps", "correction jumps", "{:.0f}"),
    ("largest_jump_m", "largest jump (m)", "{:.2f}"),
    ("step_p50_m", "typical step (cm)", "{:.1f}", 100),
    ("step_p99_m", "p99 step (cm)", "{:.1f}", 100),
    ("large_corrections", "large corrections included", "{:.0f}"),
    ("max_yaw_deg", "max yaw correction (deg)", "{:.1f}"),
    ("transform_translation_change_m", "transform translation change (m)", "{:.2f}"),
    ("correction_travel_per_100m", "correction travel /100 m (m)", "{:.2f}"),
    ("local_m", "cone spread in a pass (cm)", "{:.1f}", 100),
    ("global_m", "cone spread whole bag (cm)", "{:.1f}", 100),
    ("cones", "associated cone groups", "{:.0f}"),
    ("update_ms", "update time (ms)", "{:.2f}"),
    ("update_p99_ms", "p99 update time (ms)", "{:.2f}"),
    ("update_max_ms", "max update time (ms)", "{:.2f}"),
]


def compare(path, cfg, out_root, plots_on=True, odom_source="ins", backend="ekf", graph_cfg=None):
    data = read_bag(path, topics=TOPICS)
    sources = pose_sources(data)
    cones = cone_map.load_cones(data)
    if cones is None or "ins" not in sources:
        print(f"skipping {os.path.basename(path)}: no cones or odometry")
        return None
    odom = sources["ins"]
    if odom_source == "ekf_tf":
        if not data.has("tf_odom_base"):
            raise ValueError("no recorded EKF odometry transform")
        ob = data.streams["tf_odom_base"]
        odom = PoseSource("odom", "recorded EKF odometry", ob["t"], ob["x"], ob["y"], ob["yaw"])
    gate = None
    if data.has("sbg_ekf_nav"):
        nav = data.streams["sbg_ekf_nav"]
        gate = landmark_slam.heading_gate(
            nav["t"], nav["gps1_hdt_used"].astype(bool) & nav["heading_valid"].astype(bool), cfg.heading_max_age
        )
    results, corr = {}, {}
    for engine in ("ekf", "gtsam") if backend == "both" else (backend,):
        name = "landmark" if engine == "ekf" else "gtsam"
        print(f"running {engine}: {os.path.basename(path)}", flush=True)
        res = landmark_slam.run(cones, odom, cfg, heading_ok=gate, backend=engine, graph_cfg=graph_cfg)
        results[name] = res
        sources[name] = res.pose_source(odom, name=name, description=f"{engine} landmark SLAM, online estimates")
        corr[name] = slam.correction_stats(res.t, *res.correction.T, odom)
    if "slam" in sources:
        corr["slam"] = slam.correction(data)
    out = {}
    spread, _ = cone_map.compare_sources(cones, sources, reference="ins", common_coverage=True)
    for name in [n for n in ("slam", "landmark", "gtsam") if n in sources]:
        out[name] = {**{k: v for k, v in corr[name].items() if not isinstance(v, np.ndarray)}, **spread[name]}
    if "slam" in out:
        out["slam"]["odometry_source"] = "ekf_tf"
    for name, res in results.items():
        out[name].update(
            odometry_source=odom_source,
            landmarks_in_map=len(res.landmarks),
            heading_prior_frames=int(gate(res.t).sum()) if gate is not None and cfg.heading_sigma > 0 else 0,
            update_ms=float(res.update_ms.mean()),
            update_p99_ms=float(np.percentile(res.update_ms, 99)),
            update_max_ms=float(res.update_ms.max()),
            diagnostics=res.diagnostics,
        )

    stem = os.path.splitext(os.path.basename(path.rstrip("/")))[0]
    out_dir = os.path.join(out_root or os.path.join(os.path.dirname(os.path.abspath(path)), "reports"), stem)
    os.makedirs(out_dir, exist_ok=True)
    for name, res in results.items():
        arrays = dict(
            t=res.t,
            online_pose=res.pose,
            correction=res.correction,
            landmarks=res.landmarks,
            landmark_sigma=res.landmark_sigma,
            update_ms=res.update_ms,
        )
        if res.optimised_pose is not None:
            arrays["optimised_pose"] = res.optimised_pose
        np.savez_compressed(os.path.join(out_dir, f"{name}_estimates.npz"), **arrays)
    with open(os.path.join(out_dir, "slam_ab.json"), "w") as f:
        json.dump(
            {
                "metric_version": 2,
                "bag": os.path.abspath(path),
                "comparison_type": "same_odometry" if odom_source == "ekf_tf" else "different_odometry_pipelines",
                "interpretation": "online corrections and cone consistency; no absolute positioning ground truth; heading prior reuses correlated odometry; optimised_pose uses future observations and is not scored as online output",
                "config": vars(cfg),
                "backend": backend,
                "gtsam_version": version("gtsam") if "gtsam" in results else None,
                "gtsam_config": asdict(graph_cfg or GtsamConfig()),
                "results": out,
            },
            f,
            indent=2,
            default=float,
        )
    if plots_on:
        plots.trajectories(
            {k: sources[k] for k in ("ins", "slam", "landmark", "gtsam") if k in sources},
            None,
            os.path.join(out_dir, "slam_ab_trajectories.png"),
        )
        plots.correction_compare(corr, os.path.join(out_dir, "slam_ab_correction.png"))
    return out


def fmt(value, spec, scale=1):
    return "–" if value is None else spec.format(value * scale)


def print_bag(name, out):
    print(f"\n=== {name}")
    names = [n for n in ("slam", "landmark", "gtsam") if n in out]
    print(f"  {'':30s}" + "".join(f"{n:>14s}" for n in names))
    for key, label, spec, *scale in ROWS:
        cells = [fmt(out.get(n, {}).get(key), spec, *scale) for n in names]
        print(f"  {label:30s}" + "".join(f"{c:>14s}" for c in cells))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("bags", nargs="+", help="bags to compare")
    p.add_argument("--set", action="append", default=[], metavar="NAME=VALUE", help="landmark slam setting")
    p.add_argument("--out", help="output folder")
    p.add_argument("--no-plots", action="store_true")
    p.add_argument(
        "--odom",
        choices=["ins", "ekf_tf"],
        default="ins",
        help="landmark odometry; ekf_tf matches the recorded toolbox input",
    )
    p.add_argument("--backend", choices=["ekf", "gtsam", "both"], default="ekf")
    p.add_argument("--huber-k", type=float, default=0.0, help="GTSAM measurement robust loss; zero disables")
    args = p.parse_args()
    cfg = landmark_slam.LandmarkSlamConfig.from_overrides(dict(s.split("=", 1) for s in args.set))
    graph_cfg = GtsamConfig(huber_k=args.huber_k)

    results = {}
    for bag in dict.fromkeys(os.path.abspath(b) for b in args.bags):
        out = compare(bag, cfg, args.out, not args.no_plots, args.odom, args.backend, graph_cfg)
        if out:
            results[os.path.basename(bag)] = out
            print_bag(os.path.basename(bag), out)

    if len(results) > 1:
        print("\n=== all bags (median)")
        names = [n for n in ("slam", "landmark", "gtsam") if any(n in r for r in results.values())]
        print(f"  {'':30s}" + "".join(f"{n:>14s}" for n in names))
        for key, label, spec, *scale in ROWS:
            cells = []
            for n in names:
                vals = [r[n][key] for r in results.values() if n in r and r[n].get(key) is not None]
                cells.append(fmt(float(np.median(vals)) if vals else None, spec, *scale))
            print(f"  {label:30s}" + "".join(f"{c:>14s}" for c in cells))


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""compare early and refined cone maps on withheld sightings"""

import argparse
from dataclasses import asdict
import json
from pathlib import Path

from analytics.bag import read_bag
from analytics.cone_map import load_cones
from analytics.geometry import pose_sources
from analytics.landmark_slam import LandmarkSlamConfig, heading_gate
from analytics.refinement import checkpoints, reference_labels, spacing_errors
import numpy as np
import rosbag2_py

from rclpy.serialization import deserialize_message

from std_msgs.msg import UInt8


def lap_events(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap" if str(path).endswith(".mcap") else ""),
        rosbag2_py.ConverterOptions("", ""),
    )
    if "/system/laps_completed" not in {t.name for t in reader.get_all_topics_and_types()}:
        return []
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/system/laps_completed"]))
    events = []
    while reader.has_next():
        _, raw, t = reader.read_next()
        events.append((t * 1e-9, int(deserialize_message(raw, UInt8).data)))
    return events


def evaluate(path, out, cfg=None):
    cfg = cfg or LandmarkSlamConfig()
    data = read_bag(str(path), topics=["/imu/odometry", "/lidar/cone_detection", "/sbg/ekf_nav"])
    cones = load_cones(data)
    sources = pose_sources(data)
    if cones is None or "ins" not in sources:
        raise ValueError("refinement requires cone detections and INS odometry")
    odom = sources["ins"]
    start, end = max(cones.t.min(), odom.t.min()), min(cones.t.max(), odom.t.max())
    training_end = start + 0.8 * (end - start)
    events = lap_events(path)
    completed = [t for t, count in events if count > 0 and start + 30 < t < start + 0.7 * (end - start)]
    early_end = completed[0] if completed else start + 0.5 * (end - start)
    gate = None
    if data.has("sbg_ekf_nav"):
        nav = data.streams["sbg_ekf_nav"]
        gate = heading_gate(
            nav["t"], nav["heading_valid"].astype(bool) & nav["gps1_hdt_used"].astype(bool), cfg.heading_max_age
        )
    labels, centers = reference_labels(cones, odom, early_end)
    models = {}
    for backend in ("ekf", "gtsam"):
        print(f"refinement {backend}: {Path(path).name}", flush=True)
        models[backend] = checkpoints(cones, odom, cfg, labels, early_end, training_end, gate, backend)
    score = spacing_errors(cones, labels, training_end, models)
    report = {
        "bag": str(Path(path).resolve()),
        "config": asdict(cfg),
        "protocol": "early map versus refined map; final 20 percent of time withheld from both estimators; simultaneous cone-pair distances need no car pose",
        "limitations": "Reference identities are inferred from early INS projections and accepted training matches, not surveyed truth. Pair observations are correlated. No complete held-out lap is claimed. Missing and ambiguous identities reduce reported coverage. Spacing tests local geometry, not absolute pose or full track topology.",
        "early_checkpoint_source": "first recorded lap completion"
        if completed
        else "50 percent of covered time; no suitable lap completion",
        "early_end_seconds": early_end - start,
        "training_end_seconds": training_end - start,
        "covered_duration_seconds": end - start,
        "lap_events_seconds": [(t - start, c) for t, c in events],
        "reference_cones": len(centers),
        "results": score,
        "training": {
            k: {
                "frames": m["training_frames"],
                "heading_frames": m["heading_frames"],
                "last_timestamp": m["refined"]["t"],
            }
            for k, m in models.items()
        },
    }
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    (out / "refinement.json").write_text(json.dumps(report, indent=2) + "\n")
    arrays = {"reference_centers": centers}
    for name, model in models.items():
        arrays[f"{name}_early"] = model["early"]["map"]
        arrays[f"{name}_refined"] = model["refined"]["map"]
        arrays[f"{name}_identities"] = np.array(sorted(model["early"]["identities"].items()), dtype=int).reshape(-1, 2)
    np.savez_compressed(out / "refinement_maps.npz", **arrays)
    print(json.dumps({k: v for k, v in score.items() if k != "pairs"}, indent=2), flush=True)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag")
    parser.add_argument("--out", required=True)
    parser.add_argument("--set", action="append", default=[], metavar="NAME=VALUE")
    args = parser.parse_args()
    cfg = LandmarkSlamConfig.from_overrides(dict(s.split("=", 1) for s in args.set))
    evaluate(args.bag, args.out, cfg)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""rescore experiments over common intervals and collect the results"""

import argparse
import hashlib
import json
from pathlib import Path

from analytics.bag import read_bag
from analytics.cone_map import load_cones
from ekf_eval import score
import numpy as np
import yaml


def rescore(bag, experiments):
    ref = read_bag(str(bag), topics=["/imu/odometry", "/lidar/cone_detection", "/sbg/gps_vel"])
    runs = {}
    for experiment in experiments:
        for run in sorted(experiment.glob("run_*")):
            if not run.is_dir() or not (run / "metadata.yaml").exists():
                continue
            label = run.name.removeprefix("run_")
            config = experiment / ("ekf_" + label + ".yaml")
            if not config.exists():
                continue
            data = read_bag(str(run), topics=["/ekf/odometry/filtered"])
            if not data.has("ekf_run"):
                continue
            if label in runs:
                raise ValueError(f"duplicate variant {label}; select one experiment or use repeat labels")
            runs[label] = (run, config, data.streams["ekf_run"])
    if not runs:
        raise ValueError(f"no completed EKF runs for {bag}")
    ins = ref.streams["ins_odom"]
    start = max([ins["t"].min()] + [s["t"].min() for _, _, s in runs.values()])
    end = min([ins["t"].max()] + [s["t"].max() for _, _, s in runs.values()])
    cones = load_cones(ref)
    if cones is not None:
        common = (cones.t >= start + 1) & (cones.t <= end - 1)
        for _, _, s in runs.values():
            t = np.unique(s["t"])
            idx = np.clip(np.searchsorted(t, cones.t), 1, len(t) - 1)
            common &= (t[idx] - t[idx - 1]) <= 0.1
        cones = cones.subset(common)
    results = {}
    for label, (run, config, stream) in runs.items():
        print(f"scoring {bag.name}: {label}", flush=True)
        raw = config.read_bytes()
        params = yaml.safe_load(raw)["odom_filter_node"]["ros__parameters"]
        metrics = score(str(run), ref, cones, window=(start, end))
        flags = []
        if metrics["rate_hz"] < 0.8 * params["frequency"]:
            flags.append("output below 80% of configured rate")
        if metrics["sample_coverage_fraction"] < 0.95:
            flags.append("more than 5% of the interval has output gaps over 100 ms")
        if metrics["input_coverage_fraction"] < 0.98:
            flags.append("common interval covers less than 98% of the input bag")
        results[label] = {
            **metrics,
            "quality_flags": flags,
            "run": str(run.resolve()),
            "config": str(config.resolve()),
            "config_sha256": hashlib.sha256(raw).hexdigest(),
            "twist0": params["twist0"],
            "twist0_config": params["twist0_config"],
            "odom0_config": params["odom0_config"],
        }
    return {
        "bag": str(bag.resolve()),
        "common_start": float(start),
        "common_end": float(end),
        "common_cone_detections": len(cones.t) if cones is not None else 0,
        "results": results,
    }


def fmt(value, digits=3, scale=1):
    return "–" if value is None else f"{value * scale:.{digits}f}"


def write(root, ekf):
    slam = {}
    for mode in ("slam_heading", "slam_no_heading", "slam_same_odom"):
        slam[mode] = {p.parent.name: json.loads(p.read_text()) for p in sorted((root / mode).glob("*/slam_ab.json"))}
    for bags in slam.values():
        for group in bags.values():
            results = group["results"]
            landmark = results["landmark"]
            if (
                "landmarks_in_map" not in landmark
                and landmark.get("association_reference") == "ins"
                and "slam" in results
            ):
                landmark["landmarks_in_map"] = landmark["cones"]
                landmark["cones"] = results["slam"]["cones"]
    positioning = {
        p.parent.name: json.loads(p.read_text()) for p in sorted((root / "positioning").glob("*/metrics.json"))
    }
    consistency_file = root / "consistency_eval.json"
    consistency = json.loads(consistency_file.read_text()) if consistency_file.exists() else {}
    out = {"metric_version": 2, "ekf": ekf, "slam": slam, "positioning": positioning, "consistency": consistency}
    (root / "comparison.json").write_text(json.dumps(out, indent=2))
    lines = [
        "# Corrected positioning comparison",
        "",
        "Version 2 metrics supersede earlier reports.",
        "",
        "These bags have no independent position ground truth. INS and GNSS agreement, map consistency, "
        "and correction smoothness answer different questions. They cannot establish absolute accuracy.",
        "",
        "## EKF",
        "",
        "Each bag is scored over the same time interval and cone detections for all variants. "
        "Gaps longer than 100 ms are excluded from agreement metrics and reported as missing coverage. "
        "These results contain one full playback per variant on each bag; small differences do not establish a ranking.",
        "",
    ]
    for name, group in ekf.items():
        lines += [
            f"### {name}",
            "",
            f"Common cone detections: {group['common_cone_detections']}.",
            "",
            "| Variant | INS speed difference p95 (m/s) | GNSS speed difference p95 (m/s) | Cone spread (cm) | Second difference p99 (mm) | Output Hz | Coverage |",
            "|---|---|---|---|---|---|---|",
        ]
        for label, r in group["results"].items():
            lines.append(
                f"| {label} | {fmt(r['ins_speed_difference_p95_mps'])} | {fmt(r['gnss_speed_difference_p95_mps'])} | "
                f"{fmt(r['cone_spread_cm'], 1)} | {fmt(r['position_second_difference_p99_mm'], 1)} | "
                f"{fmt(r['rate_hz'], 1)} | {fmt(r['sample_coverage_fraction'], 1, 100)}% |"
            )
        lines += [""]
        for label, r in group["results"].items():
            if r["quality_flags"]:
                lines.append(f"- {label}: {'; '.join(r['quality_flags'])}.")
        baseline, relay = group["results"].get("car"), group["results"].get("relay")
        if baseline and relay:
            lines += [
                "",
                f"Relay versus old input: INS speed difference p95 {fmt(baseline['ins_speed_difference_p95_mps'])} → "
                f"{fmt(relay['ins_speed_difference_p95_mps'])} m/s; cone spread {fmt(baseline['cone_spread_cm'],1)} → "
                f"{fmt(relay['cone_spread_cm'],1)} cm. Better input agreement does not establish better positioning.",
            ]
        lines += [""]
    lines += [
        "## SLAM",
        "",
        "The default landmark pipeline uses INS odometry; recorded toolbox uses EKF odometry. "
        "Only `slam_same_odom` gives both algorithms the recorded EKF input. Cone associations use INS and are "
        "shared with common coverage. They remain vulnerable to INS association errors and reuse SLAM's detector.",
        "",
        "| Mode | Bag | Toolbox p99 car correction (m) | Landmark p99 car correction (m) | Toolbox local spread (cm) | Landmark local spread (cm) | Toolbox whole-bag spread (cm) | Landmark whole-bag spread (cm) | Heading-prior frames |",
        "|---|---|---|---|---|---|---|---|---|",
    ]
    for mode, bags in slam.items():
        for name, group in bags.items():
            a, b = group["results"].get("slam", {}), group["results"]["landmark"]
            lines.append(
                f"| {mode} | {name} | {fmt(a.get('step_p99_m'))} | {fmt(b.get('step_p99_m'))} | "
                f"{fmt(a.get('local_m'),1,100)} | {fmt(b.get('local_m'),1,100)} | {fmt(a.get('global_m'),1,100)} | {fmt(b.get('global_m'),1,100)} | {b.get('heading_prior_frames',0)} |"
            )
    lines += [
        "",
        "All large corrections are included. A correction is measured by applying the old and new transforms "
        "to the same car pose. It does not establish a physical movement, a restart or absolute drift. A smoother "
        "landmark result can still have a worse map. The heading prior reuses INS information; it is not independent "
        "dual-antenna fusion.",
        "",
        "## Planned-boundary consistency",
        "",
        "| Bag / replay | Estimator | Outside among scored samples | Coverage | Possible outside fraction including unknowns |",
        "|---|---|---|---|---|",
    ]
    for name, estimators in consistency.items():
        for label, r in estimators.items():
            lines.append(
                f"| {name} | {label} | {fmt(r['outside'],1,100)}% | {fmt(r['coverage_fraction'],1,100)}% | "
                f"{fmt(r['outside_fraction_lower_bound'],1,100)}–{fmt(r['outside_fraction_upper_bound'],1,100)}% |"
            )
    lines += [
        "",
        "These boundaries come from the planner and can contain virtual cones. Unknown samples remain unknown. "
        "Unlabelled landmark maps do not establish a corridor. This cannot measure the cart's true footprint or "
        "separate steering hardware error from localisation error.",
        "",
        "## What the data can support",
        "",
        "- Keep the working velocity message connection; choose further fusion changes using both agreement and map consistency.",
        "- Treat zero yaw-rate covariance as missing uncertainty information, not proof of exact yaw rate. Compare velocity-only variants before choosing weights.",
        "- Keep landmark SLAM as a comparison until repeated laps, map quality and failure recovery support replacing the current algorithm.",
        "- Do not average two SLAM outputs as independent measurements: they share odometry and detections. Test failure detection and correlated fusion first.",
        "- Use a measured boundary or independent pose reference to establish actual positioning accuracy and track exits.",
        "",
    ]
    (root / "comparison.md").write_text("\n".join(lines))
    print(root / "comparison.md", flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("--ekf", action="append", nargs=2, metavar=("BAG", "EXPERIMENT"), default=[])
    args = p.parse_args()
    grouped = {}
    for bag, experiment in args.ekf:
        grouped.setdefault(Path(bag).resolve(), []).append(Path(experiment))
    ekf = {bag.stem: rescore(bag, experiments) for bag, experiments in grouped.items()}
    if not grouped and (args.root / "comparison.json").exists():
        ekf = json.loads((args.root / "comparison.json").read_text())["ekf"]
    args.root.mkdir(parents=True, exist_ok=True)
    write(args.root, ekf)


if __name__ == "__main__":
    main()

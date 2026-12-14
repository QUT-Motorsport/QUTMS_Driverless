#!/usr/bin/env python3
"""run SLAM comparisons across bags with a bounded worker pool"""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent


def inspect_bag(path):
    import rosbag2_py

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap" if path.suffix == ".mcap" else ""),
        rosbag2_py.ConverterOptions("", ""),
    )
    topics = {t.name: t.type for t in reader.get_all_topics_and_types()}
    required = {
        "/lidar/cone_detection": "driverless_msgs/msg/ConeDetectionStamped",
        "/imu/odometry": "nav_msgs/msg/Odometry",
    }
    missing = [f"{name} ({kind})" for name, kind in required.items() if topics.get(name) != kind]
    return topics, missing


def execute(command, log, timeout):
    env = dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", MKL_NUM_THREADS="1")
    with log.open("w") as stream:
        process = subprocess.Popen(command, stdout=stream, stderr=subprocess.STDOUT, env=env, start_new_session=True)
        try:
            return process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
            stream.write(f"\nTimed out after {timeout} seconds\n")
            return 124


def run_bag(path, out, timeout):
    folder = out / path.stem
    folder.mkdir()
    result = {"bag": str(path), "folder": str(folder), "runs": {}, "status": "running"}
    try:
        topics, missing = inspect_bag(path)
        result["input_topics"] = topics
        if missing:
            result.update(status="skipped", reason="missing required input: " + ", ".join(missing))
        else:
            variants = [("ins_heading", []), ("same_odom", ["--odom", "ekf_tf", "--set", "heading_sigma=0"])]
            for name, args in variants:
                if name == "same_odom" and "/tf" not in topics:
                    result["runs"][name] = {"status": "skipped", "reason": "no recorded TF"}
                    continue
                command = [
                    sys.executable,
                    str(HERE / "slam_ab.py"),
                    str(path),
                    "--backend",
                    "both",
                    "--no-plots",
                    "--out",
                    str(folder / name),
                    *args,
                ]
                started = time.monotonic()
                code = execute(command, folder / f"{name}.log", timeout)
                report = folder / name / path.stem / "slam_ab.json"
                result["runs"][name] = {
                    "status": "complete" if code == 0 and report.exists() else "failed",
                    "exit_code": code,
                    "elapsed_seconds": time.monotonic() - started,
                    "command": command,
                    "report": str(report),
                }
            command = [sys.executable, str(HERE / "map_refinement.py"), str(path), "--out", str(folder / "refinement")]
            started = time.monotonic()
            code = execute(command, folder / "refinement.log", timeout)
            report = folder / "refinement/refinement.json"
            result["runs"]["refinement"] = {
                "status": "complete" if code == 0 and report.exists() else "failed",
                "exit_code": code,
                "elapsed_seconds": time.monotonic() - started,
                "command": command,
                "report": str(report),
            }
            result["status"] = "failed" if any(r["status"] == "failed" for r in result["runs"].values()) else "complete"
    except Exception as exc:
        result.update(status="failed", reason=f"{type(exc).__name__}: {exc}")
    (folder / "manifest.json").write_text(json.dumps(result, indent=2) + "\n")
    return result


def cleanup_intermediates(results, out):
    """delete only successful dense trajectory exports listed by this run"""
    removed = []
    for result in results:
        if result["status"] != "complete":
            continue
        for name in ("ins_heading", "same_odom"):
            run = result["runs"].get(name, {})
            if run.get("status") != "complete":
                continue
            folder = Path(run["report"]).parent
            for filename in ("landmark_estimates.npz", "gtsam_estimates.npz"):
                path = folder / filename
                if path.is_symlink() or not path.resolve().is_relative_to(out.resolve()):
                    raise ValueError(f"refusing cleanup outside run directory: {path}")
                if path.is_file():
                    removed.append({"path": str(path), "bytes": path.stat().st_size})
                    path.unlink()
    return removed


def number(value, scale=1):
    return "—" if value is None else f"{value*scale:.2f}"


def summarize(results, out, workers):
    report = {"workers": workers, "bags": results, "online": {}, "refinement": {}}
    lines = [
        "# GTSAM batch comparison",
        "",
        f"Workers: {workers}. Original bags are unchanged. Timing reflects concurrent workstation load, not a car-computer benchmark.",
        "",
        "## Input coverage",
        "",
        "| Bag | Status | Notes |",
        "|---|---|---|",
    ]
    for result in results:
        lines.append(f"| {Path(result['bag']).name} | {result['status']} | {result.get('reason', '')} |")
    for variant in ("ins_heading", "same_odom"):
        lines += [
            "",
            f"## Online estimates: {variant}",
            "",
            "Cone spread measures consistency, not absolute positioning accuracy. All backends use common scoring associations and coverage within each bag.",
            "",
            "| Bag | Valid heading frames | Toolbox whole-bag spread (cm) | EKF spread (cm) | GTSAM spread (cm) | EKF / GTSAM correction p99 (cm) |",
            "|---|---:|---:|---:|---:|---|",
        ]
        for result in results:
            run = result["runs"].get(variant, {})
            if run.get("status") != "complete":
                continue
            data = json.loads(Path(run["report"]).read_text())
            report["online"].setdefault(variant, {})[result["bag"]] = data
            r = data["results"]
            lines.append(
                f"| {Path(result['bag']).name} | {r['gtsam']['heading_prior_frames']} | {number(r.get('slam', {}).get('global_m'), 100)} | {number(r['landmark']['global_m'], 100)} | {number(r['gtsam']['global_m'], 100)} | {number(r['landmark']['step_p99_m'], 100)} / {number(r['gtsam']['step_p99_m'], 100)} |"
            )
    lines += [
        "",
        "## Map refinement on withheld observations",
        "",
        "The final 20% of covered time is withheld from both estimators. Earlier maps are compared with maps refined up to that cutoff, using the same persistent cone identities. Simultaneous cone-pair spacing does not use estimated car pose. Reported errors are medians of per-pair mean absolute errors.",
        "",
        "| Bag | Test status | Unique pairs | Detection coverage | EKF early → refined (cm) | GTSAM early → refined (cm) |",
        "|---|---|---:|---:|---|---|",
    ]
    for result in results:
        run = result["runs"].get("refinement", {})
        if run.get("status") != "complete":
            continue
        data = json.loads(Path(run["report"]).read_text())
        report["refinement"][result["bag"]] = data
        s = data["results"]
        cells = [
            " → ".join(number(s["models"][m][stage]["median_pair_error_m"], 100) for stage in ("early", "refined"))
            for m in ("ekf", "gtsam")
        ]
        lines.append(
            f"| {Path(result['bag']).name} | {s['status']} | {s['unique_pairs']} | {s['detection_coverage']:.1%} | {cells[0]} | {cells[1]} |"
        )
    lines += [
        "",
        "Reference identities come from early INS projections and accepted training associations. They are not surveyed truth. Unmapped or ambiguous observations are reflected in coverage. Pair observations are correlated. A temporal checkpoint is not automatically a completed lap; each refinement report records the lap events and checkpoint choice. The test measures local map spacing, not absolute pose, global topology or physical steering performance.",
        "",
        "JSON reports include individual pair errors, history revision magnitudes and reacquisition counts. Each bag has command manifests and logs. Sparse map snapshots are retained. Dense trajectory exports may be removed with --cleanup-intermediates only after successful reports are written.",
        "",
    ]
    (out / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    (out / "summary.md").write_text("\n".join(lines))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+")
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--timeout", type=float, default=1800, help="seconds per experiment")
    parser.add_argument("--out", type=Path)
    parser.add_argument("--cleanup-intermediates", action="store_true")
    args = parser.parse_args()
    if args.workers < 1 or args.timeout <= 0:
        parser.error("workers and timeout must be positive")
    bags = sorted({Path(p).resolve() for p in args.bags})
    if len({p.stem for p in bags}) != len(bags):
        parser.error("bag names must be unique in a batch")
    out = (
        args.out or Path("bags/reports/gtsam_batch") / datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    ).resolve()
    out.mkdir(parents=True, exist_ok=False)
    print(f"Reports: {out}", flush=True)
    results = []
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        futures = {pool.submit(run_bag, p, out, args.timeout): p for p in bags}
        for future in as_completed(futures):
            result = future.result()
            results.append(result)
            print(
                f"[{len(results)}/{len(bags)}] {Path(result['bag']).name}: {result['status']} {result.get('reason', '')}",
                flush=True,
            )
    results.sort(key=lambda r: r["bag"])
    summarize(results, out, args.workers)
    if args.cleanup_intermediates:
        removed = cleanup_intermediates(results, out)
        (out / "cleanup.json").write_text(json.dumps(removed, indent=2) + "\n")
        print(
            f"Removed {len(removed)} dense exports ({sum(r['bytes'] for r in removed)/1024**2:.1f} MiB); kept reports, logs and sparse maps.",
            flush=True,
        )
    print(out / "summary.md", flush=True)
    return int(any(r["status"] == "failed" for r in results))


if __name__ == "__main__":
    raise SystemExit(main())

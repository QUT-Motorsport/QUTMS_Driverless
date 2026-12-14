#!/usr/bin/env python3
"""run the car's ekf on a bag with different configs and score each

    python3 tools/analytics/ekf_eval.py bags/<bag>.mcap
    python3 tools/analytics/ekf_eval.py bags/<bag>.mcap --variants car relay --jobs 2
"""

import argparse
from concurrent.futures import ThreadPoolExecutor
import copy
from datetime import datetime, timezone
import hashlib
import json
import os
import signal
import subprocess
import sys
import time

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from analytics import cone_map  # noqa: E402
from analytics.bag import read_bag  # noqa: E402
from analytics.geometry import PoseSource, wrap  # noqa: E402
from analytics.msgs import CONVERTERS, odometry  # noqa: E402

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
EKF_CONFIG = os.path.join(REPO, "src", "navigation", "nav_bringup", "config", "localisation_params.yaml")
CONVERTERS.setdefault("/ekf/odometry/filtered", odometry("ekf_run"))

TWIST = [False, False, False, False, False, False, True, True, False, False, False, True, False, False, False]
VARIANTS = {
    # previous config, twist0 has the wrong message type
    "car": lambda p: {**p, "twist0": "imu/velocity", "twist0_config": TWIST},
    # velocity from the relay, car frame
    "relay": lambda p: {**p, "twist0": "imu/body_twist", "twist0_config": TWIST},
    # velocity without the zero-variance yaw rate
    "relay_vx_vy": lambda p: {**p, "twist0": "imu/body_twist", "twist0_config": TWIST[:11] + [False] + TWIST[12:]},
    # yaw and velocity without the ins position updates
    "relay_yaw_velocity": lambda p: {
        **p,
        "twist0": "imu/body_twist",
        "twist0_config": TWIST[:11] + [False] + TWIST[12:],
        "odom0_config": [False] * 5 + [True] + [False] * 9,
    },
    # no sideways speed
    "relay_vx_wz": lambda p: {**p, "twist0": "imu/body_twist", "twist0_config": TWIST[:7] + [False] + TWIST[8:]},
}


def write_variant(name, out_dir, cfg=None, output_name=None):
    if cfg is None:
        with open(EKF_CONFIG) as f:
            cfg = yaml.safe_load(f)
    params = copy.deepcopy(cfg["odom_filter_node"]["ros__parameters"])
    params = VARIANTS[name](params)
    path = os.path.join(out_dir, f"ekf_{output_name or name}.yaml")
    with open(path, "w") as f:
        yaml.safe_dump({"odom_filter_node": {"ros__parameters": params}}, f)
    return path


def wait_ready(domain, procs, relay, start_time, timeout=40):
    """wait for the filter and recorder to connect"""
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor

    from rosgraph_msgs.msg import Clock

    context = Context()
    rclpy.init(context=context, domain_id=domain)
    node = rclpy.create_node(f"ekf_eval_ready_{domain}", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    clock_pub = node.create_publisher(Clock, "/clock", 10)
    clock = Clock()
    clock.clock.sec = int(start_time)
    clock.clock.nanosec = int((start_time - int(start_time)) * 1e9)
    deadline = time.monotonic() + timeout
    try:
        while time.monotonic() < deadline:
            clock_pub.publish(clock)
            if any(p.poll() is not None for p in procs):
                raise RuntimeError("a replay process exited; see run logs")
            ready = (
                node.count_subscribers("/imu/odometry") >= 2
                and node.count_publishers("/ekf/odometry/filtered") >= 1
                and node.count_subscribers("/ekf/odometry/filtered") >= 1
            )
            if relay:
                ready = ready and node.count_subscribers("/imu/body_twist") >= 1
            if ready:
                return
            executor.spin_once(timeout_sec=0.1)
        raise RuntimeError("filter or recorder did not connect; see run logs")
    finally:
        executor.shutdown()
        node.destroy_node()
        context.shutdown()


def run_variant(bag, params_file, out, rate, domain):
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain))
    sim = ["--ros-args", "-p", "use_sim_time:=true"]
    with open(params_file) as f:
        params = yaml.safe_load(f)["odom_filter_node"]["ros__parameters"]
    commands = [
        ("urdf", ["ros2", "launch", "vehicle_urdf", "robot_description.launch.py", "display_car:=false"]),
        ("relay", ["ros2", "run", "nav_bringup", "ins_twist_relay_node.py", *sim]),
        (
            "ekf",
            [
                "ros2",
                "run",
                "robot_localization",
                "ekf_node",
                *sim,
                "--params-file",
                params_file,
                "-r",
                "__node:=odom_filter_node",
                "-r",
                "odometry/filtered:=/ekf/odometry/filtered",
            ],
        ),
        ("record", ["ros2", "bag", "record", "--use-sim-time", "-s", "mcap", "-o", out, "/ekf/odometry/filtered"]),
    ]
    procs, logs = [], []
    try:
        for name, command in commands:
            log = open(out + "_" + name + ".log", "w")
            logs.append(log)
            procs.append(
                subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            )
        import rosbag2_py

        metadata = rosbag2_py.Info().read_metadata(bag, "mcap" if bag.endswith(".mcap") else "")
        start_time = metadata.starting_time.nanoseconds * 1e-9 - 1
        wait_ready(domain, procs, params["twist0"] == "imu/body_twist", start_time)
        with open(out + "_play.log", "w") as log:
            subprocess.run(
                [
                    "ros2",
                    "bag",
                    "play",
                    bag,
                    "--clock",
                    "200",
                    "--rate",
                    str(rate),
                    "--disable-keyboard-controls",
                    "--topics",
                    "/imu/odometry",
                    "/imu/velocity",
                    "/imu/data",
                ],
                env=env,
                stdout=log,
                stderr=subprocess.STDOUT,
                check=True,
            )
        if any(p.poll() is not None for p in procs):
            raise RuntimeError("a replay process exited during playback; see run logs")
        time.sleep(1)
    finally:
        for p in reversed(procs):
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
        for p in reversed(procs):
            try:
                p.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait(timeout=5)
        for log in logs:
            log.close()


def score(run, ref, cones, window=None):
    d = read_bag(run, topics=["/ekf/odometry/filtered"])
    if not d.has("ekf_run"):
        raise ValueError(f"no filter output in {run}")
    e, o = d.streams["ekf_run"], ref.streams["ins_odom"]
    # keep the last output at each timestamp
    order = np.argsort(e["t"], kind="stable")
    e = {k: v[order] for k, v in e.items()}
    unique = np.r_[np.diff(e["t"]) > 0, True]
    e = {k: v[unique] for k, v in e.items()}
    order = np.argsort(o["t"], kind="stable")
    o = {k: v[order] for k, v in o.items()}
    lo, hi = max(e["t"][0], o["t"][0]), min(e["t"][-1], o["t"][-1])
    if window is not None:
        lo, hi = max(lo, window[0]), min(hi, window[1])
    tt = np.arange(lo + 1, hi - 1, 0.02)
    if len(tt) < 3:
        raise ValueError("not enough overlapping filter and INS data")
    dt = np.diff(e["t"])
    idx = np.searchsorted(e["t"], tt, side="right")
    idx = np.clip(idx, 1, len(e["t"]) - 1)
    covered = e["t"][idx] - e["t"][idx - 1] <= 0.1
    ins_speed = np.hypot(o["vx"], o["vy"])
    ref_speed = np.interp(tt, o["t"], ins_speed)
    speed = np.interp(tt, e["t"], np.hypot(e["vx"], e["vy"]))
    moving = (ref_speed > 0.5) & covered
    err = speed[moving] - ref_speed[moving]
    lags = np.arange(-1.0, 1.01, 0.01)
    lag = None
    if moving.any():
        lag = float(
            lags[
                np.argmin([np.mean(np.abs(np.interp(tt[moving] - s, o["t"], ins_speed) - speed[moving])) for s in lags])
            ]
        )
    px, py = np.interp(tt, e["t"], e["x"]), np.interp(tt, e["t"], e["y"])
    second = np.hypot(np.diff(px, 2), np.diff(py, 2))
    second = second[covered[:-2] & covered[1:-1] & covered[2:]]
    wz = np.interp(tt, e["t"], e["wz"])
    wz_ref = np.interp(tt, o["t"], o["wz"])
    pose = PoseSource("ekf", "ekf", e["t"], e["x"], e["y"], e["yaw"])
    spread = None
    association = None
    if cones is not None:
        cones = cones.subset((cones.t >= lo + 1) & (cones.t <= hi - 1))
        ins_pose = PoseSource("ins", "ins", o["t"], o["x"], o["y"], o["yaw"])
        spread_data, _ = cone_map.compare_sources(
            cones, {"ins": ins_pose, "ekf": pose}, reference="ins", common_coverage=True
        )
        spread = spread_data["ekf"]["local_m"]
        association = 1 - spread_data["ekf"]["unassociated_fraction"]
    gnss_diff, gnss_n = None, 0
    if ref.has("sbg_gps_vel"):
        g = ref.streams["sbg_gps_vel"]
        valid = (g["status"] == 0) & (g["type"] >= 2) & (g["t"] >= lo) & (g["t"] <= hi)
        gt = g["t"][valid]
        if len(gt):
            gi = np.clip(np.searchsorted(e["t"], gt), 1, len(e["t"]) - 1)
            good = e["t"][gi] - e["t"][gi - 1] <= 0.1
            diff = np.interp(gt, e["t"], np.hypot(e["vx"], e["vy"])) - np.hypot(g["vx"][valid], g["vy"][valid])
            gnss_n = int(good.sum())
            gnss_diff = float(np.percentile(np.abs(diff[good]), 95)) if gnss_n else None
    return {
        "rate_hz": float((len(e["t"]) - 1) / (e["t"][-1] - e["t"][0])),
        "overlap_s": float(hi - lo),
        "score_start": float(lo + 1),
        "score_end": float(hi - 1),
        "input_coverage_fraction": float((hi - lo) / (o["t"][-1] - o["t"][0])),
        "sample_coverage_fraction": float(covered.mean()),
        "output_gap_p99_s": float(np.percentile(dt, 99)),
        "moving_samples": int(moving.sum()),
        "ins_speed_difference_median_mps": float(np.median(err)) if moving.any() else None,
        "ins_speed_difference_p95_mps": float(np.percentile(np.abs(err), 95)) if moving.any() else None,
        "speed_dropouts": float(np.mean(speed[moving] < 0.5 * ref_speed[moving])) if moving.any() else None,
        "speed_lag_s": lag,
        "ins_yaw_rate_difference_std_rps": float(np.std(wz[moving] - wz_ref[moving])) if moving.any() else None,
        "position_second_difference_p99_mm": float(np.percentile(second, 99) * 1e3) if len(second) else None,
        "gnss_speed_difference_p95_mps": gnss_diff,
        "gnss_samples": gnss_n,
        "cone_spread_cm": spread * 100 if spread is not None else None,
        "cone_association_fraction": association,
        "cone_association_reference": "ins",
        "interpretation": "INS and GNSS agreement use correlated inputs; second difference is smoothness; cone spread is consistency; none is absolute accuracy",
    }


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("bag")
    p.add_argument("--variants", nargs="+", default=list(VARIANTS), choices=list(VARIANTS))
    p.add_argument("--rate", type=float, default=1.0, help="playback rate; use 1 for comparisons")
    p.add_argument("--domain", type=int, default=90, help="first isolated ros domain")
    p.add_argument("--jobs", type=int, default=1, help="variants run concurrently in different domains")
    p.add_argument("--repeats", type=int, default=1)
    p.add_argument("--out", help="output folder; each invocation creates a new experiment")
    p.add_argument("--score-only", help="rescore saved run_* recordings in this folder")
    args = p.parse_args()
    if args.rate <= 0 or args.repeats < 1 or args.jobs < 1:
        p.error("rate, repeats and jobs must be positive")
    bag = os.path.abspath(args.bag)
    stem = os.path.splitext(os.path.basename(bag))[0]
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    root = args.out or os.path.join(os.path.dirname(bag), "reports", stem, "ekf")
    out_dir = os.path.join(root, "corrected_" + stamp)
    os.makedirs(out_dir)
    with open(EKF_CONFIG) as f:
        cfg = yaml.safe_load(f)
    ref = read_bag(bag, topics=["/imu/odometry", "/lidar/cone_detection", "/sbg/gps_vel"])
    cones = cone_map.load_cones(ref) if ref.has("lidar_cones") else None
    jobs = [(name, n) for name in args.variants for n in range(1, args.repeats + 1)]

    def evaluate(job):
        name, n = job
        label = name if args.repeats == 1 else f"{name}_{n}"
        run = os.path.join(args.score_only or out_dir, "run_" + label)
        params_file = (
            os.path.join(args.score_only, f"ekf_{label}.yaml")
            if args.score_only
            else write_variant(name, out_dir, cfg, label)
        )
        with open(params_file, "rb") as f:
            raw_params = f.read()
        saved = yaml.safe_load(raw_params)["odom_filter_node"]["ros__parameters"]
        if not args.score_only:
            print(f"running {label} at {args.rate}x...", flush=True)
            run_variant(bag, params_file, run, args.rate, args.domain + jobs.index(job))
        result = score(run, ref, cones)
        result.update(
            {
                "run": os.path.abspath(run),
                "config_sha256": hashlib.sha256(raw_params).hexdigest(),
                "twist0": saved["twist0"],
                "twist0_config": saved["twist0_config"],
                "playback_rate": args.rate if not args.score_only else None,
            }
        )
        print(
            f"{label}: {result['rate_hz']:.1f} Hz, INS speed difference p95 {result['ins_speed_difference_p95_mps']}, cone spread {result['cone_spread_cm']} cm",
            flush=True,
        )
        return label, result

    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        results = dict(pool.map(evaluate, jobs))
    with open(os.path.join(out_dir, "ekf_eval.json"), "w") as f:
        json.dump({"metric_version": 2, "bag": bag, "results": results}, f, indent=2)
    print("results: " + os.path.join(out_dir, "ekf_eval.json"), flush=True)


if __name__ == "__main__":
    main()

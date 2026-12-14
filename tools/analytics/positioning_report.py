#!/usr/bin/env python3
"""positioning report for bags

    python3 tools/analytics/positioning_report.py bags/trackdrive-*.mcap
"""

import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from analytics import carconfig, checks, report  # noqa: E402
from analytics.bag import read_bag  # noqa: E402

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
LEVEL_TAGS = {checks.ERROR: "ERROR", checks.WARN: "WARN ", checks.INFO: "info ", checks.OK: "ok   "}


def print_findings(m):
    print(f"\n=== {os.path.basename(m['bag'])} ({m['duration']:.0f} s)")
    for f in m["findings"]:
        print(f"  [{LEVEL_TAGS[f['level']]}] {f['title']}")


def summary_table(results):
    def row(label, fn):
        cells = []
        for m in results:
            try:
                v = fn(m)
            except (KeyError, TypeError):
                v = None
            cells.append("–" if v is None else v)
        return [label] + cells

    rows = [
        row("duration (s)", lambda m: f"{m['duration']:.0f}"),
        row("INS rate (Hz)", lambda m: f"{m['timing']['ins_odom']['rate_hz']:.0f}"),
        row("multi-stream gaps", lambda m: f"{len(m['stalls'])}"),
        row("INS NAV_POSITION", lambda m: f"{m['ins']['solution_mode'].get('NAV_POSITION', 0) * 100:.0f}%"),
        row("mag used", lambda m: f"{m['ins']['aiding_used']['mag_ref_used'] * 100:.0f}%"),
        row(
            "heading vs GNSS (°)",
            lambda m: f"{m['heading']['hdt_offset_median_deg']:+.2f} ±{m['heading']['hdt_offset_spread_deg']:.2f}",
        ),
        row("slip straights (°)", lambda m: f"{m['heading']['slip_straight_median_deg']:+.2f}"),
        row("SLAM jumps", lambda m: f"{m['slam']['jumps']}"),
        row("SLAM largest jump (m)", lambda m: f"{m['slam']['largest_jump_m']:.2f}"),
        row("SLAM large corrections", lambda m: f"{m['slam']['large_corrections']}"),
        row("correction travel /100 m", lambda m: f"{m['slam']['correction_travel_per_100m']:.2f} m"),
        row("cones INS local (cm)", lambda m: f"{m['cone_map']['ins']['local_m'] * 100:.1f}"),
        row("cones EKF local (cm)", lambda m: f"{m['cone_map']['ekf']['local_m'] * 100:.1f}"),
        row("cones SLAM local (cm)", lambda m: f"{m['cone_map']['slam']['local_m'] * 100:.1f}"),
        row(
            "detector noise (cm)",
            lambda m: f"{max(m['detector_noise']['radial_std_m'], m['detector_noise']['tangential_std_m']) * 100:.1f}",
        ),
    ]
    names = [os.path.basename(m["bag"])[:22] for m in results]
    widths = [max(len(r[0]) for r in rows)] + [max(len(n), 8) for n in names]
    print("\n" + "  ".join(h.ljust(w) for h, w in zip([""] + names, widths)))
    for r in rows:
        print("  ".join(str(c).ljust(w) for c, w in zip(r, widths)))


def heading_ok(m):
    h = m.get("heading", {})
    return abs(h.get("hdt_offset_median_deg", 99)) < 1.0 and h.get("hdt_offset_spread_deg", 99) < 1.0


def fit_consistency(results):
    # skip bags with bad heading
    fits = [m["lidar_fit"] for m in results if m.get("lidar_fit") and heading_ok(m)]
    skipped = [os.path.basename(m["bag"]) for m in results if m.get("lidar_fit") and not heading_ok(m)]
    if len(fits) < 2:
        return
    print(f"\nLidar model fit across {len(fits)} bags (INS pose, mount position fixed to URDF):")
    if skipped:
        print(f"  excluded (INS heading disagrees with GNSS): {', '.join(skipped)}")
    for key in ("fitted", "fitted_deskew"):
        dt = np.array([f[key]["dt"] for f in fits]) * 1e3
        bias = np.array([f[key]["bias"] for f in fits]) * 100
        yaw = np.degrees([f[key]["dyaw"] for f in fits])
        gain = np.array([1 - f[key]["rms_m"] / f["nominal"]["rms_m"] for f in fits]) * 100
        print(
            f"  {key:14s} dt {np.median(dt):+6.1f} ms (spread {np.ptp(dt):.0f})  bias {np.median(bias):+5.1f} cm "
            f"(spread {np.ptp(bias):.1f})  yaw {np.median(yaw):+5.2f}° (spread {np.ptp(yaw):.2f})  "
            f"rms improvement {np.median(gain):.0f}%"
        )
    print("  A parameter is only worth changing if its spread between bags is small compared with its value.")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("bags", nargs="+", help="bags to check")
    p.add_argument("--out", help="output folder")
    p.add_argument(
        "--config-ref", default="origin/dev/nav-review", help="branch the car ran, configs are taken at the bag date"
    )
    p.add_argument("--config-dir", help="use this config folder instead")
    p.add_argument("--no-fit", action="store_true", help="skip the lidar fit")
    p.add_argument("--no-plots", action="store_true")
    args = p.parse_args()

    args.bags = list(dict.fromkeys(os.path.abspath(b) for b in args.bags))  # remove duplicates
    results = []
    for bag in args.bags:
        data = read_bag(bag)
        if args.config_dir:
            configs = checks.load_configs(args.config_dir)
        else:
            configs = carconfig.load(REPO, args.config_ref, data.start, data)
        m, extras = report.analyse(data, fit=not args.no_fit, configs=configs)
        m["config"] = (
            {k: configs.get(k) for k in ("ref", "commit", "commit_date", "controller_error")}
            if not args.config_dir
            else args.config_dir
        )
        stem = os.path.splitext(os.path.basename(bag.rstrip("/")))[0]
        out_dir = os.path.join(args.out or os.path.join(os.path.dirname(os.path.abspath(bag)), "reports"), stem)
        path = report.write(m, extras, data, out_dir, make_plots=not args.no_plots)
        print_findings(m)
        if isinstance(m["config"], dict):
            c = m["config"]
            check = "" if c["controller_error"] is None else f", steering matches to {c['controller_error']:.1f}"
            print(f"  config: {c['ref']} at {c['commit']} ({c['commit_date']}){check}")
        print(f"  report: {path}")
        results.append(m)

    if len(results) > 1:
        summary_table(results)
        fit_consistency(results)


if __name__ == "__main__":
    main()

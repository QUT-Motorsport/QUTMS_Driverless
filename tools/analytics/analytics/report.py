"""positioning report for a bag"""

from dataclasses import asdict
import json
import os

import numpy as np

from . import checks, cone_map, plots, sbg, slam, streams
from .geometry import pose_sources

ICONS = {checks.ERROR: "❌", checks.WARN: "⚠️", checks.INFO: "ℹ️", checks.OK: "✅"}


def analyse(data, fit=True, configs=None):
    """run all analyses"""
    sources = pose_sources(data)
    m = {
        "metric_version": 2,
        "bag": data.path,
        "duration": data.duration,
        "interpretation": "sensor agreement and map consistency; no absolute position ground truth",
    }
    extras = {"sources": sources}

    m["timing"] = streams.timing_report(data)
    m["stalls"] = streams.common_stalls(data)
    if data.has("sbg_ekf_nav"):
        m["ins"] = sbg.ins_status(data.streams["sbg_ekf_nav"])
    m["gnss"] = sbg.gnss_status(data)
    m["heading"] = sbg.heading_consistency(data)
    m["velocity"] = sbg.velocity_consistency(data)
    m["imu"] = sbg.imu_stationary(data)
    baud = checks._get(
        configs or {}, "sbg", "sbg_driver_node", "ros__parameters", "uartConf", "baudRate", default=115200
    )
    m["sbg_link"] = sbg.link_load(data, baud)

    corr = slam.correction(data)
    if corr:
        extras["slam_correction"] = corr
        m["slam"] = {k: v for k, v in corr.items() if not isinstance(v, np.ndarray)}

    cones = cone_map.load_cones(data)
    if cones is not None and sources:
        reference = "ins" if "ins" in sources else next(iter(sources))
        m["cone_map"], (wx, wy, labels, valid) = cone_map.compare_sources(
            cones, sources, reference, common_coverage=True
        )
        extras["cone_xy"] = cone_map.cone_map(wx[valid], wy[valid], labels[valid])
        near = cones.subset(cones.range < 12.0)
        extras["projections"] = {}
        for name in [n for n in ("ins", "slam") if n in sources]:
            px, py, ok = cone_map.to_world(near, sources[name])
            extras["projections"][name] = (px[ok], py[ok])
        independent = sources.get("ins") or sources.get("ekf")
        if independent is not None:
            m["detector_noise"] = cone_map.noise_floor(cones, independent)
            if fit:
                m["lidar_fit"] = cone_map.fit_lidar_model(cones, independent, sources[reference])

    m["findings"] = [asdict(f) for f in checks.run_checks(m, configs)]
    return m, extras


def _fmt(v, unit="", scale=1.0, digits=2):
    return "–" if v is None else f"{v * scale:.{digits}f}{unit}"


def write(m, extras, data, out_dir, make_plots=True):
    os.makedirs(out_dir, exist_ok=True)
    figures = {}
    if make_plots:
        src = extras["sources"]
        if src:
            figures["Trajectories"] = plots.trajectories(
                src, extras.get("cone_xy"), os.path.join(out_dir, "trajectories.png")
            )
        if extras.get("projections"):
            figures["Cone map by pose source"] = plots.cone_maps(
                extras["projections"], os.path.join(out_dir, "cone_maps.png")
            )
        if "slam_correction" in extras:
            figures["SLAM correction"] = plots.slam_correction(
                extras["slam_correction"], m["stalls"], os.path.join(out_dir, "slam_correction.png")
            )
        figures["Heading"] = plots.heading_difference(data, m["heading"], os.path.join(out_dir, "heading.png"))
        figures["Speed"] = plots.speeds(data, src, m["stalls"], os.path.join(out_dir, "speed.png"))
        figures = {k: v for k, v in figures.items() if v}

    with open(os.path.join(out_dir, "metrics.json"), "w") as f:
        json.dump(m, f, indent=2, default=float)

    lines = [f"# Positioning report: {os.path.basename(m['bag'])}", "", f"Duration {m['duration']:.0f} s", ""]
    lines += ["## Findings", ""]
    for x in m["findings"]:
        lines.append(f"- {ICONS[x['level']]} **{x['title']}** ({x['area']})  ")
        lines.append(f"  {x['detail']}")
        if x["suggestion"]:
            lines.append(f"  *Suggestion:* {x['suggestion']}")
    if m.get("cone_map"):
        lines += [
            "",
            "## Cone map consistency",
            "",
            "| Source | Within a pass | Whole bag | Cones |",
            "|---|---|---|---|",
        ]
        for name, c in m["cone_map"].items():
            lines.append(
                f"| {c['description']} | {_fmt(c['local_m'], ' cm', 100, 1)} | {_fmt(c['global_m'], ' cm', 100, 1)} | {c['cones']} |"
            )
    if m.get("lidar_fit"):
        fit = m["lidar_fit"]
        lines += [
            "",
            "## Lidar timing / bias / yaw fit (INS pose)",
            "",
            "Only act on this if it agrees across several bags - compare with `positioning_report.py` on multiple bags.",
            "",
            "| Model | RMS | dt | bias | yaw | deskew |",
            "|---|---|---|---|---|---|",
        ]
        for k in ("nominal", "fitted", "fitted_deskew"):
            r = fit[k]
            deskew = f"dir {r['direction']:+d}, end {np.degrees(r['phase']):.0f}°" if r["deskew"] else "no"
            lines.append(
                f"| {k} | {_fmt(r['rms_m'], ' cm', 100, 1)} | {_fmt(r['dt'], ' ms', 1e3, 0)} | "
                f"{_fmt(r['bias'], ' cm', 100, 1)} | {_fmt(np.degrees(r['dyaw']), '°')} | {deskew} |"
            )
    lines += [
        "",
        "## Stream timing",
        "",
        "| Stream | Rate | Median gap | Max gap | Latency (median) |",
        "|---|---|---|---|---|",
    ]
    for name, t in m["timing"].items():
        lines.append(
            f"| {name} | {t['rate_hz']:.1f} Hz | {t['dt_median_ms']:.0f} ms | {t['dt_max_ms']:.0f} ms | "
            f"{_fmt(t.get('latency_median_ms'), ' ms', 1, 1)} |"
        )
    if figures:
        lines += ["", "## Figures", ""]
        for title, p in figures.items():
            lines += [f"### {title}", "", f"![{title}]({os.path.basename(p)})", ""]
    path = os.path.join(out_dir, "report.md")
    with open(path, "w") as f:
        f.write("\n".join(lines) + "\n")
    return path

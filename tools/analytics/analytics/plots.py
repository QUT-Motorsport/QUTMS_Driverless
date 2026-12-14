"""report figures"""

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from . import sbg  # noqa: E402

# colour per pose source
SOURCE_COLOURS = {"ins": "#2a78d6", "ekf": "#eb6834", "slam": "#1baf7a", "landmark": "#4a3aa7", "dual": "#c03f8c"}
SOURCE_LABELS = {"ins": "INS", "ekf": "EKF", "slam": "slam_toolbox", "landmark": "landmark SLAM", "dual": "dual SLAM"}
SURFACE, TEXT, TEXT_2, GRID, MUTED = "#fcfcfb", "#0b0b0b", "#52514e", "#e4e3df", "#9a9893"

plt.rcParams.update(
    {
        "figure.facecolor": SURFACE,
        "axes.facecolor": SURFACE,
        "savefig.facecolor": SURFACE,
        "axes.edgecolor": GRID,
        "axes.labelcolor": TEXT_2,
        "axes.titlecolor": TEXT,
        "axes.titlesize": 11,
        "axes.titleweight": "bold",
        "axes.titlelocation": "left",
        "axes.grid": True,
        "grid.color": GRID,
        "grid.linewidth": 0.6,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "xtick.color": TEXT_2,
        "ytick.color": TEXT_2,
        "legend.frameon": False,
        "legend.labelcolor": TEXT,
        "lines.linewidth": 2,
        "font.size": 9,
    }
)


def _save(fig, path):
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return path


def _shade_stalls(ax, stalls, t0):
    for i, s in enumerate(stalls):
        ax.axvspan(
            s["start"] - t0,
            s["start"] - t0 + s["duration"],
            color=MUTED,
            alpha=0.25,
            lw=0,
            label="system stall" if i == 0 else None,
        )


def _aligned(src, ref):
    """line up a trajectory with a reference"""
    t0 = max(src.t[0], ref.t[0])
    sx, sy, syaw, _ = src.at(np.array([t0]))
    rx, ry, ryaw, _ = ref.at(np.array([t0]))
    rot = ryaw[0] - syaw[0]
    x, y = src.x - sx[0], src.y - sy[0]
    return rx[0] + np.cos(rot) * x - np.sin(rot) * y, ry[0] + np.sin(rot) * x + np.cos(rot) * y


def trajectories(sources, cone_xy, path):
    fig, ax = plt.subplots(figsize=(7, 6))
    if cone_xy is not None:
        ax.scatter(*cone_xy, s=10, color=MUTED, label="cone associations", zorder=1)
    ref = sources.get("slam")
    for name, src in sources.items():
        x, y = (src.x, src.y) if ref is None or src is ref else _aligned(src, ref)
        ax.plot(x, y, color=SOURCE_COLOURS.get(name, TEXT_2), label=SOURCE_LABELS.get(name, name), lw=1.5, zorder=2)
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("Trajectory by pose source")
    ax.legend(loc="best")
    ax.text(
        0,
        -0.1,
        "Each source is aligned to SLAM at its first pose, so divergence shows disagreement.",
        transform=ax.transAxes,
        color=TEXT_2,
        fontsize=8,
    )
    return _save(fig, path)


def cone_maps(projections, path):
    """cone detections per pose source"""
    names = list(projections)
    fig, axes = plt.subplots(1, len(names), figsize=(4.2 * len(names), 4.4), sharex=True, sharey=True)
    axes = np.atleast_1d(axes)
    for ax, name in zip(axes, names):
        wx, wy = projections[name]
        ax.scatter(wx, wy, s=1.5, color=SOURCE_COLOURS.get(name, TEXT_2), alpha=0.5, lw=0)
        ax.set_title(f"Cone detections via {SOURCE_LABELS.get(name, name)}")
        ax.set_aspect("equal", adjustable="box")
        ax.set_xlabel("x (m)")
    axes[0].set_ylabel("y (m)")
    return _save(fig, path)


def slam_correction(corr, stalls, path):
    t0 = corr["t"][0]
    t = corr["t"] - t0
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 5), sharex=True)
    a1.plot(t, np.hypot(corr["dx"], corr["dy"]), color=SOURCE_COLOURS["slam"])
    a1.set_ylabel("transform translation change (m)")
    a1.set_title("SLAM correction to odometry (track -> odom, from start)")
    a2.plot(t, corr["dyaw_deg"], color=SOURCE_COLOURS["slam"])
    a2.set_ylabel("yaw (°)")
    a2.set_xlabel("time (s)")
    for ax in (a1, a2):
        _shade_stalls(ax, stalls, t0)
    if stalls:
        a1.legend(loc="upper left")
    return _save(fig, path)


def heading_difference(data, heading, path):
    s = data.streams
    if not data.has("sbg_gps_hdt", "sbg_ekf_euler"):
        return None
    h, eu = s["sbg_gps_hdt"], s["sbg_ekf_euler"]
    h = {k: v[sbg.hdt_valid(h)] for k, v in h.items()}
    if len(h["t"]) < 2:
        return None
    order = np.argsort(eu["t"])
    yaw = np.degrees(np.interp(h["t"], eu["t"][order], np.unwrap(eu["yaw"][order])))
    if heading.get("ekf_euler_yaw_convention") == "enu":
        yaw = 90 - yaw
    diff = (yaw - h["heading_deg"] + 180) % 360 - 180
    t0 = min(h["t"][0], eu["t"][order][0])
    fig, ax = plt.subplots(figsize=(8, 3.2))
    ax.axhline(0, color=TEXT_2, lw=1)
    ax.scatter(h["t"] - t0, diff, s=12, color=SOURCE_COLOURS["ins"])
    ax.set_ylabel("INS - GNSS heading (°)")
    ax.set_xlabel("time (s)")
    ax.set_title("INS heading vs dual-antenna GNSS heading")
    return _save(fig, path)


def speeds(data, sources, stalls, path):
    s = data.streams
    fig, ax = plt.subplots(figsize=(8, 3.6))
    t0 = None
    series = []
    if data.has("sbg_ekf_nav"):
        n = s["sbg_ekf_nav"]
        series.append(("ins", n["t"], np.hypot(n["vx"], n["vy"])))
    if data.has("ekf_odom"):
        e = s["ekf_odom"]
        series.append(("ekf", e["t"], np.hypot(e["vx"], e["vy"])))
    if not series:
        plt.close(fig)
        return None
    t0 = min(t.min() for _, t, _ in series)
    for name, t, v in series:
        order = np.argsort(t)
        ax.plot(t[order] - t0, v[order], color=SOURCE_COLOURS[name], label=SOURCE_LABELS[name], lw=1.5)
    if data.has("sbg_gps_vel"):
        g = s["sbg_gps_vel"]
        ax.scatter(g["t"] - t0, np.hypot(g["vx"], g["vy"]), s=14, color=TEXT, label="GNSS", zorder=3)
    _shade_stalls(ax, stalls, t0)
    ax.set_ylabel("speed (m/s)")
    ax.set_xlabel("time (s)")
    ax.set_title("Speed by source")
    ax.legend(loc="upper left", ncols=4)
    return _save(fig, path)


def correction_compare(series, path):
    """slam corrections side by side"""
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 5), sharex=True)
    t0 = min(s["t"][0] for s in series.values())
    for name, s in series.items():
        colour, label = SOURCE_COLOURS.get(name, TEXT_2), SOURCE_LABELS.get(name, name)
        a1.plot(s["t"] - t0, np.hypot(s["dx"], s["dy"]), color=colour, label=label, lw=1.5)
        a2.plot(s["t"][1:] - t0, s["car_step_m"], color=colour, label=label, lw=1)
    a1.set_ylabel("transform translation change (m)")
    a1.set_title("SLAM correction to odometry")
    a1.legend(loc="upper left")
    a2.set_ylabel("car correction per update (m)")
    a2.set_xlabel("time (s)")
    return _save(fig, path)


def tracking_map(view, path):
    """track coloured by how far the car was from the planned path"""
    fig, ax = plt.subplots(figsize=(7, 6))
    ok = ~np.isnan(view["lateral"])
    sc = ax.scatter(view["x"][ok], view["y"][ok], c=view["lateral"][ok], cmap="RdBu", vmin=-1, vmax=1, s=4)
    fig.colorbar(sc, ax=ax, label="left of path (m)")
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("Distance from planned path")
    return _save(fig, path)


def tracking_timeline(view, phys, jumps, spans, steer, path):
    """errors, input jumps and steering over time"""
    t0 = view["t"][0]
    fig, (a1, a2, a3) = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
    a1.plot(view["t"] - t0, view["lateral"], color=SOURCE_COLOURS["slam"], lw=1, label="vs planned path (slam)")
    a1.plot(phys["t"] - t0, phys["offset"], color=SOURCE_COLOURS["ins"], lw=1, label="vs cones seen (no slam)")
    for a, b, _ in spans:
        a1.axvspan(a - t0, b - t0, color=MUTED, alpha=0.3, lw=0)
    a1.set_ylabel("left of centre (m)")
    a1.set_title("Where the car was")
    a1.legend(loc="upper left", ncols=2)
    a2.vlines(jumps["t"] - t0, 0, jumps["size"], color=SOURCE_COLOURS["slam"], lw=1, label="slam jump")
    a2.vlines(jumps["plan_t"] - t0, 0, jumps["plan_size"], color=SOURCE_COLOURS["ekf"], lw=1, label="plan shift")
    a2.set_ylabel("size (m)")
    a2.set_title("Input jumps")
    a2.legend(loc="upper left", ncols=2)
    a3.plot(steer["t"] - t0, steer["recorded"], color=TEXT_2, lw=1, label="command")
    a3.plot(steer["t"] - t0, steer["lateral_part"], color=SOURCE_COLOURS["slam"], lw=1, label="from lateral error")
    a3.axhline(steer["straight_at"], color=SOURCE_COLOURS["ekf"], lw=1, ls="--", label="drives straight")
    a3.set_ylabel("steering command")
    a3.set_xlabel("time (s)")
    a3.set_title("Steering")
    a3.legend(loc="upper left", ncols=3)
    return _save(fig, path)


def steering_fit(achieved, predicted, path):
    """curvature driven vs what the steering model predicts"""
    fig, ax = plt.subplots(figsize=(8, 3.4))
    t0 = achieved["t"][0]
    ax.plot(achieved["t"] - t0, achieved["kappa"], color=TEXT, lw=1, label="driven")
    ax.plot(achieved["t"] - t0, predicted, color=SOURCE_COLOURS["ins"], lw=1, label="predicted from command")
    ax.set_ylabel("curvature (1/m)")
    ax.set_xlabel("time (s)")
    ax.set_title("Steering response")
    ax.legend(loc="upper left", ncols=2)
    return _save(fig, path)


def margin_map(m, cones, events, path):
    """car path coloured by distance to the nearest cone"""
    fig, ax = plt.subplots(figsize=(7, 6))
    ax.scatter(cones[:, 0], cones[:, 1], s=12, color=MUTED, label="cones (landmark map)", zorder=1)
    margin = np.fmin(m["left"], m["right"])
    ok = ~np.isnan(margin)
    sc = ax.scatter(
        m["x"][ok], m["y"][ok], c=np.clip(margin[ok], -0.3, 1.0), cmap="RdYlBu", vmin=-0.3, vmax=1.0, s=5, zorder=2
    )
    fig.colorbar(sc, ax=ax, label="margin to nearest cone (m)")
    for k, e in enumerate(events):
        ax.annotate(str(k + 1), (m["x"][e["i"]], m["y"][e["i"]]), color=TEXT, fontsize=8, fontweight="bold", zorder=3)
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("How close the car came to the cones")
    ax.legend(loc="upper left")
    return _save(fig, path)

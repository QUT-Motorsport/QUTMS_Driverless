"""slam correction data"""

import numpy as np

from .geometry import PoseSource, wrap


def correction_stats(t, x, y, yaw, odom: PoseSource, jump_m=0.2, jump_deg=1.0, reset_m=5.0, reset_deg=20.0):
    """stats for slam corrections"""
    order = np.argsort(t)
    t, x, y, yaw = t[order], x[order], y[order], np.unwrap(yaw[order])
    dx, dy, dyaw = x - x[0], y - y[0], np.degrees(yaw - yaw[0])

    step = np.hypot(np.diff(x), np.diff(y))
    step_yaw = np.degrees(np.abs(wrap(np.diff(yaw))))
    resets = (step > reset_m) | (step_yaw > reset_deg)
    jumps = ((step > jump_m) | (step_yaw > jump_deg)) & ~resets

    odom_d = np.concatenate([[0], np.cumsum(np.hypot(np.diff(odom.x), np.diff(odom.y)))])

    def driven(ta, tb):
        return float(np.interp(tb, odom.t, odom_d) - np.interp(ta, odom.t, odom_d))

    # drift between resets
    bounds = np.concatenate([[0], np.flatnonzero(resets) + 1, [len(t)]])
    seg_offset, seg_driven = 0.0, 0.0
    for a, b in zip(bounds[:-1], bounds[1:]):
        if b - a < 2:
            continue
        seg_offset += float(np.hypot(x[b - 1] - x[a], y[b - 1] - y[a]))
        seg_driven += driven(t[a], t[b - 1])
    small = ~resets
    changed = small & (step > 1e-6)  # skip repeated values
    return {
        "t": t,  # for plots
        "dx": dx,
        "dy": dy,
        "dyaw_deg": dyaw,
        "resets": int(resets.sum()),
        "drift_m": seg_offset,
        "distance_driven_m": float(odom_d[-1]),
        "drift_per_100m": float(100 * seg_offset / seg_driven) if seg_driven > 1 else None,
        "update_rate_hz": float((len(t) - 1) / (t[-1] - t[0])),
        "jumps": int(jumps.sum()),
        "largest_jump_m": float(step[small].max()) if small.any() else 0.0,
        "largest_jump_deg": float(step_yaw[small].max()) if small.any() else 0.0,
        "max_yaw_deg": float(np.abs(dyaw).max()),
        "final_offset_m": float(np.hypot(dx[-1], dy[-1])),
        "step_p50_m": float(np.percentile(step[changed], 50)) if changed.any() else 0.0,
        "step_p99_m": float(np.percentile(step[changed], 99)) if changed.any() else 0.0,
    }


def correction(data, **kwargs):
    """correction data from SLAM"""
    if not data.has("tf_track_odom", "tf_odom_base"):
        return {}
    to, ob = data.streams["tf_track_odom"], data.streams["tf_odom_base"]
    odom = PoseSource("odom", "", ob["t_rx"], ob["x"], ob["y"], ob["yaw"])
    return correction_stats(to["t_rx"], to["x"], to["y"], to["yaw"], odom, **kwargs)

"""slam correction data"""

import numpy as np

from .geometry import PoseSource, compose, wrap


def correction_stats(t, x, y, yaw, odom: PoseSource, jump_m=0.2, jump_deg=1.0, reset_m=5.0, reset_deg=20.0):
    """effect of each correction at the car position"""
    order = np.argsort(t, kind="stable")
    t, x, y, yaw = t[order], x[order], y[order], np.unwrap(yaw[order])
    dx, dy, dyaw = x - x[0], y - y[0], np.degrees(yaw - yaw[0])
    ox, oy, oth, covered = odom.at(t[1:])
    before = compose((x[:-1], y[:-1], yaw[:-1]), (ox, oy, oth))
    after = compose((x[1:], y[1:], yaw[1:]), (ox, oy, oth))
    step = np.where(covered, np.hypot(after[0] - before[0], after[1] - before[1]), np.nan)
    step_yaw = np.degrees(np.abs(wrap(np.diff(yaw))))
    changed = (np.hypot(np.diff(x), np.diff(y)) > 1e-6) | (step_yaw > 1e-6)
    scored = covered & changed
    jumps = scored & ((step > jump_m) | (step_yaw > jump_deg))
    large = scored & ((step > reset_m) | (step_yaw > reset_deg))
    values = step[scored]
    start, end = max(t[0], odom.t[0]), min(t[-1], odom.t[-1])
    distance = np.r_[0.0, np.cumsum(np.hypot(np.diff(odom.x), np.diff(odom.y)))]
    driven = max(0.0, float(np.interp(end, odom.t, distance) - np.interp(start, odom.t, distance)))
    travel = float(np.nansum(values))
    return {
        "metric_version": 2,
        "t": t,
        "dx": dx,
        "dy": dy,
        "dyaw_deg": dyaw,
        "car_step_m": step,
        "car_step_yaw_deg": step_yaw,
        "changed_updates": int(changed.sum()),
        "scored_updates": int(scored.sum()),
        "uncovered_updates": int((changed & ~covered).sum()),
        "large_corrections": int(large.sum()),
        "correction_travel_m": travel,
        "distance_driven_m": driven,
        "correction_travel_per_100m": 100 * travel / driven if driven > 1 else None,
        "update_rate_hz": float((len(t) - 1) / (t[-1] - t[0])) if t[-1] > t[0] else 0.0,
        "jumps": int(jumps.sum()),
        "largest_jump_m": float(values.max()) if len(values) else None,
        "largest_jump_deg": float(step_yaw[scored].max()) if scored.any() else None,
        "max_yaw_deg": float(np.abs(dyaw).max()),
        "transform_translation_change_m": float(np.hypot(dx[-1], dy[-1])),
        "step_p50_m": float(np.percentile(values, 50)) if len(values) else None,
        "step_p99_m": float(np.percentile(values, 99)) if len(values) else None,
        "interpretation": "correction movement at the same odometry pose; large corrections included; no restart or accuracy inference",
    }


def correction(data, **kwargs):
    """correction data from SLAM"""
    if not data.has("tf_track_odom", "tf_odom_base"):
        return {}
    to, ob = data.streams["tf_track_odom"], data.streams["tf_odom_base"]
    odom = PoseSource("odom", "", ob["t"], ob["x"], ob["y"], ob["yaw"])
    return correction_stats(to["t_rx"], to["x"], to["y"], to["yaw"], odom, **kwargs)

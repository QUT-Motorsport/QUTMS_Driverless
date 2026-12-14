"""pose consistency with cone maps and planned boundaries"""

import numpy as np

from .geometry import PoseSource
from .limits import HALF_WIDTH


class Maps:
    """map or ordered path messages over time"""

    def __init__(self, stream, frames=None, max_age=2.0):
        order = np.argsort(stream["t_rx"], kind="stable")
        t, x, y = stream["t_rx"][order], stream["x"][order], stream["y"][order]
        self.max_age = max_age
        self.t = np.unique(frames["t_rx"] if frames is not None else t)
        starts = np.searchsorted(t, self.t, side="left")
        ends = np.searchsorted(t, self.t, side="right")
        self.maps = [np.c_[x[a:b], y[a:b]] for a, b in zip(starts, ends)]

    def at(self, t):
        i = np.searchsorted(self.t, t, side="right") - 1
        return self.maps[i] if i >= 0 and t - self.t[i] <= self.max_age else None


def crossings(path, x, y, yaw):
    """boundary intersections with the car's lateral line"""
    dx, dy = path[:, 0] - x, path[:, 1] - y
    c, s = np.cos(yaw), np.sin(yaw)
    bx, by = c * dx + s * dy, -s * dx + c * dy
    ax, ay, ex, ey = bx[:-1], by[:-1], bx[1:], by[1:]
    span = ex - ax
    length = np.hypot(span, ey - ay)
    usable = (np.abs(span) > 1e-6) & (np.abs(span) > 0.5 * length)
    u = np.divide(-ax, span, out=np.full(len(span), np.nan), where=usable)
    v = ay + u * (ey - ay)
    v = np.sort(v[usable & (u >= 0) & (u <= 1)])
    # adjoining segments can share an intersection
    return v[np.r_[True, np.diff(v) > 0.05]] if len(v) else v


def corridor(
    pose: PoseSource,
    maps: Maps,
    dt=0.1,
    reach=6.0,
    alongside=1.2,
    min_cones=3,
    min_speed=0.5,
    boundaries=None,
    motion=None,
    half_width=HALF_WIDTH,
):
    """planned corridor and nearby cone coverage"""
    t = np.arange(pose.t[0], pose.t[-1], dt)
    x, y, yaw, valid = pose.at(t)
    if motion is None:
        speed = pose.speed(t)
    else:
        mt, ms = motion
        order = np.argsort(mt, kind="stable")
        mt, ms = mt[order], ms[order]
        speed = np.interp(t, mt, ms, left=np.nan, right=np.nan)
    moving = valid & np.isfinite(speed) & (speed >= min_speed)
    outside, margin, cone_sides, cone_clearance = (np.full(len(t), np.nan) for _ in range(4))
    reason = np.full(len(t), "not_moving", dtype="U32")
    for i in np.flatnonzero(moving):
        reason[i] = "no_ordered_boundaries"
        cones = maps.at(t[i])
        if cones is not None:
            dx, dy = cones[:, 0] - x[i], cones[:, 1] - y[i]
            c, s = np.cos(yaw[i]), np.sin(yaw[i])
            bx, by = c * dx + s * dy, -s * dx + c * dy
            near = (np.abs(bx) < reach) & (np.abs(by) < reach)
            if near.sum() >= min_cones:
                cone_sides[i] = float((near & (by > 0)).any() and (near & (by < 0)).any())
            side = near & (np.abs(bx) < alongside)
            if side.any():
                cone_clearance[i] = np.abs(by[side]).min() - half_width
        if boundaries is None:
            continue
        blue, yellow = (b.at(t[i]) for b in boundaries)
        if blue is None or yellow is None or len(blue) < 2 or len(yellow) < 2:
            reason[i] = "missing_or_stale_boundaries"
            continue
        a, b = crossings(blue, x[i], y[i], yaw[i]), crossings(yellow, x[i], y[i], yaw[i])
        if len(a) != 1 or len(b) != 1:
            reason[i] = "ambiguous_or_no_crossing"
            continue
        lower, upper = sorted((a[0], b[0]))
        if not 1.0 <= upper - lower <= 12.0:
            reason[i] = "implausible_corridor_width"
            continue
        outside[i] = float(not (lower <= 0 <= upper))
        margin[i] = min(upper, -lower) - half_width
        reason[i] = "scored"
    return {
        "t": t,
        "x": x,
        "y": y,
        "moving": moving,
        "outside": outside,
        "margin": margin,
        "cones_both_sides": cone_sides,
        "nearby_cone_clearance": cone_clearance,
        "reason": reason,
    }


def summary(c):
    o, m = c["outside"], c["margin"]
    moving = c["moving"]
    ok = moving & np.isfinite(o)
    total, n = int(moving.sum()), int(ok.sum())
    mm = m[ok & np.isfinite(m)]
    cone_ok = moving & np.isfinite(c["cones_both_sides"])
    cone_clear = c["nearby_cone_clearance"][moving & np.isfinite(c["nearby_cone_clearance"])]
    reasons, counts = np.unique(c["reason"][moving & ~ok], return_counts=True)
    return {
        "metric_version": 2,
        "moving_samples": total,
        "samples": n,
        "coverage_fraction": n / total if total else None,
        "unknown_samples": total - n,
        "unknown_reasons": dict(zip(reasons.tolist(), counts.tolist())),
        "outside": float(o[ok].mean()) if n else None,
        "outside_fraction_lower_bound": float(np.nansum(o[ok]) / total) if total else None,
        "outside_fraction_upper_bound": float((np.nansum(o[ok]) + total - n) / total) if total else None,
        "within_0.2m": float(np.mean(mm < 0.2)) if len(mm) else None,
        "margin_p10_m": float(np.percentile(mm, 10)) if len(mm) else None,
        "cone_coverage_fraction": float(cone_ok.sum() / total) if total else None,
        "cones_both_sides_fraction": float(c["cones_both_sides"][cone_ok].mean()) if cone_ok.any() else None,
        "nearby_cone_clearance_p10_m": float(np.percentile(cone_clear, 10)) if len(cone_clear) else None,
        "interpretation": "planned boundaries can include virtual cones; same-estimator consistency, not physical track accuracy; lateral half-width excludes tyre and body footprint",
    }

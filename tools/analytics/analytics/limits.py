"""how close the car gets to the cones, and what pushed it there"""

from dataclasses import replace

import numpy as np

from . import steering as st
from .geometry import PoseSource

HALF_WIDTH = 0.7  # wheels at +-0.7 m


def margins(pose: PoseSource, cones, dt=0.1, alongside=1.2, reach=3.0):
    """distance from the car's sides to the nearest cone on each side"""
    t = np.arange(pose.t[0], pose.t[-1], dt)
    x, y, yaw, _ = pose.at(t)
    left, right = np.full(len(t), np.nan), np.full(len(t), np.nan)
    for i in range(len(t)):
        dx, dy = cones[:, 0] - x[i], cones[:, 1] - y[i]
        c, s = np.cos(yaw[i]), np.sin(yaw[i])
        bx, by = c * dx + s * dy, -s * dx + c * dy
        near = (np.abs(bx) < alongside) & (np.abs(by) < reach)
        if (near & (by > 0)).any():
            left[i] = by[near & (by > 0)].min() - HALF_WIDTH
        if (near & (by < 0)).any():
            right[i] = -by[near & (by < 0)].max() - HALF_WIDTH
    return {"t": t, "x": x, "y": y, "yaw": yaw, "left": left, "right": right, "speed": pose.speed(t)}


def events(m, threshold=0.2, min_gap=2.0, min_speed=0.8):
    """moments the car came within threshold of a cone"""
    margin = np.fmin(m["left"], m["right"])
    close = (margin < threshold) & (m["speed"] > min_speed)
    out = []
    for i in np.flatnonzero(close):
        if out and m["t"][i] - out[-1]["t_end"] < min_gap:
            e = out[-1]
            e["t_end"] = m["t"][i]
            if margin[i] < e["margin"]:
                e.update(i=i, t=m["t"][i], margin=float(margin[i]))
        else:
            side = "right" if m["right"][i] <= np.nan_to_num(m["left"][i], nan=np.inf) else "left"
            out.append({"i": i, "t": m["t"][i], "t_end": m["t"][i], "margin": float(margin[i]), "side": side})
    for e in out:
        i = e["i"]
        e["side"] = (
            "right" if np.nan_to_num(m["right"][i], nan=np.inf) <= np.nan_to_num(m["left"][i], nan=np.inf) else "left"
        )
    return out


def _drive(t0, t1, start, speed_fn, kappa_fn, dt=0.02):
    """integrate a path from a start pose with curvature and speed"""
    x, y, th = start
    for t in np.arange(t0, t1, dt):
        v = speed_fn(t)
        x += v * np.cos(th) * dt
        y += v * np.sin(th) * dt
        th += v * kappa_fn(t) * dt
    return x, y, th


def attribute(event, pose: PoseSource, speed: PoseSource, cmd_t, cmd, model: st.SteeringModel, window=3.0):
    """metres of margin each steering effect cost over the window before an event"""
    t1 = event["t"]
    t0 = t1 - window
    if t0 < pose.t[0]:
        return {}
    sx, sy, syaw, _ = pose.at(np.array([t0]))
    start = (sx[0], sy[0], syaw[0])
    grid = np.arange(t0 - 2.0, t1 + 0.1, st.DT)

    def speed_fn(t):
        return float(np.interp(t, speed.t, speed.v))

    def path(m):
        k = st.simulate(m, cmd_t, cmd, grid)
        return _drive(t0, t1, start, speed_fn, lambda t: float(np.interp(t, grid, k)))

    base = path(model)
    ax, ay, ayaw, _ = pose.at(np.array([t1]))
    # left of the car at the event, positive means away from right side cones
    lx, ly = -np.sin(ayaw[0]), np.cos(ayaw[0])
    toward = -1.0 if event["side"] == "left" else 1.0

    def gained(m):
        p = path(m)
        return float(((p[0] - base[0]) * lx + (p[1] - base[1]) * ly) * toward)

    return {
        "model_error_m": float(np.hypot(base[0] - ax[0], base[1] - ay[0])),
        "centre_m": gained(replace(model, centre=0.0)),
        "delay_m": gained(replace(model, delay=0.0)),
        "slack_m": gained(replace(model, slack=0.0)),
    }


class Speed:
    """speed over time"""

    def __init__(self, t, v):
        order = np.argsort(t)
        self.t, self.v = t[order], v[order]

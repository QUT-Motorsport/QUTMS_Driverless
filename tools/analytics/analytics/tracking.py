"""path tracking and steering diagnosis"""

from dataclasses import dataclass
import os
import subprocess

import numpy as np
import yaml

from .geometry import PoseSource, compose, wrap


@dataclass
class ControlConfig:
    """vel_to_ackermann settings"""

    Kp: float = 4.0
    wheelbase: float = 1.5
    distance_ctrl: bool = True
    distance_Kp: float = -20.0
    distance_max: float = 1.5
    angle_limit: float = 40.0
    output_sign: float = 1.0  # -1 when the node negates the steering it publishes
    source: str = "defaults"

    @classmethod
    def from_git(cls, repo, ref):
        """settings and output sign from a branch"""
        base = "src/control/controllers/"

        def show(path):
            return subprocess.run(
                ["git", "-C", repo, "show", f"{ref}:{base}{path}"], capture_output=True, text=True, check=True
            ).stdout

        p = yaml.safe_load(show("config/control.yaml"))["vel_to_ackermann_node"]["ros__parameters"]
        node = show("controllers/node_vel_to_ackermann.py")
        sign = -1.0 if "steering_angle = -steering" in node.replace(" ", " ") else 1.0
        return cls(**{k: p[k] for k in cls.__dataclass_fields__ if k in p}, output_sign=sign, source=ref)


class Plans:
    """planned paths over time"""

    def __init__(self, data, min_points=3):
        m = data.streams["midline"]
        order = np.argsort(m["t_rx"], kind="stable")
        t, x, y = m["t_rx"][order], m["x"][order], m["y"][order]
        starts = np.flatnonzero(np.r_[True, np.diff(t) > 0])
        ends = np.r_[starts[1:], len(t)]
        keep = [(a, b) for a, b in zip(starts, ends) if b - a >= min_points]
        self.t = np.array([t[a] for a, _ in keep])
        self.paths = [np.c_[x[a:b], y[a:b]] for a, b in keep]

    def index(self, t):
        return np.searchsorted(self.t, t, side="right") - 1


def project(pts, p):
    """nearest point on a path: lateral error (left positive), distance along, heading, index"""
    seg = np.diff(pts, axis=0)
    length = np.hypot(seg[:, 0], seg[:, 1])
    ok = length > 1e-6
    a, seg, length = pts[:-1][ok], seg[ok], length[ok]
    u = np.clip(((p - a) * seg).sum(1) / length**2, 0, 1)
    proj = a + u[:, None] * seg
    k = int(np.argmin(np.hypot(*(p - proj).T)))
    tangent = seg[k] / length[k]
    lateral = float(np.cross(tangent, p - a[k]))
    along = float(length[:k].sum() + u[k] * length[k])
    return lateral, along, float(np.arctan2(tangent[1], tangent[0])), np.cumsum(np.r_[0, length]), a, seg, length


def path_curvature(pts, along, window=2.0):
    """curvature of a path around a distance along it"""
    seg = np.diff(pts, axis=0)
    length = np.hypot(seg[:, 0], seg[:, 1])
    ok = length > 1e-6
    seg, length = seg[ok], length[ok]
    if len(seg) < 2:
        return 0.0
    s = np.cumsum(np.r_[0, length])
    heading = np.unwrap(np.arctan2(seg[:, 1], seg[:, 0]))
    mid = (s[:-1] + s[1:]) / 2
    lo, hi = along - window, along + window
    h0, h1 = np.interp(lo, mid, heading), np.interp(hi, mid, heading)
    span = min(hi, mid[-1]) - max(lo, mid[0])
    return float((h1 - h0) / span) if span > 0.5 else 0.0


def controller_view(pose: PoseSource, plans: Plans, dt=0.05):
    """error and path curvature as the controller saw them"""
    t = np.arange(max(pose.t[0], plans.t[0]), pose.t[-1], dt)
    x, y, yaw, _ = pose.at(t)
    idx = plans.index(t)
    lat, head, kappa, age = (np.full(len(t), np.nan) for _ in range(4))
    for i in np.flatnonzero(idx >= 0):
        pts = plans.paths[idx[i]]
        la, along, h, *_ = project(pts, np.array([x[i], y[i]]))
        lat[i] = la
        head[i] = wrap(yaw[i] - h)
        kappa[i] = path_curvature(pts, along)
        age[i] = t[i] - plans.t[idx[i]]
    return {"t": t, "x": x, "y": y, "lateral": lat, "heading": head, "path_kappa": kappa, "plan_age": age}


def physical_view(cones, near=(0.5, 5.0), width=(2.5, 6.0)):
    """car offset from the middle of the cones it can see, no slam needed"""
    mx, my, myaw = cones.mount
    bx, by, _ = compose((mx, my, myaw), (cones.x, cones.y, 0.0))
    frame_t, inverse = np.unique(cones.t, return_inverse=True)
    offset = np.full(len(frame_t), np.nan)
    for k in range(len(frame_t)):
        sel = (inverse == k) & (bx > near[0]) & (bx < near[1])
        left, right = by[sel & (by > 0)], by[sel & (by < 0)]
        if len(left) and len(right):
            yl, yr = np.sort(left)[: min(2, len(left))].mean(), np.sort(right)[::-1][: min(2, len(right))].mean()
            if width[0] < yl - yr < width[1]:
                offset[k] = -(yl + yr) / 2
    ok = ~np.isnan(offset)
    return {"t": frame_t[ok], "offset": offset[ok]}


def achieved_curvature(data, min_speed=0.8):
    """curvature driven, from ins yaw rate and speed"""
    o = data.streams["ins_odom"]
    speed = np.hypot(o["vx"], o["vy"])
    ok = speed > min_speed
    return {"t": o["t"][ok], "kappa": o["wz"][ok] / speed[ok], "speed": speed[ok]}


def command_inputs(data, view, cfg: ControlConfig):
    """nav2 turn as a steering angle and the lateral error, at each command"""
    cv, cmd = data.streams["cmd_vel"], data.streams["drive_cmd"]
    i = np.searchsorted(cv["t_rx"], cmd["t_rx"], side="right") - 1
    ok = (i >= 0) & (cmd["t_rx"] >= view["t"][0]) & (cmd["t_rx"] <= view["t"][-1])
    i = np.maximum(i, 0)
    vx, wz = cv["vx"][i], cv["wz"][i]
    with np.errstate(divide="ignore", invalid="ignore"):
        geo = np.where((wz != 0) & (vx != 0), np.degrees(np.arctan(cfg.wheelbase * wz / vx)), 0.0)
    lv = ~np.isnan(view["lateral"])
    lat = np.clip(np.interp(cmd["t_rx"], view["t"][lv], view["lateral"][lv]), -cfg.distance_max, cfg.distance_max)
    return cmd["t_rx"][ok], cmd["steering"][ok], geo[ok], lat[ok]


def reconstruct_command(data, view, cfg: ControlConfig):
    """check the repo formula against the recorded command, and fit the one the car ran"""
    t, y, geo, lat = command_inputs(data, view, cfg)

    def r2(pred):
        return float(1 - np.var(y - pred) / np.var(y))

    dist = np.where(np.abs(geo * cfg.Kp) <= cfg.angle_limit, lat * cfg.distance_Kp, 0.0) if cfg.distance_ctrl else 0.0
    A = np.c_[geo, lat, np.ones_like(geo)]
    coef, *_ = np.linalg.lstsq(A, y, rcond=None)
    fitted = A @ coef
    return {
        "source": cfg.source,
        "repo_r2": r2(cfg.output_sign * (geo * cfg.Kp + dist)),
        "fitted": {
            "turn_gain": float(coef[0]),
            "lateral_gain": float(coef[1]),
            "offset": float(coef[2]),
            "r2": r2(fitted),
        },
        "fitted_error_median": float(np.median(np.abs(y - fitted))),
        "turn_part": coef[0] * geo,
        "lateral_part": coef[1] * lat,
        "t": t,
        "recorded": y,
    }


def steering_model(cmd_t, cmd, achieved, delays=np.arange(0, 1.01, 0.02)):
    """achieved curvature = gain * command some time earlier + offset"""
    best = None
    for tau in delays:
        x = np.interp(achieved["t"] - tau, cmd_t, cmd)
        A = np.c_[x, np.ones_like(x)]
        coef, *_ = np.linalg.lstsq(A, achieved["kappa"], rcond=None)
        resid = achieved["kappa"] - A @ coef
        r2 = 1 - np.var(resid) / np.var(achieved["kappa"])
        if best is None or r2 > best["r2"]:
            best = {"delay_s": float(tau), "gain": float(coef[0]), "offset": float(coef[1]), "r2": float(r2)}
    best["straight_at_command"] = -best["offset"] / best["gain"] if best["gain"] else None
    return best


def model_residual(cmd_t, cmd, achieved, model):
    predicted = model["gain"] * np.interp(achieved["t"] - model["delay_s"], cmd_t, cmd) + model["offset"]
    return achieved["kappa"] - predicted


def plan_shifts(plans: Plans, pose: PoseSource, ahead=10.0):
    """how far the path ahead of the car moved at each plan update"""
    out_t, out_shift = [], []
    for i in range(1, len(plans.t)):
        t = plans.t[i]
        if t < pose.t[0] or t > pose.t[-1]:
            continue
        x, y, _, _ = pose.at(np.array([t]))
        new, old = plans.paths[i], plans.paths[i - 1]
        _, along, *_ = project(new, np.array([x[0], y[0]]))
        s = np.cumsum(np.r_[0, np.hypot(*np.diff(new, axis=0).T)])
        window = new[(s >= along) & (s <= along + ahead)]
        if len(window) < 2:
            continue
        d = [abs(project(old, p)[0]) for p in window]
        out_t.append(t)
        out_shift.append(float(np.mean(d)))
    return {"t": np.array(out_t), "shift": np.array(out_shift)}


def steering_response(cmd_t, cmd, event_t, event_size, window=1.0, min_size=0.2):
    """how much the steering changed after each input jump, per metre of jump"""
    rows = []
    base = np.median(np.abs(np.diff(cmd)))
    for te, size in zip(event_t, event_size):
        if size < min_size:
            continue
        before = cmd[(cmd_t >= te - window) & (cmd_t < te)]
        after = cmd[(cmd_t >= te) & (cmd_t < te + window)]
        if len(before) and len(after):
            change = float(np.max(np.abs(after - before.mean())))
            rows.append((te, size, change, change / size))
    rows = np.array(rows) if rows else np.zeros((0, 4))
    return {
        "events": int(len(rows)),
        "change_per_m_median": float(np.median(rows[:, 3])) if len(rows) else None,
        "change_median": float(np.median(rows[:, 2])) if len(rows) else None,
        "typical_step": float(base),
        "rows": rows,
    }


def episodes(t, value, threshold, min_duration=0.5, merge_gap=0.5):
    """time spans where |value| is over a threshold"""
    over = np.abs(value) > threshold
    spans = []
    i = 0
    while i < len(t):
        if over[i]:
            j = i
            while j + 1 < len(t) and (over[j + 1] or (t[j + 1] - t[j] < merge_gap and np.any(over[j + 1 : j + 3]))):
                j += 1
            if t[j] - t[i] >= min_duration:
                spans.append((t[i], t[j], float(np.max(np.abs(value[i : j + 1])))))
            i = j + 1
        else:
            i += 1
    return spans


def window_max(t, v, a, b):
    sel = (t >= a) & (t <= b)
    return float(np.max(np.abs(v[sel]))) if sel.any() else 0.0


def slack(cmd_t, cmd, achieved, model, window=0.5, min_move=1.0):
    """steering response when the command is rising vs falling, gap shows slack"""
    shifted = achieved["t"] - model["delay_s"]
    now = np.interp(shifted, cmd_t, cmd)
    before = np.interp(shifted - window, cmd_t, cmd)
    resid = model_residual(cmd_t, cmd, achieved, model)
    rising, falling = now - before > min_move, before - now > min_move
    if rising.sum() < 20 or falling.sum() < 20:
        return {}
    gap = (np.median(resid[rising]) - np.median(resid[falling])) / model["gain"]
    return {"width_command": float(abs(gap)), "rising": int(rising.sum()), "falling": int(falling.sum())}

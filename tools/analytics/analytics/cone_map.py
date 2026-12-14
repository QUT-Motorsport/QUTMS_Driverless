"""cone map consistency per pose source"""

from dataclasses import asdict, dataclass

import numpy as np
from scipy.optimize import minimize
from sklearn.cluster import DBSCAN

from .geometry import compose

SCAN_PERIOD = 0.1  # lidar sweep time


@dataclass
class LidarModel:
    dt: float = 0.0  # time offset
    deskew: bool = False  # correct timing within a sweep
    direction: int = -1  # sweep direction
    phase: float = 0.0  # angle where the sweep ends
    bias: float = 0.0  # range offset
    dx: float = 0.0  # mount offset
    dy: float = 0.0
    dyaw: float = 0.0  # mount yaw offset


@dataclass
class Cones:
    t: np.ndarray  # detection time
    x: np.ndarray  # position in lidar frame
    y: np.ndarray
    mount: tuple  # lidar mount pose

    @property
    def range(self):
        return np.hypot(self.x, self.y)

    @property
    def azimuth(self):
        return np.arctan2(self.y, self.x)

    def subset(self, mask):
        return Cones(self.t[mask], self.x[mask], self.y[mask], self.mount)


def load_cones(data, lidar_frame=None):
    if not data.has("lidar_cones"):
        return None
    c = data.streams["lidar_cones"]
    frame = lidar_frame or data.frame_ids.get("lidar_cones", "velodyne")
    mount = data.static_transform("base_footprint", frame)
    if mount is None:
        raise RuntimeError(f"no static transform base_footprint -> {frame} in bag")
    mx, my, _, myaw = mount
    return Cones(c["t"], c["x"], c["y"], (mx, my, myaw))


def capture_time(cones, m: LidarModel):
    t = cones.t + m.dt
    if m.deskew:
        # time left in the sweep
        remaining = np.mod(-m.direction * (m.phase - cones.azimuth), 2 * np.pi) / (2 * np.pi)
        t = t - SCAN_PERIOD * remaining
    return t


def to_world(cones, pose, m: LidarModel = LidarModel()):
    r = cones.range
    scale = np.where(r > 0, (r + m.bias) / np.maximum(r, 1e-6), 1.0)
    lx, ly = cones.x * scale, cones.y * scale
    mx, my, myaw = cones.mount
    bx, by, _ = compose((mx + m.dx, my + m.dy, myaw + m.dyaw), (lx, ly, 0.0))
    x, y, yaw, valid = pose.at(capture_time(cones, m))
    wx, wy, _ = compose((x, y, yaw), (bx, by, 0.0))
    return wx, wy, valid


def associate(wx, wy, eps=0.5, min_samples=5):
    """group detections into cones"""
    if not len(wx):
        return np.empty(0, dtype=int)
    return DBSCAN(eps=eps, min_samples=min_samples).fit_predict(np.c_[wx, wy])


def _centroid_residuals(wx, wy, labels):
    ok = labels >= 0
    lab = labels[ok]
    n = np.bincount(lab)
    cx = np.bincount(lab, wx[ok]) / np.maximum(n, 1)
    cy = np.bincount(lab, wy[ok]) / np.maximum(n, 1)
    return np.hypot(wx[ok] - cx[lab], wy[ok] - cy[lab]), lab


def spread(wx, wy, labels, t, pass_gap=2.0, min_obs=3):
    """spread of cone sightings"""
    res, lab = _centroid_residuals(wx, wy, labels)
    per_cone = np.bincount(lab, res) / np.maximum(np.bincount(lab), 1)
    per_cone = per_cone[np.bincount(lab) >= min_obs]

    local = []
    ok = labels >= 0
    for L in np.unique(lab):
        idx = np.flatnonzero(ok)[lab == L]
        idx = idx[np.argsort(t[idx])]
        breaks = np.flatnonzero(np.diff(t[idx]) > pass_gap) + 1
        for seg in np.split(idx, breaks):
            if len(seg) >= min_obs:
                px, py = wx[seg], wy[seg]
                local.append(np.hypot(px - px.mean(), py - py.mean()).mean())
    return {
        "global_m": float(np.median(per_cone)) if len(per_cone) else None,
        "local_m": float(np.median(local)) if local else None,
        "cones": int(len(per_cone)),
        "unassociated_fraction": float((labels < 0).mean()),
    }


def compare_sources(
    cones, sources, reference="slam", model=LidarModel(), max_range=12.0, eps=0.5, common_coverage=False
):
    """cone spread per pose source"""
    near = cones.subset(cones.range < max_range)
    ref = sources.get(reference) or next(iter(sources.values()))
    wx, wy, valid = to_world(near, ref, model)
    labels = np.full(len(wx), -1)
    labels[valid] = associate(wx[valid], wy[valid], eps)
    out = {}
    projections = {name: to_world(near, pose, model) for name, pose in sources.items()}
    common = valid.copy()
    if common_coverage:
        for _, _, covered in projections.values():
            common &= covered
    for name, (px, py, pvalid) in projections.items():
        keep = common & pvalid
        out[name] = {
            "description": sources[name].description,
            **spread(px[keep], py[keep], labels[keep], near.t[keep]),
            "detections_scored": int(keep.sum()),
            "coverage_fraction": float(keep.mean()) if len(keep) else None,
            "association_reference": reference,
        }
    return out, (wx, wy, labels, valid)


def noise_floor(cones, pose, max_speed=0.05, eps=0.3, min_samples=5):
    """detection noise while stopped"""
    still = pose.speed(cones.t) < max_speed
    if still.sum() < 50:
        return {"stationary_detections": int(still.sum())}
    c = cones.subset(still)
    labels = DBSCAN(eps=eps, min_samples=min_samples).fit_predict(np.c_[c.x, c.y])
    rows = []
    for L in set(labels) - {-1}:
        px, py = c.x[labels == L], c.y[labels == L]
        mx, my = px.mean(), py.mean()
        r = np.hypot(mx, my)
        ux, uy = mx / r, my / r
        radial = (px - mx) * ux + (py - my) * uy
        tangential = -(px - mx) * uy + (py - my) * ux
        rows.append((r, radial.std(), tangential.std()))
    if not rows:
        return {"stationary_detections": int(still.sum()), "cones": 0}
    rows = np.array(rows)
    return {
        "stationary_detections": int(still.sum()),
        "cones": int(len(rows)),
        "radial_std_m": float(np.median(rows[:, 1])),
        "tangential_std_m": float(np.median(rows[:, 2])),
    }


_BOUNDS = {"dt": 0.3, "bias": 0.5, "dx": 1.5, "dy": 1.5, "dyaw": np.radians(10)}


def _objective(cones, pose, labels, names, fixed, cap=0.5):
    def f(v):
        params = dict(fixed, **dict(zip(names, v)))
        penalty = sum(max(0.0, abs(params[k]) - b) ** 2 * 1e3 for k, b in _BOUNDS.items() if k in names)
        wx, wy, _ = to_world(cones, pose, LidarModel(**params))
        res, _ = _centroid_residuals(wx, wy, labels)
        return float(np.mean(np.minimum(res, cap) ** 2)) + penalty

    return f


def fit_lidar_model(cones, pose, labels_from, max_range=12.0, min_speed=1.0, eps=0.5):
    """fit lidar timing, range and yaw offsets"""
    moving = (cones.range < max_range) & (pose.speed(cones.t) > min_speed)
    c = cones.subset(moving)
    wx, wy, valid = to_world(c, labels_from)
    _, _, pvalid = to_world(c, pose)
    c = c.subset(valid & pvalid)
    labels = associate(wx[valid & pvalid], wy[valid & pvalid], eps)

    def rms(model):
        px, py, _ = to_world(c, pose, model)
        res, _ = _centroid_residuals(px, py, labels)
        return float(np.sqrt(np.mean(np.minimum(res, 0.5) ** 2)))

    results = {"nominal": {"rms_m": rms(LidarModel()), **asdict(LidarModel())}}

    names = ["dt", "bias", "dyaw"]
    f = _objective(c, pose, labels, names, {"deskew": False})
    best = minimize(
        f, np.zeros(len(names)), method="Nelder-Mead", options={"xatol": 1e-4, "fatol": 1e-7, "maxiter": 4000}
    )
    m = LidarModel(deskew=False, **dict(zip(names, best.x)))
    results["fitted"] = {"rms_m": rms(m), **asdict(m)}

    names = ["dt", "phase", "bias", "dyaw"]
    best_m, best_v = None, np.inf
    for direction in (-1, 1):
        for phase in np.linspace(0, 2 * np.pi, 4, endpoint=False):
            f = _objective(c, pose, labels, names, {"deskew": True, "direction": direction})
            r = minimize(
                f, [0, phase, 0, 0], method="Nelder-Mead", options={"xatol": 1e-4, "fatol": 1e-7, "maxiter": 4000}
            )
            if r.fun < best_v:
                best_v = r.fun
                best_m = LidarModel(deskew=True, direction=direction, **dict(zip(names, r.x)))
    best_m.phase = float(np.mod(best_m.phase, 2 * np.pi))
    results["fitted_deskew"] = {"rms_m": rms(best_m), **asdict(best_m)}
    results["detections_used"] = int(len(labels))
    return results


def cone_map(wx, wy, labels):
    """cone positions"""
    ok = labels >= 0
    lab = labels[ok]
    n = np.bincount(lab)
    return np.bincount(lab, wx[ok]) / np.maximum(n, 1), np.bincount(lab, wy[ok]) / np.maximum(n, 1)

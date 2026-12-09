import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from slam_gridmap.cone_map_core import ConeMapCore  # noqa: E402


SHORT = 0.04  # m


def track():
    n = 1700
    u = np.linspace(0, 2 * math.pi, n, endpoint=False)
    rad = 27 + 6 * np.cos(3 * u)
    cx, cy = rad * np.cos(u), 0.7 * rad * np.sin(u)
    h = np.arctan2(np.gradient(cy), np.gradient(cx))
    s = np.concatenate(([0], np.cumsum(np.hypot(np.diff(cx), np.diff(cy)))))
    cones = []
    for at in np.arange(0, s[-1] - 2.0, 4.0):
        i = int(np.searchsorted(s, at))
        for side in (-2.0, 2.0):
            cones.append([cx[i] - side * math.sin(h[i]), cy[i] + side * math.cos(h[i])])
    return cx, cy, h, np.array(cones)


def run(laps=3, seed=1, false_rate=1.0, speed=5.0, lag=0.0):
    rng = np.random.default_rng(seed)
    cx, cy, h, cones = track()
    m = ConeMapCore()
    dt = 0.1
    step = max(1, int(round(speed * dt / 0.1)))
    err = np.zeros(3)
    sig = np.array([m.ins.pos_sigma, m.ins.pos_sigma, m.ins.hdg_sigma])
    tau = np.array([m.ins.pos_tau, m.ins.pos_tau, m.ins.hdg_tau])
    err0 = None
    out = []
    t = 0.0
    for lap in range(laps):
        est_err = []
        for i in range(0, len(cx), step):
            a = np.exp(-dt / tau)
            err = a * err + sig * np.sqrt(1 - a * a) * rng.standard_normal(3)
            if err0 is None:
                err0 = err.copy()
            j = (i - int(round(lag * speed / 0.1))) % len(cx)
            ox, oy, oh = cx[j] + err[0], cy[j] + err[1], h[j] + err[2]
            dx, dy = cones[:, 0] - cx[i], cones[:, 1] - cy[i]
            c, s = math.cos(h[i]), math.sin(h[i])
            lx, ly = c * dx + s * dy, -s * dx + c * dy
            r = np.hypot(lx, ly)
            see = (r > 3) & (r < 25) & (np.abs(np.arctan2(ly, lx)) < math.radians(50)) & (rng.random(len(r)) < 0.92)
            noise = np.hypot(0.015, 0.0015 * r[see])[:, None] * rng.standard_normal((see.sum(), 2))
            d = np.column_stack((lx[see], ly[see])) * ((r[see] - SHORT) / r[see])[:, None] + noise
            for _ in range(rng.poisson(false_rate)):
                rr, bb = rng.uniform(3, 25), rng.uniform(-0.87, 0.87)
                d = np.vstack((d, [rr * math.cos(bb), rr * math.sin(bb)]))
            m.update(t, d, (ox, oy, oh), (ox, oy))
            t += dt
            px, py, _ = m.to_map(ox, oy, oh, (ox, oy))
            est_err.append([px - cx[i], py - cy[i]])
        ok = m.confirmed()
        conf = m.cones[ok]
        rel = m.relative_cov()[ok]
        near = np.array([np.argmin(np.hypot(cones[:, 0] - x, cones[:, 1] - y)) for x, y in conf[:, :2]])
        a, b = conf[:, :2], cones[near]
        ca, cb = a.mean(0), b.mean(0)
        U, _, Vt = np.linalg.svd((a - ca).T @ (b - cb))
        Rm = (U @ Vt).T
        fit = (a - ca) @ Rm.T + cb
        e = np.hypot(*(fit - b).T)
        est = np.array(est_err)
        est = (est + np.array([cx[::step], cy[::step]]).T - ca) @ Rm.T + cb - np.array([cx[::step], cy[::step]]).T
        out.append(
            dict(
                found=len(set(near[e < 0.5])),
                false=int((e >= 0.5).sum()),
                doubled=len(near[e < 0.5]) - len(set(near[e < 0.5])),
                median=float(np.median(e)),
                p90=float(np.percentile(e, 90)),
                pose=float(np.sqrt((est**2).sum(1).mean())),
                sure=float(np.sqrt(np.median(rel[:, 0, 0] + rel[:, 1, 1]))),
                absolute=float(np.median(np.hypot(*(a - b).T))),
                states=len(m.x),
                lag=float(m.x[3]),
                short=float(m.x[4]),
            )
        )
    return out, len(cones)


def test_map_finds_cones_and_improves():
    laps, n = run()
    for k in laps:
        print(k)
    last = laps[-1]
    assert last["found"] == n
    assert last["false"] == 0 and last["doubled"] == 0
    assert last["median"] < 0.05
    assert laps[-1]["median"] <= laps[0]["median"]
    assert last["pose"] < 0.15
    assert abs(last["short"] - SHORT) < 0.015


def test_false_detections_never_confirm():
    laps, n = run(laps=2, seed=3, false_rate=4.0)
    assert laps[-1]["false"] == 0
    assert laps[-1]["found"] == n


def test_fast_laps_with_a_late_pose_stay_one_map():
    laps, n = run(laps=6, seed=2, speed=12.0, lag=0.06)
    last = laps[-1]
    assert last["found"] == n and last["false"] == 0 and last["doubled"] == 0
    assert abs(last["lag"] - 0.06) < 0.02
    assert last["median"] < 0.08


if __name__ == "__main__":
    for seed in (1, 2, 3):
        laps, n = run(seed=seed, laps=6, speed=12.0, lag=0.06)
        for k in laps:
            print(seed, n, {a: (round(b, 3) if isinstance(b, float) else b) for a, b in k.items()})

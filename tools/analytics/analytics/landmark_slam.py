"""cone landmark ekf slam"""

from dataclasses import dataclass, fields
import time

import numpy as np

from .cone_map import Cones
from .geometry import PoseSource, compose, wrap

CHI2_2DOF = {0.95: 5.991, 0.99: 9.210, 0.999: 13.816}
CHI2_3DOF = {0.95: 7.815, 0.99: 11.345, 0.999: 16.266}


@dataclass
class LandmarkSlamConfig:
    # odometry noise
    odom_xy_per_m: float = 0.02
    odom_yaw_per_m: float = np.radians(0.2)
    odom_yaw_per_rad: float = 0.02
    odom_floor_xy: float = 0.002  # minimum noise when stopped
    odom_floor_yaw: float = np.radians(0.02)
    # ins heading prior, 0 to turn off
    heading_sigma: float = np.radians(0.5)
    heading_max_age: float = 1.0
    # slam_toolbox pose as a weak anchor for dual slam, 0 to turn off
    anchor_sigma_xy: float = 0.0
    anchor_sigma_yaw: float = np.radians(2.0)
    anchor_period: float = 1.0
    anchor_gate: float = CHI2_3DOF[0.999]
    # measurement noise
    meas_sigma: float = 0.08
    meas_sigma_per_m: float = 0.005
    max_range: float = 15.0
    min_range: float = 1.0
    # matching
    gate: float = CHI2_2DOF[0.99]
    new_min_dist: float = 1.2  # min distance for a new cone
    candidate_radius: float = 0.5
    confirm_count: int = 3  # sightings before adding a cone
    candidate_timeout: float = 1.0

    @classmethod
    def from_overrides(cls, overrides):
        """config with overrides"""
        types = {f.name: f.type for f in fields(cls)}
        cfg = cls()
        for k, v in overrides.items():
            if k not in types:
                raise KeyError(f"unknown landmark SLAM parameter '{k}', options: {sorted(types)}")
            setattr(cfg, k, int(v) if types[k] in (int, "int") else float(v))
        return cfg


@dataclass
class LandmarkSlamResult:
    t: np.ndarray
    pose: np.ndarray  # pose after each update
    correction: np.ndarray  # correction after each update
    landmarks: np.ndarray  # final cone map
    landmark_sigma: np.ndarray  # cone uncertainty
    matched: int
    unmatched: int
    update_ms: np.ndarray  # time per update
    snapshots: list  # cone map over time
    anchor: dict = None  # toolbox anchor counts

    def pose_source(self, odom: PoseSource, name="landmark", description="Cone-landmark EKF-SLAM (offline)"):
        """corrected pose over time"""
        idx = np.searchsorted(self.t, odom.t, side="right") - 1
        valid = idx >= 0
        c = self.correction[np.maximum(idx, 0)]
        x, y, yaw = compose((c[:, 0], c[:, 1], c[:, 2]), (odom.x, odom.y, odom.yaw))
        return PoseSource(name, description, odom.t[valid], x[valid], y[valid], yaw[valid])


def _inverse(p):
    x, y, th = p
    c, s = np.cos(th), np.sin(th)
    return -c * x - s * y, s * x - c * y, -th


class LandmarkEkfSlam:
    def __init__(self, cfg: LandmarkSlamConfig):
        self.cfg = cfg
        self.mu = np.zeros(3)
        self.P = np.zeros((3, 3))
        self.candidates = []
        self.matched = 0
        self.unmatched = 0

    @property
    def n_landmarks(self):
        return (len(self.mu) - 3) // 2

    def landmarks(self):
        return self.mu[3:].reshape(-1, 2)

    def predict(self, delta):
        """move by odometry"""
        cfg = self.cfg
        dx, dy, dth = delta
        x, y, th = self.mu[:3]
        c, s = np.cos(th), np.sin(th)
        self.mu[:3] = [x + c * dx - s * dy, y + s * dx + c * dy, wrap(th + dth)]

        dist = np.hypot(dx, dy)
        sxy = cfg.odom_xy_per_m * dist + cfg.odom_floor_xy
        sth = cfg.odom_yaw_per_m * dist + cfg.odom_yaw_per_rad * abs(dth) + cfg.odom_floor_yaw
        G = np.array([[1, 0, -s * dx - c * dy], [0, 1, c * dx - s * dy], [0, 0, 1]])
        V = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        Q = V @ np.diag([sxy**2, sxy**2, sth**2]) @ V.T

        P = self.P
        P[:3, :3] = G @ P[:3, :3] @ G.T + Q
        P[:3, 3:] = G @ P[:3, 3:]
        P[3:, :3] = P[:3, 3:].T

    def update_heading(self, yaw, sigma):
        """pull the heading towards the ins heading"""
        nu = wrap(yaw - self.mu[2])
        S = self.P[2, 2] + sigma**2
        K = self.P[:, 2] / S
        self.mu = self.mu + K * nu
        self.mu[2] = wrap(self.mu[2])
        self.P = self.P - np.outer(K, self.P[2, :])
        self.P = 0.5 * (self.P + self.P.T)

    def update_pose(self, z, sigma_xy, sigma_yaw, gate):
        """pull the pose towards another estimate, cones move with it"""
        nu = np.array([z[0] - self.mu[0], z[1] - self.mu[1], wrap(z[2] - self.mu[2])])
        S = self.P[:3, :3] + np.diag([sigma_xy**2, sigma_xy**2, sigma_yaw**2])
        d2 = float(nu @ np.linalg.solve(S, nu))
        if d2 > gate:
            return d2, False
        K = np.linalg.solve(S, self.P[:3, :]).T
        self.mu = self.mu + K @ nu
        self.mu[2] = wrap(self.mu[2])
        self.P = self.P - K @ S @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        return d2, True

    def _meas_var(self, r):
        return (self.cfg.meas_sigma + self.cfg.meas_sigma_per_m * r) ** 2

    def _predict_meas(self, j):
        x, y, th = self.mu[:3]
        lx, ly = self.mu[3 + 2 * j : 5 + 2 * j]
        c, s = np.cos(th), np.sin(th)
        ddx, ddy = lx - x, ly - y
        zx, zy = c * ddx + s * ddy, -s * ddx + c * ddy
        Hr = np.array([[-c, -s, zy], [s, -c, -zx]])
        Hl = np.array([[c, s], [-s, c]])
        return np.array([zx, zy]), Hr, Hl

    def update(self, z, t):
        """update with cone detections"""
        cfg = self.cfg
        r = np.hypot(z[:, 0], z[:, 1])
        z = z[(r < cfg.max_range) & (r > cfg.min_range)]
        if len(z) == 0:
            return
        x, y, th = self.mu[:3]
        c, s = np.cos(th), np.sin(th)
        world = np.c_[x + c * z[:, 0] - s * z[:, 1], y + s * z[:, 0] + c * z[:, 1]]

        # match detections to cones
        L = self.landmarks()
        pairs = []
        cache = {}
        if len(L):
            near = np.hypot(world[:, None, 0] - L[None, :, 0], world[:, None, 1] - L[None, :, 1]) < 3.0
            for i, j in zip(*np.nonzero(near)):
                if j not in cache:
                    zhat, Hr, Hl = self._predict_meas(j)
                    idx = np.r_[0:3, 3 + 2 * j, 4 + 2 * j]
                    H = np.c_[Hr, Hl]
                    S_base = H @ self.P[np.ix_(idx, idx)] @ H.T
                    cache[j] = (zhat, Hr, Hl, S_base)
                zhat, _, _, S_base = cache[j]
                S = S_base + np.eye(2) * self._meas_var(np.hypot(*z[i]))
                nu = z[i] - zhat
                d2 = float(nu @ np.linalg.solve(S, nu))
                if d2 < cfg.gate:
                    pairs.append((d2, i, j))
        pairs.sort()
        used_i, used_j, matches = set(), set(), []
        for d2, i, j in pairs:
            if i not in used_i and j not in used_j:
                used_i.add(i)
                used_j.add(j)
                matches.append((i, j))
        self.matched += len(matches)

        if matches:
            n = len(self.mu)
            H = np.zeros((2 * len(matches), n))
            nu = np.zeros(2 * len(matches))
            Rd = np.zeros(2 * len(matches))
            for k, (i, j) in enumerate(matches):
                zhat, Hr, Hl, _ = cache[j]
                H[2 * k : 2 * k + 2, :3] = Hr
                H[2 * k : 2 * k + 2, 3 + 2 * j : 5 + 2 * j] = Hl
                nu[2 * k : 2 * k + 2] = z[i] - zhat
                Rd[2 * k : 2 * k + 2] = self._meas_var(np.hypot(*z[i]))
            PHt = self.P @ H.T
            S = H @ PHt + np.diag(Rd)
            K = np.linalg.solve(S, PHt.T).T
            self.mu = self.mu + K @ nu
            self.mu[2] = wrap(self.mu[2])
            self.P = self.P - K @ S @ K.T
            self.P = 0.5 * (self.P + self.P.T)

        # add new cones
        x, y, th = self.mu[:3]
        c, s = np.cos(th), np.sin(th)
        L = self.landmarks()
        for i in set(range(len(z))) - used_i:
            wx = x + c * z[i, 0] - s * z[i, 1]
            wy = y + s * z[i, 0] + c * z[i, 1]
            if len(L) and np.hypot(L[:, 0] - wx, L[:, 1] - wy).min() < cfg.new_min_dist:
                continue  # too close to a known cone
            self.unmatched += 1
            for cand in self.candidates:
                if np.hypot(cand[0] - wx, cand[1] - wy) < cfg.candidate_radius:
                    k = cand[2]
                    cand[0], cand[1] = (cand[0] * k + wx) / (k + 1), (cand[1] * k + wy) / (k + 1)
                    cand[2] += 1
                    cand[3] = t
                    if cand[2] >= cfg.confirm_count:
                        self._add_landmark(z[i])
                        cand[2] = -1
                    break
            else:
                self.candidates.append([wx, wy, 1, t])
        self.candidates = [cd for cd in self.candidates if cd[2] > 0 and t - cd[3] < cfg.candidate_timeout]

    def _add_landmark(self, zi):
        """add a cone to the map"""
        x, y, th = self.mu[:3]
        c, s = np.cos(th), np.sin(th)
        lx = x + c * zi[0] - s * zi[1]
        ly = y + s * zi[0] + c * zi[1]
        Jr = np.array([[1, 0, -s * zi[0] - c * zi[1]], [0, 1, c * zi[0] - s * zi[1]]])
        Jz = np.array([[c, -s], [s, c]])
        n = len(self.mu)
        P = np.zeros((n + 2, n + 2))
        P[:n, :n] = self.P
        P[n:, n:] = Jr @ self.P[:3, :3] @ Jr.T + Jz @ (np.eye(2) * self._meas_var(np.hypot(*zi))) @ Jz.T
        P[n:, :n] = Jr @ self.P[:3, :]
        P[:n, n:] = P[n:, :n].T
        self.P = P
        self.mu = np.r_[self.mu, lx, ly]


class ToolboxAnchor:
    """slam_toolbox pose as a gated anchor for the landmark map

    averages the disagreement over each period so only slow drift is corrected
    """

    def __init__(self, cfg: LandmarkSlamConfig):
        self.cfg = cfg
        self.offset = None  # toolbox map to landmark map
        self.last_t = None
        self.window = []  # disagreement since the last anchor
        self.accepted = 0
        self.rejected = 0
        self.d2 = []

    def update(self, slam: LandmarkEkfSlam, t, toolbox_pose):
        """toolbox_pose is the car pose in the toolbox map at time t"""
        cfg = self.cfg
        if cfg.anchor_sigma_xy <= 0 or toolbox_pose is None:
            return
        if self.offset is None:
            # line up the two maps at the first toolbox pose
            self.offset = compose(tuple(slam.mu[:3]), _inverse(toolbox_pose))
            self.last_t = t
            return
        z = compose(self.offset, toolbox_pose)
        self.window.append((z[0] - slam.mu[0], z[1] - slam.mu[1], wrap(z[2] - slam.mu[2])))
        if t - self.last_t < cfg.anchor_period:
            return
        nu = np.mean(self.window, axis=0)
        self.last_t, self.window = t, []
        d2, ok = slam.update_pose(slam.mu[:3] + nu, cfg.anchor_sigma_xy, cfg.anchor_sigma_yaw, cfg.anchor_gate)
        self.d2.append(d2)
        self.accepted += ok
        self.rejected += not ok

    def stats(self):
        d2 = np.array(self.d2)
        return {
            "accepted": self.accepted,
            "rejected": self.rejected,
            "d2_p50": float(np.median(d2)) if len(d2) else None,
            "d2_p95": float(np.percentile(d2, 95)) if len(d2) else None,
        }


def heading_gate(t, used, max_age=1.0):
    """latest heading status at or before a measurement"""
    t, used = np.asarray(t), np.asarray(used, dtype=bool)
    order = np.argsort(t, kind="stable")
    t, used = t[order], used[order]

    def gate(times):
        times = np.asarray(times)
        if not len(t):
            return np.zeros(times.shape, dtype=bool)
        idx = np.searchsorted(t, times, side="right") - 1
        safe = np.maximum(idx, 0)
        age = times - t[safe]
        return (idx >= 0) & (age >= 0) & (age < max_age) & used[safe]

    return gate


def run(
    cones: Cones,
    odom: PoseSource,
    cfg: LandmarkSlamConfig = LandmarkSlamConfig(),
    snapshot_period=0.5,
    heading_ok=None,
    toolbox: PoseSource = None,
):
    """run slam over a bag, heading_ok says when to use the ins heading, toolbox anchors the map"""
    frame_t, inverse = np.unique(cones.t, return_inverse=True)
    use_heading = heading_ok(frame_t) if heading_ok else np.full(len(frame_t), False)
    ox, oy, oyaw, valid = odom.at(frame_t)
    mx, my, myaw = cones.mount
    bx, by, _ = compose((mx, my, myaw), (cones.x, cones.y, 0.0))

    if toolbox is not None:
        tx, ty, tyaw, t_valid = toolbox.at(frame_t)
    slam = LandmarkEkfSlam(cfg)
    anchor = ToolboxAnchor(cfg)
    ts, poses, corrections, times, snapshots = [], [], [], [], []
    prev = None
    first = None
    for k in np.flatnonzero(valid):
        p = (ox[k], oy[k], oyaw[k])
        if first is None:
            first = p
        if prev is not None:
            slam.predict(compose(_inverse(prev), p))
        prev = p
        t0 = time.perf_counter()
        if cfg.heading_sigma > 0 and use_heading[k]:
            slam.update_heading(p[2] - first[2], cfg.heading_sigma)
        sel = inverse == k
        slam.update(np.c_[bx[sel], by[sel]], frame_t[k])
        if toolbox is not None and t_valid[k]:
            # toolbox pose relative to where landmark slam started
            anchor.update(slam, frame_t[k], compose(_inverse(first), (tx[k], ty[k], tyaw[k])))
        times.append((time.perf_counter() - t0) * 1e3)

        # start at the first odometry pose
        pose = compose(first, tuple(slam.mu[:3]))
        corr = compose(pose, _inverse(p))
        ts.append(frame_t[k])
        poses.append(pose)
        corrections.append(corr)
        if not snapshots or frame_t[k] - snapshots[-1][0] >= snapshot_period:
            lm = slam.landmarks()
            wx, wy, _ = compose(first, (lm[:, 0], lm[:, 1], 0.0))
            snapshots.append((frame_t[k], np.c_[wx, wy]))

    if first is None:
        raise ValueError("no cone frames covered by odometry")
    lm = slam.landmarks()
    wx, wy, _ = compose(first, (lm[:, 0], lm[:, 1], 0.0))
    diag = np.diag(slam.P)[3:].reshape(-1, 2)
    return LandmarkSlamResult(
        t=np.array(ts),
        pose=np.array(poses, dtype=float),
        correction=np.array(corrections, dtype=float),
        landmarks=np.c_[wx, wy],
        landmark_sigma=np.sqrt(diag.sum(1)),
        matched=slam.matched,
        unmatched=slam.unmatched,
        update_ms=np.array(times),
        snapshots=snapshots,
        anchor=anchor.stats() if toolbox is not None else None,
    )

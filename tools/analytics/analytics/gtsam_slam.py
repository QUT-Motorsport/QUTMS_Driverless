"""incremental cone mapping with GTSAM"""

from dataclasses import dataclass

import numpy as np

from .geometry import compose


@dataclass
class GtsamConfig:
    relinearize_threshold: float = 0.01
    relinearize_skip: int = 1
    huber_k: float = 0.0  # zero keeps the Gaussian measurement model


def rotation(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


class GtsamLandmarkSlam:
    def __init__(self, cfg, graph_cfg=None):
        try:
            import gtsam
        except ImportError as exc:
            raise RuntimeError(
                "GTSAM is missing; install tools/analytics/requirements-gtsam.txt in a virtual environment"
            ) from exc
        self.g = gtsam
        self.cfg = cfg
        self.graph_cfg = graph_cfg or GtsamConfig()
        if (
            self.graph_cfg.relinearize_threshold <= 0
            or self.graph_cfg.relinearize_skip < 1
            or self.graph_cfg.huber_k < 0
        ):
            raise ValueError("invalid GTSAM solver settings")
        if cfg.meas_sigma <= 0 or cfg.odom_floor_xy <= 0 or cfg.odom_floor_yaw <= 0:
            raise ValueError("measurement and odometry noise floors must be positive")
        params = gtsam.ISAM2Params()
        params.setRelinearizeThreshold(self.graph_cfg.relinearize_threshold)
        params.relinearizeSkip = self.graph_cfg.relinearize_skip
        self.isam = gtsam.ISAM2(params)
        self.mu = np.zeros(3)
        self.pose_cov = np.eye(3) * 1e-12
        self.delta = np.zeros(3)
        self.delta_cov = np.zeros((3, 3))
        self.candidates = []
        self.matched = self.unmatched = 0
        self.pose_count = self.factor_count = 0
        self.last_t = None
        self.timestamps = []
        self.heading = None
        self.last_matches = []

    def xkey(self, i):
        return self.g.symbol("x", i)

    def lkey(self, i):
        return self.g.symbol("l", i)

    @property
    def n_landmarks(self):
        return (len(self.mu) - 3) // 2

    def landmarks(self):
        return self.mu[3:].reshape(-1, 2)

    def landmark_sigmas(self):
        return np.array(
            [np.sqrt(np.trace(self.isam.marginalCovariance(self.lkey(j)))) for j in range(self.n_landmarks)]
        )

    def predict(self, delta):
        delta = np.asarray(delta, dtype=float)
        if delta.shape != (3,) or not np.isfinite(delta).all():
            raise ValueError("odometry must be a finite planar transform")
        cfg = self.cfg
        dist = np.hypot(*delta[:2])
        sxy = cfg.odom_xy_per_m * dist + cfg.odom_floor_xy
        syaw = cfg.odom_yaw_per_m * dist + cfg.odom_yaw_per_rad * abs(delta[2]) + cfg.odom_floor_yaw
        noise = np.diag([sxy**2, sxy**2, syaw**2])
        for pose, cov in ((self.mu[:3], self.pose_cov), (self.delta, self.delta_cov)):
            r = rotation(pose[2])
            step = r[:2, :2] @ delta[:2]
            jac = np.eye(3)
            jac[:2, 2] = [-step[1], step[0]]
            cov[:] = jac @ cov @ jac.T + r @ noise @ r.T
            pose[:] = compose(tuple(pose), tuple(delta))

    def update_heading(self, yaw, sigma):
        if not np.isfinite(yaw) or not np.isfinite(sigma) or sigma <= 0:
            raise ValueError("heading and its positive uncertainty must be finite")
        self.heading = (float(yaw), float(sigma))

    def _measurement(self, pose_key, landmark_key, z):
        g = self.g
        r = float(np.linalg.norm(z))
        sigma = self.cfg.meas_sigma + self.cfg.meas_sigma_per_m * r
        noise = g.noiseModel.Diagonal.Sigmas(np.array([sigma / r, sigma]))
        if self.graph_cfg.huber_k:
            noise = g.noiseModel.Robust.Create(g.noiseModel.mEstimator.Huber.Create(self.graph_cfg.huber_k), noise)
        return g.BearingRangeFactor2D(pose_key, landmark_key, g.Rot2(float(np.arctan2(z[1], z[0]))), r, noise)

    def _matches(self, z, world):
        lm = self.landmarks()
        if not len(lm) or not len(z):
            return [], set()
        r = rotation(self.mu[2])[:2, :2]
        expected = (lm - self.mu[:2]) @ r
        nearby = np.linalg.norm(world[:, None] - lm[None, :], axis=2) < 3.0
        pairs, cache = [], {}
        for i, j in zip(*np.nonzero(nearby)):
            if j not in cache:
                zx, zy = expected[j]
                hr = np.column_stack((-r.T, [zy, -zx]))
                pc = hr @ self.pose_cov @ hr.T
                lc = r.T @ self.isam.marginalCovariance(self.lkey(int(j))) @ r
                # A conservative gate without a pose-landmark cross covariance query.
                # The graph itself retains those correlations.
                cache[j] = 2 * (pc + lc)
            sigma = self.cfg.meas_sigma + self.cfg.meas_sigma_per_m * np.linalg.norm(z[i])
            residual = z[i] - expected[j]
            d2 = float(residual @ np.linalg.solve(cache[j] + np.eye(2) * sigma**2, residual))
            if d2 < self.cfg.gate:
                pairs.append((d2, int(i), int(j)))
        used_i, used_j, matches = set(), set(), []
        for _, i, j in sorted(pairs):
            if i not in used_i and j not in used_j:
                used_i.add(i)
                used_j.add(j)
                matches.append((i, j))
        return matches, used_i

    def update(self, z, t):
        g, cfg = self.g, self.cfg
        if not np.isfinite(t) or (self.last_t is not None and t <= self.last_t):
            raise ValueError("cone frame times must increase; reset the estimator when replay restarts")
        z = np.asarray(z, dtype=float).reshape(-1, 2)
        ranges = np.linalg.norm(z, axis=1)
        z = z[np.isfinite(z).all(axis=1) & (ranges > max(cfg.min_range, 1e-6)) & (ranges < cfg.max_range)]
        key = self.xkey(self.pose_count)
        graph, values = g.NonlinearFactorGraph(), g.Values()
        predicted = g.Pose2(*self.mu[:3])
        values.insert(key, predicted)
        if not self.pose_count:
            graph.add(g.PriorFactorPose2(key, g.Pose2(), g.noiseModel.Isotropic.Sigma(3, 1e-6)))
        else:
            # BetweenFactor residuals use the relative pose's local tangent frame.
            r = rotation(self.delta[2])
            q = r.T @ self.delta_cov @ r
            q += (
                np.diag([cfg.odom_floor_xy**2, cfg.odom_floor_xy**2, cfg.odom_floor_yaw**2])
                if not np.any(q)
                else 0
            )
            graph.add(
                g.BetweenFactorPose2(
                    self.xkey(self.pose_count - 1), key, g.Pose2(*self.delta), g.noiseModel.Gaussian.Covariance(q)
                )
            )
        if self.heading is not None:
            yaw, sigma = self.heading
            graph.add(g.PoseRotationPrior2D(key, g.Pose2(0, 0, yaw), g.noiseModel.Isotropic.Sigma(1, sigma)))

        world = np.array([predicted.transformFrom(p) for p in z]).reshape(-1, 2)
        matches, used_i = self._matches(z, world)
        self.last_matches = matches
        for i, j in matches:
            graph.add(self._measurement(key, self.lkey(j), z[i]))
        self.matched += len(matches)

        self.candidates = [c for c in self.candidates if t - c["t"] < cfg.candidate_timeout]
        for candidate in self.candidates:
            candidate["world"] = np.mean(
                [self.isam.calculateEstimatePose2(k).transformFrom(p) for k, p in candidate["obs"]], axis=0
            )
        occupied = list(self.landmarks())
        n_landmarks = self.n_landmarks
        touched = set()
        for i in sorted(set(range(len(z))) - used_i):
            if occupied and np.min(np.linalg.norm(np.asarray(occupied) - world[i], axis=1)) < cfg.new_min_dist:
                continue
            self.unmatched += 1
            eligible = [
                (np.linalg.norm(c["world"] - world[i]), j) for j, c in enumerate(self.candidates) if j not in touched
            ]
            distance, j = min(eligible, default=(np.inf, -1))
            if distance >= cfg.candidate_radius:
                j = len(self.candidates)
                self.candidates.append({"world": world[i], "obs": [], "t": t})
            c = self.candidates[j]
            touched.add(j)
            c["obs"].append((key, z[i].copy()))
            c["t"] = t
            if len(c["obs"]) >= cfg.confirm_count:
                lk = self.lkey(n_landmarks)
                point = np.mean(
                    [
                        predicted.transformFrom(p) if k == key else self.isam.calculateEstimatePose2(k).transformFrom(p)
                        for k, p in c["obs"]
                    ],
                    axis=0,
                )
                values.insert(lk, point)
                for k, p in c["obs"]:
                    graph.add(self._measurement(k, lk, p))
                occupied.append(point)
                n_landmarks += 1
                c["confirmed"] = True
        self.candidates = [c for c in self.candidates if not c.get("confirmed")]

        self.isam.update(graph, values)
        self.factor_count += graph.size()
        # Finish the current nonlinear update without inserting measurements twice.
        self.isam.update()
        pose = self.isam.calculateEstimatePose2(key)
        self.mu = np.r_[
            pose.x(),
            pose.y(),
            pose.theta(),
            *[self.isam.calculateEstimatePoint2(self.lkey(j)) for j in range(n_landmarks)],
        ]
        r = rotation(pose.theta())
        self.pose_cov = r @ self.isam.marginalCovariance(key) @ r.T
        self.pose_count += 1
        self.timestamps.append(float(t))
        self.last_t = float(t)
        self.delta[:] = 0
        self.delta_cov[:] = 0
        self.heading = None

    def trajectory(self):
        poses = [self.isam.calculateEstimatePose2(self.xkey(i)) for i in range(self.pose_count)]
        return np.array([[p.x(), p.y(), p.theta()] for p in poses]).reshape(-1, 3)

    def diagnostics(self):
        return {
            "poses": self.pose_count,
            "factors": self.factor_count,
            "landmarks": self.n_landmarks,
            "matched": self.matched,
            "unmatched": self.unmatched,
            "association": "greedy Mahalanobis gate with conservative marginal covariance bound",
        }

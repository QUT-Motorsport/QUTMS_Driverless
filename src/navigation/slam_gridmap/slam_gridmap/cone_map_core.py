"""cone map kalman filter

state is the INS error, the lidar time offset, the detection offset, then each cone
"""
import math

import numpy as np

NS = 5


class InsModel:
    def __init__(self, pos_sigma, pos_tau, hdg_sigma, hdg_tau):
        self.pos_sigma, self.pos_tau, self.hdg_sigma, self.hdg_tau = pos_sigma, pos_tau, hdg_sigma, hdg_tau


# fitted to the car's bags
DUAL_HEADING = InsModel(0.26, 57.0, math.radians(0.38), 9.0)
NO_DUAL_HEADING = InsModel(0.60, 60.0, math.radians(3.7), 300.0)
POOR_GNSS = InsModel(1.5, 100.0, math.radians(3.7), 300.0)


def ins_model(position_accuracy, heading_accuracy):
    if heading_accuracy < math.radians(0.5):
        return DUAL_HEADING
    return POOR_GNSS if position_accuracy > 0.8 else NO_DUAL_HEADING


class ConeMapCore:
    def __init__(self):
        self.ins = DUAL_HEADING
        # m, m per m of range
        self.sigma0, self.sigma_r = 0.015, 0.0015
        # s
        self.frame_time_sigma = 0.002
        # m, the lidar only sees the near face
        self.short_sigma = 0.1
        self.match_chi2 = 13.8  # 2 dof, 0.1%
        self.match_reach = 1.0  # m
        self.view_min, self.view_max, self.view_half = 3.0, 25.0, math.radians(50.0)
        self.detect = [(5.0, 0.85), (20.0, 0.95), (25.0, 0.70)]  # range, detection rate
        self.p_false = 0.05
        self.new_logodds = -2.0
        self.confirm_logodds, self.drop_logodds = 5.0, -4.0
        self.logodds_range = (-6.0, 12.0)
        self.merge = 0.5  # m
        # s
        self.lag_sigma, self.lag_tau = 0.05, 30.0

        # INS x, y, heading, time offset, detection offset, cones
        self.x = np.zeros(NS)
        self.P = np.diag(
            [
                self.ins.pos_sigma**2,
                self.ins.pos_sigma**2,
                self.ins.hdg_sigma**2,
                self.lag_sigma**2,
                self.short_sigma**2,
            ]
        )
        self.neighbourhood = 8.0  # m
        self.car_map = None
        self.vel = np.zeros(3)
        self.last_pose = None
        self.logodds = np.zeros(0)
        self.last_t = None

    @property
    def cones(self):
        return self.x[NS:].reshape(-1, 2)

    def confirmed(self):
        return self.logodds >= self.confirm_logodds

    def to_map(self, x, y, h, car):
        ex, ey, eth, lag = self.x[:4]
        turn = eth + self.vel[2] * lag
        c, s = math.cos(turn), math.sin(turn)
        dx, dy = x - car[0], y - car[1]
        return (
            car[0] + self.vel[0] * lag - ex + c * dx - s * dy,
            car[1] + self.vel[1] * lag - ey + s * dx + c * dy,
            h + turn,
        )

    def correction(self, car):
        """odom to map as x, y, turn"""
        ox, oy, h = self.to_map(0.0, 0.0, 0.0, car)
        return ox, oy, h

    def relative_cov(self):
        n = len(self.logodds)
        out = np.zeros((n, 2, 2))
        c = self.cones
        for k in range(n):
            near = np.nonzero(np.hypot(c[:, 0] - c[k, 0], c[:, 1] - c[k, 1]) < self.neighbourhood)[0]
            near = near[near != k]
            i = NS + 2 * k
            if not len(near):
                out[k] = self.P[i : i + 2, i : i + 2]
                continue
            idx = np.concatenate(([i, i + 1], np.column_stack((NS + 2 * near, NS + 2 * near + 1)).reshape(-1)))
            W = np.zeros((2, len(idx)))
            W[0, 0] = W[1, 1] = 1
            W[0, 2::2] = W[1, 3::2] = -1.0 / len(near)
            out[k] = W @ self.P[np.ix_(idx, idx)] @ W.T
        return out + self.pose_cov()

    def pose_cov(self):
        c = self.cones
        if self.car_map is None or not len(c):
            return self.P[:2, :2].copy()
        near = np.nonzero(np.hypot(c[:, 0] - self.car_map[0], c[:, 1] - self.car_map[1]) < 2 * self.neighbourhood)[0]
        if not len(near):
            return self.P[:2, :2].copy()
        idx = np.concatenate(([0, 1, 3], np.column_stack((NS + 2 * near, NS + 2 * near + 1)).reshape(-1)))
        W = np.zeros((2, len(idx)))
        W[0, 0] = W[1, 1] = -1
        W[:, 2] = self.vel[:2]
        W[0, 3::2] = W[1, 4::2] = -1.0 / len(near)
        return W @ self.P[np.ix_(idx, idx)] @ W.T

    def p_detect(self, r):
        out = np.zeros(len(r))
        lo = self.view_min
        for hi, p in self.detect:
            out[(r >= lo) & (r < hi)] = p
            lo = hi
        return out

    def predict(self, t):
        dt = 0.1 if self.last_t is None else min(max(t - self.last_t, 0.0), 1.0)
        self.last_t = t
        m = self.ins
        ap, ah, al = math.exp(-dt / m.pos_tau), math.exp(-dt / m.hdg_tau), math.exp(-dt / self.lag_tau)
        a = np.array([ap, ap, ah, al, 1.0])
        q = np.array([m.pos_sigma**2, m.pos_sigma**2, m.hdg_sigma**2, self.lag_sigma**2, 0.0])
        self.x[:NS] *= a
        self.P[:NS, :] *= a[:, None]
        self.P[:, :NS] *= a[None, :]
        self.P[:NS, :NS] += np.diag(q * (1 - a * a))
        return dt

    def update(self, t, d, lidar, car):
        d = np.asarray(d, float).reshape(-1, 2)
        r = np.hypot(d[:, 0], d[:, 1])
        dt = self.predict(t)
        pose = np.array([car[0], car[1], lidar[2]])
        if self.last_pose is not None and dt > 1e-3:
            d_pose = pose - self.last_pose
            d_pose[2] = math.remainder(d_pose[2], 2 * math.pi)
            self.vel = d_pose / dt
        self.last_pose = pose
        lx, ly, lh = self.to_map(lidar[0], lidar[1], lidar[2], car)
        mx, my, _ = self.to_map(car[0], car[1], 0.0, car)
        ch, sh = math.cos(lh), math.sin(lh)
        los = np.column_stack((ch * d[:, 0] - sh * d[:, 1], sh * d[:, 0] + ch * d[:, 1])) / np.maximum(r, 1e-6)[:, None]
        z = np.column_stack((lx, ly)) + (r + self.x[4])[:, None] * los
        s2 = self.sigma0**2 + (self.sigma_r * r) ** 2
        Je = np.zeros((len(z), 2, NS))
        Je[:, 0, 0] = Je[:, 1, 1] = -1
        Je[:, 0, 2] = -(z[:, 1] - my)
        Je[:, 1, 2] = z[:, 0] - mx
        Je[:, 0, 3] = self.vel[0] - self.vel[2] * (z[:, 1] - my)
        Je[:, 1, 3] = self.vel[1] + self.vel[2] * (z[:, 0] - mx)
        Je[:, :, 4] = los
        Jt = Je[:, :, 3] * self.frame_time_sigma

        n = len(self.logodds)
        cones = self.cones
        match = np.full(len(z), -1)
        if n and len(z):
            dist = np.hypot(z[:, None, 0] - cones[None, :, 0], z[:, None, 1] - cones[None, :, 1])
            m2 = np.full(dist.shape, np.inf)
            for i, k in zip(*np.nonzero(dist < self.match_reach)):
                H = self.row(Je[i], k)
                S = H @ self.P @ H.T + np.eye(2) * s2[i] + np.outer(Jt[i], Jt[i])
                v = cones[k] - z[i]
                m2[i, k] = v @ np.linalg.solve(S, v)
            j = m2.argmin(axis=1)
            ok = (m2[np.arange(len(z)), j] < self.match_chi2) & (m2.argmin(axis=0)[j] == np.arange(len(z)))
            match[ok] = j[ok]

        seen = np.zeros(n, bool)
        used = np.nonzero(match >= 0)[0]
        if len(used):
            H = np.vstack([self.row(Je[i], match[i]) for i in used])
            v = np.concatenate([cones[match[i]] - z[i] for i in used])
            jt = Jt[used].reshape(-1)
            R = np.diag(np.repeat(s2[used], 2)) + np.outer(jt, jt)
            PHt = self.P @ H.T
            S = H @ PHt + R
            K = np.linalg.solve(S, PHt.T).T
            self.x -= K @ v
            self.P -= K @ S @ K.T
            self.P = 0.5 * (self.P + self.P.T)
            seen[match[used]] = True
            gain = np.where(
                (r[used] >= self.view_min) & (r[used] < self.view_max),
                np.log(np.maximum(self.p_detect(r[used]), 0.5) / self.p_false),
                1.0,
            )
            np.add.at(self.logodds, match[used], gain)

        if n:
            cones = self.cones
            lx, ly, lh = self.to_map(lidar[0], lidar[1], lidar[2], car)
            dx, dy = cones[:, 0] - lx, cones[:, 1] - ly
            rng = np.hypot(dx, dy)
            ch, sh = math.cos(lh), math.sin(lh)
            bearing = np.abs(np.arctan2(-sh * dx + ch * dy, ch * dx + sh * dy))
            miss = ~seen & (rng >= self.view_min) & (rng < self.view_max) & (bearing < self.view_half)
            pd = self.p_detect(rng[miss])
            self.logodds[miss] += np.log((1 - pd) / (1 - self.p_false))
            self.logodds = np.clip(self.logodds, *self.logodds_range)

        cones = self.cones
        for i in np.nonzero(match < 0)[0]:
            if len(cones) and np.hypot(cones[:, 0] - z[i, 0], cones[:, 1] - z[i, 1]).min() < self.merge:
                continue
            N = len(self.x)
            G = Je[i]
            row = G @ self.P[:NS, :]
            P = np.zeros((N + 2, N + 2))
            P[:N, :N] = self.P
            P[N:, :N] = row
            P[:N, N:] = row.T
            P[N:, N:] = G @ self.P[:NS, :NS] @ G.T + np.eye(2) * s2[i] + np.outer(Jt[i], Jt[i])
            self.P = P
            self.x = np.concatenate((self.x, z[i]))
            cones = self.cones
            near = self.view_min <= r[i] < self.view_max
            self.logodds = np.append(
                self.logodds,
                self.new_logodds + (math.log(max(self.p_detect(r[i : i + 1])[0], 0.5) / self.p_false) if near else 1.0),
            )

        self.car_map = self.to_map(car[0], car[1], 0.0, car)[:2]
        self.remove(self.logodds <= self.drop_logodds)
        self.remove(self.doubles())

    def row(self, Je, k):
        H = np.zeros((2, len(self.x)))
        H[:, :NS] = -Je
        H[0, NS + 2 * k] = H[1, NS + 1 + 2 * k] = 1
        return H

    def doubles(self):
        n = len(self.logodds)
        gone = np.zeros(n, bool)
        if n < 2:
            return gone
        c = self.cones
        dist = np.hypot(c[:, None, 0] - c[None, :, 0], c[:, None, 1] - c[None, :, 1])
        for i, k in zip(*np.nonzero(np.triu(dist < self.merge, 1))):
            if not gone[i] and not gone[k]:
                gone[k if self.logodds[i] >= self.logodds[k] else i] = True
        return gone

    def remove(self, gone):
        if not gone.any():
            return
        keep = np.concatenate(([True] * NS, np.repeat(~gone, 2)))
        self.x = self.x[keep]
        self.P = self.P[np.ix_(keep, keep)]
        self.logodds = self.logodds[~gone]

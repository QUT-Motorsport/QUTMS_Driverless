"""pose helpers"""

from dataclasses import dataclass

import numpy as np


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def compose(a, b):
    """combine two poses"""
    ax, ay, ath = a
    bx, by, bth = b
    return ax + np.cos(ath) * bx - np.sin(ath) * by, ay + np.sin(ath) * bx + np.cos(ath) * by, ath + bth


@dataclass
class PoseSource:
    """poses over time"""

    name: str
    description: str
    t: np.ndarray
    x: np.ndarray
    y: np.ndarray
    yaw: np.ndarray

    def __post_init__(self):
        order = np.argsort(self.t)
        self.t, self.x, self.y = self.t[order], self.x[order], self.y[order]
        self.yaw = np.unwrap(self.yaw[order])

    def at(self, t):
        """pose at given times"""
        valid = (t >= self.t[0]) & (t <= self.t[-1])
        return np.interp(t, self.t, self.x), np.interp(t, self.t, self.y), np.interp(t, self.t, self.yaw), valid

    def speed(self, t, window=0.2):
        x0, y0, _, v0 = self.at(t - window / 2)
        x1, y1, _, v1 = self.at(t + window / 2)
        return np.hypot(x1 - x0, y1 - y0) / window

    def path_length(self):
        return float(np.hypot(np.diff(self.x), np.diff(self.y)).sum())


def pose_sources(data):
    """pose sources in a bag"""
    s = data.streams
    out = {}
    if data.has("ins_odom"):
        o = s["ins_odom"]
        out["ins"] = PoseSource("ins", "SBG INS (/imu/odometry)", o["t"], o["x"], o["y"], o["yaw"])
    if data.has("ekf_odom"):
        o = s["ekf_odom"]
        out["ekf"] = PoseSource("ekf", "robot_localization EKF (/odometry/filtered)", o["t"], o["x"], o["y"], o["yaw"])
    if data.has("tf_odom_base", "tf_track_odom"):
        ob, to = s["tf_odom_base"], s["tf_track_odom"]
        odom = PoseSource("odom", "", ob["t"], ob["x"], ob["y"], ob["yaw"])
        # slam stamps are ahead so use receive time
        corr = PoseSource("corr", "", to["t_rx"], to["x"], to["y"], to["yaw"])
        t = odom.t[(odom.t >= corr.t[0]) & (odom.t <= corr.t[-1])]
        if len(t) > 1:
            ox, oy, oth, _ = odom.at(t)
            cx, cy, cth, _ = corr.at(t)
            x, y, th = compose((cx, cy, cth), (ox, oy, oth))
            out["slam"] = PoseSource("slam", "SLAM corrected (track -> odom -> base_footprint)", t, x, y, th)
    return out

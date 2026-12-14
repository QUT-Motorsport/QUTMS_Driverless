"""checks for landmark slam anchored to slam_toolbox"""

from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from analytics.cone_map import Cones
from analytics.geometry import PoseSource, compose
from analytics.landmark_slam import LandmarkEkfSlam, LandmarkSlamConfig, _inverse, run


def circuit(n=600, radius=20.0, yaw_bias=0.0):
    """two laps of a circle with cones either side, odometry with a yaw bias"""
    t = np.linspace(0, 60, n)
    a = t / 30 * 2 * np.pi
    true = (radius * np.sin(a), radius - radius * np.cos(a), a)
    # odometry from biased yaw
    step = np.hypot(np.diff(true[0]), np.diff(true[1]))
    yaw = a + yaw_bias * t
    ox = np.r_[0, np.cumsum(step * np.cos(yaw[:-1]))]
    oy = np.r_[0, np.cumsum(step * np.sin(yaw[:-1]))]
    odom = PoseSource("odom", "", t, ox, oy, yaw)
    truth = PoseSource("truth", "", t, *true)
    ang = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    cones = np.r_[
        np.c_[(radius - 2) * np.sin(ang), radius - (radius - 2) * np.cos(ang)],
        np.c_[(radius + 2) * np.sin(ang), radius - (radius + 2) * np.cos(ang)],
    ]
    ct, cx, cy = [], [], []
    for k in range(n):
        x, y, th = true[0][k], true[1][k], true[2][k]
        rel = compose(_inverse((x, y, th)), (cones[:, 0], cones[:, 1], 0.0))
        near = np.hypot(rel[0], rel[1]) < 12
        ct += [t[k]] * int(near.sum())
        cx += list(rel[0][near])
        cy += list(rel[1][near])
    return Cones(np.array(ct), np.array(cx), np.array(cy), (0, 0, 0)), odom, truth


def final_error(res, truth):
    x, y, _, _ = truth.at(res.t[-1:])
    return float(np.hypot(res.pose[-1, 0] - x[0], res.pose[-1, 1] - y[0]))


class Anchor(unittest.TestCase):
    def test_off_matches_landmark(self):
        cones, odom, truth = circuit(yaw_bias=0.002)
        cfg = LandmarkSlamConfig(heading_sigma=0)
        a = run(cones, odom, cfg)
        b = run(cones, odom, cfg, toolbox=truth)
        np.testing.assert_allclose(a.pose, b.pose)
        self.assertEqual(b.anchor["accepted"], 0)

    def test_pose_update_moves_cones_with_car(self):
        slam = LandmarkEkfSlam(LandmarkSlamConfig())
        slam.predict((1.0, 0.0, 0.0))
        for _ in range(3):
            slam.update(np.array([[5.0, 0.0]]), 0.0)
        before, car = slam.landmarks().copy(), slam.mu[0]
        slam.update_pose((slam.mu[0] + 0.2, slam.mu[1], slam.mu[2]), 0.05, 0.01, 100.0)
        car_moved = slam.mu[0] - car
        self.assertGreater(car_moved, 0.01)
        # the cone was placed from the car so it moves nearly as far
        self.assertGreater((slam.landmarks() - before)[0, 0], 0.8 * car_moved)

    def test_anchor_reduces_drift(self):
        cones, odom, truth = circuit(yaw_bias=0.004)
        base = LandmarkSlamConfig(heading_sigma=0, odom_yaw_per_m=np.radians(0.02))
        drift = final_error(run(cones, odom, base), truth)
        dual = run(
            cones,
            odom,
            LandmarkSlamConfig(heading_sigma=0, odom_yaw_per_m=np.radians(0.02), anchor_sigma_xy=0.5),
            toolbox=truth,
        )
        self.assertGreater(dual.anchor["accepted"], 10)
        self.assertLess(final_error(dual, truth), drift)

    def test_toolbox_jump_rejected(self):
        cones, odom, truth = circuit()
        jumped = PoseSource("jump", "", truth.t, truth.x + np.where(truth.t > 30, 5.0, 0.0), truth.y, truth.yaw)
        res = run(cones, odom, LandmarkSlamConfig(heading_sigma=0, anchor_sigma_xy=0.1), toolbox=jumped)
        self.assertGreater(res.anchor["rejected"], 20)
        self.assertLess(final_error(res, truth), 0.5)


if __name__ == "__main__":
    unittest.main()

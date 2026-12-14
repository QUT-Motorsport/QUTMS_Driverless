"""checks for incremental cone mapping"""

import importlib.util
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from analytics.cone_map import Cones
from analytics.geometry import PoseSource
from analytics.gtsam_slam import GtsamLandmarkSlam
from analytics.landmark_slam import LandmarkSlamConfig, make_slam, run


@unittest.skipUnless(importlib.util.find_spec("gtsam"), "install requirements-gtsam.txt")
class GtsamMapping(unittest.TestCase):
    def setUp(self):
        self.cfg = LandmarkSlamConfig(
            heading_sigma=0, meas_sigma=0.02, meas_sigma_per_m=0, odom_xy_per_m=0.15, odom_yaw_per_m=0.02
        )
        self.slam = GtsamLandmarkSlam(self.cfg)
        self.cones = np.array([[5.0, 2.0], [5.0, -2.0], [9.0, 3.0], [9.0, -3.0]])

    def establish(self):
        for t in range(3):
            if t:
                self.slam.predict((0, 0, 0))
            self.slam.update(self.cones, t * 0.1)

    def test_revisit_corrects_history_and_preserves_landmark_ids(self):
        self.establish()
        for t in range(3, 8):
            self.slam.predict((1.2, 0, 0))
            self.slam.update([], t * 0.1)
        before = self.slam.trajectory().copy()
        self.assertAlmostEqual(self.slam.mu[0], 6.0, places=4)
        self.slam.predict((0, 0, 0))
        self.slam.update(self.cones - [5.0, 0], 0.8)
        after = self.slam.trajectory()
        self.assertEqual(self.slam.n_landmarks, 4)
        self.assertLess(abs(self.slam.mu[0] - 5.0), 0.1)
        self.assertGreater(abs(before[5, 0] - after[5, 0]), 0.2)
        np.testing.assert_allclose(self.slam.landmarks(), self.cones, atol=0.05)
        self.assertTrue(np.isfinite(self.slam.landmark_sigmas()).all())

    def test_confirmation_requires_distinct_frames(self):
        self.slam.update(np.tile([[5.0, 2.0]], (6, 1)), 0.0)
        self.assertEqual(self.slam.n_landmarks, 0)
        self.slam.predict((0, 0, 0))
        self.slam.update([[5.0, 2.0]], 0.1)
        self.assertEqual(self.slam.n_landmarks, 0)
        self.slam.predict((0, 0, 0))
        self.slam.update([[5.0, 2.0]], 0.2)
        self.assertEqual(self.slam.n_landmarks, 1)

    def test_empty_frames_keep_odometry_and_no_landmarks(self):
        self.slam.update([], 0.0)
        self.slam.predict((2, 0, np.pi / 2))
        self.slam.update([], 0.1)
        self.slam.predict((1, 0, 0))
        self.slam.update([], 0.2)
        np.testing.assert_allclose(self.slam.mu, [2, 1, np.pi / 2], atol=1e-6)
        self.assertEqual(self.slam.n_landmarks, 0)

    def test_accumulated_odometry_and_heading(self):
        self.slam.update([], 0.0)
        self.slam.predict((1, 0, 0.1))
        self.slam.predict((1, 0, 0.1))
        self.slam.update_heading(0.15, 0.001)
        self.slam.update([], 0.1)
        self.assertLess(abs(self.slam.mu[2] - 0.15), 0.001)
        self.assertEqual(self.slam.pose_count, 2)

    def test_duplicate_frame_fails_before_graph_mutation(self):
        self.establish()
        factors = self.slam.factor_count
        with self.assertRaises(ValueError):
            self.slam.update(self.cones, 0.2)
        self.assertEqual(self.slam.factor_count, factors)

    def test_invalid_points_are_excluded(self):
        self.slam.update([[np.nan, 2], [0, 0], [100, 2]], 0.0)
        self.assertEqual(len(self.slam.candidates), 0)

    def test_offline_run_keeps_online_and_optimised_poses_separate(self):
        t = np.arange(10) * 0.1
        odom = PoseSource("test", "", t, np.zeros(10), np.zeros(10), np.zeros(10))
        cones = Cones(np.repeat(t, 4), np.tile(self.cones[:, 0], 10), np.tile(self.cones[:, 1], 10), (0, 0, 0))
        result = run(cones, odom, self.cfg, backend="gtsam")
        self.assertEqual(result.pose.shape, (10, 3))
        self.assertEqual(result.optimised_pose.shape, (10, 3))
        self.assertEqual(result.diagnostics["landmarks"], 4)
        self.assertFalse(np.shares_memory(result.pose, result.optimised_pose))

    def test_new_instance_starts_clean(self):
        self.establish()
        fresh = make_slam(self.cfg, "gtsam")
        self.assertEqual(fresh.n_landmarks, 0)
        fresh.update([], 0.0)
        self.assertEqual(fresh.pose_count, 1)


if __name__ == "__main__":
    unittest.main()

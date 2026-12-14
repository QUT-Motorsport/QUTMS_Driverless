"""regression checks for bag comparisons"""

import importlib.util
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools/analytics"))

from analytics.cone_map import Cones, compare_sources
from analytics.consistency import Maps, corridor, summary
from analytics.geometry import PoseSource, slam_pose
from analytics.landmark_slam import LandmarkEkfSlam, LandmarkSlamConfig, heading_gate, run
from analytics.slam import correction_stats
from analytics.streams import timing_report
import ekf_eval


def pose(x, y, yaw=None):
    return PoseSource(
        "test",
        "",
        np.arange(len(x), dtype=float),
        np.array(x, dtype=float),
        np.array(y, dtype=float),
        np.zeros(len(x)) if yaw is None else np.array(yaw),
    )


def map_stream(x, y, stamp=0):
    return {"t_rx": np.full(len(x), stamp, dtype=float), "x": np.array(x), "y": np.array(y)}


class Corrections(unittest.TestCase):
    def test_rotation_about_car_does_not_move_car(self):
        a = 0.02
        r = correction_stats(
            np.array([0.0, 1.0]),
            np.array([0.0, 50 - 50 * np.cos(a)]),
            np.array([0.0, -50 * np.sin(a)]),
            np.array([0.0, a]),
            pose([50, 50], [0, 0]),
        )
        self.assertAlmostEqual(r["step_p99_m"], 0)
        self.assertGreater(r["transform_translation_change_m"], 0.99)

    def test_large_updates_included(self):
        r = correction_stats(np.array([0.0, 1.0]), np.array([0.0, 6.0]), np.zeros(2), np.zeros(2), pose([0, 0], [0, 0]))
        self.assertEqual(r["large_corrections"], 1)
        self.assertEqual(r["jumps"], 1)
        self.assertEqual(r["step_p99_m"], 6)

    def test_uncovered_update_not_scored(self):
        r = correction_stats(np.array([0.0, 3.0]), np.array([0.0, 6.0]), np.zeros(2), np.zeros(2), pose([0, 0], [0, 0]))
        self.assertEqual(r["uncovered_updates"], 1)
        self.assertIsNone(r["step_p99_m"])

    def test_correction_does_not_arrive_early(self):
        odom = {"t": np.array([0.0, 0.5, 1.0, 1.5]), "x": np.zeros(4), "y": np.zeros(4), "yaw": np.zeros(4)}
        corr = {"t_rx": np.array([0.0, 1.0]), "x": np.array([0.0, 2.0]), "y": np.zeros(2), "yaw": np.zeros(2)}
        r = slam_pose(odom, corr)
        np.testing.assert_equal(r.x, [0, 0, 2, 2])


class Heading(unittest.TestCase):
    def test_false_status_disables_immediately(self):
        gate = heading_gate([1.0, 1.2], [True, False])
        np.testing.assert_equal(gate([1.1, 1.2, 1.3]), [True, False, False])

    def test_no_future_or_stale_status(self):
        gate = heading_gate([1.0], [True])
        np.testing.assert_equal(gate([0.9, 1.0, 1.99, 2.0]), [False, True, True, False])

    def test_missing_status_disables(self):
        self.assertFalse(heading_gate([], [])(1))
        c = Cones(np.array([0.5, 1.5]), np.array([3.0, 3.0]), np.array([2.0, 2.0]), (0, 0, 0))
        with patch.object(LandmarkEkfSlam, "update_heading") as update:
            run(c, pose([0, 1, 2], [0, 0, 0]))
            update.assert_not_called()


class Corridor(unittest.TestCase):
    def setUp(self):
        self.maps = Maps(map_stream([0, 2, 4, 0, 2, 4], [-2, -2, -2, 2, 2, 2]))
        self.bounds = (Maps(map_stream([-1, 5], [-2, -2])), Maps(map_stream([-1, 5], [2, 2])))

    def test_far_outside_with_boundaries_is_scored(self):
        r = summary(corridor(pose([0, 1, 2], [20, 20, 20]), self.maps, boundaries=self.bounds))
        self.assertEqual(r["outside"], 1)
        self.assertGreater(r["coverage_fraction"], 0.8)
        self.assertLess(r["margin_p10_m"], -18)

    def test_unlabelled_map_does_not_establish_corridor(self):
        r = summary(corridor(pose([0, 1, 2], [0, 0, 0]), self.maps))
        self.assertIsNone(r["outside"])
        self.assertEqual(r["unknown_samples"], r["moving_samples"])
        self.assertEqual(r["outside_fraction_upper_bound"], 1)

    def test_stale_boundaries_are_unknown(self):
        b = (Maps(map_stream([-1, 5], [-2, -2]), max_age=0.2), self.bounds[1])
        r = summary(corridor(pose([0, 1, 2], [0, 0, 0]), self.maps, boundaries=b))
        self.assertLess(r["coverage_fraction"], 0.2)
        self.assertIn("missing_or_stale_boundaries", r["unknown_reasons"])

    def test_multiple_track_legs_are_unknown(self):
        b = (Maps(map_stream([-1, 5, 5, -1], [-2, -2, 8, 8])), self.bounds[1])
        r = summary(corridor(pose([0, 1, 2], [0, 0, 0]), self.maps, boundaries=b))
        self.assertEqual(r["coverage_fraction"], 0)

    def test_empty_frame_clears_old_map(self):
        frames = {"t_rx": np.array([0.0, 1.0])}
        m = Maps(map_stream([0], [0]), frames)
        self.assertEqual(len(m.at(1.1)), 0)


class Associations(unittest.TestCase):
    def test_same_detections_are_used_for_each_source(self):
        t = np.linspace(0.2, 1.8, 20)
        c = Cones(t, np.full(20, 3.0), np.full(20, 2.0), (0, 0, 0))
        ref = pose([0, 0, 0], [0, 0, 0])
        candidate = PoseSource("candidate", "candidate", np.array([0.5, 1.5]), np.zeros(2), np.zeros(2), np.zeros(2))
        rows, _ = compare_sources(c, {"ins": ref, "candidate": candidate}, reference="ins", common_coverage=True)
        self.assertEqual(rows["ins"]["detections_scored"], rows["candidate"]["detections_scored"])
        self.assertLess(rows["ins"]["coverage_fraction"], 1)
        self.assertEqual(rows["candidate"]["association_reference"], "ins")


class Variants(unittest.TestCase):
    def test_baseline_stays_old_when_current_config_is_fixed(self):
        cfg = {"odom_filter_node": {"ros__parameters": {"twist0": "imu/body_twist", "twist0_config": [False] * 15}}}
        with tempfile.TemporaryDirectory() as folder:
            paths = [ekf_eval.write_variant(n, folder, cfg) for n in ("car", "relay")]
            params = [yaml.safe_load(Path(p).read_text())["odom_filter_node"]["ros__parameters"] for p in paths]
        self.assertEqual(params[0]["twist0"], "imu/velocity")
        self.assertEqual(params[1]["twist0"], "imu/body_twist")
        self.assertEqual(params[0]["twist0_config"], params[1]["twist0_config"])
        self.assertEqual(cfg["odom_filter_node"]["ros__parameters"]["twist0_config"], [False] * 15)

    def test_per_cone_rows_not_message_rates(self):
        class Data:
            streams = {"slam_map": map_stream([0] * 6, [0] * 6)}

        self.assertEqual(timing_report(Data()), {})

    def test_cross_covariances_rotate(self):
        file = ROOT / "src/navigation/nav_bringup/scripts/ins_twist_relay_node.py"
        spec = importlib.util.spec_from_file_location("relay", file)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        a = np.arange(36, dtype=float).reshape(6, 6)
        covariance = a @ a.T
        rot = np.eye(6)
        rot[:2, :2] = [[0.6, 0.8], [-0.8, 0.6]]
        result = np.array(mod.rotate_covariance(covariance.ravel(), 0.6, 0.8)).reshape(6, 6)
        np.testing.assert_allclose(result, rot @ covariance @ rot.T)
        np.testing.assert_allclose(result, result.T)


if __name__ == "__main__":
    unittest.main()

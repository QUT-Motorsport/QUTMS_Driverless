"""checks for withheld map-spacing evaluation and batch cleanup"""

import importlib.util
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from analytics.cone_map import Cones
from analytics.geometry import PoseSource
from analytics.landmark_slam import LandmarkSlamConfig
from analytics.refinement import checkpoints, identities, reference_labels, spacing_errors
from slam_batch import cleanup_intermediates


def model(early, refined):
    return {
        "early": {"map": np.array(early), "identities": {i: i for i in range(len(early))}},
        "refined": {"map": np.array(refined)},
        "early_cones_seen_later": list(range(len(early))),
        "early_cones_reacquired_after_gap": [],
        "later_matches_to_early_cones": 10,
    }


class Refinement(unittest.TestCase):
    def setUp(self):
        self.points = np.array([[3.0, 2.0], [3.0, -2.0], [7.0, 2.0], [7.0, -2.0]])
        self.times = np.arange(40) * 0.125
        self.cones = Cones(
            np.repeat(self.times, 4), np.tile(self.points[:, 0], 40), np.tile(self.points[:, 1], 40), (0, 0, 0)
        )
        self.odom = PoseSource("test", "", self.times, np.zeros(40), np.zeros(40), np.zeros(40))

    def test_spacing_detects_refinement_without_car_pose(self):
        labels = np.tile(np.arange(4), 40)
        m = model(self.points * 1.1, self.points)
        r = spacing_errors(self.cones, labels, 3.0, {"ekf": m, "gtsam": m})
        self.assertEqual(r["unique_pairs"], 6)
        self.assertGreater(r["models"]["gtsam"]["early"]["median_pair_error_m"], 0.3)
        self.assertLess(r["models"]["gtsam"]["refined"]["median_pair_error_m"], 1e-12)
        theta = 0.8
        rot = np.array([[np.cos(theta), -np.sin(theta)], [np.sin(theta), np.cos(theta)]])
        transformed = self.points @ rot.T + [9, 4]
        m2 = model(transformed * 1.1, transformed)
        rr = spacing_errors(self.cones, labels, 3.0, {"gtsam": m2})
        self.assertLess(rr["models"]["gtsam"]["refined"]["median_pair_error_m"], 1e-12)

    def test_bad_spacing_is_not_discarded(self):
        m = model(self.points, self.points * 10)
        r = spacing_errors(self.cones, np.tile(np.arange(4), 40), 3.0, {"gtsam": m})
        self.assertEqual(r["unique_pairs"], 6)
        self.assertGreater(r["models"]["gtsam"]["refined"]["median_pair_error_m"], 30)

    def test_reference_groups_do_not_use_future_sightings(self):
        labels, centers = reference_labels(self.cones, self.odom, 1.5)
        moved = Cones(self.cones.t, self.cones.x.copy(), self.cones.y.copy(), self.cones.mount)
        moved.x[moved.t >= 1.5] += 100
        other, centers2 = reference_labels(moved, self.odom, 1.5)
        np.testing.assert_equal(centers, centers2)
        np.testing.assert_equal(labels[self.cones.t < 1.5], other[self.cones.t < 1.5])

    def test_unknown_cones_reduce_coverage(self):
        labels = np.full(len(self.cones.t), -1)
        m = model(self.points, self.points)
        r = spacing_errors(self.cones, labels, 3.0, {"gtsam": m})
        self.assertEqual(r["unique_pairs"], 0)
        self.assertEqual(r["detection_coverage"], 0)
        self.assertIsNone(r["models"]["gtsam"]["early"]["median_pair_error_m"])

    def test_ambiguous_training_identity_is_rejected(self):
        self.assertEqual(identities({(0, 1): 5, (0, 2): 5}), {})

    @unittest.skipUnless(importlib.util.find_spec("gtsam"), "install GTSAM")
    def test_withheld_observations_never_enter_either_estimator(self):
        cfg = LandmarkSlamConfig(heading_sigma=0)
        labels, _ = reference_labels(self.cones, self.odom, 1.5)
        changed = Cones(self.cones.t, self.cones.x.copy(), self.cones.y.copy(), self.cones.mount)
        changed.x[changed.t >= 3.0] += 7
        for backend in ("ekf", "gtsam"):
            before = checkpoints(self.cones, self.odom, cfg, labels, 1.5, 3.0, None, backend)
            after = checkpoints(changed, self.odom, cfg, labels, 1.5, 3.0, None, backend)
            self.assertEqual(before["training_frames"], 24)
            self.assertLess(before["refined"]["t"], 3.0)
            np.testing.assert_equal(before["refined"]["map"], after["refined"]["map"])


class Cleanup(unittest.TestCase):
    def test_only_successful_generated_exports_are_removed(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            run = root / "run"
            run.mkdir()
            generated = run / "gtsam_estimates.npz"
            generated.write_bytes(b"generated")
            source = root / "original.mcap"
            source.write_bytes(b"source")
            sparse = run / "refinement_maps.npz"
            sparse.write_bytes(b"keep")
            results = [
                {
                    "status": "failed",
                    "runs": {"ins_heading": {"status": "complete", "report": str(run / "slam_ab.json")}},
                }
            ]
            self.assertEqual(cleanup_intermediates(results, root), [])
            self.assertTrue(generated.exists())
            results[0]["status"] = "complete"
            self.assertEqual(len(cleanup_intermediates(results, root)), 1)
            self.assertTrue(source.exists())
            self.assertTrue(sparse.exists())

    def test_external_symlink_is_never_deleted(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            out = root / "out"
            out.mkdir()
            target = root / "keep"
            target.write_text("keep")
            (out / "gtsam_estimates.npz").symlink_to(target)
            result = {
                "status": "complete",
                "runs": {"ins_heading": {"status": "complete", "report": str(out / "slam_ab.json")}},
            }
            with self.assertRaises(ValueError):
                cleanup_intermediates([result], out)
            self.assertTrue(target.exists())


if __name__ == "__main__":
    unittest.main()

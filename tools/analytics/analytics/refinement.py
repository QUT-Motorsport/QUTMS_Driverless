"""map spacing checks using cone sightings withheld from mapping"""

from collections import Counter, defaultdict
from itertools import combinations

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial import cKDTree

from .cone_map import associate, to_world
from .geometry import compose
from .landmark_slam import _inverse, make_slam


def reference_labels(cones, odom, early_end, radius=0.75, margin=0.2):
    """build reference groups from early observations only"""
    wx, wy, covered = to_world(cones, odom)
    xy = np.column_stack((wx, wy))
    usable = covered & np.isfinite(xy).all(axis=1) & (cones.range > 1) & (cones.range < 12)
    early = usable & (cones.t < early_end)
    groups = associate(wx[early], wy[early], eps=0.5, min_samples=5)
    centers = []
    for group in np.unique(groups[groups >= 0]):
        points = xy[early][groups == group]
        center = np.median(points, axis=0)
        if np.percentile(np.linalg.norm(points - center, axis=1), 90) <= 0.5:
            centers.append(center)
    centers = np.asarray(centers).reshape(-1, 2)
    labels = np.full(len(cones.t), -1, dtype=int)
    if len(centers):
        idx = np.flatnonzero(usable)
        distances, nearest = cKDTree(centers).query(xy[idx], k=2)
        ok = (distances[:, 0] <= radius) & (distances[:, 1] - distances[:, 0] >= margin)
        labels[idx[ok]] = nearest[ok, 0]
    # Multiple detections of the same reference cone in a frame are ambiguous.
    _, inv = np.unique(cones.t, return_inverse=True)
    for frame in np.split(np.argsort(inv, kind="stable"), np.cumsum(np.bincount(inv))[:-1]):
        ids, counts = np.unique(labels[frame][labels[frame] >= 0], return_counts=True)
        labels[frame[np.isin(labels[frame], ids[counts > 1])]] = -1
    return labels, centers


def identities(votes, minimum=5, dominance=0.7):
    """identify map cones using accepted early training associations"""
    if not votes:
        return {}
    groups = sorted({i for i, _ in votes})
    landmarks = sorted({j for _, j in votes})
    counts = np.array([[votes.get((i, j), 0) for j in landmarks] for i in groups])
    rows, cols = linear_sum_assignment(-counts)
    return {
        groups[i]: landmarks[j]
        for i, j in zip(rows, cols)
        if counts[i, j] >= minimum and counts[i, j] / counts[i].sum() >= dominance
    }


def checkpoints(cones, odom, cfg, labels, early_end, training_end, heading_ok, backend):
    times, inv = np.unique(cones.t, return_inverse=True)
    ox, oy, yaw, covered = odom.at(times)
    frames = np.split(np.argsort(inv, kind="stable"), np.cumsum(np.bincount(inv))[:-1])
    bx, by, _ = compose(cones.mount, (cones.x, cones.y, 0.0))
    z_all = np.column_stack((bx, by))
    use_heading = heading_ok(times) if heading_ok else np.zeros(len(times), dtype=bool)
    selected = np.flatnonzero(covered & (times < training_end))
    early_indices = selected[times[selected] < early_end]
    if not len(early_indices) or early_indices[-1] == selected[-1]:
        raise ValueError("need observations before and after the early checkpoint")
    early_last = early_indices[-1]
    estimator = make_slam(cfg, backend)
    previous = first = early = None
    votes = Counter()
    last_seen = {}
    reacquired, later_seen = set(), set()
    later_matches = 0
    distance = 0.0
    history = []
    for k in selected:
        pose = (ox[k], oy[k], yaw[k])
        if first is None:
            first = pose
        if previous is not None:
            distance += float(np.hypot(pose[0] - previous[0], pose[1] - previous[1]))
            estimator.predict(compose(_inverse(previous), pose))
        previous = pose
        if cfg.heading_sigma > 0 and use_heading[k]:
            estimator.update_heading(pose[2] - first[2], cfg.heading_sigma)
        indices = frames[k]
        r = np.linalg.norm(z_all[indices], axis=1)
        indices = indices[(r > max(cfg.min_range, 1e-6)) & (r < cfg.max_range)]
        estimator.update(z_all[indices], times[k])
        history.append(estimator.mu[:3].copy())
        for i, j in estimator.last_matches:
            label = int(labels[indices[i]])
            if k <= early_last and label >= 0:
                votes[label, j] += 1
            if early is not None and j < len(early["map"]):
                later_matches += 1
                later_seen.add(j)
                if j in last_seen and times[k] - last_seen[j][0] >= 10 and distance - last_seen[j][1] >= 5:
                    reacquired.add(j)
            last_seen[j] = (times[k], distance)
        if k == early_last:
            early = {
                "t": float(times[k]),
                "map": estimator.landmarks().copy(),
                "identities": identities(votes),
                "poses": estimator.trajectory().copy() if backend == "gtsam" else np.array(history),
                "frames": len(history),
            }
    result = {
        "early": early,
        "refined": {"t": float(times[selected[-1]]), "map": estimator.landmarks().copy()},
        "training_frames": len(selected),
        "heading_frames": int(use_heading[selected].sum()) if cfg.heading_sigma > 0 else 0,
        "later_matches_to_early_cones": later_matches,
        "early_cones_seen_later": sorted(later_seen),
        "early_cones_reacquired_after_gap": sorted(reacquired),
    }
    if backend == "gtsam":
        after = estimator.trajectory()[: early["frames"]]
        revision = np.linalg.norm(after[:, :2] - early["poses"][:, :2], axis=1)
        result["historical_position_revision_m"] = {
            "median": float(np.median(revision)),
            "p95": float(np.percentile(revision, 95)),
            "max": float(revision.max()),
        }
    return result


def spacing_errors(cones, labels, heldout_start, models, min_observations=3):
    """compare fixed map identities using pose-independent held-out distances"""
    shared = sorted(set.intersection(*(set(m["early"]["identities"]) for m in models.values())))
    mask = cones.t >= heldout_start
    idx = np.flatnonzero(mask)
    if len(idx):
        _, inv = np.unique(cones.t[idx], return_inverse=True)
        frames = np.split(idx[np.argsort(inv, kind="stable")], np.cumsum(np.bincount(inv))[:-1])
    else:
        frames = []
    pair_observations = defaultdict(list)
    eligible_points, eligible_frames = 0, 0
    for frame in frames:
        kept = frame[np.isin(labels[frame], shared)]
        eligible_points += len(kept)
        eligible_frames += len(kept) >= 2
        for a, b in combinations(kept, 2):
            d = float(np.hypot(cones.x[a] - cones.x[b], cones.y[a] - cones.y[b]))
            if 1 <= d <= 15:
                pair_observations[tuple(sorted((int(labels[a]), int(labels[b]))))].append(d)
    pair_observations = {pair: np.array(obs) for pair, obs in pair_observations.items() if len(obs) >= min_observations}
    report = {
        "heldout_frames": len(frames),
        "heldout_detections": int(mask.sum()),
        "shared_reference_cones": len(shared),
        "eligible_frames": eligible_frames,
        "eligible_detections": eligible_points,
        "detection_coverage": eligible_points / max(1, int(mask.sum())),
        "unique_pairs": len(pair_observations),
        "pair_observations": sum(map(len, pair_observations.values())),
        "status": "usable" if len(pair_observations) >= 5 else "insufficient shared cone pairs",
        "models": {},
        "pairs": [],
    }
    for (a, b), observed in sorted(pair_observations.items()):
        row = {
            "reference_cones": [a, b],
            "observations": len(observed),
            "observed_median_m": float(np.median(observed)),
            "errors": {},
        }
        for name, model in models.items():
            i, j = (model["early"]["identities"][v] for v in (a, b))
            row["errors"][name] = {}
            for stage in ("early", "refined"):
                points = model[stage]["map"]
                predicted = float(np.linalg.norm(points[i] - points[j]))
                row["errors"][name][stage] = {
                    "map_distance_m": predicted,
                    "mean_absolute_error_m": float(np.mean(np.abs(predicted - observed))),
                }
            row["errors"][name]["both_seen_later"] = (
                i in model["early_cones_seen_later"] and j in model["early_cones_seen_later"]
            )
        report["pairs"].append(row)
    for name, model in models.items():
        summary = {}
        for stage in ("early", "refined"):
            e = [row["errors"][name][stage]["mean_absolute_error_m"] for row in report["pairs"]]
            summary[stage] = {
                "median_pair_error_m": float(np.median(e)) if e else None,
                "p95_pair_error_m": float(np.percentile(e, 95)) if e else None,
            }
        summary["pairs_improved"] = sum(
            row["errors"][name]["refined"]["mean_absolute_error_m"]
            < row["errors"][name]["early"]["mean_absolute_error_m"]
            for row in report["pairs"]
        )
        summary["pairs_with_both_cones_seen_later"] = sum(
            row["errors"][name]["both_seen_later"] for row in report["pairs"]
        )
        summary["later_matches_to_early_cones"] = model["later_matches_to_early_cones"]
        summary["early_cones_reacquired_after_gap"] = len(model["early_cones_reacquired_after_gap"])
        summary["early_map_size"] = len(model["early"]["map"])
        summary["refined_map_size"] = len(model["refined"]["map"])
        summary["historical_position_revision_m"] = model.get("historical_position_revision_m")
        report["models"][name] = summary
    return report

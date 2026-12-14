"""car config at the time of a bag"""

import datetime
import subprocess

import numpy as np
import yaml

FILES = {
    "sbg": "src/navigation/nav_bringup/config/EllipseD.yaml",
    "localisation": "src/navigation/nav_bringup/config/localisation_params.yaml",
    "slam": "src/navigation/nav_bringup/config/slam_toolbox_params.yaml",
    "control": "src/control/controllers/config/control.yaml",
    "steering": "src/hardware/steering_actuator/config/steering.yaml",
}


def _git(repo, *args):
    return subprocess.run(["git", "-C", repo, *args], capture_output=True, text=True, check=True).stdout.strip()


def commit_at(repo, ref, when):
    """last commit on a branch before a time"""
    iso = datetime.datetime.fromtimestamp(when, datetime.timezone.utc).isoformat()
    commit = _git(repo, "rev-list", "-1", f"--before={iso}", ref)
    return commit or _git(repo, "rev-list", "--max-parents=0", "-1", ref)


def commit_after(repo, ref, when):
    """first commit on a branch after a time, configs are often committed after a track day"""
    iso = datetime.datetime.fromtimestamp(when, datetime.timezone.utc).isoformat()
    commits = _git(repo, "rev-list", "--reverse", f"--since={iso}", ref).split()
    return commits[0] if commits else None


def controller_error(repo, commit, data):
    """how well a commit's controller reproduces the recorded steering on big turns"""
    try:
        p = yaml.safe_load(_git(repo, "show", f"{commit}:{FILES['control']}"))["vel_to_ackermann_node"][
            "ros__parameters"
        ]
        node = _git(repo, "show", f"{commit}:src/control/controllers/controllers/node_vel_to_ackermann.py")
    except (subprocess.CalledProcessError, KeyError, TypeError):
        return None
    if not data.has("cmd_vel", "drive_cmd"):
        return None
    sign = -1.0 if "steering_angle = -steering" in node else 1.0
    cv, cmd = data.streams["cmd_vel"], data.streams["drive_cmd"]
    i = np.searchsorted(cv["t_rx"], cmd["t_rx"], side="right") - 1
    ok = i >= 0
    vx, wz = cv["vx"][i[ok]], cv["wz"][i[ok]]
    with np.errstate(divide="ignore", invalid="ignore"):
        geo = np.degrees(np.arctan(p.get("wheelbase", 1.5) * wz / vx)) * p.get("Kp", 4.0)
    # past the limit the lateral term is off, so only the turn term remains
    big = np.abs(geo) > p.get("angle_limit", 40.0)
    if big.sum() < 20:
        return None
    return float(np.median(np.abs(cmd["steering"][ok][big] - sign * geo[big])))


def load(repo, ref, when, data=None):
    """configs from the branch as it was when the bag was recorded, checked against the bag when possible"""
    commit = commit_at(repo, ref, when)
    check = None
    after = commit_after(repo, ref, when)
    if data is not None and after:
        scores = {c: controller_error(repo, c, data) for c in (commit, after)}
        if all(v is not None for v in scores.values()):
            commit = min(scores, key=scores.get)
            check = scores[commit]
    out = {
        "commit": commit[:8],
        "commit_date": _git(repo, "log", "-1", "--format=%ad", "--date=short", commit),
        "ref": ref,
    }
    for key, path in FILES.items():
        try:
            out[key] = yaml.safe_load(_git(repo, "show", f"{commit}:{path}"))
        except subprocess.CalledProcessError:
            pass
    return out

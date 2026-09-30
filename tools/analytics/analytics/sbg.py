"""sbg ins and gnss checks"""

import numpy as np

from .geometry import wrap

SOLUTION_MODES = {0: "UNINITIALIZED", 1: "VERTICAL_GYRO", 2: "AHRS", 3: "NAV_VELOCITY", 4: "NAV_POSITION"}
GNSS_TYPES = {
    0: "NO_SOLUTION",
    1: "UNKNOWN",
    2: "SINGLE",
    3: "PSRDIFF",
    4: "SBAS",
    5: "OMNISTAR",
    6: "RTK_FLOAT",
    7: "RTK_INT",
    8: "PPP_FLOAT",
    9: "PPP_INT",
    10: "FIXED",
}

# message sizes on the serial link
SBG_FRAME_BYTES = {
    "sbg_imu_data": 67,
    "sbg_ekf_euler": 41,
    "sbg_ekf_nav": 81,
    "sbg_gps_pos": 66,
    "sbg_gps_vel": 53,
    "sbg_gps_hdt": 40,
    "sbg_status": 36,
}
# not read but sent on the car
SBG_EXTRA_STREAMS_BYTES = {"ekf_quat": 45}


def _fractions(values, names=None):
    vals, counts = np.unique(values.astype(int), return_counts=True)
    return {(names or {}).get(v, str(v)): float(c / counts.sum()) for v, c in zip(vals, counts)}


def ins_status(nav):
    flags = ["attitude_valid", "heading_valid", "velocity_valid", "position_valid"]
    aiding = ["gps1_pos_used", "gps1_vel_used", "gps1_hdt_used", "mag_ref_used", "odo_used", "zupt_used"]
    return {
        "solution_mode": _fractions(nav["solution_mode"], SOLUTION_MODES),
        "valid": {f: float(nav[f].mean()) for f in flags},
        "aiding_used": {f: float(nav[f].mean()) for f in aiding},
        "mag_and_hdt_fraction": float(np.mean((nav["mag_ref_used"] > 0) & (nav["gps1_hdt_used"] > 0))),
        "pos_acc_median_m": float(np.median(np.hypot(nav["pos_acc_x"], nav["pos_acc_y"]))),
        "pos_acc_p95_m": float(np.percentile(np.hypot(nav["pos_acc_x"], nav["pos_acc_y"]), 95)),
        "vel_acc_median_mps": float(np.median(np.hypot(nav["vel_acc_x"], nav["vel_acc_y"]))),
    }


def gnss_status(data):
    s = data.streams
    out = {}
    if data.has("sbg_gps_pos"):
        p = s["sbg_gps_pos"]
        out["fix_type"] = _fractions(p["type"], GNSS_TYPES)
        out["sv_used_median"] = float(np.median(p["sv_used"]))
        out["pos_acc_median_m"] = float(np.median(np.hypot(p["pos_acc_x"], p["pos_acc_y"])))
        out["corrections_received"] = bool((p["diff_age"] < 65535).any())
    if data.has("sbg_gps_hdt"):
        h = s["sbg_gps_hdt"]
        out["hdt_acc_median_deg"] = float(np.median(h["heading_acc_deg"]))
        out["hdt_baseline_m"] = float(np.median(h["baseline"]))
    if data.has("sbg_ekf_euler"):
        out["ins_yaw_acc_median_deg"] = float(np.degrees(np.median(s["sbg_ekf_euler"]["yaw_acc"])))
    return out


def _robust(diff_deg):
    med = float(np.median(diff_deg))
    return med, float(np.median(np.abs(diff_deg - med)) * 1.4826)


def _pick_convention(candidates, reference_deg):
    """pick the heading convention that fits the data"""
    best = None
    for name, values in candidates.items():
        med, spread = _robust(np.degrees(wrap(np.radians(values - reference_deg))))
        if best is None or spread < best[2]:
            best = (name, med, spread)
    return best


def hdt_valid(h):
    """valid gnss heading samples"""
    return (h["status"].astype(int) & 0x3F) == 0


def heading_consistency(data, min_speed=1.0, straight_wz=0.05):
    """compare ins heading with gnss heading and travel direction"""
    s = data.streams
    out = {}
    if not data.has("sbg_ekf_euler"):
        return out
    eu = s["sbg_ekf_euler"]
    order = np.argsort(eu["t"])
    t_eu, yaw_eu = eu["t"][order], np.unwrap(eu["yaw"][order])

    def yaw_rad(t):
        return np.interp(t, t_eu, yaw_eu)

    heading_conventions = {"compass": lambda t: np.degrees(yaw_rad(t)), "enu": lambda t: 90 - np.degrees(yaw_rad(t))}
    heading = heading_conventions["compass"]

    if data.has("sbg_gps_hdt"):
        h = s["sbg_gps_hdt"]
        ok = hdt_valid(h)
        out["hdt_valid_fraction"] = float(ok.mean())
        if ok.sum() > 5:
            candidates = {k: f(h["t"][ok]) for k, f in heading_conventions.items()}
            name, med, spread = _pick_convention(candidates, h["heading_deg"][ok])
            heading = heading_conventions[name]
            out["ekf_euler_yaw_convention"] = name
            out["hdt_offset_median_deg"] = med
            out["hdt_offset_spread_deg"] = spread

    if data.has("sbg_ekf_nav"):
        n = s["sbg_ekf_nav"]
        speed = np.hypot(n["vx"], n["vy"])
        rate = np.gradient(np.unwrap(np.radians(heading(n["t"]))), n["t"])
        straight = (speed > min_speed) & (np.abs(rate) < straight_wz)
        if straight.sum() > 20:
            course = {
                "ned": np.degrees(np.arctan2(n["vy"], n["vx"]))[straight],
                "enu": np.degrees(np.arctan2(n["vx"], n["vy"]))[straight],
            }
            name, med, spread = _pick_convention(course, heading(n["t"][straight]))
            out["ekf_nav_velocity_convention"] = name
            out["slip_straight_median_deg"] = -med
            out["slip_straight_spread_deg"] = spread
            out["slip_straight_samples"] = int(straight.sum())

    if data.has("sbg_gps_vel"):
        g = s["sbg_gps_vel"]
        fast = np.hypot(g["vx"], g["vy"]) > min_speed
        if fast.sum() > 5:
            med, spread = _robust(np.degrees(wrap(np.radians(g["course_deg"][fast] - heading(g["t"][fast])))))
            out["gnss_course_minus_heading_median_deg"] = med
            out["gnss_course_minus_heading_spread_deg"] = spread
    return out


def velocity_consistency(data, min_speed=1.0):
    s = data.streams
    out = {}
    if not data.has("sbg_ekf_nav"):
        return out
    n = s["sbg_ekf_nav"]
    order = np.argsort(n["t"])
    t_ins, v_ins = n["t"][order], np.hypot(n["vx"], n["vy"])[order]
    if data.has("sbg_gps_vel"):
        g = s["sbg_gps_vel"]
        diff = np.hypot(g["vx"], g["vy"]) - np.interp(g["t"], t_ins, v_ins)
        out["gnss_minus_ins_speed_median"] = float(np.median(diff))
        out["gnss_minus_ins_speed_mad"] = float(np.median(np.abs(diff - np.median(diff))) * 1.4826)
    if data.has("ekf_odom"):
        e = s["ekf_odom"]
        v_ekf = np.hypot(e["vx"], e["vy"])
        v_ref = np.interp(e["t"], t_ins, v_ins)
        moving = v_ref > min_speed
        if moving.any():
            out["ekf_speed_error_median"] = float(np.median(v_ekf[moving] - v_ref[moving]))
            out["ekf_speed_dropout_fraction"] = float((v_ekf[moving] < 0.5 * v_ref[moving]).mean())
    if data.has("ins_odom"):
        out["ins_odom_var_yaw_median"] = float(np.median(s["ins_odom"]["var_yaw"]))
        out["ins_odom_zero_wz_covariance_fraction"] = float(np.mean(s["ins_odom"]["var_wz"] <= 0))
        out["ins_odom_var_xy_median"] = float(np.median(s["ins_odom"]["var_x"] + s["ins_odom"]["var_y"]))
    return out


def imu_stationary(data, max_speed=0.05, min_samples=50):
    """gyro bias and noise while stopped"""
    s = data.streams
    if not data.has("sbg_imu_data", "sbg_ekf_nav"):
        return {}
    imu, n = s["sbg_imu_data"], s["sbg_ekf_nav"]
    order = np.argsort(n["t"])
    speed = np.interp(imu["t"], n["t"][order], np.hypot(n["vx"], n["vy"])[order])
    still = speed < max_speed
    out = {
        "accels_in_range": float(imu["accels_in_range"].mean()),
        "gyros_in_range": float(imu["gyros_in_range"].mean()),
        "stationary_samples": int(still.sum()),
    }
    if still.sum() >= min_samples:
        out["gyro_z_bias_dps"] = float(np.degrees(imu["gz"][still].mean()))
        out["gyro_z_noise_dps"] = float(np.degrees(imu["gz"][still].std()))
        out["accel_xy_noise"] = float(np.hypot(imu["ax"][still].std(), imu["ay"][still].std()))
    return out


def link_load(data, baud=115200):
    """serial link load"""
    capacity = baud / 10.0  # bytes per second
    per_stream = {}
    for name, size in SBG_FRAME_BYTES.items():
        if data.has(name):
            t = data.streams[name]["t_rx"]
            per_stream[name] = size * (len(t) - 1) / (t[-1] - t[0])
    total = sum(per_stream.values())
    if "sbg_ekf_euler" in per_stream:  # add ekf_quat
        t = data.streams["sbg_ekf_euler"]["t_rx"]
        total += SBG_EXTRA_STREAMS_BYTES["ekf_quat"] * (len(t) - 1) / (t[-1] - t[0])
    return {"baud": baud, "bytes_per_s": total, "utilisation": total / capacity}

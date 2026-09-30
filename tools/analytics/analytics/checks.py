"""findings from positioning metrics"""

from dataclasses import dataclass
import os

import yaml

OK, INFO, WARN, ERROR = "ok", "info", "warn", "error"
LEVEL_ORDER = {ERROR: 0, WARN: 1, INFO: 2, OK: 3}


@dataclass
class Finding:
    level: str
    area: str
    title: str
    detail: str
    suggestion: str = ""


def load_configs(config_dir):
    """load car configs"""
    out = {}
    for key, name in [("sbg", "EllipseD.yaml"), ("localisation", "localisation_params.yaml")]:
        path = os.path.join(config_dir, name)
        if os.path.isfile(path):
            with open(path) as f:
                out[key] = yaml.safe_load(f)
    return out


def _get(d, *keys, default=None):
    for k in keys:
        if not isinstance(d, dict) or k not in d:
            return default
        d = d[k]
    return d


def run_checks(m, configs=None):
    """turn metrics into findings"""
    configs = configs or {}
    f = []
    timing = m.get("timing", {})
    sbg_cfg = _get(configs, "sbg", "sbg_driver_node", "ros__parameters", default={})
    loc_cfg = _get(configs, "localisation", "odom_filter_node", "ros__parameters", default={})

    # timing
    stalls = m.get("stalls", [])
    if stalls:
        longest = max(s["duration"] for s in stalls)
        f.append(
            Finding(
                WARN if longest > 0.5 else INFO,
                "timing",
                f"{len(stalls)} multi-stream gap(s), longest {longest:.2f}s",
                "Several recorded streams have overlapping gaps. Some may share a driver or sensor, "
                "so this does not identify recording, CPU/IO or DDS as the cause.",
                "Check CPU/disk load while recording; consider a separate recording host or fewer/lighter topics.",
            )
        )
    ins_rate = _get(timing, "ins_odom", "rate_hz")
    if ins_rate is not None and ins_rate < 45:
        f.append(
            Finding(
                WARN,
                "sbg",
                f"INS output only {ins_rate:.0f} Hz",
                f"/imu/odometry arrives at {ins_rate:.1f} Hz (median gap "
                f"{_get(timing, 'ins_odom', 'dt_median_ms'):.0f} ms). Nav2 and the EKF use it for odometry.",
                "See serial link load below; the device output rate is set on the device while confWithRos is false.",
            )
        )
    load = m.get("sbg_link", {})
    if load.get("utilisation", 0) > 1.2:
        f.append(
            Finding(
                INFO,
                "sbg",
                f"SBG output exceeds what {load['baud']} baud could carry",
                f"Estimated {load['bytes_per_s']:.0f} B/s of SBG logs, so the device must have been on a faster "
                "link or different config for this bag than EllipseD.yaml says.",
            )
        )
    elif load.get("utilisation", 0) > 0.6:
        f.append(
            Finding(
                WARN,
                "sbg",
                f"SBG serial link ~{load['utilisation'] * 100:.0f}% utilised at {load['baud']} baud",
                f"Estimated {load['bytes_per_s']:.0f} B/s of SBG logs against ~{load['baud'] / 10:.0f} B/s "
                "capacity. Near saturation, logs get dropped or delayed, giving uneven INS rates and jittery stamps "
                "(time_reference is 'ros', so stamps are receive times).",
                "Raise the UART baud rate (e.g. 921600) on the device and in EllipseD.yaml, or drop unneeded logs "
                "(ekf_quat duplicates ekf_euler, gps1_raw is large).",
            )
        )
    gps_rate = _get(timing, "sbg_gps_pos", "rate_hz")
    if gps_rate is not None and gps_rate < 2:
        f.append(
            Finding(
                INFO,
                "gnss",
                f"GNSS messages reach ROS at only {gps_rate:.1f} Hz",
                "The INS fuses GNSS internally, but the raw GNSS topics are too sparse to cross-check the INS "
                "in detail. This is usually the same link-bandwidth issue.",
            )
        )
    ekf_rate = _get(timing, "ekf_odom", "rate_hz")
    ekf_freq = loc_cfg.get("frequency")
    if ekf_rate is not None and ekf_freq and ekf_rate < 0.8 * ekf_freq:
        f.append(
            Finding(
                INFO,
                "ekf",
                f"robot_localization publishes {ekf_rate:.0f} Hz vs {ekf_freq:.0f} Hz configured",
                "The filter is running slower than its configured frequency, usually from CPU load or from "
                "waiting on inputs.",
            )
        )

    # ins and gnss
    ins = m.get("ins", {})
    nav_pos = _get(ins, "solution_mode", "NAV_POSITION", default=0.0)
    if ins and nav_pos < 0.99:
        f.append(
            Finding(
                ERROR if nav_pos < 0.9 else WARN,
                "sbg",
                f"INS in full NAV_POSITION mode only {nav_pos * 100:.1f}% of the time",
                f"Solution modes: {ins['solution_mode']}",
                "Let the INS align before starting (drive a short figure-8 with GNSS lock).",
            )
        )
    mag = _get(ins, "aiding_used", "mag_ref_used", default=0.0)
    hdt = _get(ins, "aiding_used", "gps1_hdt_used", default=0.0)
    together = ins.get("mag_and_hdt_fraction", 0.0)
    if together > 0.05:
        f.append(
            Finding(
                WARN,
                "sbg",
                f"Magnetometer and dual-antenna heading both used {together * 100:.0f}% of the time",
                "Both aiding flags are true in the same samples. This alone does not show magnetic interference "
                "or explain a heading discrepancy.",
                "Compare heading disagreement with each aiding state before testing a device setting change.",
            )
        )
    heading = m.get("heading", {})
    if heading.get("hdt_valid_fraction", 1.0) < 0.9:
        f.append(
            Finding(
                WARN,
                "gnss",
                f"Dual-antenna heading valid only {heading['hdt_valid_fraction'] * 100:.0f}% of the time",
                "The GNSS heading solution reported insufficient observations or an error for the rest.",
                "Check antenna sky view and cabling; without GNSS heading the INS falls back to magnetometer/"
                "motion heading.",
            )
        )
    if "hdt_offset_median_deg" in heading:
        off, spread = heading["hdt_offset_median_deg"], heading["hdt_offset_spread_deg"]
        bad = abs(off) > 1.0 or spread > 1.0
        f.append(
            Finding(
                WARN if bad else OK,
                "sbg",
                f"INS heading vs dual-antenna heading: {off:+.2f}° (spread {spread:.2f}°)",
                "Heading error rotates every lidar detection about the car: 1° is ~17 cm at 10 m."
                + (" This run disagrees by more than 1°." if bad else ""),
                "Check the heading-difference plot for when it happens (often before the INS converges early in "
                "a run), and check the antenna baseline/lever arm config on the device."
                if bad
                else "",
            )
        )
    if "slip_straight_median_deg" in heading:
        slip = heading["slip_straight_median_deg"]
        f.append(
            Finding(
                WARN if abs(slip) > 1.0 else OK,
                "sbg",
                f"Travel direction vs heading on straights: {slip:+.2f}°",
                f"Median over {heading['slip_straight_samples']} samples driving straight above 1 m/s. "
                "A persistent difference can come from yaw alignment, sideslip, antenna geometry or timing.",
                "Verify straight runs and mounting geometry before changing misYaw." if abs(slip) > 1.0 else "",
            )
        )
    gnss = m.get("gnss", {})
    if gnss.get("fix_type") and not any(k.startswith(("RTK", "PPP", "SBAS", "PSRDIFF")) for k in gnss["fix_type"]):
        f.append(
            Finding(
                INFO,
                "gnss",
                f"GNSS is standalone ({', '.join(gnss['fix_type'])}), ~{gnss.get('pos_acc_median_m', 0):.2f} m",
                "No differential fix type was recorded. The reported accuracy is the receiver estimate, "
                "not measured position error. GNSS also affects the INS used by local SLAM.",
                "Evaluate differential corrections on repeated runs if absolute position or INS drift is limiting.",
            )
        )
    vel = m.get("velocity", {})
    if vel.get("ins_odom_var_yaw_median", 1) < 1e-4:
        f.append(
            Finding(
                INFO,
                "ekf",
                "robot_localization treats INS yaw as near-perfect",
                f"/imu/odometry yaw variance is ~{vel['ins_odom_var_yaw_median']:.1e} rad², so the EKF passes INS "
                "yaw through almost unchanged. That's fine while INS heading is good; it means the EKF can't "
                "correct a heading error like the one the heading check can detect.",
            )
        )
    zero_wz = vel.get("ins_odom_zero_wz_covariance_fraction", 0.0)
    if zero_wz > 0:
        f.append(Finding(WARN, "ekf", f"INS odometry yaw-rate covariance is zero in {zero_wz:.0%} of samples",
                         "A zero covariance cannot justify treating yaw rate as exact. The IMU and INS are correlated inputs.",
                         "Compare velocity-only fusion with the current relay before choosing yaw-rate weights."))
    drop = vel.get("ekf_speed_dropout_fraction")
    if drop is not None and drop > 0.02:
        vx_fused = any(len(loc_cfg.get(k, [])) > 6 and loc_cfg[k][6] for k in ("odom0_config", "twist0_config"))
        f.append(
            Finding(
                WARN,
                "ekf",
                f"EKF speed drops below half the INS speed {drop * 100:.0f}% of the time while moving",
                "The EKF (/odometry/filtered) speed is unreliable, which matches the note in nav2_params.yaml."
                + (
                    " localisation_params.yaml doesn't fuse forward speed from the ins"
                    if not vx_fused
                    else ""
                ),
                "Fuse vx (and vy) from the ins (x_dot/y_dot = true) and set use_control: false, "
                "then compare with this report on a replay."
                if not vx_fused
                else "",
            )
        )

    # slam
    s = m.get("slam", {})
    if s and s.get("scored_updates", 0):
        per_min = s["jumps"] / max(m.get("duration", 1) / 60, 1e-6)
        f.append(
            Finding(
                WARN if s["largest_jump_m"] > 0.5 or per_min > 30 else OK,
                "slam",
                f"SLAM correction: {s['jumps']} jumps (largest {s['largest_jump_m']:.2f} m / "
                f"{s['largest_jump_deg']:.1f}°), p99 {s['step_p99_m']:.2f} m",
                "Each step applies the old and new corrections to the same car position. "
                f"All {s['large_corrections']} large corrections are included; their size does not establish a restart. "
                f"{s['uncovered_updates']} updates lack odometry coverage. "
                "These are localisation corrections, not measured physical movement or absolute error.",
                "Inspect the large updates alongside loop closures, scan matches and input timing. "
                "Compare tuning changes on identical inputs before changing scan-matching weights.",
            )
        )

    # cone map
    cm = m.get("cone_map", {})
    floor = m.get("detector_noise", {})
    if cm.get("ins") and cm.get("slam"):
        ins_l, slam_l = cm["ins"]["local_m"], cm["slam"]["local_m"]
        detail = (
            f"Median cone spread within a pass: INS {ins_l * 100:.1f} cm, "
            + (f"EKF {cm['ekf']['local_m'] * 100:.1f} cm, " if cm.get("ekf") else "")
            + f"SLAM {slam_l * 100:.1f} cm."
        )
        if "radial_std_m" in floor:
            detail += f" Detector repeatability when stationary: ~{max(floor['radial_std_m'], floor['tangential_std_m']) * 100:.1f} cm."
        detail += " SLAM matches these same cone points, so its number is partly by construction."
        f.append(Finding(INFO, "cone_map", "Cone map consistency by pose source", detail))

    # config
    if sbg_cfg and sbg_cfg.get("confWithRos") is False:
        f.append(
            Finding(
                INFO,
                "sbg",
                "EllipseD.yaml isn't applied to the device (confWithRos: false)",
                "Output rates, lever arms, alignment and aiding settings in the YAML are ignored; the device uses "
                "whatever was last configured in sbgCenter. The YAML may not match what's on the car.",
                "Export the device config from sbgCenter and keep it in the repo, or set confWithRos: true once the "
                "YAML is verified.",
            )
        )

    return sorted(f, key=lambda x: LEVEL_ORDER[x.level])

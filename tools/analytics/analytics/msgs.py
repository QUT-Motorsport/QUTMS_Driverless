"""convert ros messages to rows"""

import math


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def quat_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _ekf_status(s):
    return {
        "solution_mode": s.solution_mode,
        "attitude_valid": s.attitude_valid,
        "heading_valid": s.heading_valid,
        "velocity_valid": s.velocity_valid,
        "position_valid": s.position_valid,
        "gps1_vel_used": s.gps1_vel_used,
        "gps1_pos_used": s.gps1_pos_used,
        "gps1_hdt_used": s.gps1_hdt_used,
        "mag_ref_used": s.mag_ref_used,
        "odo_used": s.odo_used,
        "zupt_used": s.zupt_used,
    }


def sbg_ekf_nav(m, t_rx):
    yield "sbg_ekf_nav", {
        "t": stamp(m.header),
        "t_rx": t_rx,
        "lat": m.latitude,
        "lon": m.longitude,
        "alt": m.altitude,
        "vx": m.velocity.x,
        "vy": m.velocity.y,
        "vz": m.velocity.z,
        "pos_acc_x": m.position_accuracy.x,
        "pos_acc_y": m.position_accuracy.y,
        "pos_acc_z": m.position_accuracy.z,
        "vel_acc_x": m.velocity_accuracy.x,
        "vel_acc_y": m.velocity_accuracy.y,
        **_ekf_status(m.status),
    }


def sbg_ekf_euler(m, t_rx):
    yield "sbg_ekf_euler", {
        "t": stamp(m.header),
        "t_rx": t_rx,
        "roll": m.angle.x,
        "pitch": m.angle.y,
        "yaw": m.angle.z,
        "roll_acc": m.accuracy.x,
        "pitch_acc": m.accuracy.y,
        "yaw_acc": m.accuracy.z,
    }


def sbg_gps_pos(m, t_rx):
    yield "sbg_gps_pos", {
        "t": stamp(m.header),
        "t_rx": t_rx,
        "lat": m.latitude,
        "lon": m.longitude,
        "pos_acc_x": m.position_accuracy.x,
        "pos_acc_y": m.position_accuracy.y,
        "pos_acc_z": m.position_accuracy.z,
        "status": m.status.status,
        "type": m.status.type,
        "sv_tracked": m.num_sv_tracked,
        "sv_used": m.num_sv_used,
        "diff_age": m.diff_age,
    }


def sbg_gps_vel(m, t_rx):
    yield "sbg_gps_vel", {
        "t": stamp(m.header),
        "t_rx": t_rx,
        "vx": m.velocity.x,
        "vy": m.velocity.y,
        "vel_acc": m.velocity_accuracy.x,
        "status": m.status.vel_status,
        "type": m.status.vel_type,
        "course_deg": m.course,
        "course_acc_deg": m.course_acc,
    }


def sbg_gps_hdt(m, t_rx):
    yield "sbg_gps_hdt", {
        "t": stamp(m.header),
        "t_rx": t_rx,
        "status": m.status,
        "heading_deg": m.true_heading,
        "heading_acc_deg": m.true_heading_acc,
        "baseline": m.baseline,
        "sv_used": m.num_sv_used,
    }


def sbg_imu_data(m, t_rx):
    s = m.imu_status
    yield "sbg_imu_data", {
        "t": stamp(m.header),
        "t_rx": t_rx,
        "ax": m.accel.x,
        "ay": m.accel.y,
        "az": m.accel.z,
        "gx": m.gyro.x,
        "gy": m.gyro.y,
        "gz": m.gyro.z,
        "temp": m.temp,
        "accels_in_range": s.imu_accels_in_range,
        "gyros_in_range": s.imu_gyros_in_range,
    }


def sbg_status(m, t_rx):
    a = m.status_aiding
    yield "sbg_status", {
        "t": stamp(m.header),
        "t_rx": t_rx,
        "gps1_pos_recv": a.gps1_pos_recv,
        "gps1_vel_recv": a.gps1_vel_recv,
        "gps1_hdt_recv": a.gps1_hdt_recv,
        "mag_recv": a.mag_recv,
        "odo_recv": a.odo_recv,
    }


def odometry(stream):
    def convert(m, t_rx):
        p, v = m.pose.pose.position, m.twist.twist.linear
        yield stream, {
            "t": stamp(m.header),
            "t_rx": t_rx,
            "x": p.x,
            "y": p.y,
            "yaw": quat_yaw(m.pose.pose.orientation),
            "vx": v.x,
            "vy": v.y,
            "wz": m.twist.twist.angular.z,
            "var_x": m.pose.covariance[0],
            "var_y": m.pose.covariance[7],
            "var_yaw": m.pose.covariance[35],
            "var_vx": m.twist.covariance[0],
            "var_wz": m.twist.covariance[35],
        }

    return convert


def pose_cov(stream):
    def convert(m, t_rx):
        p = m.pose.pose.position
        yield stream, {
            "t": stamp(m.header),
            "t_rx": t_rx,
            "x": p.x,
            "y": p.y,
            "yaw": quat_yaw(m.pose.pose.orientation),
            "var_x": m.pose.covariance[0],
            "var_y": m.pose.covariance[7],
            "var_yaw": m.pose.covariance[35],
        }

    return convert


# transforms to keep
TF_STREAMS = {
    ("track", "odom"): "tf_track_odom",
    ("odom", "base_footprint"): "tf_odom_base",
}


def tf_streams(prefix=""):
    def convert(m, t_rx):
        for tr in m.transforms:
            name = TF_STREAMS.get((tr.header.frame_id, tr.child_frame_id))
            if name:
                p = tr.transform.translation
                yield prefix + name, {
                    "t": stamp(tr.header),
                    "t_rx": t_rx,
                    "x": p.x,
                    "y": p.y,
                    "yaw": quat_yaw(tr.transform.rotation),
                }

    return convert


tf = tf_streams()


def pose_stamped(stream):
    def convert(m, t_rx):
        p = m.pose.position
        yield stream, {"t": stamp(m.header), "t_rx": t_rx, "x": p.x, "y": p.y, "yaw": quat_yaw(m.pose.orientation)}

    return convert


def cone_detection(stream):
    def convert(m, t_rx):
        t = stamp(m.header)
        yield stream + "_frames", {"t": t, "t_rx": t_rx, "n": len(m.cones)}
        for c in m.cones:
            yield stream, {"t": t, "t_rx": t_rx, "x": c.location.x, "y": c.location.y, "color": c.color}

    return convert


def twist(stream):
    def convert(m, t_rx):
        yield stream, {"t_rx": t_rx, "vx": m.linear.x, "wz": m.angular.z}

    return convert


def twist_stamped(stream):
    def convert(m, t_rx):
        tw = m.twist.twist if hasattr(m.twist, "twist") else m.twist
        yield stream, {"t": stamp(m.header), "t_rx": t_rx, "vx": tw.linear.x, "vy": tw.linear.y}

    return convert


def ackermann(stream):
    def convert(m, t_rx):
        # stamp isn't set on the car so use receive time
        yield stream, {"t_rx": t_rx, "steering": m.drive.steering_angle, "speed": m.drive.speed}

    return convert


def path(stream):
    def convert(m, t_rx):
        yield stream + "_frames", {"t_rx": t_rx, "n": len(m.poses)}
        for p in m.poses:
            yield stream, {"t_rx": t_rx, "x": p.pose.position.x, "y": p.pose.position.y}

    return convert


# converter per topic
CONVERTERS = {
    "/sbg/ekf_nav": sbg_ekf_nav,
    "/sbg/ekf_euler": sbg_ekf_euler,
    "/sbg/gps_pos": sbg_gps_pos,
    "/sbg/gps_vel": sbg_gps_vel,
    "/sbg/gps_hdt": sbg_gps_hdt,
    "/sbg/imu_data": sbg_imu_data,
    "/sbg/status": sbg_status,
    "/imu/odometry": odometry("ins_odom"),
    "/odometry/filtered": odometry("ekf_odom"),
    "/slam/pose": pose_cov("slam_pose"),
    "/tf": tf,
    "/lidar/cone_detection": cone_detection("lidar_cones"),
    "/control/nav_cmd_vel": twist("cmd_vel"),
    "/vehicle/wheel_twist": twist_stamped("wheel_twist"),
    "/control/driving_command": ackermann("drive_cmd"),
    "/planning/midline_path": path("midline"),
    "/planning/blue_bounds": path("blue_bounds"),
    "/planning/yellow_bounds": path("yellow_bounds"),
    "/recorded/planning/blue_bounds": path("rec_blue_bounds"),
    "/recorded/planning/yellow_bounds": path("rec_yellow_bounds"),
    "/sim/truth": odometry("sim_truth"),
    "/recorded/tf": tf_streams("rec_"),
    "/slam/cone_detection": cone_detection("slam_map"),
    "/recorded/slam/cone_detection": cone_detection("rec_slam_map"),
    "/landmark_slam/cone_detection": cone_detection("landmark_map"),
    "/landmark_slam/pose": pose_stamped("landmark_pose"),
}

# full maps every message, only read when asked for
HEAVY = {"/slam/cone_detection", "/recorded/slam/cone_detection", "/landmark_slam/cone_detection"}

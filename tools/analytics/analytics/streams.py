"""message timing"""

import numpy as np

# streams with one row per point, not per message
PER_POINT = {
    "lidar_cones",
    "midline",
    "slam_map",
    "rec_slam_map",
    "landmark_map",
    "blue_bounds",
    "yellow_bounds",
    "rec_blue_bounds",
    "rec_yellow_bounds",
}


def stream_timing(stream, gap_threshold=0.25):
    t_rx = stream["t_rx"]
    dt = np.diff(t_rx)
    out = {
        "count": int(len(t_rx)),
        "rate_hz": float((len(t_rx) - 1) / (t_rx[-1] - t_rx[0])) if t_rx[-1] > t_rx[0] else 0.0,
        "dt_median_ms": float(np.median(dt) * 1e3),
        "dt_p99_ms": float(np.percentile(dt, 99) * 1e3),
        "dt_max_ms": float(dt.max() * 1e3),
        "gaps": int((dt > gap_threshold).sum()),
    }
    if "t" in stream:
        lat = t_rx - stream["t"]
        out["latency_median_ms"] = float(np.median(lat) * 1e3)
        out["latency_p95_ms"] = float(np.percentile(lat, 95) * 1e3)
    return out


def timing_report(data, gap_threshold=0.25):
    return {
        name: stream_timing(s, gap_threshold)
        for name, s in sorted(data.streams.items())
        if len(s["t_rx"]) > 2 and name not in PER_POINT
    }


def common_stalls(data, min_gap=0.5, min_streams=3, tolerance=0.3, min_rate_hz=5.0):
    """times when many streams stopped together"""
    gaps = []
    for name, s in data.streams.items():
        if name in PER_POINT or len(s["t_rx"]) < 3:
            continue
        t = np.sort(s["t_rx"])
        dt = np.diff(t)
        median = np.median(dt)
        if median <= 0 or 1.0 / median < min_rate_hz:
            continue
        for i in np.flatnonzero(dt > max(min_gap, 5 * np.median(dt))):
            gaps.append((t[i], t[i + 1], name))
    gaps.sort()
    stalls = []
    for start, end, name in gaps:
        if stalls and start - stalls[-1]["start"] < tolerance:
            stalls[-1]["streams"].add(name)
            stalls[-1]["end"] = max(stalls[-1]["end"], end)
        else:
            stalls.append({"start": start, "end": end, "streams": {name}})
    return [
        {"start": s["start"], "duration": s["end"] - s["start"], "streams": sorted(s["streams"])}
        for s in stalls
        if len(s["streams"]) >= min_streams
    ]

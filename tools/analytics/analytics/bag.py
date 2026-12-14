"""read bags into numpy arrays"""

from dataclasses import dataclass, field
import math
import os

import numpy as np
import rosbag2_py

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from .msgs import CONVERTERS, HEAVY, quat_yaw

Stream = dict  # field name to array


@dataclass
class BagData:
    path: str
    streams: dict = field(default_factory=dict)  # stream name to arrays
    static_tf: dict = field(default_factory=dict)  # static transforms
    frame_ids: dict = field(default_factory=dict)  # frame id per stream
    duration: float = 0.0
    start: float = 0.0

    def has(self, *names):
        return all(n in self.streams and len(self.streams[n]["t_rx"]) > 1 for n in names)

    def static_transform(self, parent, child):
        """static transform between two frames"""
        frontier = [(parent, (0.0, 0.0, 0.0, 0.0))]
        seen = {parent}
        while frontier:
            frame, (x, y, z, th) = frontier.pop(0)
            if frame == child:
                return x, y, z, th
            for (p, c), (tx, ty, tz, tyaw) in self.static_tf.items():
                if p == frame and c not in seen:
                    seen.add(c)
                    nx = x + math.cos(th) * tx - math.sin(th) * ty
                    ny = y + math.sin(th) * tx + math.cos(th) * ty
                    frontier.append((c, (nx, ny, z + tz, th + tyaw)))
        return None


def _storage_id(path):
    return "mcap" if path.endswith(".mcap") else ""


def read_bag(path, topics=None):
    """read topics from a bag"""
    path = os.path.expanduser(path)
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=path, storage_id=_storage_id(path)),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = [t for t in (topics or [c for c in CONVERTERS if c not in HEAVY]) if t in types and t in CONVERTERS]
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted + ["/tf_static"]))
    classes = {t: get_message(types[t]) for t in wanted + ["/tf_static"] if t in types}

    rows = {}
    data = BagData(path=path)
    t_first = t_last = None
    while reader.has_next():
        topic, raw, t_ns = reader.read_next()
        t_rx = t_ns * 1e-9
        t_first = t_rx if t_first is None else t_first
        t_last = t_rx
        msg = deserialize_message(raw, classes[topic])
        if topic == "/tf_static":
            for tr in msg.transforms:
                p = tr.transform.translation
                data.static_tf[(tr.header.frame_id, tr.child_frame_id)] = (
                    p.x,
                    p.y,
                    p.z,
                    quat_yaw(tr.transform.rotation),
                )
            continue
        for stream, row in CONVERTERS[topic](msg, t_rx):
            rows.setdefault(stream, []).append(row)
            if stream not in data.frame_ids and hasattr(msg, "header"):
                data.frame_ids[stream] = msg.header.frame_id

    data.streams = {name: {k: np.array([r[k] for r in rs], dtype=float) for k in rs[0]} for name, rs in rows.items()}
    data.duration = (t_last - t_first) if t_first is not None else 0.0
    data.start = t_first or 0.0
    return data

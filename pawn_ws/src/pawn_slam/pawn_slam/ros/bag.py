"""Write / read ROS 2 bags (MCAP storage) from plain Python, no running ROS graph needed.

An MCAP bag is the offline exchange format: ``ros2 bag play`` replays it for RViz2 (same topics as the live
system), and the Rerun viewer opens the .mcap file directly.
"""
from __future__ import annotations

from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message


def _type_name(msg) -> str:
    mod = type(msg).__module__.split(".")[0]           # e.g. sensor_msgs
    return f"{mod}/msg/{type(msg).__name__}"


class BagWriter:
    def __init__(self, path: str | Path, compress: bool = True) -> None:
        """``path`` is the bag folder (must not exist); the .mcap file is written inside it."""
        self.path = Path(path)
        self._w = rosbag2_py.SequentialWriter()
        self._w.open(rosbag2_py.StorageOptions(uri=str(self.path), storage_id="mcap",
                                               storage_preset_profile="zstd_fast" if compress else ""),
                     rosbag2_py.ConverterOptions("cdr", "cdr"))
        self._topics: dict[str, str] = {}
        self.count = 0

    def write(self, topic: str, msg, t: float) -> None:
        tn = _type_name(msg)
        known = self._topics.get(topic)
        if known is None:
            self._w.create_topic(rosbag2_py.TopicMetadata(len(self._topics), topic, tn, "cdr"))
            self._topics[topic] = tn
        elif known != tn:
            raise TypeError(f"{topic} was {known}, now {tn}")
        self._w.write(topic, serialize_message(msg), int(round(t * 1e9)))
        self.count += 1

    def close(self) -> None:
        if self._w is not None:
            self._w.close()
            self._w = None

    def __enter__(self) -> BagWriter:
        return self

    def __exit__(self, *exc) -> None:
        self.close()


def read_bag(path: str | Path, topics: list[str] | None = None):
    """Yields (topic, message, t seconds) in time order."""
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {m.name: m.type for m in r.get_all_topics_and_types()}
    if topics:
        r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    while r.has_next():
        topic, data, t_ns = r.read_next()
        yield topic, deserialize_message(data, get_message(types[topic])), t_ns * 1e-9

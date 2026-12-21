"""Names shared by the nodes of one drone.

A drone has two names. Its ROS namespace ``ns`` is ``drone_<n>`` (n = 1, 2 ...), as everywhere in PAWN (topics
``/drone_1/...``, frames ``drone_1/base_link``). Its GCS id (e.g. tello1, sim1) is the name the PAWN GCS gives it; the
calibration files in config/ are named after it, because they belong to that physical drone.

    /ns/camera/image_raw/compressed   CompressedImage  JPEG, stamped with the GCS's frame time
    /ns/telemetry                     String           JSON, one Tello state packet as the GCS got it:
                                                       {"drone" (GCS id), "t" (unix s), "state": {...}, "raw", ...}
The SLAM output topics are those of offline/export_bag.py, so one RViz config shows live runs and bags.
"""
from __future__ import annotations

import json

from std_msgs.msg import String


def namespace(drone_id: int) -> str:
    """ROS namespace of drone number ``drone_id`` (1-based): drone_1, drone_2 ..."""
    if int(drone_id) < 1:
        raise ValueError(f"drone_id must be 1 or more, not {drone_id}")
    return f"drone_{int(drone_id)}"


def image_topic(ns: str) -> str:
    return f"/{ns}/camera/image_raw/compressed"


def telemetry_topic(ns: str) -> str:
    return f"/{ns}/telemetry"


def telemetry_msg(data: dict) -> String:
    return String(data=json.dumps(data, separators=(",", ":")))

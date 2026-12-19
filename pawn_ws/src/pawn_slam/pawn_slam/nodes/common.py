"""Names shared by the nodes of one drone (``ns`` = its GCS id, e.g. tello1).

    /ns/camera/image_raw/compressed   CompressedImage  JPEG, stamped with the GCS's frame time
    /ns/telemetry                     String           JSON, one Tello state packet as the GCS got it:
                                                       {"drone", "t" (unix s), "state": {...}, "raw", ...}
The SLAM output topics are those of offline/export_bag.py, so one RViz config shows live runs and bags.
"""
from __future__ import annotations

import json

from std_msgs.msg import String


def image_topic(ns: str) -> str:
    return f"/{ns}/camera/image_raw/compressed"


def telemetry_topic(ns: str) -> str:
    return f"/{ns}/telemetry"


def telemetry_msg(data: dict) -> String:
    return String(data=json.dumps(data, separators=(",", ":")))

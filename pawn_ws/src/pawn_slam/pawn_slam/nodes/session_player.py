"""ROS node: plays a GCS recording on the bridge's topics at the recorded rate, to run the live system without a drone.

    ros2 run pawn_slam session_player <session> --flight 1 --drone-id 1

Publishes under /drone_<drone-id>; the telemetry names the GCS drone that recorded it, whose calibration slam_node
uses. Stamps are the recorded times. Waits for a subscriber to the images (and a moment more) before it starts; exits at
the end.
"""
from __future__ import annotations

import argparse
import math
import signal
import time

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from ..offline.session import Session
from ..ros import msgs
from .common import image_topic, namespace, telemetry_msg, telemetry_topic


def events(s: Session, t0: float, t1: float):
    """(t, telemetry dict or None, image or None) in time order."""
    tel = s.telemetry
    rows = [i for i in range(len(tel)) if t0 <= tel.t[i] <= t1]
    k = 0

    def telemetry(i):
        state = {f: float(tel[f][i]) for f in tel.fields if not math.isnan(tel[f][i])}
        return float(tel.t[i]), {"drone": s.meta.get("drone", "tello1"), "t": float(tel.t[i]), "state": state}, None

    for fr in s.frames(t0, t1):
        while k < len(rows) and tel.t[rows[k]] <= fr.t:
            yield telemetry(rows[k])
            k += 1
        yield fr.t, None, fr.image
    for i in rows[k:]:
        yield telemetry(i)


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description="Play a GCS recording as live topics")
    ap.add_argument("session")
    ap.add_argument("--flight", type=int, help="only flight N (1-based)")
    ap.add_argument("--rate", type=float, default=1.0, help="playback speed (default 1: as recorded)")
    ap.add_argument("--drone-id", type=int, default=1, help="play it as drone number N: /drone_N (default 1)")
    ap.add_argument("--no-wait", action="store_true", help="do not wait for a subscriber")
    a = ap.parse_args(remove_ros_args(argv)[1:] if argv is not None else remove_ros_args()[1:])
    s = Session(a.session)
    if not s.has_video:
        ap.error(f"{s.name} has no video")
    t0, t1 = -math.inf, math.inf
    if a.flight:
        f = s.flights()[a.flight - 1]
        t0, t1 = f.t_start, f.t_end
    ns = namespace(a.drone_id)

    rclpy.init()
    node = rclpy.create_node("session_player")
    images = node.create_publisher(CompressedImage, image_topic(ns), 5)
    telemetry = node.create_publisher(String, telemetry_topic(ns), 50)
    log = node.get_logger()
    try:
        if not a.no_wait:
            log.info(f"waiting for a subscriber on {image_topic(ns)}")
            while images.get_subscription_count() == 0:
                rclpy.spin_once(node, timeout_sec=0.1)
            time.sleep(0.5)
        log.info(f"playing {s.name}" + (f" flight {a.flight}" if a.flight else ""))
        start = first = None
        for t, tel, img in events(s, t0, t1):
            if start is None:
                start, first = time.monotonic(), t
            wait = (t - first) / a.rate - (time.monotonic() - start)
            if wait > 0:
                time.sleep(wait)
            if tel is not None:
                telemetry.publish(telemetry_msg(tel))
            else:
                jpeg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes()
                images.publish(msgs.compressed_image(t, f"{ns}/camera_optical_frame", jpeg))
            if not rclpy.ok():
                break
        images.wait_for_all_acked()
        log.info("end of the recording")
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)     # launch repeats the Ctrl+C: finish cleaning up
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

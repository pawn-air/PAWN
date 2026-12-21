"""
PAWN VISION ROS 2 NODE (vision_node.py)
=======================================
Official ROS 2 Humble/Iron/Jazzy Node for the PAWN Vision Subsystem.
Strictly adheres to `ARCHITECTURE_AND_RULES.md`:
  - Uses relative topics (`camera/image_raw`, `vision/detections_2d`, `vision/hud_annotated`)
    so multi-drone launch (`/drone_1`, `/drone_2`) works without topic collisions.
  - Copies exact `header.stamp` from input image to all output messages for SLAM raycasting.
  - Uses a single-slot Latest-Frame Worker Thread (`LatestFrameWorker`) so inference never
    blocks the ROS 2 subscription callback or accumulates stale frame queues.
  - Exposes configurable `infer_width` and per-module enable/disable ROS 2 parameters
    (updatable live via `ros2 param set`).
"""

import os
import sys
import threading
import time
from pathlib import Path
from typing import Any, List, Optional

# Ensure package directory is on python path
pkg_dir = Path(__file__).resolve().parent
if str(pkg_dir) not in sys.path:
    sys.path.insert(0, str(pkg_dir))

from sar_video_pipeline import SARVideoPipeline

try:
    from pawn_vision.ros_helpers import (
        DETECTION_CATEGORIES,
        LatestFrameWorker,
        encode_crop_thumbnail_jpeg,
        map_detection_to_contract,
        resolve_enabled_modules,
        serialize_active_inspection_goals,
        serialize_risk_report,
    )
except ImportError:
    from ros_helpers import (
        DETECTION_CATEGORIES,
        LatestFrameWorker,
        encode_crop_thumbnail_jpeg,
        map_detection_to_contract,
        resolve_enabled_modules,
        serialize_active_inspection_goals,
        serialize_risk_report,
    )

try:
    import rclpy
    from cv_bridge import CvBridge
    from rcl_interfaces.msg import SetParametersResult
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage, Image
    from std_msgs.msg import String

    ROS2_AVAILABLE = True
except ImportError:
    ROS2_AVAILABLE = False

try:
    from pawn_interfaces.msg import Detection2D

    INTERFACES_AVAILABLE = True
except ImportError:
    INTERFACES_AVAILABLE = False


def _env_bool(name: str, default: bool) -> bool:
    raw = os.environ.get(name)
    if raw is None:
        return default
    return raw.strip().lower() not in ("0", "false", "no", "off")


def _env_int(name: str, default: int) -> int:
    raw = os.environ.get(name)
    if raw is None:
        return default
    try:
        return int(raw.strip())
    except ValueError:
        return default


def _env_float(name: str, default: float) -> float:
    raw = os.environ.get(name)
    if raw is None:
        return default
    try:
        return float(raw.strip())
    except ValueError:
        return default


class PawnVisionNode(Node if ROS2_AVAILABLE else object):
    def __init__(self) -> None:
        if not ROS2_AVAILABLE:
            raise RuntimeError(
                "ROS 2 (rclpy / sensor_msgs) is not installed in the current environment."
            )

        super().__init__("pawn_vision_node")

        # Declare parameters (with PAWN_VISION_* environment variable fallbacks for Docker)
        self.declare_parameter("drone_id", _env_int("PAWN_VISION_DRONE_ID", 1))
        self.declare_parameter("mode", os.environ.get("PAWN_VISION_MODE", "multiplexed"))
        self.declare_parameter("conf_threshold", _env_float("PAWN_VISION_CONF_THRESHOLD", 0.25))
        self.declare_parameter("infer_width", _env_int("PAWN_VISION_INFER_WIDTH", 640))
        self.declare_parameter("enabled_modules", os.environ.get("PAWN_VISION_MODULES", "auto"))
        self.declare_parameter(
            "enable_human_animal", _env_bool("PAWN_VISION_ENABLE_HUMAN_ANIMAL", True)
        )
        self.declare_parameter(
            "enable_fire_smoke", _env_bool("PAWN_VISION_ENABLE_FIRE_SMOKE", True)
        )
        self.declare_parameter(
            "enable_hazard_signs", _env_bool("PAWN_VISION_ENABLE_HAZARD_SIGNS", True)
        )
        self.declare_parameter(
            "enable_structural", _env_bool("PAWN_VISION_ENABLE_STRUCTURAL", True)
        )
        self.declare_parameter(
            "stats_log_period_sec", _env_float("PAWN_VISION_STATS_LOG_SEC", 5.0)
        )

        self.drone_id = int(self.get_parameter("drone_id").value)
        self.mode = str(self.get_parameter("mode").value)
        self.infer_width = int(self.get_parameter("infer_width").value)
        self.enabled_modules_str = str(self.get_parameter("enabled_modules").value)
        self.enable_human_animal = bool(self.get_parameter("enable_human_animal").value)
        self.enable_fire_smoke = bool(self.get_parameter("enable_fire_smoke").value)
        self.enable_hazard_signs = bool(self.get_parameter("enable_hazard_signs").value)
        self.enable_structural = bool(self.get_parameter("enable_structural").value)
        self.stats_log_period_sec = float(self.get_parameter("stats_log_period_sec").value)

        initial_modules = resolve_enabled_modules(
            self.enabled_modules_str,
            enable_human_animal=self.enable_human_animal,
            enable_fire_smoke=self.enable_fire_smoke,
            enable_hazard_signs=self.enable_hazard_signs,
            enable_structural=self.enable_structural,
        )

        self.get_logger().info(
            f"[PAWN VISION] Initializing Vision Node for Drone ID: {self.drone_id} | "
            f"Mode: {self.mode} | infer_width: {self.infer_width or 'native'} | "
            f"Modules: {', '.join(initial_modules) or 'none'}"
        )

        self._pipeline_lock = threading.Lock()
        self.pipeline = SARVideoPipeline(
            mode=self.mode,
            infer_width=self.infer_width,
            enabled_modules=initial_modules,
            fast_stream=True,
        )
        self.bridge = CvBridge()
        self.frame_count = 0
        self._last_stats_log_mono = time.perf_counter()

        # Sensor data QoS (Best effort, depth=1 for real-time video streaming)
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Publishers (created before worker starts processing incoming messages)
        self.pub_hud = self.create_publisher(
            Image,
            "vision/hud_annotated",
            10,
        )

        if INTERFACES_AVAILABLE:
            self.pub_detections = self.create_publisher(
                Detection2D,
                "vision/detections_2d",
                10,
            )
        else:
            self.get_logger().warn(
                "[PAWN VISION] 'pawn_interfaces' not found; 'vision/detections_2d' publisher disabled until interfaces are built."
            )
            self.pub_detections = None

        self.pub_active_goal = self.create_publisher(
            String,
            "vision/active_inspection_goal",
            10,
        )
        self.pub_risk_report = self.create_publisher(
            String,
            "vision/risk_report",
            10,
        )

        # Start single-slot Latest-Frame Worker Thread (drops intermediate stale frames)
        self.worker: LatestFrameWorker[Image] = LatestFrameWorker(
            process_fn=self._process_latest_frame,
            error_fn=self._on_worker_error,
            name=f"pawn_vision_worker_drone_{self.drone_id}",
        )

        # Dynamic parameter updates (`ros2 param set`)
        self.add_on_set_parameters_callback(self._on_parameters_set)

        # Subscriber: Relative topic 'camera/image_raw' (Namespaced automatically by ROS 2 launch)
        self.sub_image = self.create_subscription(
            Image,
            "camera/image_raw",
            self.image_callback,
            sensor_qos,
        )

        self.get_logger().info(
            f"[PAWN VISION] Node online (device={self.pipeline.device.upper()}, latest-frame worker active). "
            "Subscribed to 'camera/image_raw'."
        )

    def _on_worker_error(self, exc: Exception) -> None:
        self.get_logger().error(f"[PAWN VISION] Worker frame processing error: {exc}")

    def _on_parameters_set(self, params: List[Parameter]) -> Any:
        new_mode = self.mode
        new_infer_width = self.infer_width
        new_modules_str = self.enabled_modules_str
        new_h = self.enable_human_animal
        new_f = self.enable_fire_smoke
        new_s = self.enable_hazard_signs
        new_c = self.enable_structural
        new_log_sec = self.stats_log_period_sec

        for p in params:
            if p.name == "mode":
                val = str(p.value)
                if val not in ("multiplexed", "synchronous"):
                    return SetParametersResult(
                        successful=False, reason="mode must be 'multiplexed' or 'synchronous'"
                    )
                new_mode = val
            elif p.name == "infer_width":
                val_i = int(p.value)
                if val_i < 0:
                    return SetParametersResult(
                        successful=False, reason="infer_width must be >= 0 (0 = native)"
                    )
                new_infer_width = val_i
            elif p.name == "enabled_modules":
                new_modules_str = str(p.value)
            elif p.name == "enable_human_animal":
                new_h = bool(p.value)
            elif p.name == "enable_fire_smoke":
                new_f = bool(p.value)
            elif p.name == "enable_hazard_signs":
                new_s = bool(p.value)
            elif p.name == "enable_structural":
                new_c = bool(p.value)
            elif p.name == "stats_log_period_sec":
                new_log_sec = max(0.0, float(p.value))

        try:
            resolved_modules = resolve_enabled_modules(
                new_modules_str,
                enable_human_animal=new_h,
                enable_fire_smoke=new_f,
                enable_hazard_signs=new_s,
                enable_structural=new_c,
            )
        except ValueError as exc:
            return SetParametersResult(successful=False, reason=str(exc))

        with self._pipeline_lock:
            self.pipeline.set_mode(new_mode)
            self.pipeline.set_infer_width(new_infer_width)
            self.pipeline.set_enabled_modules(resolved_modules)

        self.mode = new_mode
        self.infer_width = new_infer_width
        self.enabled_modules_str = new_modules_str
        self.enable_human_animal = new_h
        self.enable_fire_smoke = new_f
        self.enable_hazard_signs = new_s
        self.enable_structural = new_c
        self.stats_log_period_sec = new_log_sec

        self.get_logger().info(
            f"[PAWN VISION] Updated config -> mode={self.mode}, "
            f"infer_width={self.infer_width or 'native'}, "
            f"modules={','.join(resolved_modules) or 'none'}"
        )
        return SetParametersResult(successful=True)

    def image_callback(self, msg: Image) -> None:
        """Non-blocking O(1) callback: overwrites the single latest-frame slot."""
        self.worker.submit(msg, time.perf_counter())

    def _compute_stamp_age_ms(self, msg: Image) -> Optional[float]:
        sec = int(msg.header.stamp.sec)
        nanosec = int(msg.header.stamp.nanosec)
        if sec <= 0 and nanosec <= 0:
            return None
        stamp_ns = sec * 1_000_000_000 + nanosec
        now_ns = self.get_clock().now().nanoseconds
        age_ms = (now_ns - stamp_ns) / 1_000_000.0
        if 0.0 <= age_ms <= 60_000.0:
            return round(age_ms, 2)
        return None

    def _process_latest_frame(self, msg: Image, seq: int, submit_mono: float) -> None:
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.get_logger().error(f"Failed to convert ROS Image to OpenCV: {e}")
            return

        h_img, w_img = cv_image.shape[:2]

        with self._pipeline_lock:
            annotated_bgr, report = self.pipeline.process_frame(cv_image, self.frame_count)
            self.frame_count += 1
            detections_snapshot = {
                cat: list(self.pipeline.cache.get(cat, [])) for cat in DETECTION_CATEGORIES
            }

        # Publish HUD Annotated Image (Preserving exact input timestamp!)
        try:
            hud_msg = self.bridge.cv2_to_imgmsg(annotated_bgr, encoding="bgr8")
            hud_msg.header = msg.header  # STRICT CONTRACT: Preserve camera timestamp
            self.pub_hud.publish(hud_msg)
        except Exception as e:
            self.get_logger().error(f"Failed to publish HUD image: {e}")

        now_mono = time.perf_counter()
        node_e2e_ms = round((now_mono - submit_mono) * 1000.0, 2)
        stamp_age_ms = self._compute_stamp_age_ms(msg)
        worker_stats = self.worker.get_stats()

        report["telemetry"] = {
            "source_seq": seq,
            "device": report.get("device", self.pipeline.device),
            "infer_width": report.get("infer_width", self.infer_width),
            "infer_resolution": report.get("infer_resolution", f"{w_img}x{h_img}"),
            "enabled_modules": report.get("enabled_modules", list(self.pipeline.enabled_modules)),
            "inference_ms": report.get("inference_ms", 0.0),
            "avg_inference_ms": report.get("avg_inference_ms", 0.0),
            "node_e2e_latency_ms": node_e2e_ms,
            "avg_e2e_latency_ms": worker_stats["avg_e2e_latency_ms"],
            "camera_to_hud_ms": stamp_age_ms,
            "infer_fps": report.get("fps", 0.0),
            "output_fps": worker_stats["output_fps"],
            "received_frames": worker_stats["received_frames"],
            "processed_frames": worker_stats["processed_frames"] + 1,
            "dropped_frames": worker_stats["dropped_frames"],
        }

        # Publish Risk Report on every processed frame
        risk_msg = String()
        risk_msg.data = serialize_risk_report(report)
        self.pub_risk_report.publish(risk_msg)

        # Publish Active Inspection Goals when present
        goals_json = serialize_active_inspection_goals(report)
        if goals_json is not None:
            goal_msg = String()
            goal_msg.data = goals_json
            self.pub_active_goal.publish(goal_msg)

        # Publish Detection2D messages if targets found and interfaces available
        if self.pub_detections is not None and INTERFACES_AVAILABLE:
            for category_key in DETECTION_CATEGORIES:
                for det in detections_snapshot.get(category_key, []):
                    mapped = map_detection_to_contract(category_key, det, w_img, h_img)

                    det_msg = Detection2D()
                    det_msg.header = msg.header  # STRICT CONTRACT: Match source frame stamp
                    det_msg.drone_id = self.drone_id
                    det_msg.hazard_type = mapped["hazard_type"]
                    det_msg.confidence = mapped["confidence"]
                    det_msg.severity_score = mapped["severity_score"]
                    det_msg.bbox_xywh = mapped["bbox_xywh"]
                    det_msg.raycast_uv = mapped["raycast_uv"]

                    thumb_bytes = encode_crop_thumbnail_jpeg(
                        cv_image, det.get("bbox_xyxy", [0.0, 0.0, 0.0, 0.0])
                    )
                    if thumb_bytes:
                        thumb_msg = CompressedImage()
                        thumb_msg.header = msg.header
                        thumb_msg.format = "jpeg"
                        thumb_msg.data = thumb_bytes
                        det_msg.crop_thumbnail = thumb_msg

                    self.pub_detections.publish(det_msg)

        if (
            self.stats_log_period_sec > 0.0
            and (now_mono - self._last_stats_log_mono) >= self.stats_log_period_sec
        ):
            self._last_stats_log_mono = now_mono
            tel = report["telemetry"]
            cam_str = (
                f" | cam_to_hud={tel['camera_to_hud_ms']:.1f}ms"
                if tel["camera_to_hud_ms"] is not None
                else ""
            )
            self.get_logger().info(
                f"[PAWN VISION PERF] infer_fps={tel['infer_fps']:.1f} | "
                f"out_fps={tel['output_fps']:.1f} | "
                f"infer={tel['avg_inference_ms']:.1f}ms | "
                f"e2e={node_e2e_ms:.1f}ms{cam_str} | "
                f"processed={tel['processed_frames']} | dropped={tel['dropped_frames']} | "
                f"res={tel['infer_resolution']} | "
                f"modules={','.join(tel['enabled_modules']) or 'none'} | "
                f"device={str(tel['device']).upper()}"
            )

    def destroy_node(self) -> bool:
        if hasattr(self, "worker") and self.worker is not None:
            self.worker.stop(timeout=3.0)
        return super().destroy_node()


def main(args: Any = None) -> None:
    if not ROS2_AVAILABLE:
        print("[ERROR] rclpy is required to run the vision_node ROS 2 executable.")
        print("        To run standalone video streaming or benchmarking without ROS 2, use:")
        print("        python3 -m pawn_vision.sar_video_pipeline --benchmark --max_frames 80")
        sys.exit(1)

    rclpy.init(args=args)
    node = PawnVisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("[PAWN VISION] Shutting down node.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

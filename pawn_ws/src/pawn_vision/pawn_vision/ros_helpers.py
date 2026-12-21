"""Pure-Python + OpenCV/NumPy helpers for ROS 2 vision message serialization and latest-frame execution."""

import json
import math
import threading
import time
from typing import Any, Callable, Dict, Generic, List, Optional, Sequence, Tuple, TypeVar

import cv2
import numpy as np

DETECTION_CATEGORIES = ("human_animal", "fire_smoke", "hazard_signs", "structural")

_MODULE_ALIASES: Dict[str, str] = {
    "1": "human_animal",
    "mod1": "human_animal",
    "human": "human_animal",
    "human_animal": "human_animal",
    "2": "fire_smoke",
    "mod2": "fire_smoke",
    "fire": "fire_smoke",
    "smoke": "fire_smoke",
    "fire_smoke": "fire_smoke",
    "3": "hazard_signs",
    "mod3": "hazard_signs",
    "hazard": "hazard_signs",
    "signs": "hazard_signs",
    "hazard_signs": "hazard_signs",
    "4": "structural",
    "mod4": "structural",
    "crack": "structural",
    "cracks": "structural",
    "structural": "structural",
}

T = TypeVar("T")


def resolve_enabled_modules(
    modules_spec: Optional[Sequence[str] | str] = None,
    *,
    enable_human_animal: bool = True,
    enable_fire_smoke: bool = True,
    enable_hazard_signs: bool = True,
    enable_structural: bool = True,
) -> Tuple[str, ...]:
    """
    Resolve active vision modules in canonical schedule order.

    If `modules_spec` is a non-empty string or sequence:
      - 'all' / '*' enables all 4 modules
      - 'none' / 'off' disables all modules
      - comma-separated tokens (e.g. 'human_animal,fire_smoke' or 'mod1,mod2')
        enable the specified subset.
    Otherwise falls back to the individual boolean flags.
    """
    if modules_spec is not None:
        if isinstance(modules_spec, str):
            raw = modules_spec.strip()
            if raw and raw.lower() != "auto":
                lower = raw.lower()
                if lower in ("all", "*"):
                    return DETECTION_CATEGORIES
                if lower in ("none", "off", "0", "false"):
                    return ()
                tokens = [tok.strip().lower() for tok in raw.split(",") if tok.strip()]
            else:
                tokens = []
        else:
            tokens = [str(tok).strip().lower() for tok in modules_spec if str(tok).strip()]
            if not tokens:
                return ()
            if len(tokens) == 1 and tokens[0] in ("all", "*"):
                return DETECTION_CATEGORIES
            if len(tokens) == 1 and tokens[0] in ("none", "off"):
                return ()

        if tokens or isinstance(modules_spec, (list, tuple, set)):
            selected = set()
            for tok in tokens:
                if tok not in _MODULE_ALIASES:
                    raise ValueError(
                        f"Unknown vision module '{tok}'. Valid modules: {', '.join(DETECTION_CATEGORIES)}"
                    )
                selected.add(_MODULE_ALIASES[tok])
            return tuple(cat for cat in DETECTION_CATEGORIES if cat in selected)

    flags = {
        "human_animal": bool(enable_human_animal),
        "fire_smoke": bool(enable_fire_smoke),
        "hazard_signs": bool(enable_hazard_signs),
        "structural": bool(enable_structural),
    }
    return tuple(cat for cat in DETECTION_CATEGORIES if flags[cat])


class LatestFrameWorker(Generic[T]):
    """
    Single-slot latest-frame background worker that drops stale intermediate frames
    while inference is in flight, preventing ROS callback queue buildup.
    """

    def __init__(
        self,
        process_fn: Callable[[T, int, float], None],
        error_fn: Optional[Callable[[Exception], None]] = None,
        name: str = "pawn_vision_latest_frame_worker",
        ema_alpha: float = 0.25,
    ) -> None:
        self._process_fn = process_fn
        self._error_fn = error_fn
        self._ema_alpha = max(0.01, min(1.0, float(ema_alpha)))

        self._cond = threading.Condition()
        self._has_pending = False
        self._pending_item: Optional[T] = None
        self._pending_seq: int = 0
        self._pending_submit_mono: float = 0.0
        self._stopped = False

        self._received_frames: int = 0
        self._processed_frames: int = 0
        self._dropped_frames: int = 0

        self._last_process_ms: float = 0.0
        self._ema_process_ms: float = 0.0
        self._last_e2e_ms: float = 0.0
        self._ema_e2e_ms: float = 0.0
        self._last_done_mono: Optional[float] = None
        self._ema_output_interval_s: float = 0.0

        self._thread = threading.Thread(target=self._run_loop, name=name, daemon=True)
        self._thread.start()

    def submit(self, item: T, submit_mono: Optional[float] = None) -> bool:
        """
        Store `item` as the latest frame in O(1) without blocking.
        Overwrites and counts any previously queued frame that has not started processing yet.
        """
        ts = time.perf_counter() if submit_mono is None else float(submit_mono)
        with self._cond:
            if self._stopped:
                return False
            self._received_frames += 1
            if self._has_pending:
                self._dropped_frames += 1
            self._pending_item = item
            self._pending_seq = self._received_frames
            self._pending_submit_mono = ts
            self._has_pending = True
            self._cond.notify()
            return True

    def _run_loop(self) -> None:
        while True:
            with self._cond:
                while not self._has_pending and not self._stopped:
                    self._cond.wait()
                if self._stopped:
                    return
                item = self._pending_item
                seq = self._pending_seq
                submit_mono = self._pending_submit_mono
                self._pending_item = None
                self._has_pending = False

            t_start = time.perf_counter()
            try:
                self._process_fn(item, seq, submit_mono)  # type: ignore[arg-type]
            except Exception as exc:
                if self._error_fn is not None:
                    self._error_fn(exc)
                continue
            t_done = time.perf_counter()

            proc_ms = (t_done - t_start) * 1000.0
            e2e_ms = max(proc_ms, (t_done - submit_mono) * 1000.0)
            a = self._ema_alpha

            with self._cond:
                self._processed_frames += 1
                self._last_process_ms = proc_ms
                self._last_e2e_ms = e2e_ms
                if self._processed_frames == 1:
                    self._ema_process_ms = proc_ms
                    self._ema_e2e_ms = e2e_ms
                else:
                    self._ema_process_ms = a * proc_ms + (1.0 - a) * self._ema_process_ms
                    self._ema_e2e_ms = a * e2e_ms + (1.0 - a) * self._ema_e2e_ms
                if self._last_done_mono is not None:
                    dt = max(1e-6, t_done - self._last_done_mono)
                    if self._ema_output_interval_s <= 0.0:
                        self._ema_output_interval_s = dt
                    else:
                        self._ema_output_interval_s = (
                            a * dt + (1.0 - a) * self._ema_output_interval_s
                        )
                self._last_done_mono = t_done

    def get_stats(self) -> Dict[str, Any]:
        """Return a thread-safe snapshot of FPS, latency, and frame-drop counters."""
        with self._cond:
            received = self._received_frames
            processed = self._processed_frames
            dropped = self._dropped_frames
            avg_proc = self._ema_process_ms
            avg_e2e = self._ema_e2e_ms
            last_proc = self._last_process_ms
            last_e2e = self._last_e2e_ms
            out_dt = self._ema_output_interval_s

        infer_fps = (1000.0 / avg_proc) if avg_proc > 1e-3 else 0.0
        output_fps = (1.0 / out_dt) if out_dt > 1e-6 else infer_fps
        return {
            "received_frames": received,
            "processed_frames": processed,
            "dropped_frames": dropped,
            "drop_ratio": round(dropped / max(1, received), 3),
            "last_inference_ms": round(last_proc, 2),
            "avg_inference_ms": round(avg_proc, 2),
            "last_e2e_latency_ms": round(last_e2e, 2),
            "avg_e2e_latency_ms": round(avg_e2e, 2),
            "infer_fps": round(infer_fps, 1),
            "output_fps": round(output_fps, 1),
        }

    def stop(self, timeout: float = 3.0) -> None:
        """Signal the worker thread to exit and wait up to `timeout` seconds."""
        with self._cond:
            if self._stopped:
                return
            self._stopped = True
            self._pending_item = None
            self._has_pending = False
            self._cond.notify_all()
        if self._thread.is_alive() and threading.current_thread() is not self._thread:
            self._thread.join(timeout=timeout)


def _clamp(value: float, low: float, high: float) -> float:
    """Clamp a numeric value to [low, high], mapping NaN to low."""
    if math.isnan(value):
        return low
    return max(low, min(high, value))


def _json_default(obj: Any) -> Any:
    """Convert NumPy scalars and arrays for compact JSON serialization."""
    if isinstance(obj, np.integer):
        return int(obj)
    if isinstance(obj, np.floating):
        return float(obj)
    if isinstance(obj, np.ndarray):
        return obj.tolist()
    raise TypeError(f"Object of type {type(obj).__name__} is not JSON serializable")


def _resolve_hazard_type(category_key: str, det: Dict[str, Any]) -> str:
    """Map an internal pipeline category and detection dict to the ROS contract label."""
    if category_key == "human_animal":
        return "FALL_RISK" if det.get("status") == "YERDE_YATIYOR_KRITIK" else "HUMAN"
    if category_key == "structural":
        return "CRACK"
    if category_key == "fire_smoke":
        class_name = str(det.get("class_name", "")).lower()
        description = str(det.get("description", "")).lower()
        if "fire" in class_name or "yangin" in description:
            return "FIRE"
        return "SMOKE"
    if category_key == "hazard_signs":
        return "HAZARD_SIGN"
    raise ValueError(f"Unsupported detection category: {category_key}")


def map_detection_to_contract(
    category_key: str, det: Dict[str, Any], img_w: int, img_h: int
) -> Dict[str, Any]:
    """Map a pipeline detection dictionary into normalized Detection2D contract fields."""
    hazard_type = _resolve_hazard_type(category_key, det)

    w = max(1.0, float(img_w))
    h = max(1.0, float(img_h))

    raw_bbox = det.get("bbox_xyxy")
    if raw_bbox is not None and len(raw_bbox) == 4:
        bx1, by1, bx2, by2 = (float(raw_bbox[i]) for i in range(4))
    else:
        bx1 = by1 = bx2 = by2 = 0.0

    bw = max(0.0, bx2 - bx1)
    bh = max(0.0, by2 - by1)
    cx = (bx1 + bx2) * 0.5
    cy = (by1 + by2) * 0.5

    norm_cx = _clamp(cx / w, 0.0, 1.0)
    norm_cy = _clamp(cy / h, 0.0, 1.0)
    norm_bw = _clamp(bw / w, 0.0, 1.0)
    norm_bh = _clamp(bh / h, 0.0, 1.0)

    pin = det.get("slam_pin_2d")
    pin_dict = pin if isinstance(pin, dict) else {}
    raw_u = pin_dict.get("norm_u")
    raw_v = pin_dict.get("norm_v")
    u = _clamp(float(raw_u) if raw_u is not None else norm_cx, 0.0, 1.0)
    v = _clamp(float(raw_v) if raw_v is not None else norm_cy, 0.0, 1.0)

    raw_conf = det.get("confidence")
    confidence = _clamp(float(raw_conf) if raw_conf is not None else 0.8, 0.0, 1.0)

    if det.get("severity_score_100") is not None:
        raw_severity = float(det["severity_score_100"]) / 10.0
    elif det.get("severity_score") is not None:
        raw_severity = float(det["severity_score"])
    else:
        raw_severity = 5.0
    severity_score = _clamp(raw_severity, 0.0, 10.0)

    return {
        "hazard_type": hazard_type,
        "confidence": confidence,
        "severity_score": severity_score,
        "bbox_xywh": [norm_cx, norm_cy, norm_bw, norm_bh],
        "raycast_uv": [u, v],
    }


def encode_crop_thumbnail_jpeg(
    bgr_image: np.ndarray,
    bbox_xyxy: Sequence[float],
    max_side: int = 160,
    quality: int = 75,
) -> bytes:
    """Crop bbox from a BGR image, downscale preserving aspect ratio, and encode as JPEG."""
    if not isinstance(bgr_image, np.ndarray) or bgr_image.ndim < 2 or bgr_image.size == 0:
        return b""
    if bbox_xyxy is None or len(bbox_xyxy) != 4:
        return b""

    img_h, img_w = bgr_image.shape[:2]
    if img_h <= 0 or img_w <= 0:
        return b""

    try:
        coords = [float(bbox_xyxy[i]) for i in range(4)]
    except (TypeError, ValueError):
        return b""

    if any(math.isnan(c) or math.isinf(c) for c in coords):
        return b""

    bx1, by1, bx2, by2 = coords
    x1 = max(0, min(img_w, int(round(bx1))))
    y1 = max(0, min(img_h, int(round(by1))))
    x2 = max(0, min(img_w, int(round(bx2))))
    y2 = max(0, min(img_h, int(round(by2))))

    if x2 <= x1 or y2 <= y1:
        return b""

    crop = bgr_image[y1:y2, x1:x2]
    if crop.size == 0:
        return b""

    crop_h, crop_w = crop.shape[:2]
    longest = max(crop_h, crop_w)
    if max_side > 0 and longest > max_side:
        scale = float(max_side) / float(longest)
        new_w = max(1, int(round(crop_w * scale)))
        new_h = max(1, int(round(crop_h * scale)))
        crop = cv2.resize(crop, (new_w, new_h), interpolation=cv2.INTER_AREA)

    clamped_quality = max(1, min(100, int(quality)))
    ok, encoded = cv2.imencode(
        ".jpg", crop, [int(cv2.IMWRITE_JPEG_QUALITY), clamped_quality]
    )
    if not ok or encoded is None:
        return b""
    return encoded.tobytes()


def serialize_active_inspection_goals(report: Dict[str, Any]) -> Optional[str]:
    """Serialize active inspection goals to compact JSON, or None when empty."""
    goals = report.get("active_inspection_goals")
    if not goals:
        return None
    payload = {
        "frame_idx": report.get("frame_idx", 0),
        "goals": goals,
    }
    return json.dumps(payload, separators=(",", ":"), default=_json_default)


def serialize_risk_report(report: Dict[str, Any]) -> str:
    """Serialize the per-frame risk and telemetry report to compact JSON."""
    payload = {
        "frame_idx": report.get("frame_idx", 0),
        "fps": report.get("fps", 0.0),
        "active_module": report.get("active_module", ""),
        "active_detections_count": report.get("active_detections_count", 0),
        "risk_assessment": report.get("risk_assessment", {}),
        "active_inspection_goals": report.get("active_inspection_goals", []),
    }
    if "telemetry" in report and report["telemetry"] is not None:
        payload["telemetry"] = report["telemetry"]
    return json.dumps(payload, separators=(",", ":"), default=_json_default)

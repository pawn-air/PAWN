"""Pure-Python + OpenCV/NumPy helpers for ROS 2 vision message serialization."""

import json
import math
from typing import Any, Dict, Optional, Sequence

import cv2
import numpy as np

DETECTION_CATEGORIES = ("human_animal", "fire_smoke", "hazard_signs", "structural")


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
    return json.dumps(payload, separators=(",", ":"), default=_json_default)

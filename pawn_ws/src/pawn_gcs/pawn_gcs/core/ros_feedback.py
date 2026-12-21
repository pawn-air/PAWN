"""Thread-safe store for ROS 2 feedback (Vision HUD JPEG, autonomy/map state) in pawn_gcs."""
from __future__ import annotations

import copy
import threading
import time
from typing import Any

VALID_AUTONOMY_ACTIONS: tuple[str, ...] = ("start_explore", "rth", "manual_override")


def validate_autonomy_action(action: str) -> str:
    """Validate that an autonomy action name is supported."""
    if action not in VALID_AUTONOMY_ACTIONS:
        raise ValueError(
            f"invalid autonomy action {action!r}; expected one of {VALID_AUTONOMY_ACTIONS}"
        )
    return action


class RosFeedbackStore:
    """In-memory per-drone store for annotated HUD frames and ROS 2 state snapshots."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._huds: dict[str, tuple[int, float, bytes]] = {}
        self._states: dict[str, dict[str, Any]] = {}

    def set_hud(self, drone_id: str, jpeg_bytes: bytes, ts: float | None = None) -> int:
        if not jpeg_bytes:
            raise ValueError("empty HUD JPEG payload")
        stamp = time.time() if ts is None else float(ts)
        payload = bytes(jpeg_bytes)
        with self._lock:
            prev = self._huds.get(drone_id)
            seq = (prev[0] + 1) if prev is not None else 1
            self._huds[drone_id] = (seq, stamp, payload)
            return seq

    def get_hud(self, drone_id: str) -> tuple[int, float, bytes] | None:
        with self._lock:
            return self._huds.get(drone_id)

    def update_state(self, drone_id: str, patch: dict[str, Any]) -> dict[str, Any]:
        if not isinstance(patch, dict):
            raise ValueError("state patch must be a dict")
        with self._lock:
            cur = dict(self._states.get(drone_id, {}))
            for key, value in patch.items():
                cur[key] = copy.deepcopy(value)
            cur["updated_at"] = time.time()
            self._states[drone_id] = cur
            return copy.deepcopy(cur)

    def get_state(self, drone_id: str) -> dict[str, Any]:
        with self._lock:
            cur = self._states.get(drone_id)
            return copy.deepcopy(cur) if cur is not None else {}

    def all_states(self) -> dict[str, dict[str, Any]]:
        with self._lock:
            return {k: copy.deepcopy(v) for k, v in self._states.items()}

    def record_autonomy_result(
        self,
        drone_id: str,
        action: str,
        success: bool,
        message: str,
        ts: float | None = None,
    ) -> dict[str, Any]:
        action = validate_autonomy_action(action)
        stamp = time.time() if ts is None else float(ts)
        entry = {
            "action": action,
            "success": bool(success),
            "message": str(message),
            "t": stamp,
        }
        with self._lock:
            cur = dict(self._states.get(drone_id, {}))
            cur["last_autonomy_result"] = copy.deepcopy(entry)
            cur["updated_at"] = stamp
            self._states[drone_id] = cur
        return copy.deepcopy(entry)

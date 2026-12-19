"""Monocular SLAM + Tello telemetry -> metric, gravity-aligned poses (T_world_base).

A monocular map has an arbitrary rotation and scale. The telemetry knows gravity (attitude), metres per second
(optical-flow velocity) and height, but its position drifts. Combined, causally (only past data), per frame:

- Rotation map -> world: chordal mean of R_world_cam(telemetry attitude) * R_map_cam(SLAM)^T over the map so far.
- Scale and position: an EKF with state [camera position in world (3), ln(scale)].
    predict   p += scale * R * (SLAM camera step);  ln(scale) is a slow random walk (monocular drift)
    velocity  telemetry velocity  = scale * R * SLAM velocity     -> observes the scale
    height    telemetry height    = z                             -> observes z
  The first scale of a map is a least-squares fit over the first ``init_motion`` metres it is seen moving.
- No SLAM pose (initialising, lost) or scale not known yet: the position continues on the telemetry velocity, so
  the output never jumps back to an origin. A new map starts over with rotation and scale, not with position.

Horizontal position has no absolute measurement: it drifts, like any odometry. World: telemetry_track.py's (FLU,
x = heading at the start, z = height above the takeoff ground, horizontal origin = the first frame).
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Callable

import numpy as np

from ..common.align import Sim3
from ..common.transforms import Pose, project_to_so3
from ..tracking.base import TrackResult, TrackState


@dataclass(frozen=True, eq=False)
class TelemetrySample:
    R_world_base: np.ndarray
    v: np.ndarray           # m/s in world
    z: float                # height of base_link above the takeoff ground, m


@dataclass(frozen=True, eq=False)
class FusedPose:
    t: float
    T_world_base: Pose | None   # None until the first telemetry sample
    source: str                 # "slam", "telemetry" (dead reckoning) or "none"
    scale: float                # metres per map unit, NaN while unknown
    scale_sigma: float          # relative 1-sigma of the scale, NaN while unknown
    map_id: int | None


class MetricFusion:
    def __init__(self, mount: Pose, *, init_motion: float = 0.5, velocity_window: float = 0.3,
                 min_speed: float = 0.2, sigma_v: float = 0.1, sigma_z: float = 0.05, scale_walk: float = 0.02,
                 slam_rel_noise: float = 0.02, init_scale_sigma: float = 0.2,
                 height_corr_time: float = 1.0, max_dt: float = 0.5, gate: float = 16.3) -> None:
        """``sigma_v`` m/s, ``sigma_z`` m: telemetry noise (including its 0.1 m/s and 10 cm steps);
        ``height_corr_time`` s: how long a height error persists (rounding holds it for seconds): frames closer
        together than this do not count as independent measurements. Without it the height, seen against a 1-3 deg
        error of the gravity direction (a level flight looks like a climb), pulled the scale 5-8 % too low;
        ``scale_walk``: relative scale drift per sqrt(s); ``min_speed``: below it the velocity rounding dominates,
        so it is not used; ``gate``: chi-square limit (3 dof) for velocity outliers."""
        self.mount = mount
        self.height_corr_time = height_corr_time
        self.init_motion, self.velocity_window, self.min_speed = init_motion, velocity_window, min_speed
        self.sigma_v, self.sigma_z, self.scale_walk = sigma_v, sigma_z, scale_walk
        self.slam_rel_noise, self.init_scale_sigma, self.max_dt, self.gate = slam_rel_noise, init_scale_sigma, max_dt, gate
        self.x: np.ndarray | None = None            # [camera position, ln(scale)]
        self.P = np.diag([1e-4, 1e-4, 1e-4, 1.0])
        self.R_wm = np.eye(3)
        self._t: float | None = None
        self._start_map(None)

    def _start_map(self, map_id: int | None) -> None:
        self.map_id = map_id
        self.has_scale = False
        self._R_sum = np.zeros((3, 3))
        self._hist: deque[tuple[float, np.ndarray]] = deque()      # (t, camera position in map)
        self._pairs: list[tuple[np.ndarray, np.ndarray]] = []      # (telemetry velocity, SLAM velocity in map)
        self._moved = 0.0
        self._prev: tuple[float, np.ndarray] | None = None
        self.P[3, :] = self.P[:, 3] = 0.0
        self.P[3, 3] = 1.0

    # --------------------------------------------------------------------- step
    def step(self, r: TrackResult, telemetry_at: Callable[[float], TelemetrySample | None]) -> FusedPose:
        """One frame, times increasing. ``telemetry_at(t)``: telemetry for an image stamped t (time offset already
        applied), None if there is none."""
        t = r.t
        tel = telemetry_at(t)
        dt = 0.0 if self._t is None else t - self._t
        self._t = t
        if self.x is None:
            if tel is None:
                return FusedPose(t, None, "none", math.nan, math.nan, None)
            self.x = np.append(tel.R_world_base @ self.mount.t + [0.0, 0.0, tel.z], 0.0)

        tracked = r.state is TrackState.OK and r.T_map_cam is not None
        if tracked and r.map_id != self.map_id:
            self._start_map(r.map_id)
        if tracked:
            c = r.T_map_cam.t
            if tel is not None:
                self._R_sum += tel.R_world_base @ self.mount.R @ r.T_map_cam.R.T
                self.R_wm = project_to_so3(self._R_sum)
            step_m = None if self._prev is None else c - self._prev[1]
            v_map, v_tel = self._velocity_pair(t, c, telemetry_at)
            had_scale = self.has_scale
            if had_scale and step_m is not None:
                # also right after a tracking gap inside one map: but then the gap was already dead reckoned
                if t - self._prev[0] <= dt + 1e-9:
                    self._predict_slam(step_m, dt)
                else:
                    self._predict_telemetry(tel, dt)
                if v_map is not None:
                    self._update_velocity(v_map, v_tel)
            else:
                self._predict_telemetry(tel, dt)
                if v_map is not None:
                    self._init_scale(v_map, v_tel, dt)
            self._prev = (t, c)
        else:
            self._predict_telemetry(tel, dt)
            self._hist.clear()
        if tel is not None:
            self._update_height(tel, dt)

        by_slam = tracked and self.has_scale
        if by_slam:
            T_wb = Pose(self.R_wm @ r.T_map_cam.R, self.x[:3]) @ self.mount.inverse()
        elif tel is not None:
            T_wb = Pose(tel.R_world_base, self.x[:3] - tel.R_world_base @ self.mount.t)
        else:
            return FusedPose(t, None, "none", math.nan, math.nan, self.map_id if tracked else None)
        s, ss = (math.exp(self.x[3]), math.sqrt(self.P[3, 3])) if self.has_scale else (math.nan, math.nan)
        return FusedPose(t, T_wb, "slam" if by_slam else "telemetry", s, ss, self.map_id if tracked else None)

    def map_to_world(self, r: TrackResult) -> Sim3 | None:
        """Places the map of ``r`` (the result just given to :meth:`step`) in world so that its camera pose lands on
        the fused one: for drawing map points around the drone. None without a pose or a scale."""
        if r.state is not TrackState.OK or r.T_map_cam is None or not self.has_scale or r.map_id != self.map_id:
            return None
        s = math.exp(self.x[3])
        return Sim3(s, self.R_wm.copy(), self.x[:3] - s * self.R_wm @ r.T_map_cam.t)

    # ----------------------------------------------------------------- velocity
    def _velocity_pair(self, t, c, telemetry_at):
        """SLAM velocity (map units/s) over the last ``velocity_window`` s and the telemetry velocity averaged over
        the same span, or (None, None)."""
        self._hist.append((t, c))
        while len(self._hist) > 2 and t - self._hist[1][0] >= self.velocity_window:
            self._hist.popleft()
        t0, c0 = self._hist[0]
        if not 0.5 * self.velocity_window <= t - t0 <= 2 * self.velocity_window:
            return None, None
        tel = [telemetry_at(x) for x in np.linspace(t0, t, 5)]
        if any(x is None for x in tel):
            return None, None
        return (c - c0) / (t - t0), np.mean([x.v for x in tel], axis=0)

    def _init_scale(self, v_map, v_tel, dt) -> None:
        if np.linalg.norm(v_tel) < self.min_speed:
            return
        self._pairs.append((v_tel, v_map))
        self._moved += float(np.linalg.norm(v_tel)) * dt
        if self._moved < self.init_motion:
            return
        vt = np.array([a for a, _ in self._pairs])
        vm = np.array([b for _, b in self._pairs]) @ self.R_wm.T
        den = float((vm ** 2).sum())
        s = float((vt * vm).sum()) / den if den > 0 else 0.0
        if s <= 0:                                  # SLAM and telemetry disagree on the direction: keep collecting
            return
        self.has_scale = True
        self.x[3] = math.log(s)
        self.P[3, :] = self.P[:, 3] = 0.0
        # Not the fit's own (optimistic) variance: the errors are systematic. The first motion is usually the slow
        # takeoff climb, where the 0.1 m/s rounding alone is worth ~20 %, and the young SLAM map still changes.
        self.P[3, 3] = self.init_scale_sigma ** 2

    # ---------------------------------------------------------------------- EKF
    def _predict_slam(self, step_m, dt) -> None:
        d = math.exp(self.x[3]) * self.R_wm @ step_m
        F = np.eye(4)
        F[:3, 3] = d
        self.x[:3] += d
        q = (self.slam_rel_noise * np.linalg.norm(d)) ** 2 + 1e-6
        self.P = F @ self.P @ F.T + np.diag([q, q, q, self.scale_walk ** 2 * dt])

    def _predict_telemetry(self, tel: TelemetrySample | None, dt: float) -> None:
        if tel is not None and 0 < dt <= self.max_dt:
            self.x[:3] += tel.v * dt
        q = (self.sigma_v * dt) ** 2 + 1e-6
        self.P += np.diag([q, q, q, self.scale_walk ** 2 * dt if self.has_scale else 0.0])

    def _update_velocity(self, v_map, v_tel) -> None:
        pred = math.exp(self.x[3]) * self.R_wm @ v_map
        if max(np.linalg.norm(pred), np.linalg.norm(v_tel)) < self.min_speed:
            return
        H = np.zeros((3, 4))
        H[:, 3] = pred
        # consecutive windows overlap: inflate the noise by the number of frames sharing a window
        n = max(1, len(self._hist) - 1)
        self._update(v_tel - pred, H, np.eye(3) * self.sigma_v ** 2 * n, self.gate)

    def _update_height(self, tel: TelemetrySample, dt: float) -> None:
        H = np.array([[0.0, 0.0, 1.0, 0.0]])
        z_cam = tel.z + (tel.R_world_base @ self.mount.t)[2]
        repeats = max(1.0, self.height_corr_time / dt) if dt > 0 else 1.0
        self._update(np.array([z_cam - self.x[2]]), H, np.array([[self.sigma_z ** 2 * repeats]]), None)

    def _update(self, y, H, R, gate) -> None:
        S = H @ self.P @ H.T + R
        if gate is not None and float(y @ np.linalg.solve(S, y)) > gate:
            return
        K = np.linalg.solve(S, H @ self.P).T
        self.x = self.x + K @ y
        A = np.eye(4) - K @ H
        self.P = A @ self.P @ A.T + K @ R @ K.T


def estimate_time_offset(results: list[TrackResult], speed_at: Callable[[np.ndarray], np.ndarray],
                         max_offset: float = 0.6, step: float = 0.02, window: float = 0.3,
                         ) -> tuple[float, float]:
    """(offset, correlation): an image stamped t matches the telemetry stamped t + offset.

    Maximises the correlation between the SLAM speed and the telemetry speed ``speed_at(times)`` (m/s, NaN where
    there is none). Correlation ignores scale, so it needs none; maps are compared separately and averaged by
    length. Offline: uses the whole sequence. (NaN, NaN) if nothing can be compared; a low correlation (< 0.8)
    means the drone hardly changed speed and the offset is not to be trusted."""
    by_map: dict[int, list[TrackResult]] = {}
    for r in results:
        if r.state is TrackState.OK and r.T_map_cam is not None:
            by_map.setdefault(r.map_id, []).append(r)
    segs = []
    for rs in by_map.values():
        t = np.array([r.t for r in rs])
        c = np.array([r.T_map_cam.t for r in rs])
        j = np.searchsorted(t, t + window)
        i = np.nonzero(j < len(t))[0]
        j = j[i]
        ok = t[j] - t[i] <= 1.5 * window
        i, j = i[ok], j[ok]
        if len(i) >= 20:
            segs.append((t[i], t[j], np.linalg.norm(c[j] - c[i], axis=1) / (t[j] - t[i])))
    offsets = np.arange(-round(max_offset / step), round(max_offset / step) + 1) * step
    score = np.full(len(offsets), np.nan)
    for k, off in enumerate(offsets):
        num = den = 0.0
        for a, b, v in segs:
            # the same averaging as the SLAM speed: over the window, not at one instant
            tel = np.mean([speed_at(a + f * (b - a) + off) for f in np.linspace(0, 1, 5)], axis=0)
            m = ~np.isnan(tel)
            if m.sum() < 20 or v[m].std() == 0 or tel[m].std() == 0:
                continue
            num += np.corrcoef(v[m], tel[m])[0, 1] * m.sum()
            den += m.sum()
        if den:
            score[k] = num / den
    if np.all(np.isnan(score)):
        return math.nan, math.nan
    k = int(np.nanargmax(score))
    off = float(offsets[k])
    if 0 < k < len(offsets) - 1 and not np.isnan(score[[k - 1, k + 1]]).any():      # parabola through the peak
        a, b, c = score[k - 1], score[k], score[k + 1]
        if a - 2 * b + c < 0:
            off += float(0.5 * (a - c) / (a - 2 * b + c) * step)
    return off, float(score[k])

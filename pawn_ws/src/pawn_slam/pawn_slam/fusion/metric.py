"""Monocular SLAM + Tello telemetry -> metric, gravity-aligned poses (T_world_base).

A monocular map has an arbitrary rotation and scale. The telemetry knows gravity (attitude), metres per second
(optical-flow velocity) and height (time of flight), but its position drifts. Every SLAM map is placed in the world as
a whole, by one similarity (scale, rotation, translation) that is fitted to all the telemetry seen so far while that
map was tracked. Only past data is used, so live and offline give the same result.

- Rotation: chordal mean of R_world_cam(telemetry attitude) * R_map_cam(SLAM)^T over the map. Whole-degree attitudes
  and the mount leave it 1-2 deg off level, so the fit below adds a small tilt about x and y.
- Scale s, tilt (a, b), height offset c: robust (Cauchy weights) linear least squares over samples taken while moving.
    height    z_telemetry = s * (z_map + a * y_map - b * x_map) + c      from climbs, and level legs for the tilt
    velocity  v_telemetry = s * (v_map + tilt x v_map)                   from any motion
  The height is the downward time-of-flight distance ``tof``: cm steps, absolute, so the floor of the map ends up at
  z = 0. Without it ``h``: 10 cm steps, and it drifts (on one flight it still read 30 cm after landing).
  The velocity is off by a factor that persists for seconds, not by white noise, and weighs little for that reason.
- Horizontal position: a map is attached where the drone was when its scale became known; from there SLAM alone.
- No SLAM pose (initialising, lost) or no scale yet: the position goes on with the telemetry velocity, so it never
  jumps back to an origin.
- Back in a known map (relocalised, or ORB-SLAM3 merged a newer map into it): the map is still where it was, so what
  was dead reckoned in between is replaced, once, by the true place.
- SLAM can report a good track and be wrong (locked on something that moves with the camera, or a bad map). If over the
  last seconds the telemetry moved clearly and SLAM did not follow, the map is dropped from where the two parted: the
  position goes on with the telemetry until the map fits again. Not the other way round: on a plain or dark floor the
  Tello's velocity itself reads 0, so SLAM moving alone is believed.

The position moves a little when a better scale is found, most in the first seconds of a map. Checked against a tape
measure on the floor (README, "Metric trajectory"). Horizontal position drifts, like any odometry. World:
telemetry_track.py's (FLU, x = heading at the start, horizontal origin = the first frame), z = height above the ground.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Callable

import numpy as np

from ..common.align import Sim3
from ..common.transforms import Pose, project_to_so3, rot_from_rpy
from ..tracking.base import TrackResult, TrackState

CHECK_S = 2.0               # s: SLAM and telemetry are compared over this time
MAX_SAMPLES = 1500          # per map; then every second one is dropped


@dataclass(frozen=True, eq=False)
class TelemetrySample:
    R_world_base: np.ndarray
    v: np.ndarray           # m/s in world
    z: float                # height of base_link above the ground, m; NaN if unknown
    sigma_z: float = 0.05   # m


@dataclass(frozen=True, eq=False)
class FusedPose:
    t: float
    T_world_base: Pose | None   # None until the first telemetry sample
    source: str                 # "slam", "telemetry" (dead reckoning) or "none"
    scale: float                # metres per map unit, NaN while unknown
    scale_sigma: float          # relative 1-sigma of the scale, NaN while unknown
    map_id: int | None


@dataclass(eq=False)
class _Map:
    """One SLAM map: its samples (map frame) and where it is in the world."""
    R_sum: np.ndarray = field(default_factory=lambda: np.zeros((3, 3)))
    samples: list[tuple] = field(default_factory=list)      # (c, z, sigma_z, v_map (3), v_tel (3)), as a flat row
    spacing: float = 0.0            # s between samples
    moved: float = 0.0              # m, by the telemetry
    placed: Sim3 | None = None      # map -> world
    sigma: float = math.nan         # relative, of the scale
    scale_before: float = 0.0       # its scale when it was rejected: samples in which SLAM hardly moves are skipped
    anchor: tuple[np.ndarray, np.ndarray] | None = None     # (camera in map, world xy): what stays fixed


class MetricFusion:
    def __init__(self, mount: Pose, *, init_motion: float = 0.5, init_sigma: float = 0.25,
                 velocity_window: float = 0.3, min_speed: float = 0.15, sample_time: float = 0.2,
                 sigma_v: float = 0.07, sigma_k: float = 0.1, k_time: float = 10.0, height_corr_time: float = 1.0,
                 sigma_tilt_deg: float = 2.5, max_dt: float = 0.5) -> None:
        """``mount``: T_base_cam. ``init_motion`` m and ``init_sigma``: how far the drone must move with a map, and how
        well its scale must be known, before the map is used; ``sample_time`` s between samples, taken only above
        ``min_speed`` m/s (hovering adds nothing); ``sigma_v`` m/s: rounding and noise of the velocity; ``sigma_k``:
        relative error of the velocity that persists for ``k_time`` s; ``height_corr_time`` s: the same for the height
        error; ``sigma_tilt_deg``: how far off level the attitudes leave a map; ``max_dt`` s: no dead reckoning
        across longer gaps between images."""
        self.mount = mount
        self.init_motion, self.init_sigma, self.velocity_window = init_motion, init_sigma, velocity_window
        self.min_speed, self.sample_time, self.sigma_v, self.sigma_k = min_speed, sample_time, sigma_v, sigma_k
        self.k_time, self.height_corr_time, self.max_dt = k_time, height_corr_time, max_dt
        self.sigma_tilt = math.radians(sigma_tilt_deg)
        self.p: np.ndarray | None = None            # camera position in world
        self._t: float | None = None
        self._maps: dict[int, _Map] = {}
        self._hist: deque[tuple[float, np.ndarray]] = deque()      # (t, camera position in map), without gaps
        self._hist_map: int | None = None
        self._last_sample = -math.inf
        self._tel_path = np.zeros(3)                # the telemetry velocity integrated, m
        self._recent_map: int | None = None
        self._recent: deque[tuple] = deque()        # (t, camera in map, _tel_path, position), same map, no gaps
        self.rejected: list[tuple[float, int]] = []         # (t, map id): SLAM disagreed with the telemetry

    def step(self, r: TrackResult, telemetry_at: Callable[[float], TelemetrySample | None]) -> FusedPose:
        """One frame, times increasing. ``telemetry_at(t)``: telemetry for an image stamped t (time offset already
        applied), None if there is none."""
        tel = telemetry_at(r.t)
        dt = 0.0 if self._t is None else r.t - self._t
        self._t = r.t
        tracked = r.state is TrackState.OK and r.T_map_cam is not None
        if self.p is None:
            if tel is None:
                return FusedPose(r.t, None, "none", math.nan, math.nan, None)
            self.p = tel.R_world_base @ self.mount.t + [0.0, 0.0, 0.0 if math.isnan(tel.z) else tel.z]
        else:
            self._dead_reckon(tel, dt)

        m = None
        if tracked:
            m = self._maps.setdefault(r.map_id, _Map())
            self._observe(m, r, tel, telemetry_at)
            if m.placed is not None and self._contradicted(m, r):
                self.rejected.append((r.t, r.map_id))
                self.p = self._recent[0][3] + self._tel_path - self._recent[0][2]
                self._recent.clear()
                self._hist.clear()
                m = self._maps[r.map_id] = _Map(scale_before=m.placed.s)        # placed anew once it follows again
            elif m.placed is not None:
                self.p = m.placed.points(r.T_map_cam.t)[0]
                self._recent.append((r.t, r.T_map_cam.t, self._tel_path, self.p))
        else:
            self._hist.clear()
            self._recent.clear()

        map_id = r.map_id if tracked else None
        if m is not None and m.placed is not None:
            T = Pose(m.placed.R @ r.T_map_cam.R, self.p) @ self.mount.inverse()
            return FusedPose(r.t, T, "slam", m.placed.s, m.sigma, map_id)
        if tel is None:
            return FusedPose(r.t, None, "none", math.nan, math.nan, map_id)
        T = Pose(tel.R_world_base, self.p - tel.R_world_base @ self.mount.t)
        return FusedPose(r.t, T, "telemetry", math.nan, math.nan, map_id)

    def map_to_world(self, r: TrackResult) -> Sim3 | None:
        """Where the map of ``r`` is in the world; None without a pose or while its scale is unknown."""
        m = self._maps.get(r.map_id)
        return None if m is None or r.state is not TrackState.OK or r.T_map_cam is None else m.placed

    def _contradicted(self, m: _Map, r: TrackResult) -> bool:
        """The telemetry moved over the last CHECK_S and SLAM did not move along."""
        c = r.T_map_cam.t
        if r.map_id != self._recent_map or self._recent and \
                m.placed.s * np.linalg.norm(c - self._recent[-1][1]) > 0.5:     # a loop closure moved the map
            self._recent.clear()
        self._recent_map = r.map_id
        while len(self._recent) > 1 and r.t - self._recent[1][0] >= CHECK_S:
            self._recent.popleft()
        if not self._recent:
            return False
        d_tel = self._tel_path - self._recent[0][2]
        d_slam = m.placed.s * (m.placed.R @ (c - self._recent[0][1]))
        moved = float(np.linalg.norm(d_tel))
        return moved > 0.7 and float(np.linalg.norm(d_slam - d_tel)) > 0.5 + 0.35 * moved

    # ------------------------------------------------------------------ position
    def _dead_reckon(self, tel: TelemetrySample | None, dt: float) -> None:
        if tel is None or not 0 < dt <= self.max_dt:
            return
        self.p = self.p + tel.v * dt
        self._tel_path = self._tel_path + tel.v * dt
        if not math.isnan(tel.z):
            e = tel.z + (tel.R_world_base @ self.mount.t)[2] - self.p[2]
            if abs(e) < 0.3:                        # more: something is under the drone
                self.p[2] += min(1.0, 2.0 * dt) * e

    # ---------------------------------------------------------------- map -> world
    def _observe(self, m: _Map, r: TrackResult, tel: TelemetrySample | None, telemetry_at) -> None:
        c = r.T_map_cam.t
        if self._hist_map != r.map_id:
            self._hist.clear()
            self._hist_map = r.map_id
        self._hist.append((r.t, c))
        while len(self._hist) > 2 and r.t - self._hist[1][0] >= self.velocity_window:
            self._hist.popleft()
        if tel is None:
            return
        m.R_sum += tel.R_world_base @ self.mount.R @ r.T_map_cam.R.T
        t0, c0 = self._hist[0]
        if r.t - self._last_sample < self.sample_time - 1e-3 or not \
                0.5 * self.velocity_window <= r.t - t0 <= 2 * self.velocity_window:
            return
        # the SLAM velocity over the window, and the telemetry averaged over the same span
        window = [telemetry_at(x) for x in np.linspace(t0, r.t, 5)]
        if any(x is None for x in window):
            return
        v_tel = np.mean([x.v for x in window], axis=0)
        if np.linalg.norm(v_tel) < self.min_speed:
            return
        if m.scale_before and m.scale_before * np.linalg.norm(c - c0) / (r.t - t0) < 0.3 * np.linalg.norm(v_tel):
            return
        self._last_sample = r.t
        m.spacing = m.spacing or self.sample_time
        m.moved += float(np.linalg.norm(v_tel)) * self.sample_time
        m.samples.append((*c, tel.z + (tel.R_world_base @ self.mount.t)[2], tel.sigma_z, *((c - c0) / (r.t - t0)),
                          *v_tel))
        if len(m.samples) > MAX_SAMPLES:
            m.samples, m.spacing = m.samples[::2], 2 * m.spacing
        self._place(m, c)

    def _place(self, m: _Map, c_now: np.ndarray) -> None:
        """Refits the map's similarity to its samples."""
        if m.moved < self.init_motion or len(m.samples) < 5:
            return
        R_att = project_to_so3(m.R_sum)
        fit = self._fit(np.array(m.samples), R_att, m.spacing)
        if fit is None:
            return
        s, a, b, offset, sigma = fit
        if m.placed is None:
            if sigma > self.init_sigma:
                return
            m.anchor = (c_now, self.p[:2].copy())
        R = rot_from_rpy(a, b, 0.0) @ R_att
        c0, xy = m.anchor
        t = np.append(xy - s * (R @ c0)[:2], offset)
        if math.isnan(offset):                      # no height at all: keep the z of the anchor
            t[2] = self.p[2] - s * (R @ c_now)[2] if m.placed is None else m.placed.t[2]
        m.placed, m.sigma = Sim3(s, R, t), sigma

    def _fit(self, x: np.ndarray, R_att: np.ndarray, spacing: float) -> tuple[float, ...] | None:
        """s, tilt a, tilt b, height offset, relative sigma of s. Unknowns of the linear system: s, s a, s b, offset
        at the middle of the samples."""
        n = len(x)
        c, z, sz, vm, vt = x[:, :3] @ R_att.T, x[:, 3], x[:, 4], x[:, 5:8] @ R_att.T, x[:, 8:11]
        mid = c.mean(axis=0)
        d, o, one = c - mid, np.zeros(n), np.ones(n)
        has_z = ~np.isnan(z)
        z = np.where(has_z, z, 0.0)
        speed = np.linalg.norm(vt, axis=1)
        # errors that persist for a while: the samples within that time (or all, if fewer) count as one
        sigma_h = sz * math.sqrt(max(1.0, min(n, self.height_corr_time / spacing)))
        sigma_v = np.sqrt(self.sigma_v ** 2 + (self.sigma_k * speed) ** 2 * max(1.0, min(n, self.k_time / spacing)))
        Ah = np.stack([d[:, 2], d[:, 1], -d[:, 0], one], axis=1)
        Av = np.stack([np.stack([vm[:, 0], o, vm[:, 2], o], 1), np.stack([vm[:, 1], -vm[:, 2], o, o], 1),
                       np.stack([vm[:, 2], vm[:, 1], -vm[:, 0], o], 1)], axis=1)          # (n, 3, 4)
        wh, wv = has_z / sigma_h ** 2, 1.0 / sigma_v ** 2
        # start from the median sample: one jump of the track (relocalised, loop closed) would own a least squares start
        s0 = float(np.median(np.sum(vt * vm, axis=1) / np.maximum(np.sum(vm ** 2, axis=1), 1e-18)))
        if s0 <= 0:
            return None                             # SLAM and telemetry disagree on the direction
        rh, rv = one, self._trust(vt - s0 * vm, speed)
        N = q = None
        for _ in range(8):
            prior = np.diag([0.0, (self.sigma_tilt * s0) ** -2, (self.sigma_tilt * s0) ** -2, 1e-9])
            N = (Ah * (wh * rh)[:, None]).T @ Ah + np.einsum("nij,n,nik->jk", Av, wv * rv, Av) + prior
            q = np.linalg.solve(N, Ah.T @ (wh * rh * z) + np.einsum("nij,n,ni->j", Av, wv * rv, vt))
            if q[0] <= 0:
                return None
            s0 = float(q[0])
            rh = 1.0 / (1.0 + ((z - Ah @ q) / (2 * sz)) ** 2)
            rv = self._trust(vt - Av @ q, speed)
        s, a, b = s0, float(q[1]) / s0, float(q[2]) / s0
        offset = float(q[3] - s * (rot_from_rpy(a, b, 0.0) @ mid)[2]) if has_z.any() else math.nan
        return s, a, b, offset, math.sqrt(np.linalg.inv(N)[0, 0]) / s

    def _trust(self, dv: np.ndarray, speed: np.ndarray) -> np.ndarray:
        """Cauchy weights of velocity errors."""
        return 1.0 / (1.0 + (np.linalg.norm(dv, axis=1) / np.hypot(self.sigma_v, self.sigma_k * speed) / 2) ** 2)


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

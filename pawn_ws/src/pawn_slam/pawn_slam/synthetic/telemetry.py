"""Tello-like telemetry for a synthetic trajectory, with the Tello's quantisation, rate and latency.

The exact inverse of the conventions verified on real recordings (offline/telemetry_track.py, transforms
``tello_attitude_to_rot``): attitude in whole degrees with aircraft signs, vgx/vgy/vgz in whole dm/s in the
yaw-0 frame (x = heading where yaw reads 0, y right, z down), h in cm rounded to 10 cm, tof (distance
to the floor) in whole cm, ~10 Hz. So the telemetry
track of this telemetry reproduces the trajectory up to that quantisation, and the fusion can be checked against
exact ground truth.
"""
from __future__ import annotations

import math

import numpy as np

from ..common.transforms import Pose, rot_to_rpy
from ..offline.session import Telemetry


def simulate_telemetry(trajectory: list[tuple[float, Pose]], rate: float = 10.0, delay: float = 0.0,
                       yaw0_deg: float = 145.0, vel_noise: float = 0.03, seed: int = 0) -> Telemetry:
    """``trajectory``: [(t, T_world_base)] with world FLU, z = height above the takeoff floor, x = the heading at
    the start (where the Tello yaw reads ``yaw0_deg``). A sample stamped t reports the state at t - ``delay``.
    ``vel_noise``: m/s (the optical-flow velocity is noisy before the 0.1 m/s rounding)."""
    rng = np.random.default_rng(seed)
    T = np.array([t for t, _ in trajectory])
    P = np.array([p.t for _, p in trajectory])
    ts = np.arange(T[0] + delay, T[-1], 1.0 / rate)
    src = ts - delay                                    # the moment each sample describes

    def interp(x):
        return np.stack([np.interp(src, T, x[:, k]) for k in range(x.shape[1])], axis=1)

    pos = interp(P)
    vel = interp(np.gradient(P, T, axis=0)) + rng.normal(0.0, vel_noise, (len(ts), 3))
    # rotation at the nearest trajectory sample (small steps: good enough at whole-degree resolution)
    idx = np.clip(np.searchsorted(T, src), 0, len(T) - 1)
    rpy = np.degrees(np.array([rot_to_rpy(trajectory[i][1].R) for i in idx]))   # ROS roll, pitch, yaw (yaw + left)

    # world -> yaw-0 velocity frame (inverse of telemetry_track's rotation by +yaw0), FLU -> Tello (y right, z down)
    c, s = math.cos(math.radians(yaw0_deg)), math.sin(math.radians(yaw0_deg))
    vx = c * vel[:, 0] + s * vel[:, 1]
    vy = -s * vel[:, 0] + c * vel[:, 1]
    yaw = (yaw0_deg - rpy[:, 2] + 180.0) % 360.0 - 180.0
    cols = {
        "t": ts,
        "roll": np.round(rpy[:, 0]), "pitch": np.round(-rpy[:, 1]), "yaw": np.round(yaw),
        "vgx": np.round(10 * vx), "vgy": np.round(-10 * vy), "vgz": np.round(-10 * vel[:, 2]),
        "h": 10 * np.round(10 * pos[:, 2]),
        # the beam leans with the drone, so the distance to the floor is longer than the height
        "tof": np.round(100 * pos[:, 2] / np.array([trajectory[i][1].R[2, 2] for i in idx])
                        + rng.normal(0.0, 1.0, len(ts))),
        "time": np.floor(ts - ts[0]),                  # motor time: the whole span is one flight
    }
    return Telemetry(cols)

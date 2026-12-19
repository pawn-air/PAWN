"""SLAM + telemetry fusion on simulated Tello telemetry: a fake tracker returns the truth in an arbitrary map frame."""
import math
from dataclasses import replace

import numpy as np
import pytest

from pawn_slam.common.transforms import Pose, base_to_optical, rot_from_rpy
from pawn_slam.fusion.metric import estimate_time_offset
from pawn_slam.offline.fuse import TelemetrySampler, first_leg, fuse, fuse_maps
from pawn_slam.offline.telemetry_track import telemetry_track
from pawn_slam.synthetic.scene import forward_back, square, waypoint_trajectory
from pawn_slam.synthetic.telemetry import simulate_telemetry
from pawn_slam.tracking.base import TrackResult, TrackState, read_results, write_results

MOUNT = base_to_optical(11.6, (0.037, 0.0, 0.0))
DELAY = 0.15


def fake_tracker(traj, maps, lost=(), drift=0.0, noise=0.002, seed=0):
    """``maps``: [(start s, metres per map unit, rpy of the map frame)]; ``lost``: [(from, to)] s;
    ``drift``: relative scale growth per second."""
    rng = np.random.default_rng(seed)
    out, c_map, prev = [], np.zeros(3), None
    for t, T_wb in traj:
        k = max(i for i, m in enumerate(maps) if t >= m[0])
        T_wc = T_wb @ MOUNT
        if any(a <= t < b for a, b in lost):
            out.append(TrackResult(t, TrackState.LOST, None, k))
            prev = T_wc.t
            continue
        _, s, rpy = maps[k]
        R_mw = rot_from_rpy(*rpy)
        if prev is not None:            # integrate the steps, so that the scale can drift
            c_map = c_map + R_mw @ (T_wc.t - prev) / (s * (1 + drift * t))
        prev = T_wc.t
        out.append(TrackResult(t, TrackState.OK, Pose(R_mw @ T_wc.R, c_map + rng.normal(0, noise / s, 3)), k))
    return out


def run(traj30, results, delay=DELAY, seed=0):
    tel = simulate_telemetry(traj30, delay=delay, seed=seed)
    sampler = TelemetrySampler(tel, telemetry_track(tel).yaw0_deg)
    sampler.offset = estimate_time_offset(results, sampler.speed)[0]
    return fuse(results, sampler, MOUNT), sampler.offset


def errors(fused, traj):
    gt = dict(traj)
    have = [f for f in fused if f.T_world_base is not None]
    p = np.array([f.T_world_base.t for f in have])
    g = np.array([gt[f.t].t for f in have])
    g[:, :2] += p[0, :2] - g[0, :2]
    ang = [math.degrees(math.acos(min(1.0, (np.trace(f.T_world_base.R.T @ gt[f.t].R) - 1) / 2))) for f in have]
    return np.linalg.norm(p - g, axis=1), np.array(ang)


@pytest.mark.parametrize("scale", [0.2, 1.0, 7.0])
def test_recovers_scale_gravity_and_delay(scale):
    traj = forward_back(15.0)
    res = fake_tracker(traj, [(0.0, scale, (0.5, -1.2, 2.0))])
    fused, off = run(forward_back(30.0), res)
    assert off == pytest.approx(DELAY, abs=0.04)
    assert fused[-1].source == "slam" and fused[-1].scale == pytest.approx(scale, rel=0.05)
    e, ang = errors(fused, traj)
    assert np.sqrt(np.mean(e ** 2)) < 0.12 and ang.max() < 1.5      # metres on ~6 m, no alignment


def test_gravity_error_does_not_bias_the_scale():
    """A tilt error makes the level leg look like a climb that the height denies: the scale must not give in."""
    traj = forward_back(15.0)
    res = fake_tracker(traj, [(0.0, 1.0, (0.0, 0.0, 0.0))])
    tel = simulate_telemetry(forward_back(30.0), delay=DELAY)
    tel.columns["pitch"] = tel.columns["pitch"] + 3.0
    sampler = TelemetrySampler(tel, telemetry_track(tel).yaw0_deg, DELAY)
    fused = fuse(res, sampler, MOUNT)
    assert fused[90].scale == pytest.approx(1.0, rel=0.04)          # end of the first leg, t = 6 s
    old = fuse(res, sampler, MOUNT, sigma_tilt_deg=0.01)      # blind to the tilt
    assert abs(old[90].scale - 1) > 1.5 * abs(fused[90].scale - 1)
    p, gt = fused[90].T_world_base, dict(traj)[fused[90].t]
    assert abs(p.t[2] - gt.t[2]) < 0.03


def test_two_maps_and_a_tracking_gap():
    traj = square(15.0)
    res = fake_tracker(traj, [(0.0, 0.5, (0.1, 0.2, 0.3)), (11.0, 3.0, (-1.0, 0.4, 1.0))], lost=[(10.0, 11.0)])
    fused, _ = run(square(30.0), res)
    assert [f.source for f in fused if 10.0 <= f.t < 11.0] == ["telemetry"] * 15
    scales = {f.map_id: f.scale for f in fused if f.source == "slam"}
    assert scales[0] == pytest.approx(0.5, rel=0.08) and scales[1] == pytest.approx(3.0, rel=0.08)
    e, _ = errors(fused, traj)
    assert e.max() < 0.35
    steps = np.linalg.norm(np.diff([f.T_world_base.t for f in fused], axis=0), axis=1)
    assert steps.max() < 0.15                                       # no jumps at the gap or the map change


def test_drifting_map_gets_its_average_scale():
    """A map is placed as a whole: one that stretches from 1.0 to 1.2 gets a scale in between, not the last one."""
    traj = forward_back(15.0)
    res = fake_tracker(traj, [(0.0, 1.0, (0.0, 0.0, 0.0))], drift=0.015)
    fused, _ = run(forward_back(30.0), res)
    assert fused[-1].scale == pytest.approx(1.1, rel=0.05)


def test_height_changes_fix_a_wrong_velocity():
    """The optical-flow velocity 15 % too low, as on one real flight: climbing by 0.8 m finds the scale anyway, the
    map's floor is level and at z = 0, and a table under the drone (0.7 m, 1 s) changes nothing."""
    def climb(fps):
        return waypoint_trajectory([(0, 0, 0, 0.5, 0), (4, 2.0, 0, 0.5, 0), (3, 2.0, 0.3, 1.3, 0),
                                    (5, 0.0, 0.3, 1.3, 0), (3, 0.0, 0.0, 0.6, 0)], fps)
    traj = climb(15.0)
    res = fake_tracker(traj, [(0.0, 5.0, (0.4, -0.3, 0.2))])
    tel = simulate_telemetry(climb(30.0), delay=0.0)
    for k in ("vgx", "vgy", "vgz"):
        tel.columns[k] = np.round(tel.columns[k] * 0.85)
    table = (tel.t > 9.0) & (tel.t < 10.0)
    tel.columns["tof"] = np.where(table, tel.columns["tof"] - 70, tel.columns["tof"])
    sampler = TelemetrySampler(tel, telemetry_track(tel).yaw0_deg)
    fused, maps = fuse_maps(res, sampler, MOUNT)
    assert maps[0].s == pytest.approx(5.0, rel=0.04)
    floor = [(r.T_map_cam.R @ (traj[i][1] @ MOUNT).R.T @ ([x, y, 0.0] - (traj[i][1] @ MOUNT).t) / 5.0 + r.T_map_cam.t)
             for i, r in [(60, res[60])] for x in (0.0, 4.0) for y in (-1.0, 1.0)]
    assert np.abs(maps[0].points(np.array(floor))[:, 2]).max() < 0.1


def test_tracking_gap_inside_one_map_is_not_counted_twice():
    traj = forward_back(15.0)
    res = fake_tracker(traj, [(0.0, 1.0, (0.0, 0.0, 0.0))])
    # lost while moving, then relocalised in the same map: the SLAM pose jumps over the gap
    res = [r if not 4.0 <= r.t < 4.6 else TrackResult(r.t, TrackState.LOST, None, 0) for r in res]
    fused, _ = run(forward_back(30.0), res)
    assert errors(fused, traj)[0].max() < 0.25


def test_without_slam_it_is_the_telemetry_track():
    traj = forward_back(15.0)
    fused, _ = run(forward_back(30.0), [TrackResult(t, TrackState.INITIALIZING, None) for t, _ in traj], delay=0.0)
    assert all(f.source in ("telemetry", "none") and math.isnan(f.scale) for f in fused)


def test_sampler_does_not_bridge_telemetry_gaps():
    tel = simulate_telemetry(forward_back(30.0))
    keep = (tel.t < 5.0) | (tel.t > 7.0)
    tel = type(tel)({k: v[keep] for k, v in tel.columns.items()})
    s = TelemetrySampler(tel, 145.0)
    assert s(6.0) is None and s(4.0) is not None and s(1e3) is None
    assert np.isnan(s.speed(np.array([6.0, 3.0]))).tolist() == [True, False]


def test_first_leg():
    x = np.concatenate([np.linspace(0, 3, 50), np.linspace(3, -1, 50), np.linspace(-1, 5, 50)])
    assert first_leg(np.stack([x, 0 * x, 0 * x], axis=1)) == pytest.approx(3.0)


def test_results_csv_round_trip(tmp_path):
    res = fake_tracker(forward_back(5.0), [(0.0, 2.0, (0.1, 0.2, 0.3))], lost=[(2.0, 3.0)])
    write_results(tmp_path / "r.csv", res)
    back = read_results(tmp_path / "r.csv")
    assert [(r.state, r.map_id) for r in back] == [(r.state, r.map_id) for r in res]
    assert all(np.allclose(a.T_map_cam.matrix, b.T_map_cam.matrix, atol=1e-6)
               for a, b in zip(res, back) if a.T_map_cam is not None)


def test_fuse_command_on_a_saved_run(tmp_path):
    from pawn_slam.offline.fuse import main
    (tmp_path / "track").mkdir()
    res = fake_tracker(forward_back(15.0), [(0.0, 2.0, (0.4, 0.0, 1.0))])
    write_results(tmp_path / "track" / "online.csv", res)
    assert main(["synthetic:forward_back", "-o", str(tmp_path / "out"), "--track", str(tmp_path / "track")]) == 0
    assert {p.name for p in (tmp_path / "out").iterdir()} == {"fused.tum", "telemetry.tum", "fused.png"}


def there_and_away(fps):
    """2 m forward, 1.5 m to the side, back to the start."""
    return waypoint_trajectory([(0, 0, 0, 1.0, 0), (5, 2.0, 0, 1.0, 0), (5, 2.0, 1.5, 1.0, 0), (6, 0, 0, 1.0, 0)], fps)


@pytest.mark.parametrize("away", ["lost", "other map"])
def test_back_in_a_known_map_removes_the_drift(away):
    """Map 0, then 5 s without it (lost, or tracked in a new map that ORB-SLAM3 later merges into map 0) while the
    telemetry is 0.15 m/s off: once back in map 0, position and scale are those of map 0 again."""
    traj = there_and_away(15.0)
    home = fake_tracker(traj, [(0.0, 2.0, (0.2, 0.1, 0.5))])
    other = {r.t: r for r in fake_tracker(traj, [(0.0, 2.0, (0, 0, 0)), (6.0, 0.4, (1.0, 0.0, 0.0))])}
    gap = [r for r in home if 6.0 <= r.t < 11.0]
    res = [r if not 6.0 <= r.t < 11.0 else other[r.t] if away == "other map"
           else TrackResult(r.t, TrackState.LOST, None, 0) for r in home]
    tel = simulate_telemetry(there_and_away(30.0), delay=0.0)
    sampler = TelemetrySampler(tel, telemetry_track(tel).yaw0_deg)

    def biased(t):
        s = sampler(t)
        return s if s is None or not 6.0 <= t < 11.0 else replace(s, v=s.v + [0.0, 0.15, 0.0])
    fused = {f.t: f for f in fuse(res, biased, MOUNT)}
    gt = dict(traj)

    def err(t):
        return np.linalg.norm(fused[t].T_world_base.t - gt[t].t)
    last, back = gap[-1].t, next(r.t for r in res if r.t >= 11.0)
    assert err(last) > 0.4 and err(back) < 0.2 and err(traj[-1][0]) < 0.2
    assert fused[back].source == "slam" and fused[back].scale == pytest.approx(2.0, rel=0.08)


def test_a_track_that_stops_following_is_dropped():
    """SLAM freezes but reports OK (seen in the GCS simulator): the telemetry takes over, then the map is used again."""
    from pawn_slam.fusion.metric import MetricFusion
    wp = [(0, 0, 0, 1, 0), (5, 0, 0, 1, 0), (4, 2.4, 0, 1, 0), (4, 0, 0, 1, 0), (4, 2.4, 0, 1, 0), (4, 0, 0, 1, 0)]
    traj, fast = (waypoint_trajectory(wp, fps) for fps in (15.0, 30.0))
    res = fake_tracker(traj, [(0.0, 3.0, (0.5, -1.2, 2.0))])
    stuck = next(r for r in res if r.t >= 9.0)
    frozen = [replace(r, T_map_cam=stuck.T_map_cam) if 9.0 <= r.t < 13.0 else r for r in res]
    for results, n in ((res, 0), (frozen, 1)):
        tel = simulate_telemetry(fast, delay=DELAY)
        sampler = TelemetrySampler(tel, telemetry_track(tel).yaw0_deg, DELAY)
        f = MetricFusion(MOUNT)
        fused = [f.step(r, sampler) for r in results]
        assert len(f.rejected) == n
        assert fused[-1].source == "slam"
        e = errors(fused, traj)[0]
        assert e.max() < 1.0 and e[-1] < 0.25           # without the check up to 2.4 m

"""Cloud helpers, the maps of one drone, and aligning two drones that saw the same place (no images needed)."""
import math

import numpy as np
import pytest

pytest.importorskip("cv2")

from pawn_slam.common.align import Sim3  # noqa: E402
from pawn_slam.common.transforms import Pose, base_to_optical, rot_from_rpy, rot_to_rpy  # noqa: E402
from pawn_slam.mapping.cloud import crowded, read_ply, voxel_downsample, write_ply  # noqa: E402
from pawn_slam.mapping.global_map import GlobalMap  # noqa: E402
from pawn_slam.mapping.registration import Sample, align, match, see_same_place  # noqa: E402
from pawn_slam.mapping.submaps import DroneMap  # noqa: E402
from pawn_slam.tracking.base import Features, Landmarks  # noqa: E402

MOUNT = base_to_optical(11.6, (0.037, 0.0, 0.0))


def test_voxels_isolated_points_and_ply(tmp_path):
    xyz = np.array([[0.01, 0.01, 0.01], [0.03, 0.03, 0.03], [-0.01, 0.0, 0.0], [5.0, 5.0, 5.0]])
    a, v = voxel_downsample(xyz, 0.05, np.array([0.0, 1.0, 2.0, 3.0]))
    assert len(a) == 3 and sorted(v) == [0.5, 2.0, 3.0]
    assert np.allclose(a[np.argmin(abs(v - 0.5))], 0.02)
    assert list(crowded(xyz, 0.25, 3)) == [True, True, True, False]
    assert len(voxel_downsample(np.empty((0, 3)), 0.05)[0]) == 0 and len(crowded(np.empty((0, 3)), 0.1, 2)) == 0
    write_ply(tmp_path / "a.ply", xyz, np.full((4, 3), [1, 2, 300]))
    p, rgb = read_ply(tmp_path / "a.ply")
    assert np.allclose(p, xyz, atol=1e-6) and list(rgb[0]) == [1, 2, 255]
    write_ply(tmp_path / "b.ply", xyz)
    assert read_ply(tmp_path / "b.ply")[1] is None


def lm(xyz, n_obs=5, seed=0):
    xyz = np.asarray(xyz, float)
    return Landmarks(xyz, np.random.default_rng(seed).integers(0, 256, (len(xyz), 32), np.uint8),
                     np.full(len(xyz), n_obs))


def test_drone_map_follows_the_tracker():
    d, up = DroneMap(), Sim3(2.0, np.eye(3), np.array([0.0, 0.0, 1.0]))
    d.update(0, lm([[1.0, 0, 0]]), None)
    assert len(d.landmarks()) == 0                                  # scale unknown: not in the map
    d.update(0, lm([[1.0, 0, 0]]), up, [0])
    d.update(1, lm([[0.0, 1, 0]]), up, [0, 1])
    assert np.allclose(d.landmarks().xyz, [[2, 0, 1], [0, 2, 1]])
    d.place(1, Sim3(1.0, np.eye(3), np.zeros(3)))
    assert np.allclose(d.landmarks().xyz, [[2, 0, 1], [0, 1, 0]])
    d.update(0, lm([[1.0, 0, 0], [0.0, 3, 0]]), up, [0])            # map 1 was merged into map 0
    assert d.map_ids == [0] and len(d.landmarks()) == 2


class World:
    """Points in a room, seen by drones that each have their own world (takeoff place, heading, scale error)."""

    def __init__(self, n=1500, seed=0):
        self.rng = rng = np.random.default_rng(seed)
        self.xyz = np.column_stack([rng.uniform(2.5, 6, n), rng.uniform(-3, 3, n), rng.uniform(0, 2.5, n)])
        self.des = rng.integers(0, 256, (n, 32), np.uint8)

    def _noisy(self, des, bits=12):
        flip = np.zeros((len(des), 256), np.uint8)
        for row in flip:
            row[self.rng.choice(256, bits, replace=False)] = 1
        return des ^ np.packbits(flip, axis=1)

    def landmarks(self, start: Sim3, noise=0.01):
        """``start``: the drone's world -> room."""
        x = start.inverse().points(self.xyz + self.rng.normal(0, noise, self.xyz.shape))
        return Landmarks(x, self._noisy(self.des), np.full(len(x), 4))

    def keyframe(self, start: Sim3, base: Pose):
        """Features and T_world_cam of a drone at ``base`` in the room."""
        T = base @ MOUNT
        x = (self.xyz - T.t) @ T.R
        ok = (x[:, 2] > 0.3) & (np.abs(x[:, 0] / x[:, 2]) < 0.52) & (np.abs(x[:, 1] / x[:, 2]) < 0.39)
        xn = x[ok, :2] / x[ok, 2:] + self.rng.normal(0, 0.001, (ok.sum(), 2))
        return Features(xn, self._noisy(self.des[ok])), start.inverse().pose(T)


def start(x, y, yaw_deg, s=1.0):
    return Sim3(s, rot_from_rpy(0, 0, math.radians(yaw_deg)), np.array([x, y, 0.0]))


def fly(w, gm, drone, st, xs=(0.0, 0.4, 0.8, 1.2, 1.6), yaw=0.0):
    seen = []
    for x in xs:
        seen += gm.add_keyframe(drone, *w.keyframe(st, Pose(rot_from_rpy(0.02, -0.03, math.radians(yaw)), [x, 0.3, 1.0])))
    return seen


def test_two_drones_find_each_other():
    w, A, B = World(), start(0.0, 0.0, 0.0), start(0.5, -1.0, 70.0, 1.1)        # B's metres are 10 % too long
    gm = GlobalMap(["a", "b"])
    gm.set_points("a", w.landmarks(A))
    gm.set_points("b", w.landmarks(B))
    assert fly(w, gm, "b", B) == ["a"] * 5 and fly(w, gm, "a", A) == ["b"] * 5   # both directions count
    p = gm.placed()["b"]
    assert p.s == pytest.approx(1.1, rel=0.01)
    assert np.linalg.norm(p.t - B.t) < 0.05 and math.degrees(rot_to_rpy(p.R.T @ B.R)[2]) == pytest.approx(0, abs=0.5)
    xyz, who = gm.cloud()
    # both clouds on top of each other: every voxel point is near a true point
    d = np.sqrt(((xyz[::5, None] - w.xyz[None]) ** 2).sum(2).min(1))
    assert np.percentile(d, 95) < 0.08 and 0.0 < who.mean() < 1.0
    # for TF the scale cannot be applied; where b flew it is right anyway
    here = B.inverse().points([0.8, 0.3, 1.1])[0]
    T = gm.rigid("b", p)
    assert np.linalg.norm(T.R @ here + T.t - [0.8, 0.3, 1.1]) < 0.15
    # two equally good scale estimates: the truth is taken to be in the middle
    both = gm.placed({"a": 0.03, "b": 0.03})
    assert both["a"].s == pytest.approx(1.1 ** -0.5, rel=0.01) and both["b"].s == pytest.approx(1.1 ** 0.5, rel=0.01)


def test_nothing_is_guessed_without_overlap():
    w, other, A = World(), World(seed=7), start(0.0, 0.0, 0.0)
    gm = GlobalMap(["a", "b"])
    gm.set_points("a", w.landmarks(A))
    gm.set_points("b", other.landmarks(A))
    assert fly(other, gm, "b", A) == []
    assert list(gm.placed()) == ["a"] and set(gm.cloud()[1]) == {0.0}


def test_third_drone_connected_through_the_second():
    w1, w2 = World(), World(seed=3)
    S = {"a": start(0, 0, 0), "b": start(0.2, 0.5, 30), "c": start(-0.5, 0.4, -50)}
    gm = GlobalMap(["a", "b", "c"])
    gm.set_points("a", w1.landmarks(S["a"]))
    far = w2.landmarks(S["b"])
    near = w1.landmarks(S["b"])
    gm.set_points("b", Landmarks(np.vstack([near.xyz, far.xyz]), np.vstack([near.des, far.des]),
                                 np.append(near.n_obs, far.n_obs)))
    fly(w1, gm, "b", S["b"])
    fly(w2, gm, "c", S["c"])            # c only sees what b has and a has not
    assert set(gm.alignments()) == {("a", "b"), ("b", "c")}
    p = gm.placed()["c"]
    assert np.linalg.norm(p.t - S["c"].t) < 0.08 and abs(math.degrees(rot_to_rpy(p.R.T @ S["c"].R)[2])) < 1


def test_tilted_match_is_rejected():
    w, A = World(), start(0, 0, 0)
    f, T = w.keyframe(A, Pose(np.eye(3), [0.5, 0, 1.0]))
    tilted = Pose(rot_from_rpy(math.radians(15), 0, 0), np.zeros(3)) @ T
    assert see_same_place(w.landmarks(A), f, T) is not None
    assert see_same_place(w.landmarks(A), f, tilted) is None


def test_align_ignores_wrong_samples():
    rng, good = np.random.default_rng(1), []
    R, t = rot_from_rpy(0, 0, 0.5), np.array([1.0, 2.0, 0.1])
    for _ in range(8):
        b = rng.uniform(-2, 2, 3)
        good.append(Sample(R @ b + t + rng.normal(0, 0.03, 3), b, 0.5 + rng.normal(0, 0.02), 50))
    bad = [Sample(rng.uniform(-5, 5, 3), rng.uniform(-5, 5, 3), rng.uniform(-3, 3), 50) for _ in range(5)]
    a = align(bad + good)
    assert a.n == 8 and a.n_total == 13 and np.linalg.norm(a.a_b.t - t) < 0.06 and a.a_b.s == 1.0
    assert align(good[:2]) is None and align(bad) is None


def test_same_point_twice_in_the_map_still_matches():
    p = lm(np.random.default_rng(0).uniform(0, 5, (50, 3)))
    twice = Landmarks(np.vstack([p.xyz, p.xyz + 0.05]), np.vstack([p.des, p.des]), np.tile(p.n_obs, 2))
    assert len(match(Features(np.zeros((50, 2)), p.des), twice)) == 50
    far = Landmarks(np.vstack([p.xyz, p.xyz + 3.0]), np.vstack([p.des, p.des]), np.tile(p.n_obs, 2))
    assert len(match(Features(np.zeros((50, 2)), p.des), far)) == 0      # ambiguous

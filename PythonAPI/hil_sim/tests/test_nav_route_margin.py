"""Route corner margin of the drone navigation brain (GeoRoute margin, train.py --route-margin, 2026-11-25).

1. Default margin (1 m): the corners are exactly the old rule's, NavEnv observations are unchanged.
2. Margin 8 m on OitaKosen: every corner is 8 m (square measure) outside every zone; the margin
   is a NavEnv property (settable through env_method) and a GeoRoute setter clears the cache.
3. Zones closer than 2 x margin: the offset across the gap is cut to half the gap (never below
   1 m), corners stay outside every zone, and paths through the gap are used;
   overlapping zones drop the corners inside the other zone and a legal path still exists.
4. The CARLA bridge takes the training's margin from the checkpoint JSON (none = 1 m).
5. nav_detour_check.py is seeded: the same CARLA trip twice gives the same flight; the open-sky
   drops obey training's rule (open sky within 2 m, outside every zone).
No CARLA server needed (5 loads the nav checkpoint if one exists).

航法ブレインの経路の角の余白の試験：既定 1 m は従来と同一、8 m で全ての角が区域から 8 m 外、
近接した区域では隙間方向の余白を隙間の半分に縮めて区域外・通行可能、ブリッジは JSON から学習時の値を読む、
nav_detour_check は乱数固定で再現可能。
"""
import json
import math
import os
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
HIL = os.path.dirname(HERE)
sys.path.insert(0, HIL)

from rl_delivery.env_nav import NavEnv, GeoRoute, nofly_zones, open_sky, open_sky_drop, Heights  # noqa: E402


def _old_corners(nofly, g=1.0):
    R = GeoRoute(nofly)
    out = []
    for r in nofly:
        for x, y in ((r["x0"] - g, r["y0"] - g), (r["x1"] + g, r["y0"] - g),
                     (r["x0"] - g, r["y1"] + g), (r["x1"] + g, r["y1"] + g)):
            if not R.in_nofly((x, y), g - 1.5):
                out.append((x, y))
    return out


def _clear(p, nofly):
    return min(GeoRoute._clearance(p, r) for r in nofly)


def test_default_unchanged():
    nf = nofly_zones("OitaKosen")
    assert [c for c, _ in GeoRoute(nf).corners()] == _old_corners(nf), "default corners changed"
    assert GeoRoute(nf).margin == 1.0 == GeoRoute.MARGIN
    a = NavEnv("OitaKosen", seed=5, goal_route=True)
    b = NavEnv("OitaKosen", seed=5, goal_route=True, route_margin=1.0)
    a.curriculum_dist = b.curriculum_dist = 900.0
    a.detour_share = b.detour_share = 1.0
    for s in range(3):
        oa, _ = a.reset(seed=s)
        ob, _ = b.reset(seed=s)
        assert np.array_equal(oa, ob)
        for _ in range(40):
            act = np.array([0.1, 0.2, 0.3, 0.0], np.float32)
            oa = a.step(act)[0]
            ob = b.step(act)[0]
            assert np.array_equal(oa, ob)
    print("PASS: default margin 1 m = the old corners and observations")


def test_margin_8_real_zones():
    nf = nofly_zones("OitaKosen")
    R = GeoRoute(nf, margin=8.0)
    cs = R.corners()
    assert len(cs) == 4 * len(nf), cs
    for c, g in cs:
        assert g == (8.0, 8.0) and _clear(c, nf) >= 8.0 - 1e-9, (c, g)
    env = NavEnv("OitaKosen", seed=2, goal_route=True)
    assert env.route_margin == 1.0
    env.__setattr__("route_margin", 8.0)              # as train.py's env_method("__setattr__") / 学習側と同じ
    assert env.route.margin == 8.0
    goal = (261.12, -91.75, 30.0)
    p = (60.0, -480.0, 60.0)
    l8 = env.route.length(goal, p)
    env.route_margin = 1.0                            # setter clears the cached graph / キャッシュを消す
    l1 = env.route.length(goal, p)
    assert l8 > l1 > math.dist(goal[:2], p[:2]), (l8, l1)
    env.route_margin = 8.0
    gp, h = env.route.goal_vec(goal, p)
    c = env.route._geo[1][env.route.corner]
    assert _clear(c, nf) >= 8.0 - 1e-9 and abs(h - l8) < 1e-6, (c, h, l8)
    for bad in (0.0, -1.0):
        try:
            GeoRoute(nf, margin=bad)
            raise AssertionError("margin %s accepted" % bad)
        except ValueError:
            pass
    print("PASS: margin 8 m: corners 8 m outside both zones, path %.0f m (1 m: %.0f m)" % (l8, l1))


def test_close_zones_shrink():
    # two zones 4 m apart (x 100..104): margin 10 would put the gap corners inside the other zone
    A = {"x0": 0.0, "x1": 100.0, "y0": 0.0, "y1": 50.0}
    B = {"x0": 104.0, "x1": 200.0, "y0": 0.0, "y1": 50.0}
    R = GeoRoute([A, B], margin=10.0)
    cs = R.corners()
    assert len(cs) == 8
    for c, g in cs:
        assert _clear(c, [A, B]) > 0.0, ("corner inside a zone", c)
    gap = [(c, g) for c, g in cs if abs(c[0] - 102.0) < 1e-9]
    # on the gap's centre line (2 m from both zones), still 10 m out along y / 隙間の中心線上
    assert len(gap) == 4 and all(g == (2.0, 10.0) for _, g in gap), gap
    outer = [(c, g) for c, g in cs if (c, g) not in gap]
    assert len(outer) == 4 and all(g == (10.0, 10.0) for _, g in outer), outer
    # a trip across the gap: the legal path goes through it (much shorter than round either zone)
    a, goal = (102.0, -30.0, 50.0), (102.0, 80.0, 50.0)
    L = R.length(goal, a)
    assert L < 120.0, L                               # through the 4 m gap (110 m straight) / 隙間を通る
    gp, h = R.goal_vec(goal, a)
    assert np.isfinite(gp).all() and abs(h - L) < 1e-6
    # the straight line through the gap is legal (zones tested 0.2 m inside): no corner needed
    assert R.corner == -1
    # from the side: the path uses a gap corner / 横からは隙間の角を使う
    a2, goal2 = (60.0, -20.0, 50.0), (150.0, 70.0, 50.0)
    R.goal_vec(goal2, a2)
    c = R._geo[1][R.corner]
    assert abs(c[0] - 102.0) < 1e-9 and _clear(c, [A, B]) > 0.0, c      # turns through the gap / 隙間で曲がる
    L2g = R.length(goal2, a2)
    assert L2g < 200.0, L2g                           # round either zone: > 280 m / 外回りは 280 m 超
    # overlapping zones: corners inside the other zone are dropped, a legal path remains
    C = {"x0": 95.0, "x1": 200.0, "y0": 20.0, "y1": 80.0}
    R2 = GeoRoute([A, C], margin=10.0)
    cs2 = R2.corners()
    assert all(_clear(c, [A, C]) > 0.0 for c, _ in cs2), cs2
    L2 = R2.length((150.0, -40.0, 0.0), (50.0, 100.0, 0.0))
    assert np.isfinite(L2) and L2 > math.dist((150.0, -40.0), (50.0, 100.0))
    # a gap narrower than 2 x MIN_MARGIN keeps the 1 m floor, still outside both zones
    D = {"x0": 101.5, "x1": 200.0, "y0": 0.0, "y1": 50.0}
    for c, g in GeoRoute([A, D], margin=10.0).corners():
        assert min(g) >= GeoRoute.MIN_MARGIN and _clear(c, [A, D]) > 0.0, (c, g)
    print("PASS: zones closer than 2 x margin: gap corners on its centre line (%s), outside every zone, "
          "paths through the gap %.0f m / %.0f m" % (gap[0][1], L, L2g))


def test_bridge_reads_checkpoint_margin():
    from delivery.rl_bridge import checkpoint_route_margin
    d = tempfile.mkdtemp()
    p = os.path.join(d, "step_000000001.zip")
    assert checkpoint_route_margin(p) == 1.0                   # no JSON: old brains / JSON 無し
    with open(p[:-4] + ".json", "w") as f:
        json.dump({"goal_route": True}, f)
    assert checkpoint_route_margin(p) == 1.0                   # no key: 1 m / キー無し
    with open(p[:-4] + ".json", "w") as f:
        json.dump({"goal_route": True, "route_margin": 8.0}, f)
    assert checkpoint_route_margin(p) == 8.0
    from delivery.rl_bridge import RLNavFlight
    from rl_delivery.env_flight import load_map
    H, m = Heights("OitaKosen"), load_map("OitaKosen")
    nf = nofly_zones("OitaKosen", m)
    fl = RLNavFlight(None, H, m, lambda: (60.0, -480.0, 40.0), (261.12, -91.75, 30.0), nofly=nf, route=True,
                     route_margin=8.0)
    env = NavEnv("OitaKosen", seed=1, goal_route=True, route_margin=8.0)
    for q in [np.array([60.0, -480.0, 40.0]), np.array([150.0, -420.0, 60.0]), np.array([320.0, -300.0, 60.0])]:
        a = fl.route.goal_vec(fl.drop_goal, q)
        b = env.route.goal_vec(fl.drop_goal, q)
        assert np.array_equal(a[0], b[0]) and a[1] == b[1], "bridge and env differ at margin 8"
    print("PASS: bridge margin from the checkpoint JSON (none = 1 m); bridge = env at 8 m")


def test_check_seeded_and_open_sky():
    ck = os.path.join(HIL, "rl_delivery", "checkpoints", "nav", "step_070498324.zip")
    if not os.path.exists(ck):
        print("SKIP: no 70.5 M nav checkpoint")
        return
    sys.path.insert(0, os.path.join(HIL, "rl_delivery", "research"))
    import nav_detour_check as C
    from delivery.rl_bridge import NavBridge
    nav = NavBridge(ck, map_name="OitaKosen", wind_level=1.0, route=True, route_margin=8.0)
    assert nav.route_margin == 8.0
    trips = C.TRIPS[:1]
    d1, d2 = [], []
    c1 = C.carla_trips(nav, 1.0, trips, reps=2, detail=d1)
    nav.rng = np.random.default_rng(12345)               # whatever came before must not matter / 前の状態に依存しない
    c2 = C.carla_trips(nav, 1.0, trips, reps=2, detail=d2)
    assert c1 == c2 and d1 == d2, (d1, d2)
    sky, info = C.open_sky_trips(nav)
    for (start, new), rec in zip(sky, info):
        if rec["moved_m"] is not None:
            assert open_sky(nav.heights, new, 2.0) and _clear(new, nav.nofly) > 0.0, rec
    moved = sum(1 for r in info if r["moved_m"])
    p1 = C.practice(nav.model, 1.0, 1.0, True, 8.0, n=2)
    p2 = C.practice(nav.model, 1.0, 1.0, True, 8.0, n=2)
    assert p1 == p2
    print("PASS: check seeded (same flights twice: %s), %d of %d CARLA drops moved to open sky"
          % (d1, moved, len(info)))


if __name__ == "__main__":
    test_default_unchanged()
    test_margin_8_real_zones()
    test_close_zones_shrink()
    test_bridge_reads_checkpoint_margin()
    test_check_seeded_and_open_sky()
    print("ALL PASS")

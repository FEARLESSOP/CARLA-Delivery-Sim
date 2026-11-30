"""Route-aware goal input of the drone navigation brain (env_nav goal_route, 2026-11-24).

1. Legal straight trip: with goal_route on, every observation equals the old one exactly.
2. Crossing trip: the goal points at the shortest legal path's next corner (or a point of the
   path just past it), outside every no-fly zone, and the line to it crosses no zone; the
   distance term is the legal path length; the observation size is unchanged (54).
3. Zones: practice (NavEnv) and CARLA (rl_bridge) use the delivery sim's own OitaKosen zones
   (data/delivery_zones.json); the bridge's route goal equals the env's; default off.
No CARLA server needed.

航法ブレインの迂回目標（goal_route）の試験：直線が合法なら観測は完全に同じ、横断する飛行では
目標が区域外の角を指す、学習と CARLA で同じ区域・同じ目標。
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from rl_delivery.env_nav import NavEnv, ScriptedPilot, GeoRoute, nofly_zones, rot  # noqa: E402


def _in_any(route, p):
    return route.in_nofly(p)


def test_straight_trip_unchanged():
    old = NavEnv("OitaKosen", seed=1)
    new = NavEnv("OitaKosen", seed=1, goal_route=True)
    checked = 0
    for s in range(40):
        o1, _ = old.reset(seed=s)
        o2, _ = new.reset(seed=s)
        if old._crosses_nofly(old.drone.p, old.drop_goal) or old._crosses_nofly(old.drop_goal, old.meet_goal):
            continue
        assert np.array_equal(o1, o2), "reset observation differs on a legal straight trip"
        pilot = ScriptedPilot(old)
        for _ in range(600):
            a = pilot.act(o1)
            o1, r1, t1, _x, _i = old.step(a)
            o2, r2, t2, _x, _i = new.step(a)
            if new.route.corner in (None, -1):
                assert np.array_equal(o1, o2), "observation differs while the straight line is legal"
            assert r1 == r2 and t1 == t2
            if t1:
                break
        checked += 1
        if checked >= 3:
            break
    assert checked >= 3, "no legal straight trips found"
    print("PASS: legal straight trips: observation identical (%d trips)" % checked)


def test_crossing_trip_points_at_corner():
    env = NavEnv("OitaKosen", seed=2, goal_route=True)
    env.curriculum_dist = 900.0
    env.detour_share = 1.0
    found = 0
    for s in range(30):
        obs, _ = env.reset(seed=500 + s)
        p, g = env.drone.p.copy(), env.goal
        if not env._crosses_nofly(p, g):
            continue
        assert obs.shape == (54,)
        R = GeoRoute(env.nofly)
        gp, h = R.goal_vec(g, p)
        assert R.corner is not None and R.corner >= 0, "crossing trip but no corner chosen"
        corner = R._geo[1][R.corner]
        assert not _in_any(R, corner), "corner inside a no-fly zone"
        straight = float(np.linalg.norm((g - p)[:2]))
        assert h >= straight - 1e-6 and abs(h - R.length(g, p)) < 1e-6
        # the aim point: along gp from p, at the corner's distance (or less), outside every zone
        u = gp[:2] / np.linalg.norm(gp[:2])
        d_aim = math.dist(p[:2], corner) if math.dist(p[:2], corner) >= R.LOOK else 0.0   # closer: a path point
        for t in np.linspace(0.0, d_aim, 60):
            assert not _in_any(R, (p[0] + u[0] * t, p[1] + u[1] * t)), "goal direction passes through a zone"
        if math.dist(p[:2], corner) >= R.LOOK:
            v = np.array(corner) - p[:2]
            assert abs(math.atan2(u[1], u[0]) - math.atan2(v[1], v[0])) < 1e-9, "goal does not point at the corner"
        assert abs(gp[2] - (g[2] - p[2])) < 1e-9 and abs(np.linalg.norm(gp[:2]) - h) < 1e-6
        # the observation (noisy GPS) carries the same direction and the legal length
        ob = rot(env.drone.yaw, gp) / 100.0
        ang_obs = math.atan2(obs[1], obs[0])
        ang_ref = math.atan2(ob[1], ob[0])
        assert abs((ang_obs - ang_ref + math.pi) % (2 * math.pi) - math.pi) < math.radians(3.0)
        assert abs(obs[11] - min(h, 1000.0) / 1000.0) < 0.003
        found += 1
        if found >= 4:
            break
    assert found >= 4, "too few crossing trips"
    print("PASS: crossing trips: goal points at a corner outside every zone (%d trips)" % found)


def test_zones_and_bridge_parity():
    from delivery import zones as zonelib
    from delivery.rl_bridge import RLNavFlight
    from rl_delivery.env_flight import load_map
    from rl_delivery.env_nav import Heights
    sim = zonelib.Zones(zonelib.load("OitaKosen")).nofly
    env = NavEnv("OitaKosen", seed=3, goal_route=True)
    assert sim and [dict(r) for r in sim] == env.nofly == nofly_zones("OitaKosen"), "zones differ from the sim's"
    m = load_map("OitaKosen")
    H = Heights("OitaKosen")
    start = (60.0, -480.0, 40.0)
    drop = (261.12, -91.75, 30.0)
    off = RLNavFlight(None, H, m, lambda: start, drop, nofly=env.nofly)
    assert off.route is None, "route goal must be off by default"
    fl = RLNavFlight(None, H, m, lambda: start, drop, nofly=env.nofly, route=True)
    assert fl.nofly == env.nofly
    R = GeoRoute(env.nofly)
    for p in [np.array(start), np.array([150.0, -420.0, 60.0]), np.array([320.0, -300.0, 60.0])]:
        a = fl.route.goal_vec(fl.drop_goal, p)
        b = R.goal_vec(fl.drop_goal, p)
        assert np.array_equal(a[0], b[0]) and a[1] == b[1], "bridge and env route goals differ"
    o = fl._obs()
    assert o.shape == (54,) and not np.isnan(o).any()
    print("PASS: OitaKosen zones = delivery sim's (%d); bridge route goal = env's; default off" % len(sim))


if __name__ == "__main__":
    test_straight_trip_unchanged()
    test_crossing_trip_points_at_corner()
    test_zones_and_bridge_parity()
    print("ALL PASS")

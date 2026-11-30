"""Nav brain before / after the no-fly detour training (2026-11-18): the 30 real CARLA
trips flown as LastMile missions (delivery/rl_bridge.py RLMission), 32 practice trips
that cross a no-fly zone and 32 normal practice trips, for each checkpoint given.

  ../../carla-venv/bin/python rl_delivery/research/nav_detour_check.py OLD.zip NEW.zip
  ... nav_detour_check.py --route NEW.zip      # brain trained with --goal-route (2026-11-24): practice
                                              # and CARLA trips see the route goal -> nav_detour_check_route.json
  ... nav_detour_check.py --route --route-margin 8 NEW.zip [--winds 0,1] [--out FILE.json]

2026-11-25 (fair and repeatable):
- seeded: every CARLA trip gets its own rng (seed = 100 * (trip - 1) + rep, the same seeds as
  research/nav_carla_fail.py), practice trips reset with seeds 500 + k as before, so a rerun gives
  the same counts;
- every set (crossing, normal, CARLA trips) is flown at EACH wind of --winds (default 0 and 1.0),
  under "wind_<w>" keys; the old keys stay for comparison (carla_trips_30 = CARLA trips at wind 1.0,
  detour_32 / normal_32 = practice at wind 0, as before);
- carla_trips_30_opensky: the same CARLA trips with each drop / hover point moved to obey
  training's open-sky-within-2 m rule (env_nav.open_sky_drop; the trips' moves are in "drops");
- --route-margin M: GeoRoute corner margin for practice AND CARLA trips (default: the one in the
  checkpoint JSON, i.e. the training's, else 1 m).
Output: nav_detour_check[_route][_m<M>].json beside this script, or --out.

飛行禁止区域の迂回訓練の前後比較（CARLA の実経路 30 本・迂回練習 32 本・通常 32 本）。
2026-11-25：乱数を固定（再現可能）、全セットを同じ風（既定 0 と 1.0）で飛ばす、投下点に学習と同じ
上空確認（2 m）を適用した CARLA 試行も追加、--route-margin で角の余白を指定（既定は学習時の値）。
"""
import argparse
import json
import os
import sys
from collections import Counter

import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))
import warnings; warnings.filterwarnings("ignore")  # noqa: E702

TRIPS = [((57.54, -488.5, 38.79), (261.12, -91.75)), ((57.54, -488.5, 38.79), (156.37, -235.12)),
         ((57.54, -488.5, 38.79), (125.54, -253.63)), ((404.32, 100.89, 58.83), (460.02, 223.2)),
         ((-435.98, 473.49, 84.89), (-473.35, 408.89)), ((-435.98, 473.49, 84.89), (-218.7, 566.01))]
REPS = 5


def trip_seed(ti, rep):
    """Seed of CARLA trip ti (0-based), repetition rep (nav_carla_fail.py's set 0). / 試行の乱数種"""
    return 100 * ti + rep


def open_sky_trips(nav, trips=TRIPS):
    """TRIPS with every drop moved to obey training's open-sky-within-2 m rule (towards the start,
    then rings round it), and a record of each move. / 投下点を学習と同じ上空確認に合わせる"""
    from rl_delivery.env_nav import open_sky_drop, open_sky, DROP_OPEN_R
    out, info = [], []
    for start, drop in trips:
        new, moved = open_sky_drop(nav.heights, drop, start, nav.nofly)
        rec = {"drop": list(drop), "open_before": open_sky(nav.heights, drop, DROP_OPEN_R)}
        if new is None:                      # nothing open within 12 m: keep it (reported) / 見つからなければそのまま
            new, moved = tuple(drop), None
        rec.update({"new": [round(new[0], 2), round(new[1], 2)],
                    "moved_m": None if moved is None else round(moved, 2)})
        out.append((start, new))
        info.append(rec)
    return out, info


def carla_trips(nav, wind, trips=TRIPS, reps=REPS, detail=None):
    """The CARLA trips as LastMile missions (RLMission), seeded, at ``wind``. / CARLA 試行"""
    c = Counter()
    nav.wind_level = float(wind)
    for ti, (start, drop_xy) in enumerate(trips):
        for rep in range(reps):
            nav.rng = np.random.default_rng(trip_seed(ti, rep))
            g = float(nav.heights.ground_at(*drop_xy)); mz = max(start[2] + 25.0, 70.0)
            f = nav.create_mission(start, (drop_xy[0], drop_xy[1], g), mz, start, mz, battery=100.0, drain=0.0667)
            t, res = 0.0, "timeout"
            while t < 900:
                evs = f.update(0.05); t += 0.05
                cr = [e for e in evs if e[0] == "crashed"]
                if cr: res = "crash_" + cr[0][1]; break
                if any(e[0] == "landed" for e in evs): res = "completed"; break
                if f.holding and f.land_fn is None: f.clear(lambda s=start: s)
            c[res] += 1
            if detail is not None:           # (trip, rep, result, final position, time) for tests / 試験用
                detail.append((ti, rep, res, tuple(round(float(v), 6) for v in f.pos), round(t, 2)))
    return dict(c)


def practice(model, share, wind, route, margin, n=32):
    """n practice trips (env_nav), seeds 500 + k, at ``wind``. / 練習飛行"""
    from rl_delivery.env_nav import NavEnv
    env = NavEnv("OitaKosen", wind_level=float(wind), seed=99, goal_route=route, route_margin=margin)
    env.curriculum_dist = 900.0
    env.detour_share = share
    c = Counter()
    for k in range(n):
        obs, _ = env.reset(seed=500 + k)
        st, start = None, np.ones((1,), bool)
        while True:
            a, st = model.predict(obs, state=st, episode_start=start, deterministic=True); start = np.zeros((1,), bool)
            obs, r, term, trunc, info = env.step(a)
            if term or trunc: break
        s = env.stats
        c["completed" if s["reached"] else ("delivered_only" if s["delivered"] else "crash_%s" % (s["crash"] or "?"))] += 1
    return dict(c)


def wkey(w):
    return "wind_%g" % float(w)


def check(ck, route, margin, winds, sets=("detour", "normal", "carla", "carla_opensky")):
    from delivery.rl_bridge import NavBridge
    nav = NavBridge(ck, map_name="OitaKosen", wind_level=1.0, route=route, route_margin=margin)
    m = nav.route_margin                     # the resolved margin (flag, else the checkpoint's) / 実際の余白
    sky, drops = open_sky_trips(nav)
    res = {"route": route, "route_margin": m, "seeded": True, "drops": drops}
    for w in winds:
        r = {}
        if "detour" in sets:
            r["detour_32"] = practice(nav.model, 1.0, w, route, m)
        if "normal" in sets:
            r["normal_32"] = practice(nav.model, 0.0, w, route, m)
        if "carla" in sets:
            r["carla_trips_30"] = carla_trips(nav, w)
        if "carla_opensky" in sets:
            r["carla_trips_30_opensky"] = carla_trips(nav, w, sky)
        res[wkey(w)] = r
        print(os.path.basename(ck), "margin %g" % m, wkey(w), json.dumps(r), flush=True)
    # old keys (2026-11-18 .. 11-24 files): CARLA trips at wind 1.0, practice at wind 0 / 旧キー
    if wkey(1.0) in res and "carla_trips_30" in res[wkey(1.0)]:
        res["carla_trips_30"] = res[wkey(1.0)]["carla_trips_30"]
    for k in ("detour_32", "normal_32"):
        if wkey(0.0) in res and k in res[wkey(0.0)]:
            res[k] = res[wkey(0.0)][k]
    return res


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("checkpoints", nargs="+")
    ap.add_argument("--route", action="store_true", help="route goal input (env goal_route / NavBridge route) / 迂回目標")
    ap.add_argument("--route-margin", type=float, default=None,
                    help="GeoRoute corner margin [m] (default: the checkpoint's, else 1) / 角の余白")
    ap.add_argument("--winds", default="0,1", help="comma-separated wind levels, every set flown at each / 風")
    ap.add_argument("--sets", default="detour,normal,carla,carla_opensky", help="which sets to fly / 飛ばすセット")
    ap.add_argument("--out", default="", help="output JSON (default beside this script) / 出力")
    a = ap.parse_args(argv)
    winds = [float(w) for w in a.winds.split(",") if w.strip()]
    sets = tuple(s.strip() for s in a.sets.split(",") if s.strip())
    out = {os.path.basename(ck): check(ck, a.route, a.route_margin, winds, sets) for ck in a.checkpoints}
    path = a.out or os.path.join(os.path.dirname(os.path.abspath(__file__)), "nav_detour_check%s%s.json" % (
        "_route" if a.route else "", "" if a.route_margin is None else "_m%g" % a.route_margin))
    with open(path, "w") as f:
        json.dump(out, f, indent=1)
    print("wrote", path, flush=True)
    return out


if __name__ == "__main__":
    main()

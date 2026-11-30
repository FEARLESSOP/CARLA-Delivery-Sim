"""Why the nav brain fails the "CARLA trips" of nav_detour_check.py (diagnosis, 2026-11-25).
Read-only: no training code or checkpoint is changed.

Replays the 30 CARLA trips exactly as nav_detour_check.carla_trips() flies them (NavBridge /
RLMission with the route goal, scripted vertical take-off, scripted hold and landing), but with a
SEEDED rng per trip (the check itself uses an unseeded rng, so its runs cannot be repeated), logs
every step (position, height, route corner / aim direction, rays, action, zone distance, wind)
and classifies each failure. Also logs the 32 practice crossing trips (env_nav, as the check) for
the input comparison. Writes rl_delivery/results/nav_carla_fail/: trip*.png (top-down plots of
failed trips), steps/steps_*.json.gz (per-step logs), summary<tag>.json. Findings: README.md there.

  ../../carla-venv/bin/python rl_delivery/research/nav_carla_fail.py CKPT.zip [--wind 1.0] [--seeds 1]
        [--tag _x] [--no-plots] [--no-practice] [--no-carla --practice-wind 1.0]

CARLA 試行で航法脳が失敗する原因の診断（読み取りのみ。学習コード・チェックポイントは変更しない）。
"""
import argparse
import gzip
import json
import math
import os
import sys
from collections import Counter

import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))
import warnings; warnings.filterwarnings("ignore")  # noqa: E702

from rl_delivery import env_nav
from rl_delivery.env_nav import NavEnv, GeoRoute, RANGE
from rl_delivery.wind import Wind
from delivery import rl_bridge
from delivery.rl_bridge import NavBridge

TRIPS = [((57.54, -488.5, 38.79), (261.12, -91.75)), ((57.54, -488.5, 38.79), (156.37, -235.12)),
         ((57.54, -488.5, 38.79), (125.54, -253.63)), ((404.32, 100.89, 58.83), (460.02, 223.2)),
         ((-435.98, 473.49, 84.89), (-473.35, 408.89)), ((-435.98, 473.49, 84.89), (-218.7, 566.01))]
OUT = os.path.join(os.path.dirname(__file__), "..", "results", "nav_carla_fail")

# -- hooks: remember the last route answer and wind sample on the instance / 最後の値を記録
_gv = GeoRoute.goal_vec


def _goal_vec(self, goal, p):
    gp, h = _gv(self, goal, p)
    self._last = (np.array(gp, float), float(h), self.corner, np.array(p, float))
    return gp, h


GeoRoute.goal_vec = _goal_vec
_wat = Wind.at


def _wind_at(self, x, y, agl):
    w = _wat(self, x, y, agl)
    self._last = np.array(w, float)
    return w


Wind.at = _wind_at


def zone_dist(nofly, x, y):
    """Signed distance to the nearest no-fly zone (negative inside). / 最寄り区域までの符号付き距離"""
    best = 1e9
    for r in nofly:
        dx = max(r["x0"] - x, 0.0, x - r["x1"])
        dy = max(r["y0"] - y, 0.0, y - r["y1"])
        if dx == 0.0 and dy == 0.0:
            d = -min(x - r["x0"], r["x1"] - x, y - r["y0"], r["y1"] - y)
        else:
            d = math.hypot(dx, dy)
        best = min(best, d)
    return best


def building_at(m, x, y):
    """The map building whose footprint holds (x, y), else None. / その点の建物"""
    for b in m["buildings"]:
        c, s = math.cos(math.radians(b["yaw"])), math.sin(math.radians(b["yaw"]))
        dx, dy = x - b["x"], y - b["y"]
        u, v = c * dx + s * dy, -s * dx + c * dy
        if abs(u) <= b["len"] / 2 + 1.0 and abs(v) <= b["wid"] / 2 + 1.0:
            return b
    return None


def open_sky(H, p, r):
    xs = np.arange(-r, r + 0.1, 2.0)
    X, Y = np.meshgrid(p[0] + xs, p[1] + xs)
    return bool((H.top_at(X, Y) - H.ground_at(X, Y) < 1.5).all())


def fly(nav, start, drop_xy, seed, log=True):
    """One CARLA trip as nav_detour_check.carla_trips, with a seeded rng and a step log."""
    nav.rng = np.random.default_rng(seed)
    g = float(nav.heights.ground_at(*drop_xy))
    mz = max(start[2] + 25.0, 70.0)
    f = nav.create_mission(start, (drop_xy[0], drop_xy[1], g), mz, start, mz, battery=100.0, drain=0.0667)
    leg, H = f.leg, nav.heights
    steps, t, res, hand = [], 0.0, "timeout", None
    while t < 900:
        mode = "climb" if f.climbing else ("rl" if f.rl else "scripted")
        evs = f.update(0.05)
        t += 0.05
        if mode == "climb" and not f.climbing:
            hand = {"t": round(t, 2), "z": float(f.clear_z), "agl": float(f.clear_z - H.ground_at(*start[:2]))}
        if log:
            p = np.array(f.pos, float) if mode != "rl" else leg.drone.p.copy()
            rec = {"t": round(t, 2), "mode": mode, "phase": leg.phase, "state": f.state,
                   "p": p.round(2).tolist(),
                   "agl": round(float(p[2] - H.ground_at(p[0], p[1])), 2),
                   "top": round(float(H.top_at(p[0], p[1])), 2),
                   "zd": round(zone_dist(nav.nofly, p[0], p[1]), 2)}
            if mode == "rl":
                d = leg.drone
                rec["v"] = d.v.round(2).tolist()
                rec["goal"] = leg.goal.round(2).tolist()
                rec["act"] = np.round(leg.last_act, 3).tolist()
                last = getattr(leg.route, "_last", None) if leg.route is not None else None
                if last is not None:
                    gp, h, corner, q = last
                    rec["gp"] = gp.round(2).tolist()
                    rec["route_len"] = round(h, 1)
                    rec["corner"] = corner
                    if corner is not None and corner >= 0:
                        rec["corner_xy"] = [round(v, 1) for v in leg.route._geo[1][corner]]
                rng = leg._ranges(d.p)
                rec["ray_min"] = round(float(rng.min()), 1)
                rec["ray_dir"] = round(math.degrees(float(np.arctan2(*leg.ray_dirs[int(rng.argmin())][::-1]))), 0)
                rec["ray_low_min"] = round(float(leg._ranges(d.p, -5.0).min()), 1)
                w = getattr(leg.wind, "_last", None)
                if w is not None:
                    rec["wind"] = w.round(2).tolist()
            steps.append(rec)
        cr = [e for e in evs if e[0] == "crashed"]
        if cr:
            res = "crash_" + cr[0][1]
            break
        if any(e[0] == "landed" for e in evs):
            res = "completed"
            break
        if f.holding and f.land_fn is None:
            f.clear(lambda s=start: s)
    return res, steps, hand, f


def classify(nav, m, start, drop_xy, res, steps, hand):
    """Cause of one failure from its step log. / 失敗原因の分類"""
    H, nf = nav.heights, nav.nofly
    ev = {}
    rl = [s for s in steps if s["mode"] == "rl"]
    last = rl[-1] if rl else steps[-1]
    p = last["p"]
    ev["crash_p"] = p
    ev["phase"] = last["phase"]
    ev["t"] = last["t"]
    gd = float(H.ground_at(*drop_xy))
    ev["drop_zone_d"] = round(zone_dist(nf, *drop_xy), 1)
    ev["start_zone_d"] = round(zone_dist(nf, *start[:2]), 1)
    ev["drop_obstacle_above_goal"] = round(float(H.top_at(*drop_xy)) - (gd + 7.0), 1)
    ev["drop_open_sky_2m"] = open_sky(H, drop_xy, 2.0)
    ev["scripted_in_zone"] = sum(1 for s in steps if s["mode"] != "rl" and s["zd"] < 0)
    if res == "crash_nofly":
        # (a) end point inside / near: training keeps drops 15 m, starts 20 m off zones
        if ev["drop_zone_d"] < 15.0 and math.dist(p[:2], drop_xy) < 30.0:
            cause = "a_drop_near_zone"
        elif ev["start_zone_d"] < 20.0 and math.dist(p[:2], start[:2]) < 30.0:
            cause = "a_start_near_zone"
        else:
            # route direction vs flight direction over the last 3 s; wind toward the zone
            tail = rl[-60:]
            angs, wtow, corners = [], [], set()
            for s in tail:
                if "gp" in s and "v" in s:
                    a = math.atan2(s["gp"][1], s["gp"][0])
                    b = math.atan2(s["v"][1], s["v"][0])
                    angs.append(abs((a - b + math.pi) % (2 * math.pi) - math.pi))
                corners.add(s.get("corner"))
            ev["mean_angle_v_vs_route_deg_3s"] = round(math.degrees(float(np.mean(angs))), 0) if angs else None
            ev["corners_3s"] = sorted(c for c in corners if c is not None)
            ev["min_zd_before"] = min(s["zd"] for s in rl[:-1]) if len(rl) > 1 else None
            ev["speed"] = round(float(np.linalg.norm(last.get("v", [0, 0, 0])[:2])), 1)
            ev["wind"] = last.get("wind")
            # route aim at the crash: is the aimed segment legal? / 狙い方向は合法か
            gp = last.get("gp")
            ok = None
            if gp is not None:
                n = math.hypot(gp[0], gp[1]) + 1e-9
                tgt = (p[0] + gp[0] / n * 10.0, p[1] + gp[1] / n * 10.0)
                ok = not any(GeoRoute.seg_hits_rect(rl[-2]["p"] if len(rl) > 1 else p, tgt, r, -0.2) for r in nf)
            ev["aim_legal"] = ok
            cause = "c_route_aim_through_zone" if ok is False else "d_brain_left_route"
    elif res == "crash_obstacle" or res == "crash_ground":
        b = building_at(m, p[0], p[1])
        top, gnd = float(H.top_at(p[0], p[1])), float(H.ground_at(p[0], p[1]))
        ev["hit"] = ("building %s (h %.1f m)" % (b["id"], b["h"])) if b else ("tree/pole/canopy %.1f m tall" % (top - gnd))
        ev["z"] = p[2]
        ev["obstacle_top"] = round(top, 1)
        ev["agl"] = last["agl"]
        ev["rays_min_last1s"] = min(s.get("ray_min", RANGE) for s in rl[-20:])
        ev["rays_low_min_last1s"] = min(s.get("ray_low_min", RANGE) for s in rl[-20:])
        ev["dist_drop"] = round(math.dist(p[:2], drop_xy), 1)
        ev["dist_meet"] = round(math.dist(p[:2], start[:2]), 1)
        ev["vz"] = last.get("v", [0, 0, 0])[2]
        ev["goal_z_minus_top"] = round(last["goal"][2] - top, 1) if "goal" in last else None
        if last["phase"] == 0 and ev["dist_drop"] < 15.0 and ev["drop_obstacle_above_goal"] > -1.0:
            cause = "a_drop_hover_inside_obstacle"
        elif last["phase"] == 0 and ev["dist_drop"] < 15.0:
            cause = "e_obstacle_at_drop"
        else:
            cause = "e_obstacle_en_route"
    else:
        cause = res
    return cause, ev


def route_poly(nf, a, b):
    """Corners of the shortest legal path a -> b (GeoRoute). / 最短合法経路の頂点"""
    r = GeoRoute(nf)
    g = (b[0], b[1], 0.0)
    r.goal_vec(g, (a[0], a[1], 0.0))
    nodes, nxt = r._geo[1], r._geo[3]
    pts, c = [tuple(a[:2])], r.corner
    while c is not None and c >= 0 and len(pts) < 50:
        pts.append(tuple(nodes[c]))
        c = nxt[c]
    pts.append(tuple(b[:2]))
    return pts


def hug(nf, pts, near=(3.0, 10.0)):
    """Length of the path within 3 m / 10 m of a zone. / 区域から 3 m・10 m 以内を通る長さ"""
    out = [0.0] * len(near)
    for a, b in zip(pts[:-1], pts[1:]):
        L = math.dist(a, b)
        for k in range(int(L)):
            q = (a[0] + (b[0] - a[0]) * (k + 0.5) / L, a[1] + (b[1] - a[1]) * (k + 0.5) / L)
            d = zone_dist(nf, *q)
            for i, n in enumerate(near):
                out[i] += 1.0 if d < n else 0.0
    return [round(v) for v in out]


def practice_inputs(model, n=32, seed0=500, wind=0.0):
    """The check's practice crossing trips (env_nav, detour_share 1, calm): inputs and outcomes."""
    env = NavEnv("OitaKosen", wind_level=wind, seed=99, goal_route=True)
    env.curriculum_dist = 900.0
    env.detour_share = 1.0
    out = []
    for k in range(n):
        obs, _ = env.reset(seed=seed0 + k)
        s0 = env.drone.p.copy()
        rec = {"seed": seed0 + k, "start": s0.round(1).tolist(), "drop": env.drop_goal.round(1).tolist(),
               "meet": env.meet_goal.round(1).tolist(),
               "dist": round(float(np.linalg.norm(env.drop_goal[:2] - s0[:2])), 1),
               "route_len": round(env.route.length(env.drop_goal, s0), 1),
               "start_zd": round(zone_dist(env.nofly, *s0[:2]), 1),
               "drop_zd": round(zone_dist(env.nofly, *env.drop_goal[:2]), 1),
               "meet_zd": round(zone_dist(env.nofly, *env.meet_goal[:2]), 1),
               "start_agl": 2.6, "drop_goal_agl": 7.0}
        poly = route_poly(env.nofly, s0, env.drop_goal) + route_poly(env.nofly, env.drop_goal, env.meet_goal)[1:]
        rec["corners"] = len(poly) - 3
        rec["hug_3m_10m"] = hug(env.nofly, poly)
        st, start = None, np.ones((1,), bool)
        path, min_zd = [], 1e9
        while True:
            a, st = model.predict(obs, state=st, episode_start=start, deterministic=True)
            start = np.zeros((1,), bool)
            obs, r, term, trunc, info = env.step(a)
            min_zd = min(min_zd, zone_dist(env.nofly, *env.drone.p[:2]))
            if env.n % 10 == 0:
                path.append(env.drone.p[:2].round(1).tolist())
            if term or trunc:
                break
        s = env.stats
        rec["res"] = "completed" if s["reached"] else ("delivered_only" if s["delivered"] else "crash_%s" % (s["crash"] or "?"))
        rec["min_zd_flown"] = round(min_zd, 1)
        rec["path"] = path
        out.append(rec)
    return out


def plot(nav, m, key, start, drop_xy, res, cause, steps, ev, fn):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    H = nav.heights
    P = np.array([s["p"] for s in steps])
    pts = np.vstack([P[:, :2], [start[:2], drop_xy]])
    lo, hi = pts.min(0) - 60, pts.max(0) + 60
    span = max(hi - lo)
    c = (lo + hi) / 2
    lo, hi = c - span / 2, c + span / 2
    fig, ax = plt.subplots(1, 2, figsize=(15, 7.5), gridspec_kw={"width_ratios": [1.35, 1]})
    a = ax[0]
    # obstacle height above ground as background / 地面からの障害物高さ
    xs = np.arange(lo[0], hi[0], 2.0)
    ys = np.arange(lo[1], hi[1], 2.0)
    X, Y = np.meshgrid(xs, ys)
    hgt = H.top_at(X, Y) - H.ground_at(X, Y)
    im = a.imshow(np.clip(hgt, 0, 30), origin="lower", extent=(lo[0], hi[0], lo[1], hi[1]), cmap="Greys",
                  vmin=0, vmax=30, alpha=0.8)
    plt.colorbar(im, ax=a, fraction=0.04, label="obstacle height above ground [m]")
    for r in nav.nofly:
        a.add_patch(Rectangle((r["x0"], r["y0"]), r["x1"] - r["x0"], r["y1"] - r["y0"], fc="red", alpha=0.18,
                              ec="red", lw=1.5))
    # route corners (visibility-graph nodes) and the corners used / 経路の角
    route = nav_route_nodes(nav, drop_xy)
    if route:
        nx = np.array(route)
        a.plot(nx[:, 0], nx[:, 1], "+", color="darkred", ms=6, label="route corners (1 m outside zones)")
    used = sorted({tuple(s["corner_xy"]) for s in steps if "corner_xy" in s})
    if used:
        u = np.array(used)
        a.plot(u[:, 0], u[:, 1], "o", mfc="none", mec="orange", ms=12, mew=2, label="corners aimed at")
    col = {"climb": "tab:purple", "rl": "tab:blue", "scripted": "tab:green"}
    for md in ("climb", "rl", "scripted"):
        msk = np.array([s["mode"] == md for s in steps])
        if msk.any():
            a.plot(P[msk, 0], P[msk, 1], ".", ms=1.5, color=col[md], label=md)
    # route aim arrows every 2 s / 2 秒ごとの狙い方向
    for s in steps[::40]:
        if "gp" in s:
            g = np.array(s["gp"][:2])
            g = g / (np.linalg.norm(g) + 1e-9) * 15.0
            a.arrow(s["p"][0], s["p"][1], g[0], g[1], color="orange", width=0.6, alpha=0.7)
    a.plot(*start[:2], "s", color="green", ms=10, label="start / meet")
    a.plot(*drop_xy, "*", color="magenta", ms=16, label="drop")
    a.plot(P[-1, 0], P[-1, 1], "X", color="red", ms=14, label="end: %s" % res)
    a.set_xlim(lo[0], hi[0])
    a.set_ylim(hi[1], lo[1])           # CARLA y = south: north up / 北が上
    a.set_aspect("equal")
    a.set_xlabel("x [m] (CARLA)")
    a.set_ylabel("y [m] (CARLA, south down)")
    a.set_title("%s  %s  cause: %s" % (key, res, cause), fontsize=10)
    a.legend(fontsize=7, loc="best")
    # profile: height, obstacle top below, goal z, zone distance / 高さの推移
    b = ax[1]
    T = np.array([s["t"] for s in steps])
    b.plot(T, P[:, 2], label="drone z")
    b.plot(T, [s["top"] for s in steps], label="top below drone", color="k")
    gz = [s["goal"][2] if "goal" in s else np.nan for s in steps]
    b.plot(T, gz, "--", label="goal z")
    b.set_xlabel("t [s]")
    b.set_ylabel("z [m]")
    b2 = b.twinx()
    b2.plot(T, np.clip([s["zd"] for s in steps], -20, 150), color="red", alpha=0.6, label="zone dist")
    b2.plot(T, [s.get("ray_min", np.nan) for s in steps], color="tab:orange", alpha=0.6, label="ray min")
    b2.set_ylabel("distance [m]")
    b.legend(loc="upper left", fontsize=7)
    b2.legend(loc="upper right", fontsize=7)
    txt = "\n".join("%s: %s" % (k, v) for k, v in ev.items() if k not in ("crash_p",))
    b.text(0.02, 0.02, txt, transform=b.transAxes, fontsize=6.5, va="bottom",
           bbox=dict(fc="white", alpha=0.85))
    fig.tight_layout()
    fig.savefig(fn, dpi=110)
    plt.close(fig)


def nav_route_nodes(nav, drop_xy):
    r = GeoRoute(nav.nofly)
    r.prepare((drop_xy[0], drop_xy[1], 0.0))
    return r._geo[1]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("ckpt")
    ap.add_argument("--wind", type=float, default=1.0)
    ap.add_argument("--seeds", type=int, default=1, help="seed sets (30 trips each)")
    ap.add_argument("--no-plots", action="store_true")
    ap.add_argument("--no-practice", action="store_true")
    ap.add_argument("--tag", default="")
    ap.add_argument("--practice-wind", type=float, default=0.0)
    ap.add_argument("--no-carla", action="store_true")
    a = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    nav = NavBridge(a.ckpt, map_name="OitaKosen", wind_level=a.wind, route=True)
    m = nav.map_data
    rows, counts = [], Counter()
    for ss in range(0 if a.no_carla else a.seeds):
        for ti, (start, drop_xy) in enumerate(TRIPS):
            for rep in range(5):
                seed = 10000 * ss + 100 * ti + rep
                res, steps, hand, f = fly(nav, start, drop_xy, seed)
                cause, ev = (res, {}) if res == "completed" else classify(nav, m, start, drop_xy, res, steps, hand)
                key = "trip%d_rep%d_seed%d%s" % (ti + 1, rep, seed, a.tag)
                rl = [s for s in steps if s["mode"] == "rl"]
                row = {"key": key, "trip": ti + 1, "rep": rep, "seed": seed, "res": res, "cause": cause,
                       "hand": hand, "t_end": steps[-1]["t"],
                       "min_zd_rl": min((s["zd"] for s in rl), default=None),
                       "scripted_in_zone": sum(1 for s in steps if s["mode"] != "rl" and s["zd"] < 0),
                       "ev": ev}
                rows.append(row)
                counts[res] += 1
                print(key, res, cause, json.dumps(ev)[:400], flush=True)
                os.makedirs(os.path.join(OUT, "steps"), exist_ok=True)
                with gzip.open(os.path.join(OUT, "steps", "steps_%s.json.gz" % key), "wt") as fh:
                    json.dump(steps, fh)
                if res != "completed" and not a.no_plots:
                    plot(nav, m, key, start, drop_xy, res, cause, steps, ev, os.path.join(OUT, "%s.png" % key))
    summ = {"ckpt": os.path.basename(a.ckpt), "wind": a.wind, "counts": dict(counts),
            "causes": dict(Counter(r["cause"] for r in rows if r["res"] != "completed")), "rows": rows}
    # trip inputs (what the brain is handed) / 各試行の入力
    trip_in = []
    H = nav.heights
    for ti, (start, drop_xy) in enumerate(TRIPS):
        gd = float(H.ground_at(*drop_xy))
        gr = GeoRoute(nav.nofly)
        trip_in.append({"trip": ti + 1, "start": start, "drop": drop_xy,
                        "dist": round(math.dist(start[:2], drop_xy), 1),
                        "route_len": round(gr.length((drop_xy[0], drop_xy[1], 0), start), 1),
                        "start_zd": round(zone_dist(nav.nofly, *start[:2]), 1),
                        "drop_zd": round(zone_dist(nav.nofly, *drop_xy), 1),
                        "start_agl": round(start[2] - float(H.ground_at(*start[:2])), 1),
                        "start_top_minus_z": round(float(H.top_at(*start[:2])) - start[2], 1),
                        "drop_top_above_ground": round(float(H.top_at(*drop_xy)) - gd, 1),
                        "drop_goal_minus_top": round(gd + 7.0 - float(H.top_at(*drop_xy)), 1),
                        "drop_open_sky_2m": open_sky(H, drop_xy, 2.0),
                        "hug_3m_10m": hug(nav.nofly, route_poly(nav.nofly, start, drop_xy)
                                          + route_poly(nav.nofly, drop_xy, start)[1:]),
                        "meet_z_agl": round(max(start[2] + 25.0, 70.0) - float(H.ground_at(*start[:2])), 1)})
    summ["trip_inputs"] = trip_in
    if not a.no_practice:
        summ["practice_detour"] = practice_inputs(nav.model, wind=a.practice_wind)
        summ["practice_counts"] = dict(Counter(p["res"] for p in summ["practice_detour"]))
        print("PRACTICE", a.practice_wind, summ["practice_counts"])
    json.dump(summ, open(os.path.join(OUT, "summary%s.json" % a.tag), "w"), indent=1)
    print("COUNTS", dict(counts), "CAUSES", summ["causes"])


if __name__ == "__main__":
    main()

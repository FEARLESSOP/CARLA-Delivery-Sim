#!/usr/bin/env python3
"""Porter brains through the CARLA bridge at the real LMH-3 hub, with CARLA-like walkers; no CARLA.

  ../../carla-venv/bin/python -m rl_delivery.research.porter_bridge_eval \
      --ckpt rl_delivery/checkpoints/porter/step_021825672_v2.zip --ckpt <other.zip> \
      --map OitaKosen --map Sakuragaoka --trips 40 --out <file.json>

Every checkpoint drives the same trips (seeded): a deliver leg from a bay's ramp foot
to a building 30-300 m away (door or lobby), then the return leg into that bay, through
delivery/porter_bridge.py exactly as in delivery_sim (20 Hz, the brain at 4 Hz). The
hub is the real LMH-3 (lmh_rig: body 3.25 x 1.48 m, bays 0.66 m apart, dock 0.31 m in,
ramp foot 2.0 m out) on each porter-map hub spot; the bridge paints it the way the
brain was trained (checkpoint JSON ``hub_geom``). Walkers walk straight on and never
step aside (CARLA's walkers do not yield), so this is harder than the practice world.
Prints and saves per brain and map: delivered, docked, hits, lost, leg times, bumps.
ポーターの脳を実車 LMH-3 ハブと CARLA 風の歩行者（よけない）でブリッジ越しに比較する。
"""
import argparse
import json
import math
import os
import sys
import tempfile
import time
import types

import numpy as np

HIL = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, HIL)

from delivery import lmh_rig as L  # noqa: E402
from delivery import porter_bridge as PB  # noqa: E402
from rl_delivery import env_porter as P  # noqa: E402

WALKABLE = (P.WALK, P.SIDE, P.CROSS)


class Crew(object):
    """Stand-in hub crew: the real LMH-3 bays on a porter-map hub spot. / 代用のクルー"""

    def __init__(self, spot, pods):
        self.pods = pods
        hx, hy, _, nx, ny = [float(v) for v in spot[:5]]
        tx, ty = -ny, nx
        self.bays = {}
        for k, bx in enumerate(L.BAYS_X):
            d = (hx + nx * -L.DOCK_Y + tx * bx, hy + ny * -L.DOCK_Y + ty * bx, 0.0)
            f = (hx + nx * -L.RAMP_FOOT_Y + tx * bx, hy + ny * -L.RAMP_FOOT_Y + ty * bx, 0.0)
            self.bays[k + 1] = (d, f)
        self.out = math.degrees(math.atan2(ny, nx))

    def bay_world(self, q, env):
        d, f = self.bays[q.bay]
        return d, self.out, f


class Hub(object):
    def __init__(self, spot, pods):
        self.s = spot
        self.crew = Crew(spot, pods)
        self.shared = {"obstacles": types.SimpleNamespace(peds=[])}

    def hub_pose(self):
        return float(self.s[0]), float(self.s[1]), 0.0, math.degrees(float(self.s[2]))

    def hub_half(self):
        return L.HUB_HALF_L, L.HUB_HALF_W


class Walkers(object):
    """Walkers that keep walking (no side-step, no slowing), like CARLA's. / よけない歩行者"""

    def __init__(self, m, rng, n):
        self.m, self.rng, self.n = m, rng, n
        self.w = np.zeros((n, 5))                    # x, y, heading, speed, alive

    def _cell(self, x, y):
        i, j = int((y - self.m["y0"]) / self.m["res"]), int((x - self.m["x0"]) / self.m["res"])
        if 0 <= i < self.m["ny"] and 0 <= j < self.m["nx"]:
            return int(self.m["cls"][i, j])
        return P.WALL

    def _spawn(self, k, x, y):
        for _ in range(40):
            px, py = x + self.rng.uniform(-28, 28), y + self.rng.uniform(-28, 28)
            if self._cell(px, py) in WALKABLE and 4.0 < math.hypot(px - x, py - y) < 30.0:
                self.w[k] = (px, py, self.rng.uniform(-math.pi, math.pi), self.rng.uniform(1.0, 1.5), 1.0)
                return
        self.w[k, 4] = 0.0

    def step(self, x, y, dt):
        for k in range(self.n):
            px, py, h, sp, alive = self.w[k]
            if alive < 0.5 or math.hypot(px - x, py - y) > 35.0:
                self._spawn(k, x, y)
                continue
            nx, ny = px + math.cos(h) * sp * dt, py + math.sin(h) * sp * dt
            if self._cell(nx, ny) in WALKABLE:
                self.w[k, 0], self.w[k, 1] = nx, ny
            else:
                self.w[k, 2] = h + self.rng.uniform(math.pi / 2, 3 * math.pi / 2)
        a = self.w[:, 4] > 0.5
        return [tuple(r) for r in self.w[a, :4]]


def trips_for(m, seed, n):
    rng = np.random.default_rng(seed)
    out = []
    for _ in range(n * 20):
        if len(out) >= n:
            break
        s = int(rng.integers(len(m["spots"])))
        sp = m["spots"][s]
        d = np.hypot(m["buildings"][:, 3] - sp[13], m["buildings"][:, 4] - sp[14])
        cand = np.flatnonzero((d > 30) & (d < 300))
        if len(cand):
            out.append((s, int(rng.choice(cand)), int(rng.integers(1, 4))))
    return out


def run(ckpt, map_name, trips, walkers, seed, paint=""):
    br = PB.PorterBridge(ckpt, map_name, log=lambda *a: None)
    if paint:                                         # score every brain at the same hub / 同じハブで採点
        br.hub_geom = paint
    m = P.load(map_name)
    res = {"trips": 0, "delivered": 0, "docked": 0, "hit": 0, "lost": 0, "deliver_s": [], "return_s": [],
           "bumps": 0, "fails": []}
    for n, (s, b, bay) in enumerate(trips):
        sp = m["spots"][s]
        bld = m["buildings"][b]
        pods = [L.MiniPod(900 + k, 1, k) for k in (1, 2, 3)]
        hub = Hub(sp, pods)
        pod = pods[bay - 1]
        _, yaw, foot = hub.crew.bay_world(pod, hub)
        pod.x, pod.y, pod.z, pod.yaw = foot[0], foot[1], 0.0, yaw
        pod.order = types.SimpleNamespace(building=types.SimpleNamespace(drop=(float(bld[1]), float(bld[2]))))
        pod.mission = {"kind": L.ORDER_BOX, "stop": (0, 0, 0), "face_yaw": 0.0}
        wk = Walkers(m, np.random.default_rng(seed * 1000 + n), walkers)
        res["trips"] += 1
        bumps0 = br.stats["bumps"]
        for leg in ("deliver", "return"):
            if not br.begin(pod, leg, 0.0, hub):
                break
            t, r = 0.0, None
            while r not in ("delivered", "docked", "lost", "hit"):
                t += 0.05
                hub.shared["obstacles"].peds = wk.step(pod.x, pod.y, 0.05)
                r = br.step(pod, t, 0.05, hub)
                if t > PB.LEG_TIMEOUT_S + 5:
                    r = "lost"
            if r in ("delivered", "docked"):
                res[r] += 1
                res[leg + "_s"].append(round(t, 1))
            else:
                res[r] += 1
                res["fails"].append((n, leg, r, round(math.hypot(pod.x - foot[0], pod.y - foot[1]), 1)))   # + metres from the ramp foot / 足元からの距離
                break
        res["bumps"] += br.stats["bumps"] - bumps0
    return res


def run_native(ckpt, map_name, trips, seed):
    """The same trips in the practice world itself (env_porter.step, its own yielding
    pedestrians), with the brain's hub geometry: shows what the bridge adds or loses.
    同じ試験を練習ワールドで（ブリッジの差を見る）"""
    from sb3_contrib import RecurrentPPO
    model = RecurrentPPO.load(ckpt, device="cpu")
    geom = "practice"
    try:
        with open(ckpt[:-4] + ".json") as f:
            geom = json.load(f).get("hub_geom", "practice") or "practice"
    except (OSError, ValueError):
        pass
    env = P.env_for(model, map_name, seed=seed, dist=1000.0, hub_geom=geom)
    res = {"trips": 0, "delivered": 0, "docked": 0, "hit": 0, "lost": 0, "deliver_s": [], "return_s": [],
           "bumps": 0, "fails": []}
    for n, (s, b, bay) in enumerate(trips):
        res["trips"] += 1
        lobby = env.blds[b, 6] > 0.5
        for leg, mode in (("deliver", "lobby" if lobby else "door"), ("return", "return")):
            obs, _ = env.reset(seed=seed * 1000 + n, options={"spot": s, "building": b, "bay": bay - 1, "mode": mode})
            state, start = None, np.ones((1,), dtype=bool)
            while True:
                act, state = model.predict(obs[None], state=state, episode_start=start, deterministic=True)
                start = np.zeros((1,), dtype=bool)
                obs, _, d, tr, info = env.step(act[0])
                if d or tr:
                    break
            res["bumps"] += info["bumps"]
            if info["success"]:
                res["delivered" if leg == "deliver" else "docked"] += 1
                res[leg + "_s"].append(info["steps"] * P.DT)
            else:
                res["hit" if info["outcome"] == "hit_pedestrian" else "lost"] += 1
                res["fails"].append((n, leg, info["outcome"]))
                break
    return res


def summarise(res):
    k = max(res["trips"], 1)
    res["summary"] = {"deliver": res["delivered"] / k, "dock": res["docked"] / max(res["delivered"], 1),
                      "both": res["docked"] / k, "hit": res["hit"] / k, "lost": res["lost"] / k,
                      "deliver_s": float(np.mean(res["deliver_s"])) if res["deliver_s"] else None,
                      "return_s": float(np.mean(res["return_s"])) if res["return_s"] else None,
                      "bumps_per_trip": res["bumps"] / k}
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--ckpt", action="append", required=True)
    ap.add_argument("--map", action="append", default=None)
    ap.add_argument("--trips", type=int, default=40)
    ap.add_argument("--walkers", type=int, default=12)
    ap.add_argument("--seed", type=int, default=31)
    ap.add_argument("--native", action="store_true", help="also run the trips in the practice world / 練習ワールドでも")
    ap.add_argument("--paint", default="", choices=("", "practice", "lmh3"),
                    help="hub painting for every brain (default: each checkpoint's own hub_geom); lmh3 = the real "
                         "hub walls for all / 全ての脳に同じハブの描き方（lmh3 = 実車ハブの壁）")
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    PB.DEBUG_DIR = tempfile.mkdtemp(prefix="porter_eval_dbg_")      # never into data/porter_debug / 本番の記録に書かない
    out = {"t": time.strftime("%Y-%m-%d %H:%M"), "trips": a.trips, "walkers": a.walkers, "seed": a.seed,
           "paint": a.paint or "own", "runs": {}}
    for map_name in a.map or ["OitaKosen", "Sakuragaoka"]:
        trips = trips_for(P.load(map_name), a.seed, a.trips)
        for c, native in [(c, nv) for c in a.ckpt for nv in ((False, True) if a.native else (False,))]:
            t0 = time.time()
            r = summarise(run_native(c, map_name, trips, a.seed) if native else run(c, map_name, trips, a.walkers, a.seed, a.paint))
            out["runs"]["%s|%s%s" % (os.path.basename(c), map_name, "|native" if native else "")] = r
            s = r["summary"]
            print("%-28s %-19s deliver %3.0f%%  dock %3.0f%%  both %3.0f%%  hit %3.0f%%  lost %3.0f%%  "
                  "times %s/%s s  bumps %.0f  (%.0f s)" % (
                      os.path.basename(c), map_name + (" native" if native else ""), 100 * s["deliver"], 100 * s["dock"], 100 * s["both"],
                      100 * s["hit"], 100 * s["lost"], s["deliver_s"] and round(s["deliver_s"]),
                      s["return_s"] and round(s["return_s"]), s["bumps_per_trip"], time.time() - t0), flush=True)
    if a.out:
        with open(a.out, "w") as f:
            json.dump(out, f, indent=1, default=float)


if __name__ == "__main__":
    main()

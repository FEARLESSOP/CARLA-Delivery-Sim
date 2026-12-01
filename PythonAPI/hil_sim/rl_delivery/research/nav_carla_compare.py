"""Compare nav-brain flights recorded in CARLA with the same trips flown in the practice world.

Input: a folder written by ``delivery_sim.py --nav-record DIR`` (delivery/nav_record.py).
1. ``--replay``: flies every trip of ``trips.jsonl`` again with the same seed and wind level
   through the same bridge (RLMission) but without CARLA (height map only, the meeting point
   fixed, the landing cleared at once), recorded into ``DIR/practice_<brain>/``. ``--brain``
   picks another checkpoint (e.g. a CARLA-trained one) for the same trips.
2. Scores every flight with the practice world's reward terms (env_nav.step: progress,
   circling, time, smoothness, clearance, height, battery; +60 drop, +100 + 20 x battery at
   the meeting point, -50 crash, -100 timeout), from the recorded steps, so CARLA and practice
   flights are scored the same way. Thrust cost is left out (not recorded; < 1 % of a score).
3. Writes ``DIR/compare.json`` and ``DIR/compare.md``: rates, times, battery, path, clearances,
   score per source; per-trip agreement; the CARLA vs height-map gap of the 1 Hz probes.

Run:  python -m rl_delivery.research.nav_carla_compare data/nav_carla/<run> --replay
      python -m rl_delivery.research.nav_carla_compare data/nav_carla/<run> --replay --brain <ckpt.zip>

CARLA で記録した航法脳の飛行と、同じ試行を練習世界で飛んだ結果を比べる（同じ報酬で採点）。
"""
import argparse
import csv
import json
import math
import os
import sys
from collections import Counter

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
HIL = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HIL)

from rl_delivery.env_nav import (PROG_K, NEAR_BONUS, NEAR_SCALE, CIRCLE_COST, RANGE)  # noqa: E402

GAP_M = 2.0     # a CARLA ray this much shorter than the map's = an obstacle the map lacks / 地図にない障害物


def phi(d):
    return -PROG_K * d + NEAR_BONUS * math.exp(-d / NEAR_SCALE)


def score(npz, row):
    """Practice-style return of one flight from its steps. / 練習世界と同じ報酬で採点"""
    z = np.load(npz)
    if "p" not in z or len(z["p"]) < 2:
        return None
    P, V, G, A, B, O = z["p"], z["v"], z["goal"], z["act"], z["battery"], z["obs"]
    ph, top, ground = z["phase"], z["top"], z["ground"]
    r = 0.0
    d_prev = float(np.linalg.norm(G[0] - P[0]))
    phi_last = phi(d_prev)
    for i in range(1, len(P)):
        if ph[i] != ph[i - 1]:                      # new leg, new reference / 新区間の基準
            phi_last = phi(float(np.linalg.norm(G[i] - P[i])))
            continue
        d = float(np.linalg.norm(G[i] - P[i]))
        f = phi(d)
        r += f - phi_last
        phi_last = f
        hv = G[i, :2] - P[i, :2]
        hd = float(np.linalg.norm(hv))
        if 0.5 < hd < 30.0:
            rad = hv / hd
            tang = V[i, :2] - rad * float(np.dot(V[i, :2], rad))
            r -= CIRCLE_COST * float(np.linalg.norm(tang)) * (1.0 - hd / 30.0 + 0.3)
        r -= 0.005
        r -= 0.003 * float(np.sum(np.square(A[i] - A[i - 1])))
        clear = min(float(np.min(O[i, 16:32])) * RANGE, max(float(P[i, 2] - top[i]), 0.0))
        if clear < 3.0:
            r -= 0.02 * (3.0 - clear)
        agl = float(P[i, 2] - ground[i])
        if agl > 60.0:
            r -= 0.002 * (agl - 60.0)
        r -= 0.02 * max(0.0, float(B[i - 1] - B[i]))
    if row["delivered"] == "1":
        r += 60.0
    if row["at_meet"] == "1":
        r += 100.0 + 20.0 * float(B[-1]) / 100.0
    elif row["end"] == "crash":
        r -= 50.0
    elif row["end"] in ("timeout", "unfinished"):
        r -= 100.0
    return r


def replay(run, brain, label=""):
    """Fly every recorded trip again without CARLA. / 記録した試行を CARLA なしで再飛行"""
    from delivery import nav_record
    from delivery.rl_bridge import NavBridge
    meta = json.load(open(os.path.join(run, "meta.json")))
    trips = [json.loads(l) for l in open(os.path.join(run, "trips.jsonl"))]
    nav = NavBridge(brain or "latest", map_name=meta.get("map", "OitaKosen"),
                    wind_level=float(meta.get("wind_level", 0.0)), route=meta.get("route", True),
                    route_margin=meta.get("route_margin"))
    name = label or os.path.splitext(os.path.basename(nav.ckpt))[0]
    out = os.path.join(run, "practice_" + name)
    if os.path.exists(os.path.join(out, "flights.csv")):
        os.remove(os.path.join(out, "flights.csv"))
        os.remove(os.path.join(out, "trips.jsonl"))
    nav_record.RECORDER = None
    rec = nav_record.NavRecorder(out, wind_level=float(meta.get("wind_level", 0.0)),
                                 meta=dict(meta, brain=os.path.basename(nav.ckpt), source="practice replay",
                                           of=os.path.abspath(run)))
    for k, tr in enumerate(trips):
        nav.wind_level = float(tr["wind_level"])
        start, hover = tr["start"], tr["hover"]
        # the meeting point's z: recorded since 11-30 12:00, else the launch pad's height
        # 合流地点の高さ（記録が無ければ発進時のパッド高さ）
        meet = tuple(tr["meet"]) if len(tr["meet"]) >= 3 else (tr["meet"][0], tr["meet"][1], start[2])
        f = nav.create_mission(start, hover, tr["cruise_z"], meet, tr["meet_z"], battery=tr["battery"],
                               drain=tr["drain"], rng=np.random.default_rng(int(tr["seed"])))
        fr = rec.begin(tr["unit"], tr["order"], 0.0, f, start, hover, tr["cruise_z"], meet, tr["meet_z"],
                       tr["battery"], tr["drain"], tr["seed"])
        fr.trip["flight"] = tr["flight"]            # pair with the CARLA flight / CARLA 側と対応
        fr.id = tr["flight"]
        t, end, detail = 0.0, "timeout", ""
        while t < 900.0:
            evs = f.update(0.05)
            t += 0.05
            for ev, data in evs:
                if ev in ("delivered", "at_meet", "landed"):
                    fr.event(t, ev)
                elif ev == "crashed":
                    end, detail = "crash", "rl_%s" % data
            if end == "crash":
                break
            if fr.completed:
                end = "completed"
                break
            if getattr(f, "holding", False) and getattr(f, "land_fn", None) is None:
                f.clear(lambda s=meet: s)   # the pod is there / ポッド到着済み
        rec.end(fr, t, end, detail, float(f.drone.battery) if hasattr(f, "drone") else None)
        print("  %3d/%d %s %s %s" % (k + 1, len(trips), tr["flight"], end, detail), flush=True)
    rec.close(0.0)
    return out


def load(d):
    rows = list(csv.DictReader(open(os.path.join(d, "flights.csv"))))
    for r in rows:
        npz = os.path.join(d, "steps", r["flight"] + ".npz")
        r["score"] = score(npz, r) if os.path.exists(npz) else None
        # battery over the brain's legs only (CARLA's end value includes the wait at the pod)
        # 脳の飛行区間だけの電池消費（CARLA の終了値は合流地点での待機を含む）
        r["battery_rl_used"] = ""
        if os.path.exists(npz):
            B = np.load(npz)["battery"] if "battery" in np.load(npz) else []
            if len(B) and r.get("battery_start") not in ("", None):
                r["battery_rl_used"] = float(r["battery_start"]) - float(B[-1])
    return rows


def fnum(rows, k):
    v = [float(r[k]) for r in rows if r.get(k) not in ("", None)]
    return round(float(np.mean(v)), 2) if v else None


def stats(rows):
    n = len(rows)
    ends = Counter(r["end"] + ((":" + r["end_detail"]) if r["end"] == "crash" else "") for r in rows)
    sc = [r["score"] for r in rows if r["score"] is not None]
    pct = lambda k: round(100.0 * sum(r[k] == "1" for r in rows) / n, 1) if n else None  # noqa: E731
    return {"flights": n, "delivered_pct": pct("delivered"), "at_meet_pct": pct("at_meet"),
            "completed_pct": pct("completed"), "ends": dict(ends),
            "crossing_flights": sum(r["crosses_nofly"] == "1" for r in rows),
            "t_drop_s": fnum(rows, "t_drop_s"), "t_meet_s": fnum(rows, "t_meet_s"),
            "battery_used": fnum(rows, "battery_used"),
            "battery_rl_used": fnum(rows, "battery_rl_used"), "path_ratio": fnum(rows, "path_ratio"),
            "v_mean": fnum(rows, "v_mean"), "max_tilt_deg": fnum(rows, "max_tilt_deg"),
            "min_obst_map_m": fnum(rows, "min_obst_map_m"), "min_obst_carla_m": fnum(rows, "min_obst_carla_m"),
            "min_nofly_m": fnum(rows, "min_nofly_m"), "drop_err_m": fnum(rows, "drop_err_m"),
            "meet_err_m": fnum(rows, "meet_err_m"),
            "score_mean": round(float(np.mean(sc)), 1) if sc else None,
            "score_sd": round(float(np.std(sc)), 1) if sc else None}


def probe_gap(d):
    """CARLA vs height map over all 1 Hz probes. / 全プローブでの CARLA と高さ地図の差"""
    cr, mr, cg, mg, lab = [], [], [], [], Counter()
    for f in sorted(os.listdir(os.path.join(d, "steps"))):
        z = np.load(os.path.join(d, "steps", f))
        if "probe_carla_rays" not in z:
            continue
        cr.append(z["probe_carla_rays"]); mr.append(z["probe_map_rays"])
        cg.append(z["probe_carla_ground"]); mg.append(z["probe_map_ground"])
        lab.update(str(x) for x in z["probe_carla_label"] if str(x))
    if not cr:
        return {}
    CR, MR, CG, MG = np.concatenate(cr), np.concatenate(mr), np.concatenate(cg), np.concatenate(mg)
    hit_c, hit_m = CR < RANGE - 1e-3, MR < RANGE - 1e-3
    gg = CG - MG
    gg = gg[np.isfinite(gg)]
    return {"probes": int(len(CR)), "rays": int(CR.size),
            "ray_abs_gap_mean_m": round(float(np.mean(np.abs(CR - MR))), 2),
            "carla_hits_map_misses_pct": round(100.0 * float(np.mean(hit_c & ~hit_m)), 2),
            "map_hits_carla_misses_pct": round(100.0 * float(np.mean(hit_m & ~hit_c)), 2),
            "carla_closer_by_%gm_pct" % GAP_M: round(100.0 * float(np.mean(CR < MR - GAP_M)), 2),
            "ground_gap_mean_m": round(float(np.mean(gg)), 2) if len(gg) else None,
            "ground_gap_abs_p95_m": round(float(np.percentile(np.abs(gg), 95)), 2) if len(gg) else None,
            "nearest_hit_labels": dict(lab.most_common(8))}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run", help="folder from delivery_sim --nav-record")
    ap.add_argument("--replay", action="store_true", help="fly the trips again in the practice world")
    ap.add_argument("--brain", default="", help="checkpoint for the replay (default: the run's brain)")
    ap.add_argument("--label", default="", help="name of the replay folder practice_<label> (default: the "
                    "checkpoint's file name; two runs make the same names) / 再飛行フォルダの名前")
    a = ap.parse_args()
    run = a.run if os.path.isabs(a.run) else os.path.join(HIL, a.run)
    meta = json.load(open(os.path.join(run, "meta.json")))
    sources = {"carla": run}
    if a.replay:
        brain = a.brain or os.path.join(HIL, "rl_delivery", "checkpoints", "nav", meta["brain"])
        sources["practice_" + (a.label or os.path.splitext(os.path.basename(brain))[0])] = \
            replay(run, brain, a.label)
    for d in sorted(os.listdir(run)):          # earlier replays too / 以前の再飛行も
        if d.startswith("practice_") and d not in sources:
            sources[d] = os.path.join(run, d)
    rows = {k: load(v) for k, v in sources.items()}
    res = {"run": os.path.abspath(run), "meta": meta, "sources": {k: stats(v) for k, v in rows.items()},
           "probe_gap": probe_gap(run), "paired": {}}
    by = {k: {r["flight"]: r for r in v} for k, v in rows.items()}
    for k in by:
        if k == "carla":
            continue
        both = sorted(set(by["carla"]) & set(by[k]))
        agree = Counter("%s/%s" % (by["carla"][f]["at_meet"], by[k][f]["at_meet"]) for f in both)
        ds = [by["carla"][f]["score"] - by[k][f]["score"] for f in both
              if by["carla"][f]["score"] is not None and by[k][f]["score"] is not None]
        res["paired"][k] = {"trips": len(both),
                            "reached_meet_carla/practice": dict(agree),
                            "score_carla_minus_practice": round(float(np.mean(ds)), 1) if ds else None}
    with open(os.path.join(run, "compare.json"), "w") as fh:
        json.dump(res, fh, indent=1)
    keys = ["flights", "delivered_pct", "at_meet_pct", "completed_pct", "t_drop_s", "t_meet_s", "battery_used", "battery_rl_used",
            "path_ratio", "v_mean", "max_tilt_deg", "min_obst_map_m", "min_obst_carla_m", "min_nofly_m",
            "drop_err_m", "meet_err_m", "score_mean", "score_sd"]
    names = list(res["sources"])
    md = ["# Nav brain: CARLA vs practice (%s, wind %s)" % (meta.get("brain"), meta.get("wind_level")), "",
          "| metric | " + " | ".join(names) + " |", "|---|" + "---|" * len(names)]
    for k in keys:
        md.append("| %s | " % k + " | ".join(str(res["sources"][n].get(k)) for n in names) + " |")
    md += ["", "Ends: " + "; ".join("%s %s" % (n, res["sources"][n]["ends"]) for n in names), "",
           "Paired: " + json.dumps(res["paired"]), "", "Probe gap (CARLA vs height map): " +
           json.dumps(res["probe_gap"])]
    open(os.path.join(run, "compare.md"), "w").write("\n".join(md) + "\n")
    print("\n".join(md))


if __name__ == "__main__":
    main()

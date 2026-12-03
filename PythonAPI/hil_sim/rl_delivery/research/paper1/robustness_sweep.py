"""Paper 1 evaluation point 6 (scalability and robustness): how the other five points change as the load grows.

One factor at a time from the normal situation (S1, world v2), on the paired test days (seeds 1000-1029) and
every training seed of the learned methods:
  demand x1 / x1.5 / x2 (rate_x) | simultaneous returns: 1 / 3 / 6 orders per arrival (burst) |
  forecast error 0 / 20 / 40 % (fc_err: travel time, demand and wind forecasts the methods use) |
  chargers out of service all day 0 / 1 / 2 (outage_n)
Measures (the six evaluation points): on-time/h and % of offered parcels on time; drop -> ready mean and p95;
recovery failure % and % unresolved at 30 min; fleet Wh per completed delivery; p95 decision latency and % of
decisions over the 2 s deadline. Paired differences vs B3 (seed-averaged per day, 95 % CI).
Writes robustness/rows.json (every day) and robustness/summary.md / summary.csv.

評価観点 6（拡張性と頑健性）：需要・同時帰還・予測誤差・充電器停止を 1 因子ずつ強め、他の 5 観点の変化を
試験日（対応のある 30 日 × 学習シード）で測る。B3 との対の差（95 % 信頼区間）。

  WORKERS=8 ../../carla-venv/bin/python rl_delivery/research/paper1/robustness_sweep.py [--methods B0,B3,B4F,B4FS] [--days 30]
"""
import argparse
import csv
import json
import math
import multiprocessing as mp
import os
import sys

sys.path.insert(0, os.getcwd())
CK = "rl_delivery/checkpoints/paper1/v2/%s/s%d/final.zip"
NET = {"B1": "B1", "B2": "B2", "B3": "B3", "B4": "B2", "B4F": "B3", "B4S": "B2", "B4FS": "B3"}
CONDITIONS = [("normal", {}),
              ("demand x1.5", {"rate_x": 1.5}), ("demand x2", {"rate_x": 2.0}),
              ("returns x3", {"burst": 3}), ("returns x6", {"burst": 6}),
              ("forecast error 20%", {"fc_err": 0.2}), ("forecast error 40%", {"fc_err": 0.4}),
              ("1 charger out", {"outage_n": 1}), ("2 chargers out", {"outage_n": 2})]
MEASURES = [("ontime30_per_h", "On-time/h", 2), ("ontime30_share", "On-time % of offered", 1),
            ("ready_time_mean_s", "Drop->ready s", 0), ("ready_time_p95_s", "Drop->ready p95 s", 0),
            ("recovery_fail_share", "Recovery fail %", 2), ("unresolved_share", "Unresolved @30 min %", 2),
            ("fleet_wh_per_delivery", "Fleet Wh/delivery", 0), ("latency_p95_ms", "Latency p95 ms", 0),
            ("deadline_miss_share", "Over 2 s deadline %", 2)]
PCT = ("ontime30_share", "recovery_fail_share", "unresolved_share", "deadline_miss_share")
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "robustness")


def job(a):
    m, cond, ts, day = a
    import warnings
    warnings.filterwarnings("ignore")
    from rl_delivery.paper1.evaluate import run_episode
    stress = dict(CONDITIONS)[cond] or None
    if m in ("B4", "B4F", "B4S", "B4FS", "B5"):
        from rl_delivery.paper1.rollout import make_rollout_method
        meth = make_rollout_method(m, CK % (NET[m], ts) if m in NET else None, world_name="v2")
        row, _ = run_episode(m, "S1_normal", day, log_decisions=False, world="v2", method=meth, stress=stress)
    else:
        row, _ = run_episode(m, "S1_normal", day, log_decisions=False, world="v2",
                             checkpoint=CK % (NET[m], ts) if m in NET else None, stress=stress)
    return {"method": m, "cond": cond, "ts": ts, "day": day,
            **{k: (float(row[k]) if row.get(k) is not None else None) for k, _l, _d in MEASURES}}


def ci(x):
    x = [v for v in x if v is not None and v == v]
    if len(x) < 2:
        return (x[0] if x else float("nan")), float("nan")
    mu = sum(x) / len(x)
    sd = (sum((y - mu) ** 2 for y in x) / (len(x) - 1)) ** 0.5
    return mu, 1.96 * sd / math.sqrt(len(x))


def summarise(rows, methods):
    # per (method, cond, day): average over training seeds / 学習シードで平均
    from collections import defaultdict
    acc = defaultdict(list)
    for r in rows:
        acc[(r["method"], r["cond"], r["day"])].append(r)
    day_mean = {k: {m: (sum(v[m] for v in vs if v[m] is not None) / max(1, sum(v[m] is not None for v in vs)))
                    for m, _l, _d in MEASURES} for k, vs in acc.items()}
    lines, table = [], []
    scale = lambda k: 100.0 if k in PCT else 1.0
    for cond, _s in CONDITIONS:
        days = sorted({k[2] for k in day_mean if k[1] == cond})
        if not days:
            continue
        lines.append("\n### %s (%d paired days)\n" % (cond, len(days)))
        lines.append("| Method | " + " | ".join(l for _k, l, _d in MEASURES) + " |")
        lines.append("|---" * (len(MEASURES) + 1) + "|")
        for m in methods:
            if (m, cond, days[0]) not in day_mean:
                continue
            cells = []
            for k, _l, dg in MEASURES:
                mu, _h = ci([day_mean[(m, cond, d)][k] for d in days if (m, cond, d) in day_mean])
                cell = ("%." + str(dg) + "f") % (mu * scale(k))
                if m != "B3" and ("B3", cond, days[0]) in day_mean:
                    dd, hh = ci([day_mean[(m, cond, d)][k] - day_mean[("B3", cond, d)][k] for d in days
                                 if (m, cond, d) in day_mean and ("B3", cond, d) in day_mean
                                 and day_mean[(m, cond, d)][k] is not None and day_mean[("B3", cond, d)][k] is not None])
                    if dd == dd:
                        sig = "*" if hh == hh and abs(dd) > hh else ""
                        cell += (" (%+." + str(dg) + "f%s)") % (dd * scale(k), sig)
                        table.append([cond, m, k, mu * scale(k), dd * scale(k), hh * scale(k)])
                else:
                    table.append([cond, m, k, mu * scale(k), None, None])
                cells.append(cell)
            lines.append("| %s | %s |" % (m, " | ".join(cells)))
    head = ("# Paper 1 robustness sweep (evaluation point 6)\n\nS1 normal, world v2, test days 1000-%d, learned "
            "methods averaged over training seeds 0-2. Cell = mean (difference vs B3, * = 95 %% CI excludes 0).\n"
            % (999 + len({r["day"] for r in rows})))
    return head + "\n".join(lines) + "\n", table


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--methods", default="B0,B3,B4F,B4FS")
    ap.add_argument("--days", type=int, default=30)
    ap.add_argument("--conditions", default="", help="comma list of condition names (default: all)")
    a = ap.parse_args()
    methods = [m for m in a.methods.split(",") if m]
    conds = [c for c, _s in CONDITIONS if not a.conditions or c in a.conditions.split(",")]
    os.makedirs(OUT, exist_ok=True)
    path = os.path.join(OUT, "rows.json")
    old = json.load(open(path)) if os.path.exists(path) else []
    have = {(r["method"], r["cond"], r["ts"], r["day"]) for r in old}
    jobs = [(m, c, ts, d) for m in methods for c in conds for ts in ((0, 1, 2) if m in NET else (0,))
            for d in range(1000, 1000 + a.days) if (m, c, ts, d) not in have]
    jobs.sort(key=lambda j: not j[0].startswith("B4"))   # long jobs first / 長い仕事から
    print("robustness sweep: %d new episodes (%d kept)" % (len(jobs), len(old)), flush=True)
    with mp.get_context("fork").Pool(int(os.environ.get("WORKERS", "6"))) as p:
        rows = old + p.map(job, jobs, chunksize=1)
    json.dump(rows, open(path, "w"))
    allm = [m for m in ("B0", "B1", "B2", "B3", "B5", "B4", "B4F", "B4S", "B4FS") if any(r["method"] == m for r in rows)]
    md, table = summarise(rows, allm)
    open(os.path.join(OUT, "summary.md"), "w").write(md)
    with open(os.path.join(OUT, "summary.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["condition", "method", "metric", "mean", "diff_vs_B3", "ci95_halfwidth"])
        w.writerows(table)
    print(md)

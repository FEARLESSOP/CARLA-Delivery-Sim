"""B4FS (fleet-aware predictive recovery scheduling on B3) settings, chosen on the validation days only
(7 situations x seeds 2020-2029, training seeds 0-2, as B4's tuning). Paired vs B3 and B4F.
Final design (deadline 1.5 s, anytime). Configs: S0 = scheduler candidates only (no fleet terms); S1 = fleet
terms 0.05 / 0.05; S2 = 0.1 / 0.1; R1 = S1 + robust rollouts (sd 0.15). Normal validation days for all; the
robustness check (evaluation point 6) repeats B3, S1 and R1 on 5 validation days per situation with a 30 %
forecast error. Per-day rows are saved to tuning_b4fs_validation.json.
B4FS（B3 上の艦隊考慮の予測的回収計画）の設定を検証日のみで選ぶ。B3・B4F と対にして比較。
  ../../carla-venv/bin/python rl_delivery/research/paper1/tuning_b4fs_validation.py > rl_delivery/research/paper1/tuning_b4fs_validation.log
"""
import json
import math
import multiprocessing as mp
import os
import sys

sys.path.insert(0, os.getcwd())
CK = "rl_delivery/checkpoints/paper1/v2/%s/s%d/final.zip"
CONF = {"S0": {"fleet_w": {}}, "S1": {"fleet_w": {"order": 0.05, "pod": 0.05}},
        "S2": {"fleet_w": {"order": 0.1, "pod": 0.1}},
        "R1": {"fleet_w": {"order": 0.05, "pod": 0.05}, "robust_sd": 0.15}}
FC = {"fc_err": 0.3}                                # robustness check / 頑健性の確認
V_FC = ["B3", "B4FS_S1", "B4FS_R1"]
DAYS_FC = range(2020, 2025)
V = ["B3", "B4F"] + ["B4FS_" + c for c in CONF]
SC = ["S1_normal", "S2_rush_hour", "S3_pod_delay", "S4_station_outage", "S5_high_wind", "S6_burst_returns",
      "S7_unseen_customers"]
DAYS = range(2020, 2030)
SEEDS = (0, 1, 2)
KEYS = ("ontime30_per_h", "delivered_per_h", "ready_time_mean_s", "to_next", "to_next2", "to_station",
        "pod_wait_min", "order_wait_min", "latency_mean_ms", "lead_mean_s", "ontime30_share", "ready_time_p95_s",
        "recovery_fail_share", "unresolved_share", "fleet_wh_per_delivery", "latency_p95_ms", "deadline_miss_share")


def job(a):
    v, ts, scen, day, fc = a
    import warnings
    warnings.filterwarnings("ignore")
    from rl_delivery.paper1.evaluate import run_episode
    stress = FC if fc else None
    if v == "B3":
        row, _ = run_episode("B3", scen, day, log_decisions=False, world="v2", checkpoint=CK % ("B3", ts), stress=stress)
    else:
        from rl_delivery.paper1.rollout import make_rollout_method
        name, kw = (v, {}) if v == "B4F" else ("B4FS", dict(CONF[v.split("_")[1]]))
        m = make_rollout_method(name, CK % ("B3", ts), world_name="v2", **kw)
        row, _ = run_episode(name, scen, day, log_decisions=False, world="v2", method=m, stress=stress)
    return v, ts, scen, day, fc, {k: (float(row[k]) if row.get(k) is not None else None) for k in KEYS}


def ci(x):
    mu = sum(x) / len(x)
    se = (sum((y - mu) ** 2 for y in x) / (len(x) - 1)) ** 0.5 / math.sqrt(len(x))
    return mu, 1.97 * se


def report(R, V, DAYS, label):
    keys = [(ts, s, d) for ts in SEEDS for s in SC for d in DAYS]
    print("== %s: validation days (7 situations x %d days) x training seeds 0-2 = %d paired days" % (
        label, len(DAYS), len(keys)))
    for v in V:
        g = lambda k, m, vv=v: float(R[(vv,) + k][m] or 0.0)
        mean = lambda m: sum(g(k, m) for k in keys) / len(keys)
        out = ("%-8s on-time %6.2f (%.1f %%)  ready %4.0f s (p95 %4.0f)  fail %.2f %% unres %.2f %%  %3.0f Wh/deliv  "
               "p95 %4.0f ms miss %.1f %%  next %.1f next2 %.1f stn %.1f  pod wait %4.1f min  order wait %5.0f min") % (
            v, mean("ontime30_per_h"), 100 * mean("ontime30_share"), mean("ready_time_mean_s"), mean("ready_time_p95_s"),
            100 * mean("recovery_fail_share"), 100 * mean("unresolved_share"), mean("fleet_wh_per_delivery"),
            mean("latency_p95_ms"), 100 * mean("deadline_miss_share"), mean("to_next"), mean("to_next2"),
            mean("to_station"), mean("pod_wait_min"), mean("order_wait_min"))
        for ref in ("B3", "B4F"):
            if ref == v or (ref,) + keys[0] not in R:
                continue
            do, co = ci([g(k, "ontime30_per_h") - float(R[(ref,) + k]["ontime30_per_h"]) for k in keys])
            dr, cr = ci([g(k, "ready_time_mean_s") - float(R[(ref,) + k]["ready_time_mean_s"] or 0) for k in keys])
            dw, cw = ci([g(k, "order_wait_min") - float(R[(ref,) + k]["order_wait_min"] or 0) for k in keys])
            out += " | vs %s: on-time %+.2f ± %.2f, ready %+.0f ± %.0f s, order wait %+.0f ± %.0f min" % (ref, do, co, dr, cr, dw, cw)
        print(out, flush=True)


def report_saved():
    """Report from the saved per-day rows (no rerun). / 保存済みの結果から報告"""
    rows = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "tuning_b4fs_validation.json")))
    for fc, vs, days in ((False, V, DAYS), (True, V_FC, DAYS_FC)):
        R = {(r["v"], r["ts"], r["scen"], r["day"]): r for r in rows if (r["fc_err"] > 0) == fc}
        report(R, vs, days, "forecast error %.0f %%" % (100 * FC["fc_err"]) if fc else "normal")


if __name__ == "__main__":
    if "--report" in sys.argv:
        report_saved()
        sys.exit(0)
    jobs = [(v, ts, s, d, False) for v in V for ts in SEEDS for s in SC for d in DAYS]
    jobs += [(v, ts, s, d, True) for v in V_FC for ts in SEEDS for s in SC for d in DAYS_FC]
    jobs.sort(key=lambda j: not j[0].startswith("B4"))   # long jobs first / 長い仕事から
    with mp.get_context("fork").Pool(int(os.environ.get("WORKERS", "6"))) as p:
        res = p.map(job, jobs, chunksize=1)
    json.dump([{"v": v, "ts": ts, "scen": s, "day": d, "fc_err": FC["fc_err"] if fc else 0.0, **r}
               for v, ts, s, d, fc, r in res],
              open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "tuning_b4fs_validation.json"), "w"))
    for fc, vs, days in ((False, V, DAYS), (True, V_FC, DAYS_FC)):
        R = {(v, ts, s, d): r for v, ts, s, d, f, r in res if f == fc}
        report(R, vs, days, "forecast error %.0f %%" % (100 * FC["fc_err"]) if fc else "normal")

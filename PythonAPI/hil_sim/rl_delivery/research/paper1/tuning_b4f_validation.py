"""B4F (B4 on B3) sanity check on the validation days only (7 situations x seeds 2020-2029, as B4's
tuning), training seeds 0-2. No setting is tuned here: B4F uses the final B4's settings. Paired vs B3.
B4F（B3 上の B4）の検証日での確認。設定は調整しない（最終 B4 と同じ）。B3 と対にして比較。
  ../../carla-venv/bin/python rl_delivery/research/paper1/tuning_b4f_validation.py > rl_delivery/research/paper1/tuning_b4f_validation.log
"""
import math
import multiprocessing as mp
import os
import sys

sys.path.insert(0, os.getcwd())
CK = "rl_delivery/checkpoints/paper1/v2/%s/s%d/final.zip"
V = ["B3", "B4", "B4F"]
SC = ["S1_normal", "S2_rush_hour", "S3_pod_delay", "S4_station_outage", "S5_high_wind", "S6_burst_returns",
      "S7_unseen_customers"]
DAYS = range(2020, 2030)
SEEDS = (0, 1, 2)


def job(a):
    v, ts, scen, day = a
    import warnings
    warnings.filterwarnings("ignore")
    from rl_delivery.paper1.evaluate import run_episode
    if v == "B3":
        row, _ = run_episode("B3", scen, day, log_decisions=False, world="v2", checkpoint=CK % ("B3", ts))
    else:
        from rl_delivery.paper1.rollout import make_rollout_method
        m = make_rollout_method(v, CK % ("B2" if v == "B4" else "B3", ts), world_name="v2")
        row, _ = run_episode(v, scen, day, log_decisions=False, world="v2", method=m)
    return v, ts, scen, day, row


def ci(x):
    mu = sum(x) / len(x)
    se = (sum((y - mu) ** 2 for y in x) / (len(x) - 1)) ** 0.5 / math.sqrt(len(x))
    return mu, 1.98 * se


if __name__ == "__main__":
    jobs = [(v, ts, s, d) for v in V for ts in SEEDS for s in SC for d in DAYS]
    with mp.get_context("fork").Pool(int(os.environ.get("WORKERS", "6"))) as p:
        res = p.map(job, jobs, chunksize=1)
    R = {(v, ts, s, d): r for v, ts, s, d, r in res}
    keys = [(ts, s, d) for ts in SEEDS for s in SC for d in DAYS]
    print("validation days (7 situations x seeds 2020-2029) x training seeds 0-2 = %d paired days" % len(keys))
    for v in V:
        g = lambda k, m, vv=v: float(R[(vv,) + k][m])
        on = [g(k, "ontime30_per_h") for k in keys]
        rd = [g(k, "ready_time_mean_s") for k in keys]
        st = [g(k, "to_station") for k in keys]
        lat = [g(k, "latency_mean_ms") for k in keys]
        do, co = ci([g(k, "ontime30_per_h") - float(R[("B3",) + k]["ontime30_per_h"]) for k in keys])
        dd, cd = ci([g(k, "delivered_per_h") - float(R[("B3",) + k]["delivered_per_h"]) for k in keys])
        dr, cr = ci([g(k, "ready_time_mean_s") - float(R[("B3",) + k]["ready_time_mean_s"]) for k in keys])
        print("%-4s on-time %6.2f  ready %4.0f s  to-station %.2f  %.0f ms | vs B3: on-time %+.2f ± %.2f, "
              "delivered %+.2f ± %.2f, ready %+.0f ± %.0f s" % (v, sum(on) / len(on), sum(rd) / len(rd),
                                                           sum(st) / len(st), sum(lat) / len(lat), do, co, dd, cd, dr, cr))

"""CARLA calibration of the rollout methods' practice-world copy (2026-12-03).

The rollout methods (B5, RAMPPO-S = B4S, FA-RAMPPO-S = B4FS, also B4 / B4F) imagine the next minutes in a copy of
the practice world. In CARLA that copy's pod did not behave like the live pod: it followed the practice pod rule
(locker trips, charging) instead of the live plan, and it knew neither the drone launches still to do at the
current stop, nor the work at each stop, the landing spacing or the real road times. So in CARLA the copy expected
the pod at a later stop about twice as early as it came (seeds 7-8: predicted 124 s, real 233 s).

  measure  <run dir> [...]   constants from CARLA event logs (a calibration seed, never a test seed):
                             launch_s  median gap between two drone launches at one stop
                             stop_s    median arrive -> drive at a face-to-face stop with no landing
                             arrive_s  median pod arrival -> first drone landed, drones already waiting
                             land_s    median gap between two landings at one stop
                             time_x    CARLA leg time / the copy's route time for the same legs (ratio of sums)
                             -> rl_delivery/paper1/carla_cal.json (read by delivery/paper1_bridge.py)
  check    <runs.json> [--methods B0,B2,B3] [--seeds 7 8] [--cal]
                             replays the recorded decision snapshots in the copy (choice and later choices
                             "pod"/"pod_next" as recorded) and compares the copy's drop -> docked time with the
                             real drop -> landed time; --cal applies carla_cal.json (as the bridge does)

CARLA 較正（ロールアウト手法の練習世界の複製）。measure：較正用シード（試験シード以外）の CARLA イベントログから
定数を求め carla_cal.json に書く。check：記録したスナップショットを複製で再生し、予測と実際の回収時間を比べる。

  ../../carla-venv/bin/python rl_delivery/research/paper1/carla_calibrate.py measure data/delivery/<run>
  ../../carla-venv/bin/python rl_delivery/research/paper1/carla_calibrate.py check \
      rl_delivery/research/paper1/carla_all_v2/carla_all_runs.json --methods B0,B2,B3 --cal
"""
import argparse
import csv
import json
import math
import os
import re
import statistics as st
import sys
import warnings

HIL = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))
sys.path.insert(0, HIL)
OUT = os.path.join(HIL, "rl_delivery", "paper1", "carla_cal.json")


def events(run):
    with open(os.path.join(run, "events.csv")) as f:
        return list(csv.DictReader(f))


def _d(e):
    m = re.match(r"D(\d+)", e.get("detail") or "")
    return m.group(1) if m else None


def _xy(e):
    try:
        return float(e["x"]), float(e["y"])
    except (TypeError, ValueError):
        return None


def measure_run(run, planners):
    """Samples of every constant from one run's events.csv. / 1 回の実行から各定数の標本"""
    out = {"launch_s": [], "stop_s": [], "arrive_s": [], "land_s": [], "legs": []}
    by_van = {}
    for e in events(run):
        if e.get("van"):
            by_van.setdefault(e["van"], []).append(e)
    for van, ev in by_van.items():
        last_launch, last_arrive, leg, waiting = None, None, None, set()
        stop_land, last_home, n_drive = False, None, 0
        for e in ev:
            t, k = float(e["sim_t"]), e["event"]
            if k == "drone_launch" and e.get("order"):
                if last_launch is not None and last_launch[1] == n_drive and t - last_launch[0] < 120.0:
                    out["launch_s"].append(t - last_launch[0])     # same stop / 同じ停車地
                last_launch = (t, n_drive)
            elif k == "drive":
                if last_arrive is not None and leg is None and "face_to_face" in last_arrive[2] and not stop_land:
                    out["stop_s"].append(t - last_arrive[0])
                n_drive += 1
                leg = (t, last_arrive[1] if last_arrive is not None else None)
            elif k == "arrive":
                xy = _xy(e)
                if leg is not None and leg[1] is not None and xy is not None:
                    out["legs"].append((int(van), leg[1], xy, t - leg[0]))
                leg = None
                last_arrive = (t, xy, e.get("detail") or "", set(waiting))
                stop_land, last_home = False, None
            elif k == "drone_waiting" and _d(e):
                waiting.add(_d(e))
            elif k == "drone_home" and _d(e):
                if last_arrive is not None and leg is None:
                    if _d(e) in last_arrive[3] and last_home is None:
                        out["arrive_s"].append(t - last_arrive[0])
                    if last_home is not None and _d(e) in waiting:
                        out["land_s"].append(t - last_home)
                    stop_land, last_home = True, t
                waiting.discard(_d(e))
    return out


def copy_time(planners, zone, a, b):
    from rl_delivery.paper1.snapshot import SnapshotPlanner
    if zone not in planners:
        planners[zone] = SnapshotPlanner("B0", 0, zone=zone if zone in (1, 2, 3) else 1)
    pl = planners[zone]
    w = pl.w
    return w.route(pl._node(a), pl._node(b)) / w.pod_speed()


def cmd_measure(a):
    planners, acc = {}, {"launch_s": [], "stop_s": [], "arrive_s": [], "land_s": [], "legs": []}
    for run in a.runs:
        r = measure_run(run, planners)
        for k in acc:
            acc[k] += r[k]
    legs = [(z, p, q, dt) for z, p, q, dt in acc["legs"] if dt > 5.0 and math.dist(p, q) > 30.0]
    real = sum(dt for *_x, dt in legs)
    cp = sum(copy_time(planners, z, p, q) for z, p, q, _dt in legs)
    res = {k: round(st.median(acc[k]), 1) for k in ("launch_s", "stop_s", "arrive_s", "land_s") if acc[k]}
    res["time_x"] = round(real / cp, 3) if cp > 0 else 1.0
    res["n"] = {k: len(acc[k]) for k in ("launch_s", "stop_s", "arrive_s", "land_s")}
    res["n"]["legs"] = len(legs)
    res["runs"] = [os.path.basename(os.path.normpath(r)) for r in a.runs]
    res["note"] = ("measured on a calibration seed outside the test seeds / 試験外の較正用シードで実測 "
                   "(rl_delivery/research/paper1/carla_calibrate.py)")
    print(json.dumps(res, indent=1))
    if not a.dry_run:
        with open(a.out, "w") as f:
            json.dump(res, f, indent=1)
        print("wrote", a.out)


def actual_times(run):
    od, pend, res = {}, {}, {}
    for e in events(run):
        t, k, van, d = float(e["sim_t"]), e["event"], e.get("van") or "", _d(e)
        if k == "drone_launch" and e.get("order") and d:
            od[(van, e["order"])] = d
        elif k == "delivered" and e.get("kind") == "drone" and (van, e.get("order")) in od:
            pend[(van, od[(van, e["order"])])] = t
        elif k == "drone_home" and d and (van, d) in pend:
            t0 = pend.pop((van, d))
            res[(van, d, round(t0))] = t - t0
    return res


def cmd_check(a):
    warnings.filterwarnings("ignore")
    from rl_delivery import env_fleet as F
    from rl_delivery.paper1 import env as E
    from rl_delivery.paper1.rollout import clone_world
    from rl_delivery.paper1.snapshot import SnapshotPlanner
    cal = None
    if a.cal:
        with open(a.cal_file) as f:
            c = json.load(f)
        cal = {k: float(c[k]) for k in ("time_x", "launch_s", "stop_s", "arrive_s", "land_s")}
    with open(a.runs_json) as f:
        runs = json.load(f)["runs"]
    methods = a.methods.split(",")
    planners, rows = {}, []
    env = E.Paper1RecoveryEnv(world="v2")
    for r in runs:
        if not r.get("ok") or r["method"] not in methods or (a.seeds and r["order_seed"] not in a.seeds):
            continue
        run = r["run"] if os.path.isabs(r["run"]) else os.path.join(HIL, "data", "delivery", r["run"])
        act = actual_times(run)
        with open(os.path.join(run, "paper1_decisions.json")) as f:
            decs = json.load(f)
        for x in decs:
            if not x.get("applied") or x["choice"] not in ("pod", "pod_next", "pod_next2"):
                continue
            real = None
            for dt in (0, -1, 1):
                real = real or act.get((str(x["van"]), str(x["drone"]), round(x["t"]) + dt))
            if real is None:
                continue
            z = int(x["van"]) if x["van"] in (1, 2, 3) else 1
            if z not in planners:
                planners[z] = SnapshotPlanner("B5" if cal else "B0", 0, zone=z)
            snap = dict(x["snapshot"])
            if cal:
                snap["cal"] = cal
            w, d = planners[z].build(snap)
            opt = ("pod", {"pod": 0, "pod_next": 1, "pod_next2": 2}[x["choice"]])
            preds = []
            for s in range(a.samples):
                c = clone_world(w, 1000 + s)
                cd = c.drones[d["id"]]
                env.world, env.cur, env._acc_not_ready = c, ("drone", cd, F.D_AFTER), 0.0
                c.recover(cd, opt)
                env.cur = env._advance()
                t0 = c.t
                while env.cur is not None and c.t < t0 + 1800 and not any(e[0] == cd["id"] for e in c.p1["ready_events"]):
                    env.step(0)
                ev = [e for e in c.p1["ready_events"] if e[0] == cd["id"]]
                if ev:
                    preds.append(ev[0][2] - ev[0][1])
            if preds:
                rows.append({"method": r["method"], "seed": r["order_seed"], "choice": x["choice"], "real": real,
                             "copy": st.mean(preds), "parked": x["snapshot"]["pod"].get("driving_to") is None})
    print("copy%s vs CARLA, drop -> docked/landed (s) / 複製と CARLA の回収時間" % (" (calibrated)" if cal else ""))
    for ch in ("pod", "pod_next", "pod_next2"):
        for pk in (True, False):
            xs = [r for r in rows if r["choice"] == ch and r["parked"] == pk]
            if xs:
                print("  %-9s pod %-7s n=%3d real %6.1f copy %6.1f  mean err %+6.1f  median err %+6.1f" % (
                    ch, "parked" if pk else "driving", len(xs), st.mean(r["real"] for r in xs),
                    st.mean(r["copy"] for r in xs), st.mean(r["real"] - r["copy"] for r in xs),
                    st.median(r["real"] - r["copy"] for r in xs)))
    if rows:
        print("  ALL n=%d real %.1f copy %.1f  mean err %+.1f  median err %+.1f  median |err| %.1f" % (
            len(rows), st.mean(r["real"] for r in rows), st.mean(r["copy"] for r in rows),
            st.mean(r["real"] - r["copy"] for r in rows), st.median(r["real"] - r["copy"] for r in rows),
            st.median(abs(r["real"] - r["copy"]) for r in rows)))
    if a.json:
        with open(a.json, "w") as f:
            json.dump(rows, f, indent=1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    m = sub.add_parser("measure")
    m.add_argument("runs", nargs="+")
    m.add_argument("--out", default=OUT)
    m.add_argument("--dry-run", action="store_true")
    c = sub.add_parser("check")
    c.add_argument("runs_json")
    c.add_argument("--methods", default="B0,B2,B3")
    c.add_argument("--seeds", type=int, nargs="*")
    c.add_argument("--cal", action="store_true")
    c.add_argument("--cal-file", default=OUT)
    c.add_argument("--samples", type=int, default=3)
    c.add_argument("--json", default=None)
    a = ap.parse_args()
    os.chdir(HIL)
    cmd_measure(a) if a.cmd == "measure" else cmd_check(a)


if __name__ == "__main__":
    main()

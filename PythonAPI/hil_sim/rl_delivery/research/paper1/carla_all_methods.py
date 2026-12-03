"""Paper 1 in CARLA: every recovery method (the sim's own rule, B0-B5) on the same OitaKosen
settings, several order seeds, one run per method and seed, saved after every run.

  ../../carla-venv/bin/python rl_delivery/research/paper1/carla_all_methods.py \
      --seeds 7 8 9 10 --sim-minutes 45 --speed 2 --deadline "2026-12-02 07:45" --out <dir>

Settings as carla_ab_run.py (3 LastMile pods, 90 % drone orders, the "typical" drone hardware the
methods learned on, 4 random charging stations, scripted drone flight so only the recovery choice
differs; B4F = B4 on B3, added 2026-12-02 with --methods ... B4F). Per order seed the pipeline is relaunched once with that seed; the methods are then
switched live (only the delivery helper restarts) in a shuffled order (fixed per seed), so a slow
drift of the CARLA session does not favour one method. Learned methods (B1-B4, B4F) use training seed
(order seed - 7) mod 3. A run ends after the same SIMULATED time for every method (state.json "t"),
with a wall-clock cap; the fast-forward (--speed) changes only the sleep between steps, not the data.
Every finished run is appended to <out>/carla_all_runs.json at once; a run whose helper or CARLA
dies is retried once after a relaunch. No new run starts if it cannot end before --deadline.

全手法（既定ルール・B0〜B5）を OitaKosen の同じ設定で、複数の注文シードで 1 回ずつ CARLA で走らせる。
各実行は同じシミュレーション時間で終わり、終わるたびに結果を保存する。
"""
import argparse
import json
import os
import random
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
HIL = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, HIL)
sys.path.insert(0, HERE)
import launch_options as L          # noqa: E402
import pipeline_control as pc       # noqa: E402
import carla_ab_run as AB           # noqa: E402  (summarise, delivery_procs, newest_run, wait_for)

STATE = os.path.join(HIL, "data", "delivery_live", "state.json")
METHODS = ["off", "B0", "B1", "B2", "B3", "B4", "B5"]


def log(*a):
    print(time.strftime("%m-%d %H:%M:%S"), *a, flush=True)


def carla_up():
    out = subprocess.run(["ps", "-eo", "args"], capture_output=True, text=True).stdout
    return any("CarlaUE4-Linux-Shipping" in l and "ps -eo" not in l for l in out.splitlines())


def sim_t():
    try:
        return float(json.load(open(STATE)).get("t", 0.0))
    except (OSError, ValueError):
        return None


def ours(extra, args):
    """True when a delivery helper's command line has this run's order seed (``--seed N`` of ``extra``),
    so a helper of another seed (e.g. a relaunch still under way) is never taken for ours.
    この実行の注文シードを持つ配達ヘルパーか（別シードの再起動を取り違えない）。"""
    t = extra.split()
    tok = " --seed %s " % t[t.index("--seed") + 1] if "--seed" in t else " %s " % t[0]
    return tok in " %s " % args


def relaunch(extra, speed):
    o = L.load_saved()
    o.update(map="OitaKosen", delivery=3, minipod_hubs=0, charge_mode="random", charge_stations=4,
             policy_nav="off", policy_drive="off", paper1_recovery="off", delivery_args=extra,
             sim_fps=30, sim_speed=speed, road_overlay=False)
    o = L.clean(o)
    old = {p for p, _ in AB.delivery_procs()}
    pc.request(pc.LAUNCH_PATH, "relaunch", options=o)
    log("relaunch requested:", extra, "speed", speed)
    AB.wait_for(lambda: [p for p in AB.delivery_procs() if p[0] not in old and ours(extra, p[1])],
                900, "the relaunch")
    time.sleep(40)


def switch(method, ckpt_seed, extra):
    before = {p for p, _ in AB.delivery_procs()}
    req = dict(vans=3, lmh=0, charge_stations=4, charge_mode="random", paper1_recovery=method,
               paper1_seed=str(ckpt_seed))
    pc.request(pc.CONTROL_PATH, "delivery", **req)
    t = time.time()
    want = (lambda a: "--paper1-recovery" not in a) if method == "off" else \
        (lambda a: "--paper1-recovery %s" % method in a)
    procs = AB.wait_for(lambda: [p for p in AB.delivery_procs() if p[0] not in before and want(p[1])
                                 and ours(extra, p[1])], 300, "the delivery helper with %s" % method)
    time.sleep(15)
    return procs[0][0], AB.newest_run(t)


def run_one(method, ckpt_seed, extra, sim_minutes, wall_cap_min):
    pid, run = switch(method, ckpt_seed, extra)
    log("run %s (ckpt seed %d) started: pid %d, %s" % (method, ckpt_seed, pid, run))
    t_wall = time.time()
    last = None
    fresh = False                   # state.json may still hold the previous helper's clock / 前の実行の時刻が残る
    while True:
        time.sleep(20)
        if pid not in {p for p, _ in AB.delivery_procs()}:
            return run, "helper stopped early"
        if not carla_up():
            return run, "CARLA down"
        st = sim_t()
        if st is not None:
            if not fresh:
                fresh = st < 300.0
                continue
            last = st
            if st >= sim_minutes * 60:
                return run, None
        if time.time() - t_wall > wall_cap_min * 60:
            return run, "wall cap (sim t %.0f s)" % (last or -1)


def end_runs(extra):
    pc.request(pc.CONTROL_PATH, "delivery", vans=0, lmh=0, charge_stations=4, charge_mode="random",
               paper1_recovery="off", paper1_seed="0")
    try:
        AB.wait_for(lambda: not [p for p in AB.delivery_procs() if ours(extra, p[1])], 240, "runs to end")
    except SystemExit:
        pass
    time.sleep(5)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, nargs="+", default=[7, 8, 9, 10])
    ap.add_argument("--sim-minutes", type=float, default=45.0)
    ap.add_argument("--speed", type=float, default=2.0)
    ap.add_argument("--deadline", default=None, help="'YYYY-mm-dd HH:MM': no run starts that cannot end before it")
    ap.add_argument("--out", default=HERE)
    ap.add_argument("--methods", nargs="+", default=METHODS)
    # 2026-12-02 (user): the pod keeps working while its drones fly, as in the practice world
    # ポッドはドローン飛行中も自分の配達を続ける（練習世界と同じ）
    ap.add_argument("--drone-prob", type=float, default=0.9, help="share of drone orders / ドローン注文の割合")
    ap.add_argument("--pod-keeps-working", action="store_true",
                    help="delivery_sim --pod-keeps-working: drones launch first, the pod drives on to its own stops")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    out = os.path.join(a.out, "carla_all_runs.json")
    rec = json.load(open(out)) if os.path.exists(out) else {"settings": {}, "runs": []}
    rec["settings"] = {"map": "OitaKosen", "pods": 3, "drone_prob": 0.9, "hardware": "typical",
                       "charge_stations": 4, "sim_minutes": a.sim_minutes, "speed": a.speed, "seeds": a.seeds,
                       "methods": a.methods, "drone_flight": "scripted (policy_nav off)",
                       "ckpt_seed_rule": "(order seed - 7) mod 3", "drone_prob": a.drone_prob,
                       "pod_keeps_working": bool(a.pod_keeps_working)}
    done = {(r["order_seed"], r["method"]) for r in rec["runs"] if r.get("ok")}
    deadline = time.mktime(time.strptime(a.deadline, "%Y-%m-%d %H:%M")) if a.deadline else None
    est = None                      # wall minutes per run, measured / 1 回あたりの実時間（実測）
    for seed in a.seeds:
        extra = "--drone-prob %g --seed %d %s%s" % (a.drone_prob, seed, AB.TYPICAL,
                                                   " --pod-keeps-working" if a.pod_keeps_working else "")
        order = list(a.methods)
        random.Random(1000 + seed).shuffle(order)
        todo = [m for m in order if (seed, m) not in done]
        if not todo:
            continue
        ckpt = (seed - 7) % 3
        launched = False
        for m in todo:
            for attempt in (1, 2):
                need = (est or a.sim_minutes / max(a.speed, 0.5) + 6) + (8 if not launched else 0)
                if deadline and time.time() + need * 60 > deadline:
                    log("deadline: not starting %s seed %d (needs ~%.0f min)" % (m, seed, need))
                    json.dump(rec, open(out, "w"), indent=1)
                    end_runs(extra)
                    log("STOPPED_AT_DEADLINE")
                    return
                if not launched or not carla_up():
                    relaunch(extra, a.speed)
                    launched = True
                t0 = time.time()
                run, err = run_one(m, ckpt, extra, a.sim_minutes, a.sim_minutes / max(a.speed, 0.5) * 2.2 + 10)
                wall = (time.time() - t0) / 60.0
                if err is None:
                    est = wall if est is None else 0.7 * est + 0.3 * wall
                # the next switch (or end_runs) makes this helper write summary.json; read it then
                rec["runs"].append({"order_seed": seed, "method": m, "ckpt_seed": ckpt if m in ("B1", "B2", "B3", "B4", "B4F", "B4S", "B4FS") else None,
                                    "run": run, "error": err, "wall_min": round(wall, 1), "attempt": attempt,
                                    "ok": None})
                json.dump(rec, open(out, "w"), indent=1)
                log("run %s seed %d: %s (%.1f wall min)" % (m, seed, err or "done", wall))
                if err is None:
                    break
                launched = False        # relaunch before the retry / 再試行の前に再起動
        end_runs(extra)
        # summaries are written when each helper exits: collect them now / 終了時の summary.json を集める
        for r in rec["runs"]:
            if r["order_seed"] == seed and r["ok"] is None:
                p = r["run"]
                if p and os.path.exists(os.path.join(p, "summary.json")):
                    try:
                        r.update(AB.summarise(p))
                        r["ok"] = r["error"] is None
                    except Exception as exc:          # noqa: BLE001
                        r["ok"], r["error"] = False, "summary: %s" % exc
                else:
                    r["ok"] = False
                    r["error"] = r["error"] or "no summary.json"
        json.dump(rec, open(out, "w"), indent=1)
        log("seed %d finished: %d ok" % (seed, sum(1 for r in rec["runs"] if r["order_seed"] == seed and r["ok"])))
    log("ALL_DONE")


if __name__ == "__main__":
    main()

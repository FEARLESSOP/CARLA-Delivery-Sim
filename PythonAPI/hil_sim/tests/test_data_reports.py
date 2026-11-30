#!/usr/bin/env python3
"""data_reports.py and the dashboard's data-tab routes (/delivery/sessions,
/rl/nav/evals, /rl/state "info") on temporary folders: delivery runs from
summary.json or events.csv (live / stopped, manual delivery, Paper 1 CARLA arm),
the brain ``latest`` resolves to with its JSON and archived folders, the nav
check history, and the Paper 1 report's paired t-test. No sim, no CARLA.

  ../../carla-venv/bin/python tests/test_data_reports.py

データ系タブのレポートとルートの試験（一時フォルダ、シミュ・CARLA 不要）。
"""
import json
import os
import sys
import tempfile
import time

HIL = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HIL)

import data_reports  # noqa: E402

FAILS = []


def check(name, cond, detail=""):
    print(("  PASS  " if cond else "  FAIL  ") + name + (" | " + str(detail) if detail != "" else ""))
    if not cond:
        FAILS.append(name)


def write(path, text):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write(text)


HEAD = "sim_t,van,event,batch,order,kind,x,y,z,detail\n"
START = '0.0,,start,,,,,,,"Japan/Maps/OitaKosen/OitaKosen, 3 van(s), kinematic drone, seed=42, passive"\n'

print("=== delivery runs / 配送ラン ===")
tmp = tempfile.mkdtemp(prefix="data_reports_")
root = os.path.join(tmp, "data", "delivery")
p1 = os.path.join(tmp, "paper1")
# complete run: summary.json wins / 完了ラン
write(os.path.join(root, "20261120_155657", "events.csv"), HEAD + START + "10.0,1,delivered,1,1,drone,0,0,0,wait=50.0s\n")
write(os.path.join(root, "20261120_155657", "summary.json"), json.dumps(
    {"map": "Japan/Maps/OitaKosen/OitaKosen", "vans": 3, "seed": 10, "sim_seconds": 3600.0, "delivered": 56,
     "delivered_drone": 51, "delivered_face_to_face": 5, "failed": 1, "crashes": 4, "mean_wait_s": 457.5}))
# stopped manual-delivery run without a summary / 要約なしの手動配送
write(os.path.join(root, "20261125_120747", "events.csv"), HEAD + START.replace("OitaKosen/OitaKosen", "PasirRisTampines/PasirRisTampines")
      + '98.4,1,player_park,1,,,0,0,0,"parked"\n'
      + "131.6,2,delivered,2,6,face_to_face,0,0,0,wait=129.3s\n"
      + "175.4,1,delivered,1,1,drone,0,0,0,wait=175.3s\n"
      + '179.8,1,drone_crash,,,,0,0,0,"D1: collision"\n'
      + "1781.0,3,pod_stranded,,,,0,0,0,battery empty\n1790.0,3,pod_stranded,,,,0,0,0,battery empty\n")
old = time.time() - 3600
os.utime(os.path.join(root, "20261125_120747", "events.csv"), (old, old))
# live run (fresh events.csv) / 実行中
write(os.path.join(root, "20261126_101656", "events.csv"), HEAD + START + "5.0,1,failed,1,2,drone,0,0,0,\n")
write(os.path.join(root, "not_a_run", "events.csv"), HEAD)
write(os.path.join(p1, "carla_ab_typical_20261120_1727_seed10.json"), json.dumps(
    {"settings": {"hardware": "typical", "extra": "--seed 10"},
     "runs": {"B4": {"run": "20261120_155657"}, "off": {"run": "20261120_164216"}}}))

rep = data_reports.delivery_runs(root, p1)
runs = {r["stamp"]: r for r in rep["runs"]}
check("three runs, folder names that are not stamps skipped", sorted(runs) == ["20261120_155657", "20261125_120747", "20261126_101656"], sorted(runs))
check("newest first", [r["stamp"] for r in rep["runs"]][0] == "20261126_101656")
a = runs["20261120_155657"]
check("complete run reads summary.json", a["status"] == "complete" and a["delivered"] == 56 and a["delivered_drone"] == 51
      and a["delivered_pod"] == 5 and a["crashes"] == 4 and a["per_h"] == 56.0, a)
check("Paper 1 arm from carla_ab file", a["mode"] == "paper1" and a["paper1"]["seed"] == 10 and a["paper1"]["arm"] == "B4", a["paper1"])
check("map shortened", a["map"] == "OitaKosen")
b = runs["20261125_120747"]
check("stopped run without summary: counted from events.csv", b["status"] == "incomplete" and b["delivered"] == 2
      and b["delivered_drone"] == 1 and b["delivered_pod"] == 1 and b["crashes"] == 1, b)
check("manual delivery from player_* events", b["mode"] == "player" and b["player_events"] == 1)
check("events: map, sim time, mean wait, stranded pods", b["map"] == "PasirRisTampines" and b["sim_s"] == 1790.0
      and abs(b["mean_wait_s"] - 152.3) < 0.1 and b["stranded"] == 1, b)
c = runs["20261126_101656"]
check("fresh events.csv = live", c["status"] == "live" and c["failed"] == 1 and c["mode"] == "auto", c)
check("empty root gives no runs", data_reports.delivery_runs(os.path.join(tmp, "missing"))["runs"] == [])

print("=== brain info + nav checks / ブレイン情報と航法の確認 ===")
rl = os.path.join(tmp, "rl_delivery")
nav = os.path.join(rl, "checkpoints", "nav")
for i, st in enumerate((69998320, 70498324)):
    write(os.path.join(nav, "step_%09d.zip" % st), "x")
    os.utime(os.path.join(nav, "step_%09d.zip" % st), (old + i, old + i))
write(os.path.join(nav, "step_070498324.json"), json.dumps({"reached": 0.875, "route_margin": 8.0, "goal_route": True}))
write(os.path.join(nav, "after_margin8_20261125", "step_076398328.zip"), "x")
write(os.path.join(rl, "results", "train_state_nav.json"), json.dumps(
    {"brain": "nav", "running": False, "steps": 76482592, "checkpoint": "/x/step_076482592.zip", "t": 1.0}))
write(os.path.join(rl, "research", "baselines.csv"), "baseline,what,result,file\nnav_scripted,Scripted,\"19/20 landed\",\n")
info = data_reports.brain_info(rl, "nav")
check("latest = newest zip by mtime, with its JSON", info["latest"]["steps"] == 70498324
      and info["latest"]["metrics"]["route_margin"] == 8.0, info["latest"])
check("archived folder listed", info["archives"] == [{"name": "after_margin8_20261125", "count": 1, "first": 76398328, "last": 76398328}], info["archives"])
check("last run's checkpoint flagged as moved aside", info["last_run"]["steps"] == 76482592 and info["last_run"]["archived"] is True, info["last_run"])
check("baseline row from baselines.csv", info["baseline"]["result"] == "19/20 landed", info["baseline"])
check("brain without files", data_reports.brain_info(rl, "fleet")["latest"] is None)

write(os.path.join(rl, "research", "nav_detour_check.json"), json.dumps(
    {"step_066798316.zip": {"carla_trips_30": {"completed": 11, "crash_nofly": 11}, "detour_32": {"completed": 3}}}))
write(os.path.join(rl, "results", "nav_route_margin", "check_70.5M_m8.json"), json.dumps(
    {"step_070498324.zip": {"route": True, "route_margin": 8.0, "seeded": True,
                            "wind_0": {"detour_32": {"completed": 28}, "carla_trips_30_opensky": {"completed": 30}},
                            "wind_1": {"detour_32": {"completed": 22, "crash_nofly": 4}}}}))
write(os.path.join(rl, "results", "nav_carla_fail", "summary_wind0.json"), json.dumps(
    {"ckpt": "step_070498324.zip", "wind": 1.0, "counts": {"completed": 18, "crash_nofly": 6, "crash_obstacle": 6},
     "causes": {"d_brain_left_route": 4}, "rows": []}))
write(os.path.join(rl, "results", "nav_carla_fail", "summary_practice_wind1.json"), json.dumps(
    {"ckpt": "step_070498324.zip", "wind": 1.0, "counts": {}, "practice_counts": {"completed": 19, "crash_nofly": 5}}))
ev = data_reports.nav_evals(rl)
check("old check: one 'mixed' wind row", any(r["steps"] == 66798316 and r["wind"] == "mixed"
                                              and r["sets"]["carla_trips_30"]["completed"] == 11 for r in ev["checks"]), ev["checks"])
m8 = [r for r in ev["checks"] if r["steps"] == 70498324]
check("margin check: one row per wind with margin", sorted(r["wind"] for r in m8) == ["0", "1"]
      and all(r["route_margin"] == 8.0 for r in m8), m8)
check("open-sky set kept", any("carla_trips_30_opensky" in r["sets"] for r in m8))
an = {a["file"].split("/")[-1]: a for a in ev["analyses"]}
check("wind from the file name for wind0 runs", an["summary_wind0.json"]["wind"] == 0.0 and an["summary_wind0.json"]["trips"] == 30, an.get("summary_wind0.json"))
check("practice summary uses practice_counts", an["summary_practice_wind1.json"]["kind"] == "practice"
      and an["summary_practice_wind1.json"]["counts"]["completed"] == 19)
check("latest + its margin reported", ev["latest_steps"] == 70498324 and ev["latest_margin"] == 8.0)

print("=== Paper 1 t-test / t 検定 ===")
from rl_delivery.paper1 import report  # noqa: E402
for df, t, p in ((1, 2.0, 0.2952), (2, 2.0, 0.1835), (3, 2.0, 0.1393), (4, 2.0, 0.1161), (5, 2.0, 0.1019), (3, 0.0, 1.0)):
    got = report._t_two_sided(t, df)
    check("t=%.1f df=%d -> p %.4f" % (t, df, p), abs(got - p) < 2e-4, got)
carla = [{"file": "f%d" % s, "hardware": "typical", "b4": "B4", "seed": s,
          "runs": {"B4": {"mean_wait_s": 500.0 - d}, "off": {"mean_wait_s": 500.0}}}
         for s, d in ((7, 57.3), (8, 218.9), (9, 66.3), (10, 75.7))]
carla.append({"file": "old", "hardware": "typical", "b4": "B4conf", "seed": 7, "runs": {"B4": {}, "off": {}}})
cc = report._carla_combined(carla)
w = next(r for r in cc["rows"] if r["metric"] == "mean_wait_s")
check("combined: 4 days, the first B4 left out", cc["n"] == 4 and cc["seeds"] == [7, 8, 9, 10], cc["seeds"])
check("order wait mean -104.6 s, p 0.07 (as in PAPER1_BASELINES.md)", abs(w["mean"] + 104.55) < 0.01 and abs(w["p"] - 0.072) < 0.002, w)

print("=== routes / ルート ===")
import dashboard  # noqa: E402
dashboard.DELIVERY_RUNS_DIR, dashboard.PAPER1_RES, dashboard.RL_DIR = root, p1, rl
cl = dashboard.app.test_client()
r = cl.get("/delivery/sessions")
check("/delivery/sessions 200 with runs", r.status_code == 200 and len(r.get_json()["runs"]) == 3, r.status_code)
r = cl.get("/rl/nav/evals")
check("/rl/nav/evals 200 with checks", r.status_code == 200 and len(r.get_json()["checks"]) >= 3 and r.get_json()["latest_margin"] == 8.0)
dashboard.RL_RES = os.path.join(rl, "results")
r = cl.get("/rl/state?brain=nav")
check("/rl/state carries info.latest", r.status_code == 200 and r.get_json()["info"]["latest"]["steps"] == 70498324, r.get_json().get("info"))

print("\n%d failure(s)" % len(FAILS) if FAILS else "\nall passed / 全て合格")
sys.exit(1 if FAILS else 0)

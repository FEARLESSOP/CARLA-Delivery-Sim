#!/usr/bin/env python3
"""research_runs.py, rl_delivery/research/run_job.py (export only) and the dashboard's research routes
(/rl/studies, /rl/runs, /rl/runs/<id>, stop, file, zip, /research) on temporary folders with synthetic
evaluator files. No sim, no CARLA, no systemd unit is started (launch=False, systemctl stubbed).

  ../../carla-venv/bin/python tests/test_research_runs.py

研究実行（research_runs.py・run_job.py の書き出し・ダッシュボードのルート）の試験。一時フォルダと
合成した評価ファイルを使い、シミュ・CARLA・systemd ユニットは使わない。
"""
import csv
import io
import json
import math
import os
import subprocess
import sys
import tempfile
import zipfile

HIL = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HIL)

import research_runs as R  # noqa: E402

FAILS = []


def check(name, cond, detail=""):
    print(("  PASS  " if cond else "  FAIL  ") + name + (" | " + str(detail) if detail != "" else ""))
    if not cond:
        FAILS.append(name)


tmp = tempfile.mkdtemp(prefix="research_runs_test_")
R.RUNS_DIR = os.path.join(tmp, "runs_ui")
R.P1_RES = os.path.join(tmp, "paper1")                  # imported history reads this / 過去の結果の読込先
os.makedirs(os.path.join(R.P1_RES, "carla_all"))
R.unit_active = lambda unit: False                      # no systemd in the test / systemd を使わない
R.active_research_units = lambda: []
BUSY = {"v": None}
R.carla_busy = lambda fresh=False: BUSY["v"]

print("=== statistics / 統計 ===")
check("t 0.975 df 29 = 2.045", abs(R.t_ppf975(29) - 2.0452) < 1e-3, R.t_ppf975(29))
check("t 0.975 df 1 = 12.706", abs(R.t_ppf975(1) - 12.706) < 1e-2, R.t_ppf975(1))
check("p(t = 2.045, df 29) = 0.05", abs(R.t_p_two_sided(2.0452, 29) - 0.05) < 1e-3)
mu, h, n, s = R.mean_ci([1.0, 2.0, 3.0, 4.0])
check("mean_ci of 1..4", abs(mu - 2.5) < 1e-12 and n == 4 and abs(h - 3.1824 * s / 2.0) < 1e-3, (mu, h, n, s))
check("mean_ci drops None / NaN", R.mean_ci([1.0, None, float("nan"), 3.0])[2] == 2)
# Wilcoxon, normal approximation: d = 1..10 all positive -> W+ = 55, mu 27.5, var 96.25, z 2.803, p 0.00506
check("Wilcoxon all-positive 1..10", abs(R.wilcoxon_p(list(range(1, 11))) - 0.005062) < 1e-4,
      R.wilcoxon_p(list(range(1, 11))))
check("Wilcoxon with ties and zeros", 0.0 < R.wilcoxon_p([0, 1, 1, -1, 2, 2, 3]) < 1.0)
pr = R.paired([5.0, 6.0, 7.0, 8.0], [4.0, 4.5, 6.5, 6.0])
check("paired diff and p", abs(pr["diff"] - 1.25) < 1e-12 and 0.0 < pr["p_t"] < 0.1 and pr["n"] == 4, pr)

print("=== registry / 登録 ===")
st = {s["id"]: s for s in R.studies()}
check("two studies", set(st) == {"paper1", "paper2"})
p1m = {m["id"]: m for m in st["paper1"]["methods"]}
check("Paper 1 methods B0-B5 + B4F + B4S + B4FS + POD + B4conf + off",
      set(p1m) == {"B0", "B1", "B2", "B3", "B4", "B4F", "B4S", "B4FS", "B5", "POD", "B4conf", "off"})
check("POD and B4conf hidden", p1m["POD"]["hidden"] and p1m["B4conf"]["hidden"] and not p1m["B4"]["hidden"])
check("B4conf not runnable anywhere", p1m["B4conf"]["worlds"] == [])
check("Paper 2 CARLA world unavailable with a reason",
      any(w["id"] == "carla" and not w["available"] and w["busy_reason"] for w in st["paper2"]["worlds"]))
BUSY["v"] = "experiment unit p1-carla-all is running"
check("Paper 1 CARLA busy_reason filled", next(w for w in R.studies()[0]["worlds"] if w["id"] == "carla")["busy_reason"]
      == BUSY["v"])

print("=== validation / 要求の確認 ===")
cfg, err = R.validate({"study": "paper1", "world": "practice", "type": "comparison", "methods": ["B0", "B2"],
                       "params": {"seeds": 2, "scenarios": ["S1_normal"], "workers": 2}})
check("comparison B0+B2 valid", err is None, err)
check("defaults filled, train seeds trimmed to one", cfg["params"]["world_version"] == "v2"
      and cfg["params"]["train_seeds"] == ["0"], cfg["params"])
check("first_seed 1000 and memory pause default", cfg["params"]["first_seed"] == 1000
      and cfg["params"]["min_free_mem_gb"] == 4.0, cfg["params"])
check("tags as the published runs", cfg["tags"] == {"B0": ["B0_v2"], "B2": ["B2_s0_v2"]}, cfg["tags"])
cfg, err = R.validate({"study": "paper1", "world": "practice", "type": "multiseed", "methods": "all"})
check("multiseed all = visible practice methods, 3 training seeds", err is None
      and cfg["methods"] == ["B0", "B1", "B2", "B3", "B4", "B4F", "B4S", "B4FS", "B5"] and cfg["params"]["train_seeds"] == ["0", "1", "2"],
      (err, cfg and cfg["methods"]))
check("B4 tags use training seeds", cfg["tags"]["B4"] == ["B4_s0_v2", "B4_s1_v2", "B4_s2_v2"])
check("B4F runs on B3's checkpoints", R.p1_checkpoint("B4F", "v2", "1").endswith("v2/B3/s1/final.zip")
      and cfg["tags"]["B4F"] == ["B4F_s0_v2", "B4F_s1_v2", "B4F_s2_v2"])
check("B4FS / B4S run on B3's / B2's checkpoints (FA-RAMPPO-S / RAMPPO-S)",
      R.p1_checkpoint("B4FS", "v2", "2").endswith("v2/B3/s2/final.zip")
      and R.p1_checkpoint("B4S", "v2", "0").endswith("v2/B2/s0/final.zip")
      and cfg["tags"]["B4FS"] == ["B4FS_s0_v2", "B4FS_s1_v2", "B4FS_s2_v2"])
check("B4 runs on B2's checkpoint", R.p1_checkpoint("B4", "v2", "1").endswith("v2/B2/s1/final.zip"))
for body, why in [({"study": "x"}, "unknown study"),
                  ({"study": "paper1", "world": "practice", "type": "single", "methods": ["B0", "B2"]}, "single 2 methods"),
                  ({"study": "paper1", "world": "practice", "type": "comparison", "methods": ["B0", "B4conf"]}, "B4conf"),
                  ({"study": "paper1", "world": "practice", "type": "comparison", "methods": ["B0", "B4"],
                    "params": {"world_version": "v1"}}, "v1 without B4"),
                  ({"study": "paper1", "world": "practice", "type": "comparison", "methods": ["B0", "B2"],
                    "params": {"workers": 64}}, "workers > 8"),
                  ({"study": "paper1", "world": "practice", "type": "comparison", "methods": ["B0", "off"]}, "off only in CARLA"),
                  ({"study": "paper2", "world": "carla", "type": "single", "methods": ["rule"]}, "Paper 2 CARLA")]:
    c, e = R.validate(body)
    check("rejected: %s" % why, c is None and e[1] == 400, e)

print("=== runs / 実行 ===")
BUSY["v"] = "experiment unit p1-carla-all is running"
r, code = R.create_run({"study": "paper1", "world": "carla", "type": "comparison", "methods": ["B0", "B4"]}, launch=False)
check("CARLA run while busy -> 409", code == 409, (code, r))
BUSY["v"] = None
r, code = R.create_run({"study": "paper1", "world": "practice", "type": "comparison", "methods": ["B0", "B2"],
                        "params": {"seeds": 3, "scenarios": ["S1_normal", "S2_rush_hour"], "workers": 2},
                        "name": "test run"}, launch=False)
check("create_run 200", code == 200 and r["id"].startswith("paper1--comparison_") and r["id"].endswith("_practice_B0-B2"), r)
rid, d = r["id"], r["dir"]
check("run folder layout", os.path.isdir(os.path.join(d, "raw")) and os.path.exists(os.path.join(d, "config.json"))
      and json.load(open(os.path.join(d, "status.json")))["status"] == "queued")
cmd = R.launch_cmd(d, rid, 10)
check("job unit command", cmd[:3] == ["systemd-run", "--user", "--unit=research-%s" % rid] and "MemoryMax=16G" in cmd
      and cmd[cmd.index("nice") + 2] == "10" and cmd[-1] == d, cmd)

# synthetic evaluator output: 2 scenarios x 3 days; B2 is 1.0 better on ontime30 every day / 合成した評価結果
cols = ["method", "scenario", "seed"] + [m["key"] for m in R.P1_METRICS_PRACTICE]
for tag, m, off in (("B0_v2", "B0", 0.0), ("B2_s0_v2", "B2", 1.0)):
    with open(os.path.join(d, "raw", "results_episodes_%s.csv" % tag), "w", newline="") as f:
        w = csv.DictWriter(f, cols)
        w.writeheader()
        for sc in ("S1_normal", "S2_rush_hour"):
            for k in range(3):
                row = {c: 1.0 + k for c in cols[3:]}
                row.update(method=m, scenario=sc, seed=1000 + k, ontime30_per_h=10.0 + k + off + (0.1 if sc[1] == "2" else 0))
                w.writerow(row)
data = R.compute(json.load(open(os.path.join(d, "config.json"))), d)
check("replications 6 per method", {m: len(v) for m, v in data["replications"].items()} == {"B0": 6, "B2": 6})
s0 = data["summary"]["B0"]["ontime30_per_h"]
check("summary mean / n", abs(s0["mean"] - 11.05) < 1e-9 and s0["n"] == 6, s0)
pr = next(x for x in data["paired"] if x["metric"] == "ontime30_per_h")
check("paired B2 - B0 = +1.0, identical differences -> p 0, better B2",
      pr["a"] == "B2" and pr["b"] == "B0" and abs(pr["diff"] - 1.0) < 1e-9 and pr["p_t"] == 0.0 and pr["better"] == "B2", pr)
nz = next(x for x in data["paired"] if x["metric"] == "delivered_per_h")
check("no difference -> no p", nz["diff"] == 0.0 and nz["p_t"] is None, nz)

print("=== export (run_job.py --export-only) / 書き出し ===")
p = subprocess.run([R.VENV_PY if os.path.exists(R.VENV_PY) else sys.executable, "-W", "ignore",
                    os.path.join(HIL, "rl_delivery", "research", "run_job.py"), "--export-only", d],
                   capture_output=True, text=True, timeout=600)
check("export exit 0", p.returncode == 0, p.stderr[-500:])
check("results CSVs", all(os.path.exists(os.path.join(d, "results", f)) for f in ("summary.csv", "paired.csv", "replications.csv")))
figs = json.load(open(os.path.join(d, "figures", "index.json")))
check("figures PNG + EPS", len(figs) > 5 and all(os.path.exists(os.path.join(d, f["file"])) and os.path.exists(os.path.join(d, f["eps"]))
                                                 for f in figs), len(figs))
tex = open(os.path.join(d, "report", "report.tex")).read()
check("report sections", all(x in tex for x in ("\\section{Overview}", "\\section{Experimental method}", "\\section{Results}",
                                                  "longtable", "\\subsection{Findings}", "\\section{Statistical figures}",
                                                  "\\section{Reproducing this report}")))
t = tex.replace("\\{", "").replace("\\}", "")
check("report braces balanced", t.count("{") == t.count("}"))

print("=== listing, imported history, files / 一覧・過去の結果・ファイル ===")
with open(os.path.join(R.P1_RES, "carla_all", "carla_all_runs.json"), "w") as f:
    json.dump({"settings": {"seeds": [7, 8], "sim_minutes": 45.0, "speed": 2.0, "methods": ["off", "B0", "B4"]},
               "runs": [{"order_seed": s, "method": m, "ok": True, "error": None, "sim_minutes": 45.0,
                         "delivered_per_h": 50.0 + s + (3.0 if m == "B4" else 0.0), "crashes": 1}
                        for s in (7, 8) for m in ("off", "B0", "B4")] +
                       [{"order_seed": 9, "method": "B0", "ok": None, "error": None}]}, f)
runs = R.list_runs("paper1")
ids = [e["id"] for e in runs]
check("list has the run and the imported entries", rid in ids and "paper1--imported_carla_all_overnight" in ids
      and "paper1--imported_published_practice_v2" in ids, ids)
e = next(x for x in runs if x["id"] == rid)
check("entry fields", e["read_only"] is False and all(k in e for k in ("id", "study", "name", "type", "world", "methods", "seeds", "status", "progress",
                                           "eta_s", "created", "updated", "size_bytes", "sim_time_s")) and e["size_bytes"] > 0)
g = R.get_run("paper1--imported_carla_all_overnight")
check("CARLA batch: replication = order seed, unfinished runs left out",
      {m: len(v) for m, v in g["replications"].items()} == {"off": 2, "B0": 2, "B4": 2}, g["replications"].keys())
pr = next(x for x in g["paired"] if x["a"] == "B4" and x["b"] == "B0" and x["metric"] == "delivered_per_h")
check("CARLA B4 - B0 = +3", abs(pr["diff"] - 3.0) < 1e-9 and pr["n"] == 2, pr)
check("imported entries are read-only", R.stop_run("paper1--imported_carla_all_overnight")[1] == 400)
check("safe_file serves a figure", R.safe_file(rid, figs[0]["file"]) is not None)
check("safe_file refuses ../", R.safe_file(rid, "../../x") is None and R.safe_file(rid, "/etc/passwd") is None)
check("bad run id", R.run_dir("paper1--../x") is None and R.run_dir("evil--x") is None and R.get_run("nope") is None)
z = zipfile.ZipFile(R.zip_run(rid))
check("zip has config, results, figures, report", any(n.endswith("config.json") for n in z.namelist())
      and any("/results/" in n for n in z.namelist()) and any(n.endswith("report.tex") for n in z.namelist()))

print("=== routes / ルート ===")
import dashboard  # noqa: E402
cl = dashboard.app.test_client()
r = cl.get("/rl/studies")
check("/rl/studies", r.status_code == 200 and len(r.get_json()) == 2)
r = cl.get("/rl/runs?study=paper1")
check("/rl/runs GET", r.status_code == 200 and rid in [x["id"] for x in r.get_json()])
r = cl.post("/rl/runs", json={"study": "paper1", "world": "practice", "type": "single", "methods": ["B0", "B2"]})
check("/rl/runs POST invalid -> 400", r.status_code == 400 and "error" in r.get_json())
BUSY["v"] = "busy"
r = cl.post("/rl/runs", json={"study": "paper1", "world": "carla", "type": "single", "methods": ["B4"]})
check("/rl/runs POST CARLA busy -> 409", r.status_code == 409)
BUSY["v"] = None
r = cl.get("/rl/runs/%s" % rid)
j = r.get_json()
check("/rl/runs/<id>", r.status_code == 200 and j["summary"]["B2"]["ontime30_per_h"]["n"] == 6 and j["figures"]
      and j["report"]["tex"] == "report/report.tex" and "log_tail" in j and j["replications"]["B0"])
check("/rl/runs/<id> has no NaN", "NaN" not in r.get_data(as_text=True))
r = cl.get("/rl/runs/%s/file/%s" % (rid, figs[0]["file"]))
check("/rl/runs/<id>/file", r.status_code == 200 and r.data[:4] == b"\x89PNG")
r = cl.get("/rl/runs/%s/file/../config.json" % rid)
check("/rl/runs/<id>/file traversal -> 404", r.status_code == 404)
r = cl.get("/rl/runs/%s/zip" % rid)
check("/rl/runs/<id>/zip", r.status_code == 200 and zipfile.ZipFile(io.BytesIO(r.data)).namelist())
R._systemctl = lambda *a, **k: None
R.set_status(d, status="running")                       # the export above finished it / 書き出しで done になった
r = cl.post("/rl/runs/%s/stop" % rid)
check("/rl/runs/<id>/stop marks stopped", r.status_code == 200
      and json.load(open(os.path.join(d, "status.json")))["status"] == "stopped")
check("/rl/runs/<unknown> 404", cl.get("/rl/runs/paper1--nope").status_code == 404)
r = cl.get("/rl/research/resources")
check("/rl/research/resources", r.status_code == 200 and r.get_json()["mem_total_gb"] > 0
      and r.get_json()["disk_free_gb"] > 0, r.get_json())
cst = cl.get("/rl/studies").get_json()[0]["cost"]
check("cost table: B5 slower than B4 slower than B0", cst["practice"]["B5"]["s_per_rep"] > cst["practice"]["B4"]["s_per_rep"]
      > cst["practice"]["B0"]["s_per_rep"] > 0, cst["practice"])
check("method descriptions and param groups", all(m.get("desc") for m in st["paper1"]["methods"])
      and all(p.get("group") in ("scenario", "experiment") for p in st["paper1"]["params"]["practice"]))
r = cl.get("/research")
check("/research page (or the old page until built)", r.status_code in (200, 302, 404))

import shutil  # noqa: E402
shutil.rmtree(tmp, ignore_errors=True)
print("\n%d failure(s)" % len(FAILS) + (": " + ", ".join(FAILS) if FAILS else ""))
sys.exit(1 if FAILS else 0)

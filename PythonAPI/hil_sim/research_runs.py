"""Research runs: run, list and export the paper studies from the dashboard (docs/RESEARCH_RUNS.md).

The server side of the dashboard's research page. Plain Python (no numpy, no Flask, no carla), so
``dashboard.py`` imports it cheaply and ``tests/test_research_runs.py`` runs without a server.

  study registry      ``studies()``: Paper 1 (drone recovery, B0-B5) and Paper 2 (porter bots) with their
                      methods, worlds, parameters and metrics, derived from the evaluators' code
  runs                ``create_run(body)`` -> run folder + config.json + a systemd user unit
                      ``research-<id>`` running ``rl_delivery/research/run_job.py <dir>``;
                      ``list_runs()``, ``get_run()``, ``stop_run()``
  imported history    read-only entries for the published Paper 1 practice data (world v2 and v1) and the
                      overnight CARLA batch (``research/paper1/carla_all/carla_all_runs.json``)
  results             ``compute(config, dir)``: replications per method, summary (mean, 95 % CI by t),
                      paired tests (paired t, Wilcoxon signed-rank (normal approximation), Bonferroni);
                      the job writes them to results/*.csv, the routes read them live (cached on mtimes)
  files               ``safe_file()``, ``zip_run()``, ``folder_size()``
  CARLA busy          ``carla_busy()``: the experiment unit p1-carla-all, a research-* unit with world carla,
                      or a launcher-driven CARLA experiment script

研究実行のサーバ側（docs/RESEARCH_RUNS.md）。論文の研究（Paper 1：ドローン回収 B0〜B5、Paper 2：ポーター）の
登録・実行（systemd ユーザーユニット）・一覧・結果の集計（平均・95 % 信頼区間・対応のある検定）・ファイル提供を行う。
numpy・Flask・carla を使わないので、ダッシュボードから軽く読み込め、サーバなしでテストできる。
"""
import csv
import glob
import io
import json
import math
import os
import re
import shutil
import subprocess
import time
import zipfile

HIL = os.path.dirname(os.path.abspath(__file__))
RL_DIR = os.path.join(HIL, "rl_delivery")
RUNS_DIR = os.path.join(RL_DIR, "research", "runs_ui")
P1_RES = os.path.join(RL_DIR, "research", "paper1")
P2_RES = os.path.join(RL_DIR, "research", "paper2")
CKPT = os.path.join(RL_DIR, "checkpoints")
VENV_PY = os.path.join(os.path.dirname(os.path.dirname(HIL)), "carla-venv", "bin", "python")
RUN_JOB = os.path.join(RL_DIR, "research", "run_job.py")
MAX_WORKERS = 8                 # the CPU is unstable under heavy parallel load / 並列が多いと CPU が不安定
CARLA_UNITS = ("p1-carla-all",)
CARLA_SCRIPTS = ("carla_all_methods.py", "carla_ab_run.py", "carla_diagnose.py")
ACTIVE = ("queued", "running", "exporting")
SEED0 = 1000                    # evaluate.py's first paired test day / 最初の試験日のシード

# ----------------------------------------------------------------------------- study registry / 研究の登録
P1_SCEN = ["S1_normal", "S2_rush_hour", "S3_pod_delay", "S4_station_outage", "S5_high_wind",
           "S6_burst_returns", "S7_unseen_customers"]
P2_DISTS = ["30", "60", "100", "150", "250", "400"]
P2_JOBS = ("door", "lobby", "return")
P2_CKPT = {"porter_v3": "step_081925672_v3.zip", "porter_v2": "step_021825672_v2.zip"}


def _m(key, label, unit, better, primary=False, dec=2):
    return {"key": key, "label": label, "unit": unit, "better": better, "primary": primary, "dec": dec, "digits": dec}


P1_METRICS_PRACTICE = [
    _m("ontime30_per_h", "On-time parcels (<= 30 min)", "/h", "higher", True),
    _m("delivered_per_h", "Deliveries", "/h", "higher", True),
    _m("ready_time_mean_s", "Drone ready time, mean", "s", "lower", True, 1),
    _m("recovery_failure_rate", "Recovery failure rate", "", "lower", True, 3),
    _m("ontime15_per_h", "On-time parcels (<= 15 min)", "/h", "higher"),
    _m("ontime60_per_h", "On-time parcels (<= 60 min)", "/h", "higher"),
    _m("lead_mean_s", "Lead time, mean", "s", "lower", dec=0),
    _m("lead_p95_s", "Lead time, 95th pct", "s", "lower", dec=0),
    _m("ready_time_p95_s", "Drone ready time, 95th pct", "s", "lower", dec=0),
    _m("wait_drone_min", "Drone waiting time", "min", "lower", dec=1),
    _m("wh_per_parcel", "Energy per parcel", "Wh", "lower", dec=1),
    _m("crashes", "Drone crashes", "per day", "lower"),
    _m("charger_conflicts", "Charger conflicts", "per day", "lower"),
    _m("to_station", "Sent to a charger", "per day", None, dec=1),
    _m("latency_mean_ms", "Decision time, mean", "ms", "lower", dec=1),
]
P1_METRICS_CARLA = [
    _m("delivered_per_h", "Deliveries", "/h", "higher", True),
    _m("drone_per_h", "Drone deliveries", "/h", "higher", True),
    _m("ready_mean_s", "Drone ready time, mean", "s", "lower", True, 1),
    _m("mean_wait_s", "Order waiting time, mean", "s", "lower", True, 0),
    _m("crashes", "Drone crashes", "per run", "lower", dec=1),
    _m("failed", "Failed deliveries", "per run", "lower", dec=1),
    _m("charge_trips", "Charger trips", "per run", None, dec=1),
    _m("sim_minutes", "Simulated minutes", "min", None, dec=1),
]
P2_METRICS_PRACTICE = [
    _m("success", "Trip success", "share", "higher", True, 3),
    _m("hit_pedestrian", "Pedestrian hits", "share", "lower", True, 3),
    _m("time_s", "Trip time", "s", "lower", True, 1),
    _m("stuck", "Stuck", "share", "lower", dec=3),
    _m("timeout", "Timed out", "share", "lower", dec=3),
    _m("road_s", "Time on the road", "s", "lower"),
    _m("red_s", "Time crossing on red", "s", "lower"),
    _m("lawn_s", "Time on lawns", "s", "lower"),
    _m("bumps", "Bumps", "per trip", "lower"),
    _m("near_s", "Time close to pedestrians", "s", "lower"),
    _m("wrong", "Hand-over pressed off the pose", "per trip", "lower"),
]
P2_METRICS_BRIDGE = [
    _m("both", "Delivered and docked", "share", "higher", True, 3),
    _m("deliver", "Delivered", "share", "higher", True, 3),
    _m("hit", "Pedestrian hits", "share", "lower", True, 3),
    _m("lost", "Lost / timed out", "share", "lower", dec=3),
    _m("dock", "Docked after delivery", "share", "higher", dec=3),
    _m("deliver_s", "Deliver leg time", "s", "lower", dec=1),
    _m("return_s", "Return leg time", "s", "lower", dec=1),
    _m("bumps_per_trip", "Bumps", "per trip", "lower"),
]

# method colours: the report generator's palette (07_latex/make_report.py COL) / 報告書と同じ色
PAPER1 = {
    "id": "paper1", "title": "Paper 1: drone recovery decisions", "short": "Drone recovery",
    "methods": [
        {"id": "B0", "name": "Nearest feasible + queue score (rule)", "learned": False, "color": "#8c8c8c",
         "hidden": False, "worlds": ["practice", "carla"]},
        {"id": "B1", "name": "Standard PPO (no action mask)", "learned": True, "color": "#9ecae1",
         "hidden": False, "worlds": ["practice", "carla"]},
        {"id": "B2", "name": "Maskable PPO (hard feasibility mask)", "learned": True, "color": "#4a90c8",
         "hidden": False, "worlds": ["practice", "carla"]},
        {"id": "B3", "name": "Maskable PPO + forecast features", "learned": True, "color": "#1f4e8c",
         "hidden": False, "worlds": ["practice", "carla"]},
        {"id": "B4", "name": "RAMPPO, Rollout-Assisted Maskable PPO on B2 (paper: B4-a, ablation)", "learned": True,
         "color": "#c2185b", "hidden": False, "worlds": ["practice", "carla"], "uses_checkpoint_of": "B2"},
        {"id": "B4F", "name": "FA-RAMPPO, Forecast-Aware Rollout-Assisted Maskable PPO on B3 (ablation: no scheduling)", "learned": True,
         "color": "#7b1fa2", "hidden": False, "worlds": ["practice", "carla"], "uses_checkpoint_of": "B3"},
        {"id": "B4S", "name": "RAMPPO-S, RAMPPO + fleet-aware recovery scheduling on B2 (ablation: no forecast)", "learned": True,
         "color": "#e65100", "hidden": False, "worlds": ["practice", "carla"], "uses_checkpoint_of": "B2"},
        {"id": "B4FS", "name": "FA-RAMPPO-S, FA-RAMPPO + fleet-aware recovery scheduling on B3 (proposed)", "learned": True,
         "color": "#2e7d32", "hidden": False, "worlds": ["practice", "carla"], "uses_checkpoint_of": "B3"},
        {"id": "B5", "name": "Rollout search, fixed non-learned continuation", "learned": False,
         "color": "#f28e2b", "hidden": False, "worlds": ["practice", "carla"]},
        {"id": "POD", "name": "Always the pod (reference arm)", "learned": False, "color": "#cfcfcf",
         "hidden": True, "worlds": ["practice"]},
        {"id": "B4conf", "name": "B4, previous version (confident override; data only)", "learned": True,
         "color": "#ef8fb8", "hidden": True, "worlds": [], "note": "kept in the published data; the current "
         "code runs the new B4, so it cannot be re-run"},
        {"id": "off", "name": "CARLA simulation's own recovery rule", "learned": False, "color": "#3c3c3c",
         "hidden": False, "worlds": ["carla"]},
    ],
    "reference": "B0",
    "contrasts": [["B4", "B3"], ["B4", "B2"], ["B4", "B5"], ["B5", "B3"], ["B5", "B2"], ["B3", "B2"],
                  ["B2", "B1"], ["B4", "off"], ["B4F", "B3"], ["B4F", "B4"], ["B4F", "off"],
                  ["B4FS", "B3"], ["B4FS", "B4F"], ["B4FS", "B4S"], ["B4S", "B4"], ["B4FS", "off"]],
    "worlds": [{"id": "practice", "label": "Practice world", "available": True},
               {"id": "carla", "label": "CARLA (OitaKosen)", "available": True, "busy_reason": None}],
    "run_types": ["single", "comparison", "multiseed"],
    "params": {
        "practice": [
            {"key": "scenarios", "label": "Scenarios", "type": "multi", "choices": P1_SCEN, "default": P1_SCEN,
             "group": "scenario", "help": "S1 normal demand ... S7 unseen customers; each is a 3 h operating day"},
            {"key": "world_version", "label": "World version", "type": "choice", "choices": ["v2", "v1"],
             "default": "v2", "group": "scenario",
             "help": "v2 = the adopted world of the paper (pod deliveries, charging fix); v1 has B0-B3 only"},
            {"key": "seeds", "label": "Test days per scenario", "type": "int", "min": 1, "max": 30, "default": 30,
             "step": 1, "group": "experiment",
             "help": "paired test days: every method meets the same orders, traffic and wind on day k"},
            {"key": "first_seed", "label": "First test day seed", "type": "int", "min": 0, "max": 1000000,
             "default": SEED0, "step": 1, "group": "experiment",
             "help": "1000 = the published days (1000-1029); other values give fresh days"},
            {"key": "train_seeds", "label": "Training seeds (learned methods)", "type": "multi",
             "choices": ["0", "1", "2"], "default": ["0", "1", "2"], "group": "experiment",
             "help": "B1-B4 are evaluated once per trained model and averaged per test day; single / comparison "
                     "runs use the first one"},
            {"key": "workers", "label": "Worker processes", "type": "int", "min": 1, "max": MAX_WORKERS,
             "default": 6, "step": 1, "group": "experiment",
             "help": "parallel episodes (at most 8: the CPU is unstable under heavy parallel load)"},
            {"key": "min_free_mem_gb", "label": "Pause below free memory", "type": "float", "min": 0, "max": 64,
             "default": 4, "step": 0.5, "unit": "GB", "group": "experiment",
             "help": "the job waits before the next evaluation while less memory than this is free"}],
        "carla": [
            {"key": "order_seeds", "label": "Order seeds", "type": "intlist", "default": [7, 8, 9, 10],
             "group": "experiment",
             "help": "one run per method and seed; learned methods use training seed (order seed - 7) mod 3; "
                     "single / comparison runs use the first seed"},
            {"key": "sim_minutes", "label": "Simulated minutes per run", "type": "float", "min": 5, "max": 120,
             "default": 45, "step": 5, "unit": "min", "group": "scenario",
             "help": "every method runs the same simulated time (OitaKosen, 3 pods, 4 random chargers)"},
            {"key": "speed", "label": "Fast-forward", "type": "float", "min": 1, "max": 4, "default": 2,
             "step": 0.5, "unit": "x", "group": "experiment",
             "help": "changes only the wall time, not the data; the demo is stopped while the run lasts"}]},
    "metrics": P1_METRICS_PRACTICE,
    "metrics_by_world": {"practice": P1_METRICS_PRACTICE, "carla": P1_METRICS_CARLA},
    "training_url": "/rl/paper1/data",
    "replication": {"practice": "paired test day (scenario x day; learned methods averaged over the chosen "
                                "training seeds)", "carla": "order seed (same orders for every method)"},
}

PAPER2 = {
    "id": "paper2", "title": "Paper 2: porter bot sidewalk routing", "short": "Porter routing",
    "methods": [
        {"id": "rule", "name": "Rule baseline (walking-distance map)", "learned": False, "color": "#8c8c8c",
         "hidden": False, "worlds": ["practice"]},
        {"id": "porter_v3", "name": "Porter brain v3 (81.9 M steps, LMH-3 hub)", "learned": True,
         "color": "#c2185b", "hidden": False, "worlds": ["practice", "bridge"],
         "checkpoint": "rl_delivery/checkpoints/porter/" + P2_CKPT["porter_v3"]},
        {"id": "porter_v2", "name": "Porter brain v2 (21.8 M steps, pedestrian inputs)", "learned": True,
         "color": "#4a90c8", "hidden": False, "worlds": ["practice", "bridge"],
         "checkpoint": "rl_delivery/checkpoints/porter/" + P2_CKPT["porter_v2"]},
    ],
    "reference": "rule",
    "reference_by_world": {"practice": "rule", "bridge": "porter_v2"},
    "contrasts": [["porter_v3", "porter_v2"]],
    "worlds": [{"id": "practice", "label": "Practice world", "available": True},
               {"id": "bridge", "label": "CARLA bridge, no CARLA (real hub, non-yielding walkers)",
                "available": True},
               {"id": "carla", "label": "CARLA (live)", "available": False,
                "busy_reason": "no live porter harness yet: porters run in CARLA only inside delivery_sim; "
                               "use the bridge world / CARLA でのポーター評価環境はまだない"}],
    "run_types": ["single", "comparison", "multiseed"],
    "params": {
        "practice": [
            {"key": "dists", "label": "Trip lengths", "type": "multi", "choices": P2_DISTS, "default": P2_DISTS,
             "unit": "m", "group": "scenario", "help": "straight-line distance hub -> building of the seeded trips"},
            {"key": "map", "label": "Map", "type": "choice", "choices": ["OitaKosen", "Sakuragaoka"],
             "default": "OitaKosen", "group": "scenario", "help": "porter map (walkable grid of the CARLA map)"},
            {"key": "trips", "label": "Trips per trip length (a third per job)", "type": "int", "min": 3,
             "max": 90, "default": 30, "step": 3, "group": "experiment",
             "help": "door / lobby / return trips in turn, seeds 9000+, the same for every method"}],
        "bridge": [
            {"key": "maps", "label": "Maps", "type": "multi", "choices": ["OitaKosen", "Sakuragaoka"],
             "default": ["OitaKosen", "Sakuragaoka"], "group": "scenario", "help": "real LMH-3 hub on each map's hub spot"},
            {"key": "walkers", "label": "Walkers", "type": "int", "min": 0, "max": 40, "default": 12, "step": 1,
             "group": "scenario", "help": "CARLA-like walkers that never step aside"},
            {"key": "paint", "label": "Hub painting", "type": "choice", "choices": ["own", "lmh3", "practice"],
             "default": "own", "group": "scenario",
             "help": "own = each brain's training hub; lmh3 = the real hub walls for every brain"},
            {"key": "trips", "label": "Trips per map and seed", "type": "int", "min": 2, "max": 200, "default": 40,
             "step": 1, "group": "experiment", "help": "deliver leg + return leg into the bay"},
            {"key": "seeds", "label": "Trip seeds", "type": "intlist", "default": [31], "group": "experiment",
             "help": "one replication per map and seed; single / comparison runs use the first seed"}]},
    "metrics": P2_METRICS_PRACTICE,
    "metrics_by_world": {"practice": P2_METRICS_PRACTICE, "bridge": P2_METRICS_BRIDGE},
    "training_url": None,
    "replication": {"practice": "trip length x job (door / lobby / return), same seeded trips for every method",
                    "bridge": "map x trip seed, same seeded trips for every brain"},
}
STUDIES = {"paper1": PAPER1, "paper2": PAPER2}

# one-line descriptions under the method checkboxes (docs/PAPER1_BASELINES.md, RL_DELIVERY.md)
# 手法のチェックボックスの下に出す 1 行説明
DESC = {
    "B0": "Picks the feasible recovery option with the lowest estimated time until the drone is ready again; "
          "no learning, no lookahead.",
    "B1": "PPO policy over the recovery options, no feasibility mask (can pick infeasible options).",
    "B2": "Maskable PPO: infeasible options are masked out before the policy chooses.",
    "B3": "B2 plus forecast features (expected pod arrival, charger queues) in the observation.",
    "B4": "RAMPPO (paper B4-a; until 2026-12-02 called FA-RAMPPO): B2's policy with short rollouts of the candidate options and a gate that keeps B2's choice "
          "when the rollouts do not disagree clearly (runs on B2's checkpoints).",
    "B4F": "FA-RAMPPO (code id B4F; proposed until FA-RAMPPO-S, now its no-scheduling ablation): rollouts built on B3 (2026-12-02): B3's policy, critic and continuation with forecast inputs, same rollout "
           "settings as B4, two-stage answer in CARLA (B3's instant answer if the rollouts are late); B4F - B3 "
           "isolates the rollouts.",
    "B4S": "RAMPPO-S (code id B4S): RAMPPO plus fleet-aware recovery scheduling on B2's checkpoints: every feasible "
           "meeting option is always imagined (incl. the pod's stop after next), drones bound for the same stop move "
           "together in CARLA, 1.5 s anytime limit; ablation of FA-RAMPPO-S without forecast inputs.",
    "B4FS": "FA-RAMPPO-S, the proposed method (code id B4FS, 2026-12-02): FA-RAMPPO plus fleet-aware recovery "
            "scheduling on B3's checkpoints (every feasible meeting option incl. the stop after next, group moves, "
            "1.5 s anytime limit, two-stage answer in CARLA); B4FS - B4F isolates the scheduling.",
    "B5": "Rollout search over the options with a fixed non-learned continuation (B0's rule); no policy.",
    "POD": "Diagnostic arm: the pod whenever feasible; shows whether the recovery choice matters.",
    "B4conf": "First B4 (overrides B2 only when confident); kept in the published data, not re-runnable.",
    "off": "The delivery simulation's built-in recovery behaviour in CARLA (no Paper 1 method).",
    "rule": "Steers downhill on the walking-distance map the brain never sees, slows near people, waits for "
            "green, docks by reversing into the bay.",
    "porter_v3": "RecurrentPPO porter brain trained on the real LMH-3 hub with 50 % non-yielding pedestrians.",
    "porter_v2": "RecurrentPPO porter brain with pedestrian inputs (distance, closing speed, time to contact).",
}
for _s in (PAPER1, PAPER2):
    for _m in _s["methods"]:
        _m["desc"] = DESC.get(_m["id"], "")


def _p1_cost():
    """Wall seconds per replication from the published v2 runs (config_<tag>.json wall_s, 12 workers,
    210 test days): one test day of one checkpoint x workers. / 公表済み実行の実測から 1 反復の所要時間"""
    out = {}
    for m, tag in (("B0", "B0_v2"), ("POD", "POD_v2"), ("B1", "B1_s0_v2"), ("B2", "B2_s0_v2"),
                   ("B3", "B3_s0_v2"), ("B4", "B4_s0_v2"), ("B4F", "B4F_s0_v2"), ("B4S", "B4S_s0_v2"),
                   ("B4FS", "B4FS_s0_v2"), ("B5", "B5_v2")):
        c = _read_json(os.path.join(P1_RES, "config_%s.json" % tag)) or {}
        n = len(c.get("scenarios") or {}) * (c.get("seeds", [0, 29])[1] - c.get("seeds", [0, 29])[0] + 1)
        sp = round(c["wall_s"] * 12.0 / n, 2) if c.get("wall_s") and n else {"B4": 25.0, "B4F": 35.0, "B4S": 35.0, "B4FS": 35.0, "B5": 100.0}.get(m, 2.0)
        out[m] = {"s_per_rep": sp, "mem_gb": 1.6 if m == "B5" else 0.8, "disk_mb": 0.3}
    rec = _read_json(os.path.join(P1_RES, "carla_all", "carla_all_runs.json")) or {}
    walls = [r["wall_min"] for r in rec.get("runs", []) if r.get("error") is None and r.get("wall_min")]
    sp = round(sum(walls) / len(walls) * 60.0, 0) if walls else 45.0 / 2.0 * 60.0 + 60.0
    carla = {m: {"s_per_rep": sp, "mem_gb": 12.0, "disk_mb": 120.0}
             for m in ("off", "B0", "B1", "B2", "B3", "B4", "B4F", "B4S", "B4FS", "B5")}
    return {"practice": out, "carla": carla}


def _p2_cost():
    """Rough wall seconds per replication (one trip length x job, 10 trips; one map x seed, 40 trips).
    Paper 2 の 1 反復の目安"""
    return {"practice": {"rule": {"s_per_rep": 5.0, "mem_gb": 0.6, "disk_mb": 0.05},
                         "porter_v3": {"s_per_rep": 20.0, "mem_gb": 1.0, "disk_mb": 0.05},
                         "porter_v2": {"s_per_rep": 20.0, "mem_gb": 1.0, "disk_mb": 0.05}},
            "bridge": {"porter_v3": {"s_per_rep": 60.0, "mem_gb": 1.2, "disk_mb": 0.05},
                       "porter_v2": {"s_per_rep": 60.0, "mem_gb": 1.2, "disk_mb": 0.05}}}


_COST = {"t": 0.0, "v": None}


def cost_table():
    if _COST["v"] is None or time.time() - _COST["t"] > 600:
        _COST.update(t=time.time(), v={"paper1": _p1_cost(), "paper2": _p2_cost()})
    return _COST["v"]


def studies():
    """Study descriptors with the CARLA world's current availability and the cost table.
    研究の一覧（CARLA の空き状況・所要時間の表付き）"""
    busy = carla_busy()
    costs = cost_table()
    out = []
    for s in STUDIES.values():
        d = json.loads(json.dumps(s))
        for w in d["worlds"]:
            if w["id"] == "carla" and w.get("available"):
                w["busy_reason"] = busy
        d["cost"] = costs.get(d["id"], {})
        out.append(d)
    return out


def resources():
    """Free memory and disk (of the runs folder) for the page's memory / disk bars. / 空きメモリとディスク"""
    mem = {}
    try:
        with open("/proc/meminfo") as f:
            for line in f:
                k, v = line.split(":", 1)
                mem[k] = float(v.split()[0]) / 1024.0 / 1024.0
    except (OSError, ValueError):
        pass
    os.makedirs(RUNS_DIR, exist_ok=True)
    du = shutil.disk_usage(RUNS_DIR)
    return {"mem_total_gb": round(mem.get("MemTotal", 0.0), 2), "mem_free_gb": round(mem.get("MemAvailable", 0.0), 2),
            "disk_total_gb": round(du.total / 1e9, 1), "disk_free_gb": round(du.free / 1e9, 1)}


def method_info(study, mid):
    for m in STUDIES[study]["methods"]:
        if m["id"] == mid:
            return m
    return None


def metrics_for(study, world):
    s = STUDIES[study]
    return s["metrics_by_world"].get(world, s["metrics"])


def reference_for(study, world):
    s = STUDIES[study]
    return s.get("reference_by_world", {}).get(world, s["reference"])


# ----------------------------------------------------------------------------- statistics (no scipy) / 統計
def _betacf(a, b, x):
    """Continued fraction of the incomplete beta function (Numerical Recipes). / 不完全ベータの連分数"""
    tiny = 1e-300
    qab, qap, qam = a + b, a + 1.0, a - 1.0
    c, d = 1.0, 1.0 - qab * x / qap
    d = 1.0 / (tiny if abs(d) < tiny else d)
    h = d
    for m in range(1, 400):
        m2 = 2 * m
        for aa in (m * (b - m) * x / ((qam + m2) * (a + m2)), -(a + m) * (qab + m) * x / ((a + m2) * (qap + m2))):
            d = 1.0 + aa * d
            d = 1.0 / (tiny if abs(d) < tiny else d)
            c = 1.0 + aa / c
            c = tiny if abs(c) < tiny else c
            h *= d * c
        if abs(d * c - 1.0) < 3e-16:
            break
    return h


def betai(a, b, x):
    """Regularised incomplete beta function I_x(a, b). / 正則化不完全ベータ関数"""
    if x <= 0.0:
        return 0.0
    if x >= 1.0:
        return 1.0
    bt = math.exp(math.lgamma(a + b) - math.lgamma(a) - math.lgamma(b) + a * math.log(x) + b * math.log1p(-x))
    if x < (a + 1.0) / (a + b + 2.0):
        return bt * _betacf(a, b, x) / a
    return 1.0 - bt * _betacf(b, a, 1.0 - x) / b


def t_p_two_sided(t, df):
    """Two-sided p of Student's t: I_{df/(df+t^2)}(df/2, 1/2). / t 検定の両側 p 値"""
    return betai(df / 2.0, 0.5, df / (df + t * t))


_TQ = {}


def t_ppf975(df):
    """t_{0.975, df} by bisection on the CDF. / t 分布の 97.5 % 点"""
    if df not in _TQ:
        lo, hi = 0.0, 1000.0
        for _ in range(200):
            mid = 0.5 * (lo + hi)
            if 1.0 - 0.5 * t_p_two_sided(mid, df) < 0.975:
                lo = mid
            else:
                hi = mid
        _TQ[df] = 0.5 * (lo + hi)
    return _TQ[df]


def _clean(x):
    return [float(v) for v in x if v is not None and isinstance(v, (int, float)) and math.isfinite(v)]


def mean_ci(x):
    """(mean, 95 % CI half-width t_{0.975,n-1} s / sqrt(n), n, s). / 平均・95 % 信頼区間の半幅・n・標準偏差"""
    x = _clean(x)
    n = len(x)
    if n == 0:
        return None, None, 0, None
    mu = sum(x) / n
    if n == 1:
        return mu, None, 1, None
    s = math.sqrt(sum((v - mu) ** 2 for v in x) / (n - 1))
    return mu, t_ppf975(n - 1) * s / math.sqrt(n), n, s


def _ranks(vals):
    """Average ranks (1-based) with ties sharing the mean rank. / 同順位は平均順位"""
    order = sorted(range(len(vals)), key=lambda i: vals[i])
    r = [0.0] * len(vals)
    i = 0
    while i < len(order):
        j = i
        while j + 1 < len(order) and vals[order[j + 1]] == vals[order[i]]:
            j += 1
        for k in range(i, j + 1):
            r[order[k]] = (i + j) / 2.0 + 1.0
        i = j + 1
    return r


def wilcoxon_p(d):
    """Wilcoxon signed-rank test, normal approximation, zeros dropped, tie correction, no continuity
    correction (the reference report's method). / Wilcoxon 符号順位検定（正規近似・0 除外・同順位補正）"""
    d = [round(v, 10) for v in _clean(d)]
    d = [v for v in d if v != 0]
    n = len(d)
    if n == 0:
        return None
    a = [abs(v) for v in d]
    r = _ranks(a)
    wp = sum(rk for rk, v in zip(r, d) if v > 0)
    mu = n * (n + 1) / 4.0
    counts = {}
    for v in a:
        counts[v] = counts.get(v, 0) + 1
    var = n * (n + 1) * (2 * n + 1) / 24.0 - sum(c ** 3 - c for c in counts.values()) / 48.0
    if var <= 0:
        return None
    return math.erfc(abs((wp - mu) / math.sqrt(var)) / math.sqrt(2.0))


def paired(a, b):
    """Paired difference a - b over aligned lists: diff, ci95, n, p_t, p_wilcoxon, d (the differences).
    対応のある差 a − b（平均・95 % 区間・p 値）"""
    d = [x - y for x, y in zip(a, b) if x is not None and y is not None
         and math.isfinite(x) and math.isfinite(y)]
    mu, h, n, s = mean_ci(d)
    pt = None
    if n >= 2 and s is not None and s > 1e-12:
        pt = t_p_two_sided(mu / (s / math.sqrt(n)), n - 1)
    elif n >= 2 and s is not None and abs(mu) > 1e-12:
        pt = 0.0                              # every difference identical and non-zero / 全差が同じ
    return {"diff": mu, "ci95": h, "n": n, "p_t": pt, "p_wilcoxon": wilcoxon_p(d) if n >= 2 else None, "d": d}


# ----------------------------------------------------------------------------- loaders: replications / 読込
def _num(v):
    try:
        f = float(v)
        return f if math.isfinite(f) else None
    except (TypeError, ValueError):
        return None


def _read_csv(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def load_practice_p1(src, tags, keys):
    """Paper 1 practice episodes -> {method: [rep]}; replication = (scenario, test day), each method's value
    the mean over its tags (training seeds). / 練習世界：試験日ごとの値（学習手法は学習シードの平均）"""
    out = {}
    for m, tl in tags.items():
        cells = {}
        for t in tl:
            p = os.path.join(src, "results_episodes_%s.csv" % t)
            if not os.path.exists(p):
                continue
            for r in _read_csv(p):
                cells.setdefault((r["scenario"], int(float(r["seed"]))), []).append(r)
        reps = []
        for (sc, sd) in sorted(cells, key=lambda k: (P1_SCEN.index(k[0]) if k[0] in P1_SCEN else 99, k[1])):
            rows = cells[(sc, sd)]
            rep = {"replication": "%s d%d" % (sc.split("_")[0], sd - SEED0 + 1), "scenario": sc, "day": sd,
                   "n_seeds": len(rows)}
            for k in keys:
                v = _clean([_num(r.get(k)) for r in rows])
                rep[k] = sum(v) / len(v) if v else None
            reps.append(rep)
        if reps:
            out[m] = reps
    return out


def load_carla_p1(path, keys):
    """The CARLA batch file -> {method: [rep]}; replication = order seed (the newest finished run).
    CARLA：注文シードごとの値（完了した最新の実行）"""
    if not os.path.exists(path):
        return {}
    with open(path) as f:
        rec = json.load(f)
    best = {}
    for r in rec.get("runs", []):
        if r.get("ok"):
            best[(r["method"], r["order_seed"])] = r
    out = {}
    for (m, sd) in sorted(best, key=lambda k: k[1]):
        r = best[(m, sd)]
        rep = {"replication": "seed %d" % sd, "scenario": None, "order_seed": sd, "ckpt_seed": r.get("ckpt_seed")}
        for k in keys:
            rep[k] = _num(r.get(k))
        out.setdefault(m, []).append(rep)
    return out


def load_practice_p2(src, ckpt_methods, keys):
    """paper2_report eval_*.json rows -> {method: [rep]}; replication = trip length x job.
    Paper 2 練習世界：距離 × 仕事ごとの値"""
    out = {}
    for p in sorted(glob.glob(os.path.join(src, "eval_*.json"))):
        with open(p) as f:
            rows = json.load(f).get("rows", [])
        for r in rows:
            if r.get("job") not in P2_JOBS:
                continue
            m = "rule" if r.get("method") == "rule" else ckpt_methods.get(r.get("checkpoint"))
            if m is None:
                continue
            rep = {"replication": "%s m %s" % (r["dist_m"], r["job"]), "scenario": "%s m" % r["dist_m"],
                   "trips": r.get("trips")}
            for k in keys:
                rep[k] = _num(r.get(k))
            lst = out.setdefault(m, [])
            lst[:] = [x for x in lst if x["replication"] != rep["replication"]] + [rep]   # newest wins / 新しい方
    for m in out:
        out[m].sort(key=lambda x: (float(x["scenario"].split()[0]), P2_JOBS.index(x["replication"].split()[-1])))
    return out


def load_bridge_p2(src, ckpt_methods, keys):
    """porter_bridge_eval outputs raw/bridge_s<seed>.json -> {method: [rep]}; replication = map x seed.
    ブリッジ：地図 × シードごとの値"""
    out = {}
    for p in sorted(glob.glob(os.path.join(src, "bridge_s*.json"))):
        with open(p) as f:
            rec = json.load(f)
        for key, r in rec.get("runs", {}).items():
            parts = key.split("|")
            if len(parts) != 2:
                continue                      # native practice-world reruns are not part of a run / 練習版は除外
            m = ckpt_methods.get(parts[0])
            if m is None:
                continue
            s = r.get("summary", {})
            rep = {"replication": "%s s%s" % (parts[1], rec.get("seed")), "scenario": parts[1], "trips": r.get("trips")}
            for k in keys:
                rep[k] = _num(s.get(k))
            out.setdefault(m, []).append(rep)
    return out


def load_reps(cfg, d):
    """Replications of a run (or an imported entry) from its raw files. / 実行の反復ごとの値"""
    keys = [m["key"] for m in metrics_for(cfg["study"], cfg["world"])]
    src = cfg.get("source") or os.path.join(d, "raw")
    if cfg["study"] == "paper1" and cfg["world"] == "practice":
        reps = load_practice_p1(src, cfg.get("tags", {}), keys)
    elif cfg["study"] == "paper1" and cfg["world"] == "carla":
        reps = load_carla_p1(os.path.join(src, "carla_all_runs.json"), keys)
    elif cfg["study"] == "paper2" and cfg["world"] == "practice":
        reps = load_practice_p2(src, cfg.get("ckpt_methods", {}), keys)
    elif cfg["study"] == "paper2" and cfg["world"] == "bridge":
        reps = load_bridge_p2(src, cfg.get("ckpt_methods", {}), keys)
    else:
        reps = {}
    order = cfg.get("methods") or []
    return {m: reps[m] for m in order + sorted(set(reps) - set(order)) if m in reps}


def contrasts_for(cfg, methods):
    """(a, b) pairs: every method vs the reference, then the study's standard contrasts among the chosen
    methods. / 比較の組（基準との比較＋標準の比較）"""
    ref = cfg.get("reference") or reference_for(cfg["study"], cfg["world"])
    pairs = [(m, ref) for m in methods if m != ref and ref in methods]
    for a, b in STUDIES[cfg["study"]]["contrasts"]:
        if a in methods and b in methods and (a, b) not in pairs and (b, a) not in pairs:
            pairs.append((a, b))
    return pairs


def compute(cfg, d):
    """Summary, paired tests and replications of a run. / 集計（要約・対応のある検定・反復値）"""
    mets = metrics_for(cfg["study"], cfg["world"])
    reps = load_reps(cfg, d)
    methods = list(reps)
    summary = {}
    for m, rl in reps.items():
        summary[m] = {}
        for mt in mets:
            vals = _clean([r.get(mt["key"]) for r in rl])
            mu, h, n, s = mean_ci(vals)
            summary[m][mt["key"]] = {"mean": mu, "ci95": h, "n": n, "sd": s,
                                     "min": min(vals) if vals else None, "max": max(vals) if vals else None}
    pairs = contrasts_for(cfg, methods)
    paired_rows = []
    for a, b in pairs:
        ia = {r["replication"]: r for r in reps[a]}
        ib = {r["replication"]: r for r in reps[b]}
        common = [k for k in ia if k in ib]
        fam = []
        for mt in mets:
            k = mt["key"]
            res = paired([ia[c].get(k) for c in common], [ib[c].get(k) for c in common])
            row = {"a": a, "b": b, "metric": k, "scenario": None, "diff": res["diff"], "ci95": res["ci95"], "p_t": res["p_t"],
                   "p_wilcoxon": res["p_wilcoxon"], "p_bonferroni": None, "n": res["n"],
                   "mean_a": summary[a][k]["mean"], "mean_b": summary[b][k]["mean"], "better": None}
            fam.append(row)
        tested = [r for r in fam if r["p_t"] is not None]
        for r in tested:                      # Bonferroni over the metrics of this contrast / 比較ごとの補正
            r["p_bonferroni"] = min(1.0, r["p_t"] * len(tested))
            bet = next((mt["better"] for mt in mets if mt["key"] == r["metric"]), None)
            if bet and r["p_bonferroni"] < 0.05 and r["diff"]:
                up = r["diff"] > 0
                r["better"] = r["a"] if (up == (bet == "higher")) else r["b"]
        paired_rows += fam
    return {"metrics": mets, "methods": methods, "summary": summary, "paired": paired_rows,
            "replications": reps, "contrasts": [list(p) for p in pairs],
            "reference": cfg.get("reference") or reference_for(cfg["study"], cfg["world"])}


_CACHE = {}


def _sig(cfg, d):
    src = cfg.get("source") or os.path.join(d, "raw")
    files = glob.glob(os.path.join(src, "*.csv")) + glob.glob(os.path.join(src, "*.json"))
    out = []
    for p in files:
        try:
            st = os.stat(p)
            out.append((p, st.st_mtime_ns, st.st_size))
        except OSError:
            pass
    return tuple(sorted(out))


def compute_cached(cfg, d):
    key = d
    sig = _sig(cfg, d)
    hit = _CACHE.get(key)
    if hit and hit[0] == sig:
        return hit[1]
    data = compute(cfg, d)
    _CACHE[key] = (sig, data)
    return data


# ----------------------------------------------------------------------------- systemd and CARLA busy / 実行管理
def _systemctl(*args, timeout=10):
    try:
        return subprocess.run(["systemctl", "--user"] + list(args), capture_output=True, text=True,
                              timeout=timeout)
    except (OSError, subprocess.SubprocessError):
        return None


def unit_name(rid):
    return "research-%s" % rid


def unit_active(unit):
    r = _systemctl("is-active", unit)
    return r is not None and r.stdout.strip() in ("active", "activating", "reloading")


def active_research_units():
    r = _systemctl("list-units", "--type=service", "--all", "--no-legend", "--plain", "research-*")
    if r is None:
        return []
    out = []
    for line in r.stdout.splitlines():
        parts = line.split()
        if len(parts) >= 4 and parts[0].startswith("research-") and parts[2] in ("active", "activating"):
            out.append(parts[0][:-len(".service")] if parts[0].endswith(".service") else parts[0])
    return out


_BUSY = {"t": 0.0, "v": None}


def carla_busy(fresh=False):
    """Why CARLA cannot take a new run now, or None. / CARLA が使用中の理由（空きなら None）"""
    if not fresh and time.time() - _BUSY["t"] < 5.0:
        return _BUSY["v"]
    why = None
    for u in CARLA_UNITS:
        if unit_active(u):
            why = "experiment unit %s is running / 実験ユニット %s が実行中" % (u, u)
            break
    if why is None:
        for u in active_research_units():
            cfg = _read_json(os.path.join(run_dir(u[len("research-"):]) or "", "config.json"))
            if cfg and cfg.get("world") == "carla":
                why = "research run %s uses CARLA / 研究実行 %s が CARLA を使用中" % (cfg.get("id"), cfg.get("id"))
                break
    if why is None:
        try:
            ps = subprocess.run(["ps", "-eo", "pid,args"], capture_output=True, text=True, timeout=5).stdout
        except (OSError, subprocess.SubprocessError):
            ps = ""
        for line in ps.splitlines():
            hit = next((s for s in CARLA_SCRIPTS if s in line), None)
            if hit and "run_job.py" not in line:
                why = "a CARLA experiment (%s, pid %s) is running / CARLA 実験が実行中" % (hit, line.split()[0])
                break
    _BUSY.update(t=time.time(), v=why)
    return why


# ----------------------------------------------------------------------------- run folders / 実行フォルダ
def _read_json(p):
    try:
        with open(p) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def _write_json(p, obj):
    tmp = p + ".tmp"
    with open(tmp, "w") as f:
        json.dump(obj, f, indent=1)
    os.replace(tmp, p)


ID_RE = re.compile(r"^(paper[0-9]+)--([A-Za-z0-9_.\-]+)$")


def run_dir(rid):
    """Folder of a run id '<study>--<folder>' (None when malformed). / 実行 ID のフォルダ"""
    m = ID_RE.match(rid or "")
    if not m or m.group(1) not in STUDIES or ".." in rid:
        return None
    return os.path.join(RUNS_DIR, m.group(1), m.group(2))


def set_status(d, **kw):
    p = os.path.join(d, "status.json")
    st = _read_json(p) or {}
    st.update(kw)
    st["updated"] = time.time()
    _write_json(p, st)
    return st


def _p1_tags(world_version, methods, train_seeds):
    """Evaluator tags per method (one per training seed for B1-B4). / 手法ごとのタグ"""
    sfx = "_v2" if world_version == "v2" else ""
    tags = {}
    for m in methods:
        if m in ("B1", "B2", "B3", "B4", "B4F", "B4S", "B4FS", "B4conf"):
            tags[m] = ["%s_s%s%s" % (m, s, sfx) for s in train_seeds]
        else:
            tags[m] = ["%s%s" % (m, sfx)]
    return tags


def p1_checkpoint(m, world_version, seed):
    """Checkpoint for a learned Paper 1 method (B4 / B4S use B2's, B4F / B4FS B3's). / 学習済みモデルのパス"""
    b = {"B4": "B2", "B4F": "B3", "B4S": "B2", "B4FS": "B3"}.get(m, m)
    sub = os.path.join("v2", b) if world_version == "v2" else b
    return os.path.join("rl_delivery", "checkpoints", "paper1", sub, "s%s" % seed, "final.zip")


def _fail(msg, code=400):
    return {"error": msg}, code


def validate(body):
    """Check a run request and fill defaults -> (config, None) or (None, (error dict, http code)).
    実行要求の確認と既定値の補完"""
    sid = str(body.get("study", ""))
    if sid not in STUDIES:
        return None, _fail("unknown study / 不明な研究")
    s = STUDIES[sid]
    world = str(body.get("world", "practice"))
    wd = next((w for w in s["worlds"] if w["id"] == world), None)
    if wd is None:
        return None, _fail("unknown world / 不明なワールド")
    if not wd.get("available", True):
        return None, _fail("world not available: %s" % wd.get("busy_reason"))
    rtype = str(body.get("type", "comparison"))
    if rtype not in s["run_types"]:
        return None, _fail("unknown run type / 不明な実行種別")
    runnable = [m["id"] for m in s["methods"] if world in m["worlds"]]
    methods = body.get("methods") or []
    if methods in ("all", ["all"]):
        methods = [m["id"] for m in s["methods"] if world in m["worlds"] and not m.get("hidden")]
    methods = [str(m) for m in methods]
    bad = [m for m in methods if m not in runnable]
    if bad:
        return None, _fail("method(s) not runnable in %s: %s" % (world, ", ".join(bad)))
    if not methods:
        return None, _fail("no methods / 手法がない")
    methods = [m for m in runnable if m in methods]          # registry order, no duplicates / 登録順
    if rtype == "single" and len(methods) != 1:
        return None, _fail("a single run takes exactly one method / single は 1 手法のみ")
    if rtype == "comparison" and len(methods) < 2:
        return None, _fail("a comparison needs two or more methods / comparison は 2 手法以上")
    spec = s["params"].get(world, [])
    given = body.get("params") or {}
    params = {}
    for p in spec:
        v = given.get(p["key"], p["default"])
        try:
            if p["type"] == "int":
                v = int(v)
                if not p.get("min", v) <= v <= p.get("max", v):
                    raise ValueError
            elif p["type"] == "float":
                v = float(v)
                if not p.get("min", v) <= v <= p.get("max", v):
                    raise ValueError
            elif p["type"] == "choice":
                v = str(v)
                if v not in p["choices"]:
                    raise ValueError
            elif p["type"] == "multi":
                v = [str(x) for x in (v if isinstance(v, list) else str(v).split(","))]
                if not v or any(x not in p["choices"] for x in v):
                    raise ValueError
                v = [x for x in p["choices"] if x in v]
            elif p["type"] == "intlist":
                v = [int(x) for x in (v if isinstance(v, list) else str(v).replace(",", " ").split())]
                if not v or len(v) > 50 or any(x < 0 for x in v):
                    raise ValueError
                v = list(dict.fromkeys(v))
        except (TypeError, ValueError):
            return None, _fail("bad value for %s / %s の値が不正" % (p["key"], p["key"]))
        params[p["key"]] = v
    # single / comparison: one replication set (first training / order / trip seed) / 1 組の反復のみ
    if rtype != "multiseed":
        for k in ("train_seeds", "order_seeds", "seeds"):
            if isinstance(params.get(k), list):
                params[k] = params[k][:1]
    cfg = {"study": sid, "world": world, "type": rtype, "methods": methods, "params": params,
           "name": str(body.get("name") or "")[:120], "reference": reference_for(sid, world),
           "metrics": [m["key"] for m in metrics_for(sid, world)], "imported": False}
    if sid == "paper1" and world == "practice":
        wv = params["world_version"]
        if wv == "v1":
            bad = [m for m in methods if m not in ("B0", "B1", "B2", "B3")]
            if bad:
                return None, _fail("world v1 has only B0-B3 / v1 は B0〜B3 のみ: %s" % ", ".join(bad))
        for m in methods:
            if m in ("B1", "B2", "B3", "B4", "B4F", "B4S", "B4FS"):
                for sd in params["train_seeds"]:
                    if not os.path.exists(os.path.join(HIL, p1_checkpoint(m, wv, sd))):
                        return None, _fail("missing checkpoint %s" % p1_checkpoint(m, wv, sd))
        cfg["tags"] = _p1_tags(wv, methods, params["train_seeds"])
    if sid == "paper2":
        cfg["ckpt_methods"] = {P2_CKPT[m]: m for m in methods if m in P2_CKPT}
        if world == "bridge":
            cfg["reference"] = methods[0] if cfg["reference"] not in methods else cfg["reference"]
    return cfg, None


def _folder_name(cfg, stamp):
    world_methods = [m["id"] for m in STUDIES[cfg["study"]]["methods"]
                     if cfg["world"] in m["worlds"] and not m.get("hidden")]
    ms = "all" if cfg["methods"] == world_methods else "-".join(cfg["methods"])
    return "%s_%s_%s_%s" % (cfg["type"], stamp, cfg["world"], ms[:60])


def launch_cmd(d, rid, nice=10):
    """The systemd-run command line of a run's job unit. / ジョブユニットの起動コマンド"""
    return ["systemd-run", "--user", "--unit=%s" % unit_name(rid), "--collect", "--quiet",
            "-p", "MemoryMax=16G", "-p", "MemorySwapMax=0", "--working-directory=%s" % HIL,
            "nice", "-n", str(int(nice)), VENV_PY, "-W", "ignore", RUN_JOB, d]


def create_run(body, launch=True, nice=10):
    """Validate, make the run folder and start its job unit -> (reply, http code). / 実行を作成して開始"""
    cfg, err = validate(body)
    if err:
        return err
    if cfg["world"] == "carla":
        why = carla_busy(fresh=True)
        if why:
            return {"error": "CARLA is busy: %s" % why}, 409
    stamp = time.strftime("%Y%m%d_%H%M%S")
    name = _folder_name(cfg, stamp)
    d = os.path.join(RUNS_DIR, cfg["study"], name)
    k = 1
    while os.path.exists(d):
        k += 1
        d = os.path.join(RUNS_DIR, cfg["study"], "%s_%d" % (name, k))
    rid = "%s--%s" % (cfg["study"], os.path.basename(d))
    os.makedirs(os.path.join(d, "raw"))
    cfg.update(id=rid, dir=d, created=time.time(), unit=unit_name(rid))
    _write_json(os.path.join(d, "config.json"), cfg)
    set_status(d, status="queued", progress=0.0, eta_s=None, created=cfg["created"], sim_time_s=0.0,
               message="queued")
    if launch:
        cmd = launch_cmd(d, rid, nice)
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
            ok, out = r.returncode == 0, (r.stderr or r.stdout)
        except (OSError, subprocess.SubprocessError) as exc:
            ok, out = False, str(exc)
        if not ok:
            set_status(d, status="failed", message="could not start the job unit: %s" % out[-300:])
            return {"error": "could not start the job: %s" % out[-300:], "id": rid, "dir": d}, 500
    return {"id": rid, "dir": d}, 200


# ----------------------------------------------------------------------------- imported history / 過去の結果
def _p1_published_tags(wv):
    if wv == "v2":
        t = {"B0": ["B0_v2"], "POD": ["POD_v2"], "B5": ["B5_v2"]}
        for m in ("B1", "B2", "B3", "B4", "B4F", "B4S", "B4FS", "B4conf"):
            t[m] = ["%s_s%d_v2" % (m, s) for s in range(3)]
        ms = ["B0", "B1", "B2", "B3", "B4", "B5", "POD", "B4conf"]
        if any(os.path.exists(os.path.join(P1_RES, "results_episodes_B4F_s%d_v2.csv" % s)) for s in range(3)):
            ms.insert(5, "B4F")                         # once its test files exist / 試験結果ができてから
        for m in ("B4S", "B4FS"):
            if all(os.path.exists(os.path.join(P1_RES, "results_episodes_%s_s%d_v2.csv" % (m, s))) for s in range(3)):
                ms.insert(ms.index("B5"), m)
        return {m: t[m] for m in ms}
    t = {"B0": ["B0"]}
    for m in ("B1", "B2", "B3"):
        t[m] = ["%s_s%d" % (m, s) for s in range(3)]
    return t


def imported_entries():
    """Read-only entries: published Paper 1 practice data (v2, v1) and the overnight CARLA batch.
    Their folder holds only config/status and the exported results, figures and report.
    読み取り専用の過去の結果（公表済みの練習世界データと夜間の CARLA 一括実行）"""
    out = []
    for wv, title in (("v2", "Published Paper 1 study, practice world v2"),
                      ("v1", "Published Paper 1 study, practice world v1")):
        tags = _p1_published_tags(wv)
        out.append({"study": "paper1", "folder": "imported_published_practice_%s" % wv, "type": "study",
                    "world": "practice", "name": title, "source": P1_RES, "tags": tags,
                    "methods": list(tags),
                    "params": {"world_version": wv, "seeds": 30, "scenarios": P1_SCEN,
                               "train_seeds": ["0", "1", "2"]},
                    "reproduce": "rl_delivery/research/paper1/run_v2.sh (B1-B3), run_b4_v2.log (B4); "
                                 "evaluate.py --world %s --seeds 30 --workers 12 --tag <M>[_s<seed>]_%s"
                                 % (wv, wv)})
    batch = os.path.join(P1_RES, "carla_all")
    rec = _read_json(os.path.join(batch, "carla_all_runs.json")) or {}
    st = rec.get("settings", {})
    out.append({"study": "paper1", "folder": "imported_carla_all_overnight", "type": "multiseed",
                "world": "carla", "name": "Overnight CARLA batch, all methods (OitaKosen)", "source": batch,
                "methods": st.get("methods") or ["off", "B0", "B1", "B2", "B3", "B4", "B5"],
                "params": {"order_seeds": st.get("seeds"), "sim_minutes": st.get("sim_minutes"),
                           "speed": st.get("speed")}, "live_unit": "p1-carla-all",
                "reproduce": "rl_delivery/research/paper1/carla_all_methods.py --seeds %s --sim-minutes %s "
                             "--speed %s --out rl_delivery/research/paper1/carla_all"
                             % (" ".join(str(x) for x in st.get("seeds", [7, 8, 9, 10])),
                                st.get("sim_minutes", 45), st.get("speed", 2))})
    return out


def ensure_imported():
    """Create / refresh the folders of the imported entries (config.json only). / 過去の結果のフォルダを用意"""
    for e in imported_entries():
        d = os.path.join(RUNS_DIR, e["study"], e["folder"])
        os.makedirs(d, exist_ok=True)
        cfg = dict(e, id="%s--%s" % (e["study"], e["folder"]), dir=d, imported=True,
                   reference=reference_for(e["study"], e["world"]),
                   metrics=[m["key"] for m in metrics_for(e["study"], e["world"])])
        old = _read_json(os.path.join(d, "config.json")) or {}
        cfg["created"] = old.get("created") or _src_mtime(cfg) or time.time()
        if {k: v for k, v in old.items() if k != "created"} != {k: v for k, v in cfg.items() if k != "created"}:
            _write_json(os.path.join(d, "config.json"), cfg)


def _src_mtime(cfg):
    sig = _sig(cfg, cfg["dir"])
    return max((s[1] for s in sig), default=0) / 1e9 or None


# ----------------------------------------------------------------------------- listing / 一覧
def folder_size(d):
    tot = 0
    for root, _dirs, files in os.walk(d):
        for f in files:
            try:
                tot += os.path.getsize(os.path.join(root, f))
            except OSError:
                pass
    return tot


def _entry(cfg, d, check_unit=True):
    st = _read_json(os.path.join(d, "status.json")) or {}
    status = st.get("status", "queued")
    if cfg.get("imported"):
        live = cfg.get("live_unit")
        status = "running" if live and unit_active(live) else "done"
        st.setdefault("progress", 1.0 if status == "done" else None)
    elif status in ACTIVE and check_unit and time.time() - st.get("updated", 0) > 30 \
            and not unit_active(cfg.get("unit") or unit_name(cfg["id"])):
        status = "failed"                    # the unit died without saying so / ユニットが無言で終了
        set_status(d, status="failed", message=(st.get("message") or "") + " (job unit ended unexpectedly)")
    # "seeds" is a NUMBER (independent replications, as the page's contract says); the detail goes to
    # seeds_detail (a dict / list here once blanked the page: React cannot render an object)
    # seeds は数（独立な反復の数）。内訳は seeds_detail へ（オブジェクトを渡すとページが白紙になった）
    p = cfg.get("params", {})
    lst = lambda v: v if isinstance(v, (list, tuple)) else ([] if v in (None, "") else [v])
    if cfg["world"] == "carla":
        os_ = lst(p.get("order_seeds"))
        seeds, detail = len(os_), "order seeds " + ", ".join(str(x) for x in os_)
    elif cfg["study"] == "paper1":
        sc, ts, days = lst(p.get("scenarios")), lst(p.get("train_seeds")), p.get("seeds") or 0
        seeds = int(days) * max(1, len(sc))
        detail = "%s test days x %d scenarios (paired days); training seeds %s" % (days, len(sc), ", ".join(str(x) for x in ts) or "-")
    else:
        sv = p.get("seeds")
        seeds = len(sv) if isinstance(sv, (list, tuple)) else (sv if isinstance(sv, int) else None)
        detail = "trip seeds %s, trips %s, distances %s" % (sv, p.get("trips"), p.get("dists"))
    sim = st.get("sim_time_s")
    if cfg.get("imported"):
        sim = _imported_sim_time(cfg)
    return {"id": cfg["id"], "study": cfg["study"], "name": cfg.get("name") or "", "type": cfg["type"],
            "world": cfg["world"], "methods": cfg.get("methods", []), "seeds": seeds, "seeds_detail": detail, "status": status,
            "progress": st.get("progress", 0.0), "eta_s": st.get("eta_s"),
            "created": cfg.get("created"), "updated": st.get("updated") or cfg.get("created"),
            "size_bytes": folder_size(d), "sim_time_s": sim, "imported": bool(cfg.get("imported")),
            "readonly": bool(cfg.get("imported")), "read_only": bool(cfg.get("imported")), "message": st.get("message", ""), "params": p}


def _imported_sim_time(cfg):
    if cfg["world"] == "carla":
        rec = _read_json(os.path.join(cfg["source"], "carla_all_runs.json")) or {}
        return round(sum((r.get("sim_minutes") or 0) * 60.0 for r in rec.get("runs", []) if r.get("ok")), 1)
    n = sum(len(v) for v in cfg.get("tags", {}).values())
    return n * len(cfg["params"].get("scenarios", [])) * cfg["params"].get("seeds", 0) * 10800.0


def list_runs(study=None):
    """Every run (newest first), imported history included. / 全実行の一覧（新しい順）"""
    ensure_imported()
    out = []
    for sid in ([study] if study else list(STUDIES)):
        if sid not in STUDIES:
            continue
        for cp in glob.glob(os.path.join(RUNS_DIR, sid, "*", "config.json")):
            cfg = _read_json(cp)
            if not cfg or "id" not in cfg:
                continue
            try:
                out.append(_entry(cfg, os.path.dirname(cp)))
            except Exception as exc:          # a half-written run must not break the list / 書き込み途中
                out.append({"id": cfg["id"], "study": sid, "status": "failed", "message": str(exc)[:200]})
    out.sort(key=lambda e: e.get("created") or 0, reverse=True)
    return out


def _tail(p, n=4000):
    try:
        with open(p, "rb") as f:
            f.seek(0, 2)
            sz = f.tell()
            f.seek(max(0, sz - n))
            return f.read().decode("utf-8", "replace")
    except OSError:
        return ""


def _json_safe(o):
    if isinstance(o, float):
        return o if math.isfinite(o) else None
    if isinstance(o, dict):
        return {k: _json_safe(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_json_safe(v) for v in o]
    return o


def get_run(rid):
    """One run with log tail, summary, paired tests, replications, figures and report. / 実行の詳細"""
    d = run_dir(rid)
    if d is None:
        return None
    if rid.split("--", 1)[1].startswith("imported_"):
        ensure_imported()
    cfg = _read_json(os.path.join(d, "config.json"))
    if not cfg:
        return None
    e = _entry(cfg, d)
    try:
        data = compute_cached(cfg, d)
    except Exception as exc:                  # partial raw files while running / 実行中の途中ファイル
        data = {"summary": {}, "paired": [], "replications": {}, "metrics": metrics_for(cfg["study"], cfg["world"]),
                "error": str(exc)[:300]}
    paired_rows = [{k: v for k, v in r.items()} for r in data.get("paired", [])]
    figs = _read_json(os.path.join(d, "figures", "index.json")) or []
    rep_files = sorted(os.path.relpath(p, d) for p in glob.glob(os.path.join(d, "report", "**", "*"), recursive=True)
                       if os.path.isfile(p))
    e.update(log_tail=_tail(os.path.join(d, "log.txt")), summary=data.get("summary", {}), paired=paired_rows,
             replications=data.get("replications", {}), metrics=data.get("metrics", []),
             reference=data.get("reference") or cfg.get("reference"), contrasts=data.get("contrasts", []),
             figures=figs, report={"tex": "report/report.tex" if os.path.exists(os.path.join(d, "report", "report.tex"))
                                   else None, "files": rep_files},
             config={k: v for k, v in cfg.items() if k not in ("dir",)}, error=data.get("error"),
             export_stale=bool(cfg.get("imported")) and _export_stale(cfg, d))
    return _json_safe(e)


def _export_stale(cfg, d):
    idx = os.path.join(d, "figures", "index.json")
    if not os.path.exists(idx):
        return True
    return (_src_mtime(cfg) or 0) > os.path.getmtime(idx)


def export_imported(rid, nice=19):
    """Start the export (results, figures, report) of an imported entry in its own unit.
    過去の結果の書き出しを別ユニットで開始"""
    d = run_dir(rid)
    if d is None or not os.path.exists(os.path.join(d, "config.json")):
        return {"error": "not found"}, 404
    unit = "research-export-%s" % rid
    if unit_active(unit):
        return {"ok": True, "running": True}, 200
    cmd = ["systemd-run", "--user", "--unit=%s" % unit, "--collect", "--quiet", "-p", "MemoryMax=4G",
           "--working-directory=%s" % HIL, "nice", "-n", str(int(nice)), VENV_PY, "-W", "ignore", RUN_JOB,
           "--export-only", d]
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
    except (OSError, subprocess.SubprocessError) as exc:
        return {"error": str(exc)}, 500
    if r.returncode != 0:
        return {"error": (r.stderr or r.stdout)[-300:]}, 500
    return {"ok": True, "running": True}, 200


def stop_run(rid):
    """Stop a run's job unit and mark it stopped. / 実行を止める"""
    d = run_dir(rid)
    if d is None or not os.path.exists(os.path.join(d, "config.json")):
        return {"error": "not found"}, 404
    cfg = _read_json(os.path.join(d, "config.json")) or {}
    if cfg.get("imported"):
        return {"error": "imported results are read-only / 過去の結果は読み取り専用"}, 400
    st = _read_json(os.path.join(d, "status.json")) or {}
    _systemctl("stop", unit_name(rid), timeout=60)
    if st.get("status") in ACTIVE:
        set_status(d, status="stopped", message="stopped from the dashboard", eta_s=None)
    return {"ok": True}, 200


# ----------------------------------------------------------------------------- files / ファイル
def safe_file(rid, rel):
    """Absolute path of a file inside a run folder, or None (no escaping the folder). / 実行フォルダ内のファイル"""
    d = run_dir(rid)
    if d is None or not rel:
        return None
    root = os.path.realpath(d)
    p = os.path.realpath(os.path.join(root, rel))
    if not p.startswith(root + os.sep) or not os.path.isfile(p):
        return None
    return p


def zip_run(rid):
    """The whole run folder as an in-memory zip (BytesIO), or None. / 実行フォルダを zip に"""
    d = run_dir(rid)
    if d is None or not os.path.isdir(d):
        return None
    buf = io.BytesIO()
    base = os.path.basename(d)
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as z:
        for root, _dirs, files in os.walk(d):
            for f in sorted(files):
                if f.endswith(".tmp"):
                    continue
                p = os.path.join(root, f)
                z.write(p, os.path.join(base, os.path.relpath(p, d)))
    buf.seek(0)
    return buf

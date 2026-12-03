"""Paper 2 data sheet and results page data (porter bots; preliminary, no B baselines yet).

  ../../carla-venv/bin/python -m rl_delivery.paper2_report --eval      # evaluate the latest porter brain + rule
  ../../carla-venv/bin/python -m rl_delivery.paper2_report             # rebuild the sheet only

Paper 2 (research plan: "Pedestrian- and Traffic-Aware Routing for Autonomous MiniPods")
studies the hub's sidewalk robots (porter bots). Until the matched baselines (B0-Bn) are
defined, its results are the porter driving brain (env_porter.py) against the rule
baseline (rule_policy, uses the walking-distance map the brain never sees):
  - the training curve (results/porter_progress.csv),
  - full evaluations (--eval): the latest checkpoint and the rule, the same fixed trips
    (door / lobby / return, seeds 9000+) at several trip lengths ->
    research/paper2/eval_<YYYYMMDD_HHMM>.json,
  - the 30-minute training checks (results/porter_checks.md).
The data sheet research/paper2/paper2_results.csv has one row per (evaluation, method,
trip length, job). ``build()`` returns everything for /rl/paper2/data (dashboard).

Paper 2（ポーター）の結果シートと結果ページのデータ（暫定、B 基準はまだない）。
"""
import argparse
import csv
import glob
import json
import os
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(HERE, "results")
OUT = os.path.join(HERE, "research", "paper2")
SHEET = os.path.join(OUT, "paper2_results.csv")
DISTS = (30, 60, 100, 150, 250, 400)
FIELDS = ["eval", "time", "map", "method", "checkpoint", "steps", "dist_m", "job", "trips", "success",
          "hit_pedestrian", "stuck", "timeout", "road_s", "red_s", "lawn_s", "bumps", "near_s", "wrong", "time_s"]


def _num(v):
    try:
        f = float(v)
        return f if np.isfinite(f) else None
    except (TypeError, ValueError):
        return v if v not in ("", None) else None


def evaluate(n=30, map_name=None, dists=DISTS, ckpt=None, rule=True, out_file=None, brain=True):
    """Latest porter checkpoint and the rule baseline on the same trips. ``ckpt`` evaluates that
    checkpoint instead of the latest, ``brain=False`` / ``rule=False`` skip the brain / the rule, ``out_file`` saves the JSON there
    instead of research/paper2/eval_<stamp>.json (research_runs / run_job.py use these).
    最新ブレインと基準を同じ試験で。ckpt で別のチェックポイント、rule=False で基準を省略、out_file で保存先を指定。"""
    from rl_delivery.env_porter import MODES, rule_policy, env_for
    from rl_delivery.train import CKPT
    ck = [] if not brain else [ckpt] if ckpt else \
        sorted(glob.glob(os.path.join(CKPT, "porter", "step_*.zip")), key=os.path.getmtime)
    model, ck_name, steps = None, None, None
    if ck:
        from sb3_contrib import RecurrentPPO
        model = RecurrentPPO.load(ck[-1], device="cpu")
        ck_name = os.path.basename(ck[-1])
        steps = int(ck_name.split("_")[1].split(".")[0])
        meta = ck[-1][:-4] + ".json"
        if os.path.exists(meta) and not map_name:
            with open(meta) as f:
                map_name = json.load(f).get("map")
    map_name = map_name or "OitaKosen"
    stamp = time.strftime("%Y%m%d_%H%M%S")   # seconds: two runs in a minute must not overwrite / 同じ分でも上書きしない
    rows = []
    for method in (["porter_rl"] if model is not None else []) + (["rule"] if rule else []):
        for dist in dists:
            env = env_for(model if method == "porter_rl" else None, map_name, seed=9000, dist=dist)
            acc = {m: [] for m in MODES}
            for k in range(n):
                mode = MODES[k % 3]
                obs, _ = env.reset(seed=9000 + k, options={"mode": mode})
                state, start = None, np.ones((1,), dtype=bool)
                while True:
                    if method == "rule":
                        act = rule_policy(env)
                    else:
                        act, state = model.predict(obs[None], state=state, episode_start=start, deterministic=True)
                        act = act[0]
                    start = np.zeros((1,), dtype=bool)
                    obs, r, d, t, info = env.step(act)
                    if d or t:
                        break
                acc[mode].append(info)
            for job in list(MODES) + ["all"]:
                infos = [i for m in MODES for i in acc[m]] if job == "all" else acc[job]
                if not infos:
                    continue
                q = len(infos)
                rows.append({"eval": stamp, "time": time.strftime("%Y-%m-%d %H:%M"), "map": map_name, "method": method,
                             "checkpoint": ck_name if method == "porter_rl" else "rule_policy",
                             "steps": steps if method == "porter_rl" else "", "dist_m": dist, "job": job, "trips": q,
                             "success": round(sum(i["success"] for i in infos) / q, 3),
                             "hit_pedestrian": round(sum(i["outcome"] == "hit_pedestrian" for i in infos) / q, 3),
                             "stuck": round(sum(i["outcome"] == "stuck" for i in infos) / q, 3),
                             "timeout": round(sum(i["outcome"] == "timeout" for i in infos) / q, 3),
                             **{k: round(sum(i[k] for i in infos) / q, 2)
                                for k in ("road_s", "red_s", "lawn_s", "bumps", "near_s", "wrong")},
                             "time_s": round(sum(i["steps"] for i in infos) * 0.25 / q, 1)})
            print("[paper2] %s %3d m: success %.0f%%" % (method, dist,
                  100 * next(r["success"] for r in rows[::-1] if r["job"] == "all")), flush=True)
    out_file = out_file or os.path.join(OUT, "eval_%s.json" % stamp)
    os.makedirs(os.path.dirname(out_file), exist_ok=True)
    with open(out_file, "w") as f:
        json.dump({"eval": stamp, "map": map_name, "checkpoint": ck_name, "steps": steps, "n": n, "rows": rows}, f, indent=1)
    return rows


def write_sheet():
    """The data sheet from every saved evaluation. / 全評価から結果シートを作る"""
    rows = []
    for p in sorted(glob.glob(os.path.join(OUT, "eval_*.json"))):
        with open(p) as f:
            rows += json.load(f)["rows"]
    os.makedirs(OUT, exist_ok=True)
    with open(SHEET, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, "") for k in FIELDS})
    return rows


def _checks():
    p = os.path.join(RES, "porter_checks.md")
    out = []
    if not os.path.exists(p):
        return out
    for line in open(p, encoding="utf-8"):
        cells = [c.strip() for c in line.strip().strip("|").split("|")]
        if len(cells) >= 6 and cells[0] and not cells[0].startswith(("Time", "---", "#")):
            out.append({"time": cells[0], "steps": cells[1], "dist": cells[2], "success": cells[3], "rule": cells[4],
                        "note": " | ".join(cells[5:])})
    return out


def build():
    """Everything the Paper 2 page shows. / 結果ページ用の全データ"""
    prog = []
    pp = os.path.join(RES, "porter_progress.csv")
    if os.path.exists(pp):
        with open(pp, newline="") as f:
            prog = [{k: _num(v) for k, v in r.items()} for r in csv.DictReader(f)]
    rows = write_sheet()
    state = {}
    try:
        with open(os.path.join(RES, "train_state_porter.json")) as f:
            state = json.load(f)
    except (OSError, ValueError):
        pass
    alive = False
    try:
        import subprocess
        ps = subprocess.run(["ps", "-eo", "args"], capture_output=True, text=True, timeout=5).stdout
        alive = any("rl_delivery.train" in l and "--brain porter" in l for l in ps.splitlines())
    except Exception:
        pass
    evals = sorted({r["eval"] for r in rows})
    files = [pp, SHEET, os.path.join(RES, "porter_checks.md")]
    return {"progress": prog, "sheet": rows, "evals": evals, "latest_eval": evals[-1] if evals else None,
            "checks": _checks(), "state": state, "training_alive": alive, "dists": list(DISTS),
            "sheet_file": os.path.relpath(SHEET, os.path.dirname(HERE)),
            "updated": max([os.path.getmtime(p) for p in files if os.path.exists(p)] or [time.time()])}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--eval", action="store_true", help="evaluate the latest porter brain and the rule first")
    ap.add_argument("--n", type=int, default=30, help="trips per trip length (a third per job)")
    ap.add_argument("--map", default="")
    a = ap.parse_args()
    if a.eval:
        evaluate(a.n, a.map or None)
    rows = write_sheet()
    print("[paper2] sheet %s: %d rows" % (SHEET, len(rows)))


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Execute one research run from its folder, then export results, figures and a LaTeX report.

  ../../carla-venv/bin/python rl_delivery/research/run_job.py <run dir>                # evaluate + export
  ../../carla-venv/bin/python rl_delivery/research/run_job.py --export-only <run dir>  # export only

Started by the dashboard (research_runs.create_run) as the systemd user unit ``research-<id>`` under
MemoryMax and nice; never more than 8 worker processes. Reads <dir>/config.json (docs/RESEARCH_RUNS.md):

  Paper 1, practice   one ``rl_delivery.paper1.evaluate`` per method x training seed into raw/ with the
                      settings of the published v2 runs (run_v2.sh / run_b4_v2.log: --world v2, all paired
                      test days from seed 1000, B4 on B2's checkpoint, tags <M>[_s<seed>]_v2); status.json
                      progress after each
  Paper 1, CARLA      ``research/paper1/carla_all_methods.py --methods .. --seeds .. --sim-minutes .. --speed ..
                      --out raw/`` (relaunches the pipeline through the launcher; one CARLA at a time)
  Paper 2, practice   ``paper2_report.evaluate`` per method (rule / each porter checkpoint) into raw/eval_<m>.json
  Paper 2, bridge     ``research/porter_bridge_eval.py`` per trip seed into raw/bridge_s<seed>.json (no CARLA)

Export: results/summary.csv (method x metric: mean, ci95 half-width by t, n), results/paired.csv (vs the
reference and the study's standard contrasts: diff, ci95, p paired t, p Wilcoxon (normal approximation),
p Bonferroni over the metrics of each contrast), results/replications.csv; figures/*.png (150 dpi) + *.eps
(English, white background, light grey grid, bold left titles, no top/right spines): per-metric bars with
CI, box plots over replications (dots + white mean diamond), paired-difference dots vs the reference,
per-scenario bars, value in each replication; report/report.tex (+ report/figures/) in the user's
multi-seed report style, or the Paper 1 report generator when it offers ``--run-dir``.

研究実行を 1 つ実行し（config.json に従う）、結果・図・LaTeX 報告書を書き出す。ダッシュボードが
systemd ユーザーユニット research-<id> として起動する（メモリ上限・nice 付き、ワーカーは最大 8）。
"""
import argparse
import csv
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
HIL = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HIL)
import research_runs as R  # noqa: E402

PY = R.VENV_PY if os.path.exists(R.VENV_PY) else sys.executable
REPORT_GEN = os.path.expanduser("~/CARAL Paper 1/07_latex/make_report.py")
EP_S = 10800.0                          # env_fleet.EP_S: one practice day = 3 h simulated / 1 日 = 3 時間
STATE = {"child": None, "dir": None, "cfg": None}


def log(*a):
    print(time.strftime("%m-%d %H:%M:%S"), *a, flush=True)


def status(**kw):
    return R.set_status(STATE["dir"], **kw)


def _on_term(signum, _frame):
    """Stop from the dashboard (systemctl stop): end the child, mark the run stopped. / 停止要求"""
    p = STATE["child"]
    if p is not None and p.poll() is None:
        try:
            p.terminate()
            p.wait(timeout=20)
        except Exception:                  # noqa: BLE001
            p.kill()
    cfg = STATE["cfg"] or {}
    if cfg.get("world") == "carla":
        try:                               # end the method runs on the live pipeline / 実行中の手法を終える
            import pipeline_control as pc
            pc.request(pc.CONTROL_PATH, "delivery", vans=0, lmh=0, charge_stations=4, charge_mode="random",
                       paper1_recovery="off", paper1_seed="0")
        except Exception as exc:           # noqa: BLE001
            log("could not end the CARLA runs:", exc)
    if STATE["dir"]:
        status(status="stopped", message="stopped (signal %d)" % signum, eta_s=None)
    log("stopped by signal", signum)
    os._exit(143)


def run_child(cmd, env=None):
    """Run one evaluator; its output goes into log.txt (our stdout). / 評価プログラムを 1 つ実行"""
    log("$", " ".join(cmd))
    with open(os.path.join(STATE["dir"], "raw", "commands.txt"), "a") as f:
        f.write(" ".join(("'%s'" % c if " " in c else c) for c in cmd) + "\n")
    p = subprocess.Popen(cmd, cwd=HIL, env=env, stdout=sys.stdout, stderr=sys.stderr)
    STATE["child"] = p
    rc = p.wait()
    STATE["child"] = None
    return rc


def _eta(t0, done_w, total_w):
    return None if done_w <= 0 else round((time.time() - t0) / done_w * (total_w - done_w), 0)


# ----------------------------------------------------------------------------- evaluation / 評価
def _free_gb():
    try:
        with open("/proc/meminfo") as f:
            for line in f:
                if line.startswith("MemAvailable:"):
                    return float(line.split()[1]) / 1024.0 / 1024.0
    except (OSError, ValueError):
        pass
    return None


def wait_for_memory(need_gb):
    """Pause before the next evaluation while less than ``need_gb`` is free. / 空きメモリが戻るまで待つ"""
    if not need_gb:
        return
    told = False
    while True:
        free = _free_gb()
        if free is None or free >= need_gb:
            return
        if not told:
            log("paused: %.1f GB free < %.1f GB" % (free, need_gb))
            status(message="paused: %.1f GB free memory < %.1f GB" % (free, need_gb))
            told = True
        time.sleep(30)


def eval_p1_practice(cfg, d):
    p = cfg["params"]
    COST = {m: c["s_per_rep"] for m, c in R.cost_table()["paper1"]["practice"].items()}
    wv = p["world_version"]
    raw = os.path.join(d, "raw")
    jobs = []
    for m in cfg["methods"]:
        for k, tag in enumerate(cfg["tags"][m]):
            ck = R.p1_checkpoint(m, wv, p["train_seeds"][k]) if m in ("B1", "B2", "B3", "B4", "B4F", "B4S", "B4FS") else None
            jobs.append((m, tag, ck))
    n_ep = len(p["scenarios"]) * p["seeds"]
    total = sum(COST.get(m, 1.0) for m, _t, _c in jobs)
    done, sim, t0 = 0.0, 0.0, time.time()
    for i, (m, tag, ck) in enumerate(jobs):
        out = os.path.join(raw, "results_episodes_%s.csv" % tag)
        if not os.path.exists(out):
            wait_for_memory(p.get("min_free_mem_gb"))
            status(status="running", message="%s (%d / %d)" % (tag, i + 1, len(jobs)))
            cmd = [PY, "-W", "ignore", "-m", "rl_delivery.paper1.evaluate", "--method", m, "--world", wv,
                   "--scenarios", ",".join(p["scenarios"]), "--seeds", str(p["seeds"]),
                   "--first-seed", str(p.get("first_seed", R.SEED0)),
                   "--workers", str(min(R.MAX_WORKERS, p["workers"])), "--out", raw, "--tag", tag]
            if ck:
                cmd += ["--checkpoint", ck]
            if run_child(cmd) != 0:
                raise RuntimeError("evaluate.py failed for %s" % tag)
        done += COST.get(m, 1.0)
        sim += n_ep * EP_S
        status(progress=round(done / total, 4), eta_s=_eta(t0, done, total), sim_time_s=sim)


def _carla_done(path, methods, seeds):
    rec = R._read_json(path) or {}
    got = {(r["method"], r["order_seed"]): r for r in rec.get("runs", []) if r.get("error") is None}
    sim = sum((r.get("sim_minutes") or 0) * 60.0 for r in got.values())
    return len([k for k in got if k[0] in methods and k[1] in seeds]), sim


def eval_p1_carla(cfg, d):
    p = cfg["params"]
    raw = os.path.join(d, "raw")
    cmd = [PY, "-W", "ignore", os.path.join(R.P1_RES, "carla_all_methods.py"), "--methods"] + cfg["methods"] + \
          ["--seeds"] + [str(s) for s in p["order_seeds"]] + \
          ["--sim-minutes", str(p["sim_minutes"]), "--speed", str(p["speed"]), "--out", raw]
    log("$", " ".join(cmd))
    with open(os.path.join(raw, "commands.txt"), "a") as f:
        f.write(" ".join(cmd) + "\n")
    proc = subprocess.Popen(cmd, cwd=HIL, stdout=sys.stdout, stderr=sys.stderr)
    STATE["child"] = proc
    total = len(cfg["methods"]) * len(p["order_seeds"])
    t0 = time.time()
    status(status="running", message="CARLA runs (the pipeline is relaunched)")
    while proc.poll() is None:
        time.sleep(20)
        n, sim = _carla_done(os.path.join(raw, "carla_all_runs.json"), cfg["methods"], p["order_seeds"])
        status(progress=round(n / max(total, 1), 4), eta_s=_eta(t0, n, total), sim_time_s=sim,
               message="CARLA runs: %d / %d" % (n, total))
    STATE["child"] = None
    if proc.returncode != 0:
        raise RuntimeError("carla_all_methods.py exited with %d" % proc.returncode)


def eval_p2_practice(cfg, d):
    os.environ.setdefault("OMP_NUM_THREADS", "2")
    import torch
    torch.set_num_threads(2)
    from rl_delivery import paper2_report as P2
    p = cfg["params"]
    dists = tuple(int(x) for x in p["dists"])
    t0 = time.time()
    for i, m in enumerate(cfg["methods"]):
        out = os.path.join(d, "raw", "eval_%s.json" % m)
        status(status="running", message="%s (%d / %d)" % (m, i + 1, len(cfg["methods"])))
        if not os.path.exists(out):
            log("paper2_report.evaluate", m, "trips", p["trips"], "dists", dists, "map", p["map"])
            with open(os.path.join(d, "raw", "commands.txt"), "a") as f:
                f.write("python -c 'from rl_delivery import paper2_report as P; P.evaluate(n=%d, map_name=\"%s\", "
                        "dists=%s, %s, out_file=\"raw/eval_%s.json\")'\n"
                        % (p["trips"], p["map"], dists, "brain=False" if m == "rule"
                           else "ckpt=\"%s\", rule=False" % R.method_info("paper2", m)["checkpoint"], m))
            if m == "rule":
                P2.evaluate(p["trips"], p["map"], dists, brain=False, out_file=out)
            else:
                P2.evaluate(p["trips"], p["map"], dists, ckpt=os.path.join(HIL, R.method_info("paper2", m)["checkpoint"]),
                            rule=False, out_file=out)
        status(progress=round((i + 1) / len(cfg["methods"]), 4),
               eta_s=_eta(t0, i + 1, len(cfg["methods"])),
               sim_time_s=None)


def eval_p2_bridge(cfg, d):
    p = cfg["params"]
    t0 = time.time()
    for i, s in enumerate(p["seeds"]):
        out = os.path.join(d, "raw", "bridge_s%d.json" % s)
        status(status="running", message="trip seed %d (%d / %d)" % (s, i + 1, len(p["seeds"])))
        if not os.path.exists(out):
            cmd = [PY, "-W", "ignore", "-m", "rl_delivery.research.porter_bridge_eval"]
            for m in cfg["methods"]:
                cmd += ["--ckpt", R.method_info("paper2", m)["checkpoint"]]
            for mp in p["maps"]:
                cmd += ["--map", mp]
            cmd += ["--trips", str(p["trips"]), "--walkers", str(p["walkers"]), "--seed", str(s), "--out", out]
            if p.get("paint") and p["paint"] != "own":
                cmd += ["--paint", p["paint"]]
            env = dict(os.environ, OMP_NUM_THREADS="2")
            if run_child(cmd, env=env) != 0:
                raise RuntimeError("porter_bridge_eval failed for seed %d" % s)
        status(progress=round((i + 1) / len(p["seeds"]), 4), eta_s=_eta(t0, i + 1, len(p["seeds"])))


EVAL = {("paper1", "practice"): eval_p1_practice, ("paper1", "carla"): eval_p1_carla,
        ("paper2", "practice"): eval_p2_practice, ("paper2", "bridge"): eval_p2_bridge}


# ----------------------------------------------------------------------------- results CSVs / 結果の表
def _f(v, nd=6):
    return "" if v is None or (isinstance(v, float) and not math.isfinite(v)) else (round(v, nd) if isinstance(v, float) else v)


def write_results(cfg, data, d):
    os.makedirs(os.path.join(d, "results"), exist_ok=True)
    with open(os.path.join(d, "results", "summary.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["method", "metric", "mean", "ci95", "n", "sd", "min", "max"])
        for m, per in data["summary"].items():
            for mt in data["metrics"]:
                s = per[mt["key"]]
                w.writerow([m, mt["key"], _f(s["mean"]), _f(s["ci95"]), s["n"], _f(s["sd"]), _f(s["min"]), _f(s["max"])])
    with open(os.path.join(d, "results", "paired.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["a", "b", "metric", "diff", "ci95", "p_t", "p_wilcoxon", "p_bonferroni", "n", "mean_a",
                    "mean_b", "better"])
        for r in data["paired"]:
            w.writerow([r["a"], r["b"], r["metric"], _f(r["diff"]), _f(r["ci95"]), _f(r["p_t"], 12),
                        _f(r["p_wilcoxon"], 12), _f(r["p_bonferroni"], 12), r["n"], _f(r["mean_a"]),
                        _f(r["mean_b"]), r["better"] or ""])
    keys = [mt["key"] for mt in data["metrics"]]
    with open(os.path.join(d, "results", "replications.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["method", "replication", "scenario"] + keys)
        for m, reps in data["replications"].items():
            for r in reps:
                w.writerow([m, r["replication"], r.get("scenario") or ""] + [_f(r.get(k)) for k in keys])


# ----------------------------------------------------------------------------- figures / 図（英語）
def _plt():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9, "axes.titlesize": 10, "font.family": "DejaVu Sans",
                         "figure.facecolor": "white", "axes.facecolor": "white", "savefig.facecolor": "white"})
    return plt


def light(c, f=0.65):
    c = c.lstrip("#")
    r, g, b = (int(c[i:i + 2], 16) for i in (0, 2, 4))
    return "#%02x%02x%02x" % tuple(int(v + (255 - v) * f) for v in (r, g, b))


def style(ax, title=None, ygrid=True, xgrid=False):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color("#888888")
    ax.set_axisbelow(True)
    if ygrid:
        ax.yaxis.grid(True, color="#e3e3e3", lw=0.8)
    if xgrid:
        ax.xaxis.grid(True, color="#e3e3e3", lw=0.8)
    ax.tick_params(colors="#333333", length=3)
    if title:
        ax.set_title(title, loc="left", fontweight="bold")


def _mlabel(mt):
    return mt["label"] + (" [%s]" % mt["unit"] if mt["unit"] else "")


class Figs(object):
    """Collects figures into figures/ (PNG 150 dpi + EPS) and their index. / 図を保存して一覧を作る"""

    def __init__(self, d):
        self.dir = os.path.join(d, "figures")
        os.makedirs(self.dir, exist_ok=True)
        for f in os.listdir(self.dir):
            if f.endswith((".png", ".eps")):
                os.remove(os.path.join(self.dir, f))
        self.index = []

    def save(self, fig, name, title, plt, caption=""):
        fig.savefig(os.path.join(self.dir, name + ".png"), dpi=150, bbox_inches="tight")
        fig.savefig(os.path.join(self.dir, name + ".eps"), bbox_inches="tight")
        plt.close(fig)
        self.index.append({"name": name, "title": title, "file": "figures/%s.png" % name,
                           "eps": "figures/%s.eps" % name, "caption": caption})


def _grid(plt, n, ncols=4, w=3.6, h=2.7):
    ncols = max(1, min(ncols, n))
    nrows = int(math.ceil(n / float(ncols)))
    fig, axes = plt.subplots(nrows, ncols, figsize=(w * ncols, h * nrows), squeeze=False)
    flat = [a for row in axes for a in row]
    for a in flat[n:]:
        a.axis("off")
    return fig, flat[:n]


def make_figures(cfg, data, d):
    plt = _plt()
    figs = Figs(d)
    mets = data["metrics"]
    methods = data["methods"]
    if not methods:
        return figs.index
    col = {m: (R.method_info(cfg["study"], m) or {}).get("color", "#777777") for m in methods}
    reps = data["replications"]
    summ = data["summary"]
    ref = data["reference"]
    rep_word = "seed" if cfg["world"] == "carla" else "replication"
    xs = list(range(len(methods)))

    # 1. per-metric bars with CI / 指標ごとの平均と信頼区間
    fig, axes = _grid(plt, len(mets))
    for ax, mt in zip(axes, mets):
        mu = [summ[m][mt["key"]]["mean"] for m in methods]
        ci = [summ[m][mt["key"]]["ci95"] or 0.0 for m in methods]
        ax.bar(xs, [v if v is not None else 0 for v in mu], color=[light(col[m], 0.35) for m in methods],
               edgecolor=[col[m] for m in methods], lw=0.8, yerr=ci, capsize=3,
               error_kw={"ecolor": "#333333", "lw": 0.9})
        for x, v in zip(xs, mu):
            if v is not None:
                ax.annotate(("%%.%df" % mt["dec"]) % v, (x, v), textcoords="offset points", xytext=(0, 3),
                            ha="center", fontsize=7, color="#333333")
        ax.set_xticks(xs)
        ax.set_xticklabels(methods, fontsize=8)
        style(ax, mt["label"])
        ax.set_ylabel(mt["unit"] or "", fontsize=8)
    fig.tight_layout()
    figs.save(fig, "fig_mean_ci", "Mean of every metric with 95 % CI", plt,
              "Mean of every metric per method; error bars are 95 %% confidence intervals over the %ss." % rep_word)

    # 2. box plots over replications / 反復ごとの箱ひげ図
    for mt in mets:
        fig, ax = plt.subplots(figsize=(max(3.6, 0.75 * len(methods) + 1.6), 3.0))
        data_m = [R._clean([r.get(mt["key"]) for r in reps[m]]) for m in methods]
        keep = [i for i, v in enumerate(data_m) if v]
        if keep:
            bp = ax.boxplot([data_m[i] for i in keep], positions=[xs[i] for i in keep], widths=0.55,
                            patch_artist=True, showfliers=False, medianprops={"color": "#222222", "lw": 1.2},
                            whiskerprops={"color": "#666666"}, capprops={"color": "#666666"})
            for patch, i in zip(bp["boxes"], keep):
                patch.set_facecolor(light(col[methods[i]], 0.6))
                patch.set_edgecolor(col[methods[i]])
            for i in keep:
                v = data_m[i]
                n = len(v)
                jit = [((k * 0.618) % 1.0 - 0.5) * 0.3 for k in range(n)]
                ax.scatter([xs[i] + j for j in jit], v, s=9, color=col[methods[i]], edgecolor="#333333",
                           lw=0.3, zorder=3)
                ax.scatter([xs[i]], [sum(v) / n], marker="D", s=30, color="white", edgecolor="black", lw=0.9,
                           zorder=4)
        ax.set_xticks(xs)
        ax.set_xticklabels(methods)
        ax.set_ylabel(_mlabel(mt))
        style(ax, mt["label"])
        fig.tight_layout()
        figs.save(fig, "fig_box_%s" % mt["key"], "Distribution: %s" % mt["label"], plt,
                  "Distribution over %ss (%s). Box = inter-quartile range, line = median, white diamond = mean, "
                  "dots = individual %ss." % (rep_word, mt["label"], rep_word))

    # 3. paired differences vs the reference / 基準との対応のある差
    others = [m for m in methods if m != ref]
    if ref in methods and others:
        fig, axes = _grid(plt, len(mets), ncols=4, w=3.6, h=0.45 * len(others) + 1.5)
        ia = {m: {r["replication"]: r for r in reps[m]} for m in methods}
        for ax, mt in zip(axes, mets):
            for yi, m in enumerate(others):
                common = [k for k in ia[m] if k in ia[ref]]
                dd = [ia[m][k].get(mt["key"]) - ia[ref][k].get(mt["key"]) for k in common
                      if ia[m][k].get(mt["key"]) is not None and ia[ref][k].get(mt["key"]) is not None]
                if not dd:
                    continue
                jit = [((k * 0.618) % 1.0 - 0.5) * 0.35 for k in range(len(dd))]
                ax.scatter(dd, [yi + j for j in jit], s=8, color=light(col[m], 0.3), edgecolor=col[m], lw=0.3)
                mu, h, _n, _s = R.mean_ci(dd)
                ax.errorbar([mu], [yi], xerr=[[h or 0.0], [h or 0.0]], fmt="o", color="black", ms=4, capsize=3,
                            lw=1.1, zorder=4)
            ax.axvline(0.0, color="#555555", ls="--", lw=0.8)
            ax.set_yticks(range(len(others)))
            ax.set_yticklabels(others, fontsize=8)
            ax.set_ylim(-0.6, len(others) - 0.4)
            ax.invert_yaxis()
            style(ax, mt["label"], ygrid=False, xgrid=True)
            ax.set_xlabel("difference to %s%s" % (ref, " [%s]" % mt["unit"] if mt["unit"] else ""), fontsize=8)
        fig.tight_layout()
        figs.save(fig, "fig_paired_differences", "Paired differences to %s" % ref, plt,
                  "Per-%s difference to %s. Each dot is one %s; the black marker is the mean with its 95 %% CI. "
                  "An interval that does not cross the dashed zero line indicates a consistent difference."
                  % (rep_word, ref, rep_word))

    # 4. per-scenario bars / シナリオ別の棒
    scen = []
    for m in methods:
        for r in reps[m]:
            if r.get("scenario") and r["scenario"] not in scen:
                scen.append(r["scenario"])
    if len(scen) >= 1 and cfg["world"] != "carla":
        for mt in [x for x in mets if x.get("primary")]:
            fig, ax = plt.subplots(figsize=(max(5.0, 0.9 * len(scen) * max(1, len(methods)) * 0.35 + 2.5), 3.0))
            wdt = 0.8 / len(methods)
            for k, m in enumerate(methods):
                mus, cis = [], []
                for sc in scen:
                    mu, h, _n, _s = R.mean_ci([r.get(mt["key"]) for r in reps[m] if r.get("scenario") == sc])
                    mus.append(mu if mu is not None else 0.0)
                    cis.append(h or 0.0)
                pos = [i - 0.4 + wdt * (k + 0.5) for i in range(len(scen))]
                ax.bar(pos, mus, wdt * 0.92, yerr=cis, capsize=2, color=light(col[m], 0.35), edgecolor=col[m],
                       lw=0.7, label=m, error_kw={"ecolor": "#333333", "lw": 0.8})
            ax.set_xticks(range(len(scen)))
            ax.set_xticklabels([s.replace("_", " ") for s in scen], fontsize=8, rotation=20 if len(scen) > 4 else 0)
            ax.set_ylabel(_mlabel(mt))
            style(ax, "%s by scenario" % mt["label"])
            ax.legend(frameon=False, fontsize=7, ncol=min(len(methods), 6), loc="upper left",
                      bbox_to_anchor=(0, -0.18 if len(scen) > 4 else -0.12))
            fig.tight_layout()
            figs.save(fig, "fig_scenario_%s" % mt["key"], "%s by scenario" % mt["label"], plt,
                      "Mean per scenario with 95 %% CI over its %ss (%s)." % (rep_word, mt["label"]))

    # 5. value in each replication / 各反復の値
    allrep = []
    for m in methods:
        for r in reps[m]:
            if r["replication"] not in allrep:
                allrep.append(r["replication"])
    fig, axes = _grid(plt, len(mets), ncols=3, w=4.4, h=2.6)
    pos = {k: i for i, k in enumerate(allrep)}
    for ax, mt in zip(axes, mets):
        for m in methods:
            pts = [(pos[r["replication"]], r.get(mt["key"])) for r in reps[m] if r.get(mt["key"]) is not None]
            if pts:
                ax.plot([p[0] for p in pts], [p[1] for p in pts], "-o", color=col[m], ms=3, lw=0.8, label=m)
        if len(allrep) <= 12:
            ax.set_xticks(range(len(allrep)))
            ax.set_xticklabels(allrep, fontsize=6, rotation=45, ha="right")
        else:
            ax.set_xlabel("%s index" % rep_word, fontsize=8)
        style(ax, mt["label"])
    if axes:
        axes[0].legend(frameon=False, fontsize=7, ncol=2)
    fig.tight_layout()
    figs.save(fig, "fig_per_replication", "Value in each %s" % rep_word, plt,
              "Value of every metric in each individual %s." % rep_word)
    with open(os.path.join(figs.dir, "index.json"), "w") as f:
        json.dump(figs.index, f, indent=1)
    return figs.index


# ----------------------------------------------------------------------------- report (LaTeX) / 報告書
PREAMBLE = r"""\documentclass[11pt,a4paper]{article}
\usepackage[margin=2cm]{geometry}
\usepackage[T1]{fontenc}
\usepackage{lmodern}
\usepackage{amsmath,amssymb}
\usepackage{graphicx}
\usepackage{booktabs}
\usepackage{longtable}
\usepackage{array}
\usepackage{float}
\usepackage{caption}
\usepackage[hidelinks]{hyperref}
\captionsetup{font=small,labelfont=bf}
\usepackage{needspace}
"""
METRIC_DEF = {
    "ontime30_per_h": "Parcels delivered within 30 min of the order, per simulated hour.",
    "ontime15_per_h": "Parcels delivered within 15 min of the order, per simulated hour.",
    "ontime60_per_h": "Parcels delivered within 60 min of the order, per simulated hour.",
    "delivered_per_h": "Parcels delivered (drone and pod), per simulated hour.",
    "drone_per_h": "Parcels delivered by drone, per simulated hour.",
    "ready_time_mean_s": "Mean time from a drone's drop-off until it is ready for the next order.",
    "ready_time_p95_s": "95th percentile of the drone ready time.",
    "ready_mean_s": "Mean time from a drone's drop-off until it is ready again (CARLA event log).",
    "recovery_failure_rate": "Share of recovery decisions that failed (drone could not be recovered as chosen).",
    "lead_mean_s": "Mean time from order to delivery.", "lead_p95_s": "95th percentile of the lead time.",
    "wait_drone_min": "Drone minutes spent waiting (charger queue, hovering for the pod) per day.",
    "wh_per_parcel": "Drone battery energy used per drone-delivered parcel.",
    "crashes": "Drone crashes per day (practice) or per run (CARLA).",
    "charger_conflicts": "Times a drone found its charger occupied.",
    "to_station": "Recovery decisions that sent the drone to a charging station.",
    "latency_mean_ms": "Mean computing time of one recovery decision (wall clock, indicative).",
    "mean_wait_s": "Mean time an order waited before pick-up (CARLA).",
    "failed": "Deliveries that failed in the run.", "charge_trips": "Drone trips to a charger in the run.",
    "sim_minutes": "Simulated minutes of the run.",
    "success": "Share of trips that ended with a correct hand-over / docking.",
    "hit_pedestrian": "Share of trips that ended with a pedestrian hit.", "stuck": "Share of trips that got stuck.",
    "timeout": "Share of trips that timed out.", "time_s": "Mean trip time (0.25 s per step).",
    "road_s": "Mean seconds per trip on the carriageway.", "red_s": "Mean seconds per trip crossing on red.",
    "lawn_s": "Mean seconds per trip on lawns.", "bumps": "Mean bumps into obstacles per trip.",
    "near_s": "Mean seconds per trip close to a pedestrian.",
    "wrong": "Mean hand-over presses away from the hand-over pose per trip.",
    "both": "Share of trips that delivered and docked back into the bay.", "deliver": "Share of trips delivered.",
    "hit": "Share of trips with a pedestrian hit.", "lost": "Share of trips lost or timed out.",
    "dock": "Share of delivered trips that docked back.", "deliver_s": "Mean deliver-leg time.",
    "return_s": "Mean return-leg time.", "bumps_per_trip": "Mean bumps per trip.",
}


def esc(s):
    s = str(s)
    for a, b in (("\\", r"\textbackslash{}"), ("&", r"\&"), ("%", r"\%"), ("$", r"\$"), ("#", r"\#"),
                 ("_", r"\_"), ("{", r"\{"), ("}", r"\}"), ("~", r"\textasciitilde{}"), ("^", r"\^{}"),
                 ("<=", r"$\leq$"), (">=", r"$\geq$")):
        s = s.replace(a, b)
    return s


def fnum(x, dec):
    if x is None or (isinstance(x, float) and not math.isfinite(x)):
        return "--"
    return ("%%.%df" % dec) % x


def pm(mu, h, dec):
    if mu is None:
        return "--"
    return "$%s \\pm %s$" % (fnum(mu, dec), fnum(h, dec)) if h is not None else "$%s$" % fnum(mu, dec)


def fp(p):
    if p is None:
        return "--"
    if p < 1e-4:
        e = int(math.floor(math.log10(max(p, 1e-300))))
        return "$%.1f\\times10^{%d}$" % (p / 10 ** e, e)
    return "%.4f" % p if p < 0.01 else "%.3f" % p


def _mname(study, m):
    return (R.method_info(study, m) or {}).get("name", m)


def _settings_rows(cfg, d):
    p = cfg.get("params", {})
    rows = [("Study", R.STUDIES[cfg["study"]]["title"]), ("World", cfg["world"]), ("Run type", cfg["type"])]
    rows += [(k.replace("_", " "), ", ".join(str(x) for x in v) if isinstance(v, list) else v) for k, v in p.items()]
    if cfg["study"] == "paper1" and cfg["world"] == "practice":
        src = cfg.get("source") or os.path.join(d, "raw")
        tags = [t for tl in cfg.get("tags", {}).values() for t in tl]
        c = next((R._read_json(os.path.join(src, "config_%s.json" % t)) for t in tags
                  if os.path.exists(os.path.join(src, "config_%s.json" % t))), None)
        if c:
            wp = c.get("world_preset", {})
            rows += [("Episode length", "%.0f s simulated (one operating period)" % c.get("episode_s", EP_S)),
                     ("Paired test days", "seeds %s" % "--".join(str(x) for x in c.get("seeds", []))),
                     ("World preset", ", ".join("%s %s" % (k, v) for k, v in wp.items())),
                     ("Drones per pod", c.get("drones")), ("Frozen rules", c.get("frozen_rules"))]
            for k, v in (c.get("params") or {}).items():
                rows.append(("param " + k.replace("_", " "), v))
            for s, v in (c.get("scenarios") or {}).items():
                rows.append(("scenario " + s, ", ".join("%s %s" % (a, b) for a, b in v.items())))
    if cfg["world"] == "carla":
        src = cfg.get("source") or os.path.join(d, "raw")
        st = (R._read_json(os.path.join(src, "carla_all_runs.json")) or {}).get("settings", {})
        rows += [("CARLA " + k.replace("_", " "), ", ".join(str(x) for x in v) if isinstance(v, list) else v)
                 for k, v in st.items()]
    return rows


def write_report(cfg, data, d, figs):
    rd = os.path.join(d, "report")
    if os.path.isdir(rd):
        shutil.rmtree(rd)
    os.makedirs(os.path.join(rd, "figures"))
    for fg in figs:
        shutil.copy(os.path.join(d, fg["file"]), os.path.join(rd, "figures", os.path.basename(fg["file"])))
    st = R.STUDIES[cfg["study"]]
    mets = data["metrics"]
    methods = data["methods"]
    summ = data["summary"]
    ref = data["reference"]
    nrep = max([len(v) for v in data["replications"].values()] or [0])
    rep_def = st["replication"].get(cfg["world"], "replication")
    rep_word = "seeds" if cfg["world"] == "carla" else "replications"
    L = ["% Auto-generated by rl_delivery/research/run_job.py -- do not edit by hand;",
         "% re-run `run_job.py --export-only <run dir>` to refresh. Compile: pdflatex report.tex (twice).",
         PREAMBLE + r"\begin{document}", "",
         r"\title{%s:\\ %s}" % (esc(st["title"]), esc(cfg.get("name") or "%s run, %s" % (cfg["type"], cfg["world"]))),
         r"\author{CARLA HIL rig research run (auto-generated)}",
         r"\date{Run \texttt{%s}}" % esc(os.path.basename(d)), r"\maketitle", r"\section{Overview}",
         "This report gives the results of one %s run of %s in the %s world: %d method(s) (%s) over %d %s. "
         "All numbers, tables and figures are computed from the evaluator's own output files in this run folder."
         % (esc(cfg["type"]), esc(st["title"]), esc(cfg["world"]), len(methods), esc(", ".join(methods)), nrep, rep_word),
         r"\section{Simulation scenario}", "Table~\\ref{tab:scenario} lists the settings of this run as recorded "
         "by the run configuration and the evaluator.",
         r"\begin{table}[H]\centering\caption{Run settings.}\label{tab:scenario}\small",
         r"\begin{tabular}{@{}l>{\raggedright\arraybackslash}p{11cm}@{}}\toprule Parameter & Value\\\midrule"]
    for k, v in _settings_rows(cfg, d):
        L.append("%s & %s\\\\" % (esc(k), esc(v)))
    L += [r"\bottomrule\end{tabular}\end{table}", r"\section{Methods}",
          r"\begin{table}[H]\centering\caption{Methods compared.}\label{tab:methods}\small",
          r"\begin{tabular}{@{}ll>{\raggedright\arraybackslash}p{9.5cm}@{}}\toprule Id & Learned & Description\\\midrule"]
    for m in methods:
        mi = R.method_info(cfg["study"], m) or {}
        desc = mi.get("name", m)
        if cfg["study"] == "paper1" and cfg["world"] == "practice" and m in ("B1", "B2", "B3", "B4", "B4F", "B4S", "B4FS"):
            desc += "; checkpoints %s" % ", ".join(cfg.get("tags", {}).get(m, []))
        if mi.get("checkpoint"):
            desc += "; checkpoint %s" % os.path.basename(mi["checkpoint"])
        L.append("%s & %s & %s\\\\" % (esc(m), "yes" if mi.get("learned") else "no", esc(desc)))
    L += [r"\bottomrule\end{tabular}\end{table}", r"\section{Experimental method}",
          "The unit of replication is the %s. Every method meets exactly the same replications, so the "
          "comparison is \\emph{paired}. For each metric and method the tables report the mean over %s and the "
          "half-width of the 95\\,\\%% confidence interval, $t_{0.975,\\,n-1}\\, s/\\sqrt{n}$, with $s$ the sample "
          "standard deviation. Differences are tested on the per-replication differences with a paired $t$-test "
          "and a Wilcoxon signed-rank test (normal approximation, zero differences dropped, tie correction). "
          "Because many metrics are tested, the paired-$t$ $p$-values are also Bonferroni-corrected (multiplied by "
          "the number of metrics tested for that contrast). The reference method is %s."
          % (esc(rep_def), rep_word, esc(ref)),
          r"\begin{table}[H]\centering\caption{Metric definitions.}\label{tab:metrics}\small",
          r"\begin{tabular}{@{}l>{\raggedright\arraybackslash}p{9.8cm}l@{}}\toprule Metric & Definition & Better\\\midrule"]
    for mt in mets:
        L.append("%s & %s & %s\\\\" % (esc(_mlabel(mt)), esc(METRIC_DEF.get(mt["key"], mt["label"])),
                                         mt["better"] or "--"))
    L += [r"\bottomrule\end{tabular}\end{table}", r"\section{Results}",
          "Table~\\ref{tab:summary} gives the mean and 95\\,\\%% CI of every metric over the %s." % rep_word]
    for chunk in [methods[i:i + 4] for i in range(0, len(methods), 4)] or [[]]:
        L += [r"\begin{table}[H]\centering\caption{Mean $\pm$ 95\,\%% CI half-width over %s.}%s\small"
              % (rep_word, r"\label{tab:summary}" if chunk == methods[:4] else ""),
              r"\begin{tabular}{@{}l%s@{}}\toprule Metric & %s\\\midrule" % ("r" * len(chunk), " & ".join(esc(m) for m in chunk))]
        for mt in mets:
            L.append("%s & %s\\\\" % (esc(_mlabel(mt)), " & ".join(
                pm(summ[m][mt["key"]]["mean"], summ[m][mt["key"]]["ci95"], mt["dec"]) for m in chunk)))
        L.append(r"\bottomrule\end{tabular}\end{table}")
    for chunk in [methods[i:i + 3] for i in range(0, len(methods), 3)]:
        L += [r"\begin{table}[H]\centering\caption{Standard deviation, minimum and maximum over %s.}\small" % rep_word,
              r"\begin{tabular}{@{}l%s@{}}\toprule & %s\\" % ("rrr" * len(chunk), " & ".join(
                  r"\multicolumn{3}{c}{%s}" % esc(m) for m in chunk)),
              "Metric & %s\\\\\\midrule" % " & ".join(["std & min & max"] * len(chunk))]
        for mt in mets:
            cells = []
            for m in chunk:
                s = summ[m][mt["key"]]
                cells += [fnum(s["sd"], mt["dec"]), fnum(s["min"], mt["dec"]), fnum(s["max"], mt["dec"])]
            L.append("%s & %s\\\\" % (esc(_mlabel(mt)), " & ".join(cells)))
        L.append(r"\bottomrule\end{tabular}\end{table}")
    if data["paired"]:
        L += ["Table~\\ref{tab:paired} tests each contrast on the per-replication differences (method $a$ minus "
              "method $b$; Bonferroni over the metrics of each contrast).",
              r"{\small", r"\begin{longtable}{@{}llrrrrr@{}}\caption{Paired differences ($a - b$), mean $\pm$ 95\,\% CI.}"
              r"\label{tab:paired}\\",
              r"\toprule Metric & $a - b$ & Difference & $n$ & $p$ (paired $t$) & $p$ (Wilcoxon) & $p$ (Bonferroni)\\"
              r"\midrule\endhead"]
        for mt in mets:
            rows = [r for r in data["paired"] if r["metric"] == mt["key"]]
            for r in rows:
                L.append("%s & %s & %s & %d & %s & %s & %s\\\\" % (
                    esc(_mlabel(mt)), esc("%s - %s" % (r["a"], r["b"])), pm(r["diff"], r["ci95"], mt["dec"]),
                    r["n"], fp(r["p_t"]), fp(r["p_wilcoxon"]), fp(r["p_bonferroni"])))
            L.append(r"\addlinespace")
        L += [r"\bottomrule\end{longtable}", "}"]
    L += [r"\subsection{Findings}"]
    if data["paired"]:
        L += ["The statements below are generated from the paired tests; a difference is called significant when "
              "its Bonferroni-corrected paired-$t$ $p$-value is below 0.05.", r"\begin{itemize}"]
        for a, b in data["contrasts"]:
            rows = [r for r in data["paired"] if r["a"] == a and r["b"] == b]
            better = [r for r in rows if r["better"] == a]
            worse = [r for r in rows if r["better"] == b]
            neutral = [r for r in rows if r["better"] is None and r["p_bonferroni"] is not None
                       and r["p_bonferroni"] < 0.05]
            ns = [r for r in rows if r["p_bonferroni"] is None or r["p_bonferroni"] >= 0.05]

            def lst(rs):
                return "; ".join("%s ($%+.*f$)" % (esc(_mlabel(next(m for m in mets if m["key"] == r["metric"]))),
                                                   next(m for m in mets if m["key"] == r["metric"])["dec"], r["diff"])
                                 for r in rs) or "none"
            txt = r"\item \textbf{%s vs %s.} Significantly better: %s. Significantly worse: %s." % (
                esc(a), esc(b), lst(better), lst(worse))
            if neutral:
                txt += " Significantly different, no better/worse direction defined: %s." % lst(neutral)
            txt += " No significant difference: %s." % (", ".join(
                esc(next(m for m in mets if m["key"] == r["metric"])["label"]) for r in ns) or "none")
            L.append(txt)
        L.append(r"\end{itemize}")
    else:
        L.append("A single method was run, so there are no paired tests; the tables above describe it alone.")
    if nrep < 5:
        L.append("\\paragraph{Caution.} Only %d %s: confidence intervals are wide and the tests have little power; "
                 "this run is a functional check, not a result." % (nrep, rep_word))
    L.append(r"\section{Statistical figures}")
    for fg in figs:
        L.append(r"\begin{figure}[H]\centering\includegraphics[width=%s]{figures/%s}" % (
            r"\linewidth" if not fg["name"].startswith("fig_box_") else r"0.6\linewidth", os.path.basename(fg["file"])))
        L.append(r"\caption{%s}\end{figure}" % esc(fg.get("caption") or fg["title"]))
    L += [r"\section{Reproducing this report}", r"\begin{verbatim}"]
    cmds = os.path.join(d, "raw", "commands.txt")
    if os.path.exists(cmds):
        with open(cmds) as f:
            for line in f.read().splitlines():
                L += [line[i:i + 100] + (" \\" if i + 100 < len(line) else "") for i in range(0, len(line), 100)]
    elif cfg.get("reproduce"):
        L.append(cfg["reproduce"])
    L += ["../../carla-venv/bin/python rl_delivery/research/run_job.py --export-only \\",
          "    rl_delivery/research/runs_ui/%s/%s" % (cfg["study"], os.path.basename(d)), r"\end{verbatim}",
          r"\sloppy", "Per-replication values are in \\texttt{results/replications.csv}; the tables above are in "
          "\\texttt{results/summary.csv} and \\texttt{results/paired.csv}; the evaluator's own files are in "
          "\\texttt{raw/}.", r"\end{document}", ""]
    with open(os.path.join(rd, "report.tex"), "w") as f:
        f.write("\n".join(str(x) for x in L))
    return os.path.join(rd, "report.tex")


def try_report_generator(d):
    """Use the Paper 1 report generator when it can take a run folder (``--run-dir``). / 報告書生成器を使う"""
    if not os.path.exists(REPORT_GEN):
        return False
    try:
        h = subprocess.run([PY, REPORT_GEN, "--help"], capture_output=True, text=True, timeout=120).stdout
    except (OSError, subprocess.SubprocessError):
        return False
    if "--run-dir" not in h:
        return False
    rc = run_child([PY, REPORT_GEN, "--run-dir", d, "--out-dir", os.path.join(d, "report")])
    return rc == 0 and os.path.exists(os.path.join(d, "report", "report.tex"))


def export(cfg, d):
    data = R.compute(cfg, d)
    if not data["methods"]:
        raise RuntimeError("no results found in raw/ / 結果が見つからない")
    write_results(cfg, data, d)
    figs = make_figures(cfg, data, d)
    if not try_report_generator(d):
        write_report(cfg, data, d, figs)
    log("exported: %d methods, %d figures" % (len(data["methods"]), len(figs)))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("dir")
    ap.add_argument("--export-only", action="store_true", help="skip the evaluation / 評価を省く")
    a = ap.parse_args()
    d = os.path.abspath(a.dir)
    cfg = R._read_json(os.path.join(d, "config.json"))
    if not cfg:
        sys.exit("no config.json in %s" % d)
    STATE.update(dir=d, cfg=cfg)
    os.makedirs(os.path.join(d, "raw"), exist_ok=True)
    # everything (ours and the evaluators') goes into log.txt / 出力はすべて log.txt へ
    lf = open(os.path.join(d, "log.txt" if not cfg.get("imported") else "export_log.txt"), "a", buffering=1)
    os.dup2(lf.fileno(), 1)
    os.dup2(lf.fileno(), 2)
    sys.stdout = sys.stderr = lf
    signal.signal(signal.SIGTERM, _on_term)
    signal.signal(signal.SIGINT, _on_term)
    imported = bool(cfg.get("imported"))
    try:
        if not a.export_only and not imported:
            log("run %s: %s %s %s, methods %s" % (cfg["id"], cfg["study"], cfg["world"], cfg["type"],
                                                   ",".join(cfg["methods"])))
            status(status="running", started=time.time(), pid=os.getpid(), progress=0.0, message="starting")
            EVAL[(cfg["study"], cfg["world"])](cfg, d)
        if not imported:
            status(status="exporting", progress=1.0, eta_s=None, message="exporting results, figures, report")
        export(cfg, d)
        if not imported:
            status(status="done", finished=time.time(), message="done")
    except Exception as exc:               # noqa: BLE001
        import traceback
        traceback.print_exc()
        if not imported:
            status(status="failed", message=str(exc)[:300], eta_s=None)
        sys.exit(1)


if __name__ == "__main__":
    main()

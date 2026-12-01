"""Publication figures for the two studies, in English and Japanese, as PNG (300 dpi) and EPS.

  ../../carla-venv/bin/python -m rl_delivery.figures --study drone_recovery    # Paper 1
  ../../carla-venv/bin/python -m rl_delivery.figures --study minipod_routing   # Paper 2
  ../../carla-venv/bin/python -m rl_delivery.figures --study all

Studies (renamed 2026-11-30; the URLs /paper1 and /paper2 stay):
  drone_recovery   "Drone Recovery (RAM-PPO)": rollout-assisted maskable PPO for the drone's
                   recovery decision after a parcel drop (B0-B5), docs/PAPER1_BASELINES.md
  minipod_routing  "MiniPod Sidewalk Routing": pedestrian- and traffic-aware routing of the hub's
                   sidewalk robots (porter brain vs the rule baseline)

The analysis follows current practice for reporting RL results (Agarwal et al., NeurIPS 2021,
"Deep RL at the Edge of the Statistical Precipice" / rliable): per-episode scores, stratified
bootstrap 95 % confidence intervals (strata = scenarios), interquartile mean (IQM) next to the
mean, performance profiles and the probability of improvement; plus paired differences on the
same test days, method x scenario tables, training curves with seed bands, trade-off and
failure-cause plots (drone delivery), and success / safety / efficiency against difficulty
(crowd and sidewalk navigation). Colour-blind-safe palette (Okabe-Ito); no transparency
(EPS cannot hold it: bands are drawn in lightened solid colours).

Every figure is drawn twice, English and Japanese (all text in the figure: titles, axes, legends,
method and situation names), from the same numbers: the bootstrap restarts from the same seed for
each language. Latin text uses DejaVu Sans in both, Japanese falls back to Noto Sans CJK JP.

Output: rl_delivery/research/figures/<study>/<name>_<en|ja>.png and .eps, and index.json (titles,
captions and files per language, data source, time) read by the dashboard (/rl/figures/<study>).

2 つの研究の論文用の図を英語版と日本語版で作る（PNG 300 dpi・EPS、同じ数値）。層別ブートストラップ
95 % 区間、IQM、性能プロファイル、改善確率、対応のある差、手法×状況の表、学習曲線、トレードオフ、
失敗原因、難易度別の成功・安全・効率。
"""
import argparse
import csv
import json
import math
import os
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "research", "figures")
P1 = os.path.join(HERE, "research", "paper1")
LANGS = ("en", "ja")
LANG = "en"                 # the language being drawn / 描画中の言語
SEED = 20261130
B = 2000                    # bootstrap repetitions / ブートストラップ回数
RNG = np.random.default_rng(SEED)

STUDIES = {
    "drone_recovery": {"title": "Drone Recovery (RAM-PPO)", "title_ja": "ドローン回収（RAM-PPO）", "old": "Paper 1"},
    "minipod_routing": {"title": "MiniPod Sidewalk Routing", "title_ja": "ミニポッド歩道ルーティング", "old": "Paper 2"},
}


def L(en, ja):
    """The text in the language being drawn. / 描画中の言語の文字"""
    return ja if LANG == "ja" else en


# Okabe-Ito, one colour per method everywhere / 手法ごとに固定の色
OI = {"black": "#000000", "orange": "#E69F00", "sky": "#56B4E9", "green": "#009E73", "yellow": "#F0E442",
      "blue": "#0072B2", "vermillion": "#D55E00", "purple": "#CC79A7", "grey": "#7F7F7F", "lgrey": "#BBBBBB"}
MCOL = {"B0": OI["grey"], "POD": OI["lgrey"], "B1": OI["orange"], "B2": OI["sky"], "B3": OI["green"],
        "B4": OI["vermillion"], "B4conf": OI["purple"], "B5": OI["blue"]}
MNAME = {"B0": ("B0 rule", "B0 ルール"), "POD": ("Always pod", "常にポッド"), "B1": ("B1 PPO", "B1 PPO"),
         "B2": ("B2 Maskable PPO", "B2 マスク付き PPO"), "B3": ("B3 + forecast", "B3 ＋予測"),
         "B4": ("B4 RAM-PPO (proposed)", "B4 RAM-PPO（提案）"), "B4conf": ("B4conf (first B4)", "B4conf（初版 B4）"),
         "B5": ("B5 rollout only", "B5 先読みのみ")}
ORDER = ["B0", "POD", "B1", "B2", "B3", "B5", "B4conf", "B4"]
SCEN = ["S1_normal", "S2_rush_hour", "S3_pod_delay", "S4_station_outage", "S5_high_wind",
        "S6_burst_returns", "S7_unseen_customers"]
SLAB = [("Normal", "通常"), ("Rush hour", "ラッシュ"), ("Pod delays", "ポッド遅延"), ("Station outage", "充電所停止"),
        ("High wind", "強風"), ("Order bursts", "注文集中"), ("Unseen customers", "未知の顧客")]
# (field, short label en, ja, higher is better)
P1_METRICS = [("ontime30_per_h", "On-time (≤30 min) / h", "定時配達（30 分以内）/ 時", True),
              ("delivered_per_h", "Deliveries / h", "配達数 / 時", True),
              ("ready_time_mean_s", "Drone ready time (s)", "ドローン準備時間（秒）", False),
              ("recovery_failure_rate", "Recovery failure rate", "回収失敗率", False)]
RL_COL, RULE_COL = OI["vermillion"], OI["blue"]


def mname(m):
    return L(*MNAME[m])


def slab(k):
    return "S%d %s" % (k + 1, L(*SLAB[k]))


def arrow(hib):
    return " ↑" if hib else " ↓"


# ----------------------------------------------------------------------------- style / helpers
def style():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({
        # Latin in DejaVu Sans for both languages, Japanese glyphs from Noto Sans CJK JP
        # 英字は両言語とも DejaVu Sans、日本語は Noto Sans CJK JP
        "font.family": ["DejaVu Sans", "Noto Sans CJK JP"],
        "font.size": 8, "axes.titlesize": 8.5, "axes.labelsize": 8,
        "xtick.labelsize": 7, "ytick.labelsize": 7, "legend.fontsize": 7, "legend.frameon": False,
        "axes.spines.top": False, "axes.spines.right": False, "axes.linewidth": 0.6,
        "xtick.major.width": 0.6, "ytick.major.width": 0.6, "lines.linewidth": 1.4,
        "axes.grid": True, "grid.color": "#E6E6E6", "grid.linewidth": 0.5, "axes.axisbelow": True,
        "savefig.dpi": 300, "savefig.bbox": "tight", "savefig.pad_inches": 0.02,
        "ps.fonttype": 42, "pdf.fonttype": 42,          # editable text in EPS / EPS の文字を編集可能に
        "axes.unicode_minus": False, "figure.dpi": 100})
    return plt


def light(c, f=0.65):
    """``c`` mixed with white (solid: EPS has no transparency). / 白と混ぜた単色"""
    import matplotlib.colors as mc
    r, g, b = mc.to_rgb(c)
    # hex, so the same colour also works in the website's charts / Web の図でも使える 16 進表記
    return mc.to_hex((r + (1 - r) * f, g + (1 - g) * f, b + (1 - b) * f))


def iqm(x):
    """Interquartile mean: mean of the middle 50 %. / 四分位平均"""
    x = np.sort(np.asarray(x, float))
    n = len(x)
    if n == 0:
        return float("nan")
    lo, hi = int(math.floor(0.25 * n)), int(math.ceil(0.75 * n))
    return float(np.mean(x[lo:hi])) if hi > lo else float(np.mean(x))


def strat_boot(strata, stat, b=B):
    """Point value and 95 % CI of ``stat`` over the pooled strata, resampling within each
    stratum (stratified bootstrap, as rliable). / 層別ブートストラップ"""
    strata = [np.asarray(s, float) for s in strata if len(s)]
    pooled = np.concatenate(strata)
    vals = np.empty(b)
    for k in range(b):
        vals[k] = stat(np.concatenate([s[RNG.integers(0, len(s), len(s))] for s in strata]))
    return stat(pooled), float(np.percentile(vals, 2.5)), float(np.percentile(vals, 97.5))


def wilson(p, n, z=1.96):
    """Wilson 95 % interval of a success share. / 成功率の Wilson 区間"""
    if not n:
        return (float("nan"),) * 2
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)


def _r(v, d=4):
    return None if v is None or not np.isfinite(v) else round(float(v), d)


def _clean(v):
    """JSON-ready chart data: numpy -> python, NaN -> None, rounded. / JSON 用に整える"""
    if isinstance(v, dict):
        return {k: _clean(x) for k, x in v.items()}
    if isinstance(v, (list, tuple, np.ndarray)):
        return [_clean(x) for x in v]
    if isinstance(v, (float, np.floating)):
        return _r(float(v))
    if isinstance(v, (np.integer,)):
        return int(v)
    return v


class Saver(object):
    """Collects both languages of every figure into one index. / 両言語の図を 1 つの目録に"""

    def __init__(self, study):
        self.dir = os.path.join(OUT, study)
        os.makedirs(self.dir, exist_ok=True)
        self.study, self.items, self.by = study, [], {}

    def _item(self, name):
        if name not in self.by:
            self.by[name] = {"name": name, "title": {}, "caption": {}, "section": {}, "files": {}}
            self.items.append(self.by[name])
        return self.by[name]

    def save(self, fig, name, title, caption, source, section="", chart=None):
        import matplotlib.pyplot as plt
        files = {}
        for ext in ("png", "eps"):
            p = os.path.join(self.dir, "%s_%s.%s" % (name, LANG, ext))
            fig.savefig(p, format=ext)
            files[ext] = os.path.basename(p)
        plt.close(fig)
        it = self._item(name)
        it["files"][LANG], it["title"][LANG], it["caption"][LANG], it["section"][LANG] = files, title, caption, section
        it["source"] = source
        if chart is not None:
            # the plotted numbers, for the website's interactive chart (same values as the file)
            # 描いた数値（Web の対話的な図用、ファイルと同じ値）
            it.setdefault("chart", {})[LANG] = _clean(chart)
        print("  %s [%s]: %s" % (name, LANG, title), flush=True)

    def skip(self, name, title, why):
        it = self._item(name)
        it["title"][LANG], it["skipped"] = title, why
        print("  %s skipped: %s" % (name, why), flush=True)

    def write_index(self):
        # old single-language files (before 2026-11-30 evening) / 旧形式のファイルを削除
        for n in os.listdir(self.dir):
            if n.endswith((".png", ".eps")) and not n.rsplit(".", 1)[0].endswith(("_en", "_ja")):
                os.remove(os.path.join(self.dir, n))
        meta = dict(STUDIES[self.study], study=self.study, generated=time.strftime("%Y-%m-%d %H:%M"),
                    figures=self.items, formats=["png", "eps"], languages=list(LANGS), dpi=300,
                    method_note={"en": "per-episode scores; stratified bootstrap 95 % CIs (2000 reps, strata = "
                                       "scenarios); IQM = mean of the middle 50 % (Agarwal et al. 2021)",
                                 "ja": "エピソードごとの値；層別ブートストラップ 95 % 区間（2000 回、層＝状況）；"
                                       "IQM＝中央 50 % の平均（Agarwal ら 2021）"})
        with open(os.path.join(self.dir, "index.json"), "w") as f:
            json.dump(meta, f, indent=1, ensure_ascii=False)


# ----------------------------------------------------------------------------- drone recovery (Paper 1)
def p1_episodes(world="v2"):
    """{method: {scenario: [episode dicts]}} pooled over training seeds, from the per-episode files.
    / 手法 → 状況 → エピソード（学習シードはまとめる）"""
    from rl_delivery.paper1 import report
    out = {}
    for m, tags in report.WORLDS[world].items():
        for tag in tags:
            path = os.path.join(P1, "results_episodes_%s.csv" % tag)
            if not os.path.exists(path):
                continue
            with open(path) as f:
                for r in csv.DictReader(f):
                    r["_tag"] = tag
                    out.setdefault(m, {}).setdefault(r["scenario"], []).append(r)
    return out


def _vals(eps, field, scen=None):
    rows = [r for s, rs in eps.items() if scen in (None, s) for r in rs]
    v = []
    for r in rows:
        try:
            x = float(r[field])
            if math.isfinite(x):
                v.append(x)
        except (TypeError, ValueError, KeyError):
            pass
    return np.array(v)


def _strata(eps, field):
    return [_vals(eps, field, s) for s in SCEN if s in eps]


def drone_recovery(sv, E, R):
    plt = style()
    methods = [m for m in ORDER if m in E]
    if not methods:
        sv.skip("all", L("Drone recovery figures", "ドローン回収の図"), "no per-episode results in rl_delivery/research/paper1")
        return
    src = "rl_delivery/research/paper1/results_episodes_*_v2.csv (7 situations x 30 test days per seed)"
    S_ALL, S_SIT, S_BEH = L("Overall comparison", "全体の比較"), L("Situations", "状況別"), L("Behaviour", "行動")
    from matplotlib.lines import Line2D

    # F1 aggregate metrics: mean and IQM with stratified bootstrap CIs / 集計値と 95 % 区間
    fig, axs = plt.subplots(1, 4, figsize=(7.2, 2.5), sharey=True)
    ch1 = {"type": "intervals", "panels": []}
    for ax, (field, en, ja, hib) in zip(axs, P1_METRICS):
        pan = {"title": L(en, ja) + arrow(hib), "rows": []}
        ch1["panels"].append(pan)
        for i, m in enumerate(methods):
            st = _strata(E[m], field)
            if not st:
                continue
            row = {"key": m, "label": mname(m), "color": MCOL[m], "marks": []}
            pan["rows"].append(row)
            for stat, off, mk in ((np.mean, -0.17, "o"), (iqm, 0.17, "D")):
                c, lo, hi = strat_boot(st, stat)
                row["marks"].append({"name": L("Mean", "平均") if mk == "o" else "IQM", "open": mk == "D",
                                     "v": c, "lo": lo, "hi": hi})
                ax.plot([lo, hi], [i + off] * 2, color=MCOL[m], lw=1.6, solid_capstyle="butt")
                ax.plot(c, i + off, mk, color=MCOL[m], ms=3.8 if mk == "o" else 3.2,
                        mfc=MCOL[m] if mk == "o" else "white", mew=1.0)
        ax.set_title(L(en, ja) + arrow(hib), loc="left", fontsize=7.5)
        ax.grid(axis="y", visible=False)
    fig.subplots_adjust(wspace=0.18)
    axs[0].set_yticks(range(len(methods)))
    axs[0].set_yticklabels([mname(m) for m in methods])
    axs[0].invert_yaxis()
    fig.legend([Line2D([], [], marker="o", color="k", ls="", ms=4), Line2D([], [], marker="D", color="k", mfc="white", ls="", ms=3.5)],
               [L("Mean", "平均"), L("IQM (middle 50 %)", "IQM（中央 50 %）")], loc="lower center", ncol=2,
               bbox_to_anchor=(0.6, -0.06))
    sv.save(fig, "f1_aggregate", L("Aggregate performance with 95 % confidence intervals", "全体の成績と 95 % 信頼区間"),
            L("Mean (filled) and interquartile mean (open) of four outcome measures per method in world v2, over every "
              "test day (7 situations x 30 days, pooled over training seeds). Bars are 95 % stratified bootstrap "
              "confidence intervals (2000 resamples, strata = situations).",
              "世界 v2 における手法ごとの 4 つの成果指標の平均（塗り）と四分位平均（白抜き）。全試験日（7 状況×30 日、"
              "学習シードをまとめる）。線は 95 % 層別ブートストラップ信頼区間（2000 回、層＝状況）。"), src, S_ALL, chart=ch1)

    # F2 performance profile / 性能プロファイル
    field = "ontime30_per_h"
    allv = np.concatenate([_vals(E[m], field) for m in methods])
    taus = np.linspace(np.percentile(allv, 1), np.percentile(allv, 99.5), 120)
    fig, ax = plt.subplots(figsize=(3.5, 2.6))
    band = {}
    for m in methods:
        st = _strata(E[m], field)
        bs = np.empty((300, len(taus)))
        for k in range(300):
            x = np.concatenate([s[RNG.integers(0, len(s), len(s))] for s in st])
            bs[k] = [(x > t).mean() for t in taus]
        band[m] = (np.percentile(bs, 2.5, 0), np.percentile(bs, 97.5, 0))
        ax.fill_between(taus, band[m][0], band[m][1], color=light(MCOL[m], 0.75), lw=0)
    ch2 = {"type": "lines", "x_label": L("On-time deliveries per hour, τ", "時間当たりの定時配達数 τ"),
           "y_label": L("Fraction of test days with score > τ", "τ を超えた試験日の割合"), "y_min": 0, "y_max": 1, "series": []}
    for m in methods:
        pooled = np.concatenate(_strata(E[m], field))
        prof = [(pooled > t).mean() for t in taus]
        ax.plot(taus, prof, color=MCOL[m], lw=1.8 if m == "B4" else 1.1, label=mname(m))
        ch2["series"].append({"key": m, "label": mname(m), "color": MCOL[m], "bold": m == "B4",
                              "points": [[taus[k], prof[k], band[m][0][k], band[m][1][k]] for k in range(0, len(taus), 2)]})
    ax.set_xlabel(L("On-time deliveries per hour, τ", "時間当たりの定時配達数 τ"))
    ax.set_ylabel(L("Fraction of test days with score > τ", "τ を超えた試験日の割合"))
    ax.set_ylim(0, 1.02)
    ax.legend(loc="lower left", fontsize=6)
    sv.save(fig, "f2_performance_profile", L("Performance profile: on-time deliveries per hour", "性能プロファイル：時間当たりの定時配達数"),
            L("Share of test days on which each method beats a score τ (higher curve = better across the whole "
              "distribution, not only on average); bands are 95 % stratified bootstrap intervals.",
              "各手法が得点 τ を上回った試験日の割合（曲線が上ほど、平均だけでなく分布全体で優れる）。帯は 95 % 層別"
              "ブートストラップ区間。"), src, S_ALL, chart=ch2)

    # F3 probability of improvement / 改善確率
    target = "B4" if "B4" in E else methods[-1]
    others = [m for m in methods if m != target]

    def poi(xs, ys):
        p = []
        for x, y in zip(xs, ys):
            if len(x) and len(y):
                p.append(float(((x[:, None] > y[None, :]).mean() + 0.5 * (x[:, None] == y[None, :]).mean())))
        return float(np.mean(p)) if p else float("nan")
    fig, ax = plt.subplots(figsize=(3.5, 2.4))
    tx = _strata(E[target], field)
    ch3 = {"type": "intervals", "ref": 0.5, "x_min": 0, "x_max": 1, "panels": [
        {"title": L("P(%s beats the other on a test day)" % target, "%s が試験日に上回る確率" % target), "rows": []}]}
    for i, m in enumerate(others):
        oy = _strata(E[m], field)
        c = poi(tx, oy)
        bs = [poi([s[RNG.integers(0, len(s), len(s))] for s in tx], [s[RNG.integers(0, len(s), len(s))] for s in oy])
              for _ in range(400)]
        lo, hi = np.percentile(bs, [2.5, 97.5])
        ch3["panels"][0]["rows"].append({"key": m, "label": L("vs ", "対 ") + mname(m), "color": MCOL[m],
                                         "marks": [{"name": "P", "v": c, "lo": lo, "hi": hi}]})
        ax.plot([lo, hi], [i, i], color=MCOL[m], lw=2.2, solid_capstyle="butt")
        ax.plot(c, i, "o", color=MCOL[m], ms=4.5)
        ax.text(hi + 0.01, i, "%.2f" % c, va="center", fontsize=6.5)
    ax.axvline(0.5, color="k", lw=0.7, ls="--")
    ax.set_yticks(range(len(others)))
    ax.set_yticklabels([L("vs ", "対 ") + mname(m) for m in others])
    ax.invert_yaxis()
    ax.set_xlim(0.2, 0.85)
    ax.set_xlabel(L("P(%s beats the other on a test day)" % target, "%s が試験日に上回る確率" % target))
    ax.grid(axis="y", visible=False)
    sv.save(fig, "f3_probability_of_improvement",
            L("Probability of improvement of %s" % mname(target), "%s の改善確率" % mname(target)),
            L("Probability that %s achieves more on-time deliveries per hour than each method on a randomly drawn test "
              "day of the same situation (0.5 = no difference); 95 %% stratified bootstrap intervals." % mname(target),
              "同じ状況の無作為な試験日に、%s が各手法より多くの定時配達を達成する確率（0.5＝差なし）。95 %% 層別"
              "ブートストラップ区間。" % mname(target)), src, S_ALL, chart=ch3)

    # F4 paired differences on the same test days / 対応のある差
    base_m = [m for m in ["B3", "B2", "B5", "B4conf", "B0", "B1", "POD"] if m in E and m != target]

    def day_means(m, fld):
        d = {}
        for s, rs in E[m].items():
            for r in rs:
                try:
                    d.setdefault((s, r["seed"]), []).append(float(r[fld]))
                except (TypeError, ValueError):
                    pass
        return {k: float(np.mean(v)) for k, v in d.items()}
    fig, axs = plt.subplots(1, 4, figsize=(7.2, 2.3), sharey=True)
    ch4 = {"type": "intervals", "ref": 0, "signed": True, "panels": []}
    for ax, (fld, en, ja, hib) in zip(axs, P1_METRICS):
        pan = {"title": L(en, ja) + arrow(hib), "rows": []}
        ch4["panels"].append(pan)
        tm = day_means(target, fld)
        for i, m in enumerate(base_m):
            om = day_means(m, fld)
            keys = sorted(set(tm) & set(om))
            if not keys:
                continue
            strata = [np.array([tm[k] - om[k] for k in keys if k[0] == s]) for s in SCEN]
            c, lo, hi = strat_boot([s for s in strata if len(s)], np.mean)
            good = (lo > 0) if hib else (hi < 0)
            bad = (hi < 0) if hib else (lo > 0)
            col = OI["green"] if good else (OI["vermillion"] if bad else OI["grey"])
            pan["rows"].append({"key": m, "label": "%s − %s" % (target, m), "color": col, "n": len(keys),
                                "verdict": L("better, not luck", "有意に良い") if good else (L("worse, not luck", "有意に悪い") if bad
                                                                                 else L("could be luck", "差は偶然の範囲")),
                                "marks": [{"name": "Δ", "v": c, "lo": lo, "hi": hi}]})
            ax.plot([lo, hi], [i, i], color=col, lw=2.0, solid_capstyle="butt")
            ax.plot(c, i, "o", color=col, ms=4)
        ax.axvline(0, color="k", lw=0.7)
        ax.set_title(L(en, ja) + arrow(hib), loc="left", fontsize=7.5)
        ax.grid(axis="y", visible=False)
    fig.subplots_adjust(wspace=0.18)
    axs[0].set_yticks(range(len(base_m)))
    axs[0].set_yticklabels(["%s − %s" % (target, m) for m in base_m])
    axs[0].invert_yaxis()
    sv.save(fig, "f4_paired_differences",
            L("Paired differences of %s against each baseline" % target, "%s と各基準手法の対応のある差" % target),
            L("Difference %s minus baseline on the same test days (day = situation x seed, averaged over training seeds), "
              "with 95 %% stratified bootstrap intervals. Green: %s significantly better; red: significantly worse; grey: "
              "interval includes zero." % (target, target),
              "同じ試験日での %s − 基準手法の差（日＝状況×シード、学習シードで平均）と 95 %% 層別ブートストラップ区間。"
              "緑：%s が有意に優れる、赤：有意に劣る、灰：区間が 0 を含む。" % (target, target)), src, S_ALL, chart=ch4)

    # F5 method x situation table / 手法×状況
    fld = "ontime30_per_h"
    M = np.full((len(methods), len(SCEN)), np.nan)
    for i, m in enumerate(methods):
        for j, s in enumerate(SCEN):
            v = _vals(E[m], fld, s)
            if len(v):
                M[i, j] = v.mean()
    base = M[methods.index("B0")] if "B0" in methods else np.nanmean(M, 0)
    D = M - base[None, :]
    lim = np.nanmax(np.abs(D)) or 1.0
    fig, ax = plt.subplots(figsize=(7.2, 2.6))
    im = ax.imshow(D, cmap="RdBu", vmin=-lim, vmax=lim, aspect="auto")
    for i in range(len(methods)):
        for j in range(len(SCEN)):
            if np.isfinite(M[i, j]):
                ax.text(j, i, "%.1f\n%+.1f" % (M[i, j], D[i, j]), ha="center", va="center", fontsize=6,
                        color="white" if abs(D[i, j]) > 0.6 * lim else "black")
    ax.set_xticks(range(len(SCEN)))
    ax.set_xticklabels([slab(k) for k in range(len(SCEN))], rotation=20, ha="right")
    ax.set_yticks(range(len(methods)))
    ax.set_yticklabels([mname(m) for m in methods])
    ax.grid(False)
    cb = fig.colorbar(im, ax=ax, fraction=0.03, pad=0.01)
    cb.set_label(L("Δ vs B0 rule", "B0 ルールとの差"), fontsize=7)
    ch5 = {"type": "heatmap", "rows": [mname(m) for m in methods], "row_colors": [MCOL[m] for m in methods],
           "cols": [slab(k) for k in range(len(SCEN))], "values": M, "deltas": D, "lim": lim,
           "value_label": L("On-time deliveries per hour", "時間当たりの定時配達数"), "delta_label": L("Δ vs B0 rule", "B0 ルールとの差")}
    sv.save(fig, "f5_situation_table", L("On-time deliveries per hour by method and situation", "手法・状況別の時間当たり定時配達数"),
            L("Mean on-time deliveries (≤30 min) per hour for each method and situation (top number) and the difference "
              "to the B0 rule (bottom; colour: blue better, red worse).",
              "手法・状況ごとの時間当たり定時配達数（30 分以内）の平均（上）と B0 ルールとの差（下。色：青＝良い、赤＝悪い）。"),
            src, S_SIT, chart=ch5)

    # F6 per situation with CIs for the key methods / 状況別（主な手法）
    key = [m for m in ["B0", "B2", "B3", "B5", "B4"] if m in E]
    fig, ax = plt.subplots(figsize=(7.2, 2.5))
    w = 0.8 / len(key)
    ch6 = {"type": "groupbars", "groups": [slab(k) for k in range(len(SCEN))],
           "y_label": L("On-time deliveries per hour", "時間当たりの定時配達数"), "series": []}
    for k, m in enumerate(key):
        ser = {"key": m, "label": mname(m), "color": MCOL[m], "values": []}
        ch6["series"].append(ser)
        for j, s in enumerate(SCEN):
            v = _vals(E[m], fld, s)
            if not len(v):
                ser["values"].append(None)
                continue
            c, lo, hi = strat_boot([v], np.mean, b=1000)
            ser["values"].append([c, lo, hi])
            x = j - 0.4 + w * (k + 0.5)
            ax.bar(x, c, width=w * 0.9, color=light(MCOL[m], 0.25) if m != "B4" else MCOL[m], edgecolor=MCOL[m], lw=0.5,
                   label=mname(m) if j == 0 else None)
            ax.plot([x, x], [lo, hi], color="k", lw=0.7)
    ax.set_xticks(range(len(SCEN)))
    ax.set_xticklabels([slab(k) for k in range(len(SCEN))], rotation=15, ha="right")
    ax.set_ylabel(L("On-time deliveries per hour", "時間当たりの定時配達数"))
    ax.legend(ncol=len(key), loc="upper center", bbox_to_anchor=(0.5, 1.13))
    ax.grid(axis="x", visible=False)
    sv.save(fig, "f6_situations_bars", L("On-time deliveries per situation (key methods)", "状況別の定時配達数（主な手法）"),
            L("Mean on-time deliveries per hour in each situation with 95 % bootstrap intervals over test days.",
              "各状況の時間当たり定時配達数の平均と、試験日に対する 95 % ブートストラップ区間。"), src, S_SIT, chart=ch6)

    # F7 training curves with seed bands / 学習曲線
    tr = R.get("training", {})
    fig, ax = plt.subplots(figsize=(3.5, 2.5))
    drew = False
    ch7 = {"type": "lines", "x_label": L("Training steps (millions)", "学習ステップ（百万）"),
           "y_label": L("Validation on-time deliveries per hour", "検証日の時間当たり定時配達数"), "series": []}
    for m in ["B1", "B2", "B3"]:
        runs = [v for k, v in tr.items() if k.startswith("v2|%s|" % m) and v]
        if not runs:
            continue
        grid = np.linspace(0, min(max(r[-1]["steps"] for r in runs), 3e6), 60)
        Y = []
        for r in runs:
            xs = np.array([p["steps"] for p in r])
            ys = np.array([p.get("val_ontime30_per_h", np.nan) for p in r], float)
            ok = np.isfinite(ys)
            if ok.sum() > 1:
                Y.append(np.interp(grid, xs[ok], ys[ok], left=np.nan, right=np.nan))
        if not Y:
            continue
        Y = np.array(Y)
        ok = np.isfinite(Y).any(0)
        with np.errstate(all="ignore"):
            ax.fill_between(grid[ok] / 1e6, np.nanmin(Y[:, ok], 0), np.nanmax(Y[:, ok], 0), color=light(MCOL[m], 0.75), lw=0)
            ax.plot(grid[ok] / 1e6, np.nanmean(Y[:, ok], 0), color=MCOL[m],
                    label=L("%s (%d seeds)", "%s（%d シード）") % (mname(m), len(Y)))
            mu, mn, mx = np.nanmean(Y[:, ok], 0), np.nanmin(Y[:, ok], 0), np.nanmax(Y[:, ok], 0)
        g = grid[ok] / 1e6
        ch7["series"].append({"key": m, "label": L("%s (%d seeds)", "%s（%d シード）") % (mname(m), len(Y)), "color": MCOL[m],
                              "points": [[g[k], mu[k], mn[k], mx[k]] for k in range(len(g))]})
        drew = True
    if drew:
        ax.set_xlabel(L("Training steps (millions)", "学習ステップ（百万）"))
        ax.set_ylabel(L("Validation on-time deliveries per hour", "検証日の時間当たり定時配達数"))
        ax.legend(loc="lower right")
        sv.save(fig, "f7_training_curves", L("Learning curves (validation days)", "学習曲線（検証日）"),
                L("Validation on-time deliveries per hour during training, mean over training seeds (line) and the range "
                  "across seeds (band), world v2.",
                  "学習中の検証日の時間当たり定時配達数。学習シードの平均（線）とシード間の範囲（帯）、世界 v2。"),
                "rl_delivery/research/paper1/train_B*_s*_v2.csv", L("Training", "学習"), chart=ch7)
    else:
        plt.close(fig)
        sv.skip("f7_training_curves", L("Learning curves", "学習曲線"), "no training curves")

    # F8 trade-off / トレードオフ
    fig, ax = plt.subplots(figsize=(3.5, 2.8))
    ch8 = {"type": "scatter", "x_label": L("Drone ready time after a drop (s)  ← better", "投下後のドローン準備時間（秒）  ← 良い"),
           "y_label": L("On-time deliveries per hour  ↑ better", "時間当たりの定時配達数  ↑ 良い"), "points": []}
    for m in methods:
        pts = {}
        for s, rs in E[m].items():
            for r in rs:
                pts.setdefault(r["_tag"], []).append((float(r["ontime30_per_h"]), float(r["ready_time_mean_s"])))
        for tag, v in pts.items():
            a = np.array(v)
            ax.plot(a[:, 1].mean(), a[:, 0].mean(), "o", color=light(MCOL[m], 0.35), ms=3)
            ch8["points"].append({"key": m, "label": "%s · %s" % (mname(m), tag), "color": MCOL[m], "big": False,
                                  "x": a[:, 1].mean(), "y": a[:, 0].mean()})
        a = np.array([p for v in pts.values() for p in v])
        ch8["points"].append({"key": m, "label": mname(m), "color": MCOL[m], "big": True, "star": m == "B4",
                              "x": a[:, 1].mean(), "y": a[:, 0].mean()})
        ax.plot(a[:, 1].mean(), a[:, 0].mean(), "o" if m != "B4" else "*", color=MCOL[m],
                ms=7 if m != "B4" else 11, mec="k", mew=0.4, label=mname(m))
    ax.set_xlabel(L("Drone ready time after a drop (s)  ← better", "投下後のドローン準備時間（秒）  ← 良い"))
    ax.set_ylabel(L("On-time deliveries per hour  ↑ better", "時間当たりの定時配達数  ↑ 良い"))
    ax.legend(fontsize=5.8, loc="upper left", bbox_to_anchor=(1.01, 1.0))
    sv.save(fig, "f8_tradeoff", L("Throughput against drone readiness", "配達量とドローン準備時間の関係"),
            L("Each method's mean on-time deliveries per hour against the mean time until the drone is ready again after a "
              "drop (large marker: all seeds; small: per training seed). Up and left is better.",
              "各手法の時間当たり定時配達数の平均と、投下後にドローンが再び使えるまでの平均時間（大：全シード、小：学習シード"
              "ごと）。左上ほど良い。"), src, S_BEH, chart=ch8)

    # F9 recovery choices / 回収先の選択
    fig, ax = plt.subplots(figsize=(3.5, 2.5))
    shares = []
    for m in methods:
        tot = {k: _vals(E[m], k).sum() for k in ("to_pod", "to_next", "to_station")}
        n = sum(tot.values()) or 1.0
        shares.append([tot["to_pod"] / n, tot["to_next"] / n, tot["to_station"] / n])
    shares = np.array(shares)
    left = np.zeros(len(methods))
    for k, (lab_, col) in enumerate(((L("Back to the same pod", "同じポッドへ戻る"), OI["sky"]),
                                     (L("Next pod stop", "ポッドの次の停車地"), OI["vermillion"]),
                                     (L("Charging station", "充電所"), OI["yellow"]))):
        ax.barh(range(len(methods)), shares[:, k], left=left, color=col, edgecolor="white", lw=0.4, label=lab_)
        left += shares[:, k]
    ax.set_yticks(range(len(methods)))
    ax.set_yticklabels([mname(m) for m in methods])
    ax.invert_yaxis()
    ax.set_xlim(0, 1)
    ax.set_xlabel(L("Share of recovery decisions", "回収判断の割合"))
    labs9 = [(L("Back to the same pod", "同じポッドへ戻る"), OI["sky"]), (L("Next pod stop", "ポッドの次の停車地"), OI["vermillion"]),
             (L("Charging station", "充電所"), OI["yellow"])]
    ch9 = {"type": "stacked", "unit": "%", "digits": 1, "rows": [
        {"key": m, "label": mname(m), "segs": [{"key": str(k), "label": labs9[k][0], "color": labs9[k][1],
                                                "value": 100 * shares[i, k]} for k in range(3)]} for i, m in enumerate(methods)]}
    ax.legend(ncol=3, loc="upper center", bbox_to_anchor=(0.4, 1.16), fontsize=6)
    ax.grid(axis="y", visible=False)
    sv.save(fig, "f9_recovery_choices", L("Where each method sends the drone after a drop", "投下後にドローンを送る先"),
            L("Share of recovery decisions going back to the same pod, to the pod's next stop or to a charging station, "
              "over all test days.", "全試験日での回収判断のうち、同じポッド・ポッドの次の停車地・充電所へ向かった割合。"),
            src, S_BEH, chart=ch9)

    # F10 crash and failure causes / 墜落・回収失敗の原因
    cz = R.get("causes") or {}
    if cz.get("crashes"):
        fig, ax = plt.subplots(figsize=(3.5, 2.2))
        groups = [(L("Crashes, all situations", "墜落（全状況）"), cz.get("crashes", {})),
                  (L("Recovery failures", "回収失敗"), cz.get("recovery_failures", {})),
                  (L("Crashes, high wind (S5)", "墜落（強風 S5）"), cz.get("S5_crashes", {}))]
        cname = {"wind": L("Wind", "風"), "battery": L("Battery", "電池"), "collision": L("Collision", "衝突")}
        ccol = {"wind": OI["sky"], "battery": OI["orange"], "collision": OI["purple"]}
        for i, (g, d) in enumerate(groups):
            left = 0
            for c in ("wind", "battery", "collision"):
                v = float(d.get(c, 0))
                ax.barh(i, v, left=left, color=ccol[c], edgecolor="white", lw=0.4, label=cname[c] if i == 0 else None)
                if v > 8:
                    ax.text(left + v / 2, i, "%d" % v, ha="center", va="center", fontsize=6, color="black")
                left += v
        ax.set_yticks(range(len(groups)))
        ax.set_yticklabels([g for g, _ in groups])
        ax.invert_yaxis()
        ax.set_xlabel(L("Count (%s, world %s, all test days)", "件数（%s、世界 %s、全試験日）")
                      % (cz.get("method", "B0"), cz.get("world", "v2")))
        ax.legend(ncol=3, loc="lower right", fontsize=6)
        ax.grid(axis="y", visible=False)
        ch10 = {"type": "stacked", "unit": "", "digits": 0, "rows": [
            {"key": str(i), "label": g, "segs": [{"key": c, "label": cname[c], "color": ccol[c], "value": float(d.get(c, 0))}
                                                for c in ("wind", "battery", "collision")]} for i, (g, d) in enumerate(groups)]}
        sv.save(fig, "f10_failure_causes", L("Causes of crashes and recovery failures", "墜落と回収失敗の原因"),
                L(cz.get("note", "Crash and recovery-failure causes."),
                  "墜落と回収失敗の原因（%s、世界 %s、7 状況×30 試験日）。" % (cz.get("method", "B0"), cz.get("world", "v2"))),
                "rl_delivery/research/paper1 (causes)", S_BEH, chart=ch10)

    # F11 CARLA A/B test / CARLA での検証
    cc = R.get("carla_combined") or {}
    rows = cc.get("rows") or []
    if rows:
        names = {"delivered_per_h": L("Deliveries / h", "配達数 / 時"), "ontime30_per_h": L("On-time / h", "定時配達 / 時"),
                 "ready_time_mean_s": L("Ready time (s)", "準備時間（秒）"),
                 "recovery_failure_rate": L("Recovery failure rate", "回収失敗率"), "crashes": L("Crashes", "墜落"),
                 "mean_wait_s": L("Wait (s)", "待ち時間（秒）")}
        rj = np.random.default_rng(SEED + 11)      # the same jitter in both languages / 両言語で同じ揺らぎ
        fig, axs = plt.subplots(1, len(rows), figsize=(7.2, 2.0))
        for ax, r in zip(np.atleast_1d(axs), rows):
            ps = r.get("per_seed") or []
            ax.axhline(0, color="k", lw=0.6)
            ax.plot(np.zeros(len(ps)) + rj.uniform(-0.08, 0.08, len(ps)), ps, "o", color=OI["grey"], ms=3.5)
            if r.get("lo") is not None:
                ax.plot([0.3, 0.3], [r["lo"], r["hi"]], color=MCOL["B4"], lw=2)
            ax.plot(0.3, r.get("mean", np.nan), "D", color=MCOL["B4"], ms=4)
            ax.set_xlim(-0.4, 0.7)
            ax.set_xticks([])
            ax.set_title("%s\np = %.2f" % (names.get(r["metric"], r["metric"]), r.get("p", float("nan"))), fontsize=6.5)
        np.atleast_1d(axs)[0].set_ylabel(L("B4 − rule (per seed)", "B4 − ルール（シードごと）"))
        ch11 = {"type": "intervals", "ref": 0, "signed": True, "panels": [
            {"title": names.get(r["metric"], r["metric"]), "rows": [{"key": r["metric"], "label": L("B4 − rule", "B4 − ルール"),
             "color": MCOL["B4"], "seeds": r.get("per_seed") or [], "p": r.get("p"),
             "marks": [{"name": L("mean", "平均"), "v": r.get("mean"), "lo": r.get("lo"), "hi": r.get("hi")}]}]} for r in rows]}
        n_ab = cc.get("n", len(rows[0].get("per_seed") or []))
        seeds = ", ".join(str(s) for s in cc.get("seeds", []))
        sv.save(fig, "f11_carla_ab", L("CARLA A/B test: proposed method against the rule", "CARLA での A/B 試験：提案手法とルール"),
                L("Differences between the proposed method and the rule in %s paired CARLA runs (grey: one per seed; diamond "
                  "and bar: mean and 95 %% interval; p from a paired t-test). Seeds: %s." % (n_ab, seeds),
                  "CARLA の対応のある %s 回の走行での提案手法とルールの差（灰：シードごと、菱形と線：平均と 95 %% 区間、p は"
                  "対応のある t 検定）。シード：%s。" % (n_ab, seeds)),
                "rl_delivery/research/paper1/carla_ab_*.json", L("CARLA validation", "CARLA での検証"), chart=ch11)

    # F12 distribution of drone ready time / 準備時間の分布
    fig, ax = plt.subplots(figsize=(3.5, 2.5))
    ch12 = {"type": "lines", "x_label": L("Mean drone ready time on a test day (s)", "試験日の平均ドローン準備時間（秒）"),
            "y_label": L("Cumulative share of test days", "試験日の累積割合"), "y_min": 0, "y_max": 1, "series": []}
    for m in methods:
        v = np.sort(_vals(E[m], "ready_time_mean_s"))
        if len(v):
            q = np.linspace(0, 1, 101)
            ch12["series"].append({"key": m, "label": mname(m), "color": MCOL[m], "bold": m == "B4",
                                   "points": [[float(np.quantile(v, x)), x] for x in q]})
            ax.step(v, np.arange(1, len(v) + 1) / len(v), where="post", color=MCOL[m], lw=1.6 if m == "B4" else 1.0,
                    label=mname(m))
    ax.set_xlabel(L("Mean drone ready time on a test day (s)", "試験日の平均ドローン準備時間（秒）"))
    ax.set_ylabel(L("Cumulative share of test days", "試験日の累積割合"))
    ax.legend(fontsize=5.8, loc="lower right")
    sv.save(fig, "f12_ready_time_ecdf", L("Distribution of drone ready time", "ドローン準備時間の分布"),
            L("Empirical cumulative distribution of each test day's mean drone ready time after a drop (left = faster).",
              "各試験日の投下後の平均ドローン準備時間の経験累積分布（左ほど速い）。"), src, S_BEH, chart=ch12)


# ----------------------------------------------------------------------------- MiniPod routing (Paper 2)
def minipod_routing(sv, R):
    plt = style()
    prog = R.get("progress") or []
    sheet = R.get("sheet") or []
    src_sheet = R.get("sheet_file", "rl_delivery/research/paper2/paper2_results.csv")
    S_TR, S_EV = L("Training", "学習"), L("Evaluation", "評価")
    mlab = {"porter_rl": L("Porter RL", "ポーター RL"), "rule": L("Rule baseline", "ルール基準")}
    mcol = {"porter_rl": RL_COL, "rule": RULE_COL}
    xlen = L("Trip length (m)", "移動距離（m）")

    # G1 training curve with the curriculum / 学習曲線とカリキュラム
    if prog:
        st = np.array([float(p["steps"]) for p in prog]) / 1e6
        su = np.array([float(p.get("success") or 0) for p in prog])
        ru = np.array([float(p["rule_success"]) if p.get("rule_success") not in (None, "") else np.nan for p in prog])
        di = np.array([float(p.get("dist") or 0) for p in prog])
        k = 7
        # a rolled-back restart makes the steps go back: each run is its own segment
        # 巻き戻した再開は別の線分にする
        cuts = [0] + [i for i in range(1, len(st)) if st[i] < st[i - 1]] + [len(st)]
        fig, ax = plt.subplots(figsize=(7.2, 2.5))
        ax2 = ax.twinx()
        ch1 = {"type": "lines", "x_label": L("Training steps (millions)", "学習ステップ（百万）"), "y_label": L("Success rate", "成功率"),
               "y_min": 0, "y_max": 1, "y2_label": L("Curriculum trip length (m)", "カリキュラムの距離（m）"), "series": []}
        for n_, (i0, i1) in enumerate(zip(cuts, cuts[1:])):
            seg = slice(i0, i1)
            kk = min(k, max(1, i1 - i0))
            # rolling mean that averages only the points that exist at the ends (no zero padding)
            # 端では存在する点だけで平均（0 で埋めない）
            sm = np.convolve(su[seg], np.ones(kk), mode="same") / np.convolve(np.ones(i1 - i0), np.ones(kk), mode="same")
            last = i1 == len(st)
            stp = max(1, (i1 - i0) // 150)
            ch1["series"].append({"key": "rl%d" % n_, "label": (L("Porter RL (rolling mean)", "ポーター RL（移動平均）") if last
                                                               else L("abandoned run %d" % (n_ + 1), "破棄した学習 %d" % (n_ + 1))),
                                  "color": RL_COL if last else light(RL_COL, 0.45), "bold": last,
                                  "points": [[st[q], sm[q - i0]] for q in range(i0, i1, stp)]})
            if np.isfinite(ru[seg]).any():
                ch1["series"].append({"key": "rule%d" % n_, "label": L("Rule baseline", "ルール基準") + ("" if last else " (%d)" % (n_ + 1)),
                                      "color": RULE_COL if last else light(RULE_COL, 0.45), "dash": True,
                                      "points": [[st[q], ru[q]] for q in range(i0, i1, stp) if np.isfinite(ru[q])]})
            ch1["series"].append({"key": "dist%d" % n_, "label": L("Curriculum length", "カリキュラム距離") + ("" if last else " (%d)" % (n_ + 1)),
                                  "color": OI["grey"], "axis": "right", "step": True,
                                  "points": [[st[q], di[q]] for q in range(i0, i1, stp)]})
            ax.plot(st[seg], su[seg], color=light(RL_COL, 0.6), lw=0.7)
            ax.plot(st[seg], sm, color=RL_COL if last else light(RL_COL, 0.3), lw=1.4 if last else 1.0,
                    label=(L("Porter RL (rolling mean of %d evaluations)", "ポーター RL（%d 回の評価の移動平均）") % k) if last else
                    (L("abandoned run (rolled back)", "破棄した学習（巻き戻し）") if n_ == 0 else None))
            if np.isfinite(ru[seg]).any():
                ax.plot(st[seg], ru[seg], color=RULE_COL, lw=1.0, ls="--",
                        label=L("Rule baseline (same trips)", "ルール基準（同じ試行）") if last else None)
            ax2.step(st[seg], di[seg], where="post", color=OI["grey"], lw=0.8)
        ax.set_xlabel(L("Training steps (millions)", "学習ステップ（百万）"))
        ax.set_ylabel(L("Success rate", "成功率"))
        ax.set_ylim(0, 1.02)
        ax2.set_ylabel(L("Curriculum trip length (m)", "カリキュラムの距離（m）"), color=OI["grey"])
        ax2.grid(False)
        ax2.spines["right"].set_visible(True)
        ax.legend(loc="upper left")
        sv.save(fig, "g1_training_curve", L("Learning curve with the distance curriculum", "学習曲線と距離カリキュラム"),
                L("Success rate of the porter brain on the fixed evaluation trips during training (light: each evaluation; "
                  "dark: rolling mean), the rule baseline on the same trips (dashed) and the curriculum's trip length (grey "
                  "steps, right axis).",
                  "学習中の固定評価試行でのポーター脳の成功率（薄：各評価、濃：移動平均）、同じ試行でのルール基準（破線）、"
                  "カリキュラムの距離（灰の階段、右軸）。"), "rl_delivery/results/porter_progress.csv", S_TR, chart=ch1)
    else:
        sv.skip("g1_training_curve", L("Learning curve", "学習曲線"), "no porter progress file")

    if not sheet:
        sv.skip("g2-g6", L("Evaluation figures", "評価の図"), "no evaluations in %s" % src_sheet)
        return
    latest = R.get("latest_eval") or sorted({r["eval"] for r in sheet})[-1]
    LT = [r for r in sheet if r["eval"] == latest]
    jobs = [j for j in ("door", "lobby", "return") if any(r["job"] == j for r in LT)]
    dists = sorted({int(r["dist_m"]) for r in LT})
    ck = next((r.get("checkpoint") for r in LT if r["method"] == "porter_rl"), "")
    jname = {"door": L("Door delivery", "玄関への配達"), "lobby": L("Lobby delivery", "ロビーへの配達"),
             "return": L("Return to hub", "ハブへの帰還")}

    def get(method, job, d, f):
        for r in LT:
            if r["method"] == method and r["job"] == job and int(r["dist_m"]) == d:
                return r.get(f), int(r.get("trips") or 0)
        return None, 0

    def pooled(method, d, f):
        vals, ns = [], []
        for job in jobs:
            v, n = get(method, job, d, f)
            if v is not None:
                vals.append(float(v) * n)
                ns.append(n)
        return sum(vals) / sum(ns) if ns and sum(ns) else np.nan

    def logx(ax, small=False):
        ax.set_xscale("log")
        ax.set_xticks(dists)
        ax.set_xticklabels([str(d) for d in dists], fontsize=6 if small else 7)
        ax.minorticks_off()

    # G2 success vs trip length per job, Wilson CIs / 距離別の成功率
    fig, axs = plt.subplots(1, len(jobs), figsize=(7.2, 2.3), sharey=True)
    ch2 = {"type": "lines", "x_label": xlen, "y_label": L("Success rate", "成功率"), "y_min": 0, "y_max": 1, "x_log": True,
           "x_ticks": dists, "markers": True, "panels": []}
    for ax, job in zip(np.atleast_1d(axs), jobs):
        pan = {"title": jname[job], "series": []}
        ch2["panels"].append(pan)
        for k, m in enumerate(("porter_rl", "rule")):
            xs, ys, lo, hi = [], [], [], []
            pts = []
            for d in dists:
                p, n = get(m, job, d, "success")
                if p is None:
                    continue
                a, b = wilson(float(p), n)
                pts.append([d, float(p), a, b, n])
                xs.append(d * (1.03 if k else 0.97))
                ys.append(float(p))
                lo.append(float(p) - a)
                hi.append(b - float(p))
            ax.errorbar(xs, ys, yerr=[lo, hi], color=mcol[m], marker="o" if k == 0 else "s", ms=3.5, lw=1.2,
                        capsize=2, label=mlab[m])
            pan["series"].append({"key": m, "label": mlab[m], "color": mcol[m], "points": pts})
        logx(ax)
        ax.set_title(jname[job], loc="left")
        ax.set_xlabel(xlen)
        ax.set_ylim(-0.02, 1.05)
    np.atleast_1d(axs)[0].set_ylabel(L("Success rate", "成功率"))
    np.atleast_1d(axs)[0].legend(loc="lower left")
    sv.save(fig, "g2_success_vs_length", L("Success rate against trip length", "移動距離と成功率"),
            L("Share of successful trips for the porter brain (%s) and the rule baseline on the same fixed trips, by job and "
              "trip length; bars are Wilson 95 %% intervals (n trips per point, evaluation %s)." % (ck, latest),
              "同じ固定試行でのポーター脳（%s）とルール基準の成功率（業務・距離別）。線は Wilson 95 %% 区間（評価 %s）。"
              % (ck, latest)), src_sheet, S_EV, chart=ch2)

    # G3 safety and rules vs length / 安全・規則
    mets = [("hit_pedestrian", L("Pedestrian contacts\n(share of trips)", "歩行者との接触\n（試行の割合）")),
            ("near_s", L("Close passes to\npedestrians (s / trip)", "歩行者への接近\n（秒 / 試行）")),
            ("road_s", L("On the carriageway\n(s / trip)", "車道上の時間\n（秒 / 試行）")),
            ("red_s", L("Crossing on red\n(s / trip)", "赤信号の横断\n（秒 / 試行）"))]
    fig, axs = plt.subplots(1, 4, figsize=(7.2, 2.4))
    ch3 = {"type": "lines", "x_label": xlen, "x_log": True, "y_min": 0, "x_ticks": dists, "markers": True, "panels": []}
    for ax, (f, lab) in zip(axs, mets):
        pan = {"title": lab.replace("\n", " "), "series": []}
        ch3["panels"].append(pan)
        for k, m in enumerate(("porter_rl", "rule")):
            ys_ = [pooled(m, d, f) for d in dists]
            ax.plot(dists, ys_, color=mcol[m], marker="o" if k == 0 else "s", ms=3, label=mlab[m])
            pan["series"].append({"key": m, "label": mlab[m], "color": mcol[m], "points": [[d, y] for d, y in zip(dists, ys_)]})
        logx(ax, True)
        ax.set_title(lab, fontsize=6.8, loc="left")
        ax.set_xlabel(xlen, fontsize=7)
    axs[0].legend(loc="upper left", fontsize=6)
    sv.save(fig, "g3_safety_vs_length", L("Safety and traffic-rule measures against trip length", "移動距離と安全・交通規則の指標"),
            L("Pedestrian contacts, close passes, time on the carriageway and red-light crossing per trip (lower is better), "
              "all jobs pooled, evaluation %s." % latest,
              "試行当たりの歩行者との接触・接近・車道上の時間・赤信号の横断（低いほど良い）。全業務をまとめる、評価 %s。" % latest),
            src_sheet, S_EV, chart=ch3)

    # G4 outcome breakdown / 結果の内訳
    fig, axs = plt.subplots(1, 2, figsize=(7.2, 2.3), sharey=True)
    ch4 = {"type": "stacked", "unit": "%", "digits": 0, "rows": []}
    oc = [("success", L("Success", "成功"), OI["green"]), ("hit_pedestrian", L("Pedestrian contact", "歩行者と接触"), OI["vermillion"]),
          ("stuck", L("Stuck", "立ち往生"), OI["orange"]), ("timeout", L("Time-out", "時間切れ"), OI["grey"])]
    for ax, m in zip(axs, ("porter_rl", "rule")):
        bottom = np.zeros(len(dists))
        for d in dists:
            ch4["rows"].append({"key": "%s%d" % (m, d), "label": "%s · %d m" % (mlab[m], d),
                                "segs": [{"key": f, "label": lab, "color": col, "value": 100 * np.nan_to_num(pooled(m, d, f))}
                                         for f, lab, col in oc]})
        for f, lab, col in oc:
            ys = np.nan_to_num(np.array([pooled(m, d, f) for d in dists]))
            ax.bar(range(len(dists)), ys, bottom=bottom, color=col, edgecolor="white", lw=0.4, label=lab)
            bottom += ys
        ax.set_xticks(range(len(dists)))
        ax.set_xticklabels([str(d) for d in dists])
        ax.set_xlabel(xlen)
        ax.set_title(mlab[m], loc="left")
        ax.grid(axis="x", visible=False)
    axs[0].set_ylabel(L("Share of trips", "試行の割合"))
    axs[1].legend(loc="upper right", fontsize=6)
    sv.save(fig, "g4_outcomes", L("How trips end, by method and trip length", "試行の結果（手法・距離別）"),
            L("Outcome of every evaluation trip (all jobs pooled), evaluation %s." % latest,
              "全評価試行の結果（全業務をまとめる）、評価 %s。" % latest), src_sheet, S_EV, chart=ch4)

    # G5 progress across evaluations / 評価ごとの推移
    evs = sorted({r["eval"] for r in sheet})
    if len(evs) > 1:
        fig, ax = plt.subplots(figsize=(3.5, 2.4))
        xl = [e[4:6] + "/" + e[6:8] + " " + e[9:11] + ":" + e[11:13] for e in evs]
        ch5 = {"type": "lines", "x_label": L("Evaluation", "評価"), "y_label": L("Success rate, all trips", "成功率（全試行）"),
               "y_min": 0, "y_max": 1, "x_tick_labels": xl, "markers": True, "series": []}
        for k, m in enumerate(("porter_rl", "rule")):
            ys, lo, hi = [], [], []
            pts = []
            for e in evs:
                rs = [r for r in sheet if r["eval"] == e and r["method"] == m]
                n = sum(int(r["trips"] or 0) for r in rs)
                s = sum(float(r["success"]) * int(r["trips"] or 0) for r in rs)
                p = s / n if n else np.nan
                a, b = wilson(p, n) if n else (np.nan, np.nan)
                pts.append([len(pts), p, a, b, n])
                ys.append(p)
                lo.append(p - a)
                hi.append(b - p)
            ax.errorbar(range(len(evs)), ys, yerr=[lo, hi], color=mcol[m], marker="o" if k == 0 else "s", ms=3.5,
                        capsize=2, label=mlab[m])
            ch5["series"].append({"key": m, "label": mlab[m], "color": mcol[m], "points": pts})
        ax.set_xticks(range(len(evs)))
        ax.set_xticklabels([e[4:6] + "/" + e[6:8] + "\n" + e[9:11] + ":" + e[11:13] for e in evs], fontsize=6)
        ax.set_ylabel(L("Success rate, all trips", "成功率（全試行）"))
        ax.set_ylim(-0.02, 1.05)
        ax.legend(loc="upper left")
        sv.save(fig, "g5_evaluations", L("Success across full evaluations", "全体評価ごとの成功率"),
                L("Success rate over all evaluation trips (every job and length) at each full evaluation, with Wilson 95 % "
                  "intervals.", "各全体評価での全試行（全業務・全距離）の成功率と Wilson 95 % 区間。"), src_sheet, S_EV, chart=ch5)

    # G6 efficiency / 効率
    fig, ax = plt.subplots(figsize=(3.5, 2.4))
    ch6 = {"type": "lines", "x_label": xlen, "y_label": L("Mean trip time (s)", "平均所要時間（秒）"), "markers": True, "series": []}
    for k, m in enumerate(("porter_rl", "rule")):
        ys_ = [pooled(m, d, "time_s") for d in dists]
        ax.plot(dists, ys_, color=mcol[m], marker="o" if k == 0 else "s", ms=3.5, label=mlab[m])
        ch6["series"].append({"key": m, "label": mlab[m], "color": mcol[m], "points": [[d, y] for d, y in zip(dists, ys_)]})
    ch6["series"].append({"key": "line", "label": L("Straight line at 1.6 m/s", "直線を 1.6 m/s で"), "color": "#000000",
                          "dash": True, "points": [[d, d / 1.6] for d in dists]})
    ax.plot(dists, [d / 1.6 for d in dists], color="k", lw=0.7, ls=":", label=L("Straight line at 1.6 m/s", "直線を 1.6 m/s で"))
    ax.set_xlabel(xlen)
    ax.set_ylabel(L("Mean trip time (s)", "平均所要時間（秒）"))
    ax.legend(loc="upper left", fontsize=6)
    sv.save(fig, "g6_trip_time", L("Trip time against trip length", "移動距離と所要時間"),
            L("Mean trip duration by trip length (all jobs), against the straight-line time at the robot's 1.6 m/s (dotted), "
              "evaluation %s." % latest,
              "距離別の平均所要時間（全業務）と、ロボットの 1.6 m/s で直線を進む時間（点線）、評価 %s。" % latest), src_sheet, S_EV, chart=ch6)


def build(study):
    """Both languages of one study's figures + index.json. / 1 つの研究の図（両言語）"""
    global LANG, RNG
    sv = Saver(study)
    if study == "drone_recovery":
        from rl_delivery.paper1 import report
        data = (p1_episodes("v2"), report.build())
        fn = drone_recovery
    else:
        from rl_delivery import paper2_report
        data = (paper2_report.build(),)
        fn = minipod_routing
    for lang in LANGS:
        LANG, RNG = lang, np.random.default_rng(SEED)      # the same numbers in both languages / 両言語で同じ数値
        fn(sv, *data)
    LANG = "en"
    sv.write_index()
    return sv


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--study", default="all", choices=["all"] + list(STUDIES))
    a = ap.parse_args()
    for s in (list(STUDIES) if a.study == "all" else [a.study]):
        print("[figures] %s -> %s" % (s, os.path.join(OUT, s)), flush=True)
        build(s)


if __name__ == "__main__":
    main()

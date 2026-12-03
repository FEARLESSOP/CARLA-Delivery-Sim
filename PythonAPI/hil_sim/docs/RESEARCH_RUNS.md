# Research runs: run, compare and export the paper studies from the dashboard

Contract between the server (`research_runs.py` + routes in `dashboard.py`) and the web page
(`web/research.html`, `web/src/views/research/`). Every paper study (Paper 1 drone recovery, Paper 2
porter routing, later ones) uses the same interface: a run panel, a results list and an analysis view.
研究の実行・比較・書き出しをダッシュボードから行うためのサーバとページの取り決め。

## Studies
`GET /rl/studies` -> list of study descriptors:
```json
{"id": "paper1", "title": "Paper 1: drone recovery decisions", "short": "Drone recovery",
 "methods": [{"id": "B0", "name": "Nearest feasible + queue score (rule)", "learned": false, "color": "#888888"}, ...],
 "reference": "B0",
 "worlds": [{"id": "practice", "label": "Practice world", "available": true},
            {"id": "carla", "label": "CARLA (OitaKosen)", "available": true, "busy_reason": null}],
 "run_types": ["single", "comparison", "multiseed"],
 "params": {"practice": [{"key": "seeds", "label": "Test days per scenario", "type": "int", "min": 1, "max": 30, "default": 30},
                         {"key": "scenarios", "type": "multi", "choices": ["S1_normal", ...], "default": [...]},
                         {"key": "world_version", "type": "choice", "choices": ["v2", "v1"], "default": "v2"},
                         {"key": "train_seeds", "type": "multi", "choices": ["0", "1", "2"], "default": ["0","1","2"]},
                         {"key": "workers", "type": "int", "min": 1, "max": 8, "default": 6}],
            "carla": [{"key": "order_seeds", "type": "intlist", "default": [7, 8, 9, 10]},
                      {"key": "sim_minutes", "type": "float", "min": 5, "max": 120, "default": 45},
                      {"key": "speed", "type": "float", "min": 1, "max": 4, "default": 2}]},
 "metrics": [{"key": "ontime30_per_h", "label": "On-time parcels (<= 30 min)", "unit": "/h", "better": "higher"}, ...]}
```
Run types: **single** = one method; **comparison** = several or all methods on the same traffic, one
replication set; **multiseed** = several or all methods over many seeds (practice: test days x training
seeds; CARLA: order seeds), for statistics.

## Runs
- `POST /rl/runs` body `{"study", "world", "type", "methods": [...], "params": {...}, "name": optional}` ->
  `{"id", "dir"}` or `{"error"}` (409 when a CARLA run is requested while CARLA is busy: another research
  run, or an experiment unit such as `p1-carla-all` is active; the page must also confirm before a CARLA run
  because it stops the running demo).
- `GET /rl/runs?study=paper1` -> `[{"id", "study", "name", "type", "world", "methods", "seeds", "status":
  "queued|running|exporting|done|failed|stopped", "progress": 0..1, "eta_s", "created", "updated",
  "size_bytes", "sim_time_s"}]`, newest first; also lists imported historical results (the published
  study data and the overnight CARLA batch) with `"type": "study"` / `"multiseed"`, read-only.
- `GET /rl/runs/<id>` -> the entry above + `"log_tail"`, `"summary"` (per method, per metric: mean, ci95,
  n), `"paired"` (vs reference and chosen contrasts: diff, ci95, p_t, p_wilcoxon, p_bonferroni, n),
  `"replications"` (per method: list of {replication, scenario?, metric values}) for box / per-seed plots,
  `"figures"` [{name, title, file}], `"report"` {"tex", "files"}.
- `POST /rl/runs/<id>/stop`, `GET /rl/runs/<id>/file/<path>`, `GET /rl/runs/<id>/zip`.
- Run folder: `rl_delivery/research/runs_ui/<study>/<type>_<YYYYmmdd_HHMMSS>_<world>_<methods>/` with
  `config.json`, `status.json`, `log.txt`, `raw/` (the evaluator's own output files), `results/`
  (summary.csv, paired.csv, replications.csv), `figures/` (PNG + EPS, English), `report/` (LaTeX in the
  user's reference style, made by the report generator, + its figures).

## Execution
Each run is a systemd user unit (`research-<id>`) running `rl_delivery/research/run_job.py <dir>`, under
`MemoryMax` and `nice`, never more than 8 worker processes (the CPU is unstable under heavy parallel load).
Practice world: `rl_delivery/paper1/evaluate.py` per method (Paper 1), `rl_delivery/paper2_report.py --eval`
/ `rl_delivery/research/porter_bridge_eval.py` (Paper 2). CARLA: `rl_delivery/research/paper1/carla_all_methods.py`
(one CARLA at a time; restarts the pipeline through the launcher). Long batches run under `rl_delivery/research/paper1/carla_all_supervise.sh` (unit
`p1-carla-all`): a CARLA crash during a map load makes a harness wait time out and exit, so the supervisor
restarts it (saved runs are skipped; an unfinished order seed reruns). 長いバッチは見張りスクリプトで再開する。 After the evaluation the job exports
results, figures and the report into the run folder, then sets status `done`.

## Server as built (2026-12-01) / サーバの実装
Code: `research_runs.py` (registry, runs, statistics, files; plain Python), `rl_delivery/research/run_job.py`
(evaluate + export), routes in `dashboard.py`, test `tests/test_research_runs.py` (no CARLA). Example run:
`rl_delivery/research/runs_ui/paper1/comparison_20261201_183355_practice_B0-B2/` (B0 vs B2, S1, 2 days).
実装：research_runs.py（登録・実行・統計・ファイル）、run_job.py（評価と書き出し）、dashboard.py のルート、試験。
- **Descriptor extras**: `methods[].worlds` (where a method can run; `[]` = data only, e.g. `B4conf`), `hidden`,
  `desc`, `checkpoint` (Paper 2); `metrics_by_world` (Paper 1 CARLA and Paper 2 bridge have their own metrics;
  `metrics` = practice), `metrics[].primary` (per-scenario figures) and `dec` = `digits`; `reference_by_world`;
  `contrasts` (standard pairs tested besides "vs reference": Paper 1 B4-B3, B4-B2, B4-B5, B5-B3, B5-B2, B3-B2, B2-B1,
  B4-off); `replication` (the unit per world); `cost` (from the published runs' measured wall time, 12 workers;
  CARLA: mean measured wall minutes of the overnight batch); `training_url` (`/rl/paper1/data`; Paper 2 none).
- **Worlds**: Paper 1 `practice` (evaluate.py) and `carla` (carla_all_methods.py; method `off` = the sim's own rule,
  CARLA only); Paper 2 `practice` (`paper2_report.evaluate`), `bridge` (`porter_bridge_eval.py`: real LMH-3 hub,
  non-yielding walkers, no CARLA; reference porter_v2) and `carla` (`available: false`: no live porter harness).
- **Run types**: `single` / `comparison` use only the FIRST training seed (practice) / order seed (CARLA) / trip
  seed (bridge); `multiseed` uses all chosen. `methods: "all"` = every visible method of the world.
- **Run id** = `<study>--<folder>`; unit `research-<id>` (`systemd-run --user --collect -p MemoryMax=16G
  -p MemorySwapMax=0 nice -n 10`); status.json `{status, progress, eta_s, sim_time_s, message, started, finished}`;
  an active status whose unit is gone for 30 s is reported `failed`. Stop = `systemctl --user stop` (+ CARLA runs end
  the live method runs through the pipeline control file).
- **Paper 1 practice settings** = the published v2 runs: `evaluate.py --world v2 --seeds N --first-seed 1000 --tag
  <M>[_s<seed>]_v2`, B4 on `checkpoints/paper1/v2/B2/s<seed>/final.zip`; world v1 only B0-B3. `min_free_mem_gb`
  pauses before each evaluation. Replication = (scenario, test day), learned methods averaged over training seeds.
- **Statistics**: CI = t_{0.975,n-1} s/sqrt(n) (incomplete beta, no scipy); paired t; Wilcoxon signed-rank (normal
  approximation, zeros dropped, tie correction); Bonferroni = p_t x number of metrics tested in that contrast;
  `better` = the method a significant difference favours (null when the metric has no direction).
- **Imported history** (`read_only: true`): `paper1--imported_published_practice_v2` / `_v1` (type `study`, from
  `research/paper1/results_episodes_*.csv`) and `paper1--imported_carla_all_overnight` (type `multiseed`, from
  `carla_all/carla_all_runs.json`; `running` while unit p1-carla-all is active; only runs with `ok: true`, which
  the batch writes when each order seed ends). Summary / paired / replications are computed live; their figures and
  report come from `POST /rl/runs/<id>/export` (background unit `research-export-<id>`, nice 19);
  `export_stale: true` in `GET /rl/runs/<id>` when the source changed since the last export.
- **Report**: run_job.py calls `~/CARAL Paper 1/07_latex/make_report.py --run-dir <dir> --out-dir <dir>/report`
  when its `--help` lists `--run-dir`; otherwise (today) it writes `report/report.tex` itself in the multi-seed
  report style (Overview, Simulation scenario, Methods, Experimental method, Metric definitions, Results with
  mean +- CI, spread and the paired longtable, Findings, Statistical figures, Reproducing) + `report/figures/`.
- **Extra fields in `GET /rl/runs/<id>`**: `metrics`, `reference`, `contrasts`, `config`, `error`, `export_stale`;
  figures carry `eps` and `caption`.

## Requested by the page (web/src/views/research, all optional; the page works without them)
Status: all implemented by the server on 2026-12-01 (`first_seed` via `evaluate.py --first-seed`).
状態：2026-12-01 にすべて実装済み。
ページからの要求（すべて任意。無くてもページは動く）
- **Study descriptor extras** (`/rl/studies`): `methods[].desc` (one-line description under the checkbox);
  `params[].help` (help line under the input), `params[].group` = `"scenario" | "experiment"` (which box it
  goes in; else `seeds, workers, train_seeds, first_seed, min_free_mem_gb, order_seeds` are Experiment),
  `params[].step`, `params[].unit`; optional practice params `first_seed` (int) and `min_free_mem_gb`
  (float, "pause below free memory"); `metrics[].digits`; `training_url` (route whose JSON has
  `training: {"<world>|<method>|<seed>": [{steps, val_*...}]}`, e.g. `/rl/paper1/data`; Paper 1 falls back to it).
- **Per-method cost table** `cost: {"<world>": {"<method>": {"s_per_rep": s, "mem_gb": GB, "disk_mb": MB}}}`:
  `s_per_rep` = wall seconds of one replication (practice: one test day of one checkpoint, divided by
  `workers` on the page; CARLA: one order-seed run, sequential). Fallbacks on the page: practice B0-B3 2 s,
  B4 25 s, B5 100 s, others 2 s; memory 0.5 + workers x 0.8 GB (B5 1.6); disk 0.3 MB per practice
  replication, 120 MB per CARLA run; CARLA time = sim_minutes / speed + 1 min per run, memory 12 GB.
  Simulations = sum over methods of seeds x scenarios x (training seeds if learned) (CARLA: order seeds).
- **`GET /rl/research/resources`** -> `{"mem_total_gb", "mem_free_gb", "disk_total_gb", "disk_free_gb"}` (disk of
  the runs folder) for the "This run" memory / disk bars (shown as "unknown" without it).
- **Shapes the page reads** (it also accepts the alternatives): `summary[method][metric] = {mean, ci95, n}` with
  `ci95` a half-width or `[lo, hi]`; `paired` = list of `{a, b, metric, scenario|null, diff, ci95, p_t,
  p_wilcoxon, p_bonferroni, n}` with diff = a - b (b = reference; a reversed row is flipped); `replications[method]
  = [{replication, scenario, <metric>: value}]` where the same `(scenario, replication)` is the same traffic
  for every method (the page pairs on it when it computes differences for another reference or one scenario);
  `log_tail` string or list of lines; `figures[].file` and `report.tex` / `report.files` relative to the run
  folder (fetched via `/rl/runs/<id>/file/<path>`, `?dl=1` = download); `GET /rl/runs` may be a list or `{"runs": [...]}`;
  `read_only: true` hides Stop (default for `type: "study"`); `params` echoed in `GET /rl/runs/<id>` is shown.
- **Errors**: `POST /rl/runs` failures as `{"error": "..."}` with a 4xx/5xx status (shown under the Start button);
  `busy_reason` on the CARLA world disables CARLA starts with that text.

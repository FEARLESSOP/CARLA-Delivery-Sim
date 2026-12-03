# Branches / ブランチ

The rig is developed on separate feature branches for now and merged later. Every branch is the
whole rig (it runs on its own); only the feature it is named after differs.
現在は機能ごとに別ブランチで開発し、後で統合する。どのブランチもリグ全体を含み単独で動く。

| Branch | What it adds on top of `master` | Main paths |
|---|---|---|
| `master` | the shared base: CARLA HIL rig, maps, cars, delivery sim, dashboard, RL layer (up to d00f9387) | everything |
| `mini-pod` | **Mini Pod porters indoors**: MiraiMall map (3-floor mall), robot lift, indoor follow camera; rule code, no RL | `maps/mall/`, `delivery/mall_site.py`, `delivery/lmh_hub.py`, `delivery/lmh_rig.py`, `docs/MALL.md` |
| `last-mile-pod` | **LastMile pod + drones** (Paper 1, drone recovery after a drop): fleet-aware recovery scheduling (RAMPPO-S / FA-RAMPPO-S), the practice world v2, the CARLA bridge and its calibration, the pod that keeps delivering while its drones are out, Paper 1 results, the research-runs page | `rl_delivery/paper1/`, `rl_delivery/research/paper1/`, `delivery/paper1_bridge.py`, `delivery/planning.py`, `delivery/lmp_van.py`, `delivery/station.py`, `docs/PAPER1_BASELINES.md`, `research_runs.py`, `web/src/views/research/` |

(paths under `PythonAPI/hil_sim/`)

## last-mile-pod in short / 概要

- **Method:** Paper 1 recovery methods B0-B5 and the proposed FA-RAMPPO-S (code `B4FS`, on B3) with the
  ablations RAMPPO-S (`B4S`, on B2), FA-RAMPPO (`B4F`) and RAMPPO (`B4`): `rl_delivery/paper1/` (world, methods,
  rollout scheduler, snapshot), docs `docs/PAPER1_BASELINES.md`.
- **CARLA:** `delivery_sim.py --pod-keeps-working` (the pod launches its drones, drives on to its own deliveries,
  drones rejoin at its next stop), `--paper1-recovery <method>`; the rollout methods' practice copy is calibrated
  to CARLA (`rl_delivery/paper1/carla_cal.json`, `rl_delivery/research/paper1/carla_calibrate.py`); a drone sent to a
  charging station charges and flies back to its own pod (`delivery/station.py`).
- **Experiments:** `rl_delivery/research/paper1/` (practice-world test days, robustness sweep, CARLA batches
  `carla_all_methods.py`); the dashboard's research page `/research` (`research_runs.py`, `rl_delivery/research/run_job.py`,
  `docs/RESEARCH_RUNS.md`).
- **Tests:** `tests/test_paper1_bridge.py`, `tests/test_station_deck.py`, `tests/test_research_runs.py`, `tests/test_delivery.py`.

## Merging later / 後の統合

Both feature branches change some of the same files: `delivery_sim.py`, `dashboard.py`, `launch_options.py`,
`FILES.md`, `web/src/` and the built `web/dist/` (rebuild it after the merge: `cd web && npm run build`, never merge
the hashed asset files by hand). Merge one branch into `master` first, then rebase or merge the other and rerun the
whole test loop (`for t in tests/test_*.py; do ../../carla-venv/bin/python $t || echo FAIL $t; done`).
両ブランチは delivery_sim.py・dashboard.py・launch_options.py・FILES.md・web を共通に変更している。統合時は
web/dist を再ビルドし（ハッシュ付きファイルは手で統合しない）、全テストを実行する。

Not in git (on purpose): checkpoints, CARLA run folders (`data/`), the private memory notes and skills
(`CARLA_CLAUDE_BRAIN/Memory`, `Skills`), and the CARLA batch still running (`carla_all_v2/`, added when it ends).

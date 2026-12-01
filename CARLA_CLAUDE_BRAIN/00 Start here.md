# CARLA Claude brain / CARLA 頭脳ノート

The rig's knowledge in one place: what Claude Code and Antigravity read before they work. Every folder here is a
**link** to the real file, so editing a note here edits the file the agents read (nothing is copied).
`Rig/` mirrors the CARLA folder's layout, so the docs' own relative links work here too.
リグの知識の入口。各フォルダは実ファイルへのリンク（ここで編集すると、エージェントが読むファイルが変わる）。
`Rig/` は CARLA フォルダと同じ構成なので、文書内の相対リンクもそのまま働く。

## Memory / メモ（好み・落とし穴）
- [[Memory/main/MEMORY|Main notes index]]: the user's preferences and the traps that cost hours
- [[Memory/carla_0916/MEMORY|CARLA_0.9.16 sessions index]]: RL scope, paper worlds, memory caps, natural towns, this vault
- [[Memory/hil_sim/MEMORY|hil_sim index]]: GPU Xid crashes, CPU instability, monitors, RL workflow
- [[Memory/source_tree/MEMORY|Source tree index]]: notes from the CARLA source tree / editor work

## How to work / 作業方法
- [[Rig/AGENTS|AGENTS.md]]: the user's rules, the method, the gates, the traps (read first)
- [[Rig/PythonAPI/hil_sim/CLAUDE|hil_sim CLAUDE.md]] and [[Rig/PythonAPI/hil_sim/AGENTS|hil_sim AGENTS.md]]: the rig's architecture
- [[Rig/PythonAPI/hil_sim/FILES|FILES.md]]: where every file is; [[Rig/PythonAPI/hil_sim/README|README]]
- [[Rig/CARLA_RIG_SETUP_FROM_SCRATCH|Startup guide]] (every change, open items, timeline); [[Rig/NEW_PC_SETUP|New PC setup]]
- [[Rig/PythonAPI/hil_sim/docs/README|Documentation index]] (every rig doc by topic) and [[Rig docs]] (every doc in this vault)

## Skills and guides / スキルとガイド
- Maps: [[Skills/carla-map-generator/SKILL|map skill]], [[Skills/carla-map-generator/map_guide/README|map guide index]] (ch. 01-52), [[Map skill roles]]
- Cars: [[Skills/carla-car-importer/SKILL|car skill]], [[Skills/carla-car-importer/car_guide/README|car guide index]], [[Car skill roles]]

## Research and RL / 研究と強化学習
- [[Rig/PythonAPI/hil_sim/docs/RL_DELIVERY|RL_DELIVERY]] (brains, rules, findings), [[Rig/PythonAPI/hil_sim/docs/RL_CARLA_BRIDGE|RL ↔ CARLA bridge]], [[Rig/PythonAPI/hil_sim/docs/PAPER1_BASELINES|Drone Recovery baselines]]
- [[Rig/PythonAPI/hil_sim/rl_delivery/results/nav_hd_overnight|Nav brain on the detailed map (11-30 overnight + live test)]]
- [[Rig/PythonAPI/hil_sim/rl_delivery/research/paper1_results/table1_paper1_summary|Drone Recovery table 1]], [[Rig/PythonAPI/hil_sim/rl_delivery/research/README|research record]], [[Rig/PythonAPI/hil_sim/rl_delivery/HANDOFF|training handoff log]]

## Notes
- Big data (checkpoints, logs, 38 GB of experiment folders) is left out on purpose; this vault is notes only.
- In git (2026-12-01, user decision): the vault's own notes, `.brain/brain.py`, the Obsidian settings and
  the `Rig/` links (relative, so they work in any clone). **Not in git:** `Memory/` (the private Claude memory
  notes) and `Skills/` (the private repo `FEARLESSOP/carla-skills`); both are links on each PC only. On a new
  PC, after `setup_new_pc.sh` steps 6-7 (memory, skills), recreate them:
  `cd CARLA_CLAUDE_BRAIN && mkdir -p Memory Skills && ln -s ~/.claude/skills/carla-map-generator ~/.claude/skills/carla-car-importer Skills/`
  and one `ln -s ~/.claude/projects/<project>/memory Memory/<name>` per memory folder (main, carla_0916, hil_sim, source_tree).
  git では頭脳のノート・brain.py・設定・Rig のリンク（相対）を管理。Memory（非公開メモ）と Skills（非公開リポジトリ）は各 PC のリンクのみ。
- `docs/archive/` holds the Antigravity chat archive: local reading only, never publish it.

#!/bin/bash
# B4FS (fleet-aware predictive recovery scheduling on B3, proposed) and B4S (the same on B2) in world v2:
# full evaluation on the 7 scenarios x 30 paired test days, once per training seed, with the settings chosen
# on the validation days (rollout.py FLEET_W / SCHED_KW). Tags B4FS_s<seed>_v2, B4S_s<seed>_v2.
# Runs beside a CARLA batch: 6 workers, nice 19.
# B4FS（B3 上の艦隊考慮の予測的回収計画、提案）と B4S（B2 上）を世界 v2 の試験日で評価。CARLA と並行。
cd "$(dirname "$0")/../../.."          # hil_sim
PY=../../carla-venv/bin/python
for m in B4FS B4S; do
  net=$([ $m = B4FS ] && echo B3 || echo B2)
  for seed in 0 1 2; do
    nice -n 19 $PY -W ignore -m rl_delivery.paper1.evaluate --method $m --world v2 \
        --checkpoint rl_delivery/checkpoints/paper1/v2/$net/s$seed/final.zip --seeds 30 --workers ${WORKERS:-6} --tag ${m}_s${seed}_v2
  done
done
echo "ALL B4FS/B4S RUNS DONE $(date '+%F %H:%M')"

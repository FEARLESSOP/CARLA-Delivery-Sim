#!/bin/bash
# B4F (B4 on B3: B3's prior / continuation / critic with the forecast observation, final B4 settings)
# in world v2: full evaluation on the 7 scenarios x 30 paired test days, once per B3 training seed.
# Tags B4F_s<seed>_v2. Runs beside a CARLA batch: 6 workers, nice 19.
# B4F（B3 上の B4）を世界 v2 で評価（B3 の各学習シードごと）。CARLA と並行するため 6 ワーカー・nice 19。
cd "$(dirname "$0")/../../.."          # hil_sim
PY=../../carla-venv/bin/python
for seed in 0 1 2; do
  nice -n 19 $PY -W ignore -m rl_delivery.paper1.evaluate --method B4F --world v2 \
      --checkpoint rl_delivery/checkpoints/paper1/v2/B3/s$seed/final.zip --seeds 30 --workers ${WORKERS:-6} --tag B4F_s${seed}_v2
done
echo "ALL B4F RUNS DONE $(date '+%F %H:%M')"

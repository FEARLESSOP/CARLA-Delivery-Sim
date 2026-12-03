#!/bin/bash
# Re-run the published world-v2 baselines on the same 7 scenarios x 30 paired test days with the current code, so
# every method has all six evaluation points (on-time share, unresolved %, fleet Wh/delivery, deadline misses were
# added 2026-12-02). Tags <method>[_s<seed>]_v2_6p; the published files are not touched. Fast methods first.
# 公開済みの世界 v2 基準手法を現行コードで同じ試験日に再実行し、6 観点すべてを揃える（タグ *_v2_6p、公開分は変更しない）。
cd "$(dirname "$0")/../../.."          # hil_sim
PY=../../carla-venv/bin/python
CK=rl_delivery/checkpoints/paper1/v2
run() { nice -n 19 $PY -W ignore -m rl_delivery.paper1.evaluate --world v2 --seeds 30 --workers ${WORKERS:-8} "$@"; }
run --method B0 --tag B0_v2_6p
for m in B3 B2 B1; do for s in 0 1 2; do run --method $m --checkpoint $CK/$m/s$s/final.zip --tag ${m}_s${s}_v2_6p; done; done
run --method B5 --tag B5_v2_6p
for s in 0 1 2; do run --method B4F --checkpoint $CK/B3/s$s/final.zip --tag B4F_s${s}_v2_6p; done
for s in 0 1 2; do run --method B4 --checkpoint $CK/B2/s$s/final.zip --tag B4_s${s}_v2_6p; done
echo "ALL 6P BASELINE RUNS DONE $(date '+%F %H:%M')"

#!/bin/bash
# One-off (2026-12-02, user): pause B4 and B4F in the CARLA batch while their fleet-aware versions are built.
# Waits until order seed 12 has finished (runs are saved as ok only when their seed ends), then restarts the
# batch with the 6 baselines (off B0 B1 B2 B3 B5) for seeds 13-36. The old B4 / B4F keep seeds 7-12 (v1 ablation).
# 一時的に B4・B4F を CARLA バッチから外す（艦隊考慮版を作る間）。seed 12 の終了後、基準 6 手法で再開。
H=/home/inouelab/Downloads/CARLA_0.9.16/PythonAPI/hil_sim
L=$H/rl_delivery/research/paper1/carla_all/log.txt
until grep -q "seed 12 finished" "$L"; do sleep 10; done
systemctl --user stop p1-carla-all
while systemctl --user is-active -q p1-carla-all; do sleep 2; done
sleep 240                                   # let the relaunch it had asked for settle / 再起動の完了を待つ
echo "$(date '+%m-%d %H:%M:%S') === B4 and B4F paused (fleet-aware versions being built, user): seeds 7-36, methods off B0 B1 B2 B3 B5 ===" >> "$L"
systemd-run --user --unit p1-carla-all --collect -p MemoryMax=16G -p MemorySwapMax=0 --working-directory=$H \
  /bin/bash $H/rl_delivery/research/paper1/carla_all_supervise.sh "$L" --seeds $(seq -s ' ' 7 36) \
  --sim-minutes 45 --speed 2 --methods off B0 B1 B2 B3 B5 --out $H/rl_delivery/research/paper1/carla_all

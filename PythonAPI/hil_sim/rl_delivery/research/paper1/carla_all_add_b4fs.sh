#!/bin/bash
# One-off (2026-12-02, user: "add B4FS and B4S to CARLA"): add the fleet-aware recovery scheduling methods
# B4FS (on B3, proposed) and B4S (on B2, ablation) to the CARLA batch. Waits until order seed 13 has finished
# (runs are saved as ok only when their seed ends), then restarts the batch for seeds 7-36 with off B0 B1 B2 B3
# B5 B4S B4FS: the harness skips saved runs, so seeds 7-13 get only B4S + B4FS (paired with the baselines),
# seeds 14-36 all eight. Old B4 / B4F keep seeds 7-12.
# 艦隊考慮の回収計画 B4FS・B4S を CARLA バッチに追加。seed 13 の終了後に再開（7〜13 は B4S・B4FS のみ、14 以降は 8 手法）。
H=/home/inouelab/Downloads/CARLA_0.9.16/PythonAPI/hil_sim
L=$H/rl_delivery/research/paper1/carla_all/log.txt
until grep -q "seed 13 finished" "$L"; do sleep 10; done
systemctl --user stop p1-carla-all
while systemctl --user is-active -q p1-carla-all; do sleep 2; done
sleep 240                                   # let the relaunch it had asked for settle / 再起動の完了を待つ
echo "$(date '+%m-%d %H:%M:%S') === B4FS and B4S added (fleet-aware recovery scheduling, user): seeds 7-36, methods off B0 B1 B2 B3 B5 B4S B4FS ===" >> "$L"
systemd-run --user --unit p1-carla-all --collect -p MemoryMax=16G -p MemorySwapMax=0 --working-directory=$H \
  /bin/bash $H/rl_delivery/research/paper1/carla_all_supervise.sh "$L" --seeds $(seq -s ' ' 7 36) \
  --sim-minutes 45 --speed 2 --methods off B0 B1 B2 B3 B5 B4S B4FS --out $H/rl_delivery/research/paper1/carla_all

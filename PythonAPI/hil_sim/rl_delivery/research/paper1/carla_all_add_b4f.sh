#!/bin/bash
# One-off (2026-12-02): wait until order seed 11 has finished, then restart the batch with B4F added
# (seeds 7-11 get only their B4F run; seeds 12-36 run all 8 methods). / seed 11 の後に B4F を加えて再開
L=/home/inouelab/Downloads/CARLA_0.9.16/PythonAPI/hil_sim/rl_delivery/research/paper1/carla_all/log.txt
until grep -q "seed 11 finished" "$L"; do sleep 10; done
systemctl --user stop p1-carla-all
while systemctl --user is-active -q p1-carla-all; do sleep 2; done
sleep 240                                   # let the seed-12 relaunch it had asked for settle / 再起動の完了を待つ
echo "$(date '+%m-%d %H:%M:%S') === B4F (B4 on B3) added: seeds 7-36, methods off B0 B1 B2 B3 B4 B4F B5 (B4 and B4F both to 30 seeds, user) ===" >> "$L"
systemd-run --user --unit p1-carla-all --collect -p MemoryMax=16G -p MemorySwapMax=0 --working-directory=/home/inouelab/Downloads/CARLA_0.9.16/PythonAPI/hil_sim \
  /bin/bash /home/inouelab/Downloads/CARLA_0.9.16/PythonAPI/hil_sim/rl_delivery/research/paper1/carla_all_supervise.sh "$L" --seeds $(seq -s ' ' 7 36) \
  --sim-minutes 45 --speed 2 --methods off B0 B1 B2 B3 B4 B4F B5 --out /home/inouelab/Downloads/CARLA_0.9.16/PythonAPI/hil_sim/rl_delivery/research/paper1/carla_all

#!/bin/bash
# Keeps carla_all_methods.py going over a long batch: if it exits before ALL_DONE (e.g. CARLA crashed while a
# map loaded and a wait timed out), wait a minute and start it again with the same arguments. The harness
# resumes by itself: runs already saved with ok=true are skipped, an unfinished order seed is run again.
# Usage (from hil_sim/, as a systemd user unit p1-carla-all):
#   bash rl_delivery/research/paper1/carla_all_supervise.sh <log file> <harness args...>
# 長いバッチ用の見張り：ALL_DONE 前に終了したら 1 分後に同じ引数で再開（保存済みの実行は飛ばす）。
LOG=$1; shift
HIL=$(cd "$(dirname "$0")/../../.." && pwd)
PY=$HIL/../../carla-venv/bin/python
MAX_RESTARTS=${MAX_RESTARTS:-30}
for i in $(seq 0 "$MAX_RESTARTS"); do
  start=$(wc -l < "$LOG")
  nice -n 5 "$PY" -u "$HIL/rl_delivery/research/paper1/carla_all_methods.py" "$@" >> "$LOG" 2>&1
  rc=$?
  if tail -n +"$((start + 1))" "$LOG" | grep -qE "ALL_DONE|STOPPED_AT_DEADLINE"; then exit 0; fi
  echo "$(date '+%m-%d %H:%M:%S') supervisor: harness exited (rc $rc) before ALL_DONE, restart $((i + 1))/$MAX_RESTARTS in 60 s / 再開" >> "$LOG"
  sleep 60
done
echo "$(date '+%m-%d %H:%M:%S') supervisor: too many restarts, giving up / 再開回数の上限" >> "$LOG"
exit 1

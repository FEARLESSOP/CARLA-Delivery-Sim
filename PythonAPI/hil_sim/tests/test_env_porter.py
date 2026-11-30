#!/usr/bin/env python3
"""Porter-bot practice world (rl_delivery/env_porter.py); no CARLA.

  ../../carla-venv/bin/python tests/test_env_porter.py

Needs rl_delivery/maps/Sakuragaoka_porter.npz (maps/.venv/bin/python -m
rl_delivery.porter_map --map Sakuragaoka). Checks: observation size and
finiteness, every mode resets onto a free spot with the hub drawn and undrawn,
a wall stops the bot (bump), hand-over only counts in the pose (rear to the door,
stopped, near), the bay docks only when reversed in, signals cycle, red crossing
and road are penalised, and the baseline finishes each kind of task.
ポーター練習世界のテスト（CARLA 不要）。
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
from rl_delivery import env_porter as P  # noqa: E402

fails = []


def check(cond, msg):
    print(("ok   " if cond else "FAIL ") + msg)
    if not cond:
        fails.append(msg)


if not os.path.exists(os.path.join(HERE, "rl_delivery", "maps", "Sakuragaoka_porter.npz")):
    print("skip: no Sakuragaoka porter map")
    sys.exit(0)

e = P.PorterEnv("Sakuragaoka", seed=3, dist=40)
base = e.cls.copy()
for mode in P.MODES:
    o, _ = e.reset(seed=11, options={"mode": mode})
    check(o.shape == (P.OBS_N,) and np.isfinite(o).all(), "%s: observation %d values, finite" % (mode, P.OBS_N))
    check(not e._hits_wall(e.x, e.y), "%s: starts on free ground" % mode)
    check(len(e.overlay) > 0 and (e.cls == P.BAY).any(), "%s: hub drawn with its bays" % mode)
e._clear_overlay()
check((e.cls == base).all(), "hub undrawn leaves the map as it was")

# a wall stops the bot / 壁で止まる
e.reset(seed=12, options={"mode": "door"})
e.x, e.y = e.end
e.yaw = math.atan2(-math.sin(e.face), -math.cos(e.face))           # facing the building / 建物向き
bumped = False
for _ in range(40):
    _, r, d, t, _ = e.step(np.array([1.0, 0.0, 0.0]))
    bumped |= e.stats["bumps"] > 0
    if d or t:
        break
check(bumped, "driving into the building is a bump")

# hand-over pose / 受け渡しの姿勢
e.reset(seed=13, options={"mode": "door"})
e.x, e.y = e.end
e.yaw = wrong = P.wrap(e.face + math.pi)                            # nose to the door: wrong / 正面向きは誤り
e.v = 0.0
_, r1, d1, _, _ = e.step(np.array([0.0, 0.0, 1.0]))
check(not d1 and e.stats["wrong"] == 1, "nose to the door: hand-over refused and counted")
e.step(np.array([0.0, 0.0, 0.0]))
e.x, e.y, e.yaw, e.v = e.end[0], e.end[1], e.face, 0.0
_, r2, d2, _, info = e.step(np.array([0.0, 0.0, 1.0]))
check(d2 and info.get("outcome") == "delivered" and r2 > 20, "rear to the door, stopped: delivered (+%.0f)" % r2)

# docking / 入庫
e.reset(seed=14, options={"mode": "return"})
e.x, e.y, e.yaw, e.v = e.end[0], e.end[1], P.wrap(e.face + math.pi), 0.0
_, _, d3, _, _ = e.step(np.array([0.0, 0.0, 0.0]))
check(not d3, "in the bay facing in: not docked")
e.x, e.y, e.yaw, e.v = e.end[0], e.end[1], e.face, 0.0
_, r4, d4, _, info = e.step(np.array([0.0, 0.0, 0.0]))
check(d4 and info.get("outcome") == "docked", "in the bay facing out: docked")

# signals / 信号
sig = np.array([0.0, 0.0, 1.0], np.float32)
states = {P.signal_state(sig, t, 0)[0] for t in range(0, 90, 3)}
check(states == {1.0, 0.5, 0.0}, "signal cycles green / flashing / red")
check(P.signal_state(np.array([0, 0, 0.0]), 10, 0)[0] == -1.0, "unsignalised crossing: no signal")

# road penalty / 車道の罰
e.reset(seed=15, options={"mode": "door"})
road = np.argwhere(e.cls == P.ROAD)[len(np.argwhere(e.cls == P.ROAD)) // 2]
e.x, e.y = e.m["x0"] + (road[1] + 0.5) * e.m["res"], e.m["y0"] + (road[0] + 0.5) * e.m["res"]
e.phi = e.potential()
_, r5, _, _, _ = e.step(np.array([0.0, 0.0, 0.0]))
check(r5 < P.R_TIME and e.stats["road_s"] > 0, "standing on the carriageway is penalised")

# the baseline finishes each kind of task at 40 m / 基準方策は各タスクを完了できる
got = set()
for k in range(36):
    mode = P.MODES[k % 3]
    e.reset(seed=300 + k, options={"mode": mode})
    while True:
        _, _, d, t, info = e.step(P.rule_policy(e))
        if d or t:
            break
    if info["success"]:
        got.add(mode)
check(got == set(P.MODES), "baseline completes door, lobby and return trips (%s)" % sorted(got))

print("\n%d failure(s)" % len(fails))
sys.exit(1 if fails else 0)

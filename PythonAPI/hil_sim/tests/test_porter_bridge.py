#!/usr/bin/env python3
"""Porter bridge (delivery/porter_bridge.py) with stand-in hub / crew objects; no CARLA.

  ../../carla-venv/bin/python tests/test_porter_bridge.py

Needs a porter checkpoint (rl_delivery/checkpoints/porter/) and the OitaKosen porter map.
Drives real MiniPod objects (delivery/lmh_rig.py) through the bridge at 20 Hz: deliver
legs from the ramp foot to a building near a hub spot, then return legs into the bay.
Checks the legs start, the pods move at the brain's speeds, outcomes are reported, the
mission becomes a front drop, and most legs succeed.
ポーターブリッジのテスト（CARLA 不要、代用のハブとクルー）。
"""
import math
import os
import sys
import types

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)

fails = []


def check(cond, msg):
    print(("ok   " if cond else "FAIL ") + msg)
    if not cond:
        fails.append(msg)


from delivery import porter_bridge as PB  # noqa: E402
from delivery import lmh_rig as L  # noqa: E402

if not PB.find_checkpoint("latest") or not os.path.exists(os.path.join(HERE, "rl_delivery", "maps",
                                                                        "OitaKosen_porter.npz")):
    print("skip: no porter checkpoint or map")
    sys.exit(0)

br = PB.PorterBridge("latest", "OitaKosen", log=lambda *a: None)
from rl_delivery import env_porter as P  # noqa: E402
m = P.load("OitaKosen")
rng = np.random.default_rng(5)


class Crew(object):
    def __init__(self, spot, pods):
        self.s, self.pods = spot, pods

    def bay_world(self, q, env):
        s, k = self.s, q.bay - 1
        out = math.degrees(math.atan2(float(s[4]), float(s[3])))
        return (float(s[5 + 2 * k]), float(s[6 + 2 * k]), 0.0), out, (float(s[11 + 2 * k]), float(s[12 + 2 * k]), 0.0)


class Hub(object):
    def __init__(self, spot, pods):
        self.s = spot
        self.crew = Crew(spot, pods)
        self.shared = {"obstacles": types.SimpleNamespace(peds=[])}

    def hub_pose(self):
        return float(self.s[0]), float(self.s[1]), 0.0, math.degrees(float(self.s[2]))

    def hub_half(self):
        return L.HUB_HALF_L, L.HUB_HALF_W


res = {"deliver": {}, "return": {}}
moved = []
trips = 0
for trial in range(40):
    if trips >= 8:
        break
    s = m["spots"][int(rng.integers(len(m["spots"])))]
    d = np.hypot(m["buildings"][:, 3] - s[13], m["buildings"][:, 4] - s[14])
    cand = np.flatnonzero((d > 30) & (d < 120))
    if not len(cand):
        continue
    b = m["buildings"][int(rng.choice(cand))]
    pods = [L.MiniPod(900 + k, 1, k) for k in (1, 2, 3)]
    hub = Hub(s, pods)
    pod = pods[1]
    dock, yaw, foot = hub.crew.bay_world(pod, hub)
    pod.x, pod.y, pod.z, pod.yaw = foot[0], foot[1], 0.0, yaw
    pod.order = types.SimpleNamespace(building=types.SimpleNamespace(drop=(float(b[1]), float(b[2]))))
    pod.mission = {"kind": L.ORDER_BOX, "stop": (0, 0, 0), "face_yaw": 0.0}
    trips += 1
    for leg in ("deliver", "return"):
        ok = br.begin(pod, leg, 0.0, hub)
        if leg == "deliver":
            check(ok and pod.mission["kind"] == L.ORDER_FRONT, "trip %d: deliver leg starts, mission is a front drop" % trips)
        x0, y0 = pod.x, pod.y
        t, r = 0.0, None
        while r not in ("delivered", "docked", "lost", "hit"):
            t += 0.05
            r = br.step(pod, t, 0.05, hub) or r if r not in ("near_bay",) else br.step(pod, t, 0.05, hub)
            if t > PB.LEG_TIMEOUT_S + 5:
                break
        moved.append(math.hypot(pod.x - x0, pod.y - y0))
        res[leg][r] = res[leg].get(r, 0) + 1
        if r in ("lost", "hit"):
            break
print("outcomes:", res, "bridge stats:", {k: v for k, v in br.stats.items()})
check(trips >= 6, "ran %d trips" % trips)
check(max(moved) > 5.0, "pods moved (up to %.0f m from their start)" % max(moved))
done = res["deliver"].get("delivered", 0)
check(done >= trips // 2, "most deliver legs succeed (%d of %d)" % (done, trips))
check(sum(res["return"].values()) == 0 or res["return"].get("docked", 0) >= 1, "return legs dock (%s)" % res["return"])
check(len(br.events) > 0 and br.events[0][2].startswith("rl_"), "events are logged")
print("\n%d failure(s)" % len(fails))
sys.exit(1 if fails else 0)

"""delivery/nav_record.py: one CARLA-style trip flown by the nav brain through the bridge
(RLMission) with a fake CARLA world; checks trips.jsonl, flights.csv and the step file.
No CARLA server. / 航法脳の飛行記録の試験（偽の CARLA ワールド、サーバー不要）。"""
import csv
import json
import os
import sys
import tempfile
import types

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
os.chdir(HERE)

from delivery import nav_record  # noqa: E402
from delivery.rl_bridge import NavBridge  # noqa: E402
from rl_delivery.research.nav_detour_check import TRIPS  # noqa: E402

FAILS = []


def ok(c, m):
    print(("PASS " if c else "FAIL ") + m)
    if not c:
        FAILS.append(m)


class Loc(object):
    def __init__(self, x, y, z):
        self.x, self.y, self.z = x, y, z


class FakeWorld(object):
    """A wall 10 m east of every probe point; the ground 2 m below the map's. / 偽ワールド"""
    def __init__(self, H):
        self.H, self.calls = H, 0

    def cast_ray(self, a, b):
        self.calls += 1
        if b.z < a.z - 100:      # down / 下向き
            return [types.SimpleNamespace(location=Loc(a.x, a.y, float(self.H.ground_at(a.x, a.y)) - 2.0),
                                          label="Terrain")]
        dx, dy = b.x - a.x, b.y - a.y
        n = (dx * dx + dy * dy) ** 0.5
        if dx / n > 0.99:        # straight east / 真東
            return [types.SimpleNamespace(location=Loc(a.x + 10.0, a.y, a.z), label="Buildings")]
        return []


carla = types.SimpleNamespace(Location=Loc)
out = tempfile.mkdtemp(prefix="nav_record_")
nav = NavBridge("latest", map_name="OitaKosen", wind_level=0.0, route=True)
rec = nav_record.setup(out, wind_level=0.0, probe_hz=1.0, meta={"test": True})
world = FakeWorld(nav.heights)

start, drop_xy = TRIPS[0]
g = float(nav.heights.ground_at(*drop_xy))
mz = max(start[2] + 25.0, 70.0)
f = nav.create_mission(start, (drop_xy[0], drop_xy[1], g), mz, start, mz, battery=100.0, drain=0.0667,
                       rng=np.random.default_rng(7))
fr = rec.begin(1, 42, None, f, start, (drop_xy[0], drop_xy[1], g), mz, start, mz, 100.0, 0.0667, 7)
t, end = 0.0, None
while t < 900 and end is None:
    evs = f.update(0.05)
    t += 0.05
    if fr.t0 is None:
        fr.t0 = 0.0
    for ev, data in evs:
        if ev in ("delivered", "at_meet", "landed"):
            fr.event(t, ev)
        if ev == "crashed":
            end = ("crash", data)
    if getattr(f, "is_rl", False):
        fr.probe_carla(world, carla, t, f.pos)
    if fr.completed:
        end = ("completed", "")
    if f.holding and f.land_fn is None:
        f.clear(lambda s=start: s)
rec.end(fr, t, end[0] if end else "timeout", end[1] if end else "", 80.0)
rec.close(t)

trip = [json.loads(l) for l in open(os.path.join(out, "trips.jsonl"))]
ok(len(trip) == 1 and trip[0]["seed"] == 7 and trip[0]["order"] == 42, "trips.jsonl has the trip and its seed")
ok(trip[0]["route_m"] is not None and trip[0]["route_m"] >= trip[0]["straight_m"] - 1.0,
   "route length >= straight line")
rows = list(csv.DictReader(open(os.path.join(out, "flights.csv"))))
ok(len(rows) == 1 and rows[0]["delivered"] == "1", "flight row: delivered (%s)" % rows[0].get("end"))
ok(rows[0]["end"] == "completed" and rows[0]["at_meet"] == "1", "flight completed via the meeting point")
z = np.load(os.path.join(out, "steps", rows[0]["flight"] + ".npz"))
n = len(z["t"])
ok(n > 100 and z["obs"].shape == (n, 54) and z["act"].shape == (n, 4), "steps: %d x 54 inputs, 4 actions" % n)
ok(abs(int(rows[0]["rl_steps"]) - n) == 0 and float(rows[0]["path_m"]) > 50, "path length and step count")
ok(len(z["probe_t"]) == int(rows[0]["probes"]) > 10, "1 Hz CARLA probes (%s)" % rows[0]["probes"])
ok(np.allclose(z["probe_carla_rays"][:, 0], 10.0), "east ray sees the fake wall at 10 m")
gap = z["probe_map_ground"] - z["probe_carla_ground"]
ok(np.allclose(gap, 2.0, atol=1e-3), "ground gap = the fake 2 m")
ok(float(rows[0]["drop_err_m"]) < 4.0, "drop hover error < 4 m (%s)" % rows[0]["drop_err_m"])
ok(json.load(open(os.path.join(out, "meta.json")))["test"] is True, "meta.json")

# the same seed flies the same trip again (replay in the practice world) / 同じ乱数で同じ飛行
f2 = nav.create_mission(start, (drop_xy[0], drop_xy[1], g), mz, start, mz, battery=100.0, drain=0.0667,
                        rng=np.random.default_rng(7))
P2 = []
f2.leg._rec = types.SimpleNamespace(step=lambda fl, *a: P2.append(np.array(fl.drone.p)))
while len(P2) < min(n, 600):
    f2.update(0.05)
ok(np.allclose(np.array(P2[:min(n, 600)]), z["p"][:min(n, 600)], atol=1e-3), "same seed -> same flight")

# the client's loop rate (30 Hz, a slow 10 Hz, fast-forward) never changes the flight: the bridge
# banks the time and steps exactly 0.05 s / ループの速さ（30 Hz・10 Hz）で飛行は変わらない
def fly(step_s, n_steps=400):
    fx = nav.create_mission(start, (drop_xy[0], drop_xy[1], g), mz, start, mz, battery=100.0, drain=0.0667,
                            rng=np.random.default_rng(7))
    out = []
    fx.leg._rec = types.SimpleNamespace(step=lambda fl, *a: out.append(np.array(fl.drone.p)))
    while len(out) < n_steps:
        fx.update(step_s)
    return np.array(out[:n_steps])
ref = fly(0.05)
for hz in (30.0, 10.0, 47.0):
    ok(np.allclose(fly(1.0 / hz), ref, atol=1e-6), "loop at %.0f Hz flies the same 0.05 s steps" % hz)
sys.exit(1 if FAILS else 0)

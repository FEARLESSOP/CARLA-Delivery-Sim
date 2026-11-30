"""Playable delivery, sim side (delivery/player.py and its hooks). No CARLA server:
fake world objects stand in, as in test_delivery.py / test_lmp_van.py.

1. PlayerInput: real UDP packets, stale input -> neutral, press counters -> one edge
   each (baseline on the first packet, window restart = new baseline).
2. PlayerMission: automatic take-off, Mode-2 body-frame velocity with the _ramp_step
   acceleration limits, yaw rate ramp, ceiling.
3. Drop accepted only near the drop point (and not too high); landing snaps onto the
   deck only when slow.
4. A real DroneUnit flies a PlayerMission: drift handed to the flight, delivered and
   trip_done events as for AI drones; an empty battery is a crash.
5. Van.step with a player: the input drives (no agent, no rules, no guard), parking
   after 1 s of brake within 5 m; the leave gate.
6. LastMile pod drone stop with a player: no launch without the button, one drone at a
   time, landing -> stowed -> next launch on the next press; locker gate.
7. The state.json `player` block matches docs/PLAYER_PROTOCOL.md.
プレイ可能な配送のシム側の試験（サーバ不要）。
"""
import json
import math
import os
import random
import re
import socket
import sys
import types

HIL = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HIL)

from delivery import player as P  # noqa: E402
from delivery.drone import TAKEOFF, CRUISE, ASCEND, DROP, DONE, A_HORIZ, A_VERT  # noqa: E402

FAILS = []


def check(name, cond, detail=""):
    print(("  PASS  " if cond else "  FAIL  ") + name + (" | " + detail if detail else ""))
    if not cond:
        FAILS.append(name)


class Clock(object):
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class FakeIn(object):
    """PlayerInput stand-in with settable sticks / pedals and edges."""

    def __init__(self):
        self.d = dict(P.DRONE_NEUTRAL)
        self.p = {"throttle": 0.0, "brake": 0.0, "steer": 0.0, "reverse": False}
        self.edges = set()
        self.ok = True

    def drone(self):
        return dict(self.d)

    def pod(self):
        return dict(self.p) if self.ok else dict(P.POD_NEUTRAL)

    def fresh(self):
        return self.ok

    def take(self, n):
        if n in self.edges:
            self.edges.discard(n)
            return True
        return False

    def clear_edges(self):
        self.edges.clear()

    def poll(self):
        pass


# ---------------------------------------------------------------- 1. input
print("1. PlayerInput / 入力")
clk = Clock()
inp = P.PlayerInput(port=0, clock=clk)
check("listens on a UDP port (non-blocking)", inp.sock is not None and inp.port > 0, str(inp.port))
check("PLAYER_PORT is 47800", P.PLAYER_PORT == 47800)
check("no packet yet: pod braked, drone hovers",
      inp.pod() == P.POD_NEUTRAL and inp.drone() == P.DRONE_NEUTRAL)
tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)


def send(**kw):
    pkt = {"v": 1, "seq": 1, "t": 0.0, "throttle": 0.0, "brake": 0.0, "steer": 0.0, "reverse": False,
           "climb": 0.0, "yaw": 0.0, "fwd": 0.0, "right": 0.0, "launch_n": 0, "drop_n": 0, "leave_n": 0}
    pkt.update(kw)
    tx.sendto(json.dumps(pkt).encode(), ("127.0.0.1", inp.port))


send(throttle=0.2, launch_n=3)
send(throttle=0.7, steer=-0.4, reverse=True, fwd=2.0, launch_n=3)    # latest wins, clamped / 最新・制限
tx.sendto(b"not json", ("127.0.0.1", inp.port))
import time as _time  # noqa: E402
_time.sleep(0.05)
inp.poll()
check("latest packet wins", inp.pod() == {"throttle": 0.7, "brake": 0.0, "steer": -0.4, "reverse": True},
      str(inp.pod()))
check("axes clamped to -1..1", inp.drone()["fwd"] == 1.0)
check("first packet only sets the counter baseline (no edge)", not inp.take("launch"))
send(launch_n=4, drop_n=0)
_time.sleep(0.05)
inp.poll()
check("counter +1 -> one launch edge", inp.take("launch") and not inp.take("launch"))
inp.feed({"launch_n": 7, "drop_n": 2}, now=clk.t)
check("several lost presses -> one edge each button", inp.take("launch") and inp.take("drop"))
inp.feed({"launch_n": 0, "drop_n": 0}, now=clk.t)
check("counter falls (window restart): no edge, new baseline", not inp.take("launch"))
inp.feed({"launch_n": 1, "leave_n": 0}, now=clk.t)
check("then counts again from the new baseline", inp.take("launch"))
inp.feed({"throttle": 0.9, "climb": 0.5, "leave_n": 1}, now=clk.t)
clk.t += 0.4
check("0.4 s old: still live", inp.fresh() and inp.pod()["throttle"] == 0.9)
clk.t += 0.2
check("0.6 s old: stale -> pod full brake, no throttle",
      not inp.fresh() and inp.pod() == P.POD_NEUTRAL)
check("stale -> drone hovers", inp.drone() == P.DRONE_NEUTRAL)
check("an edge survives staleness until taken", inp.take("leave"))
inp.feed({"throttle": float("nan"), "brake": 5}, now=clk.t)
check("NaN -> 0, brake capped at 1", inp.pod()["throttle"] == 0.0 and inp.pod()["brake"] == 1.0)
inp.feed({"drop_n": 9}, now=clk.t)
inp.clear_edges()
check("clear_edges forgets pending presses", not inp.take("drop"))
inp.close()
tx.close()

# ---------------------------------------------------------------- 2. mission motion
print("2. PlayerMission motion / ドローンの操縦")
DECK = (0.0, 0.0, 3.0)
DT = 0.05


def new_mission(yaw=0.0, drop=(30.0, 10.0, 0.0)):
    fi = FakeIn()
    return P.PlayerMission(DECK, drop, lambda: DECK, fi, yaw=yaw), fi


def run(m, secs):
    evs = []
    for _ in range(int(round(secs / DT))):
        evs += m.update(DT)
    return evs


m, fi = new_mission()
fi.d.update(fwd=1.0, climb=-1.0)        # ignored during take-off / 離陸中は無視
check("starts in TAKEOFF, loaded, not holding", m.state == TAKEOFF and m.loaded and not m.holding)
n = 0
while m.state == TAKEOFF and n < 200:
    m.update(DT)
    n += 1
check("auto take-off to 3 m above the deck, then CRUISE",
      m.state in (CRUISE, ASCEND) and abs(m.pos[2] - (DECK[2] + P.TAKEOFF_M)) < 0.1, "%s %s" % (m.state, m.pos))
check("sticks ignored during take-off (straight up, %.1f s)" % (n * DT),
      math.hypot(m.pos[0], m.pos[1]) < 1e-9, str(m.pos))
fi.d.update(fwd=0.0, climb=0.0)
run(m, 1.0)
fi.d["fwd"] = 1.0
x0 = m.pos[0]
v0 = math.hypot(m.v[0], m.v[1])
run(m, 1.0)
v1 = math.hypot(m.v[0], m.v[1])
check("forward stick: speeds up at A_HORIZ (3 m/s^2)", abs(v1 - v0 - A_HORIZ * 1.0) < 0.2, "%.2f -> %.2f" % (v0, v1))
run(m, 5.0)
check("caps at 12 m/s, along the heading (+x at yaw 0)",
      abs(m.v[0] - P.H_MAX) < 1e-6 and abs(m.v[1]) < 1e-6 and m.pos[0] > x0)
fi.d["fwd"] = 0.0
run(m, 1.0)
check("stick released: brakes at 2 x A_HORIZ", abs(m.v[0] - (P.H_MAX - 2 * A_HORIZ)) < 0.2, "%.2f" % m.v[0])
run(m, 3.0)
check("stops", m.speed() < 1e-6)

m, fi = new_mission(yaw=90.0)
run(m, 4.0)
fi.d["fwd"] = 1.0
run(m, 6.0)
check("yaw 90 (CARLA: facing +y): forward = +y", abs(m.v[1] - P.H_MAX) < 1e-6 and abs(m.v[0]) < 1e-6,
      str(m.v))
fi.d.update(fwd=0.0, right=1.0)
run(m, 10.0)
check("right stick at yaw 90: moves -x (CARLA right of +y)", abs(m.v[0] + P.H_MAX) < 1e-6 and abs(m.v[1]) < 1e-6,
      str(m.v))
fi.d.update(right=0.0, climb=1.0)
run(m, 0.5)
check("climb: vertical speed ramps at A_VERT, state ASCEND",
      abs(m.v[2] - A_VERT * 0.5) < 0.1 and m.state == ASCEND, "%.2f %s" % (m.v[2], m.state))
run(m, 3.0)
check("climb caps at 3 m/s", abs(m.v[2] - P.V_MAX) < 1e-6)
fi.d.update(climb=0.0, yaw=1.0)
y0 = m.yaw
run(m, 0.25)
check("yaw stick: rate ramps (180 deg/s^2)", abs(m.yaw_rate - 45.0) < 1.0, "%.1f" % m.yaw_rate)
run(m, 2.0)
check("yaw rate caps at 90 deg/s; heading() follows", abs(m.yaw_rate - P.YAW_RATE) < 1e-6
      and m.heading() == m.yaw and m.yaw != y0)
fi.d.update(yaw=0.0, climb=1.0)
run(m, 60.0)
check("ceiling: 120 m above the deck", m.pos[2] <= DECK[2] + P.CEILING_M + 1e-6
      and m.pos[2] > DECK[2] + P.CEILING_M - 0.5, "%.1f" % m.pos[2])


# ---------------------------------------------------------------- 3. drop + landing
print("3. drop and landing / 投下と着陸")


def fly_to(m, fi, target, secs=60.0, tol=0.5):
    """A simple autopilot on the sticks (yaw 0: fwd = +x, right = +y)."""
    for _ in range(int(secs / DT)):
        p = m.actual()
        e = [target[i] - p[i] for i in range(3)]
        fi.d.update(fwd=max(-1, min(1, 0.12 * e[0])), right=max(-1, min(1, 0.12 * e[1])),
                    climb=max(-1, min(1, 0.4 * e[2])))
        evs = m.update(DT)
        if evs:
            return evs
        if math.sqrt(sum(c * c for c in e)) < tol and m.speed() < 0.3:
            break
    fi.d.update(fwd=0.0, right=0.0, climb=0.0)
    return []


m, fi = new_mission()
run(m, 4.0)
fly_to(m, fi, (20.0, 10.0, 8.0))                      # 10 m short of the drop / 手前 10 m
fi.edges.add("drop")
evs = run(m, 0.2)
check("drop 10 m away: refused, no event, a message", evs == [] and m.loaded and m.state != DROP
      and "Too far" in m.message, m.message)
fly_to(m, fi, (30.0, 10.0, 20.0))
fi.edges.add("drop")
evs = run(m, 0.2)
check("drop 20 m above: refused (too high)", evs == [] and m.loaded and "Too high" in m.message, m.message)
fly_to(m, fi, (32.5, 11.0, 9.0))                      # 2.7 m off, 9 m up / 2.7 m・9 m
fi.edges.add("drop")
evs = run(m, 0.1)
check("drop within 4 m / below 15 m: DROP (hover while lowering)", m.state == DROP and evs == [])
drop_xy = m.drops[0]
fi.d["fwd"] = 1.0                                     # sticks ignored while lowering / 降下中は無視
evs = run(m, m.hover_s + 0.2)
check("after hover_s: the AI drones' ('delivered', 0)", evs == [("delivered", 0)], str(evs))
check("parcel left under the drone (drops[0] = drone xy, ground z)",
      math.hypot(drop_xy[0] - 32.5, drop_xy[1] - 11.0) < 0.5 and drop_xy[2] == 0.0, str(drop_xy))
check("no longer loaded; held position while lowering",
      not m.loaded and math.hypot(m.pos[0] - 32.5, m.pos[1] - 11.0) < 1.0)
fi.d["fwd"] = 0.0
fly_to(m, fi, (0.6, 0.4, 7.0))
fi.d.update(climb=-0.4)                              # 1.2 m/s down / 毎秒 1.2 m
evs = []
for _ in range(200):
    evs += m.update(DT)
    if evs:
        break
check("coming down slowly over the deck: snaps on, ('landed', None)",
      evs == [("landed", None)] and m.done and m.pos == DECK, "%s %s" % (evs, m.pos))

m, fi = new_mission()
run(m, 4.0)
fly_to(m, fi, (25.0, 0.0, 4.0))
m.v = [-8.0, 0.0, 0.0]                               # racing past the deck / 高速で通過
fi.d.update(fwd=-1.0)
evs = run(m, 4.0)
check("passing the deck fast: no landing", ("landed", None) not in evs and not m.done)
m, fi = new_mission()
run(m, 4.0)
fly_to(m, fi, (0.5, 0.0, 7.0))
fi.d.update(climb=-1.0)                              # 3 m/s down: too fast / 速すぎる
evs = run(m, 2.0)
check("dropping onto the deck at 3 m/s: no landing", evs == [] and not m.done)
m2, fi2 = new_mission()
m2.drift = (1.0, 0.0)
check("checks use the drifted position", m2.actual() == (1.0, 0.0, 3.0))


# ---------------------------------------------------------------- 4. DroneUnit
print("4. DroneUnit flies a PlayerMission / 実機ユニットでの飛行")
import carla  # noqa: E402,F401
from delivery import backends  # noqa: E402
from delivery.battery import BatteryModel  # noqa: E402


class Dbg(object):
    def __getattr__(self, name):
        return lambda *a, **k: None


class Lib(object):
    def filter(self, b):
        return []

    def find(self, b):
        return None


class World(object):
    debug = Dbg()

    def get_blueprint_library(self):
        return Lib()

    def cast_ray(self, a, b):
        return []


class VanStub(object):
    def __init__(self):
        self.car = types.SimpleNamespace(get_transform=lambda: types.SimpleNamespace(
            rotation=types.SimpleNamespace(yaw=0.0)))

    def unit_pos(self, u):
        return DECK


def unit():
    return backends.DroneUnit(1, World(), None, random.Random(1), BatteryModel(),
                              backends.Hazards(random=False), model=False)


order = types.SimpleNamespace(id=42, drop=(30.0, 10.0, 0.0))
u = unit()
fi = FakeIn()
pm = P.PlayerMission(DECK, (30.0, 10.0, 0.0), lambda: DECK, fi)
u.start_mission(VanStub(), order, (30.0, 10.0, 0.0), 30.0, DECK, 30.0, flight=pm)
check("start_mission(flight=...) uses the player's flight", u.flight is pm and u.status == backends.DELIVERING)
got = []
t = 0.0
for k in range(80):
    t += DT
    got += u.update(t, DT, (0.0, 0.0) if k < 40 else (6.0, 0.0))     # a gust / 突風
check("wind drift handed to the flight (f.drift)", abs(pm.drift[0]) > 1e-4, str(pm.drift))
check("unit position = flight + drift", abs(u.pos[0] - (pm.pos[0] + pm.drift[0])) < 1e-9)
lvl0 = u.battery.level
check("battery drains while flying", lvl0 < 100.0, "%.2f" % lvl0)
u2 = unit()
fi2 = FakeIn()
pm2 = P.PlayerMission(DECK, (30.0, 10.0, 0.0), lambda: DECK, fi2)
u2.start_mission(VanStub(), order, (30.0, 10.0, 0.0), 30.0, DECK, 30.0, flight=pm2)
for _ in range(80):
    u2.update(0.0, DT, (0.0, 0.0))
evs = []
for _ in range(1200):
    p = pm2.actual()
    tgt = (31.0, 10.0, 8.0) if pm2.loaded else (0.0, 0.0, 4.0)
    if not pm2.loaded and math.hypot(p[0], p[1]) < 0.5:
        tgt = (0.0, 0.0, 3.5)
    e = [tgt[i] - p[i] for i in range(3)]
    fi2.d.update(fwd=max(-1, min(1, 0.12 * e[0])), right=max(-1, min(1, 0.12 * e[1])),
                 climb=max(-1, min(1, 0.4 * e[2])))
    if pm2.loaded and pm2.state != DROP and math.hypot(e[0], e[1]) < 1.0 and pm2.speed() < 0.5:
        fi2.edges.add("drop")
    evs += [ev for ev in u2.update(0.0, DT, (0.0, 0.0))]
    if ("trip_done", order) in evs:
        break
check("DroneUnit: delivered -> ('delivered', order), as for AI drones", ("delivered", order) in evs, str(evs))
check("DroneUnit: landing -> ('trip_done', order) and docked", ("trip_done", order) in evs
      and u2.status == backends.DOCKED, "%s %s" % (evs, u2.status))
u3 = unit()
pm3 = P.PlayerMission(DECK, (30.0, 10.0, 0.0), lambda: DECK, FakeIn())
u3.start_mission(VanStub(), order, (30.0, 10.0, 0.0), 30.0, DECK, 30.0, flight=pm3)
u3.battery.level = 0.02
evs = []
for _ in range(40):
    evs += u3.update(0.0, DT, (0.0, 0.0))
check("empty battery -> ('crashed', 'battery_depleted')", ("crashed", "battery_depleted") in evs, str(evs))
check("...and the drone falls", u3.status in (backends.FALLING, backends.CRASHED) and u3.flight is None)


# ---------------------------------------------------------------- 5. Van.step
print("5. Van.step with a player / プレイヤーのポッド")
import delivery_sim as ds  # noqa: E402

check("--player-pod defaults to 0 (off)", ds.parse_args(["--map", ""]).player_pod == 0)
check("--player-pod 1 accepted", ds.parse_args(["--map", "", "--player-pod", "1"]).player_pod == 1)
import contextlib  # noqa: E402
import io  # noqa: E402
try:
    with contextlib.redirect_stderr(io.StringIO()):
        ds.parse_args(["--map", "", "--vans", "1", "--player-pod", "2"])
    check("--player-pod > --vans refused", False)
except SystemExit:
    check("--player-pod > --vans refused", True)


class Vel(object):
    def __init__(self, x=0.0):
        self.x, self.y, self.z = x, 0.0, 0.0

    def length(self):
        return abs(self.x)


calls = {"agent": 0, "guard": 0, "rules": 0, "arrive": 0}
sent = []
car_state = {"x": 0.0, "v": 0.0}
stop = types.SimpleNamespace(kind="drone", location=(3.0, 0.0, 0.0), orders=[], batch=1)


def agent_run():
    calls["agent"] += 1
    return types.SimpleNamespace(throttle=0.5, brake=0.0, steer=0.0, hand_brake=False)


fi = FakeIn()
pp = P.PlayerPod(fi)
van = types.SimpleNamespace(
    lmp=False, dropped=[], state=ds.DRIVING, stops=[stop], vid=1, timer=0.0,
    energy=types.SimpleNamespace(level=90.0), pem=types.SimpleNamespace(critical=5.0),
    args=types.SimpleNamespace(arrive_radius=8.0, speed=30.0),
    agent=types.SimpleNamespace(done=lambda: True, run_step=agent_run),
    car=types.SimpleNamespace(id=7, apply_control=sent.append,
                              get_velocity=lambda: Vel(car_state["v"]),
                              get_location=lambda: types.SimpleNamespace(x=car_state["x"], y=0.0, z=0.0)),
    car_pos=lambda: (car_state["x"], 0.0, 0.0), energy_step=lambda t, dt: None,
    guard=lambda t, dt, c: calls.__setitem__("guard", calls["guard"] + 1),
    rules=types.SimpleNamespace(apply=lambda *a: calls.__setitem__("rules", calls["rules"] + 1)),
    arrive=lambda t: calls.__setitem__("arrive", calls["arrive"] + 1),
    log=lambda *a, **k: None, hold=lambda: sent.append("hold"), player=pp,
    pending=[], delivered=[], pod=None)
fi.p.update(throttle=0.6, brake=0.0, steer=0.25, reverse=False)
car_state["v"] = 5.0
ds.Van.step(van, 1.0, DT)
c = sent[-1]
check("DRIVING: the player's pedals reach apply_control, steering turns the same way but is "
      "rate-limited / speed-limited (never more than the stick)",
      abs(c.throttle - 0.6) < 1e-6 and c.brake == 0.0 and 0.0 < c.steer <= 0.25
      and not c.hand_brake and not c.reverse, str(c))
check("agent.run_step, rules.apply and guard() never run for the player (and the near-stop / route-end "
      "arrive is not automatic)", calls == {"agent": 0, "guard": 0, "rules": 0, "arrive": 0}, str(calls))
check("guide route planned to the stop (2 m spacing)", len(pp.route) >= 2
      and abs(math.dist(pp.route[0], pp.route[1]) - 2.0) < 1e-6, str(pp.route[:3]))
fi.p.update(throttle=0.0, brake=1.0, steer=0.0)
car_state["v"] = 0.2
t = 1.0
for _ in range(int(0.9 / DT)):
    t += DT
    ds.Van.step(van, t, DT)
check("brake held 0.9 s at the stop: not parked yet", calls["arrive"] == 0)
for _ in range(4):
    t += DT
    ds.Van.step(van, t, DT)
check("brake held 1 s within 5 m, < 0.5 m/s: arrive() (hold + jacks via the stages)", calls["arrive"] == 1)
calls["arrive"] = 0
car_state["x"] = -3.0                                 # 6 m from the stop / 6 m 手前
for _ in range(40):
    t += DT
    ds.Van.step(van, t, DT)
check("6 m away: never parks", calls["arrive"] == 0)
car_state["x"] = 0.0
fi.ok = False
for _ in range(40):
    t += DT
    ds.Van.step(van, t, DT)
check("stale input: full brake applied, but no parking from it",
      calls["arrive"] == 0 and sent[-1].brake == 1.0 and sent[-1].throttle == 0.0)
fi.ok = True
# the leave gate / 出発の合図
van.state, van.timer = ds.JACKS_UP, 0.0
van.pod = types.SimpleNamespace(pose=lambda **k: None, jacks_u=1.0)
van.args.jack_s = 2.0
van._next_stage = lambda t: setattr(van, "state", "left")
fi.p.update(throttle=0.0, brake=0.0)
for _ in range(20):
    t += DT
    ds.Van.step(van, t, DT)
check("work done: the jacks wait for the player (press_leave)", van.state == ds.JACKS_UP and van.timer == 0.0
      and pp.awaiting == "leave" and pp.state(van, t)["hint"] == "press_leave")
fi.edges.add("leave")
for _ in range(60):
    t += DT
    ds.Van.step(van, t, DT)
check("leave pressed: jacks up, then the next stage", van.state == "left")
van.state, van.timer = ds.JACKS_UP, 0.0
fi.p["throttle"] = 0.8
for _ in range(60):
    t += DT
    ds.Van.step(van, t, DT)
check("throttle after the work also leaves", van.state == "left")


# ---------------------------------------------------------------- 6. LastMile pod drone stop
print("6. LastMile pod with a player / LastMile ポッド")
from delivery import lmp_rig as R  # noqa: E402
from delivery.lmp_van import LmpVanMixin  # noqa: E402
from delivery.battery import Battery, PodEnergyModel  # noqa: E402
from delivery.planning import DRONE, FACE_TO_FACE  # noqa: E402


class Unit(object):
    def __init__(self, uid, level):
        self.id, self.battery, self.status, self.van, self.note = uid, Battery(level), "docked", None, ""
        self.flight, self.parcel, self.pos, self.order = None, False, (0, 0, 0), None
        self.h_speed = self.v_speed = 10.0
        self.hover_s, self.yaw, self.body = 4.0, 0.0, None

    def dock_into(self, van):
        self.van, self.status, self.flight = van, "docked", None

    def _hang(self):
        self.parcel = True

    def start_mission(self, van, order, hover, z, meet, meet_z, flight=None):
        self.status, self.flight, self.order = "delivering", flight, order


class Pod(object):
    def __init__(self):
        self.mech, self.pad = R.Mech(), (0.0, 0.0, 3.2)

    def slot_location(self, slot, lift=R.LIFT_MIN):
        return R.H((R.SLOTS[slot], R.slot_top(slot, lift), R.DRONE_Z))

    def apply(self, mech=None, drones=None):
        self.mech = mech or self.mech

    def _world(self, p):
        return types.SimpleNamespace(x=p[0], y=p[1], z=p[2])


class LVan(LmpVanMixin):
    def __init__(self, units, stops, player):
        self.pod, self.drone, self.incoming, self.vid = Pod(), None, None, 1
        self.args = types.SimpleNamespace(lmp_speed=1.0, drone_wait_max=600.0, max_charge_wait=30.0,
                                          drone_speed=12.0, climb_speed=4.0, hover_s=4.0, meet_hold_s=90.0)
        self.energy = Battery(80.0)
        self.sky = types.SimpleNamespace(
            bm=BatteryModel(), check=types.SimpleNamespace(flight_z=lambda a, b: 30.0),
            drones=types.SimpleNamespace(grounded=False, pod_draw=PodEnergyModel().drone_ratio,
                                         _wind=0.0, plan_wind=lambda: 3.0, request=lambda v, n: None,
                                         send_to_station=lambda u, t: False))
        self.lmp_init()
        self.events, self.stages_done, self.finished, self._said = [], 0, [], set()
        self.dock, self.state = (0, 0, 0), "lmp_drone"
        self.stops = stops
        self.pending = [o for s in stops for o in s.orders]
        self.delivered = []
        self.player = player
        self.car = types.SimpleNamespace(id=9, get_transform=lambda: types.SimpleNamespace(
            rotation=types.SimpleNamespace(yaw=0.0)), get_velocity=lambda: Vel(0.0),
            get_location=lambda: types.SimpleNamespace(x=0.0, y=0.0, z=0.0))
        for un in units:
            self.accept_drone(un)

    def log(self, t, event, *a, **k):
        self.events.append((round(t, 1), event))

    def hold(self):
        pass

    def roof(self):
        return (0.0, 0.0, 3.2)

    def car_pos(self):
        return (0.0, 0.0, 0.0)

    def _world(self, p):
        return tuple(p) if not hasattr(p, "x") else (p.x, p.y, p.z)

    def trip_plan(self, order):
        return ((order.id * 50.0, 30.0, 0.0), 30.0, 0.0)

    def _end_drone_work(self, t):
        pass

    def _next_stage(self, t):
        self.stages_done += 1

    def _say(self, t, key, event, **kw):
        self.events.append((round(t, 1), event))

    def fail_order(self, t, order, reason):
        self.events.append((round(t, 1), "failed:" + reason))

    def finish_order(self, t, order, pos):
        self.finished.append(order)
        self.pending.remove(order)
        self.delivered.append(order)

    def on_drone_event(self, t, un, kind, data):
        # delivery_sim.Van.on_drone_event's order: player hook, then the LMP branch / 同じ順序
        self.player.on_drone_event(self, t, un, kind, data)
        if kind == "delivered":
            self.finish_order(t, data, data.drop)
        elif kind == "trip_done":
            self.in_air.pop(un, None)
            self.lmp_on_drone_event(t, un, kind)
        elif kind == "crashed":
            order = self.in_air.pop(un, None)
            if order is not None and order in self.pending:
                self.fail_order(t, order, data)
            self.lmp_on_drone_event(t, un, kind)
            self.release_drone(un)


def stop_of(kind, x, orders):
    return types.SimpleNamespace(kind=kind, location=(x, 0.0, 0.0), orders=orders,
                                 drone_order=orders if kind == DRONE else None, batch=1)


O = [types.SimpleNamespace(id=i, batch=1, drop=(i * 50.0, 30.0, 0.0)) for i in range(1, 4)]
us = [Unit(i + 1, lvl) for i, lvl in enumerate((95, 90, 85, 80))]
fi = FakeIn()
pl = P.PlayerPod(fi)
lv = LVan(us, [stop_of(DRONE, 0.0, [O[0], O[1]]), stop_of(FACE_TO_FACE, 300.0, [O[2]])], pl)
t = 0.0
lv.lmp_begin_drone(t)


def lmp_run(secs, until=None):
    global t
    for _ in range(int(secs / 0.1)):
        t += 0.1
        pl.tick(lv, t, 0.1)
        lv.lmp_tick(t, 0.1)
        lv.lmp_drone_work(t, 0.1)
        if until and until():
            return True
    return False


lmp_run(60.0)
out = [un for un in us if un.status == "delivering"]
check("drone stop: nothing launches without the button", out == [] and lv.loaded is not None
      and pl.awaiting == "launch", "loaded %s awaiting %s" % (lv.loaded, pl.awaiting))
check("state: parked / press_launch, drop and deck published",
      pl.state(lv, t)["hint"] == "press_launch" and pl.state(lv, t)["drop"] is not None
      and pl.state(lv, t)["deck"] == [0.0, 0.0, 3.2], str(pl.state(lv, t)))
fi.edges.add("launch")
lmp_run(0.2)
out = [un for un in us if un.status == "delivering"]
check("launch pressed: exactly one drone, flown by a PlayerMission",
      len(out) == 1 and isinstance(out[0].flight, P.PlayerMission) and pl.drone is out[0])
first = out[0]
check("its drop point is the order's hover point", first.flight.drop_point == (50.0, 30.0, 0.0),
      str(first.flight.drop_point))
check("the lift stays up for the landing", lv.anim.lift_up())
fi.edges.add("launch")
lmp_run(30.0)
check("one at a time: no second launch while the player's drone is out",
      len([un for un in us if un.status == "delivering"]) == 1)
check("state: control drone / drone_out / fly_to_drop", pl.state(lv, t)["control"] == "drone"
      and pl.state(lv, t)["stage"] == "drone_out" and pl.state(lv, t)["hint"] == "fly_to_drop")
lv.on_drone_event(t, first, "delivered", first.order)
first.flight.has_parcel = False
lv.on_drone_event(t, first, "trip_done", first.order)
check("landed: control back to the pod, drone docked, job phase receive",
      pl.drone is None and first.status == "docked" and lv._job["phase"] == "receive")
ok = lmp_run(120.0, until=lambda: lv.loaded is not None and lv.anim.lift_up() and pl.awaiting == "launch")
check("drone stowed, next drone loaded and raised: waits for the next press", ok
      and len([un for un in us if un.status == "delivering"]) == 0, "loaded %s" % (lv.loaded,))
fi.edges.add("launch")
lmp_run(0.2)
second = [un for un in us if un.status == "delivering"]
check("second press: the next parcel flies (one drone)", len(second) == 1 and second[0].order is O[1])
# brought back with the parcel / 荷物を持ち帰り
lv.on_drone_event(t, second[0], "trip_done", second[0].order)
check("landed with the parcel: the order goes back to be flown again",
      O[1] in lv.pending and O[1].id not in lv.launched and O[1] in lv.hub_orders(lv.stops[0]))
ok = lmp_run(120.0, until=lambda: lv.loaded is not None and lv.anim.lift_up() and pl.awaiting == "launch")
check("...reloaded and ready for another press", ok and lv.loaded[1] is O[1])
fi.edges.add("launch")
lmp_run(0.2)
third = [un for un in us if un.status == "delivering"][0]
lv.on_drone_event(t, third, "crashed", "battery_depleted")
check("crash: control back to the pod, order failed, job phase receive",
      pl.drone is None and lv._job["phase"] == "receive" and (round(t, 1), "failed:battery_depleted") in lv.events)
done = lmp_run(120.0, until=lambda: lv.stages_done == 1)
check("no orders left: roof shut and the stop's work ends (then the leave gate)", done and lv._job is None)
# locker stop / ロッカー
lv.stops.pop(0)
lv.state = "lmp_direct"
lv.boxes = None
lv.lmp_begin_direct(t)
for _ in range(100):
    t += 0.1
    pl.tick(lv, t, 0.1)
    lv.lmp_tick(t, 0.1)
    lv.lmp_direct_work(t, 0.1)
check("locker stop: waits for the button (press_locker)", lv._job["phase"] == "settle"
      and pl.state(lv, t)["hint"] == "press_locker", str(lv._job))
fi.edges.add("launch")
for _ in range(400):
    t += 0.1
    pl.tick(lv, t, 0.1)
    lv.lmp_tick(t, 0.1)
    if lv._job is None:
        break
    lv.lmp_direct_work(t, 0.1)
check("pressed: the existing locker sequence runs and hands the parcel over",
      O[2] in lv.finished and lv.stages_done == 2, "finished %s" % [o.id for o in lv.finished])


# ---------------------------------------------------------------- 7. state block vs protocol
print("7. state.json player block vs docs/PLAYER_PROTOCOL.md / プロトコルとの一致")
doc = open(os.path.join(HIL, "docs", "PLAYER_PROTOCOL.md"), encoding="utf-8").read()
block = doc[doc.index('"player": {'):]
block = block[:block.index("```")]
doc_keys = set(re.findall(r'"(\w+)":', block)) - {"player"}
stages = set(re.findall(r'"(\w+)"', re.search(r'"stage":([^\n]*)', block).group(1)))
hints = set(re.findall(r'"(\w+)"', block[block.index('"hint":'):block.index('"route":')])) - {"hint"}
lv2 = LVan([Unit(9, 90)], [stop_of(DRONE, 0.0, [O[0]])], P.PlayerPod(FakeIn()))
lv2.player.route = P.resample([(0, 0, 0), (400, 0, 0)])
lv2.state = "driving"
st = lv2.player.state(lv2, 0.0)
un = Unit(5, 77)
un.flight = P.PlayerMission((0, 0, 3), (10, 0, 0), lambda: (0, 0, 3.2), FakeIn())
un.order, un.pos, un.motion = O[0], (1.0, 2.0, 13.0), types.SimpleNamespace(pitch=-3.0, roll=1.0)
lv2.player.drone = un
lv2.state = "lmp_drone"
st2 = lv2.player.state(lv2, 0.0)
keys = set(st) | set(st2["drone"])
check("every key of the protocol is published, nothing else", keys == doc_keys,
      "missing %s extra %s" % (sorted(doc_keys - keys), sorted(keys - doc_keys)))
check("JSON-serialisable", bool(json.dumps(st)) and bool(json.dumps(st2)))
check("route: next ~300 m at 2 m spacing while driving", len(st["route"]) == 151
      and abs(st["route"][1][0] - st["route"][0][0] - 2.0) < 1e-6, str(len(st["route"])))
check("driving: stage/hint from the protocol's lists", st["stage"] in stages and st["hint"] in hints
      and st["control"] == "pod" and st["stop_kind"] == "drone" and st["drone"] is None)
check("drone out: control drone, drone block filled",
      st2["control"] == "drone" and st2["stage"] == "drone_out" and st2["hint"] in hints
      and st2["drone"]["alt"] == 13.0 and st2["drone"]["battery"] == 0.77 and st2["drone"]["loaded"] is True
      and st2["drop"] == [10.0, 0.0, 0.0] and st2["deck"] == [0.0, 0.0, 3.2], str(st2))
allowed_stage, allowed_hint = set(), set()
for s_name in ("idle", "waiting_charger", "stranded", "docking", "stopping", "jacks_down", "lmp_direct",
               "ev_charging", "jacks_up", "yard_in"):
    lv2.player.drone = None
    lv2.state = s_name
    s = lv2.player.state(lv2, 0.0)
    allowed_stage.add(s["stage"])
    allowed_hint.add(s["hint"])
check("every stage is one of the protocol's", allowed_stage <= stages, str(allowed_stage - stages))
check("every hint is one of the protocol's or null", allowed_hint <= hints | {None}, str(allowed_hint))
check("the protocol documents the null hint", "`null`" in doc and "PROMPTS.get(hint)" in doc)
check("resample keeps both ends", P.resample([(0, 0, 0), (3, 0, 0)]) == [(0, 0, 0), (2, 0, 0), (3, 0, 0)])

print("\n%d failure(s)" % len(FAILS) + (": " + ", ".join(FAILS) if FAILS else ""))
sys.exit(1 if FAILS else 0)

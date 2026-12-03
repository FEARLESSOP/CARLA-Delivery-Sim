"""Paper 1 CARLA bridge, practice side (rl_delivery/paper1/snapshot.py), without CARLA:
a practice day is turned into snapshots at every recovery decision, rebuilt by the
bridge, and B0 / B2 must choose the same as in the original world; B4 and B5 must
answer from a rebuilt snapshot. / CARLA なしでブリッジの練習世界側を確認する。

  ../../carla-venv/bin/python tests/test_paper1_bridge.py
"""
import math
import os
import sys
import time
import warnings

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
warnings.filterwarnings("ignore")

from rl_delivery import env_fleet as F                       # noqa: E402
from rl_delivery.paper1 import world as W1                   # noqa: E402
from rl_delivery.paper1.evaluate import hover_rule           # noqa: E402
from rl_delivery.paper1.methods import make_method           # noqa: E402
from rl_delivery.paper1.snapshot import SnapshotPlanner, checkpoint_for   # noqa: E402


def snapshot_from_world(w, d):
    """What the CARLA side would send, read from a practice world. / 練習世界からスナップショット"""
    pod = w.pods[0]
    near_st = lambda xy: min(range(len(w.stations)), key=lambda i: math.dist(w.stations[i]["xy"], xy))
    drones = []
    for o in w.drones:
        s = {"key": o["id"], "pos": [float(v) for v in o["pos"]], "batt": float(o["batt"])}
        if o is d:
            s["state"] = "dropped"
        elif o["state"] == F.DOCKED:
            s["state"] = "docked"
        elif o["state"] == F.FLY and o.get("task") == "deliver":
            s.update(state="deliver", target=[float(v) for v in o["leg"][3]], pos=[float(v) for v in w._draw_pos(o)])
        elif o["state"] == F.FLY and o.get("task") in ("meet", "return"):
            s.update(state="return", pos=[float(v) for v in w._draw_pos(o)])
        elif o["state"] == F.FLY and o.get("task") == "station":
            s.update(state="to_station", station=near_st(o["leg"][3]), pos=[float(v) for v in w._draw_pos(o)])
        elif o["state"] == F.HOVER:
            s["state"] = "hover"
        elif o["state"] in (W1.STN_CHARGE, W1.STN_QUEUE):
            s.update(state="charging" if o["state"] == W1.STN_CHARGE else "queue", station=o["station"])
        else:
            s["state"] = "down"
        drones.append(s)
    nxt = w._next_stop(pod)
    return {"t": w.t, "wind": list(w.wind_hist),
            "pod": {"pos": [float(v) for v in pod["pos"]], "batt": float(pod["batt"]),
                    "driving_to": [float(v) for v in w.xy[pod["drive"]["to"]]] if pod["drive"] else None,
                    "eta_s": pod["drive"]["t_left"] if pod["drive"] else None,
                    "meet": [float(v) for v in pod["meet"]] if pod["meet"] is not None else None,
                    "next_stop": [float(v) for v in w.xy[nxt]] if nxt is not None else None},
            "drones": drones,
            "orders": [{"xy": [float(v) for v in o["xy"]], "age_s": w.t - o["t0"], "kind": "pod" if o["kind"] == "f2f" else "drone"}
                       for o in w.orders.values() if o["state"] == "pod"]}


# ---- CARLA side with stand-in objects (delivery/paper1_bridge.py) / CARLA 側（代役オブジェクト）----
class _Obj(object):
    def __init__(self, **kw):
        self.__dict__.update(kw)


def _fake_pod():
    stops = [_Obj(kind="drone", location=(60.0, -300.0, 0.0)), _Obj(kind="face_to_face", location=(160.0, -260.0, 0.0)),
             _Obj(kind="drone", location=(250.0, -200.0, 0.0))]
    pads = [(489.0, -441.0, 1.0), (-122.0, -30.0, 1.0), (109.0, 59.0, 1.0)]
    station = _Obj(pads=pads, taken={})
    logs = []
    fleet = _Obj(station=station, grounded=False, charge_trips=0, plan_wind=lambda: 3.0,
                 cruise_z=lambda a, b: 40.0, _free_pad=lambda near: min(
                     (i for i in range(len(pads)) if i not in station.taken),
                     key=lambda i: math.dist(pads[i][:2], near[:2]), default=None),
                 bm=_Obj(transfer_cost=lambda a, b, z, h, v, w: 0.02 * math.dist(a[:2], b[:2])),
                 log=lambda *a, **k: logs.append(("fleet",) + a))
    sky = _Obj(drones=fleet, check=_Obj(flight_z=lambda a, b: 40.0))
    van = _Obj(vid=1, lmp=True, state="drone_out", stops=stops, meets={}, lmp_units=[], launched=set(),
               pending=[_Obj(id=7, kind="drone", drop=(90.0, -350.0, 0.0), created_t=100.0)],
               energy=_Obj(level=70.0), sky=sky, fleet=_Obj(zones=None), released=[],
               car_pos=lambda: (60.0, -300.0, 0.0), log=lambda *a, **k: logs.append(("van",) + a))
    van.release_drone = lambda u: van.released.append(u)

    def unit(i, status, fstate, pos, batt):
        u = _Obj(id=i, van=van, status=status, flight=_Obj(state=fstate, meet=stops[0].location, meet_z=40.0),
                 battery=_Obj(level=batt), pos=pos, h_speed=12.0, v_speed=4.0, order=None, pad_target=None)
        u.world_pos = lambda u=u: u.pos

        def start_transfer(fn, z, u=u):
            u.status, u.van, u.target = "to_station", None, fn()
        u.start_transfer = start_transfer
        return u
    us = [unit(1, "delivering", "ascend", (90.0, -350.0, 30.0), 64.0), unit(2, "docked", None, (60.0, -300.0, 2.0), 90.0),
          unit(3, "delivering", "cruise", (40.0, -250.0, 40.0), 75.0), unit(4, "docked", None, (60.0, -300.0, 2.0), 55.0)]
    us[2].order = _Obj(drop=(10.0, -200.0, 0.0))
    van.lmp_units = us
    van.meets = {id(stops[0]): {"stop": stops[0], "units": [us[0], us[2]]}}
    return van, us, logs


def carla_side():
    from delivery.paper1_bridge import Paper1RecoveryBridge
    fails = 0
    br = Paper1RecoveryBridge("B0", 0, log=lambda *a: None)
    try:
        van, us, logs = _fake_pod()
        snap = br.snapshot(us[0], van, 900.0, (3.0, 4.0))
        st = [d["state"] for d in snap["drones"]]
        ok = st == ["dropped", "docked", "deliver", "docked"] and snap["pod"]["next_stop"] == [160.0, -260.0] \
            and len(snap["orders"]) == 1 and abs(snap["wind"][0] - 5.0) < 1e-9
        fails += not ok
        print("CARLA snapshot (states, next stop, orders, wind): %s" % ("OK" if ok else "FAIL %s" % snap))
        job = br.on_drop(us[0], 900.0, (3.0, 4.0))
        t0 = time.time()
        while not job["future"].done() and time.time() - t0 < 120:
            time.sleep(0.2)
        done = br.poll(us[0], job, 901.0)
        ok = done and br.history and br.history[-1]["choice"] in ("pod", "pod_next", "station")
        fails += not ok
        print("worker process answers (B0): %s -> %s, applied %s (%.1f s incl. start-up)" % (
            "OK" if ok else "FAIL", br.history[-1]["choice"] if br.history else None,
            br.history[-1].get("applied") if br.history else None, time.time() - t0))
        # each choice carried out on a fresh pod / 各選択の実行
        van, us, logs = _fake_pod()
        br.apply(us[0], {"van": van, "t": 900.0}, {"kind": "pod_next", "xy": [160.0, -260.0]}, 901.0)
        moved = us[0] in van.meets[id(van.stops[1])]["units"] and us[0] not in van.meets[id(van.stops[0])]["units"]
        ok = tuple(us[0].flight.meet) == van.stops[1].location and moved
        fails += not ok
        print("next stop: meeting point and the pod's receive list moved: %s" % ("OK" if ok else "FAIL"))
        van, us, logs = _fake_pod()
        br.apply(us[0], {"van": van, "t": 900.0}, {"kind": "station", "station": 2, "xy": [109.0, 59.0]}, 901.0)
        ok = us[0].status == "to_station" and us[0].pad_target == 2 \
            and van.sky.drones.station.taken.get(2) == 1 and us[0] in van.released \
            and all(us[0] not in m["units"] for m in van.meets.values())
        fails += not ok
        print("charger: pad reserved, drone released, pod no longer waits: %s" % ("OK" if ok else "FAIL"))
        van, us, logs = _fake_pod()
        us[0].battery.level = 6.0
        n = br.counts["skipped"]
        br.apply(us[0], {"van": van, "t": 900.0}, {"kind": "station", "station": 0, "xy": [489.0, -441.0]}, 901.0)
        us[0].flight.state = "land"
        br.apply(us[0], {"van": van, "t": 900.0}, {"kind": "pod_next", "xy": [160.0, -260.0]}, 901.0)
        ok = br.counts["skipped"] == n + 2 and us[0].pad_target is None and tuple(us[0].flight.meet) == van.stops[0].location
        fails += not ok
        print("unreachable / too-late answers are skipped: %s" % ("OK" if ok else "FAIL"))
    finally:
        br.close()
    fails += two_stage()
    fails += scheduler_side()
    return fails


def scheduler_side():
    """B4FS (fleet-aware scheduling): the snapshot lists the pod's real upcoming stops, "pod_next2" moves
    the drone to the stop after next, and drones flying back to the same stop move with it (baselines
    move only the deciding drone). / 艦隊考慮の回収計画：予定停車地、次の次への移動、合流群の一括移動"""
    from delivery.paper1_bridge import Paper1RecoveryBridge
    fails = 0
    br = Paper1RecoveryBridge("B4FS", 0, log=lambda *a: None)
    b0 = Paper1RecoveryBridge("B0", 0, log=lambda *a: None)
    try:
        van, us, logs = _fake_pod()
        snap = br.snapshot(us[0], van, 900.0, (3.0, 4.0))
        ok = snap["pod"]["next_stops"] == [[160.0, -260.0], [250.0, -200.0]]
        fails += not ok
        print("scheduler snapshot: the pod's next two stops: %s" % ("OK" if ok else "FAIL %s" % snap["pod"]))
        van, us, logs = _fake_pod()
        us[2].flight.state = "to_meet"                  # also flying back to stop 0 / 同じ地点へ帰還中
        br.apply(us[0], {"van": van, "t": 900.0}, {"kind": "pod_next2", "xy": [250.0, -200.0]}, 901.0)
        grp = van.meets[id(van.stops[2])]["units"]
        ok = (tuple(us[0].flight.meet) == van.stops[2].location and us[0] in grp and us[2] in grp
              and not van.meets[id(van.stops[0])]["units"] and br.counts["pod_next2"] == 1
              and br.counts["group_moved"] == 1)
        fails += not ok
        print("stop after next + the meeting group moves with it: %s" % ("OK" if ok else "FAIL %s" % br.counts))
        van, us, logs = _fake_pod()
        us[2].flight.state = "to_meet"
        b0.apply(us[0], {"van": van, "t": 900.0}, {"kind": "pod_next", "xy": [160.0, -260.0]}, 901.0)
        ok = us[2] in van.meets[id(van.stops[0])]["units"] and us[0] in van.meets[id(van.stops[1])]["units"]
        fails += not ok
        print("baselines move only the deciding drone: %s" % ("OK" if ok else "FAIL"))
    finally:
        br.close()
        b0.close()
    return fails


def two_stage():
    """B4F: when the rollout answer is late, the base policy's (B3) answer is used after STAGE_S.
    B4F：ロールアウトの答えが遅いとき STAGE_S 後に B3 の答えを使う。"""
    from concurrent.futures import Future
    from delivery.paper1_bridge import Paper1RecoveryBridge, STAGE_S
    fails = 0
    br = Paper1RecoveryBridge("B4F", 0, log=lambda *a: None)
    try:
        van, us, logs = _fake_pod()
        slow, quick = Future(), Future()
        quick.set_result({"kind": "pod", "xy": [60.0, -300.0]})
        job = {"future": slow, "quick": quick, "t": 900.0, "van": van, "snap": None}
        early = br.poll(us[0], job, 900.0 + STAGE_S / 2)
        late = br.poll(us[0], job, 900.0 + STAGE_S + 0.5)
        ok = (not early) and late and br.counts["base_used"] == 1 and br.history[-1]["applied"] \
            and br.history[-1]["stage"].startswith("base (B3)")
        fails += not ok
        print("two-stage answer: base used only after %.0f s: %s" % (STAGE_S, "OK" if ok else "FAIL %s" % br.history[-1:]))
        van, us, logs = _fake_pod()
        fast, quick = Future(), Future()
        fast.set_result({"kind": "pod_next", "xy": [160.0, -260.0]})
        quick.set_result({"kind": "pod", "xy": [60.0, -300.0]})
        done = br.poll(us[0], {"future": fast, "quick": quick, "t": 900.0, "van": van, "snap": None}, 902.0)
        ok = done and br.history[-1]["choice"] == "pod_next" and br.history[-1]["stage"] == "full"
        fails += not ok
        print("two-stage answer: an in-time rollout answer wins: %s" % ("OK" if ok else "FAIL"))
    finally:
        br.close()
    return fails


def calibrated():
    """CARLA calibration (2026-12-03): with snapshot "cal" a rollout method's copy follows the live plan (the drone
    launches left, the meeting stop with its work, landings arrive_s after arrival and land_s apart, road times
    x time_x); B0 / B2 / B3 rebuild the same world as before (no plan). / CARLA 較正の確認"""
    import json
    import tempfile
    from rl_delivery.paper1 import env as E
    from rl_delivery.paper1.rollout import clone_world
    import delivery.paper1_bridge as PB
    fails = 0
    cal = {"time_x": 1.5, "launch_s": 40.0, "stop_s": 22.0, "arrive_s": 35.0, "land_s": 21.0}
    pl = SnapshotPlanner("B5", 0, zone=1)
    w0 = pl.w
    nodes = w0.zone_nodes[w0.zone_id]
    start = w0.xy[nodes[0]]
    meet = max((w0.xy[n] for n in nodes), key=lambda xy: -abs(math.dist(xy, start) - 300.0))
    nxt = max((w0.xy[n] for n in nodes), key=lambda xy: -abs(math.dist(xy, meet) - 250.0) - abs(math.dist(xy, start) - 450.0))
    xy = lambda v: [float(v[0]), float(v[1])]
    snap = {"t": 900.0, "wind": [3.0],
            "pod": {"pos": xy(start), "batt": 80.0, "driving_to": None, "eta_s": None, "meet": xy(meet),
                    "next_stop": xy(nxt), "next_stops": [xy(nxt)], "rules": {"low": 30.0, "critical": 8.0},
                    "rate_per_h": 20.0, "pod_share": 0.4},
            "drones": [{"key": 1, "state": "dropped", "pos": xy(meet + 60.0), "batt": 85.0},
                       {"key": 2, "state": "docked", "pos": xy(start), "batt": 100.0},
                       {"key": 3, "state": "docked", "pos": xy(start), "batt": 100.0},
                       {"key": 4, "state": "docked", "pos": xy(start), "batt": 100.0}],
            "orders": [{"xy": xy(start + 120.0), "age_s": 60.0, "kind": "drone"},
                       {"xy": xy(start - 120.0), "age_s": 60.0, "kind": "drone"},
                       {"xy": xy(meet), "age_s": 300.0, "kind": "pod"}],
            "cal": cal}
    w, d = pl.build(snap)
    plan = w.pods[0]["plan"]
    ok = (w.cal is not None and plan is not None and plan["launch_left"] == 2 and w.land_s == 21.0
          and plan["orders"].get(0) and abs(w.sc.get("traffic", 1.0) - 1.5) < 1e-9)
    fails += not ok
    print("calibrated copy: live plan set (2 launches left, pod order at the meeting stop, x1.5 roads): %s"
          % ("OK" if ok else "FAIL"))
    eta = w._plan_eta(w.pods[0], w.pods[0]["meet_node"])
    env = E.Paper1RecoveryEnv(world="v2")
    c = clone_world(w, 7)
    cd = c.drones[d["id"]]
    env.world, env.cur, env._acc_not_ready = c, ("drone", cd, F.D_AFTER), 0.0
    c.recover(cd, ("pod", 0))
    env.cur = env._advance()
    while env.cur is not None and c.t < 900.0 + 1800.0 and not any(e[0] == cd["id"] for e in c.p1["ready_events"]):
        env.step(0)
    ev = [e for e in c.p1["ready_events"] if e[0] == cd["id"]]
    docked = ev[0][2] - 900.0 if ev else None
    delivered = c.k["delivered_f2f"] >= 1
    ok = docked is not None and docked >= 2 * cal["launch_s"] + cal["arrive_s"] and delivered and abs(docked - eta) <= 30.0
    fails += not ok
    print("calibrated copy: the pod launches, drives, delivers at the meeting stop; drone docked after %s s "
          "(plan forecast %.0f s): %s" % ("%.0f" % docked if docked is not None else "-", eta, "OK" if ok else "FAIL"))
    b0 = SnapshotPlanner("B0", 0, zone=1)
    wb, _db = b0.build(snap)
    ok = wb.cal is None and wb.pods[0]["plan"] is None and wb.land_s == F.LAND_S and wb.sc.get("traffic", 1.0) == 1.0
    fails += not ok
    print("B0 ignores the calibration (same world as before): %s" % ("OK" if ok else "FAIL"))
    old = PB.CAL_PATH
    try:
        with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False) as f:
            json.dump(dict(cal, n={}), f)
        PB.CAL_PATH = f.name
        ok = PB.load_cal("B4FS") == cal and PB.load_cal("B5") == cal and PB.load_cal("B2") is None
    finally:
        PB.CAL_PATH = old
        os.unlink(f.name)
    fails += not ok
    print("bridge: calibration only for the rollout methods: %s" % ("OK" if ok else "FAIL"))
    return fails


def main():
    fails = 0
    for name in ("B0", "B2"):
        ref = make_method(name, checkpoint_for(name, 0), world="v2")
        planner = SnapshotPlanner(name, 0, zone=1)
        w = W1.Paper1World(scenario="S2_rush_hour", world="v2", area=[1], zone=1)
        w.reset(seed=1003)
        same = n = 0
        while True:
            p = w.advance()
            if p is None or n >= 25:
                break
            if p[0] == "pod":
                w.pod_act(p[1], w.pod_rule(p[1]))
                continue
            d, kind = p[1], p[2]
            if kind == F.D_AFTER:
                opt, _ = ref.decide(w, d)
                want = ("pod" if opt[1] == 0 else "pod_next") if opt[0] == "pod" else "station"
                got = planner.decide(snapshot_from_world(w, d))
                same += (got["kind"] == want and (want != "station" or got["station"] == opt[1]))
                n += 1
                w.recover(d, opt)
            elif kind == F.D_HOVER:
                o = hover_rule(w, d)
                if o is None:
                    d["ask"] = None
                else:
                    w.recover(d, o, by_method=False)
            else:
                w.drone_act(d, kind, 1)
        ok = n >= 10 and same >= 0.8 * n
        fails += not ok
        print("%s: rebuilt snapshots choose like the original world %d/%d: %s" % (name, same, n, "OK" if ok else "FAIL"))
    # B4 / B5 answer from a rebuilt snapshot / B4・B5 が答える
    w = W1.Paper1World(scenario="S1_normal", world="v2", area=[1], zone=1)
    w.reset(seed=1001)
    snap = None
    while snap is None:
        p = w.advance()
        if p[0] == "pod":
            w.pod_act(p[1], w.pod_rule(p[1]))
        elif p[2] == F.D_AFTER:
            snap = snapshot_from_world(w, p[1])
        else:
            w.drone_act(p[1], p[2], 1)
    for name in ("B4", "B4F", "B4S", "B4FS", "B5"):
        t0 = time.time()
        a = SnapshotPlanner(name, 0, zone=1).decide(snap)
        ok = a["kind"] in ("pod", "pod_next", "pod_next2", "station") and len(a["xy"]) == 2
        fails += not ok
        print("%s answers from a snapshot: %s -> %s (%.1f s)" % (name, "OK" if ok else "FAIL", a["kind"], time.time() - t0))
    fails += carla_side()
    fails += calibrated()
    print("ALL PAPER 1 BRIDGE TESTS PASSED" if not fails else "%d FAILED" % fails)
    return fails


if __name__ == "__main__":
    sys.exit(1 if main() else 0)

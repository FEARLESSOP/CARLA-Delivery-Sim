#!/usr/bin/env python3
"""Playable delivery, the player's side (play_delivery.py, launch_options
play_mode, run_pipeline --play-delivery, keybinds delivery scope). No CARLA
server (needs carla + pygame in the venv; SDL dummy driver).

  ../../carla-venv/bin/python tests/test_play_delivery.py

配送プレイ（プレイヤー側）の試験（サーバー不要）。
"""
import json
import math
import os
import socket
import sys
import tempfile
import types

HIL = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HIL)
os.chdir(HIL)
os.environ.setdefault("SDL_VIDEODRIVER", "dummy")

import keybinds as kb  # noqa: E402
import launch_options as lo  # noqa: E402
import play_delivery as pd  # noqa: E402

FAILS = []


def check(name, cond, detail=""):
    print(("  PASS  " if cond else "  FAIL  ") + name + (" | " + str(detail) if detail != "" else ""))
    if not cond:
        FAILS.append(name)


near = lambda a, b, e=1e-6: abs(a - b) <= e  # noqa: E731

print("=== 1. input mapping / 入力の変換 ===")
check("dead zone: small stick = 0", pd.dead(0.1) == 0.0 and pd.dead(-0.12) == 0.0)
check("dead zone rescaled: full stick still 1", pd.dead(1.0) == 1.0 and pd.dead(-1.0) == -1.0)
check("dead zone: continuous just past it", 0.0 < pd.dead(0.13) < 0.02, pd.dead(0.13))
check("dead zone clamps out-of-range raw", pd.dead(1.7) == 1.0)
t = pd.TriggerNorm()
check("raw trigger: SDL's 0 before the first move reads released", t(0.0) == 0.0)
check("raw trigger rest -1 -> 0 (signed range detected)", t(-1.0) == 0.0 and t.signed is True)
check("raw trigger half (0.0 in -1..1) -> 0.5, full -> 1", near(t(0.0), 0.5) and t(1.0) == 1.0)
g = pd.TriggerNorm(False)
check("GameController trigger 0..1 passes through", g(0.0) == 0.0 and near(g(0.6), 0.6) and g(1.0) == 1.0)
check("trigger dead zone", g(0.02) == 0.0)
c = pd.gamepad_controls({"lx": 0.5, "ly": -1.0, "rx": -1.0, "ry": -1.0, "lt": 0.3, "rt": 0.9})
check("pod: RT throttle, LT brake, left X steer", near(c["throttle"], 0.9) and near(c["brake"], 0.3)
      and c["steer"] > 0.4)
check("drone Mode 2: left Y up = climb +, left X = yaw", c["climb"] == 1.0 and c["yaw"] == c["steer"])
check("drone: right Y up = forward +, right X = right", c["fwd"] == 1.0 and c["right"] == -1.0)
check("no pad -> all zero", all(v == 0.0 for v in pd.gamepad_controls({}).values()))
k = pd.KeyAxes()
ck = k.controls({"dl_throttle", "dl_steer_right"}, "pod", 0.1)
check("keyboard pod: W throttle, D steers gradually", ck["throttle"] == 1.0 and 0.2 < ck["steer"] < 0.3, ck)
for _ in range(20):
    ck = k.controls({"dl_steer_right"}, "pod", 0.1)
check("keyboard steer reaches 1", ck["steer"] == 1.0)
ck = k.controls(set(), "pod", 0.1)
check("keyboard steer returns towards 0", ck["steer"] == 0.5, ck["steer"])
cd = k.controls({"dl_climb", "dl_yaw_left", "dl_fwd", "dl_right", "dl_throttle"}, "drone", 0.1)
check("keyboard drone: W climb, A yaw left, Up fwd, Right right; no throttle",
      cd["climb"] == 1 and cd["yaw"] == -1 and cd["fwd"] == 1 and cd["right"] == 1 and cd["throttle"] == 0)
m = pd.merge_controls(pd.gamepad_controls({"rt": 0.2, "lx": 0.0}), dict(ck, throttle=1.0))
check("merge: the input pushed further wins", m["throttle"] == 1.0 and m["steer"] == 0.5)

b = pd.Buttons()
b.pad({"a": 1})
b.pad({"a": 1})
b.pad({"a": 0})
b.pad({"a": 1, "b": 1})
check("press counters count rising edges only", b.n == {"launch": 2, "drop": 1, "leave": 0}, b.n)
acts = b.pad({"a": 1, "b": 1, "y": 1, "back": 1})
check("Y toggles reverse; Back = camera action", b.reverse is True and acts == ["camera"], acts)
b.pad({"y": 0})
b.pad({"y": 1})
check("Y again: forward", b.reverse is False)
check("keyboard press counts too", b.press("leave") == [] and b.n["leave"] == 1)
pkt = pd.make_packet(7, pd.gamepad_controls({"rt": 1.4, "lx": -2}), b, now=100.0)
proto = {"v", "seq", "t", "throttle", "brake", "steer", "reverse", "climb", "yaw", "fwd", "right",
         "launch_n", "drop_n", "leave_n"}
check("packet has exactly the protocol's fields", set(pkt) == proto, sorted(set(pkt) ^ proto))
check("packet values clamped, v 1, counters", pkt["v"] == 1 and pkt["throttle"] == 1.0 and pkt["steer"] == -1.0
      and pkt["launch_n"] == 2 and pkt["leave_n"] == 1 and pkt["seq"] == 7)
check("packet is JSON", json.loads(json.dumps(pkt)) == pkt)
check("PLAYER_PORT is the protocol's", pd.PLAYER_PORT == 47800)
# a datagram really reaches a listener / データグラムが届く
srv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
srv.bind(("127.0.0.1", 0))
srv.settimeout(2.0)
cli = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
cli.sendto(json.dumps(pkt).encode(), srv.getsockname())
check("UDP packet round trip", json.loads(srv.recv(4096)) == pkt)
srv.close()
cli.close()

check("wheel names skipped", pd.pick_pad(["Logitech G923 Racing Wheel for PlayStation", "Microsoft X-Box 360 pad"]) == 1)
check("G29 skipped, none left -> None", pd.pick_pad(["Logitech G29 Driving Force Racing Wheel"]) is None)
check("a known game controller is preferred",
      pd.pick_pad(["Valve Steam Controller", "Microsoft X-Box 360 pad"], [False, True]) == 1)
check("res presets", pd.parse_res("720p") == (1280, 720) and pd.parse_res("1600x900") == (1600, 900))

print("=== 2. projection / 投影 ===")
import carla  # noqa: E402
rng = [(10.0, -20.0, 3.0, -14.0, 30.0, 0.0), (0.0, 0.0, 20.0, -60.0, 135.0, 5.0), (5.0, 5.0, 1.0, 10.0, -90.0, -8.0)]
ok = True
for x, y, z, p, yw, r in rng:
    tf = carla.Transform(carla.Location(x, y, z), carla.Rotation(pitch=p, yaw=yw, roll=r))
    v = pd.View((x, y, z), (p, yw, r), 90.0, (1280, 720))
    for local in ((5.0, 1.0, -0.5), (12.0, -3.0, 2.0)):
        w = carla.Location(*local)
        tf.transform(w)             # local -> world (mutates) / ローカル -> ワールド
        c = v.to_cam((w.x, w.y, w.z))
        ok = ok and all(near(c[i], local[i], 1e-3) for i in range(3))
check("camera frame matches carla.Transform (pitch, yaw, roll)", ok)
v = pd.View((0, 0, 2), (0, 0, 0), 90.0, (1280, 720))
q = v.project((10, 0, 2))
check("point straight ahead -> image centre", near(q[0], 640) and near(q[1], 360) and near(q[2], 10))
q = v.project((10, 10, 2))
check("45 deg right with 90 deg FOV -> right edge", near(q[0], 1280))
q = v.project((10, 0, 3))
check("above -> higher on screen (v smaller)", q[1] < 360)
check("behind -> None", v.project((-5, 0, 2)) is None)
poly = pd.project_poly(v, [(-5, -1, 0), (10, -1, 0), (10, 1, 0), (-5, 1, 0)])
check("quad half behind the camera is clipped, not dropped", len(poly) >= 3
      and all(abs(px) < 1e5 and abs(py) < 1e5 for px, py in poly), poly)
check("route_ahead stops at max_m", len(pd.route_ahead([[i * 2.0, 0, 0] for i in range(200)], 50)) == 26)
qs = pd.ribbon_quads([[0, 0, 0], [2, 0, 0], [4, 0, 0]], half_w=1.0)
check("ribbon: one quad per segment, 2 m wide, left/right of travel",
      len(qs) == 2 and near(qs[0][0][1], -1.0) and near(qs[0][1][1], 1.0))
check("on-screen target: no edge arrow", pd.edge_arrow(v, (20, 0, 2)) is None)
ea = pd.edge_arrow(v, (10, 40, 2))
check("target far right: arrow on the right border pointing right",
      ea is not None and near(ea[0][0], 1280 - 56) and abs(ea[1]) < 0.1, ea)
ea = pd.edge_arrow(v, (-10, -3, 2))
check("target behind-left: arrow on the left side, lower half", ea is not None and ea[0][0] < 640 and ea[0][1] > 360, ea)
ea = pd.edge_arrow(v, (10, 0, -30), margin=56, bottom=240)
check("arrow kept above the prompt band", ea is not None and ea[0][1] <= 720 - 240 + 1e-6, ea)
pod, drone, vp, vd = pd.fake_states()
check("goal: the stop while driving", pd.goal_of(pod)[0] == "stop")
check("goal: the drop point with the parcel", pd.goal_of(drone)[0] == "drop")
d2 = dict(drone, drone=dict(drone["drone"], loaded=False))
check("goal: the deck without it", pd.goal_of(d2)[0] == "deck")
keys = pd.key_names(kb.defaults())
check("prompt fills button names", pd.prompt_lines("press_launch", keys)[0] == "Press A / Space to launch the drone")
check("hint null / unknown -> neutral working line", pd.prompt_lines(None, keys) == pd.WORKING
      and pd.prompt_lines("something_new", keys) == pd.WORKING)
check("every protocol hint has EN + JA", all(len(v) == 2 and v[1] for v in pd.PROMPTS.values())
      and set(pd.PROMPTS) == {"drive", "hold_brake", "press_launch", "press_locker", "fly_to_drop", "press_drop",
                              "fly_to_pod", "land", "press_leave", "wait_order"})

print("=== 3. HUD self-test PNGs / HUD 自己試験 ===")
tmp = tempfile.mkdtemp(prefix="play_delivery_")
paths = pd.selftest(os.path.join(tmp, "hud.png"))
check("selftest writes pod, drone and help frames", len(paths) == 3 and all(os.path.getsize(p) > 5000 for p in paths))
import pygame  # noqa: E402
pygame.init()
hud = pd.Hud((1280, 720))
s = pygame.Surface((1280, 720))
hud.draw(s, dict(pod, hint=None, route=[], target=None), None, None, keys)   # sim working, no camera
hud.draw(s, None, None, None, keys, status="x")                             # no player block
check("HUD draws with hint null, no camera, no player block", True)

print("=== 4. launch_options play_mode / 起動オプション ===")
a = lo.to_argv(lo.defaults())
check("default: driving (no flag)", "--no-manual-control" not in a and "--play-delivery" not in a and "--play-mode" not in a)
check("none -> --no-manual-control", lo.to_argv({"play_mode": "none"}).count("--no-manual-control") == 1
      and "--play-delivery" not in lo.to_argv({"play_mode": "none"}))
ad = lo.to_argv({"play_mode": "delivery"})
check("delivery -> --no-manual-control --play-delivery", "--no-manual-control" in ad and "--play-delivery" in ad)
check("old saved manual_control False -> none", lo.clean({"manual_control": False})["play_mode"] == "none")
check("old saved manual_control True -> driving", lo.clean({"manual_control": True})["play_mode"] == "driving")
check("play_mode given wins over manual_control",
      lo.clean({"manual_control": True, "play_mode": "delivery"})["play_mode"] == "delivery")
check("schema has play_mode, no manual_control", "play_mode" in lo.BY_KEY and "manual_control" not in lo.BY_KEY)
saved = os.path.join(tmp, "launch_options.json")
json.dump({"manual_control": False, "vehicles": 4}, open(saved, "w"))
check("an old launch_options.json loads as play_mode none", lo.load_saved(saved)["play_mode"] == "none")

print("=== 5. keybinds delivery scope / キー割り当て ===")
dl = [x for x in kb.ACTIONS if x.get("window") == "delivery"]
check("delivery actions exist in their own group", len(dl) >= 15 and all(x["group"] == "delivery" for x in dl))
check("defaults have no conflict (pod W vs drone W)", kb.conflicts(kb.defaults()) == {"keys": {}, "wheel": {}})
bb = kb.defaults()
bb["dl_camera"]["keys"] = ["w"]
check("a mode-less delivery action clashes with both modes", set(kb.conflicts(bb)["keys"].get("w", []))
      == {"dl_throttle", "dl_climb", "dl_camera"}, kb.conflicts(bb))
bb = kb.defaults()
bb["dl_climb"]["keys"] = ["d"]
check("same mode same key clashes", "d" in kb.conflicts(bb)["keys"] and "dl_yaw_right" in kb.conflicts(bb)["keys"]["d"])
check("delivery keys do not clash with the driving window", "w" not in kb.conflicts(kb.defaults())["keys"])
check("the driving window's help leaves the delivery rows out",
      not any("Pod:" in r[1] for r in kb.help_rows(kb.defaults(), {}) if r[0] == "row"))
check("delivery actions carry no wheel default", all(not x["wheel"] for x in dl))

print("=== 6. run_pipeline --play-delivery (all processes faked) / パイプライン ===")
import pipeline_control as pc  # noqa: E402
import run_pipeline as rp  # noqa: E402
import windows_control as wc  # noqa: E402

LAUNCHED, STOPPED = [], []


class FakeProc(object):
    _pid = [80000]

    def __init__(self, name, cmd):
        FakeProc._pid[0] += 1
        self.pid, self.name, self.cmd, self.returncode = FakeProc._pid[0], name, cmd, None

    def poll(self):
        return self.returncode

    def wait(self, timeout=None):
        if self.returncode is None:
            self.returncode = -15
        return self.returncode


TICKS = {"n": 0}
STATES = []


def fake_sleep(sec):
    if sec != 1.0:
        return
    TICKS["n"] += 1
    st_ = pc.read_json(pc.STATE_PATH)
    if st_:
        STATES.append(st_)
    plays = [p for n, p in PROCS if n == "play_delivery"]
    if TICKS["n"] == 3:
        plays[-1].returncode = 1                  # the window crashes / 窓がクラッシュ
    if TICKS["n"] == 6:
        pc.request(pc.CONTROL_PATH, "delivery", vans=0)
    if TICKS["n"] == 8:
        pc.request(pc.CONTROL_PATH, "helper", name="ffb", on=True)
    if TICKS["n"] == 10:
        plays[-1].returncode = 0                  # the player closes it / 閉じる
    if TICKS["n"] > 40:
        raise SystemExit("runaway loop")


PROCS = []


def fake_launch(cmd, cwd, name, env=None):
    LAUNCHED.append((name, list(cmd)))
    p = FakeProc(name, list(cmd))
    PROCS.append((name, p))
    return p


def fake_signal(proc, sig):
    STOPPED.append(getattr(proc, "name", "?"))
    proc.returncode = -sig


keep = {k: getattr(rp, k) for k in ("launch", "signal_group", "port_in_use", "world_map_name",
                                     "load_world_map", "reset_world_async", "subprocess")}
keep_sleep, keep_argv = rp.time.sleep, sys.argv
keep_pc = (pc.CONTROL_PATH, pc.STATE_PATH)
keep_wc = (wc.CONTROL_PATH, wc.STATUS_PATH)
keep_req = rp.map_switch.REQUEST_PATH
rp.launch, rp.signal_group = fake_launch, fake_signal
rp.port_in_use = lambda port: False
rp.world_map_name = lambda host, port, timeout=10.0: "OitaKosen"
rp.load_world_map = lambda host, port, name, timeout=120.0: True
rp.reset_world_async = lambda host, port, timeout=10.0: False
rp.subprocess = types.SimpleNamespace(call=lambda cmd, cwd=None: 0,
                                      run=lambda cmd, capture_output=True: types.SimpleNamespace(stdout=b""),
                                      TimeoutExpired=keep["subprocess"].TimeoutExpired)
rp.time.sleep = fake_sleep
pc.CONTROL_PATH, pc.STATE_PATH = os.path.join(tmp, "control.json"), os.path.join(tmp, "state.json")
wc.CONTROL_PATH, wc.STATUS_PATH = os.path.join(tmp, "wc.json"), os.path.join(tmp, "ws.json")
rp.map_switch.REQUEST_PATH = os.path.join(tmp, "map_request.json")
# never the live pipeline's heartbeat (deleting it restarts the tick master)
# 動作中のパイプラインの死活ファイルに触れない（消すとティックマスタが再起動）
rp.HEARTBEAT_PATH = rp.Path(tmp) / "traffic_heartbeat.json"
try:
    sys.argv = ["run_pipeline.py", "--no-sim", "--map", "OitaKosen", "--delivery", "0", "--ffb",
                "--no-manual-control", "--play-delivery", "--res", "720p", "--no-sensor-viewer",
                "--external-dashboard", "--dashboard-port", "5998"]
    rc = rp.main()
finally:
    for kk, vv in keep.items():
        setattr(rp, kk, vv)
    rp.time.sleep, sys.argv = keep_sleep, keep_argv
    pc.CONTROL_PATH, pc.STATE_PATH = keep_pc
    wc.CONTROL_PATH, wc.STATUS_PATH = keep_wc
    rp.map_switch.REQUEST_PATH = keep_req

names = [n for n, _ in LAUNCHED]
cmds = lambda n: [cc for mm, cc in LAUNCHED if mm == n]  # noqa: E731
pl = cmds("play_delivery")
check("the play window starts (no driving window)", bool(pl) and "manual_control" not in names, names)
check("play window gets --res 720p", bool(pl) and pl[0][pl[0].index("--res") + 1] == "720p"
      and pl[0][1].endswith("play_delivery.py"))
dl_cmds = cmds("delivery")
check("delivery sim forced to >= 1 van with --player-pod 1", bool(dl_cmds)
      and dl_cmds[0][dl_cmds[0].index("--vans") + 1] == "1"
      and dl_cmds[0][dl_cmds[0].index("--player-pod") + 1] == "1", dl_cmds[:1])
check("no force feedback in delivery mode (also not from the dashboard)", "ffb" not in names)
check("a crash restarts the play window", len(pl) == 2, len(pl))
check("pods 0 from the dashboard keeps the player's pod",
      len(dl_cmds) >= 2 and dl_cmds[-1][dl_cmds[-1].index("--vans") + 1] == "1", dl_cmds[1:])
check("closing the window (rc 0) ends the session", rc == 0 and len(pl) == 2, rc)
check("state file reports play_mode delivery", bool(STATES) and STATES[-1].get("play_mode") == "delivery",
      STATES[-1:])

print("\n%d failure(s)" % len(FAILS))
for f in FAILS:
    print("  - " + f)
sys.exit(1 if FAILS else 0)

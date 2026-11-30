#!/usr/bin/env python3
"""Free-roam drone (play_drone.py, launch_options play_mode "drone",
run_pipeline --play-drone, keybinds drone scope). No CARLA server (needs carla
+ pygame + numpy in the venv; SDL dummy driver): rate curves, 3D throttle,
ANGLE levelling / altitude hold / braking, physics stability (hover, no NaN),
crash / landing on fake rays, rotation conventions vs carla.Transform, OSD
horizon geometry, battery, toggles, OSD self-test PNGs, the window against a
fake world (spawn, tick, poses, camera switch, crash, clean-up, sweep).

  ../../carla-venv/bin/python tests/test_play_drone.py

ドローン自由飛行の試験（サーバー不要）。
"""
import json
import math
import os
import random
import sys
import tempfile
import types

HIL = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HIL)
os.chdir(HIL)
os.environ.setdefault("SDL_VIDEODRIVER", "dummy")

import carla  # noqa: E402
import keybinds as kb  # noqa: E402
import launch_options as lo  # noqa: E402
import play_drone as pdr  # noqa: E402
import drone_rates as _dr  # noqa: E402

# The user's saved rates (drone_rates.json, e.g. the Beginner preset) must not change these
# checks: point the module at an empty temp folder so the defaults apply.
# 保存済みのレート設定に左右されないよう、既定値で試験する。
_dr.PATH = os.path.join(tempfile.mkdtemp(prefix="drone_rates_test_"), "drone_rates.json")

FAILS = []


def check(name, cond, detail=""):
    print(("  PASS  " if cond else "  FAIL  ") + name + (" | " + str(detail) if detail != "" else ""))
    if not cond:
        FAILS.append(name)


near = lambda a, b, e=1e-6: abs(a - b) <= e  # noqa: E731
C = {"thr": 0.0, "yaw": 0.0, "pitch": 0.0, "roll": 0.0}


def fly(sim, sticks, seconds, dt=1.0 / 30.0, ray=None):
    ev = []
    for _ in range(int(round(seconds / dt))):
        ev += sim.step(dt, dict(C, **sticks), ray)
    return ev


print("=== 1. rate curves (Betaflight) / レート曲線 ===")
check("full stick = 667 deg/s (RC 1.0, super 0.7, expo 0.2)", near(pdr.bf_rate(1.0), 666.67, 0.1), pdr.bf_rate(1.0))
check("symmetric", near(pdr.bf_rate(-1.0), -pdr.bf_rate(1.0)))
check("centre = 0", pdr.bf_rate(0.0) == 0.0)
check("half stick ~127 deg/s (expo + super rate)", near(pdr.bf_rate(0.5), 126.92, 0.05), pdr.bf_rate(0.5))
vals = [pdr.bf_rate(i / 50.0) for i in range(51)]
check("monotonic and steepest at the end", all(b > a for a, b in zip(vals, vals[1:]))
      and vals[50] - vals[49] > vals[1] - vals[0])
check("no super rate, no expo: linear 200 deg/s", near(pdr.bf_rate(0.5, 1.0, 0.0, 0.0), 100.0))
check("stick beyond 1 is clamped", pdr.bf_rate(3.0) == pdr.bf_rate(1.0))

print("=== 2. 3D throttle + stick mapping / 3D スロットル ===")
check("centred = zero thrust", pdr.throttle_3d(0.0) == 0.0)
check("up = +2.5 g, down = -1.5 g (reverse)", near(pdr.throttle_3d(1.0), 2.5) and near(pdr.throttle_3d(-1.0), -1.5))
check("linear in between", near(pdr.throttle_3d(0.4), 1.0) and near(pdr.throttle_3d(-0.5), -0.75))
s = pdr.pad_sticks({"lx": 0.5, "ly": -1.0, "rx": -1.0, "ry": -1.0})
check("Mode 2: left Y up = thr +, right Y up = pitch forward +", s["thr"] == 1.0 and s["pitch"] == 1.0)
check("left X = yaw, right X = roll", s["yaw"] > 0.4 and s["roll"] == -1.0)
check("small stick in the dead zone = 0 (a centred thumb = zero thrust)",
      all(v == 0.0 for v in pdr.pad_sticks({"lx": 0.05, "ly": 0.07, "rx": -0.06, "ry": 0.0}).values()))
check("no pad -> all zero", all(v == 0.0 for v in pdr.pad_sticks({}).values()))
a = pdr.FlightSim(spawn=(0, 0, 100), mode="acro", wind=0.0, seed=1)
fly(a, {}, 0.5)
check("ACRO centred stick: no thrust, free fall (less a little drag)", near(a.thrust, 0.0, 1e-3)
      and -0.5 * 9.81 <= a.vel[2] < -0.5 * 9.81 + 0.3,
      (a.thrust, a.vel[2]))
a.reset()
fly(a, {"thr": -1.0}, 0.3)
check("ACRO stick down: reverse thrust (falls faster than g)", a.thrust < 0 and a.vel[2] < -0.3 * 9.81 * 1.5, a.vel)

print("=== 3. ANGLE: levelling, altitude hold, braking / 自動水平・高度保持・ブレーキ ===")
g = pdr.FlightSim(spawn=(0, 0, 50), wind=0.0, seed=1)
g.basis = pdr.rotate_body(*g.basis, droll=40.0, dpitch=-35.0, dyaw=0.0)
fly(g, {}, 2.0)
p, y, r = g.rotation()
check("self-levels from 40 deg roll / 35 deg pitch within 2 s", abs(p) < 1.0 and abs(r) < 1.0, (p, r))
g.reset()
fly(g, {}, 5.0)
check("centred sticks hold the altitude", abs(g.pos[2] - 50.0) < 0.05 and abs(g.vel[2]) < 0.02, g.pos)
fly(g, {"thr": 1.0}, 3.0)
check("climb stick = +4 m/s", near(g.vel[2], 4.0, 0.1), g.vel)
z_rel = g.pos[2]
fly(g, {}, 6.0)
check("released: holds the new altitude", abs(g.pos[2] - z_rel) < 3.0 and abs(g.vel[2]) < 0.05, (z_rel, g.pos[2]))
fly(g, {"pitch": 1.0}, 4.0)
p, y, r = g.rotation()
check("full right stick: tilt capped at 30 deg, ~12 m/s", -30.5 < p < -10.0 and near(g.vel[0], 12.0, 1.0), (p, g.vel))
fly(g, {}, 5.0)
p, y, r = g.rotation()
check("centred sticks brake to a hover", math.hypot(g.vel[0], g.vel[1]) < 0.1 and abs(p) < 1.0, g.vel)
fly(g, {"yaw": 1.0}, 1.0)
check("left X = 120 deg/s yaw", near(pdr.wrap180(g.rotation()[1]), 120.0, 8.0), g.rotation())
fly(g, {"roll": 1.0}, 3.0)
yaw = math.radians(g.rotation()[1])
check("right X flies to the right of the nose", g.vel[0] * -math.sin(yaw) + g.vel[1] * math.cos(yaw) > 8.0, g.vel)

print("=== 4. physics stability / 物理の安定性 ===")
a = pdr.FlightSim(spawn=(0, 0, 100), mode="acro", wind=0.0, seed=1)
zs = []
for i in range(240):
    a.step(1 / 30.0, dict(C, thr=a.hover_stick()))
    zs.append(a.vel[2])
check("ACRO hover stick: thrust = weight", near(a.thrust, pdr.MASS * pdr.G, 0.01 * pdr.MASS * pdr.G), a.thrust)
check("ACRO hover: no vertical acceleration left", abs(zs[-1] - zs[-31]) < 0.05, (zs[-31], zs[-1]))
h = pdr.FlightSim(spawn=(0, 0, 30), wind=0.0, seed=1)
fly(h, {}, 10.0)
check("ANGLE hover equilibrium (still after 10 s)", pdr.norm(h.vel) < 1e-3 and abs(h.pos[2] - 30.0) < 1e-2, h.pos)
b = pdr.FlightSim(spawn=(0, 0, 30), wind=1.5, seed=2)
for dt in (5.0, 1e9, float("nan"), float("inf"), -1.0, None, "x", 0.0):
    b.step(dt, {"thr": 1, "pitch": 1, "roll": -1, "yaw": 1})
check("huge / NaN / negative / junk dt: clamped, state finite", pdr.finite(b.pos, b.vel, *b.basis), b.pos)
check("one huge dt steps at most DT_MAX", b.t <= 2 * pdr.DT_MAX + 1e-9, b.t)
b.step(0.05, {"thr": float("nan"), "pitch": float("inf")})
check("NaN sticks are ignored", pdr.finite(b.pos, b.vel, *b.basis))
rng = random.Random(4)
for mode in pdr.MODES:
    z = pdr.FlightSim(spawn=(0, 0, 500), mode=mode, wind=3.0, seed=5)
    for i in range(3000):
        z.step(rng.choice((0.001, 1 / 60.0, 1 / 30.0, 0.1, 0.3)),
               {k: rng.uniform(-1, 1) for k in ("thr", "yaw", "pitch", "roll")})
    f, r_, u = z.basis
    check("%s: 3000 random frames stay finite, basis orthonormal" % mode,
          pdr.finite(z.pos, z.vel, f, r_, u) and abs(pdr.dot(f, u)) < 1e-6 and abs(pdr.norm(r_) - 1) < 1e-6)
fast = pdr.FlightSim(spawn=(0, 0, 500), mode="acro", wind=0.0, seed=1)
fast.basis = pdr.rotate_body(*fast.basis, droll=0.0, dpitch=-60.0, dyaw=0.0)
fly(fast, {"thr": 1.0}, 8.0)
check("flat out: drag caps the speed (25-45 m/s)", 25.0 < pdr.norm(fast.vel) < 45.0, pdr.norm(fast.vel))
w = pdr.Wind(1.5, seed=1)
ws = [pdr.norm(w.step(0.05)) for _ in range(2000)]
check("light gusty wind around 1.5 m/s", 0.5 < sum(ws) / len(ws) < 3.0 and max(ws) < 6.0, (sum(ws) / len(ws), max(ws)))
check("calm wind = 0", pdr.Wind(0.0).step(0.1) == (0.0, 0.0, 0.0))

print("=== 5. crash and landing on fake rays / 衝突と着陸 ===")


def world_ray(a, b):
    """A wall at x = 10 (y < 50) and the ground at z = 0. / x=10 の壁と z=0 の地面。"""
    hits = []
    if (a[0] - 10.0) * (b[0] - 10.0) <= 0 and a[0] != b[0]:
        t = (10.0 - a[0]) / (b[0] - a[0])
        p = tuple(a[i] + (b[i] - a[i]) * t for i in range(3))
        if p[1] < 50.0 and p[2] > 0.0:
            hits.append(p)
    if (a[2]) * (b[2]) <= 0 and a[2] != b[2]:
        t = a[2] / (a[2] - b[2])
        hits.append(tuple(a[i] + (b[i] - a[i]) * t for i in range(3)))
    return hits


c = pdr.FlightSim(spawn=(0, 0, 20), wind=0.0, seed=1)
ev = fly(c, {"pitch": 1.0}, 4.0, ray=world_ray)
check("flying into the wall = crash", "crash" in ev and c.crashed, ev)
check("stopped short of the wall", c.pos[0] < 10.0, c.pos)
check("crash warning + reason", "CRASH" in c.telemetry()["warnings"] and "km/h" in c.crash_reason)
ev = fly(c, {"thr": 1.0}, 6.0, ray=world_ray)
check("the wreck falls to the ground and rests (sticks do nothing)", "rest" in ev and c.resting
      and 0.0 <= c.pos[2] < 0.5, c.pos)
c.reset()
check("respawn: in the air, level, fresh pack, timer reset", c.pos == (0, 0, 20) and not c.crashed
      and c.battery.mah == 0.0 and c.telemetry()["armed_s"] == 0.0 and abs(c.rotation()[2]) < 1e-9)
d = pdr.FlightSim(spawn=(0, 0, 6), wind=0.0, seed=1)
ev = fly(d, {"thr": -0.5}, 6.0, ray=world_ray)
check("slow level descent onto the ground = landed, not a crash", "landed" in ev and d.landed and not d.crashed,
      (ev, d.pos))
check("lands on its skids (centre 0.15 m up)", near(d.pos[2], pdr.CENTRE_Z, 1e-6), d.pos)
fly(d, {"pitch": 1.0, "roll": 1.0}, 1.0, ray=world_ray)
check("landed: stays put and level while not climbing", near(d.pos[2], pdr.CENTRE_Z, 1e-6)
      and abs(d.rotation()[0]) < 1e-6 and pdr.norm(d.vel) == 0.0)
ev = fly(d, {"thr": 1.0}, 1.0, ray=world_ray)
check("climb stick takes off again", "takeoff" in ev and d.pos[2] > 1.0, (ev, d.pos))
e = pdr.FlightSim(spawn=(0, 0, 15), mode="acro", wind=0.0, seed=1)
ev = fly(e, {"thr": -1.0}, 3.0, ray=world_ray)
check("ACRO full reverse into the ground = crash", "crash" in ev, ev)
fl = pdr.FlightSim(spawn=(0, 0, 3), mode="acro", wind=0.0, seed=1, floor=0.0)
ev = fly(fl, {}, 2.0)
check("no world: the optional flat floor still stops it", ("crash" in ev or "landed" in ev) and fl.pos[2] >= 0.0, ev)

print("=== 6. rotation conventions vs carla.Transform / 回転の規約 ===")
rng = random.Random(7)
bad = 0
for _ in range(200):
    p, yw, rl = rng.uniform(-85, 85), rng.uniform(-180, 180), rng.uniform(-180, 180)
    f, r_, u = pdr.basis_from_rot(p, yw, rl)
    tf = carla.Transform(carla.Location(), carla.Rotation(pitch=p, yaw=yw, roll=rl))
    for mine, theirs in ((f, tf.get_forward_vector()), (r_, tf.get_right_vector()), (u, tf.get_up_vector())):
        if pdr.norm(pdr.sub(mine, (theirs.x, theirs.y, theirs.z))) > 1e-4:
            bad += 1
    back = pdr.basis_from_rot(*pdr.rot_from_basis(f, r_, u))
    if any(pdr.norm(pdr.sub(x, y_)) > 1e-6 for x, y_ in zip(back, (f, r_, u))):
        bad += 1
check("basis = carla forward / right / up; rot_from_basis inverts it (200 random)", bad == 0, bad)
f, r_, u = pdr.basis_from_rot(0, 0, 0)
check("roll right = CARLA roll +", pdr.rot_from_basis(*pdr.rotate_body(f, r_, u, 10, 0, 0))[2] > 9.9)
check("pitch up = CARLA pitch +", pdr.rot_from_basis(*pdr.rotate_body(f, r_, u, 0, 10, 0))[0] > 9.9)
check("yaw right = CARLA yaw +", pdr.rot_from_basis(*pdr.rotate_body(f, r_, u, 0, 0, 10))[1] > 9.9)
up = pdr.basis_from_rot(90.0, 30.0, 0.0)
check("nose straight up: a valid rotation back", near(pdr.rot_from_basis(*up)[0], 90.0, 1e-3))
s = pdr.FlightSim(spawn=(0, 0, 10), yaw=0.0, wind=0.0)
cb = s.camera_basis(25.0)
check("FPV camera: 25 deg uptilt on a level body", near(pdr.rot_from_basis(*cb)[0], 25.0, 1e-6))
check("prop origin 0.15 m under the centre", near(s.prop_location()[2], 10.0 - pdr.CENTRE_Z))

print("=== 7. OSD geometry / OSD の幾何 ===")
size, fov = (1280, 720), 120.0
F = 640 / math.tan(math.radians(60))
hl = pdr.horizon_line(pdr.basis_from_rot(0, 0, 0), fov, size)
check("level camera: horizon through the centre, horizontal, sky up", hl is not None
      and near(hl[0][1], 360.0, 1e-6) and near(abs(hl[1][0]), 1.0, 1e-9) and hl[2][1] < 0, hl)
hl = pdr.horizon_line(pdr.basis_from_rot(10, 0, 0), fov, size)
check("camera pitched up 10 deg: horizon F tan(10) below the centre", near(hl[0][1], 360 + F * math.tan(math.radians(10)), 1e-6), hl)
hl = pdr.horizon_line(pdr.basis_from_rot(0, 0, 20), fov, size)
check("camera rolled right 20 deg: horizon tilted 20 deg the other way", near(math.degrees(math.atan2(hl[1][1], hl[1][0])) % 180.0, 160.0, 1e-6), hl)
v = pdr.pd.View((0, 0, 0), (12.0, 40.0, -15.0), fov, size)
hl = pdr.horizon_line(pdr.basis_from_rot(12.0, 40.0, -15.0), fov, size)
far = v.project((1e6 * math.cos(math.radians(40)), 1e6 * math.sin(math.radians(40)), 0.0))
dd = abs((far[0] - hl[0][0]) * hl[2][0] + (far[1] - hl[0][1]) * hl[2][1])
check("horizon agrees with projecting a far level point", dd < 0.5, dd)
check("looking straight down: no horizon", pdr.horizon_line(pdr.basis_from_rot(-90, 0, 0), fov, size) is None)
lad = dict(pdr.ladder_points(pdr.basis_from_rot(0, 0, 0), fov, size))
check("pitch ladder: +10 above, -10 below the centre", lad[10][1] < 360 < lad[-10][1]
      and near(360 - lad[10][1], F * math.tan(math.radians(10)), 1e-6))
check("timer mm:ss", pdr.fmt_timer(133.7) == "02:13" and pdr.fmt_timer(-3) == "00:00")
s = pdr.FlightSim(spawn=(0, 0, 30), yaw=0.0, home=(0, -100, 0), wind=0.0)
tm = s.telemetry()
check("home arrow: home on the left = -90 deg, 100 m", near(tm["home_bearing"], -90.0, 1e-6) and near(tm["home_dist"], 100.0))
check("altitude above the home ground", near(tm["alt"], 30.0))

print("=== 8. battery / 電池 ===")
bt = pdr.Battery()
check("full 4S pack ~16.8 V", 16.7 < bt.volts <= 16.8, bt.volts)
bt.step(1.0, 1.0)
v_full = bt.volts
bt2 = pdr.Battery()
bt2.step(1.0, 0.1)
check("sag: full throttle reads lower than light throttle", v_full < bt2.volts - 2.0, (v_full, bt2.volts))
hv = pdr.FlightSim(spawn=(0, 0, 30), wind=0.0, seed=1)
t = 0.0
while not hv.battery.empty and t < 1200:
    hv.step(0.1, C)
    t += 0.1
check("hovering empties the pack in 4-6 min", 240 <= t <= 360, t)
check("low battery warning before empty", pdr.ocv_cell(pdr.LOW_SOC) > 3.6)
check("empty pack: no thrust left", hv.battery.factor() == 0.0 and hv.telemetry()["warnings"][0] == "BATTERY EMPTY",
      hv.telemetry()["warnings"])

print("=== 9. modes, cameras, buttons, keyboard / 切替と入力 ===")
check("LB cycles ANGLE -> ACRO 3D -> ANGLE", pdr.next_mode("angle") == "acro" and pdr.next_mode("acro") == "angle")
check("RB toggles first / third person", pdr.next_view("fpv") == "third" and pdr.next_view("third") == "fpv")
pe = pdr.PadEdges()
check("rising edges only: LB held = one mode change", pe({"lb": 1}) == ["mode"] and pe({"lb": 1}) == []
      and pe({"lb": 0}) == [] and pe({"lb": 1}) == ["mode"])
check("RB = camera, A = respawn after a crash, Back = respawn, Start = help",
      sorted(pdr.PadEdges()({"rb": 1, "a": 1, "back": 1, "start": 1})) == ["camera", "help", "respawn", "respawn_crashed"])
check("DronePad reads LB / RB (raw indices 4 / 5)", pdr.DronePad.RAW_BTN["lb"] == 4 and pdr.DronePad.RAW_BTN["rb"] == 5)
ks = pdr.KeySticks()
for _ in range(10):
    o = ks.sticks({"dr_up"}, "acro", 0.1)
check("keyboard ACRO: W raises the throttle ...", near(o["thr"], 0.6, 1e-6), o)
o = ks.sticks(set(), "acro", 0.1)
check("... and it stays when released (no centring)", near(o["thr"], 0.6, 1e-6))
o = ks.sticks({"dr_up"}, "angle", 0.1)
check("keyboard ANGLE: W = climb while held", o["thr"] == 1.0 and ks.sticks(set(), "angle", 0.1)["thr"] == 0.0)
o = ks.sticks({"dr_roll_right", "dr_pitch_fwd"}, "acro", 1.0)
check("keyboard ACRO: arrows ramp to half stick", near(o["roll"], 0.5) and near(o["pitch"], 0.5))
m = pdr.merge_sticks({"thr": 0.0, "yaw": 0.3, "pitch": 0, "roll": 0}, {"thr": 0.6, "yaw": -0.1, "pitch": 0, "roll": 0})
check("gamepad + keyboard: the larger input wins", m["thr"] == 0.6 and m["yaw"] == 0.3)
s = pdr.FlightSim(spawn=(0, 0, 30), wind=0.0)
s.set_mode("acro")
check("set_mode switches the physics", s.mode == "acro" and s.telemetry()["mode_name"] == "ACRO 3D")
check("maps.json start of OitaStation", pdr.maps_json_start("OitaStation") is not None
      and pdr.maps_json_start("NoSuchMap") is None)
check("--spawn parses x,y,z[,yaw]", pdr.parse_spawn("1,2,3") == (1.0, 2.0, 3.0, 0.0)
      and pdr.parse_spawn("1,2,3,90") == (1.0, 2.0, 3.0, 90.0))

print("=== 10. OSD self-test PNGs / OSD 自己試験 ===")
tmp = tempfile.mkdtemp(prefix="play_drone_")
paths = pdr.selftest(os.path.join(tmp, "osd.png"))
check("selftest writes fpv, third, crash and help frames", len(paths) == 4
      and all(os.path.getsize(p_) > 5000 for p_ in paths), paths)
import pygame  # noqa: E402
pygame.init()
osd = pdr.Osd((1280, 720), analog=False)
srf = pygame.Surface((1280, 720))
tm = pdr.FlightSim(spawn=(0, 0, 30)).telemetry()
osd.fpv(srf, tm, pdr.basis_from_rot(-90, 0, 0), 120.0)      # no horizon in view / 水平線なし
osd.fpv(srf, tm, pdr.basis_from_rot(0, 0, 180), 120.0)      # upside down / 背面
osd.third(srf, tm)
osd.video(srf)
check("OSD draws upside down / straight down / no analogue", True)

print("=== 11. launch options + launcher reload / 起動オプション ===")
a_ = lo.to_argv({"play_mode": "drone"})
check("drone -> --no-manual-control --play-drone", "--no-manual-control" in a_ and "--play-drone" in a_
      and "--play-delivery" not in a_ and "--play-mode" not in a_, a_)
check("'drone' survives clean()", lo.clean({"play_mode": "drone"})["play_mode"] == "drone")
check("schema lists the drone choice", "drone" in lo.BY_KEY["play_mode"]["choices"])
import launcher  # noqa: E402
keep_saved = lo.SAVED_PATH
lo.SAVED_PATH = os.path.join(tmp, "launch_options.json")
lo.PLAY_ARGV = {}                       # what an old copy in memory looks like / 古い版の代わり
mod = launcher.fresh_options()
check("launcher re-imports launch_options on launch (fresh definitions)", mod.PLAY_ARGV.get("drone")
      == ["--no-manual-control", "--play-drone"], mod.PLAY_ARGV)
check("... keeping the saved-options path a test set", mod.SAVED_PATH == os.path.join(tmp, "launch_options.json"))
mod.SAVED_PATH = keep_saved

print("=== 12. keybinds drone scope / キー割り当て ===")
dr = [x for x in kb.ACTIONS if x.get("window") == "drone"]
check("drone actions in their own group", len(dr) >= 12 and all(x["group"] == "drone" for x in dr))
check("defaults have no conflict (drone W vs delivery / driving W)", kb.conflicts(kb.defaults()) == {"keys": {}, "wheel": {}})
check("Q = mode, E = camera, Space = respawn", kb.defaults()["dr_mode"]["keys"] == ["q"]
      and kb.defaults()["dr_camera"]["keys"] == ["e"] and kb.defaults()["dr_respawn"]["keys"] == ["space"])
check("the driving window's help leaves the drone rows out",
      not any("Roll left" in r_[1] for r_ in kb.help_rows(kb.defaults(), {}) if r_[0] == "row"))
check("drone actions carry no wheel default", all(not x["wheel"] for x in dr))

print("=== 13. the window against a fake world / 偽ワールドでの窓 ===")


class FA(object):
    """Fake actor. / 偽アクター。"""
    _n = [500]

    def __init__(self, world, type_id, tf, parent=None, attrs=None):
        FA._n[0] += 1
        self.id, self.type_id, self.tf, self.parent = FA._n[0], type_id, tf, parent
        self.attributes = dict(attrs or {})
        self.world, self.alive, self.cb = world, True, None
        self.is_alive = True

    def listen(self, cb):
        self.cb = cb

    def stop(self):
        pass

    def destroy(self):
        self.world.actors.pop(self.id, None)
        self.alive = self.is_alive = False
        return True

    def set_simulate_physics(self, on):
        self.physics = on

    def get_transform(self):
        return self.tf


class FBP(object):
    def __init__(self, bid):
        self.id, self.attrs = bid, {}

    def has_attribute(self, k):
        return k in ("role_name", "image_size_x", "image_size_y", "fov", "sensor_tick")

    def set_attribute(self, k, v):
        self.attrs[k] = v


class FLib(object):
    have = ("static.prop.lmpdrone", "static.prop.lmpdroneprop", "sensor.camera.rgb")

    def find(self, bid):
        return FBP(bid)

    def filter(self, bid):
        return [FBP(bid)] if bid in self.have else []


class FWorld(object):
    def __init__(self, wid=77):
        self.id, self.actors, self.t = wid, {}, 0.0
        self.rays = 0

    def get_blueprint_library(self):
        return FLib()

    def _spawn(self, bp, tf, attach_to=None):
        a = FA(self, bp.id, tf, attach_to, bp.attrs)
        self.actors[a.id] = a
        return a

    def try_spawn_actor(self, bp, tf, attach_to=None):
        return self._spawn(bp, tf, attach_to)

    def spawn_actor(self, bp, tf, attach_to=None):
        return self._spawn(bp, tf, attach_to)

    def get_actors(self):
        return list(self.actors.values())

    def get_actor(self, i):
        return self.actors.get(i)

    def cast_ray(self, a, b):
        self.rays += 1
        hits = world_ray((a.x, a.y, a.z), (b.x, b.y, b.z))
        return [types.SimpleNamespace(location=carla.Location(*p), label=carla.CityObjectLabel.Buildings) for p in hits]

    def get_snapshot(self):
        return types.SimpleNamespace(timestamp=types.SimpleNamespace(elapsed_seconds=self.t))


class FClient(object):
    def __init__(self, world):
        self.world, self.batches = world, []

    def get_world(self):
        return self.world

    def apply_batch(self, cmds):
        self.batches.append(list(cmds))
        for c in cmds:
            if isinstance(c, carla.command.DestroyActor):
                self.world.actors.pop(c.actor_id, None)
            elif isinstance(c, carla.command.ApplyTransform) and c.actor_id in self.world.actors:
                self.world.actors[c.actor_id].tf = c.transform

    apply_batch_sync = apply_batch


pdr.ACTORS_PATH = os.path.join(tmp, "play_drone_actors.json")
fw = FWorld()
leftover = FA(fw, "sensor.camera.rgb", carla.Transform(), attrs={"role_name": pdr.ROLE})
fw.actors[leftover.id] = leftover
other = FA(fw, "static.prop.lmpdrone", carla.Transform(), attrs={"role_name": "delivery"})
fw.actors[other.id] = other
args = pdr.main.__defaults__
ap_args = types.SimpleNamespace(host="127.0.0.1", port=2000, res="640x360", fps=60, fpv_fov=120.0, uptilt=25.0,
                                mode="angle", wind=0.0, spawn_height=30.0, spawn="5,0,0,0", no_analog=True,
                                pad=None, snapshot="", snapshot_after=6.0, duration=0.0)
win = pdr.Window(ap_args)
win.client = FClient(fw)
win.connect()
props = [x for x in fw.actors.values() if x.type_id.startswith("static.prop")]
check("sweep removed our leftover sensor, not someone else's prop", leftover.id not in fw.actors and other.id in fw.actors)
check("body + 4 rotors spawned, tagged hil_fpvdrone", len([x for x in props if x.attributes.get("role_name") == pdr.ROLE]) == 5,
      [(x.type_id, x.attributes) for x in props])
check("spawned 30 m above the map start", near(win.sim.pos[2], 30.0, 1e-6) and near(win.sim.home[2], 0.0, 1e-6), win.sim.pos)
cams = [x for x in fw.actors.values() if x.type_id == "sensor.camera.rgb"]
check("FPV camera attached to the body with the uptilt", len(cams) == 1 and cams[0].parent is win.body
      and near(cams[0].tf.rotation.pitch, 25.0), [(c.parent, c.tf) for c in cams])
check("actor ids written for the sweep", json.load(open(pdr.ACTORS_PATH))["world"] == fw.id)
win.sticks = dict(C, pitch=1.0)
for i in range(1, 31):
    fw.t = i / 30.0
    win.tick()
tf = win.body.tf
check("ticks move the body kinematically (forward along +x)", tf.location.x > 5.5 and win.sim.vel[0] > 3.0, tf)
check("passive: no tick / settings calls, one batch per world tick", len(win.client.batches) >= 30)
fw.t += 0.0
check("no new world time -> no step", win.tick() is False)
win.view = "third"
win.keep_camera()
cams = [x for x in fw.actors.values() if x.type_id == "sensor.camera.rgb"]
check("RB: one free chase camera replaces the FPV one", len(cams) == 1 and cams[0].parent is None, len(cams))
fw.t += 1 / 30.0
win.tick()
ct = cams[0].tf
check("chase camera behind and above the drone", ct.location.z > win.sim.pos[2] and ct.location.x < win.sim.pos[0], ct)
win.sticks = dict(C, pitch=1.0)
crashed = False
for i in range(200):
    fw.t += 1 / 30.0
    win.tick()
    if win.sim.crashed:
        crashed = True
        break
check("flying into a (fake) wall through world.cast_ray crashes", crashed and win.sim.pos[0] < 10.0, win.sim.pos)
win.act("respawn_crashed")
check("A after the crash respawns in the air", not win.sim.crashed and near(win.sim.pos[2], 30.0, 1e-6))
win.act("mode")
check("LB / Q switches to ACRO 3D", win.sim.mode == "acro")
fw.t += 1 / 30.0
win.tick()
win.draw(1.0)
win.view = "fpv"
win.keep_camera()
win.draw(1.2)
check("draw works in both views (no frame yet)", True)
win.destroy_all()
check("close destroys body, rotors and camera", not [x for x in fw.actors.values()
                                                    if x.attributes.get("role_name") == pdr.ROLE]
      and other.id in fw.actors and not os.path.exists(pdr.ACTORS_PATH))
fw2 = FWorld(wid=78)
win.client = FClient(fw2)
win.connect()
check("a new world (map switch): rebuilt there", win.world is fw2 and win.body is not None and win.body.id in fw2.actors)
win.destroy_all()
pygame.quit()

print("=== 14. run_pipeline --play-drone (all processes faked) / パイプライン ===")
import pipeline_control as pc  # noqa: E402
import run_pipeline as rp  # noqa: E402
import windows_control as wc  # noqa: E402

LAUNCHED, PROCS, STATES = [], [], []
TICKS = {"n": 0}


class FakeProc(object):
    _pid = [90000]

    def __init__(self, name, cmd):
        FakeProc._pid[0] += 1
        self.pid, self.name, self.cmd, self.returncode = FakeProc._pid[0], name, cmd, None

    def poll(self):
        return self.returncode

    def wait(self, timeout=None):
        if self.returncode is None:
            self.returncode = -15
        return self.returncode


def fake_sleep(sec):
    if sec != 1.0:
        return
    TICKS["n"] += 1
    st_ = pc.read_json(pc.STATE_PATH)
    if st_:
        STATES.append(st_)
    plays = [p_ for n_, p_ in PROCS if n_ == "play_drone"]
    if TICKS["n"] == 3:
        plays[-1].returncode = 1                  # the window crashes / 窓がクラッシュ
    if TICKS["n"] == 5:
        pc.request(pc.CONTROL_PATH, "vehicle", vehicle="vehicle.tesla.model3")
    if TICKS["n"] == 7:
        pc.request(pc.CONTROL_PATH, "helper", name="ffb", on=True)
    if TICKS["n"] == 10:
        plays[-1].returncode = 0                  # the player closes it / 閉じる
    if TICKS["n"] > 40:
        raise SystemExit("runaway loop")


def fake_launch(cmd, cwd, name, env=None):
    LAUNCHED.append((name, list(cmd)))
    p_ = FakeProc(name, list(cmd))
    PROCS.append((name, p_))
    return p_


def fake_signal(proc, sig):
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
    sys.argv = ["run_pipeline.py", "--no-sim", "--map", "OitaKosen", "--delivery", "2", "--ffb",
                "--no-manual-control", "--play-drone", "--res", "720p", "--no-sensor-viewer",
                "--external-dashboard", "--dashboard-port", "5997"]
    rc = rp.main()
finally:
    for kk, vv in keep.items():
        setattr(rp, kk, vv)
    rp.time.sleep, sys.argv = keep_sleep, keep_argv
    pc.CONTROL_PATH, pc.STATE_PATH = keep_pc
    wc.CONTROL_PATH, wc.STATUS_PATH = keep_wc
    rp.map_switch.REQUEST_PATH = keep_req

names = [n_ for n_, _ in LAUNCHED]
cmds = lambda n_: [cc for mm, cc in LAUNCHED if mm == n_]  # noqa: E731
pl = cmds("play_drone")
check("the drone window starts (no driving window)", bool(pl) and "manual_control" not in names, names)
check("drone window = play_drone.py --res 720p", bool(pl) and pl[0][1].endswith("play_drone.py")
      and pl[0][pl[0].index("--res") + 1] == "720p", pl[:1])
dl_cmds = cmds("delivery")
check("delivery runs as configured (2 vans, no player pod)", bool(dl_cmds)
      and dl_cmds[0][dl_cmds[0].index("--vans") + 1] == "2" and "--player-pod" not in dl_cmds[0], dl_cmds[:1])
check("no force feedback in drone mode (also not from the dashboard)", "ffb" not in names)
check("a car change from the dashboard does not start a driving window", "manual_control" not in names)
check("a crash restarts the drone window", len(pl) == 2, len(pl))
check("closing the window (rc 0) ends the session", rc == 0 and len(pl) == 2, rc)
check("state file reports play_mode drone", bool(STATES) and STATES[-1].get("play_mode") == "drone", STATES[-1:])

print("\n%d failure(s)" % len(FAILS))
for f_ in FAILS:
    print("  - " + f_)
sys.exit(1 if FAILS else 0)

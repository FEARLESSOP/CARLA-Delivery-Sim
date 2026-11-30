#!/usr/bin/env python3
"""Free-roam drone rates (drone_rates.py, drone_rates.json, dashboard
/api/drone_rates, play_drone.py live apply). No CARLA server (needs the
carla-venv for the dashboard import and pygame; SDL dummy driver):
validation / clamping, the Betaflight formula, the "betaflight" preset equal
to play_drone.py's built-in behaviour, presets load and hit their max deg/s,
user presets, the file round trip, the mtime watcher, the dashboard route,
FlightSim flying with changed rates, the window's live reload + OSD note.

  ../../carla-venv/bin/python tests/test_drone_rates.py

ドローンのレート設定の試験（サーバー不要）。
"""
import json
import math
import os
import shutil
import sys
import tempfile
import time
import types

HIL = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HIL)
os.chdir(HIL)
os.environ.setdefault("SDL_VIDEODRIVER", "dummy")

import drone_rates as dr  # noqa: E402
import play_drone as pdr  # noqa: E402

FAILS = []


def check(name, cond, detail=""):
    print(("  PASS  " if cond else "  FAIL  ") + name + (" | " + str(detail) if detail != "" else ""))
    if not cond:
        FAILS.append(name)


near = lambda a, b, e=1e-6: abs(a - b) <= e  # noqa: E731
TMP = tempfile.mkdtemp(prefix="drone_rates_test_")
dr.PATH = os.path.join(TMP, "drone_rates.json")      # never touch the real file / 本物は触らない

print("=== 1. defaults == play_drone.py's built-in behaviour / 既定値＝従来の動作 ===")
D = dr.DEFAULTS
check("per-axis RC / super / expo = play_drone RC_RATE / SUPER_RATE / EXPO",
      all(D[a + "_rc_rate"] == pdr.RC_RATE and D[a + "_super_rate"] == pdr.SUPER_RATE and D[a + "_expo"] == pdr.EXPO
          for a in dr.AXES))
check("3D thrust = T_MAX_G / T_REV_G, throttle expo 0",
      D["thrust_up_g"] == pdr.T_MAX_G and D["thrust_rev_g"] == pdr.T_REV_G and D["thr_expo"] == 0.0)
check("ANGLE = ANGLE_MAX / V_MAX_ANGLE / CLIMB_MAX / YAW_RATE_ANGLE / VEL_KP",
      (D["angle_max_tilt"], D["angle_max_speed"], D["angle_climb"], D["angle_yaw_rate"], D["angle_brake"]) ==
      (pdr.ANGLE_MAX, pdr.V_MAX_ANGLE, pdr.CLIMB_MAX, pdr.YAW_RATE_ANGLE, pdr.VEL_KP))
check("dead zone, uptilt, lens = DEAD_ZONE / FPV_UPTILT / FPV_FOV",
      (D["dead_zone"], D["cam_uptilt"], D["cam_fov"]) == (pdr.DEAD_ZONE, pdr.FPV_UPTILT, pdr.FPV_FOV))
bf = dr.preset_values("betaflight")
check("'betaflight' preset == defaults", bf == D)
check("the default preset is betaflight", dr.DEFAULT_PRESET == "betaflight")
check("max deg/s of the default = 667 on every axis",
      all(near(v, 666.7, 0.05) for v in dr.max_rates(D).values()), dr.max_rates(D))

print("\n=== 2. Betaflight formula / Betaflight の式 ===")
grid = [i / 100.0 for i in range(-100, 101)]
check("axis_rate(defaults) == play_drone.bf_rate at every stick",
      all(near(dr.axis_rate(D, a, s), pdr.bf_rate(s), 1e-9) for a in dr.AXES for s in grid))
check("full stick = 200 rc / (1 - super)", near(dr.bf_rate(1.0, 1.2, 0.73, 0.3), 240.0 / 0.27, 1e-6))
check("expo does not change full stick", near(dr.bf_rate(1.0, 1.0, 0.7, 0.9), dr.bf_rate(1.0, 1.0, 0.7, 0.0)))
check("expo softens the centre", dr.bf_rate(0.3, 1.0, 0.7, 0.6) < dr.bf_rate(0.3, 1.0, 0.7, 0.0))
check("rc above 2.0 grows by 14.54 per unit (Betaflight)",
      near(dr.bf_rate(1.0, 2.5, 0.0, 0.0), 200.0 * (2.5 + 0.5 * 14.54), 1e-6))
check("symmetric, centre 0", near(dr.bf_rate(-0.6, 1.3, 0.5, 0.2), -dr.bf_rate(0.6, 1.3, 0.5, 0.2))
      and dr.bf_rate(0.0) == 0.0)
check("monotonic for every preset and axis",
      all(all(dr.axis_rate(dr.preset_values(n), a, s0) <= dr.axis_rate(dr.preset_values(n), a, s1) + 1e-9
              for s0, s1 in zip(grid, grid[1:])) for n in dr.PRESETS for a in dr.AXES))
check("3D throttle defaults == play_drone.throttle_3d",
      all(near(dr.throttle_3d(s), pdr.throttle_3d(s)) for s in grid))
check("3D throttle expo keeps the ends, softens the centre",
      near(dr.throttle_3d(1.0, 2.5, 1.5, 0.5), 2.5) and near(dr.throttle_3d(-1.0, 2.5, 1.5, 0.5), -1.5)
      and dr.throttle_3d(0.3, 2.5, 1.5, 0.5) < dr.throttle_3d(0.3, 2.5, 1.5, 0.0))
check("stick_for_thrust inverts throttle_3d (with expo)",
      near(dr.throttle_3d(pdr.stick_for_thrust(1.0, 2.5, 0.4), 2.5, 1.5, 0.4), 1.0, 1e-6))

print("\n=== 3. validation / 検証 ===")
check("clamped to the range", dr.clamp_value("roll_rc_rate", 9.0) == 2.55 and dr.clamp_value("dead_zone", -1) == 0.0)
check("super rate capped below 1 (no division blow-up)", dr.clamp_value("yaw_super_rate", 1.0) == 0.95)
for bad in ("x", None, float("nan"), float("inf")):
    try:
        dr.clamp_value("roll_expo", bad)
        ok = False
    except (TypeError, ValueError):
        ok = True
    check("rejects %r" % (bad,), ok)
try:
    dr.clamp_value("nope", 1.0)
    ok = False
except ValueError:
    ok = True
check("rejects an unknown key", ok)
c = dr.clean({"roll_rc_rate": "1.5", "pitch_expo": "bad", "evil": 3, "cam_fov": 500})
check("clean: strings parsed, bad / unknown dropped, clamped",
      c["roll_rc_rate"] == 1.5 and c["pitch_expo"] == D["pitch_expo"] and "evil" not in c and c["cam_fov"] == 150.0)
check("every default inside its limits", all(dr.LIMITS[k][0] <= v <= dr.LIMITS[k][1] for k, v in D.items()))
check("every preset key known and in range (no silent clamping)",
      all(set(p) <= set(D) and all(dr.LIMITS[k][0] <= v <= dr.LIMITS[k][1] for k, v in p.items())
          for p in dr.PRESETS.values()))
for name in ("", "  ", "Freestyle", "racing", "初心者", "custom"):
    try:
        dr.clean_name(name)
        ok = False
    except ValueError:
        ok = True
    check("preset name %r refused" % name, ok)
check("long name trimmed to 40", len(dr.clean_name("x" * 90)) == 40)

print("\n=== 4. presets / プリセット ===")
want = {"beginner": (380, 420), "betaflight": (660, 675), "freestyle": (800, 900), "racing": (580, 620),
        "cinematic": (250, 350), "snappy": (980, 1020)}
check("six presets with EN + JA labels", set(dr.PRESETS) == set(want) == set(dr.PRESET_LABELS)
      and all(len(v) == 2 and all(v) for v in dr.PRESET_LABELS.values()))
for n, (lo, hi) in want.items():
    m = dr.max_rates(dr.preset_values(n))
    check("%s: roll / pitch max in %d..%d deg/s" % (n, lo, hi), lo <= m["roll"] <= hi and lo <= m["pitch"] <= hi, m)
r = dr.preset_values("racing")
check("racing is near-linear (low expo, low super rate)", r["roll_expo"] <= 0.1 and r["roll_super_rate"] <= 0.45)
cin, beg = dr.preset_values("cinematic"), dr.preset_values("beginner")
check("cinematic and beginner: more expo than the default",
      cin["roll_expo"] > D["roll_expo"] and beg["roll_expo"] > D["roll_expo"])
check("beginner ANGLE gentler than the default",
      beg["angle_max_tilt"] < D["angle_max_tilt"] and beg["angle_max_speed"] < D["angle_max_speed"])
check("match_preset finds each built-in", all(dr.match_preset(dr.preset_values(n)) == n for n in dr.PRESETS))
check("unknown preset -> None", dr.preset_values("nope") is None)

print("\n=== 5. file round trip + watcher / ファイルと監視 ===")
st = dr.read()
check("missing file -> defaults, preset betaflight", st["values"] == D and st["preset"] == "betaflight")
with open(dr.PATH, "w") as fh:
    fh.write("{broken")
check("broken file -> defaults", dr.read()["values"] == D)
w = dr.Watcher(every=1.0)
s1, e1 = dr.apply_request({"preset": "freestyle"})
check("POST preset -> saved, active freestyle", s1["preset"] == "freestyle" and e1 is None
      and json.load(open(dr.PATH))["preset"] == "freestyle")
os.utime(dr.PATH, (time.time() + 5, time.time() + 5))
got = w.poll(100.0)
check("watcher sees the change", got is not None and got["preset"] == "freestyle")
check("watcher waits ~1 s between looks", w.poll(100.5) is None)
check("watcher: same mtime -> nothing", w.poll(102.0) is None)
s2, _ = dr.apply_request({"values": {"roll_rc_rate": 1.35, "bogus": 1}})
check("a changed value -> custom", s2["preset"] == "custom" and s2["values"]["roll_rc_rate"] == 1.35
      and s2["values"]["pitch_rc_rate"] == dr.preset_values("freestyle")["pitch_rc_rate"])
s3, e3 = dr.apply_request({"save_preset": "My quad"})
check("save as custom preset -> active is that name", e3 is None and s3["preset"] == "My quad"
      and "My quad" in s3["user_presets"])
s4, e4 = dr.apply_request({"save_preset": "Racing"})
check("built-in name refused with an error", bool(e4) and "Racing" not in s4["user_presets"])
s5, _ = dr.apply_request({"reset": True})
check("reset -> defaults (user presets kept)", s5["values"] == D and "My quad" in s5["user_presets"])
s6, _ = dr.apply_request({"preset": "My quad"})
check("user preset loads", s6["values"]["roll_rc_rate"] == 1.35 and s6["preset"] == "My quad")
_, e7 = dr.apply_request({"preset": "nope"})
check("unknown preset -> error, values kept", bool(e7) and dr.read()["preset"] == "My quad")
s8, _ = dr.apply_request({"delete_preset": "My quad"})
check("delete preset", "My quad" not in s8["user_presets"] and s8["preset"] == "custom")
api = dr.api_state()
check("api_state: six presets with max deg/s, schema for every key",
      len(api["presets"]) == 6 and all(set(p["max_dps"]) == set(dr.AXES) for p in api["presets"])
      and {p["key"] for p in api["params"]} == set(D) and all(p["help_ja"] for p in api["params"]))
check("api_state is JSON", bool(json.dumps(api)))

print("\n=== 6. dashboard /api/drone_rates ===")
import dashboard  # noqa: E402
cl = dashboard.app.test_client()
os.remove(dr.PATH)
r = cl.get("/api/drone_rates").get_json()
check("GET: defaults, betaflight, 667 deg/s", r["values"] == D and r["preset"] == "betaflight"
      and near(r["max_dps"]["roll"], 666.7, 0.05) and r["error"] is None)
r = cl.post("/api/drone_rates", json={"preset": "snappy"}).get_json()
check("POST preset snappy -> 1000 deg/s", r["preset"] == "snappy" and near(r["max_dps"]["roll"], 1000.0, 0.5))
r = cl.post("/api/drone_rates", json={"values": {"cam_fov": 999, "yaw_expo": "x"}}).get_json()
check("POST values clamped / bad dropped -> custom", r["values"]["cam_fov"] == 150.0
      and r["values"]["yaw_expo"] == dr.preset_values("snappy")["yaw_expo"] and r["preset"] == "custom")
r = cl.post("/api/drone_rates", json={"save_preset": ""}).get_json()
check("POST empty preset name -> error", bool(r["error"]))
r = cl.post("/api/drone_rates", data="not json", content_type="text/plain").get_json()
check("POST garbage -> unchanged, no crash", r["preset"] == "custom")

print("\n=== 7. FlightSim with other rates / 別のレートで飛ぶ ===")
sim = pdr.FlightSim(spawn=(0, 0, 100), mode="acro", wind=0.0, seed=1)
check("FlightSim default rates == defaults", sim.rates == D)
rates, th = sim.targets({"thr": 1.0, "yaw": 1.0, "pitch": 1.0, "roll": 1.0})
check("default ACRO targets unchanged (667, -667, 667 deg/s; 2.5 g)",
      near(rates[0], 666.67, 0.01) and near(rates[1], -666.67, 0.01) and near(rates[2], 666.67, 0.01)
      and near(th, 2.5 * pdr.MASS * pdr.G * sim.battery.factor(), 1e-6))
sim.set_rates(dr.preset_values("snappy"))
rates, th = sim.targets({"thr": -1.0, "yaw": 1.0, "pitch": 0.0, "roll": 1.0})
check("snappy live: 1000 deg/s roll, 867 yaw, -2.5 g reverse",
      near(rates[0], 1000.0, 0.5) and near(rates[2], 866.7, 0.1)
      and near(th, -2.5 * pdr.MASS * pdr.G * sim.battery.factor(), 1e-6))
sim.set_rates(dr.preset_values("cinematic"))
hs = sim.hover_stick()
check("hover stick with throttle expo really hovers (thrust = 1 g)",
      near(pdr.throttle_3d(hs, 1.8, 0.8, 0.4) * sim.battery.factor(), 1.0, 1e-6), hs)
a = pdr.FlightSim(spawn=(0, 0, 100), mode="angle", wind=0.0, seed=1)
b = pdr.FlightSim(spawn=(0, 0, 100), mode="angle", wind=0.0, seed=1, rates=dr.preset_values("cinematic"))
for s_ in (a, b):
    for _ in range(300):
        s_.step(1.0 / 30.0, {"thr": 0.0, "yaw": 0.0, "pitch": 1.0, "roll": 0.0})
va, vb = math.hypot(*a.vel[:2]), math.hypot(*b.vel[:2])
check("ANGLE max speed follows the setting (12 vs 6 m/s)", near(va, 12.0, 1.0) and near(vb, 6.0, 0.6), (va, vb))
check("ANGLE tilt limited by the setting (cinematic <= 18 deg)",
      abs(b.rotation()[0]) <= 18.5 and abs(b.rotation()[2]) <= 18.5, b.rotation())

print("\n=== 8. the window: live reload + OSD note / ウィンドウの即時反映 ===")
import carla  # noqa: E402, F401
import pygame  # noqa: E402


class FakeClient(object):
    def __init__(self, *a):
        pass

    def set_timeout(self, t):
        pass


import carla as _carla  # noqa: E402
orig_client = _carla.Client
_carla.Client = FakeClient
try:
    dr.apply_request({"reset": True})
    args = types.SimpleNamespace(host="127.0.0.1", port=2000, res="640x360", fps=60, fpv_fov=None, uptilt=None,
                                 mode="angle", view="fpv", wind=0.0, spawn_height=30.0, spawn="", no_analog=True,
                                 pad=None, snapshot="", snapshot_after=6.0, duration=0.0)
    win = pdr.Window(args)
    check("window starts with the file's rates; camera from the file", win.sim.rates == D
          and win.uptilt == 25.0 and win.fpv_fov == 120.0)
    win.cam_view = "fpv"
    dr.apply_request({"preset": "racing"})
    os.utime(dr.PATH, (time.time() + 9, time.time() + 9))
    now = time.time() + 10.0
    check("load_rates applies the change", win.load_rates(now) and win.sim.rates == dr.preset_values("racing"))
    check("OSD note 'rates: Racing' for a few seconds", win.rates_note == "rates: Racing"
          and win.rates_note_until > now)
    check("new uptilt / lens -> FPV camera rebuilt", win.cam_view is None and win.uptilt == 40.0
          and win.fpv_fov == 130.0)
    win.draw(1.0)
    check("draws with the note (no error)", True)
    ax = {"lx": 0.07, "ly": 0.0, "rx": 0.0, "ry": 0.0}
    check("stick dead zone from the rates (0.05 lets 0.07 through)",
          pdr.pad_sticks(ax, win.sim.rates["dead_zone"])["yaw"] > 0.0 and pdr.pad_sticks(ax)["yaw"] == 0.0)
    win.args.uptilt, win.args.fpv_fov = 33.0, 111.0      # as if given on the command line / 引数で指定
    check("--uptilt / --fpv-fov override the file", win.uptilt == 33.0 and win.fpv_fov == 111.0)
    pygame.quit()
finally:
    _carla.Client = orig_client

shutil.rmtree(TMP, ignore_errors=True)
print("\n%d failure(s)" % len(FAILS))
for f_ in FAILS:
    print("  - " + f_)
sys.exit(1 if FAILS else 0)

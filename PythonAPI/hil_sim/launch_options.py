"""Launch options of the rig: one schema for the launcher, the dashboard and
the web UI.

Each option maps to a run_pipeline.py flag. ``live`` says what happens when
it changes while the simulation runs:

- ``live``    applied at once (traffic and pods restart, CARLA keeps running)
- ``map``     a map switch (the clients restart, CARLA keeps running)
- ``restart`` the whole simulation restarts (CARLA too)

  python3 launch_options.py      prints the schema and the saved options

起動オプションの定義（ランチャー・ダッシュボード・Web UI 共通）。
"""

import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
CARLA_ROOT = os.path.dirname(os.path.dirname(HERE))
SAVED_PATH = os.path.join(HERE, "launch_options.json")      # last options (git-ignored) / 前回の値

# key, flag, type, default, group, label, help, live, extra
# type: int | float | bool (store_true flag) | nbool (store_true "--no-x": on = flag absent) |
#       choice | str | map | vehicle
SCHEMA = [
    # world / ワールド
    {"key": "map", "flag": "--map", "type": "map", "default": "OitaKosen", "group": "world",
     "label": "Map", "help": "the map loaded at start", "live": "map"},
    {"key": "vehicles", "flag": "--vehicles", "type": "int", "default": 10, "min": 0, "max": 150,
     "group": "traffic", "label": "Cars", "help": "NPC cars driving on their own", "live": "live"},
    {"key": "walkers", "flag": "--walkers", "type": "int", "default": 10, "min": 0, "max": 200,
     "group": "traffic", "label": "Pedestrians", "help": "walkers on the pavements", "live": "live"},
    {"key": "cyclists", "flag": "--cyclists", "type": "int", "default": 3, "min": 0, "max": 40,
     "group": "traffic", "label": "Cyclists", "help": "bicycles with riders, on top of the cars", "live": "live"},
    {"key": "traffic", "flag": "--no-traffic", "type": "nbool", "default": True, "group": "traffic",
     "label": "NPC traffic", "help": "cars, walkers and cyclists (off: an empty world)", "live": "live"},
    {"key": "delivery", "flag": "--delivery", "type": "int", "default": 3, "min": 0, "max": 10,
     "group": "delivery", "label": "Delivery pods", "help": "car + drone delivery vans (0 = none)", "live": "live"},
    {"key": "minipod_hubs", "flag": "--minipod-hubs", "type": "int", "default": 0, "min": 0, "max": 6,
     "group": "delivery", "label": "Mini-pod hubs",
     "help": "LastMile hubs that deliver with mini pods (in addition to the drone pods)", "live": "live"},
    # LastMile charging stations: "random" = the sim places charge_stations of
    # them on free ground beside a road; "manual" = every spot placed on the
    # Delivery page's City Map for this map (data/delivery_zones.json "charge").
    # 0 (random) or no spots (manual) = off: the old road-side chargers.
    # run_pipeline.py turns these into delivery_sim's --charge-stations N --charge-mode.
    # LastMile 充電ステーション：random はシミュが配置、manual は地図に置いた地点
    {"key": "charge_mode", "flag": "--charge-mode", "type": "choice", "default": "random",
     "choices": ["random", "manual"], "group": "delivery", "label": "Charging stations",
     "help": "random: the sim places them on free ground beside a road; manual: the spots placed "
             "on the Delivery map", "live": "live"},
    {"key": "charge_stations", "flag": "--charge-stations", "type": "int", "default": 0, "min": 0,
     "max": 12, "group": "delivery", "label": "Charging stations (random)",
     "help": "how many the sim places (0 = off: the road-side chargers)", "live": "live"},
    {"key": "drone_cams", "flag": "--drone-cams", "type": "bool", "default": True, "group": "delivery",
     "label": "Drone camera wall", "help": "a window with one camera per flying drone", "live": "live"},
    {"key": "policy_nav", "flag": "--policy-nav", "type": "choice", "default": "off",
     "choices": ["off", "latest"], "group": "delivery", "label": "Drone RL flight",
     "help": "fly delivery drones with the trained RecurrentPPO brain (off: rule-based)", "live": "live"},
    {"key": "policy_porter", "flag": "--policy-porter", "type": "choice", "default": "off",
     "choices": ["off", "latest"], "group": "delivery", "label": "Mini Pod RL (porter bots)",
     "help": "drive the LMH-3 hubs' Mini Pods with the trained porter brain on the sidewalks (off: kerb-side paths)",
     "live": "restart"},
    {"key": "policy_drive", "flag": "--policy-drive", "type": "choice", "default": "off",
     "choices": ["off", "latest"], "group": "delivery", "label": "Pod RL driving",
     "help": "drive LastMile pods with the trained SAC brain (off: BasicAgent)", "live": "live"},
    {"key": "paper1_recovery", "flag": "--paper1-recovery", "type": "choice", "default": "off",
     "choices": ["off", "B0", "B1", "B2", "B3", "B4", "B5"], "group": "delivery", "label": "Drone after drop: code or AI",
     "help": "where each drone goes after its drop (pod, the pod's next stop or a charger), "
             "decided by a Paper 1 method (B4 = proposed; off: the sim's own rule)", "live": "live"},
    {"key": "paper1_seed", "flag": "--paper1-seed", "type": "choice", "default": "0",
     "choices": ["0", "1", "2"], "group": "delivery", "label": "Paper 1 training seed",
     "help": "which trained network B1-B4 use (B4 runs on that seed's B2)", "live": "live"},
    # driving / 運転
    # what the player does (2026-11-24; replaces the old "manual_control" on/off, which
    # clean() migrates): none = no car of yours (the CARLA window is the main view),
    # driving = the driving window, delivery = play a LastMile pod + its drone
    # (play_delivery.py), drone = a free-roam FPV drone (play_drone.py, 2026-11-24).
    # to_argv turns it into --no-manual-control / --play-delivery / --play-drone.
    # プレイモード（旧 manual_control を置き換え、clean() で移行）。drone = ドローン自由飛行
    {"key": "play_mode", "flag": "--play-mode", "type": "choice", "default": "driving",
     "choices": ["none", "driving", "delivery", "drone"], "group": "driving", "label": "Play mode",
     "help": "none: no car of yours (the CARLA window is the main view, Q / E follow the pods and "
             "drones); driving: your car with the wheel / keyboard; delivery: play a LastMile pod "
             "and its drone with a gamepad or the keyboard; drone: fly a free-roam FPV drone "
             "(ANGLE / ACRO 3D, first / third person)", "live": "restart"},
    {"key": "start_vehicle", "flag": "--start-vehicle", "type": "vehicle", "default": "vehicle.mazda.rx7",
     "group": "driving", "label": "Your car", "help": "the car you start in (Backspace cycles in game)",
     "live": "live"},
    {"key": "ffb", "flag": "--ffb", "type": "bool", "default": True, "group": "driving",
     "label": "Force feedback", "help": "G923 wheel force feedback", "live": "live"},
    # driving input (2026-11-30; replaces the old "keyboard" bool, migrated in clean())
    # 運転の入力（旧 keyboard を置き換え、clean() で移行）
    {"key": "drive_input", "flag": "--drive-input", "type": "choice", "default": "auto",
     "choices": ["auto", "wheel", "gamepad", "keyboard"], "group": "driving", "label": "Driving input",
     "help": "auto: the G923 wheel, else a gamepad, else the keyboard; wheel / gamepad: that device "
             "even when the other is plugged in (keyboard if it is missing); keyboard: W/A/S/D only. "
             "The keyboard always works too", "live": "restart"},
    {"key": "autopilot", "flag": "--autopilot", "type": "bool", "default": False, "group": "driving",
     "label": "Start on autopilot", "help": "your car drives itself until you press P", "live": "restart"},
    # environment / 環境
    {"key": "weather_cycle", "flag": "--no-weather-cycle", "type": "nbool", "default": True,
     "group": "environment", "label": "Day/night + weather", "help": "24 h in 5 min, rain sometimes",
     "live": "live"},
    {"key": "traction_fx", "flag": "--no-traction-fx", "type": "nbool", "default": True,
     "group": "environment", "label": "Skid marks", "help": "marks behind sliding tyres", "live": "live"},
    {"key": "road_overlay", "flag": "--no-road-overlay", "type": "nbool", "default": True,
     "group": "environment", "label": "Road logic overlay",
     "help": "O key / dashboard card: the road logic the AI uses, drawn around your car", "live": "live"},
    # display / 表示
    {"key": "control_res", "flag": "--res", "type": "choice", "default": "1080p",
     "choices": ["720p", "1080p", "1440p", "4k"], "group": "display", "label": "Driving window",
     "help": "resolution of your view", "live": "restart"},
    {"key": "fov", "flag": "--fov", "type": "float", "default": 100.0, "min": 60, "max": 130,
     "group": "display", "label": "Field of view", "help": "degrees", "live": "restart"},
    {"key": "carla_window", "flag": "--offscreen", "type": "nbool", "default": True, "group": "display",
     "label": "CARLA window",
     "help": "the CarlaUE4 window (off: CARLA renders off-screen, -RenderOffScreen; your driving / "
             "delivery / drone window and the sensor views still work, less GPU; with Play mode "
             "\"none\" there is then nothing to watch except the dashboard)", "live": "restart"},
    {"key": "screens", "flag": "--screens", "type": "choice", "default": "single",
     "choices": ["single", "triple"], "group": "display", "label": "Screens",
     "help": "triple: your view across 3 side-by-side monitors (5760×1080)", "live": "restart"},
    {"key": "screen_layout", "flag": "--screen-layout", "type": "choice", "default": "angled",
     "choices": ["angled", "flat"], "group": "display", "label": "3-screen layout",
     "help": "angled: side monitors turned towards you (a camera per screen); flat: in one line",
     "live": "restart"},
    {"key": "triple_fov", "flag": "--triple-fov", "type": "float", "default": 150.0, "min": 90, "max": 210,
     "group": "display", "label": "3-screen field of view", "help": "degrees across all three screens",
     "live": "restart"},
    {"key": "fps", "flag": "--fps", "type": "int", "default": 60, "min": 0, "max": 240,
     "group": "display", "label": "Frame cap", "help": "driving window FPS limit, 0 = no limit "
     "(it cannot show more new frames than the simulation rate)", "live": "restart"},
    # the server's real frame rate: steps per second of the tick master, paced to real
    # time (generate_traffic.py --sim-fps) / サーバの実際のフレームレート（実時間に合わせる）
    {"key": "sim_fps", "flag": "--sim-fps", "type": "int", "default": 30, "min": 20, "max": 144,
     "group": "display", "label": "Simulation rate", "help": "CARLA frames (simulation steps) per second, "
     "kept in real time; if the PC cannot keep up, the world runs slower than real time", "live": "restart"},
    # fast-forward: the same simulated steps with less sleep between them, so physics and
    # recorded data are unchanged (generate_traffic.py --sim-speed) / 早送り（物理・データは不変）
    {"key": "sim_speed", "flag": "--sim-speed", "type": "float", "default": 1.0, "min": 0, "max": 8,
     "group": "display", "label": "Fast-forward", "help": "simulated time per real second: 1 = real time, "
     "4 = four times faster (the windows play like a sped-up film), 0 = as fast as the PC can; each step "
     "is the same, so physics and recorded data do not change; not for driving yourself", "live": "restart"},
    {"key": "sensor_viewer", "flag": "--no-sensor-viewer", "type": "nbool", "default": False,
     "group": "display", "label": "Sensor viewer", "help": "camera / LiDAR / depth window", "live": "live"},
    # advanced / 詳細
    {"key": "hybrid", "flag": "--no-hybrid", "type": "nbool", "default": True, "group": "advanced",
     "label": "Hybrid physics", "help": "full physics only near you (much less CPU; off on keep-left maps)",
     "live": "restart"},
    {"key": "gpu", "flag": "--gpu", "type": "choice", "default": "auto", "choices": ["auto", "nvidia", "off"],
     "group": "advanced", "label": "NVIDIA offload", "help": "render CARLA on the dGPU", "live": "restart"},
    {"key": "carla_args", "flag": "--carla-args", "type": "str", "default": "", "group": "advanced",
     "label": "CARLA arguments", "help": 'e.g. "-quality-level=Low"', "live": "restart"},
    {"key": "delivery_args", "flag": "--delivery-args", "type": "str", "default": "", "group": "advanced",
     "label": "Delivery options", "help": 'e.g. "--drone-prob 0.7"', "live": "restart"},
    {"key": "log", "flag": "--no-log", "type": "nbool", "default": True, "group": "advanced",
     "label": "Session logging", "help": "telemetry CSV of every drive", "live": "restart"},
]
BY_KEY = {o["key"]: o for o in SCHEMA}
GROUPS = [("world", "World"), ("traffic", "Traffic"), ("delivery", "Delivery"), ("driving", "Driving"),
          ("environment", "Environment"), ("display", "Display"), ("advanced", "Advanced")]


def defaults():
    return {o["key"]: o["default"] for o in SCHEMA}


PLAY_ARGV = {"none": ["--no-manual-control"], "driving": [],
             "delivery": ["--no-manual-control", "--play-delivery"],
             "drone": ["--no-manual-control", "--play-drone"]}


def clean(opts):
    """Known keys only, each coerced to its type and range. An old saved
    ``manual_control`` (bool) becomes ``play_mode`` (True: driving, False:
    none) unless ``play_mode`` is given. / 型と範囲を整える（旧 manual_control を移行）。"""
    out = defaults()
    opts = dict(opts or {})
    if "manual_control" in opts and opts.get("play_mode") is None:
        mc = opts["manual_control"]
        on = mc.lower() in ("1", "true", "yes", "on") if isinstance(mc, str) else bool(mc)
        opts["play_mode"] = "driving" if on else "none"
    # old saved "keyboard" (bool) -> drive_input / 旧 keyboard を drive_input へ
    if "keyboard" in opts and opts.get("drive_input") is None:
        kb = opts["keyboard"]
        on = kb.lower() in ("1", "true", "yes", "on") if isinstance(kb, str) else bool(kb)
        opts["drive_input"] = "keyboard" if on else "auto"
    for k, v in opts.items():
        o = BY_KEY.get(k)
        if o is None or v is None:
            continue
        t = o["type"]
        try:
            if t == "int":
                v = int(round(float(v)))
            elif t == "float":
                v = float(v)
            elif t in ("bool", "nbool"):
                v = bool(v) if not isinstance(v, str) else v.lower() in ("1", "true", "yes", "on")
            elif t == "choice":
                v = str(v) if str(v) in o["choices"] else o["default"]
            else:
                v = str(v)
        except (TypeError, ValueError):
            continue
        if "min" in o and isinstance(v, (int, float)):
            v = max(o["min"], min(o["max"], v))
        out[k] = v
    return out


def to_argv(opts):
    """run_pipeline.py arguments for these options. / run_pipeline.py の引数。"""
    o, argv = clean(opts), []
    for s in SCHEMA:
        v, t = o[s["key"]], s["type"]
        if s["key"] == "play_mode":
            argv += PLAY_ARGV[v]
        elif t == "bool":
            if v:
                argv.append(s["flag"])
        elif t == "nbool":
            if not v:
                argv.append(s["flag"])
        elif t in ("str", "map", "vehicle") and v == "":
            continue
        elif s["key"] in ("policy_nav", "policy_drive", "policy_porter", "paper1_recovery") and v == "off":
            continue
        elif s["key"] == "drive_input" and v == "auto":
            continue
        elif s["key"] == "paper1_seed" and o.get("paper1_recovery", "off") == "off":
            continue
        elif t == "str" and str(v).startswith("-"):
            # "--delivery-args --policy-nav-route" / "--carla-args -quality-level=Low": argparse
            # reads a value starting with "-" as an option -> pass it as --flag=value.
            # "-" で始まる値は --flag=value で渡す（argparse が別オプションと解釈するため）。
            argv.append("%s=%s" % (s["flag"], v))
        else:
            argv += [s["flag"], str(v)]
    return argv


PRESETS_PATH = os.path.join(HERE, "launch_presets.json")


def presets(path=None):
    """Launch presets (launch_presets.json): [{key, label, label_ja, help, options}], options = the
    defaults with the preset's values, cleaned like saved options. / 起動プリセット"""
    try:
        with open(path or PRESETS_PATH) as fh:
            raw = json.load(fh)
    except (OSError, ValueError):
        return []
    out = []
    for k, p in raw.items():
        if k.startswith("_") or not isinstance(p, dict):
            continue
        opts = dict(defaults())
        opts.update(p.get("options") or {})
        out.append({"key": k, "label": p.get("label", k), "label_ja": p.get("label_ja", ""),
                    "help": p.get("help", ""), "options": clean(opts)})
    return out


def load_saved(path=None):
    # SAVED_PATH read at call time, so tests that move it never touch the real
    # file / 呼び出し時に読む（テストが実ファイルを上書きしない）
    path = path or SAVED_PATH
    try:
        with open(path) as fh:
            return clean(json.load(fh))
    except (OSError, ValueError):
        return defaults()


def save(opts, path=None):
    path = path or SAVED_PATH
    tmp = path + ".tmp"
    with open(tmp, "w") as fh:
        json.dump(clean(opts), fh, indent=2)
    os.replace(tmp, path)


def catalog():
    """Maps and cars to pick from. / 選べるマップと車。"""
    import map_switch
    maps = map_switch.build_cycle(map_switch.installed_maps(os.path.join(CARLA_ROOT, "CarlaUE4", "Content")))
    own_maps = {}
    try:
        for m in json.load(open(os.path.join(HERE, "maps", "maps.json"))).values():
            if isinstance(m, dict) and m.get("name"):
                own_maps[m["name"]] = m.get("package", "")
    except (OSError, ValueError):
        pass
    cars = []
    try:
        for k, c in json.load(open(os.path.join(HERE, "cars", "cars.json"))).items():
            # npc_only vehicles (the Oita bus) are not a car to drive / 自車にはしない
            if isinstance(c, dict) and c.get("make") and not c.get("npc_only"):
                cars.append({"id": "vehicle.%s.%s" % (c["make"], c["model"]), "name": c.get("name", k),
                             "own": True})
    except (OSError, ValueError):
        pass
    try:
        for k in json.load(open(os.path.join(HERE, "cars", "carla_views.json"))):
            if k.startswith("vehicle."):
                cars.append({"id": k, "name": k.split(".", 1)[1].replace(".", " "), "own": False})
    except (OSError, ValueError):
        pass
    return {"maps": [{"name": m, "own": m in own_maps, "package": own_maps.get(m, "Carla")} for m in maps],
            "cars": cars}


def self_test():
    d = defaults()
    a = to_argv(d)
    assert "--map" in a and a[a.index("--vehicles") + 1] == "10" and "--ffb" in a and "--no-sensor-viewer" in a
    assert "--no-traffic" not in a and "--keyboard" not in a and "--carla-args" not in a
    c = clean({"vehicles": "300", "ffb": "false", "control_res": "8k", "junk": 1, "traffic": False})
    assert c["vehicles"] == 150 and c["ffb"] is False and c["control_res"] == "1080p" and "junk" not in c
    assert "--no-traffic" in to_argv(c) and "--ffb" not in to_argv(c)
    c = clean({"charge_mode": "everywhere", "charge_stations": 40})
    assert c["charge_mode"] == "random" and c["charge_stations"] == 12
    assert d["charge_mode"] == "random" and d["charge_stations"] == 0
    assert "--policy-nav" not in a and "--policy-drive" not in a
    cn = clean({"policy_nav": "latest", "policy_drive": "latest"})
    an = to_argv(cn)
    assert "--policy-nav" in an and an[an.index("--policy-nav") + 1] == "latest"
    assert "--policy-drive" in an and an[an.index("--policy-drive") + 1] == "latest"
    # play mode / プレイモード
    assert d["play_mode"] == "driving" and "--no-manual-control" not in a and "--play-delivery" not in a
    assert "--play-mode" not in a
    an = to_argv({"play_mode": "none"})
    assert "--no-manual-control" in an and "--play-delivery" not in an
    ad = to_argv({"play_mode": "delivery"})
    assert "--no-manual-control" in ad and "--play-delivery" in ad and "--play-mode" not in ad
    assert clean({"manual_control": False})["play_mode"] == "none"
    assert clean({"manual_control": True})["play_mode"] == "driving"
    assert clean({"manual_control": "false"})["play_mode"] == "none"
    assert clean({"manual_control": False, "play_mode": "delivery"})["play_mode"] == "delivery"
    assert clean({"play_mode": "flying"})["play_mode"] == "driving"
    adr = to_argv({"play_mode": "drone"})
    assert "--no-manual-control" in adr and "--play-drone" in adr and "--play-delivery" not in adr
    assert "manual_control" not in clean({"manual_control": False})
    # driving input / 運転の入力
    assert d["drive_input"] == "auto" and "--drive-input" not in a
    ag = to_argv({"drive_input": "gamepad"})
    assert ag[ag.index("--drive-input") + 1] == "gamepad"
    assert clean({"keyboard": True})["drive_input"] == "keyboard"
    assert clean({"keyboard": "false"})["drive_input"] == "auto"
    assert clean({"keyboard": True, "drive_input": "wheel"})["drive_input"] == "wheel"
    assert "keyboard" not in clean({"keyboard": True})
    assert clean({"drive_input": "joystick"})["drive_input"] == "auto"
    print("launch_options self-test OK")


if __name__ == "__main__":
    import sys
    if sys.argv[1:] == ["--test"]:
        self_test()
    else:
        print(json.dumps({"schema": SCHEMA, "saved": load_saved()}, indent=1)[:3000])

#!/usr/bin/env python3
"""World keys from every window (world_keys.py, ue_keys.py); no CARLA, no X server.

  ../../carla-venv/bin/python tests/test_world_keys.py

Checks: the default keys map to the world actions; each action writes the right
control file (road_overlay.json "on", weather_cycle.json "force", the pod-camera
command, a pipeline map request), all redirected to a temp folder; a pygame
window's own keys win; Unreal's spectator keys are never grabbed in CarlaUE4.
どのウインドウからでも使える世界のキーのテスト（CARLA・X 不要）。
"""
import json
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
os.environ.setdefault("SDL_VIDEODRIVER", "dummy")

import keybinds  # noqa: E402
import pipeline_control as pc  # noqa: E402
import road_overlay  # noqa: E402
import ue_keys  # noqa: E402
import weather_cycle  # noqa: E402
import world_keys  # noqa: E402
from delivery import live as delivery_live  # noqa: E402

fails = []


def check(cond, msg):
    print(("ok   " if cond else "FAIL ") + msg)
    if not cond:
        fails.append(msg)


tmp = tempfile.mkdtemp(prefix="world_keys_")
road_overlay.CONTROL_PATH = os.path.join(tmp, "road_overlay.json")
road_overlay.STATUS_PATH = os.path.join(tmp, "road_overlay_status.json")
weather_cycle.SETTINGS_PATH = os.path.join(tmp, "weather_cycle.json")
weather_cycle.load_settings.__defaults__ = (weather_cycle.SETTINGS_PATH,)
weather_cycle.save_settings.__defaults__ = (weather_cycle.SETTINGS_PATH,)
delivery_live.DEFAULT_DIR = os.path.join(tmp, "live")
pc.CONTROL_PATH = os.path.join(tmp, "pipeline_control.json")
pc.STATE_PATH = os.path.join(tmp, "pipeline_state.json")
keybinds.KEYBINDS_PATH = os.path.join(tmp, "keybinds.json")      # not there: defaults

# 1. default keys / 既定のキー
k = world_keys.keys_for(keybinds.defaults())
check((frozenset(), "o") in k["road_overlay"], "O = road overlay")
check((frozenset({"shift"}), "c") in k["weather_prev"], "Shift+C = previous weather")
check((frozenset(), "page down") in k["pod_cam_next"], "PgDn = next pod camera")
check(not keybinds.conflicts(keybinds.defaults())["keys"], "default bindings have no conflicts")

# 2. actions write their control files / 各操作が制御ファイルを書く
m = world_keys.run("road_overlay")
check(road_overlay.load_control()["on"] is True and "on" in m, "overlay turned on (%s)" % m)
world_keys.run("road_overlay")
check(road_overlay.load_control()["on"] is False, "overlay turned off again")
m = world_keys.run("weather_next")
check(json.load(open(weather_cycle.SETTINGS_PATH))["force"] == "clear", "weather auto -> clear (%s)" % m)
world_keys.run("weather_prev")
world_keys.run("weather_prev")
check(json.load(open(weather_cycle.SETTINGS_PATH))["force"] == "storm", "weather wraps auto -> storm")
world_keys.run("pod_cam_next")
cmds = [json.loads(l) for l in open(os.path.join(delivery_live.DEFAULT_DIR, "commands.jsonl"))]
check(cmds and cmds[-1] == {"cmd": "cam_cycle", "step": 1}, "pod camera command sent")
json.dump({"map": "OitaKosen"}, open(pc.STATE_PATH, "w"))
m = world_keys.run("map_next")
req = json.load(open(pc.CONTROL_PATH))
check(req.get("action") == "map" and req.get("map") and req["map"] != "OitaKosen", "map request: %s" % m)
check(world_keys.run("nonsense") is None, "unknown action -> None")

# 3. pygame windows: their own keys win / pygame 窓では自分のキーが優先
import pygame  # noqa: E402
pygame.init()


class Ev(object):
    def __init__(self, key, mod=0):
        self.key, self.mod = key, mod


road_overlay.update_control({"on": False})
pk = world_keys.PygameKeys(pygame, taken=[pygame.K_c])
check(pk.handle(Ev(pygame.K_o)) is not None and road_overlay.load_control()["on"], "pygame O toggles the overlay")
check(pk.handle(Ev(pygame.K_c)) is None, "a key the window uses (C) is left to it")
check(pk.handle(Ev(pygame.K_o, pygame.KMOD_CTRL)) is None, "Ctrl+O is not O")
check(world_keys.handle_viewer(pygame, Ev(pygame.K_q)) is None, "viewer: Q stays the viewer's quit key")

# 4. CarlaUE4 window: never the spectator keys / CarlaUE4 では観戦キーを取らない
plan = ue_keys.plan(keybinds.defaults())
check(not any(key in ue_keys.UE_SPECTATOR for _, key, _ in plan), "W A S D Q E not grabbed")
check(not any(a.startswith("pod_cam") for _, _, a in plan), "camera keys left to delivery_sim in the CARLA window (no double cycling)")
check(ue_keys.xname("page up") == "Prior" and ue_keys.xname("f5") == "F5", "X key names")

print("\n%d failure(s)" % len(fails))
sys.exit(1 if fails else 0)

"""World keys that work in every window, not only the driving window (no CARLA).

Some keys act on the whole world, not on your car, yet only the driving window
read them, so with play mode "none" / "delivery" / "drone" (no driving window)
they did nothing (2026-11-26: O in the CarlaUE4 window). The same actions, the
same keybinds.json keys, from any window:

  road_overlay              O          road logic overlay on / off (road_overlay.py)
  pod_cam_prev / _next      Q / E, PgUp / PgDn   CARLA window follows the previous /
                                       next pod or drone (delivery_sim "cam_cycle")
  weather_next / _prev      C / Shift+C   weather_cycle.json "force": auto -> clear ->
                                       partly -> cloudy -> rain -> storm (the helper keeps it)
  map_next / map_prev       F5 / Shift+F5   switch map through the pipeline (pipeline_control)

``run(aid)`` does one and returns the message to show (EN / JA). ``WINDOW_ACTIONS``
lists them; ue_keys.py (CarlaUE4 window), play_delivery.py, play_drone.py and the
viewer windows call it. The driving window keeps its own handlers.

どのウインドウからでも使える「世界」のキー（運転ウインドウ以外でも同じ操作）。
O: 道路ロジック表示、Q/E・PgUp/PgDn: 観戦カメラ、C/Shift+C: 天気、F5/Shift+F5: マップ切替。
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import keybinds  # noqa: E402

WINDOW_ACTIONS = ("road_overlay", "pod_cam_prev", "pod_cam_next", "weather_next", "weather_prev",
                  "map_next", "map_prev")
WEATHER = ("auto", "clear", "partly", "cloudy", "rain", "storm")


def keys_for(binds, aids=WINDOW_ACTIONS):
    """{action: [(mods frozenset, key name), ...]} from keybinds.json. / 割り当て"""
    out = {}
    for aid in aids:
        for spec in (binds.get(aid) or {}).get("keys", []):
            p = keybinds.parse_key(spec)
            if p is not None:
                out.setdefault(aid, []).append(p)
    return out


def load_binds():
    try:
        return keybinds.load(create=False)
    except Exception:                        # noqa: BLE001  (broken file: defaults)
        return keybinds.defaults()


def _overlay():
    import road_overlay
    on = road_overlay.toggle()
    msg = "Road logic overlay %s / 道路ロジック表示 %s" % ("on" if on else "off", "オン" if on else "オフ")
    if on and not road_overlay.helper_alive():
        msg += " (road_overlay.py not running / 未起動)"
    return msg


def _pod_cam(step):
    from delivery import live as delivery_live
    delivery_live.send_command(delivery_live.DEFAULT_DIR, {"cmd": "cam_cycle", "step": step})
    return "Pod camera: %s / ポッド追従カメラ: %s" % ("next" if step > 0 else "previous", "次" if step > 0 else "前")


def _weather(step):
    import weather_cycle
    s = weather_cycle.load_settings()
    cur = s.get("force", "auto")
    i = WEATHER.index(cur) if cur in WEATHER else 0
    s["force"] = WEATHER[(i + step) % len(WEATHER)]
    weather_cycle.save_settings(s)
    return "Weather: %s / 天気: %s" % (s["force"], s["force"])


def _map(step):
    import map_switch
    import pipeline_control as pc
    content = os.path.join(os.path.dirname(os.path.dirname(HERE)), "CarlaUE4", "Content")
    cycle = map_switch.build_cycle(map_switch.installed_maps(content))
    st = pc.read_json(pc.STATE_PATH) or {}
    cur = str(st.get("map") or "")
    names = [m.split("/")[-1] for m in cycle]
    if not names:
        return "No maps found / マップが見つかりません"
    i = names.index(cur) if cur in names else -1
    target = names[(i + step) % len(names)]
    pc.request(pc.CONTROL_PATH, "map", map=target)
    return "Switching map to %s / マップを %s に切替" % (target, target)


def run(aid):
    """Do one world action; the message to show, or None for an unknown id."""
    try:
        if aid == "road_overlay":
            return _overlay()
        if aid in ("pod_cam_prev", "pod_cam_next"):
            return _pod_cam(1 if aid.endswith("next") else -1)
        if aid in ("weather_next", "weather_prev"):
            return _weather(1 if aid.endswith("next") else -1)
        if aid in ("map_next", "map_prev"):
            return _map(1 if aid.endswith("next") else -1)
    except Exception as exc:                 # noqa: BLE001  (a key never kills a window)
        return "%s failed: %s / 失敗" % (aid, exc)
    return None


class PygameKeys(object):
    """For pygame windows: ``handle(event)`` runs the world action bound to the
    key (a key the window already uses wins: pass ``taken``). Rereads
    keybinds.json when it changes. / pygame ウインドウ用。"""

    def __init__(self, pygame, taken=()):
        self.pg, self.taken = pygame, set(taken)
        self.mtime, self.codes = -1.0, []

    def _load(self):
        try:
            m = os.path.getmtime(keybinds.KEYBINDS_PATH)
        except OSError:
            m = None
        if m == self.mtime:
            return
        self.mtime, self.codes = m, []
        for aid, specs in keys_for(load_binds()).items():
            for mods, key in specs:
                try:
                    code = self.pg.key.key_code(key)
                except ValueError:
                    continue
                if code not in self.taken:
                    self.codes.append((code, mods, aid))

    def handle(self, event):
        self._load()
        km = event.mod
        have = {"shift"} if km & self.pg.KMOD_SHIFT else set()
        if km & self.pg.KMOD_CTRL:
            have.add("ctrl")
        if km & self.pg.KMOD_ALT:
            have.add("alt")
        for code, mods, aid in self.codes:
            if event.key == code and set(mods) == have:
                return run(aid)
        return None


_VIEWER = []


def handle_viewer(pygame, event):
    """The viewer windows (sensor_viewer, drone_window, minipod_window): their own
    keys (Esc, Q, F11, H, Tab, 1-9) win; the message is printed, the effect shows
    in the camera. / ビューア窓用（自分のキーが優先）。"""
    if not _VIEWER:
        taken = [pygame.K_ESCAPE, pygame.K_q, pygame.K_F11, pygame.K_h, pygame.K_TAB] + \
            [pygame.K_1 + i for i in range(9)]
        _VIEWER.append(PygameKeys(pygame, taken))
    msg = _VIEWER[0].handle(event)
    if msg:
        print("[world_keys] %s" % msg, flush=True)
    return msg

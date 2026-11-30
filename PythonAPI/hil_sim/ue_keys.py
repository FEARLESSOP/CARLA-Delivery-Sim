#!/usr/bin/env python3
"""ue_keys.py - the world keys (world_keys.py) in the CarlaUE4 window.

  ../../carla-venv/bin/python ue_keys.py          (run_pipeline.py starts it)
  ../../carla-venv/bin/python ue_keys.py --test   (key-name table, no X server needed)

The CarlaUE4 window is Unreal's; no client sees its keyboard, so O (road logic
overlay), C / Shift+C (weather), F5 / Shift+F5 (map) and PgUp / PgDn (pod and
drone camera) only worked in the driving window. This helper grabs exactly
those keys (keybinds.json, reread when it changes) on the CarlaUE4 window
through X11 (ctypes + libX11, nothing to install): while that window has the
focus the keys come here, anywhere else they are untouched. Unreal's spectator
keys (W A S D Q E) are never grabbed, so the free camera keeps flying. The
message goes to the CarlaUE4 window itself (CARLA's draw_string shows only
there) and to the log. Windows are looked up again every 3 s, so a restarted
CARLA is picked up.

CarlaUE4 ウインドウで「世界」のキー（O・C・F5・PgUp/PgDn）を使えるようにする。
X11 で CarlaUE4 ウインドウにだけキーを登録（観戦カメラの W A S D Q E は取らない）。
"""
import argparse
import ctypes
import ctypes.util
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import keybinds  # noqa: E402
import world_keys  # noqa: E402

UE_SPECTATOR = {"w", "a", "s", "d", "q", "e"}     # Unreal's free camera / 観戦カメラ
# the CARLA window's pod / drone / porter camera keys are read by delivery_sim itself
# (delivery/hotkeys.py polls the keyboard state): grabbing them here too made one press
# cycle twice / カメラのキーは delivery_sim が直接読む（ここでも処理すると 2 回動く）
SKIP_ACTIONS = {"pod_cam_prev", "pod_cam_next"}
XNAMES = {"page up": "Prior", "page down": "Next", "escape": "Escape", "space": "space",
          "tab": "Tab", "backspace": "BackSpace", "delete": "Delete", "insert": "Insert",
          "home": "Home", "end": "End", "up": "Up", "down": "Down", "left": "Left", "right": "Right",
          ",": "comma", ".": "period", "/": "slash", "[": "bracketleft", "]": "bracketright",
          "`": "grave", ";": "semicolon", "'": "apostrophe", "-": "minus", "=": "equal"}
MODMASK = {"shift": 1, "ctrl": 4, "alt": 8}
LOCKS = (0, 2, 16, 18)                             # CapsLock / NumLock combinations
KEYPRESS = 2


def xname(key):
    """keybinds name -> X keysym name. / X のキー名"""
    if key in XNAMES:
        return XNAMES[key]
    if len(key) >= 2 and key[0] == "f" and key[1:].isdigit():
        return key.upper()
    return key


class XKeyEvent(ctypes.Structure):
    _fields_ = [("type", ctypes.c_int), ("serial", ctypes.c_ulong), ("send_event", ctypes.c_int),
                ("display", ctypes.c_void_p), ("window", ctypes.c_ulong), ("root", ctypes.c_ulong),
                ("subwindow", ctypes.c_ulong), ("time", ctypes.c_ulong), ("x", ctypes.c_int),
                ("y", ctypes.c_int), ("x_root", ctypes.c_int), ("y_root", ctypes.c_int),
                ("state", ctypes.c_uint), ("keycode", ctypes.c_uint), ("same_screen", ctypes.c_int)]


class XEvent(ctypes.Union):
    _fields_ = [("type", ctypes.c_int), ("xkey", XKeyEvent), ("pad", ctypes.c_long * 24)]


class XClassHint(ctypes.Structure):
    _fields_ = [("res_name", ctypes.c_void_p), ("res_class", ctypes.c_void_p)]   # X-owned: XFree them


class X11(object):
    def __init__(self):
        self.x = ctypes.cdll.LoadLibrary(ctypes.util.find_library("X11") or "libX11.so.6")
        x = self.x
        x.XOpenDisplay.restype = ctypes.c_void_p
        x.XDefaultRootWindow.restype = ctypes.c_ulong
        x.XDefaultRootWindow.argtypes = [ctypes.c_void_p]
        x.XStringToKeysym.restype = ctypes.c_ulong
        x.XKeysymToKeycode.restype = ctypes.c_ubyte
        x.XKeysymToKeycode.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
        x.XQueryTree.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.POINTER(ctypes.c_ulong),
                                 ctypes.POINTER(ctypes.c_ulong), ctypes.POINTER(ctypes.POINTER(ctypes.c_ulong)),
                                 ctypes.POINTER(ctypes.c_uint)]
        x.XGetClassHint.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.POINTER(XClassHint)]
        x.XGrabKey.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_uint, ctypes.c_ulong,
                               ctypes.c_int, ctypes.c_int, ctypes.c_int]
        x.XUngrabKey.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_uint, ctypes.c_ulong]
        x.XPending.argtypes = [ctypes.c_void_p]
        x.XNextEvent.argtypes = [ctypes.c_void_p, ctypes.POINTER(XEvent)]
        x.XFree.argtypes = [ctypes.c_void_p]
        x.XFlush.argtypes = [ctypes.c_void_p]
        x.XSync.argtypes = [ctypes.c_void_p, ctypes.c_int]
        self.dpy = x.XOpenDisplay(None)
        if not self.dpy:
            raise RuntimeError("no X display (DISPLAY=%s)" % os.environ.get("DISPLAY"))
        # a vanished window must not kill us: ignore X errors / X のエラーは無視
        self._handler = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p)(lambda d, e: 0)
        x.XSetErrorHandler(self._handler)
        self.root = x.XDefaultRootWindow(self.dpy)

    def carla_windows(self):
        """Top-level windows whose WM_CLASS says CarlaUE4. / CarlaUE4 のウインドウ"""
        out, stack = [], [self.root]
        while stack:
            w = stack.pop()
            r, p = ctypes.c_ulong(), ctypes.c_ulong()
            kids, n = ctypes.POINTER(ctypes.c_ulong)(), ctypes.c_uint()
            if not self.x.XQueryTree(self.dpy, w, ctypes.byref(r), ctypes.byref(p), ctypes.byref(kids), ctypes.byref(n)):
                continue
            for i in range(n.value):
                k = kids[i]
                h = XClassHint()
                if self.x.XGetClassHint(self.dpy, k, ctypes.byref(h)):
                    names = b" ".join(ctypes.string_at(q) for q in (h.res_name, h.res_class) if q
                                      ).decode("utf-8", "replace")
                    for q in (h.res_name, h.res_class):
                        if q:
                            self.x.XFree(q)
                    if "carlaue4" in names.lower():
                        out.append(k)
                        continue
                stack.append(k)
            if kids:
                self.x.XFree(kids)
        return out

    def keycode(self, key):
        ks = self.x.XStringToKeysym(xname(key).encode())
        return self.x.XKeysymToKeycode(self.dpy, ks) if ks else 0

    def grab(self, win, code, mask):
        for lk in LOCKS:
            self.x.XGrabKey(self.dpy, code, mask | lk, win, 0, 1, 1)

    def ungrab_all(self, win):
        self.x.XUngrabKey(self.dpy, 0, 1 << 15, win)          # AnyKey, AnyModifier

    def events(self):
        out = []
        while self.x.XPending(self.dpy):
            ev = XEvent()
            self.x.XNextEvent(self.dpy, ctypes.byref(ev))
            if ev.type == KEYPRESS:
                out.append((ev.xkey.keycode, ev.xkey.state & 13))   # shift | ctrl | alt
        return out


class Notifier(object):
    """Text in the CarlaUE4 window (draw_string shows only there). / 画面表示"""

    def __init__(self, host, port):
        self.host, self.port, self.world = host, port, None

    def show(self, msg):
        print("[ue_keys] %s" % msg, flush=True)
        try:
            if self.world is None:
                import glob
                for egg in glob.glob(os.path.join(HERE, "..", "carla", "dist", "carla-*.egg")):
                    sys.path.append(egg)
                import carla
                c = carla.Client(self.host, self.port)
                c.set_timeout(3.0)
                self.world = c.get_world()
            import carla
            t = self.world.get_spectator().get_transform()
            f = t.get_forward_vector()
            loc = t.location + carla.Location(x=f.x * 8, y=f.y * 8, z=f.z * 8 + 1.0)
            self.world.debug.draw_string(loc, msg.split(" / ")[0], False, carla.Color(3, 3, 3), 2.5, False)
        except Exception:                    # noqa: BLE001  (CARLA busy: log only)
            self.world = None


def plan(binds):
    """[(mask, key name, action)] to grab, Unreal's spectator keys left out. / 登録するキー"""
    out = []
    for aid, specs in world_keys.keys_for(binds).items():
        if aid in SKIP_ACTIONS:
            continue
        for mods, key in specs:
            if key in UE_SPECTATOR and not mods:
                continue
            mask = sum(MODMASK.get(m, 0) for m in mods)
            out.append((mask, key, aid))
    return out


def self_test():
    p = plan(keybinds.defaults())
    keys = {(m, k): a for m, k, a in p}
    assert keys.get((0, "o")) == "road_overlay", p
    assert keys.get((1, "c")) == "weather_prev" and keys.get((0, "c")) == "weather_next"
    assert keys.get((0, "f5")) == "map_next" and keys.get((1, "f5")) == "map_prev"
    assert not any(a in SKIP_ACTIONS for _, _, a in p), p
    assert not any(k in UE_SPECTATOR for _, k, _ in p), p
    assert xname("page up") == "Prior" and xname("f5") == "F5" and xname("o") == "o"
    print("ue_keys self-test OK (%d grabs)" % len(p))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--test", action="store_true")
    a = ap.parse_args()
    if a.test:
        self_test()
        return 0
    try:
        x = X11()
    except Exception as exc:                 # noqa: BLE001  (offscreen / no X: nothing to do)
        print("[ue_keys] %s -> idle / 待機" % exc, flush=True)
        while True:
            time.sleep(3600)
    note = Notifier(a.host, a.port)
    grabbed, table, mtime, next_scan = set(), {}, -1.0, 0.0
    while True:
        now = time.time()
        if now >= next_scan:
            next_scan = now + 3.0
            try:
                m = os.path.getmtime(keybinds.KEYBINDS_PATH)
            except OSError:
                m = None
            wins = set(x.carla_windows())
            if m != mtime:                   # keys changed: grab again everywhere / 再登録
                mtime = m
                for w in grabbed & wins:
                    x.ungrab_all(w)
                grabbed = set()
                table = {}
                for mask, key, aid in plan(world_keys.load_binds()):
                    code = x.keycode(key)
                    if code:
                        table[(code, mask)] = aid
            for w in wins - grabbed:
                for (code, mask) in table:
                    x.grab(w, code, mask)
                print("[ue_keys] CarlaUE4 window 0x%x: %d keys / キー登録" % (w, len(table)), flush=True)
            grabbed = (grabbed & wins) | wins
            x.x.XSync(x.dpy, 0)
        for code, mask in x.events():
            aid = table.get((code, mask))
            if aid:
                msg = world_keys.run(aid)
                if msg:
                    note.show(msg)
        time.sleep(0.03)


if __name__ == "__main__":
    sys.exit(main() or 0)

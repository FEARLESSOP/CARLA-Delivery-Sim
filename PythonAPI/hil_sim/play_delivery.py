#!/usr/bin/env python
"""Playable delivery: the player's window (play mode "delivery").

You drive LastMile pod 1 to its stop along an on-screen guide, park (hold the
brake: hand brake + jacks), launch the drone, fly it like a real one (Mode 2)
to the customer, drop the parcel and land back on the pod. ``delivery_sim.py
--player-pod 1`` owns the pod's control and the drone's motion; this window
only reads the gamepad / keyboard, sends small input packets (UDP
127.0.0.1:47800, ~30 Hz, docs/PLAYER_PROTOCOL.md) and draws the camera + HUD
from the ``player`` block of data/delivery_live/state.json. It is a passive
client: it never ticks the world and never changes its settings; it only
spawns its own camera sensors (role_name ``hil_playdelivery``), destroyed on
exit and swept at start.

Gamepad (Steam Input presents the Steam Controller as an Xbox 360 pad).
SDL's GameController mapping is used when SDL knows the device; otherwise the
raw joystick indices of the Linux xpad driver:

  control                 | GameController     | raw xpad index   | pod            | drone (Mode 2)
  ------------------------+--------------------+------------------+----------------+-----------------
  left stick X            | LEFTX              | axis 0           | steer          | yaw
  left stick Y            | LEFTY (up = -)     | axis 1           | -              | climb (up = +)
  right stick X           | RIGHTX             | axis 3           | -              | right
  right stick Y           | RIGHTY (up = -)    | axis 4           | -              | forward (up = +)
  LT                      | TRIGGERLEFT 0..1   | axis 2 (rest -1) | brake / park   | -
  RT                      | TRIGGERRIGHT 0..1  | axis 5 (rest -1) | throttle/leave | -
  A                       | BUTTON_A           | button 0         | launch drone / parcel into locker
  B                       | BUTTON_B           | button 1         | drop the parcel
  X                       | BUTTON_X           | button 2         | leave the stop
  Y                       | BUTTON_Y           | button 3         | toggle reverse
  Back / View             | BUTTON_BACK        | button 6         | camera: chase / FPV (/ down)
  Start / Menu            | BUTTON_START       | button 7         | help + live raw axes / buttons

Keyboard (window focused; editable on the dashboard's Keybinds page, group
"Playable delivery"): pod W/S throttle/brake, A/D steer, R reverse; drone W/S
climb/descend, A/D yaw, arrows forward/back/left/right; Space launch, Enter
drop, L leave, C camera, H help, F11 full screen, Esc quit (ends the session).

Run (run_pipeline.py starts it with --play-delivery):
    python play_delivery.py --res 1080p
    python play_delivery.py --selftest            # HUD frames from a fake state -> PNG, no CARLA

配送プレイ用ウィンドウ。ゲームパッド（Steam Input で Xbox 360 配列）かキーボードの入力を UDP で
配送シム（--player-pod）へ送り、state.json の player からカメラ・HUD・ガイドを描く。ワールドは
tick せず設定も変えない（自分のカメラセンサーだけを生成・破棄する）。
"""

import argparse
import json
import math
import os
import signal
import socket
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import keybinds  # noqa: E402
import world_keys  # noqa: E402  (O overlay, C weather, F5 map, pod camera / 世界のキー)

try:
    from delivery.player import PLAYER_PORT  # noqa: E402
except Exception:       # the sim side may not exist yet / シム側が未実装の場合
    # same value as delivery/player.py PLAYER_PORT (docs/PLAYER_PROTOCOL.md)
    # delivery/player.py の PLAYER_PORT と同じ値
    PLAYER_PORT = 47800

ROLE = "hil_playdelivery"
PROTOCOL_V = 1
SEND_HZ = 30.0
STALE_S = 5.0
DEAD_ZONE = 0.12            # sticks / スティックの不感帯
TRIGGER_DZ = 0.04           # triggers / トリガーの不感帯
NEAR = 0.3                  # projection near plane (m) / 投影の近接面
RIBBON_HALF_W = 1.1         # guide ribbon half width (m) / ガイド帯の半幅
RIBBON_MAX_M = 180.0        # guide drawn this far along the route / ガイドの描画距離
RES_PRESETS = {"720p": (1280, 720), "1080p": (1920, 1080), "1440p": (2560, 1440), "4k": (3840, 2160)}
WHEEL_WORDS = ("g923", "g29", "g920", "driving force", "racing wheel")

GREEN, AMBER, RED, GREY, WHITE = (120, 255, 140), (255, 196, 64), (255, 80, 80), (150, 150, 150), (235, 235, 235)
CYAN, BROWN = (110, 210, 255), (190, 130, 70)

# prompts per protocol ``hint`` (EN, JA); {launch} etc. = current gamepad / key names
# ヒントごとの案内文（英語・日本語）
PROMPTS = {
    "drive": ("Follow the green guide to the next stop", "緑のガイドに沿って次の停車地へ"),
    "hold_brake": ("Hold {brake} to park", "{brake} を押し続けて駐車"),
    "press_launch": ("Press {launch} to launch the drone", "{launch} でドローンを発進"),
    "press_locker": ("Press {launch} to put the parcel in the locker", "{launch} で荷物をロッカーへ"),
    "fly_to_drop": ("Fly to the parcel marker", "荷物マーカーまで飛行"),
    "press_drop": ("Press {drop} to drop the parcel", "{drop} で荷物を投下"),
    "fly_to_pod": ("Fly back to the pod", "ポッドへ戻る"),
    "land": ("Land on the pod's deck: slow and low", "ポッドのデッキへゆっくり着陸"),
    "press_leave": ("Press {leave} or the throttle to leave", "{leave} またはアクセルで出発"),
    "wait_order": ("Waiting for the next order", "次の注文を待っています"),
}
# hint null: the sim works on its own (jacks, lift, docking, charging, locker)
# hint が null：シムが自動で作業中
WORKING = ("Working…", "作業中…")
PAD_NAMES = {"brake": "LT", "launch": "A", "drop": "B", "leave": "X"}
KEY_ACTIONS = {"brake": "dl_brake", "launch": "dl_launch", "drop": "dl_drop", "leave": "dl_leave"}
VIEWS = {"pod": ("chase", "fpv"), "drone": ("chase", "fpv", "down")}
VIEW_NAME = {"chase": "CHASE", "fpv": "FPV", "down": "DOWN"}


# ---------------------------------------------------------------------------
# pure helpers (unit-tested, no CARLA / display) / 純粋関数（試験対象）
# ---------------------------------------------------------------------------
def parse_res(text):
    """'1080p' or '1920x1080' -> (1920, 1080). / 解像度の文字列を (幅, 高さ) に。"""
    t = str(text).strip().lower()
    if t in RES_PRESETS:
        return RES_PRESETS[t]
    try:
        w, h = t.split("x")
        return int(w), int(h)
    except ValueError:
        raise SystemExit("--res: use WxH (e.g. 1920x1080) or one of %s" % ", ".join(RES_PRESETS))


def clamp(v, lo=-1.0, hi=1.0):
    return lo if v < lo else hi if v > hi else v


def is_wheel(name):
    n = str(name).lower()
    return any(w in n for w in WHEEL_WORDS)


def pick_pad(names, is_controller=None):
    """Index of the gamepad: never the G923 / G29 wheel; a device SDL knows as
    a game controller first, else the first other joystick. / ハンドル以外の最初のパッド。"""
    ok = [i for i, n in enumerate(names) if not is_wheel(n)]
    if is_controller is not None:
        for i in ok:
            if is_controller[i]:
                return i
    return ok[0] if ok else None


def dead(v, dz=DEAD_ZONE):
    """Dead zone, rescaled so the output still reaches +-1. / 不感帯（端で ±1 に届く）。"""
    v = clamp(float(v))
    a = abs(v)
    if a <= dz:
        return 0.0
    return math.copysign((a - dz) / (1.0 - dz), v)


class TriggerNorm(object):
    """A trigger to 0..1. Raw joystick triggers rest at -1 (range -1..1), SDL
    GameController ones at 0 (0..1). SDL reports 0 for a raw trigger until it
    first moves, so the signed range is assumed once a value below -0.05 shows.
    トリガーを 0..1 に（生ジョイスティックは静止 -1、GameController は 0）。"""

    def __init__(self, signed=None):
        self.signed = signed

    def __call__(self, raw):
        raw = clamp(float(raw))
        if self.signed is None and raw < -0.05:
            self.signed = True
        v = (raw + 1.0) * 0.5 if self.signed else max(0.0, raw)
        return 0.0 if v < TRIGGER_DZ else min(1.0, v)


def gamepad_controls(ax):
    """Normalised axes (lx, ly, rx, ry -1..1 with SDL's up = -1; lt, rt 0..1)
    -> the packet's analogue fields. / 正規化した軸 -> パケットのアナログ値。"""
    lx, ly = dead(ax.get("lx", 0.0)), dead(ax.get("ly", 0.0))
    rx, ry = dead(ax.get("rx", 0.0)), dead(ax.get("ry", 0.0))
    return {"throttle": clamp(ax.get("rt", 0.0), 0.0, 1.0), "brake": clamp(ax.get("lt", 0.0), 0.0, 1.0),
            "steer": lx, "climb": -ly, "yaw": lx, "fwd": -ry, "right": rx}


class KeyAxes(object):
    """Keyboard holds -> the same fields; the pod's steering ramps like a
    stick. / キーボードの押下を同じ値に（操舵は徐々に）。"""
    STEER_RATE, STEER_BACK = 2.5, 5.0

    def __init__(self):
        self.steer = 0.0

    def controls(self, held, mode, dt):
        out = dict.fromkeys(("throttle", "brake", "steer", "climb", "yaw", "fwd", "right"), 0.0)
        h = lambda a: 1.0 if a in held else 0.0  # noqa: E731
        if mode == "drone":
            out["climb"] = h("dl_climb") - h("dl_descend")
            out["yaw"] = h("dl_yaw_right") - h("dl_yaw_left")
            out["fwd"] = h("dl_fwd") - h("dl_back")
            out["right"] = h("dl_right") - h("dl_left")
            self.steer = 0.0
            return out
        out["throttle"], out["brake"] = h("dl_throttle"), h("dl_brake")
        target = h("dl_steer_right") - h("dl_steer_left")
        rate = self.STEER_RATE if target else self.STEER_BACK
        step = rate * max(0.0, dt)
        self.steer += clamp(target - self.steer, -step, step)
        out["steer"] = self.steer
        return out


def merge_controls(a, b):
    """Per field, the input pushed further (gamepad or keyboard). / 大きい方の入力。"""
    return {k: (a[k] if abs(a[k]) >= abs(b.get(k, 0.0)) else b[k]) for k in a}


class Buttons(object):
    """Press counters (only ever increase: robust to lost datagrams), the
    reverse toggle and rising-edge detection of the gamepad buttons.
    押下カウンタ（増えるだけ）・リバース切替・ボタンの立ち上がり検出。"""
    PAD = {"a": "launch", "b": "drop", "x": "leave", "y": "reverse", "back": "camera", "start": "help"}

    def __init__(self):
        self.n = {"launch": 0, "drop": 0, "leave": 0}
        self.reverse = False
        self.prev = {}

    def press(self, name):
        """One press of ``name``; returns window actions (camera / help) to do.
        1 回の押下。ウィンドウ側の操作（カメラ・ヘルプ）を返す。"""
        if name in self.n:
            self.n[name] += 1
        elif name == "reverse":
            self.reverse = not self.reverse
        elif name in ("camera", "help"):
            return [name]
        return []

    def pad(self, pressed):
        """``pressed``: {a, b, x, y, back, start: bool}. Rising edges only.
        立ち上がりだけを押下として数える。"""
        out = []
        for k, name in self.PAD.items():
            now = bool(pressed.get(k))
            if now and not self.prev.get(k):
                out += self.press(name)
            self.prev[k] = now
        return out


def make_packet(seq, ctl, buttons, now=None):
    """One input datagram per docs/PLAYER_PROTOCOL.md. / プロトコル通りの入力パケット。"""
    p = {"v": PROTOCOL_V, "seq": int(seq), "t": round(time.time() if now is None else now, 3)}
    for k in ("throttle", "brake"):
        p[k] = round(clamp(ctl.get(k, 0.0), 0.0, 1.0), 3)
    for k in ("steer", "climb", "yaw", "fwd", "right"):
        p[k] = round(clamp(ctl.get(k, 0.0)), 3)
    p["reverse"] = bool(buttons.reverse)
    p["launch_n"], p["drop_n"], p["leave_n"] = buttons.n["launch"], buttons.n["drop"], buttons.n["leave"]
    return p


# -- world -> screen projection / ワールド座標 -> 画面座標
def cam_axes(pitch, yaw, roll=0.0):
    """Forward, right, up unit vectors of a CARLA rotation (degrees), as in
    carla.Transform.get_matrix(). / CARLA の回転の前・右・上ベクトル。"""
    cp, sp = math.cos(math.radians(pitch)), math.sin(math.radians(pitch))
    cy, sy = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    cr, sr = math.cos(math.radians(roll)), math.sin(math.radians(roll))
    fwd = (cp * cy, cp * sy, sp)
    right = (cy * sp * sr - sy * cr, sy * sp * sr + cy * cr, -cp * sr)
    up = (-cy * sp * cr - sy * sr, -sy * sp * cr + cy * sr, cp * cr)
    return fwd, right, up


class View(object):
    """A camera: location, rotation (pitch, yaw, roll), horizontal FOV and image
    size. / カメラ（位置・回転・水平視野角・画像サイズ）。"""

    def __init__(self, loc, rot, fov, size):
        self.loc = tuple(float(c) for c in loc)
        rot = tuple(rot) + (0.0,) * (3 - len(rot))
        self.axes = cam_axes(*rot[:3])
        self.w, self.h = size
        self.f = self.w / (2.0 * math.tan(math.radians(float(fov)) / 2.0))

    def to_cam(self, p):
        """World point -> camera frame (x forward, y right, z up). / カメラ座標へ。"""
        d = (p[0] - self.loc[0], p[1] - self.loc[1], p[2] - self.loc[2])
        return tuple(d[0] * a[0] + d[1] * a[1] + d[2] * a[2] for a in self.axes)

    def screen(self, c):
        """Camera-frame point (in front) -> pixel (u, v). / 画素位置。"""
        return (self.w / 2.0 + self.f * c[1] / c[0], self.h / 2.0 - self.f * c[2] / c[0])

    def project(self, p):
        """World point -> (u, v, depth), or None behind the near plane.
        画面上の位置と奥行き（近接面より後ろは None）。"""
        c = self.to_cam(p)
        if c[0] < NEAR:
            return None
        u, v = self.screen(c)
        return u, v, c[0]

    def on_screen(self, p, margin=0):
        q = self.project(p)
        return q is not None and margin <= q[0] <= self.w - margin and margin <= q[1] <= self.h - margin


def clip_near(poly):
    """Clip a camera-frame polygon to x >= NEAR (Sutherland-Hodgman).
    近接面でポリゴンを切り取る。"""
    out = []
    n = len(poly)
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        ina, inb = a[0] >= NEAR, b[0] >= NEAR
        if ina:
            out.append(a)
        if ina != inb:
            t = (NEAR - a[0]) / (b[0] - a[0])
            out.append(tuple(a[k] + (b[k] - a[k]) * t for k in range(3)))
    return out


def route_ahead(route, max_m=RIBBON_MAX_M):
    """The route cut to ``max_m`` metres. / 指定距離までのルート。"""
    out, run = [], 0.0
    for i, p in enumerate(route or []):
        if i:
            q = route[i - 1]
            run += math.hypot(p[0] - q[0], p[1] - q[1])
            if run > max_m:
                break
        out.append(p)
    return out


def ribbon_quads(route, half_w=RIBBON_HALF_W, lift=0.15):
    """World quads of a flat ribbon along ``route`` (left/right offset in xy).
    ルートに沿う平らな帯の四角形（ワールド座標）。"""
    pts = [tuple(float(c) for c in p[:3]) for p in route]
    if len(pts) < 2:
        return []
    side = []
    for i, p in enumerate(pts):
        a, b = pts[max(0, i - 1)], pts[min(len(pts) - 1, i + 1)]
        dx, dy = b[0] - a[0], b[1] - a[1]
        n = math.hypot(dx, dy) or 1.0
        rx, ry = -dy / n * half_w, dx / n * half_w      # right of travel (CARLA y right) / 進行方向の右
        z = p[2] + lift
        side.append(((p[0] - rx, p[1] - ry, z), (p[0] + rx, p[1] + ry, z)))
    return [(side[i][0], side[i][1], side[i + 1][1], side[i + 1][0]) for i in range(len(side) - 1)]


def project_poly(view, quad):
    """World polygon -> pixel polygon clipped at the near plane ([] if gone).
    ワールドの多角形 -> 画面の多角形。"""
    c = clip_near([view.to_cam(p) for p in quad])
    return [view.screen(p) for p in c] if len(c) >= 3 else []


def edge_arrow(view, p, margin=56, bottom=None):
    """Where to draw the off-screen arrow for world point ``p``: ((x, y), angle
    in radians, screen y down) on the border of the box [margin, w - margin] x
    [margin, h - bottom] (``bottom`` keeps it clear of the prompt), or None
    when ``p`` is inside it. / 画面外の目標を指す矢印の位置と角度（画面内なら None）。"""
    c = view.to_cam(p)
    bottom = margin if bottom is None else bottom
    x0, x1, y0, y1 = margin, view.w - margin, margin, view.h - bottom
    cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    if c[0] >= NEAR:
        u, v = view.screen(c)
        if x0 <= u <= x1 and y0 <= v <= y1:
            return None
        dx, dy = u - cx, v - cy
    else:                               # behind: its side, pushed down / 後方：左右へ、下寄り
        dx, dy = c[1], -c[2]
        dy = abs(dy) + 0.5 * abs(dx) + 1e-3
    if abs(dx) < 1e-9 and abs(dy) < 1e-9:
        dy = 1.0
    sx = (x1 - cx) / abs(dx) if abs(dx) > 1e-9 else float("inf")
    sy = (y1 - cy) / abs(dy) if abs(dy) > 1e-9 else float("inf")
    s = min(sx, sy)
    return (cx + dx * s, cy + dy * s), math.atan2(dy, dx)


def dist(a, b):
    if a is None or b is None:
        return None
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))


def goal_of(pl):
    """(kind, point) the guide points at: the stop while driving, the drop
    point while the drone carries the parcel, the deck otherwise.
    ガイドの目標（運転中は停車地、荷物ありは投下点、それ以外はデッキ）。"""
    if not pl:
        return None, None
    if pl.get("control") == "drone":
        d = pl.get("drone") or {}
        if d.get("loaded") and pl.get("drop"):
            return "drop", pl["drop"]
        if pl.get("deck"):
            return "deck", pl["deck"]
        return None, None
    return ("stop", pl["target"]) if pl.get("target") else (None, None)


def prompt_lines(hint, keys):
    """(EN, JA) prompt for ``hint`` with the button names filled in; a neutral
    "working" line for None / unknown. / ヒントの案内文（不明・null は作業中）。"""
    p = PROMPTS.get(hint)
    if p is None:
        return WORKING
    return p[0].format(**keys), p[1].format(**keys)


def key_names(binds):
    """{"brake": "LT / S", ...} from the current bindings. / ボタン名の表示。"""
    out = {}
    for k, aid in KEY_ACTIONS.items():
        ks = (binds.get(aid) or {}).get("keys") or []
        out[k] = PAD_NAMES[k] + (" / " + keybinds.pretty_key(ks[0]) if ks else "")
    return out


# ---------------------------------------------------------------------------
# HUD (pygame, no CARLA) / HUD 描画
# ---------------------------------------------------------------------------
class Hud(object):
    def __init__(self, size):
        import pygame
        self.pg = pygame
        pygame.font.init()
        self.w, self.h = size
        k = max(0.75, self.h / 1080.0)
        mono = pygame.font.match_font("dejavusansmono,liberationmono,monospace")
        cjk = pygame.font.match_font("notosanscjkjp,notosanscjk,notosansmonocjkjp,droidsansfallback") or mono
        self.f = pygame.font.Font(mono, int(20 * k))
        self.fs = pygame.font.Font(mono, int(15 * k))
        self.fb = pygame.font.Font(mono, int(34 * k))
        self.fh = pygame.font.Font(mono, int(64 * k))
        self.fp = pygame.font.Font(cjk, int(30 * k))
        self.fpj = pygame.font.Font(cjk, int(22 * k))
        self.k = k

    def text(self, surf, s, pos, color=WHITE, font=None, anchor="topleft", shade=True):
        pg = self.pg
        img = (font or self.f).render(s, True, color)
        r = img.get_rect(**{anchor: (int(pos[0]), int(pos[1]))})
        if shade:
            bg = pg.Surface((r.w + 12, r.h + 6), pg.SRCALPHA)
            bg.fill((0, 0, 0, 150))
            surf.blit(bg, (r.x - 6, r.y - 3))
        surf.blit(img, r)
        return r

    # -- guide / ガイド
    def ribbon(self, surf, view, route):
        pg = self.pg
        layer = pg.Surface((self.w, self.h), pg.SRCALPHA)
        quads = ribbon_quads(route_ahead(route))
        for i, q in enumerate(quads):
            poly = project_poly(view, q)
            if len(poly) >= 3 and all(abs(x) < 1e5 and abs(y) < 1e5 for x, y in poly):
                a = max(60, 150 - i // 2)
                pg.draw.polygon(layer, (60, 235, 120, a), poly)
        surf.blit(layer, (0, 0))
        # chevrons every 8 m along the route / 8 m ごとの矢羽根
        pts = route_ahead(route)
        for i in range(4, len(pts) - 1, 4):
            p, q = pts[i], pts[i + 1]
            a, b = view.project((p[0], p[1], p[2] + 0.2)), view.project((q[0], q[1], q[2] + 0.2))
            if a and b and 0 <= a[0] <= self.w and 0 <= a[1] <= self.h:
                ang = math.atan2(b[1] - a[1], b[0] - a[0])
                s = max(4.0, min(22.0, view.f * 0.8 / a[2]))
                self._chevron(surf, (a[0], a[1]), ang, s, (240, 255, 240))

    def _chevron(self, surf, c, ang, s, col):
        ca, sa = math.cos(ang), math.sin(ang)
        pts = [(-s * 0.6, -s * 0.7), (s * 0.5, 0.0), (-s * 0.6, s * 0.7)]
        poly = [(c[0] + x * ca - y * sa, c[1] + x * sa + y * ca) for x, y in pts]
        self.pg.draw.lines(surf, col, False, poly, max(2, int(s / 5)))

    def marker(self, surf, view, p, kind, d=None):
        """Icon over world point ``p`` with its distance. / 目標の上にアイコンと距離。"""
        lift = 2.2 if kind == "stop" else 1.2
        q = view.project((p[0], p[1], p[2] + lift))
        if q is None or not (-50 <= q[0] <= self.w + 50 and -50 <= q[1] <= self.h + 50):
            return False
        u, v = int(q[0]), int(q[1])
        s = int(max(14, min(34, view.f * 1.4 / max(q[2], 1.0))) * self.k)
        pg = self.pg
        if kind == "drop":            # parcel: a box with tape / 荷物の箱
            r = pg.Rect(0, 0, 2 * s, int(1.6 * s))
            r.center = (u, v)
            pg.draw.rect(surf, BROWN, r, border_radius=3)
            pg.draw.rect(surf, (90, 55, 25), r, 2, border_radius=3)
            pg.draw.line(surf, (235, 210, 150), (u, r.top), (u, r.bottom), max(2, s // 4))
            pg.draw.line(surf, (235, 210, 150), (r.left, r.top + s // 3), (r.right, r.top + s // 3), max(2, s // 6))
        elif kind == "deck":          # pod deck: a landing pad with H / 着陸デッキ（H）
            pg.draw.circle(surf, (20, 30, 40), (u, v), s + 3)
            pg.draw.circle(surf, CYAN, (u, v), s, max(2, s // 6))
            h = int(s * 0.55)
            w3 = max(2, s // 5)
            pg.draw.line(surf, WHITE, (u - h, v - h), (u - h, v + h), w3)
            pg.draw.line(surf, WHITE, (u + h, v - h), (u + h, v + h), w3)
            pg.draw.line(surf, WHITE, (u - h, v), (u + h, v), w3)
        else:                         # stop: a map pin / 停車地のピン
            pg.draw.polygon(surf, (30, 140, 70), [(u - s, v - s), (u + s, v - s), (u, v + int(1.3 * s))])
            pg.draw.circle(surf, (40, 200, 100), (u, v - s), s)
            pg.draw.circle(surf, WHITE, (u, v - s), max(3, s // 2))
        if d is not None:
            self.text(surf, "%.0f m" % d, (u, v - int(2.2 * s)), WHITE, self.fs, "midbottom")
        return True

    def arrow(self, surf, pos, ang, label, col=GREEN):
        pg = self.pg
        s = 26 * self.k
        ca, sa = math.cos(ang), math.sin(ang)
        pts = [(s, 0.0), (-s * 0.7, -s * 0.75), (-s * 0.35, 0.0), (-s * 0.7, s * 0.75)]
        poly = [(pos[0] + x * ca - y * sa, pos[1] + x * sa + y * ca) for x, y in pts]
        pg.draw.polygon(surf, (0, 0, 0), [(x + 2, y + 2) for x, y in poly])
        pg.draw.polygon(surf, col, poly)
        if label:
            off = (-ca * s * 1.9, -sa * s * 1.9)
            self.text(surf, label, (pos[0] + off[0], pos[1] + off[1]), WHITE, self.fs, "center")

    # -- panels / パネル
    def bar(self, surf, rect, frac, col):
        pg = self.pg
        r = pg.Rect(rect)
        pg.draw.rect(surf, (0, 0, 0), r.inflate(4, 4))
        pg.draw.rect(surf, (40, 46, 58), r)
        f = r.copy()
        f.w = int(r.w * clamp(frac, 0.0, 1.0))
        pg.draw.rect(surf, col, f)

    def pod_panel(self, surf, pl, local_reverse):
        k = self.k
        x0, y0 = int(24 * k), self.h - int(150 * k)
        kmh = float(pl.get("speed") or 0.0) * 3.6
        rev = pl.get("reverse") if pl.get("reverse") is not None else local_reverse
        self.text(surf, "%3.0f" % kmh, (x0, y0), WHITE, self.fh)
        self.text(surf, "km/h", (x0 + int(150 * k), y0 + int(38 * k)), GREY, self.f)
        self.text(surf, "R" if rev else "D", (x0 + int(240 * k), y0 + int(4 * k)), AMBER if rev else GREEN, self.fb)
        if pl.get("hand_brake"):
            self.text(surf, "(P)", (x0 + int(300 * k), y0 + int(4 * k)), RED, self.fb)
        y = y0 + int(84 * k)
        self.text(surf, "JACKS", (x0, y), GREY, self.fs)
        jacks = float(pl.get("jacks") or 0.0)
        self.bar(surf, (x0 + int(70 * k), y + 4, int(160 * k), int(12 * k)), jacks, AMBER if jacks > 0.02 else GREEN)
        self.text(surf, "%s" % str(pl.get("stage") or "-").upper().replace("_", " "),
                  (x0 + int(250 * k), y - 2), CYAN, self.f)

    def drone_panel(self, surf, pl, tilt=None):
        from drone_hud import draw_tilt
        k = self.k
        d = pl.get("drone") or {}
        x0, y0 = int(24 * k), self.h - int(170 * k)
        alt = float(d.get("alt") or 0.0)
        self.text(surf, "ALT %5.1f m" % alt, (x0, y0), WHITE, self.fb)
        self.text(surf, "SPD %4.1f m/s   HDG %03.0f" % (float(d.get("speed") or 0.0), float(d.get("heading") or 0.0)),
                  (x0, y0 + int(50 * k)), WHITE, self.f)
        bat = float(d.get("battery") if d.get("battery") is not None else 1.0)
        col = GREEN if bat > 0.4 else AMBER if bat > 0.2 else RED
        y = y0 + int(90 * k)
        self.text(surf, "BAT", (x0, y), GREY, self.fs)
        self.bar(surf, (x0 + int(50 * k), y + 4, int(180 * k), int(12 * k)), bat, col)
        self.text(surf, "%3.0f%%" % (bat * 100), (x0 + int(245 * k), y - 2), col, self.fs)
        self.text(surf, "PARCEL ON BOARD" if d.get("loaded") else "EMPTY", (x0, y + int(28 * k)),
                  AMBER if d.get("loaded") else GREY, self.fs)
        pitch, roll = tilt if tilt is not None else (float(d.get("pitch") or 0.0), float(d.get("roll") or 0.0))
        draw_tilt(surf, (self.w - int(80 * k), self.h - int(120 * k)), int(50 * k), pitch, roll, self.fs)

    def prompt(self, surf, hint, keys):
        en, ja = prompt_lines(hint, keys)
        col = WHITE if hint in PROMPTS else GREY
        r = self.text(surf, en, (self.w // 2, self.h - int(130 * self.k)), col, self.fp, "midbottom")
        self.text(surf, ja, (self.w // 2, r.bottom + int(8 * self.k)), col, self.fpj, "midtop")

    def draw(self, surf, st, view, ref_pos, keys, view_name="CHASE", local_reverse=False, tilt=None,
             status=""):
        """The whole HUD over the camera image. ``st`` = the player block (or
        None), ``ref_pos`` = where the player's body is (pod or drone).
        カメラ画像の上に HUD 全体を描く。"""
        k = self.k
        if not st:
            self.text(surf, status or "waiting for the delivery sim (--player-pod) / 配送シム待ち",
                      (self.w // 2, self.h // 2), AMBER, self.fpj, "center")
            return
        drone = st.get("control") == "drone"
        if view is not None:
            if not drone and st.get("route"):
                self.ribbon(surf, view, st["route"])
            if drone:
                dpos = (st.get("drone") or {}).get("pos") or ref_pos
                if st.get("drop") and (st.get("drone") or {}).get("loaded"):
                    self.marker(surf, view, st["drop"], "drop", dist(dpos, st["drop"]))
                if st.get("deck"):
                    self.marker(surf, view, st["deck"], "deck", dist(dpos, st["deck"]))
            elif st.get("target"):
                self.marker(surf, view, st["target"], "stop", dist(ref_pos, st["target"]))
            kind, gp = goal_of(st)
            if gp is not None:
                ea = edge_arrow(view, gp, int(56 * k), int(240 * k))
                if ea is not None:
                    dd = dist((st.get("drone") or {}).get("pos") if drone else ref_pos, gp)
                    self.arrow(surf, ea[0], ea[1], "%.0f m" % dd if dd is not None else "",
                               CYAN if kind == "deck" else BROWN if kind == "drop" else GREEN)
        # top bar / 上段
        mode = "DRONE" if drone else "POD"
        top = "%s  %s" % (str(st.get("pod") or "pod").upper(), mode)
        if st.get("stop_kind"):
            top += "   STOP: %s" % str(st["stop_kind"]).upper()
        self.text(surf, top, (int(20 * k), int(16 * k)), WHITE, self.f)
        self.text(surf, "PARCELS %s   DELIVERED %s" % (st.get("parcels_left", "-"), st.get("delivered", "-")),
                  (self.w - int(20 * k), int(16 * k)), WHITE, self.f, "topright")
        self.text(surf, view_name, (self.w - int(20 * k), int(50 * k)), GREEN, self.fs, "topright")
        if st.get("message"):
            self.text(surf, str(st["message"]), (self.w // 2, int(16 * k)), AMBER, self.fpj, "midtop")
        if status:
            self.text(surf, status, (self.w // 2, int(60 * k)), GREY, self.fs, "midtop")
        if drone:
            self.drone_panel(surf, st, tilt)
        else:
            self.pod_panel(surf, st, local_reverse)
        self.prompt(surf, st.get("hint"), keys)
        self.text(surf, "Start / H: help", (self.w - int(20 * k), self.h - int(14 * k)), GREY, self.fs,
                  "bottomright", False)

    def help(self, surf, info, binds):
        """Help overlay: the live controller readout and the controls. / ヘルプ。"""
        pg = self.pg
        k = self.k
        panel = pg.Surface((self.w - int(80 * k), self.h - int(80 * k)), pg.SRCALPHA)
        panel.fill((6, 10, 18, 220))
        surf.blit(panel, (int(40 * k), int(40 * k)))
        x, y = int(64 * k), int(56 * k)
        lh = int(22 * k)
        self.text(surf, "CONTROLLER / コントローラ", (x, y), GREEN, self.fpj, shade=False)
        y += lh + 6
        self.text(surf, "%s  [%s]" % (info.get("name") or "no gamepad (keyboard only) / パッドなし",
                                      info.get("api", "none")), (x, y), WHITE, self.fs, shade=False)
        y += lh
        for i, v in enumerate(info.get("raw_axes", [])):
            self.text(surf, "axis %d %+.2f" % (i, v), (x, y), WHITE, self.fs, shade=False)
            self.bar(surf, (x + int(140 * k), y + 4, int(160 * k), int(10 * k)), (v + 1) / 2.0, CYAN)
            y += lh
        btn = [str(i) for i, b in enumerate(info.get("raw_buttons", [])) if b]
        self.text(surf, "buttons down: %s" % (" ".join(btn) or "-"), (x, y), WHITE, self.fs, shade=False)
        y += lh
        for i, hv in enumerate(info.get("hats", [])):
            self.text(surf, "hat %d %s" % (i, hv), (x, y), WHITE, self.fs, shade=False)
            y += lh
        ctl = info.get("controls") or {}
        y += 6
        self.text(surf, "SENT / 送信値", (x, y), GREEN, self.fpj, shade=False)
        y += lh + 4
        for key in ("throttle", "brake", "steer", "climb", "yaw", "fwd", "right"):
            v = float(ctl.get(key, 0.0))
            self.text(surf, "%-8s %+.2f" % (key, v), (x, y), WHITE, self.fs, shade=False)
            self.bar(surf, (x + int(140 * k), y + 4, int(160 * k), int(10 * k)), (v + 1) / 2.0, GREEN)
            y += lh
        self.text(surf, "reverse %s   launch %d  drop %d  leave %d   seq %d" % (
            info.get("reverse"), info.get("launch_n", 0), info.get("drop_n", 0), info.get("leave_n", 0),
            info.get("seq", 0)), (x, y), WHITE, self.fs, shade=False)
        # right column: the controls / 右列：操作一覧
        x2, y2 = self.w // 2, int(56 * k)
        self.text(surf, "CONTROLS / 操作  (keyboard | action, gamepad)", (x2, y2), GREEN, self.fpj, shade=False)
        y2 += lh + 10
        for a in keybinds.ACTIONS:
            if a.get("window") != "delivery":
                continue
            ks = ", ".join(keybinds.pretty_key(x) for x in (binds.get(a["id"]) or {}).get("keys", [])) or "-"
            self.text(surf, "%-10s %s" % (ks, a["en"]), (x2, y2), WHITE, self.fs, shade=False)
            y2 += lh
            if y2 > self.h - int(80 * k):
                break


# ---------------------------------------------------------------------------
# gamepad / ゲームパッド
# ---------------------------------------------------------------------------
PAD_RANGE_PATH = os.path.join(HERE, "data", "pad_range.json")


class StickRange(object):
    """Stretch each stick direction to the full -1..1. Some pads never report the
    full range at the edge (the Steam Controller through Steam Input stops at ~0.8),
    so every half-axis starts assuming its edge is at START and learns a larger one
    whenever the stick goes further; learnt edges are kept per pad name in
    data/pad_range.json. スティックの各方向を ±1 まで伸ばす（Steam コントローラーは
    端で約 0.8 しか出ないため）。より大きい値が来たら学習し、パッド名ごとに保存。"""
    START, FLOOR = 0.8, 0.5
    AXES = ("lx", "ly", "rx", "ry")

    def __init__(self, name="", path=PAD_RANGE_PATH):
        self.name, self.path = name, path
        self.edge = {(a, s): self.START for a in self.AXES for s in (-1, 1)}
        self._dirty_t = None
        try:
            with open(path) as f:
                saved = json.load(f).get(name, {})
            for k, v in saved.items():
                a, s = k.rsplit(":", 1)
                key = (a, int(s))
                if key in self.edge:
                    self.edge[key] = max(self.FLOOR, min(1.0, float(v)))
        except (OSError, ValueError, AttributeError):
            pass

    def __call__(self, axis, v):
        v = float(v)
        if v == 0.0:
            return 0.0
        key = (axis, 1 if v > 0 else -1)
        a = abs(v)
        if a > self.edge[key]:
            self.edge[key] = min(1.0, a)
            self._dirty_t = self._dirty_t or time.time()
        return clamp(v / self.edge[key])

    def save(self, force=False):
        """Write learnt edges (at most every few seconds). / 学習した端を保存。"""
        if self._dirty_t is None or (not force and time.time() - self._dirty_t < 5.0):
            return
        try:
            try:
                with open(self.path) as f:
                    data = json.load(f)
            except (OSError, ValueError):
                data = {}
            data[self.name] = {"%s:%d" % k: round(v, 3) for k, v in self.edge.items()}
            tmp = self.path + ".tmp"
            with open(tmp, "w") as f:
                json.dump(data, f, indent=1)
            os.replace(tmp, self.path)
            self._dirty_t = None
        except OSError:
            pass


class Pad(object):
    """The player's gamepad: SDL GameController when SDL knows the device, else
    the raw joystick read with the Xbox 360 indices. / プレイヤーのゲームパッド。"""
    RAW = {"lx": 0, "ly": 1, "lt": 2, "rx": 3, "ry": 4, "rt": 5}
    RAW_BTN = {"a": 0, "b": 1, "x": 2, "y": 3, "back": 6, "start": 7}

    def __init__(self, pygame, index=None):
        self.pg = pygame
        self.index = index
        self.joy, self.ctl, self.name, self.api = None, None, "", "none"
        self.lt, self.rt = TriggerNorm(), TriggerNorm()
        try:
            from pygame._sdl2 import controller
            controller.init()
            self.sdlc = controller
        except Exception:
            self.sdlc = None

    def open(self):
        pg = self.pg
        self.joy, self.ctl, self.name, self.api = None, None, "", "none"
        n = pg.joystick.get_count()
        names = []
        for i in range(n):
            try:
                names.append(pg.joystick.Joystick(i).get_name())
            except pg.error:
                names.append("")
        isc = [bool(self.sdlc and self.sdlc.is_controller(i)) for i in range(n)]
        idx = self.index if self.index is not None and self.index < n else pick_pad(names, isc)
        if idx is None:
            msg = ("[play_delivery] only a wheel found (%s): keyboard only / ハンドルのみ" % ", ".join(names)) \
                if names else "[play_delivery] no gamepad: keyboard only / パッドなし"
            if msg != getattr(self, "_said", None):     # once per change / 変化時だけ
                print(msg)
                self._said = msg
            return
        self.joy = pg.joystick.Joystick(idx)
        self.joy.init()
        self.name = names[idx]
        if isc[idx]:
            try:
                self.ctl = self.sdlc.Controller(idx)
                self.api = "GameController"
                self.lt, self.rt = TriggerNorm(False), TriggerNorm(False)
            except Exception as exc:
                print("[play_delivery] GameController failed (%s): raw joystick / 生ジョイスティックで読む" % exc)
        if self.ctl is None:
            self.api = "raw joystick (Xbox 360 indices)"
            self.lt, self.rt = TriggerNorm(), TriggerNorm()
        self.range = StickRange(self.name)      # stretch sticks to ±1 / スティックを ±1 まで
        msg = "[play_delivery] gamepad: %s [%s] / ゲームパッド" % (self.name, self.api)
        if msg != getattr(self, "_said", None):
            print(msg)
            self._said = msg

    def read(self):
        """(normalised axes, buttons) or ({}, {}) without a pad. / 軸とボタン。"""
        pg = self.pg
        if self.ctl is not None:
            c = self.ctl
            g = lambda a: c.get_axis(a) / 32767.0  # noqa: E731
            ax = {"lx": g(pg.CONTROLLER_AXIS_LEFTX), "ly": g(pg.CONTROLLER_AXIS_LEFTY),
                  "rx": g(pg.CONTROLLER_AXIS_RIGHTX), "ry": g(pg.CONTROLLER_AXIS_RIGHTY),
                  "lt": self.lt(g(pg.CONTROLLER_AXIS_TRIGGERLEFT)),
                  "rt": self.rt(g(pg.CONTROLLER_AXIS_TRIGGERRIGHT))}
            ax = self._stretch(ax)
            bt = {"a": c.get_button(pg.CONTROLLER_BUTTON_A), "b": c.get_button(pg.CONTROLLER_BUTTON_B),
                  "x": c.get_button(pg.CONTROLLER_BUTTON_X), "y": c.get_button(pg.CONTROLLER_BUTTON_Y),
                  "back": c.get_button(pg.CONTROLLER_BUTTON_BACK),
                  "start": c.get_button(pg.CONTROLLER_BUTTON_START)}
            return ax, bt
        if self.joy is not None:
            j = self.joy
            na, nb = j.get_numaxes(), j.get_numbuttons()
            a = lambda k: j.get_axis(self.RAW[k]) if self.RAW[k] < na else 0.0  # noqa: E731
            ax = {"lx": a("lx"), "ly": a("ly"), "rx": a("rx"), "ry": a("ry"),
                  "lt": self.lt(a("lt")) if self.RAW["lt"] < na else 0.0,
                  "rt": self.rt(a("rt")) if self.RAW["rt"] < na else 0.0}
            ax = self._stretch(ax)
            bt = {k: (j.get_button(i) if i < nb else 0) for k, i in self.RAW_BTN.items()}
            return ax, bt
        return {}, {}

    def _stretch(self, ax):
        """Sticks stretched to ±1 (StickRange); triggers unchanged. / スティックを伸ばす。"""
        rng = getattr(self, "range", None)
        if rng is None:
            return ax
        for k in StickRange.AXES:
            if k in ax:
                ax[k] = rng(k, ax[k])
        rng.save()
        return ax

    def raw(self):
        j = self.joy
        if j is None:
            return {"raw_axes": [], "raw_buttons": [], "hats": []}
        return {"raw_axes": [j.get_axis(i) for i in range(j.get_numaxes())],
                "raw_buttons": [j.get_button(i) for i in range(j.get_numbuttons())],
                "hats": [j.get_hat(i) for i in range(j.get_numhats())]}


# ---------------------------------------------------------------------------
# the window (CARLA) / ウィンドウ
# ---------------------------------------------------------------------------
class Window(object):
    def __init__(self, args):
        import carla
        import pygame
        from delivery import live as delivery_live
        self.carla, self.pg, self.live = carla, pygame, delivery_live
        self.args = args
        self.size = parse_res(args.res)
        pygame.init()
        self.display = pygame.display.set_mode(self.size, pygame.RESIZABLE | pygame.SCALED | pygame.DOUBLEBUF)
        pygame.display.set_caption("Playable delivery / 配送プレイ")
        self.hud = Hud(self.size)
        self.client = carla.Client(args.host, args.port)
        self.client.set_timeout(4.0)
        self.world, self.world_id = None, None
        self.cam, self.cam_key, self.target, self.mount = None, None, None, None
        self.player, self.status = None, "connecting to CARLA... / CARLA に接続中"
        self.view_i = {"pod": 0, "drone": 0}
        self.show_help = False
        self.pad = Pad(pygame, args.pad)
        self.pad.open()
        self.buttons = Buttons()
        self.keys = KeyAxes()
        self.ctl = gamepad_controls({})
        self.seq = 0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.addr = (args.player_host, args.player_port)
        self.binds, self.binds_mtime = None, None
        self.world_keys = world_keys.PygameKeys(self.pg)
        self.world_note, self.world_note_until = "", 0.0
        self.load_binds()
        self.last_stage = None

    # -- bindings / キー割り当て
    def load_binds(self):
        try:
            m = os.path.getmtime(keybinds.KEYBINDS_PATH)
        except OSError:
            m = None
        if self.binds is not None and m == self.binds_mtime:
            return
        try:
            self.binds = keybinds.load(create=False)
        except Exception as exc:
            print("[play_delivery] keybinds: %s -> defaults / 既定値を使う" % exc)
            self.binds = keybinds.defaults()
        self.binds_mtime = m
        self.codes = {}
        for a in keybinds.ACTIONS:
            if a.get("window") != "delivery":
                continue
            for spec in self.binds[a["id"]]["keys"]:
                p = keybinds.parse_key(spec)
                if p is None:
                    continue
                try:
                    self.codes.setdefault(a["id"], []).append(self.pg.key.key_code(p[1]))
                except ValueError:
                    pass

    def action_of(self, keycode, mode):
        for aid, codes in self.codes.items():
            a = keybinds.BY_ID[aid]
            if keycode in codes and a["kind"] == "press" and a.get("mode", "") in ("", mode):
                return aid
        return None

    def held(self):
        pressed = self.pg.key.get_pressed()
        return {aid for aid, codes in self.codes.items()
                if keybinds.BY_ID[aid]["kind"] == "hold" and any(pressed[c] for c in codes if c < len(pressed))}

    # -- data / データ
    def mode(self):
        return "drone" if (self.player or {}).get("control") == "drone" else "pod"

    def read(self):
        st = self.live.read_json(os.path.join(self.args.live_dir, self.live.STATE))
        if not st or time.time() - st.get("wall_time", 0.0) > STALE_S:
            self.player = None
            self.status = "delivery sim not running / 配送シム停止中"
            return
        self.player = st.get("player")
        if not self.player:
            self.status = "no player pod in the sim (delivery_sim --player-pod) / プレイヤーのポッドなし"
            return
        stage = self.player.get("stage")
        if stage != self.last_stage and stage in ("parked", "drone_out", "leaving"):
            self.buttons.reverse = False        # a fresh start in D / 発進は D から
        self.last_stage = stage

    # -- cameras / カメラ
    def connect(self):
        from drone_window import sweep
        w = self.client.get_world()
        if w.id != self.world_id:
            self.cam, self.cam_key, self.target = None, None, None
            sweep(self.client, w, 0, role_name=ROLE)
            self.world_id = w.id
        self.world = w

    def drop_cam(self):
        if self.cam is not None:
            self.cam.destroy(self.client)
        self.cam, self.cam_key = None, None

    def keep_cameras(self):
        """(Re)make the camera when the body, the view or the actor changes
        (pod respawn, drone body respawn, map switch). / 対象が変われば付け直す。"""
        from drone_window import Cam
        from delivery.drone_sensors import CAMERAS
        carla = self.carla
        pl = self.player or {}
        mode = self.mode()
        aid = (pl.get("drone") or {}).get("actor") if mode == "drone" else pl.get("pod_actor")
        target = self.world.get_actor(aid) if aid else None
        if (target is None or not target.is_alive) and mode == "drone":
            mode, aid = "pod", pl.get("pod_actor")      # drone not there: watch the pod / ポッドを映す
            target = self.world.get_actor(aid) if aid else None
        if target is None or not target.is_alive:
            self.drop_cam()
            self.target = None
            self.status = "the player's pod has no actor yet / ポッドがまだ居ない"
            return
        views = VIEWS[mode]
        view = views[self.view_i[mode] % len(views)]
        if mode == "pod":
            e = target.bounding_box.extent
            if view == "chase":
                mount = ("rigid", carla.Transform(carla.Location(x=-(2.0 * e.x + 4.0), z=2.0 * e.z + 2.0),
                                                  carla.Rotation(pitch=-14.0)), self.args.fov)
            else:
                mount = ("rigid", carla.Transform(carla.Location(x=0.55 * e.x, z=2.0 * e.z + 0.15),
                                                  carla.Rotation(pitch=-6.0)), 100.0)
        elif view == "fpv":
            c = CAMERAS["fpv"]
            mount = ("rigid", carla.Transform(carla.Location(c["x"], c["y"], c["z"]),
                                              carla.Rotation(pitch=c["pitch"], yaw=c["yaw"])), c["fov"])
        elif view == "down":
            mount = ("free", None, CAMERAS["down"]["fov"])
        else:
            mount = ("free", None, 80.0)
        key = (mode, view, aid)
        if key != self.cam_key:
            self.drop_cam()
            parent = target if mount[0] == "rigid" else None
            tf = mount[1] if mount[1] is not None else target.get_transform()
            self.cam = Cam(self.world, self.size, mount[2], tf, parent, 0, role_name=ROLE)
            self.cam_key = key
        self.target, self.mount, self.fov, self.view_name = target, (mode, view, mount[0]), mount[2], \
            VIEW_NAME[view] + ("" if mode == self.mode() else " (pod)")
        self.status = ""
        self.follow()

    def follow(self):
        """Free cameras each frame: level chase behind the drone, or straight
        down. / 自由カメラを毎フレーム置く（水平チェイス・真下）。"""
        from drone_window import level_follow
        from delivery.drone_motion import nadir_mount
        from delivery.drone_sensors import CAMERAS
        if self.cam is None or self.target is None or self.mount is None or self.mount[2] != "free":
            return
        tf = self.target.get_transform()
        loc = (tf.location.x, tf.location.y, tf.location.z + 0.2)
        if self.mount[1] == "down":
            c = CAMERAS["down"]
            pos, rot = nadir_mount(loc, tf.rotation.yaw, (c["x"], c["y"], c["z"]))
        else:
            pos, rot = level_follow(loc, tf.rotation.yaw, back=2.6, up=1.1)
        self.cam.move(pos, rot)

    def view(self):
        """Projection of the shown frame (its own camera pose). / 表示中フレームの投影。"""
        cam = self.cam
        if cam is None or cam.surface is None:
            return None
        tf = cam.frame_tf or cam.sensor.get_transform()
        return View((tf.location.x, tf.location.y, tf.location.z),
                    (tf.rotation.pitch, tf.rotation.yaw, tf.rotation.roll), self.fov, self.size)

    # -- input / 入力
    def on_key(self, e):
        pg = self.pg
        aid = self.action_of(e.key, self.mode())
        if aid == "dl_quit":
            return "quit"
        if aid == "dl_fullscreen":
            pg.display.toggle_fullscreen()
        names = {"dl_launch": "launch", "dl_drop": "drop", "dl_leave": "leave", "dl_reverse": "reverse",
                 "dl_camera": "camera", "dl_help": "help"}
        if aid in names:
            self.window_actions(self.buttons.press(names[aid]))
        if aid is None and not any(e.key in c for c in self.codes.values()):
            # a key this window does not use: the world keys (overlay, weather, map)
            # この窓で使わないキー: 世界のキー（道路表示・天気・マップ）
            msg = self.world_keys.handle(e)
            if msg:
                self.world_note, self.world_note_until = msg, time.time() + 2.5
                print("[play_delivery] %s" % msg)
        return None

    def window_actions(self, acts):
        for a in acts:
            if a == "camera":
                self.view_i[self.mode()] += 1
            elif a == "help":
                self.show_help = not self.show_help

    def poll_input(self, dt):
        ax, bt = self.pad.read()
        self.window_actions(self.buttons.pad(bt))
        self.ctl = merge_controls(gamepad_controls(ax), self.keys.controls(self.held(), self.mode(), dt))

    def send(self):
        self.seq += 1
        pkt = make_packet(self.seq, self.ctl, self.buttons)
        try:
            self.sock.sendto(json.dumps(pkt, separators=(",", ":")).encode(), self.addr)
        except OSError:
            pass

    # -- drawing / 描画
    def draw(self):
        pg = self.pg
        self.display.fill((8, 11, 18))
        if self.cam is not None and self.cam.surface is not None:
            self.display.blit(self.cam.surface, (0, 0))
        ref, tilt = None, None
        if self.target is not None:
            try:
                tf = self.target.get_transform()
                ref = (tf.location.x, tf.location.y, tf.location.z)
                if self.mount and self.mount[0] == "drone":
                    tilt = (tf.rotation.pitch, tf.rotation.roll)
            except RuntimeError:
                pass
        self.hud.draw(self.display, self.player, self.view(), ref, key_names(self.binds),
                      getattr(self, "view_name", ""), self.buttons.reverse, tilt, self.status)
        if self.show_help:
            info = dict(self.pad.raw(), name=self.pad.name, api=self.pad.api, controls=self.ctl,
                        reverse=self.buttons.reverse, seq=self.seq, **{k + "_n": v for k, v in self.buttons.n.items()})
            self.hud.help(self.display, info, self.binds)
        if self.world_note and time.time() < self.world_note_until:
            self.hud.text(self.display, self.world_note, (self.display.get_width() // 2, 70), anchor="midtop")
        pg.display.flip()

    def close(self):
        self.drop_cam()
        try:
            self.sock.close()
        except OSError:
            pass


def run(args):
    import pygame
    # SIGTERM (session stop, map switch) unwinds through finally: sensors are
    # destroyed, exit code 0 / SIGTERM でも finally でセンサーを破棄（終了コード 0）
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    win = Window(args)
    clock = pygame.time.Clock()
    next_read, next_cam, next_send, last = 0.0, 0.0, 0.0, time.time()
    t0 = time.time()
    try:
        while True:
            for e in pygame.event.get():
                if e.type == pygame.QUIT:
                    return 0
                if e.type == pygame.KEYDOWN and win.on_key(e) == "quit":
                    return 0
                if e.type in (pygame.JOYDEVICEADDED, pygame.JOYDEVICEREMOVED):
                    win.pad.open()          # hot-plug (Steam starts later) / 抜き差し
            now = time.time()
            dt, last = now - last, now
            win.poll_input(dt)
            if now >= next_send:
                next_send = now + 1.0 / SEND_HZ
                win.send()
            if now >= next_read:            # the player block refreshes ~10 Hz / 約 10 Hz
                next_read = now + 0.1
                win.read()
                win.load_binds()
            if now >= next_cam:
                next_cam = now + 0.25
                try:
                    if win.player:
                        win.connect()
                        win.keep_cameras()
                    elif win.cam is not None:
                        win.drop_cam()
                        win.target = None
                except RuntimeError as exc:
                    print("[play_delivery] carla: %s / CARLA 接続エラー" % exc)
                    win.world, win.world_id, win.cam, win.cam_key, win.target = None, None, None, None, None
                    win.status = "CARLA unreachable - retrying... / CARLA に再接続中"
                    next_cam = time.time() + 3.0
            else:
                try:
                    win.follow()
                except RuntimeError:
                    pass
            win.draw()
            if args.snapshot and now - t0 >= args.snapshot_after:
                pygame.image.save(win.display, args.snapshot)
                print("[play_delivery] snapshot -> %s" % args.snapshot)
                args.snapshot = ""
            if args.duration and now - t0 >= args.duration:
                return 0
            clock.tick(args.fps)
    finally:
        win.close()
        pygame.quit()


# ---------------------------------------------------------------------------
# self-test: HUD frames from a fake state (no CARLA) / 偽の状態で HUD を描く
# ---------------------------------------------------------------------------
def fake_states():
    """(pod frame, drone frame, camera views) for --selftest and the tests. / 試験用の状態。"""
    route = []
    for i in range(0, 100):           # straight 60 m, then a right curve / 直進後に右カーブ
        s = i * 2.0
        if s <= 60:
            route.append([4.0 + s, 0.0, 0.0])
        else:
            a = (s - 60) / 40.0
            route.append([64.0 + 40.0 * math.sin(a), 40.0 * (1 - math.cos(a)), 0.0])
    pod = {"pod": "van1", "pod_actor": 1, "control": "pod", "stage": "driving", "hint": "drive",
           "route": route, "target": route[-1], "stop_kind": "drone", "jacks": 0.0,
           "hand_brake": False, "speed": 8.3, "reverse": False, "drop": None, "deck": None, "drone": None,
           "parcels_left": 3, "delivered": 5, "message": ""}
    drone = dict(pod, control="drone", stage="drone_out", hint="press_drop", route=[], jacks=1.0,
                 hand_brake=True, speed=0.0, drop=[36.0, 18.0, 0.0], deck=[-6.0, -30.0, 2.4],
                 drone={"id": "van1-d1", "actor": 2, "pos": [26.0, 8.0, 18.0], "alt": 15.6, "battery": 0.62,
                        "speed": 6.4, "heading": 35.0, "loaded": False, "pitch": -6.0, "roll": 3.0})
    drone["drone"]["loaded"] = True
    v_pod = ((-8.0, 0.0, 3.6), (-14.0, 0.0, 0.0))
    v_drone = ((22.0, 5.0, 20.0), (-35.0, 35.0, 0.0))
    return pod, drone, v_pod, v_drone


def _background(pg, surf, view):
    """Sky + ground split at the horizon, a road and a pod box. / 空・地面・道路・ポッド。"""
    w, h = surf.get_size()
    surf.fill((70, 80, 70))
    hv = view.project((view.loc[0] + 1e5 * view.axes[0][0], view.loc[1] + 1e5 * view.axes[0][1], view.loc[2]))
    hy = int(hv[1]) if hv else 0
    for y in range(0, max(0, min(h, hy))):
        t = y / float(max(1, hy))
        surf.fill((int(120 + 60 * t), int(160 + 50 * t), int(210 + 30 * t)), (0, y, w, 1))
    road = [(-5.0, -4.0, 0.0), (200.0, -4.0, 0.0), (200.0, 4.0, 0.0), (-5.0, 4.0, 0.0)]
    poly = project_poly(view, road)
    if len(poly) >= 3:
        pg.draw.polygon(surf, (55, 57, 62), poly)


def selftest(out):
    os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
    import pygame
    pygame.init()
    size = (1280, 720)
    hud = Hud(size)
    pod, drone, vp, vd = fake_states()
    keys = key_names(keybinds.defaults())
    root, ext = os.path.splitext(out)
    paths = []
    for st, v, suffix in ((pod, vp, ""), (drone, vd, "_drone")):
        surf = pygame.Surface(size)
        view = View(v[0], v[1], 90.0, size)
        _background(pygame, surf, view)
        hud.draw(surf, st, view, (0.0, 0.0, 0.0), keys, "CHASE")
        p = root + suffix + ext
        pygame.image.save(surf, p)
        paths.append(p)
    surf = pygame.Surface(size)
    surf.fill((30, 34, 40))
    hud.draw(surf, pod, View(vp[0], vp[1], 90.0, size), (0.0, 0.0, 0.0), keys, "CHASE")
    info = {"name": "Microsoft X-Box 360 pad (fake)", "api": "GameController",
            "raw_axes": [0.1, -0.5, -1.0, 0.0, 0.3, 0.6], "raw_buttons": [1, 0, 0, 0, 0, 0, 0, 0],
            "hats": [(0, 0)], "controls": gamepad_controls({"lx": 0.1, "ly": -0.5, "rt": 0.8}),
            "reverse": False, "seq": 42, "launch_n": 1, "drop_n": 0, "leave_n": 0}
    hud.help(surf, info, keybinds.defaults())
    p = root + "_help" + ext
    pygame.image.save(surf, p)
    paths.append(p)
    pygame.quit()
    for p in paths:
        print("[play_delivery] selftest -> %s" % p)
    return paths


def main(argv=None):
    from delivery import live as delivery_live
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("-p", "--port", type=int, default=2000)
    ap.add_argument("--res", default="1080p", help="window size: 720p / 1080p / 1440p / 4k or WxH")
    ap.add_argument("--fps", type=int, default=60, help="window redraw cap")
    ap.add_argument("--fov", type=float, default=90.0, help="pod chase camera field of view")
    ap.add_argument("--pad", type=int, default=None, help="joystick index to use (default: first non-wheel)")
    ap.add_argument("--player-host", default="127.0.0.1")
    ap.add_argument("--player-port", type=int, default=PLAYER_PORT, help="delivery_sim's input port")
    ap.add_argument("--live-dir", default=delivery_live.DEFAULT_DIR)
    ap.add_argument("--snapshot", default="", help="save the window to this PNG (testing)")
    ap.add_argument("--snapshot-after", type=float, default=6.0)
    ap.add_argument("--duration", type=float, default=0.0, help="close after this many seconds (testing)")
    ap.add_argument("--selftest", action="store_true", help="render HUD frames from a fake state to PNGs, no CARLA")
    ap.add_argument("--selftest-out", default=os.path.join(HERE, "_out", "play_delivery_selftest.png"))
    args = ap.parse_args(argv)
    if args.selftest:
        os.makedirs(os.path.dirname(os.path.abspath(args.selftest_out)), exist_ok=True)
        selftest(args.selftest_out)
        return 0
    return run(args)


if __name__ == "__main__":
    sys.exit(main())

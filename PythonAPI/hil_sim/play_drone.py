#!/usr/bin/env python
"""Free-roam drone: fly an FPV quad around the map (play mode "drone").

You start in the air, about 30 m above the map's start pose, and fly freely.
LB (Q) switches the flight mode, RB (E) switches the camera:

- ANGLE (the default, like a DJI drone): self-levelling. The right stick tilts
  the drone (max 30 deg) and so sets the horizontal speed; the left stick Y is
  the climb rate (centred = altitude hold, +-4 m/s); the left stick X turns
  (+-120 deg/s). Centred sticks brake to a hover.
- ACRO 3D: no self-levelling. The sticks command rotation rates through
  Betaflight rates (RC rate 1.0, super rate 0.7, expo 0.2 -> 667 deg/s at full
  stick). The left stick Y is the collective thrust in "3D mode": a gamepad
  stick centres, so CENTRED = ZERO THRUST, up = up to +2.5 g, down = reverse
  thrust down to -1.5 g (inverted flight).
- FIRST PERSON: the camera is fixed to the body with a 25 deg FPV uptilt and a
  120 deg lens, with a Betaflight-style OSD (horizon + pitch ladder, flight
  mode, armed timer, 4S battery voltage with sag, mAh used, throttle,
  altitude, speed, home arrow + distance, link quality, warnings) over a
  light analogue-video look (noise, scanlines, vignette; --no-analog).
- THIRD PERSON: a smooth chase camera behind / above, a simple HUD + tilt.

Rates (2026-11-25): every number above (per-axis RC rate / super rate / expo,
3D throttle expo and max up / reverse thrust, ANGLE tilt / speed / climb / yaw /
braking, stick dead zone, FPV uptilt and lens) comes from drone_rates.json
(drone_rates.py; dashboard Settings > Drone rates, with presets). The window
re-reads it by mtime about once a second and applies it mid-flight, with a
short "rates: <preset>" note on screen. Defaults = the values above.
--uptilt / --fpv-fov, when given, override the file's camera values.

Physics (FlightSim, no CARLA): a 0.65 kg rigid body, thrust along body-up,
gravity, linear + quadratic drag against the (optional, light, gusty) wind,
first-order rate and thrust response, a 4S 1500 mAh pack (16.8 V full, sag
with current, about 5 min of hovering). Collisions: one world.cast_ray along
each tick's motion (a body radius ahead): a slow, level, downward touch is a
landing, anything else a crash ("CRASHED - press A to respawn").

The window is a passive client: it never ticks the world and never changes
its settings. It owns only its drone body (static.prop.lmpdrone + rotors),
moved kinematically every world tick (dt from the snapshot timestamps,
clamped), and its camera sensor (role_name ``hil_fpvdrone``). Leftovers of a
killed window are swept at start (role_name + data/play_drone_actors.json);
closing the window or SIGTERM destroys them.

Gamepad (Steam Input presents the Steam Controller as an Xbox 360 pad; SDL
GameController mapping when SDL knows it, else the Xbox 360 raw indices):

  control        | ANGLE                     | ACRO 3D
  ---------------+---------------------------+-----------------------------
  left stick Y   | climb rate (centre: hold) | thrust (centre 0, down = reverse)
  left stick X   | yaw rate                  | yaw rate
  right stick Y  | tilt forward / back       | pitch rate
  right stick X  | tilt left / right         | roll rate
  LB             | next flight mode          |
  RB             | first / third person      |
  A              | respawn after a crash     |
  Back / View    | respawn now               |
  Start / Menu   | help + live controller readout

Keyboard (dashboard Keybinds page, group "Free-roam drone"): W/S throttle (acro:
stays where you leave it) or climb, A/D yaw, arrows pitch / roll, Q mode,
E camera, Space respawn, H help, F11 full screen, Esc quit (ends the session).

Run (run_pipeline.py starts it with --play-drone):
    python play_drone.py --res 1080p
    python play_drone.py --selftest        # OSD frames from a fake state -> PNG, no CARLA

ドローン自由飛行（FPV ドローン）。空中から開始し、LB でフライトモード（ANGLE：DJI 風の自動水平、
ACRO 3D：自動水平なし・スティック中央で推力 0 の 3D モード）、RB で一人称（FPV、Betaflight 風 OSD）と
三人称を切り替える。物理は自前（質量・推力・重力・抗力・風・電池）で、毎 tick 機体を移動する。
ワールドは tick せず設定も変えない（自分の機体とカメラだけを生成・破棄する）。
レート・推力・ANGLE の値・不感帯・カメラ角度は drone_rates.json（ダッシュボードの設定 > ドローンのレート、
プリセットあり）から読み、約 1 秒ごとに更新時刻を確認して飛行中にそのまま反映する（画面に "rates: <プリセット>"）。
"""

import argparse
import json
import math
import os
import random
import signal
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import drone_rates as dr  # noqa: E402  (rates shared with the dashboard / ダッシュボードと共有するレート)
import keybinds  # noqa: E402
import world_keys  # noqa: E402  (O overlay, C weather, F5 map, pod camera / 世界のキー)
import play_delivery as pd  # noqa: E402  (pure helpers: dead zone, Pad, projection / 純粋関数)

ROLE = "hil_fpvdrone"
ACTORS_PATH = os.path.join(HERE, "data", "play_drone_actors.json")   # ids for the sweep / 掃除用 ID
BODY_BPS = ("static.prop.lmpdrone", "static.prop.deliverydrone")
ROTOR_BP = "static.prop.lmpdroneprop"

# -- airframe (a 5-inch FPV quad) / 機体（5 インチ FPV）
MASS = 0.65                 # kg incl. the 4S pack / 電池込み
G = 9.81
T_MAX_G = 2.5               # full up thrust, in g / 最大推力
T_REV_G = 1.5               # full reverse thrust (3D), in g / 最大逆推力
DRAG_LIN = 0.05             # N per m/s / 線形抗力
DRAG_QUAD = 0.012           # N per (m/s)^2 -> ~33 m/s flat out / 二次抗力
RATE_TAU = 0.035            # s, rate loop response / 角速度の応答
THRUST_TAU = 0.03           # s, motor response / モーター応答
SUBSTEP = 1.0 / 250.0       # s, integration step (a 250 Hz "flight controller") / 積分刻み
DT_MAX = 0.1                # s, longest frame stepped (hitches are clamped) / 1 フレームの上限
BODY_R = 0.35               # m, collision radius (rotor tips, the camera) / 衝突半径（ローター先端・カメラ）
CENTRE_Z = 0.15             # m, body centre above the prop origin (skid bottom) / 機体中心の高さ
LAND_SPEED = 4.5            # m/s, softer than this (level, downwards) = landing / 着陸とみなす速さ

# -- ACRO: Betaflight rates / ACRO のレート
RC_RATE, SUPER_RATE, EXPO = 1.0, 0.7, 0.2

# -- ANGLE (DJI-like) / ANGLE モード
ANGLE_MAX = 30.0            # deg tilt / 最大傾斜
CLIMB_MAX = 4.0             # m/s / 最大昇降速度
YAW_RATE_ANGLE = 120.0      # deg/s / 旋回速度
V_MAX_ANGLE = 12.0          # m/s horizontal at full stick / 最大水平速度
ANGLE_KP = 7.0              # 1/s, tilt error -> rate / 傾き誤差 -> 角速度
ANGLE_RATE_MAX = 300.0      # deg/s / 自動水平の角速度上限
VEL_KP = 2.0                # 1/s, speed error -> acceleration / 速度誤差 -> 加速度
ALT_KP = 1.5                # 1/s, height error -> climb rate / 高度誤差 -> 昇降速度
VZ_KP = 4.0                 # 1/s, climb error -> acceleration / 昇降誤差 -> 加速度

# -- 4S LiPo / 4S リポ
CELLS = 4
CAP_MAH = 1500.0
R_PACK = 0.045              # ohm, pack internal resistance (sag) / 内部抵抗（電圧降下）
I_IDLE, I_K = 1.0, 60.0     # A: idle + I_K * (thrust / max)^1.5 / 電流モデル
V_FULL = 4.2 * CELLS
OCV = ((0.0, 3.27), (0.05, 3.50), (0.10, 3.60), (0.20, 3.68), (0.30, 3.73), (0.40, 3.77),
       (0.50, 3.81), (0.60, 3.86), (0.70, 3.93), (0.80, 4.02), (0.90, 4.10), (1.0, 4.20))
LOW_SOC = 0.2               # "LOW BATTERY" below this charge / 低電圧警告

DEAD_ZONE = 0.08
SPAWN_UP = 30.0
FPV_FOV, FPV_UPTILT = 120.0, 25.0
# camera on the prop frame (x fwd, y right, z up): ahead of the front rotor discs (hubs at
# x 0.24, z 0.30, 0.15 m blades), so the 120 deg lens never sees a blade
# カメラ位置（前ローターの回転面より前：120° のレンズにブレードが映らない）
FPV_MOUNT = (0.46, 0.0, 0.20)
CHASE_FOV = 90.0
MODES = ("angle", "acro")
MODE_NAME = {"angle": "ANGLE", "acro": "ACRO 3D"}
VIEWS = ("fpv", "third")
VIEW_NAME = {"fpv": "FIRST PERSON", "third": "THIRD PERSON"}
WHITE, BLACK = (240, 240, 240), (0, 0, 0)
GREEN, AMBER, RED, GREY, CYAN = (120, 255, 140), (255, 196, 64), (255, 80, 80), (150, 150, 150), (110, 210, 255)


# ---------------------------------------------------------------------------
# small vector helpers (CARLA frame: x forward, y right, z up) / ベクトル補助
# ---------------------------------------------------------------------------
def clamp(v, lo=-1.0, hi=1.0):
    return lo if v < lo else hi if v > hi else v


def add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def mul(a, k):
    return (a[0] * k, a[1] * k, a[2] * k)


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def norm(a):
    return math.sqrt(dot(a, a))


def unit(a, fallback=(1.0, 0.0, 0.0)):
    n = norm(a)
    return mul(a, 1.0 / n) if n > 1e-12 else fallback


def finite(*vs):
    return all(math.isfinite(c) for v in vs for c in v)


def orthonormal(f, u):
    """(f, r, u) re-orthonormalised (Gram-Schmidt), r = u x f as in CARLA's
    basis. / 正規直交化（CARLA の基底：右 = 上 x 前）。"""
    f = unit(f)
    u = unit(sub(u, mul(f, dot(u, f))), (0.0, 0.0, 1.0))
    return f, cross(u, f), u


def basis_from_rot(pitch, yaw, roll=0.0):
    """CARLA rotation (deg) -> (forward, right, up). / 回転 -> 基底。"""
    return pd.cam_axes(pitch, yaw, roll)


def rot_from_basis(f, r, u):
    """(forward, right, up) -> CARLA (pitch, yaw, roll) in degrees (inverse of
    carla.Transform's axes). / 基底 -> CARLA の回転（度）。"""
    pitch = math.degrees(math.asin(clamp(f[2])))
    if math.cos(math.radians(pitch)) > 1e-6:
        yaw = math.degrees(math.atan2(f[1], f[0]))
        roll = math.degrees(math.atan2(-r[2], u[2]))
    else:                   # nose straight up / down: roll folded into yaw / 真上・真下
        yaw = math.degrees(math.atan2(-r[0], r[1]))
        roll = 0.0
    return pitch, yaw, roll


def rotate_body(f, r, u, droll, dpitch, dyaw):
    """Turn the body by small angles (deg) about its own axes: roll right
    (right side down), pitch up (nose up), yaw right. / 機体軸まわりの小回転。"""
    if droll:
        a = math.radians(droll)
        ca, sa = math.cos(a), math.sin(a)
        r, u = sub(mul(r, ca), mul(u, sa)), add(mul(u, ca), mul(r, sa))
    if dpitch:
        a = math.radians(dpitch)
        ca, sa = math.cos(a), math.sin(a)
        f, u = add(mul(f, ca), mul(u, sa)), sub(mul(u, ca), mul(f, sa))
    if dyaw:
        a = math.radians(dyaw)
        ca, sa = math.cos(a), math.sin(a)
        f, r = add(mul(f, ca), mul(r, sa)), sub(mul(r, ca), mul(f, sa))
    return orthonormal(f, u)


def heading_of(f, r, fallback=0.0):
    """Compass heading (CARLA yaw, deg) of the nose, from the right vector when
    the nose points straight up / down. / 機首の方位（真上・真下なら右ベクトルから）。"""
    if math.hypot(f[0], f[1]) > 0.05:
        return math.degrees(math.atan2(f[1], f[0]))
    if math.hypot(r[0], r[1]) > 0.05:
        return math.degrees(math.atan2(r[1], r[0])) - 90.0
    return fallback


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


# ---------------------------------------------------------------------------
# stick maps (pure) / スティックの変換
# ---------------------------------------------------------------------------
def bf_rate(stick, rc_rate=RC_RATE, super_rate=SUPER_RATE, expo=EXPO):
    """Betaflight "Betaflight rates": stick -1..1 -> deg/s. RC rate 1.0, super
    rate 0.7, expo 0.2 give 667 deg/s at full stick (maths in drone_rates.py).
    Betaflight のレート曲線（式は drone_rates.py）。"""
    return dr.bf_rate(stick, rc_rate, super_rate, expo)


def throttle_3d(stick, up_g=T_MAX_G, rev_g=T_REV_G, expo=0.0):
    """3D-mode collective: stick -1..1 (up +) -> thrust in g. Centred = 0,
    up -> +2.5 g, down -> -1.5 g (reverse); ``expo`` softens the centre.
    3D モードの推力（中央で 0、expo で中央付近を穏やかに）。"""
    return dr.throttle_3d(stick, up_g, rev_g, expo)


def stick_for_thrust(g, up_g=T_MAX_G, expo=0.0):
    """Inverse of throttle_3d for an upward thrust ``g`` (in g): the stick
    0..1 that gives it (bisection; the curve rises monotonically).
    上向き推力 g を出すスティック位置（throttle_3d の逆関数）。"""
    target = clamp(g / max(up_g, 1e-6), 0.0, 1.0)
    if not expo:
        return target
    lo, hi = 0.0, 1.0
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if dr.throttle_3d(mid, 1.0, 1.0, expo) < target:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def pad_sticks(ax, dz=DEAD_ZONE):
    """Normalised gamepad axes (SDL: up = -1) -> Mode 2 sticks: thr (left Y,
    up +), yaw (left X), pitch (right Y, up = forward +), roll (right X).
    ゲームパッド軸 -> モード 2 のスティック値。"""
    return {"thr": -pd.dead(ax.get("ly", 0.0), dz), "yaw": pd.dead(ax.get("lx", 0.0), dz),
            "pitch": -pd.dead(ax.get("ry", 0.0), dz), "roll": pd.dead(ax.get("rx", 0.0), dz)}


class KeySticks(object):
    """Keyboard holds -> sticks, ramped like a thumb. In ACRO the throttle stays
    where you leave it (W / S move it), in ANGLE W / S climb / descend while
    held. / キーボード -> スティック値（ACRO のスロットルは押した分だけ動いて残る）。"""
    RAMP, BACK, THR_RATE = 6.0, 8.0, 0.6

    def __init__(self):
        self.v = {"thr": 0.0, "yaw": 0.0, "pitch": 0.0, "roll": 0.0}
        self.acro_thr = 0.0

    def sticks(self, held, mode, dt):
        h = lambda a: 1.0 if a in held else 0.0  # noqa: E731
        dt = max(0.0, min(dt, 0.2))
        acro = mode == "acro"
        span = 0.5 if acro else 1.0
        targets = {"yaw": (h("dr_yaw_right") - h("dr_yaw_left")) * (0.7 if acro else 1.0),
                   "pitch": (h("dr_pitch_fwd") - h("dr_pitch_back")) * span,
                   "roll": (h("dr_roll_right") - h("dr_roll_left")) * span}
        for k, tgt in targets.items():
            rate = self.RAMP if tgt else self.BACK
            step = rate * dt
            self.v[k] += clamp(tgt - self.v[k], -step, step)
        if acro:
            self.acro_thr = clamp(self.acro_thr + (h("dr_up") - h("dr_down")) * self.THR_RATE * dt)
            self.v["thr"] = self.acro_thr
        else:
            self.v["thr"] = h("dr_up") - h("dr_down")
        return dict(self.v)


def merge_sticks(a, b):
    """Per stick, the input pushed further (gamepad or keyboard). / 大きい方。"""
    return {k: (a.get(k, 0.0) if abs(a.get(k, 0.0)) >= abs(b.get(k, 0.0)) else b[k]) for k in ("thr", "yaw", "pitch", "roll")}


class PadEdges(object):
    """Rising edges of the gamepad buttons -> window actions. / ボタンの立ち上がり。"""
    PAD = {"lb": "mode", "rb": "camera", "a": "respawn_crashed", "back": "respawn", "start": "help"}

    def __init__(self):
        self.prev = {}

    def __call__(self, pressed):
        out = []
        for k, name in self.PAD.items():
            now = bool(pressed.get(k))
            if now and not self.prev.get(k):
                out.append(name)
            self.prev[k] = now
        return out


def next_mode(mode):
    return MODES[(MODES.index(mode) + 1) % len(MODES)] if mode in MODES else MODES[0]


def next_view(view):
    return VIEWS[(VIEWS.index(view) + 1) % len(VIEWS)] if view in VIEWS else VIEWS[0]


# ---------------------------------------------------------------------------
# battery / 電池
# ---------------------------------------------------------------------------
def ocv_cell(soc):
    """Resting cell voltage at state of charge 0..1 (LiPo curve). / 開放電圧。"""
    soc = clamp(soc, 0.0, 1.0)
    for (s0, v0), (s1, v1) in zip(OCV, OCV[1:]):
        if soc <= s1:
            return v0 + (v1 - v0) * (soc - s0) / (s1 - s0)
    return OCV[-1][1]


class Battery(object):
    """A 4S 1500 mAh pack: current from thrust, voltage = OCV - I R (sag).
    4S 1500 mAh：推力から電流、電圧 = 開放電圧 - 電流 x 内部抵抗。"""

    def __init__(self):
        self.mah, self.current = 0.0, I_IDLE
        self.volts = V_FULL - I_IDLE * R_PACK

    @property
    def soc(self):
        return clamp(1.0 - self.mah / CAP_MAH, 0.0, 1.0)

    @property
    def empty(self):
        return self.soc <= 0.0

    @property
    def low(self):
        return self.soc < LOW_SOC

    def factor(self):
        """Thrust available now: scales with the loaded voltage, 0 when empty.
        今使える推力の割合（負荷時電圧に比例、空なら 0）。"""
        return 0.0 if self.empty else clamp(self.volts / V_FULL, 0.0, 1.0)

    def step(self, dt, thrust_frac):
        self.current = I_IDLE + I_K * abs(clamp(thrust_frac)) ** 1.5
        self.mah += self.current * max(0.0, dt) / 3.6
        self.volts = max(0.0, ocv_cell(self.soc) * CELLS - self.current * R_PACK)


# ---------------------------------------------------------------------------
# wind / 風
# ---------------------------------------------------------------------------
class Wind(object):
    """Light wind: a steady part plus gusts (Ornstein-Uhlenbeck, 3 s). / 弱い風と突風。"""

    def __init__(self, mean=1.5, seed=None):
        self.rng = random.Random(seed)
        a = self.rng.uniform(0.0, 2.0 * math.pi)
        self.mean = (mean * math.cos(a), mean * math.sin(a), 0.0)
        self.gust = [0.0, 0.0, 0.0]
        self.sigma = 0.6 * mean

    def step(self, dt):
        if self.sigma <= 0.0:
            return self.mean
        dt = max(0.0, dt)
        k = math.exp(-dt / 3.0)
        s = self.sigma * math.sqrt(max(0.0, 1.0 - k * k))
        for i in range(3):
            self.gust[i] = self.gust[i] * k + self.rng.gauss(0.0, s) * (0.3 if i == 2 else 1.0)
        return add(self.mean, tuple(self.gust))

    @property
    def now(self):
        return add(self.mean, tuple(self.gust))


# ---------------------------------------------------------------------------
# flight physics + modes (pure, no CARLA) / 飛行物理とモード
# ---------------------------------------------------------------------------
class FlightSim(object):
    """The drone. ``pos`` is the body centre (CARLA metres), ``basis`` its
    (forward, right, up), ``omega`` the body rates (roll right, pitch up, yaw
    right; deg/s), ``thrust`` in newtons along up. ``step(dt, sticks, ray)``
    advances it; ``ray(a, b)`` returns the hit points along a segment (CARLA:
    world.cast_ray), or None for no world (a flat floor at ``floor`` if set).
    機体の状態と物理。ray(a, b) は線分上の衝突点（CARLA では cast_ray）。"""

    def __init__(self, spawn=(0.0, 0.0, SPAWN_UP), yaw=0.0, home=None, mode="angle", wind=1.5,
                 seed=None, floor=None, rates=None):
        self.rates = dr.clean(rates)    # drone_rates.py values (defaults = the constants above) / レート設定
        self.spawn, self.spawn_yaw = tuple(spawn), float(yaw)
        self.home = tuple(home) if home is not None else (spawn[0], spawn[1], spawn[2] - SPAWN_UP)
        self.mode = mode if mode in MODES else "angle"
        self.wind = Wind(wind, seed)
        self.floor = floor
        self.t = 0.0
        self.reset()

    # -- state / 状態
    def reset(self, spawn=None, yaw=None, home=None):
        """Respawn in the air, level, with a fresh pack. / 空中で再スタート（新しい電池）。"""
        if spawn is not None:
            self.spawn = tuple(spawn)
        if yaw is not None:
            self.spawn_yaw = float(yaw)
        if home is not None:
            self.home = tuple(home)
        self.pos = self.spawn
        self.vel = (0.0, 0.0, 0.0)
        self.basis = basis_from_rot(0.0, self.spawn_yaw, 0.0)
        self.omega = (0.0, 0.0, 0.0)
        self.thrust = MASS * G if self.mode == "angle" else 0.0
        self.thrust_cmd = self.thrust
        self.z_hold = self.pos[2]
        self.battery = Battery()
        self.crashed = self.landed = self.resting = False
        self.crash_reason = ""
        self.armed_at = self.t
        self.stick = {"thr": 0.0, "yaw": 0.0, "pitch": 0.0, "roll": 0.0}

    def set_mode(self, mode):
        self.mode = mode if mode in MODES else "angle"
        self.z_hold = self.pos[2]

    def set_rates(self, values):
        """Apply new drone_rates values (live, mid-flight). / レートを飛行中に適用。"""
        self.rates = dr.clean(values)

    @property
    def t_max(self):
        return self.rates["thrust_up_g"] * MASS * G * self.battery.factor()

    def hover_stick(self):
        """ACRO left-stick position that hovers now. / ACRO でホバリングするスロットル位置。"""
        r = self.rates
        return stick_for_thrust(1.0 / max(self.battery.factor(), 1e-3), r["thrust_up_g"], r["thr_expo"])

    # -- control / 制御
    def targets(self, sticks):
        """(rate command (roll, pitch, yaw) deg/s, thrust command N) of the
        current mode. / モードごとの角速度指令と推力指令。"""
        f, r, u = self.basis
        R = self.rates
        if self.mode == "acro":
            rates = (dr.axis_rate(R, "roll", sticks["roll"]), -dr.axis_rate(R, "pitch", sticks["pitch"]),
                     dr.axis_rate(R, "yaw", sticks["yaw"]))
            th = throttle_3d(sticks["thr"], R["thrust_up_g"], R["thrust_rev_g"], R["thr_expo"]) \
                * MASS * G * self.battery.factor()
            return rates, th
        # ANGLE: stick -> velocity -> acceleration -> tilt + thrust / 速度 -> 加速度 -> 傾きと推力
        h = math.radians(heading_of(f, r, self.spawn_yaw))
        hf, hr = (math.cos(h), math.sin(h)), (-math.sin(h), math.cos(h))
        vmax, climb, kv = R["angle_max_speed"], R["angle_climb"], R["angle_brake"]
        vdx = vmax * (sticks["pitch"] * hf[0] + sticks["roll"] * hr[0])
        vdy = vmax * (sticks["pitch"] * hf[1] + sticks["roll"] * hr[1])
        if abs(sticks["thr"]) > 1e-6:
            vz_des = sticks["thr"] * climb
            self.z_hold = self.pos[2]
        else:
            vz_des = clamp(ALT_KP * (self.z_hold - self.pos[2]), -climb, climb)
        drag = self.drag_force()
        ax = kv * (vdx - self.vel[0]) - drag[0] / MASS
        ay = kv * (vdy - self.vel[1]) - drag[1] / MASS
        az = VZ_KP * (vz_des - self.vel[2]) - drag[2] / MASS
        fz = max(0.2 * G, G + az) * MASS
        fh = math.hypot(ax, ay) * MASS
        lim = fz * math.tan(math.radians(R["angle_max_tilt"]))
        k = min(1.0, lim / fh) if fh > 1e-9 else 1.0
        fvec = (ax * MASS * k, ay * MASS * k, fz)
        up_des = unit(fvec, (0.0, 0.0, 1.0))
        th = clamp(dot(fvec, u), 0.0, self.t_max)
        # tilt error in the body frame -> roll / pitch rates / 機体座標の傾き誤差 -> 角速度
        ub = (dot(up_des, f), dot(up_des, r), dot(up_des, u))
        lean = math.hypot(ub[0], ub[1])
        ang = math.degrees(math.atan2(lean, ub[2]))
        if lean > 1e-9:
            er, ep = ang * ub[1] / lean, -ang * ub[0] / lean
        else:
            er, ep = (ang, 0.0)
        rates = (clamp(ANGLE_KP * er, -ANGLE_RATE_MAX, ANGLE_RATE_MAX),
                 clamp(ANGLE_KP * ep, -ANGLE_RATE_MAX, ANGLE_RATE_MAX),
                 R["angle_yaw_rate"] * sticks["yaw"])
        return rates, th

    def drag_force(self):
        vr = sub(self.vel, self.wind.now)
        s = norm(vr)
        return mul(vr, -(DRAG_LIN + DRAG_QUAD * s))

    # -- the step / 1 ステップ
    def step(self, dt, sticks=None, ray=None):
        """Advance by ``dt`` seconds (clamped to 0..DT_MAX, NaN = 0). Returns
        the events: "crash", "landed", "takeoff", "rest". / dt 秒進める（イベントを返す）。"""
        try:
            dt = float(dt)
        except (TypeError, ValueError):
            dt = 0.0
        if not math.isfinite(dt) or dt <= 0.0:
            return []
        dt = min(dt, DT_MAX)
        self.t += dt
        sticks = {k: clamp(float((sticks or {}).get(k, 0.0) or 0.0)) for k in ("thr", "yaw", "pitch", "roll")}
        sticks = {k: (v if math.isfinite(v) else 0.0) for k, v in sticks.items()}
        self.stick = sticks
        self.wind.step(dt)
        if self.crashed:
            return self._fall(dt, ray)
        saved = (self.pos, self.vel, self.basis, self.omega, self.thrust)
        prev = self.pos
        n = max(1, int(math.ceil(dt / SUBSTEP - 1e-9)))
        h = dt / n
        ka, kt = 1.0 - math.exp(-h / RATE_TAU), 1.0 - math.exp(-h / THRUST_TAU)
        events = []
        thr_sum = 0.0
        for _ in range(n):
            rates, th = self.targets(sticks)
            self.thrust_cmd = th
            self.omega = tuple(o + (c - o) * ka for o, c in zip(self.omega, rates))
            self.thrust += (th - self.thrust) * kt
            f, r, u = rotate_body(*self.basis, droll=self.omega[0] * h, dpitch=self.omega[1] * h,
                                  dyaw=self.omega[2] * h)
            self.basis = (f, r, u)
            thr_sum += abs(self.thrust)
            if self.landed:
                if self.thrust * u[2] > MASS * G * 1.02:
                    self.landed = False
                    events.append("takeoff")
                else:               # sits level on its skids, only turns / 水平に着地したまま（旋回のみ）
                    self.vel = (0.0, 0.0, 0.0)
                    self.omega = (0.0, 0.0, self.omega[2])
                    self.basis = basis_from_rot(0.0, heading_of(f, r, self.spawn_yaw), 0.0)
                    continue
            acc = add(mul(u, self.thrust / MASS), mul(self.drag_force(), 1.0 / MASS))
            acc = (acc[0], acc[1], acc[2] - G)
            self.vel = add(self.vel, mul(acc, h))
            self.pos = add(self.pos, mul(self.vel, h))
        self.battery.step(dt, thr_sum / n / max(T_MAX_G * MASS * G, 1e-9))
        if not finite(self.pos, self.vel, *self.basis) or not finite(self.omega, (self.thrust,)):
            self.pos, self.vel, self.basis, self.omega, self.thrust = saved
            self.vel, self.omega = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
            return events + ["nan"]
        if not self.landed:
            events += self._collide(prev, ray)
        return events

    def _hits(self, a, b, ray):
        if ray is not None:
            pts = list(ray(a, b) or [])
        elif self.floor is not None and min(a[2], b[2]) <= self.floor <= max(a[2], b[2]) and a[2] != b[2]:
            t = (a[2] - self.floor) / (a[2] - b[2])
            pts = [add(a, mul(sub(b, a), t))]
        else:
            pts = []
        return sorted(pts, key=lambda p: norm(sub(p, a)))

    def _collide(self, prev, ray):
        """One segment along this frame's motion, a body radius ahead: the first
        hit is a landing (slow, level, from above) or a crash. / 移動線分の衝突判定。"""
        move = sub(self.pos, prev)
        d = norm(move)
        if d < 1e-4:
            return []
        end = add(self.pos, mul(move, BODY_R / d))
        hits = self._hits(prev, end, ray)
        if not hits:
            return []
        p = hits[0]
        f, r, u = self.basis
        speed = norm(self.vel)
        hv = math.hypot(self.vel[0], self.vel[1])
        if (speed < LAND_SPEED and u[2] > 0.85 and p[2] < prev[2] - 0.05 and self.vel[2] <= 0.0
                and hv < 1.5):
            self.pos = (self.pos[0], self.pos[1], p[2] + CENTRE_Z)
            self.vel = (0.0, 0.0, 0.0)
            self.omega = (0.0, 0.0, 0.0)
            self.basis = basis_from_rot(0.0, heading_of(f, r, self.spawn_yaw), 0.0)
            self.landed = True
            self.z_hold = self.pos[2]
            return ["landed"]
        back = mul(unit(move), min(BODY_R, norm(sub(p, prev))))
        self.pos = sub(p, back) if norm(sub(p, prev)) > BODY_R else prev
        self.crashed = True
        self.crash_reason = "impact %.0f km/h" % (speed * 3.6)
        self.thrust = self.thrust_cmd = 0.0
        # bounce off and tumble / 跳ね返って転がる
        self.vel = mul(self.vel, -0.25)
        rng = self.wind.rng
        self.omega = (rng.uniform(-400, 400), rng.uniform(-400, 400), rng.uniform(-200, 200))
        return ["crash"]

    def _fall(self, dt, ray):
        """A crashed drone tumbles to the ground and lies there. / 墜落機は地面まで落ちる。"""
        if self.resting:
            return []
        prev = self.pos
        decay = math.exp(-dt * 1.5)
        self.vel = (self.vel[0] * decay, self.vel[1] * decay, self.vel[2] - G * dt)
        self.pos = add(self.pos, mul(self.vel, dt))
        self.omega = mul(self.omega, math.exp(-dt * 0.8))
        self.basis = rotate_body(*self.basis, droll=self.omega[0] * dt, dpitch=self.omega[1] * dt,
                                 dyaw=self.omega[2] * dt)
        end = (self.pos[0], self.pos[1], self.pos[2] - CENTRE_Z)
        hits = self._hits(prev, end, ray)
        if hits or self.pos[2] < self.home[2] - 300.0:
            p = hits[0] if hits else self.pos
            self.pos = (p[0], p[1], p[2] + CENTRE_Z * 0.6)
            self.vel, self.omega = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
            self.resting = True
            return ["rest"]
        return []

    # -- outputs / 出力
    def rotation(self):
        """CARLA (pitch, yaw, roll) of the body. / 機体の回転。"""
        return rot_from_basis(*self.basis)

    def prop_location(self):
        """Where the prop's origin (skid bottom) goes. / 小道具の原点の位置。"""
        return sub(self.pos, mul(self.basis[2], CENTRE_Z))

    def camera_basis(self, uptilt=FPV_UPTILT):
        """(forward, right, up) of the FPV camera: body pitched up by
        ``uptilt``. / FPV カメラの基底（機体から上向き）。"""
        f, r, u = self.basis
        a = math.radians(uptilt)
        return add(mul(f, math.cos(a)), mul(u, math.sin(a))), r, sub(mul(u, math.cos(a)), mul(f, math.sin(a)))

    def telemetry(self):
        """Values for the OSD / HUD. / OSD・HUD 用の値。"""
        f, r, u = self.basis
        pitch, yaw, roll = self.rotation()
        dx, dy = self.home[0] - self.pos[0], self.home[1] - self.pos[1]
        dist = math.hypot(dx, dy)
        hdg = heading_of(f, r, self.spawn_yaw)
        bearing = wrap180(math.degrees(math.atan2(dy, dx)) - hdg) if dist > 0.5 else 0.0
        b = self.battery
        lq = 100.0 if dist < 300.0 else clamp(100.0 - (dist - 300.0) / 17.0, 0.0, 100.0)
        tmax = self.rates["thrust_up_g"] * MASS * G
        warn = []
        if self.crashed:
            warn.append("CRASH")
        if b.empty:
            warn.append("BATTERY EMPTY")
        elif b.low:
            warn.append("LOW BATTERY")
        if lq < 30.0:
            warn.append("LOW LQ")
        return {"mode": self.mode, "mode_name": MODE_NAME[self.mode], "armed_s": max(0.0, self.t - self.armed_at),
                "volts": b.volts, "cell": b.volts / CELLS, "mah": b.mah, "amps": b.current, "soc": b.soc,
                "thr_pct": 100.0 * self.thrust_cmd / tmax, "alt": self.pos[2] - self.home[2],
                "kmh": norm(self.vel) * 3.6, "vz": self.vel[2], "home_dist": dist, "home_bearing": bearing,
                "heading": hdg % 360.0, "pitch": pitch, "yaw": yaw, "roll": roll, "lq": lq,
                "crashed": self.crashed, "landed": self.landed, "warnings": warn}


# ---------------------------------------------------------------------------
# chase camera (pure) / 追従カメラ
# ---------------------------------------------------------------------------
class Chase(object):
    """Smooth third-person camera behind / above the drone: follows the flight
    direction when fast, the nose otherwise, never the body's roll or pitch.
    滑らかな三人称カメラ（速い時は進行方向、遅い時は機首方向に追従）。"""
    BACK, UP, YAW_TAU, POS_TAU = 3.4, 1.2, 0.35, 0.10

    def __init__(self):
        self.yaw, self.pos = None, None

    def reset(self):
        self.yaw, self.pos = None, None

    def update(self, body, vel, nose_yaw, dt):
        hv = math.hypot(vel[0], vel[1])
        want = math.degrees(math.atan2(vel[1], vel[0])) if hv > 4.0 else nose_yaw
        if self.yaw is None:
            self.yaw = want
        else:
            k = 1.0 - math.exp(-max(0.0, dt) / self.YAW_TAU)
            self.yaw = wrap180(self.yaw + wrap180(want - self.yaw) * k)
        a = math.radians(self.yaw)
        target = (body[0] - math.cos(a) * self.BACK, body[1] - math.sin(a) * self.BACK, body[2] + self.UP)
        if self.pos is None or norm(sub(target, self.pos)) > 30.0:
            self.pos = target
        else:
            k = 1.0 - math.exp(-max(0.0, dt) / self.POS_TAU)
            self.pos = add(self.pos, mul(sub(target, self.pos), k))
        d = sub(body, self.pos)
        yaw = math.degrees(math.atan2(d[1], d[0]))
        pitch = math.degrees(math.atan2(d[2], max(1e-6, math.hypot(d[0], d[1]))))
        return self.pos, (pitch, yaw, 0.0)


# ---------------------------------------------------------------------------
# OSD geometry (pure) / OSD の幾何
# ---------------------------------------------------------------------------
def horizon_line(basis, fov, size):
    """The true horizon in the picture of a camera with ``basis`` (forward,
    right, up): ((point closest to the centre), (unit direction), (unit "sky"
    direction)) in pixels, or None when it is not in the picture.
    カメラ画像中の水平線（中心に最も近い点・方向・空側の向き）。"""
    f, r, u = basis
    w, h = size
    F = w / (2.0 * math.tan(math.radians(fov) / 2.0))
    cx, cy = w / 2.0, h / 2.0
    # world z of the ray through (px, py): F f_z + r_z (px - cx) - u_z (py - cy) = 0
    A, B = r[2], -u[2]
    n = math.hypot(A, B)
    if n < 1e-9:
        return None             # looking straight up / down / 真上・真下
    C = F * f[2]
    s = C / n                   # signed distance of the centre from the line / 中心からの距離
    sky = (A / n, B / n)
    p0 = (cx - sky[0] * s, cy - sky[1] * s)
    if not (-w <= p0[0] <= 2 * w and -h <= p0[1] <= 2 * h):
        return None
    return p0, (-sky[1], sky[0]), sky


def ladder_points(basis, fov, size, steps=(-30, -20, -10, 10, 20, 30)):
    """[(deg, (x, y))] where the elevations ``steps`` cross the picture's
    vertical through the nose heading. / ピッチラダーの各段の画面位置。"""
    f, r, u = basis
    w, h = size
    F = w / (2.0 * math.tan(math.radians(fov) / 2.0))
    hz = (f[0], f[1], 0.0)
    if norm(hz) < 0.05:
        return []
    hz = unit(hz)
    out = []
    for deg in steps:
        a = math.radians(deg)
        d = (hz[0] * math.cos(a), hz[1] * math.cos(a), math.sin(a))
        c0, c1, c2 = dot(d, f), dot(d, r), dot(d, u)
        if c0 < 0.05:
            continue
        out.append((deg, (w / 2.0 + F * c1 / c0, h / 2.0 - F * c2 / c0)))
    return out


def fmt_timer(s):
    s = int(max(0.0, s))
    return "%02d:%02d" % (s // 60, s % 60)


# ---------------------------------------------------------------------------
# OSD drawing (pygame, no CARLA) / OSD 描画
# ---------------------------------------------------------------------------
class Osd(object):
    """Betaflight-style FPV OSD (white with a black outline), the analogue
    video look, the third-person HUD, the crash banner and the help overlay.
    Betaflight 風 OSD・アナログ映像風の効果・三人称 HUD・墜落表示・ヘルプ。"""

    def __init__(self, size, analog=True, seed=1):
        import pygame
        self.pg = pygame
        pygame.font.init()
        self.w, self.h = size
        self.k = k = max(0.6, self.h / 720.0)
        bold = pygame.font.match_font("dejavusansmono", bold=True) or \
            pygame.font.match_font("liberationmono,monospace", bold=True)
        cjk = pygame.font.match_font("notosanscjkjp,notosanscjk,notosansmonocjkjp,droidsansfallback") or bold
        self.f = pygame.font.Font(bold, int(22 * k))
        self.fs = pygame.font.Font(bold, int(15 * k))
        self.fb = pygame.font.Font(bold, int(44 * k))
        self.fj = pygame.font.Font(cjk, int(22 * k))
        self.ow = max(1, int(round(1.5 * k)))
        self.cache = {}
        self.hud = pd.Hud(size)             # third person + help panels / 三人称・ヘルプ
        self.analog = analog
        self.noise, self.overlay = [], None
        if analog:
            self._make_analog(seed)

    # -- analogue look / アナログ映像風
    def _make_analog(self, seed):
        import numpy as np
        pg = self.pg
        rng = np.random.default_rng(seed)
        w2, h2 = max(1, self.w // 2), max(1, self.h // 2)
        for _ in range(4):
            s = pg.Surface((w2, h2), pg.SRCALPHA)
            v = rng.integers(0, 256, (w2, h2), dtype=np.uint8)
            rgb = pg.surfarray.pixels3d(s)
            rgb[:, :, 0] = v
            rgb[:, :, 1] = v
            rgb[:, :, 2] = v
            del rgb
            a = pg.surfarray.pixels_alpha(s)
            a[:, :] = (rng.random((w2, h2)) < 0.5).astype(np.uint8) * 255
            del a
            self.noise.append(pg.transform.scale(s, (self.w, self.h)))
        ov = pg.Surface((self.w, self.h), pg.SRCALPHA)
        xs = (np.arange(self.w) - self.w / 2.0) / (self.w / 2.0)
        ys = (np.arange(self.h) - self.h / 2.0) / (self.h / 2.0)
        rr = np.sqrt(xs[:, None] ** 2 * 0.8 + ys[None, :] ** 2 * 0.9)
        alpha = np.clip((rr - 0.55) * 170.0, 0, 150)
        alpha[:, ::3] += 26                                        # scanlines / 走査線
        a = pg.surfarray.pixels_alpha(ov)
        a[:, :] = np.clip(alpha, 0, 255).astype(np.uint8)
        del a
        self.overlay = ov

    def video(self, surf, lq=100.0, t=0.0):
        """Noise (more when the link is weak), scanlines, vignette. / ノイズ・走査線・周辺減光。"""
        if not self.analog or not self.noise:
            return
        n = self.noise[int(t * 30.0) % len(self.noise)]
        n.set_alpha(int(10 + (100.0 - clamp(lq, 0.0, 100.0)) * 1.4))
        surf.blit(n, (0, 0))
        surf.blit(self.overlay, (0, 0))

    # -- text / 文字
    def text(self, surf, s, pos, color=WHITE, font=None, anchor="topleft"):
        """White OSD text with a black outline (cached). / 黒縁取りの白文字（キャッシュ）。"""
        pg = self.pg
        font = font or self.f
        key = (s, id(font), color)
        img = self.cache.get(key)
        if img is None:
            fg = font.render(s, True, color)
            bg = font.render(s, True, BLACK)
            o = self.ow
            img = pg.Surface((fg.get_width() + 2 * o, fg.get_height() + 2 * o), pg.SRCALPHA)
            for dx in (-o, 0, o):
                for dy in (-o, 0, o):
                    if dx or dy:
                        img.blit(bg, (o + dx, o + dy))
            img.blit(fg, (o, o))
            if len(self.cache) > 600:
                self.cache.clear()
            self.cache[key] = img
        r = img.get_rect(**{anchor: (int(pos[0]), int(pos[1]))})
        surf.blit(img, r)
        return r

    def line(self, surf, a, b, color=WHITE, width=2):
        pg = self.pg
        w = max(1, int(width * self.k))
        pg.draw.line(surf, BLACK, a, b, w + 2 * self.ow)
        pg.draw.line(surf, color, a, b, w)

    # -- FPV OSD / FPV の OSD
    def fpv(self, surf, tm, cam_basis, fov, t=0.0):
        k = self.k
        w, h = self.w, self.h
        cx, cy = w / 2.0, h / 2.0
        box = (w * 0.26, h * 0.18, w * 0.74, h * 0.82)          # AHI area / 水平儀の範囲
        inbox = lambda p: box[0] <= p[0] <= box[2] and box[1] <= p[1] <= box[3]  # noqa: E731
        hl = horizon_line(cam_basis, fov, (w, h))
        if hl is not None:
            p0, d, sky = hl
            if inbox(p0):
                L = w * 0.13
                g = w * 0.025                                   # centre gap / 中央の隙間
                for sgn in (-1, 1):
                    a = (p0[0] + d[0] * g * sgn, p0[1] + d[1] * g * sgn)
                    b = (p0[0] + d[0] * L * sgn, p0[1] + d[1] * L * sgn)
                    self.line(surf, a, b, WHITE, 2)
            for deg, p in ladder_points(cam_basis, fov, (w, h)):
                if not inbox(p):
                    continue
                L, g = w * 0.055, w * 0.02
                tick = 8 * k * (1 if deg > 0 else -1)      # ticks point at the horizon / 水平線向き
                for sgn in (-1, 1):
                    a = (p[0] + d[0] * g * sgn, p[1] + d[1] * g * sgn)
                    b = (p[0] + d[0] * L * sgn, p[1] + d[1] * L * sgn)
                    if deg < 0:                                 # below the horizon: dashed / 下側は破線
                        m = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
                        self.line(surf, a, ((a[0] + m[0]) / 2, (a[1] + m[1]) / 2), WHITE, 1)
                        self.line(surf, m, ((m[0] + b[0]) / 2, (m[1] + b[1]) / 2), WHITE, 1)
                    else:
                        self.line(surf, a, b, WHITE, 1)
                    self.line(surf, b, (b[0] - sky[0] * tick, b[1] - sky[1] * tick), WHITE, 1)
                    lab = (b[0] + d[0] * 14 * k * sgn, b[1] + d[1] * 14 * k * sgn)
                    self.text(surf, "%d" % abs(deg), lab, WHITE, self.fs, "center")
        # crosshair / 照準
        s = 14 * k
        self.line(surf, (cx - 2.2 * s, cy), (cx - 0.7 * s, cy), WHITE, 2)
        self.line(surf, (cx + 0.7 * s, cy), (cx + 2.2 * s, cy), WHITE, 2)
        self.line(surf, (cx, cy - 0.7 * s), (cx, cy - 0.15 * s), WHITE, 2)
        # corners / 四隅
        m = 34 * k
        self.text(surf, tm["mode_name"], (m, m), WHITE, self.f)
        self.text(surf, "LQ %3.0f" % tm["lq"], (w - m, m), WHITE if tm["lq"] >= 50 else RED, self.f, "topright")
        self.text(surf, "HIL FPV", (cx, m * 0.8), WHITE, self.fs, "midtop")
        # home arrow + distance / ホーム方向と距離
        self._home(surf, (cx, m * 0.8 + 44 * k), tm["home_bearing"], tm["home_dist"])
        # speed (left) and altitude (right) / 速度（左）・高度（右）
        self.text(surf, "%3.0f KM/H" % tm["kmh"], (m, cy), WHITE, self.f, "midleft")
        vz = tm.get("vz", 0.0)
        arrow = " ^" if vz > 0.4 else " v" if vz < -0.4 else "  "
        self.text(surf, "%5.1f M%s" % (tm["alt"], arrow), (w - m, cy), WHITE, self.f, "midright")
        # bottom: battery, mAh, throttle, timer / 下段：電池・mAh・スロットル・タイマー
        col = RED if tm["soc"] < LOW_SOC else WHITE
        r = self._battery_icon(surf, (m, h - m - 58 * k), tm["soc"], col)
        self.text(surf, "%5.2fV" % tm["volts"], (r.right + 8 * k, r.centery), col, self.f, "midleft")
        self.text(surf, "%4.0f MAH" % tm["mah"], (m, h - m), col, self.f, "bottomleft")
        self.text(surf, "THR %3.0f%%" % tm["thr_pct"], (cx, h - m), WHITE, self.f, "midbottom")
        self.text(surf, "%4.1fA" % tm["amps"], (cx, h - m - 30 * k), WHITE, self.fs, "midbottom")
        self.text(surf, "ARM " + fmt_timer(tm["armed_s"]), (w - m, h - m), WHITE, self.f, "bottomright")
        self.text(surf, "%03.0f" % tm["heading"], (w - m, h - m - 30 * k), WHITE, self.fs, "bottomright")
        # warnings (blinking) / 警告（点滅）
        warn = [x for x in tm["warnings"] if x != "CRASH"]
        if warn and int(t * 2.5) % 2 == 0:
            self.text(surf, "  ".join(warn), (cx, h * 0.66), WHITE, self.f, "center")
        if tm.get("landed"):
            self.text(surf, "LANDED", (cx, h * 0.72), WHITE, self.f, "center")

    def _home(self, surf, c, bearing, dist):
        """Arrow to home relative to the nose (up = straight ahead) + distance.
        ホームへの矢印（上 = 前方）と距離。"""
        pg = self.pg
        k = self.k
        s = 13 * k
        a = math.radians(bearing)
        ca, sa = math.cos(a), math.sin(a)
        pts = [(0.0, -s), (0.7 * s, 0.75 * s), (0.0, 0.35 * s), (-0.7 * s, 0.75 * s)]
        poly = [(c[0] + x * ca - y * sa, c[1] + x * sa + y * ca) for x, y in pts]
        pg.draw.polygon(surf, BLACK, poly, 0)
        inner = [(c[0] + 0.72 * (x * ca - y * sa), c[1] + 0.72 * (x * sa + y * ca)) for x, y in pts]
        pg.draw.polygon(surf, WHITE, inner, 0)
        self.text(surf, "%.0fM" % dist if dist < 10000 else "%.1fKM" % (dist / 1000.0),
                  (c[0] + 20 * k, c[1]), WHITE, self.f, "midleft")

    def _battery_icon(self, surf, topleft, soc, col):
        pg = self.pg
        k = self.k
        r = pg.Rect(int(topleft[0]), int(topleft[1]), int(34 * k), int(17 * k))
        pg.draw.rect(surf, BLACK, r.inflate(2 * self.ow + 2, 2 * self.ow + 2))
        pg.draw.rect(surf, col, r, max(1, int(2 * k)))
        nub = pg.Rect(r.right, r.centery - int(4 * k), int(4 * k), int(8 * k))
        pg.draw.rect(surf, col, nub)
        fill = r.inflate(-int(6 * k), -int(6 * k))
        fill.w = int(fill.w * clamp(soc, 0.0, 1.0))
        pg.draw.rect(surf, col, fill)
        return r

    # -- third person / 三人称
    def third(self, surf, tm, view_name="THIRD PERSON"):
        from drone_hud import draw_tilt
        hd = self.hud
        k = hd.k
        x0, y0 = int(24 * k), int(18 * k)
        hd.text(surf, "%s   %s" % (tm["mode_name"], view_name), (x0, y0), WHITE, hd.f)
        x1, y1 = int(24 * k), self.h - int(150 * k)
        hd.text(surf, "ALT %5.1f m" % tm["alt"], (x1, y1), WHITE, hd.fb)
        hd.text(surf, "SPD %4.0f km/h   HDG %03.0f" % (tm["kmh"], tm["heading"]), (x1, y1 + int(50 * k)),
                WHITE, hd.f)
        soc = tm["soc"]
        col = GREEN if soc > 0.4 else AMBER if soc > LOW_SOC else RED
        y = y1 + int(90 * k)
        hd.text(surf, "BAT", (x1, y), GREY, hd.fs)
        hd.bar(surf, (x1 + int(50 * k), y + 4, int(180 * k), int(12 * k)), soc, col)
        hd.text(surf, "%5.2f V  %3.0f%%" % (tm["volts"], soc * 100), (x1 + int(245 * k), y - 2), col, hd.fs)
        draw_tilt(surf, (self.w - int(80 * k), self.h - int(120 * k)), int(50 * k), tm["pitch"], tm["roll"], hd.fs)
        warn = [x for x in tm["warnings"] if x != "CRASH"]
        if warn:
            hd.text(surf, "  ".join(warn), (self.w // 2, int(18 * k)), RED, hd.f, "midtop")
        if tm.get("landed"):
            hd.text(surf, "LANDED", (self.w // 2, int(56 * k)), AMBER, hd.f, "midtop")

    def crash(self, surf, tm, respawn_hint):
        """Big CRASHED banner with the respawn prompt. / 墜落表示と再スタートの案内。"""
        pg = self.pg
        k = self.k
        band = pg.Surface((self.w, int(150 * k)), pg.SRCALPHA)
        band.fill((0, 0, 0, 120))
        surf.blit(band, (0, int(self.h / 2 - 75 * k)))
        self.text(surf, "CRASHED", (self.w / 2, self.h / 2 - 22 * k), RED, self.fb, "center")
        self.text(surf, "press %s to respawn" % respawn_hint, (self.w / 2, self.h / 2 + 22 * k), WHITE, self.f,
                  "center")
        self.text(surf, "%s で再スタート" % respawn_hint, (self.w / 2, self.h / 2 + 52 * k), WHITE, self.fj, "center")
        if tm.get("crash_reason"):
            self.text(surf, tm["crash_reason"], (self.w / 2, self.h / 2 + 82 * k), GREY, self.fs, "center")

    def help(self, surf, info, binds):
        """Help: live controller readout + the controls. / ヘルプ（入力表示と操作一覧）。"""
        pg = self.pg
        hd = self.hud
        k = hd.k
        panel = pg.Surface((self.w - int(80 * k), self.h - int(80 * k)), pg.SRCALPHA)
        panel.fill((6, 10, 18, 225))
        surf.blit(panel, (int(40 * k), int(40 * k)))
        x, y = int(64 * k), int(56 * k)
        lh = int(22 * k)
        hd.text(surf, "CONTROLLER / コントローラ", (x, y), GREEN, hd.fpj, shade=False)
        y += lh + 6
        hd.text(surf, "%s  [%s]" % (info.get("name") or "no gamepad (keyboard only) / パッドなし",
                                    info.get("api", "none")), (x, y), WHITE, hd.fs, shade=False)
        y += lh
        for i, v in enumerate(info.get("raw_axes", [])[:8]):
            hd.text(surf, "axis %d %+.2f" % (i, v), (x, y), WHITE, hd.fs, shade=False)
            hd.bar(surf, (x + int(140 * k), y + 4, int(160 * k), int(10 * k)), (v + 1) / 2.0, CYAN)
            y += lh
        btn = [str(i) for i, b in enumerate(info.get("raw_buttons", [])) if b]
        hd.text(surf, "buttons down: %s" % (" ".join(btn) or "-"), (x, y), WHITE, hd.fs, shade=False)
        y += lh + 6
        hd.text(surf, "STICKS / スティック (%s)" % MODE_NAME.get(info.get("mode"), ""), (x, y), GREEN, hd.fpj,
                shade=False)
        y += lh + 4
        for key in ("thr", "yaw", "pitch", "roll"):
            v = float((info.get("sticks") or {}).get(key, 0.0))
            hd.text(surf, "%-6s %+.2f" % (key, v), (x, y), WHITE, hd.fs, shade=False)
            hd.bar(surf, (x + int(140 * k), y + 4, int(160 * k), int(10 * k)), (v + 1) / 2.0, GREEN)
            y += lh
        x2, y2 = self.w // 2, int(56 * k)
        hd.text(surf, "CONTROLS / 操作  (keyboard | action, gamepad)", (x2, y2), GREEN, hd.fpj, shade=False)
        y2 += lh + 10
        for a in keybinds.ACTIONS:
            if a.get("window") != "drone":
                continue
            ks = ", ".join(keybinds.pretty_key(x) for x in (binds.get(a["id"]) or {}).get("keys", [])) or "-"
            hd.text(surf, "%-10s %s" % (ks, a["en"]), (x2, y2), WHITE, hd.fs, shade=False)
            y2 += lh
            if y2 > self.h - int(80 * k):
                break


# ---------------------------------------------------------------------------
# gamepad: play_delivery's Pad + the shoulder buttons / ゲームパッド（LB・RB 付き）
# ---------------------------------------------------------------------------
class DronePad(pd.Pad):
    RAW_BTN = dict(pd.Pad.RAW_BTN, lb=4, rb=5)

    def read(self):
        ax, bt = pd.Pad.read(self)
        if self.ctl is not None:
            pg = self.pg
            bt["lb"] = self.ctl.get_button(pg.CONTROLLER_BUTTON_LEFTSHOULDER)
            bt["rb"] = self.ctl.get_button(pg.CONTROLLER_BUTTON_RIGHTSHOULDER)
        return ax, bt


# ---------------------------------------------------------------------------
# start pose / 開始位置
# ---------------------------------------------------------------------------
def maps_json_start(map_name, path=None):
    """(x, y, z, yaw) of maps.json ``start`` for ``map_name``, or None. / maps.json の開始位置。"""
    path = path or os.path.join(HERE, "maps", "maps.json")
    try:
        with open(path) as fh:
            maps = json.load(fh)
    except (OSError, ValueError):
        return None
    for key, m in maps.items():
        if not key.startswith("_") and isinstance(m, dict) and m.get("name") == map_name and "start" in m:
            st = m["start"]
            return float(st["x"]), float(st["y"]), float(st["z"]), float(st.get("yaw", 0.0))
    return None


def _alive(pid):
    try:
        os.kill(pid, 0)
        return True
    except (OSError, ValueError):
        return False


def parse_spawn(text):
    """'x,y,z[,yaw]' -> (x, y, z, yaw). / 開始位置の文字列。"""
    v = [float(c) for c in str(text).split(",")]
    if len(v) not in (3, 4):
        raise SystemExit("--spawn: use x,y,z[,yaw] / x,y,z[,yaw] で指定")
    return tuple(v) + ((0.0,) if len(v) == 3 else ())


# ---------------------------------------------------------------------------
# the window (CARLA) / ウィンドウ
# ---------------------------------------------------------------------------
class Window(object):
    def __init__(self, args):
        import carla
        import pygame
        self.carla, self.pg, self.args = carla, pygame, args
        self.size = pd.parse_res(args.res)
        pygame.init()
        self.display = pygame.display.set_mode(self.size, pygame.RESIZABLE | pygame.SCALED | pygame.DOUBLEBUF)
        pygame.display.set_caption("Free-roam drone / ドローン自由飛行")
        self.osd = Osd(self.size, analog=not args.no_analog)
        self.client = carla.Client(args.host, args.port)
        self.client.set_timeout(5.0)
        self.world, self.world_id = None, None
        self.body, self.rotors, self.cam, self.cam_view = None, [], None, None
        self.last_surface = None
        self.status = "connecting to CARLA... / CARLA に接続中"
        # rates from drone_rates.json (dashboard Settings > Drone rates), re-read
        # by mtime ~1x/s while flying / ダッシュボードのレート設定を飛行中に読み直す
        self.rates_watch = dr.Watcher()
        self.rates_note, self.rates_note_until = "", 0.0
        self.sim = FlightSim(mode=args.mode, wind=args.wind, rates=self.rates_watch.state["values"])
        self.chase = Chase()
        self.view = getattr(args, "view", "fpv")
        self.show_help = False
        self.pad = DronePad(pygame, args.pad)
        self.pad.open()
        self.edges = PadEdges()
        self.keys = KeySticks()
        self.sticks = {"thr": 0.0, "yaw": 0.0, "pitch": 0.0, "roll": 0.0}
        self.binds, self.binds_mtime, self.codes = None, None, {}
        self.world_keys = world_keys.PygameKeys(self.pg)
        self.load_binds()
        self.last_t = None
        self.self_r = 0.0
        self.spin = 0.0
        self.chase_pose = None

    # -- rates / レート
    @property
    def uptilt(self):
        """FPV uptilt: --uptilt if given, else drone_rates. / カメラ上向き角。"""
        return self.args.uptilt if getattr(self.args, "uptilt", None) is not None else self.sim.rates["cam_uptilt"]

    @property
    def fpv_fov(self):
        """FPV lens: --fpv-fov if given, else drone_rates. / FPV 画角。"""
        return self.args.fpv_fov if getattr(self.args, "fpv_fov", None) is not None else self.sim.rates["cam_fov"]

    def load_rates(self, now):
        """Apply drone_rates.json when it changed (live) and show a short
        "rates: <preset>" note; a new uptilt / lens rebuilds the FPV camera.
        レート設定が変わったら即適用し、OSD に短く表示（カメラ設定ならカメラを作り直す）。"""
        new = self.rates_watch.poll(now)
        if new is None:
            return False
        cam_before = (self.uptilt, self.fpv_fov)
        self.sim.set_rates(new["values"])
        if (self.uptilt, self.fpv_fov) != cam_before and self.cam_view == "fpv":
            self.cam_view = None            # keep_camera() makes a new one / 次の keep_camera で作り直す
        self.rates_note = "rates: %s" % dr.preset_label(new["preset"])
        self.rates_note_until = now + 3.0
        print("[play_drone] %s %s / レート更新" % (self.rates_note, dr.max_rates(new["values"])))
        return True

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
            print("[play_drone] keybinds: %s -> defaults / 既定値を使う" % exc)
            self.binds = keybinds.defaults()
        self.binds_mtime = m
        self.codes = {}
        for a in keybinds.ACTIONS:
            if a.get("window") != "drone":
                continue
            for spec in self.binds.get(a["id"], {}).get("keys", []):
                p = keybinds.parse_key(spec)
                if p is None:
                    continue
                try:
                    self.codes.setdefault(a["id"], []).append(self.pg.key.key_code(p[1]))
                except ValueError:
                    pass

    def action_of(self, keycode):
        for aid, codes in self.codes.items():
            if keycode in codes and keybinds.BY_ID[aid]["kind"] == "press":
                return aid
        return None

    def held(self):
        pressed = self.pg.key.get_pressed()
        return {aid for aid, codes in self.codes.items()
                if keybinds.BY_ID[aid]["kind"] == "hold" and any(pressed[c] for c in codes if c < len(pressed))}

    # -- actors / アクター
    def _save_ids(self):
        ids = [a.id for a in [self.body] + self.rotors + ([self.cam.sensor] if self.cam else []) if a is not None]
        try:
            os.makedirs(os.path.dirname(ACTORS_PATH), exist_ok=True)
            with open(ACTORS_PATH, "w") as fh:
                json.dump({"pid": os.getpid(), "world": self.world_id, "ids": ids, "t": time.time()}, fh)
        except OSError:
            pass

    def sweep(self, world):
        """Destroy what a killed window left: our role_name, and the ids it
        wrote (only props / sensors). / 前回の残骸を破棄。"""
        carla = self.carla
        stale = set()
        try:
            with open(ACTORS_PATH) as fh:
                old = json.load(fh)
            # only ids of the same world (ids are reused after a restart) whose
            # window is gone / 同じワールドで、書いた窓が終了しているものだけ
            pid = int(old.get("pid", -1))
            if pid != os.getpid() and old.get("world") == world.id and not _alive(pid):
                stale |= set(int(i) for i in old.get("ids", []))
        except (OSError, ValueError, TypeError):
            pass
        kill = []
        for a in world.get_actors():
            t = a.type_id
            if not (t.startswith("static.prop") or t.startswith("sensor.")):
                continue
            if a.attributes.get("role_name") == ROLE or a.id in stale:
                kill.append(a.id)
        if kill:
            self.client.apply_batch([carla.command.DestroyActor(i) for i in kill])
            print("[play_drone] removed %d actor(s) left by an earlier window / 残骸を削除" % len(kill))
        return len(kill)

    def destroy_all(self):
        carla = self.carla
        if self.cam is not None:
            self.cam.destroy(self.client)
        self.cam, self.cam_view = None, None
        ids = [a.id for a in self.rotors + [self.body] if a is not None]
        if ids:
            try:
                self.client.apply_batch_sync([carla.command.DestroyActor(i) for i in ids])
            except RuntimeError:
                pass
        self.body, self.rotors = None, []
        try:
            os.remove(ACTORS_PATH)
        except OSError:
            pass

    def start_pose(self, world):
        """(x, y, z, yaw) on the ground where the flight starts. / 開始地点（地上）。"""
        if self.args.spawn:
            return parse_spawn(self.args.spawn)
        name = None
        try:
            import pipeline_control as pc
            st = pc.read_json(pc.STATE_PATH) or {}
            if time.time() - float(st.get("t", 0)) < 10.0:
                name = st.get("map")
        except Exception:
            pass
        cmap = None
        if not name:
            cmap = world.get_map()
            name = cmap.name.rstrip("/").split("/")[-1].replace("_Opt", "")
        st = maps_json_start(name)
        if st is not None:
            return st
        cmap = cmap or world.get_map()
        sps = cmap.get_spawn_points()
        if sps:
            tf = sps[0]
            return tf.location.x, tf.location.y, tf.location.z, tf.rotation.yaw
        return 0.0, 0.0, 0.0, 0.0

    def ray(self, a, b):
        """Hit points of world.cast_ray from ``a`` to ``b`` (our own body left
        out). / cast_ray の衝突点（自機は除く）。"""
        carla = self.carla
        if self.self_r > 0.0:
            d = sub(b, a)
            n = norm(d)
            if n <= self.self_r:
                return []
            a = add(a, mul(d, self.self_r / n))
        try:
            hits = self.world.cast_ray(carla.Location(*a), carla.Location(*b))
        except RuntimeError:
            return []
        return [(h.location.x, h.location.y, h.location.z) for h in hits]

    def calibrate_self(self):
        """Rays from the body centre outwards: whatever they hit within 0.6 m is
        our own body / rotors, and later rays start beyond it. / 自機に当たる距離を測る。"""
        carla = self.carla
        c = self.sim.pos
        far = 0.0
        dirs = [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)] + \
            [(sx, sy, sz) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
        for d in dirs:
            e = add(c, mul(unit(d), 0.6))
            try:
                for h in self.world.cast_ray(carla.Location(*c), carla.Location(*e)):
                    far = max(far, norm(sub((h.location.x, h.location.y, h.location.z), c)))
            except RuntimeError:
                pass
        self.self_r = min(far + 0.05, 0.6) if far > 0.0 else 0.0
        if self.self_r:
            print("[play_drone] rays hit our own body within %.2f m: they start beyond it "
                  "/ 自機に当たるためレイの始点をずらす" % self.self_r)

    def connect(self):
        """(Re)build everything for the current world (first look, map switch).
        現在のワールドに合わせて作り直す（初回・マップ切替）。"""
        carla = self.carla
        w = self.client.get_world()
        if self.body is not None and not self.body.is_alive:
            # Another client removed our drone (e.g. a start-up clean-up): the camera
            # was left behind and the view froze. Rebuild everything.
            # 他のクライアントに機体を消された（視点が固まる）: 作り直す。
            print("[play_drone] the drone body was removed by someone else: respawning "
                  "/ 機体が削除されたため再生成")
            if self.cam is not None:
                try:
                    self.cam.destroy(self.client)
                except RuntimeError:
                    pass
            self.world_id = None
        if w.id == self.world_id and self.world is not None:
            return
        self.body, self.rotors, self.cam, self.cam_view = None, [], None, None
        self.world = w
        self.sweep(w)
        x, y, z, yaw = self.start_pose(w)
        home = (x, y, z)
        hit = None
        try:
            hits = w.cast_ray(carla.Location(x, y, z + 50.0), carla.Location(x, y, z - 50.0))
            hit = hits[0].location.z if hits else None
        except RuntimeError:
            pass
        if hit is not None:
            home = (x, y, hit)
        spawn = (x, y, home[2] + self.args.spawn_height)
        self.sim.reset(spawn=spawn, yaw=yaw, home=home)
        self.chase.reset()
        lib = w.get_blueprint_library()
        bp = next((lib.find(b) for b in BODY_BPS if lib.filter(b)), None)
        if bp is not None:
            if bp.has_attribute("role_name"):
                bp.set_attribute("role_name", ROLE)
            loc = self.sim.prop_location()
            p, yw, r = self.sim.rotation()
            self.body = w.try_spawn_actor(bp, carla.Transform(carla.Location(*loc),
                                                              carla.Rotation(pitch=p, yaw=yw, roll=r)))
            if self.body is not None:
                try:
                    self.body.set_simulate_physics(False)
                except RuntimeError:
                    pass
                if bp.id == BODY_BPS[0] and lib.filter(ROTOR_BP):
                    try:
                        from delivery import lmp_rig
                        rbp = lib.find(ROTOR_BP)
                        if rbp.has_attribute("role_name"):
                            rbp.set_attribute("role_name", ROLE)
                        for pose in lmp_rig.prop_poses(0.0):
                            self.rotors.append(w.spawn_actor(rbp, self._tf(pose), attach_to=self.body))
                    except Exception as exc:
                        print("[play_drone] rotors: %s / ローターなし" % exc)
        if self.body is None:
            print("[play_drone] no drone prop in this build: flying without a body "
                  "/ ドローンの小道具なし（機体なしで飛行）")
        self.world_id = w.id
        self.last_t = None
        self.calibrate_self()
        self.cam_view = None
        self.keep_camera()
        self._save_ids()
        self.status = ""
        print("[play_drone] in the air at (%.1f, %.1f, %.1f), map start (%.1f, %.1f, %.1f) "
              "/ 空中から開始" % (spawn + home))

    def _tf(self, pose):
        carla = self.carla
        x, y, z, pitch, yaw, roll = pose
        return carla.Transform(carla.Location(x, y, z), carla.Rotation(pitch=pitch, yaw=yaw, roll=roll))

    def keep_camera(self):
        """The camera for the current view: FPV fixed to the body (uptilt, wide
        lens), third person free (moved every tick). / 視点に合うカメラ。"""
        from drone_window import Cam
        carla = self.carla
        if self.cam is not None and self.cam_view == self.view:
            return
        if self.cam is not None:
            if self.cam.surface is not None:
                self.last_surface = self.cam.surface
            self.cam.destroy(self.client)
            self.cam = None
        if self.view == "fpv":
            fov = self.fpv_fov
            if self.body is not None:
                tf = carla.Transform(carla.Location(*FPV_MOUNT), carla.Rotation(pitch=self.uptilt))
                self.cam = Cam(self.world, self.size, fov, tf, self.body, 0, role_name=ROLE)
            else:
                self.cam = Cam(self.world, self.size, fov, carla.Transform(), None, 0, role_name=ROLE)
        else:
            fov = CHASE_FOV
            self.chase.reset()
            sim = self.sim
            self.chase_pose = self.chase.update(sim.pos, sim.vel, heading_of(sim.basis[0], sim.basis[1]), 0.0)
            pos, rot = self.chase_pose
            self.cam = Cam(self.world, self.size, fov, carla.Transform(carla.Location(*pos), carla.Rotation(
                pitch=rot[0], yaw=rot[1])), None, 0, role_name=ROLE)
        self.cam_view, self.cam_fov = self.view, fov
        self._save_ids()
        self.push()

    # -- every world tick / 毎 tick
    def push(self):
        """Send the body (+ rotors, + the free camera) pose in one batch.
        機体（ローター・自由カメラ）の姿勢を 1 回のバッチで送る。"""
        carla = self.carla
        cmds = []
        p, yw, r = self.sim.rotation()
        rot = carla.Rotation(pitch=p, yaw=yw, roll=r)
        if self.body is not None:
            cmds.append(carla.command.ApplyTransform(self.body.id, carla.Transform(
                carla.Location(*self.sim.prop_location()), rot)))
            if self.rotors:
                from delivery import lmp_rig
                frac = 0.0 if self.sim.crashed else abs(self.sim.thrust) / (T_MAX_G * MASS * G)
                self.spin = (self.spin + 31.0 + 40.0 * frac) % 360.0
                for a, pose in zip(self.rotors, lmp_rig.prop_poses(self.spin)):
                    cmds.append(carla.command.ApplyTransform(a.id, self._tf(pose)))
        if self.cam is not None:
            if self.cam_view == "third" and self.chase_pose is not None:
                pos, crot = self.chase_pose
                cmds.append(carla.command.ApplyTransform(self.cam.sensor.id, carla.Transform(
                    carla.Location(*pos), carla.Rotation(pitch=crot[0], yaw=crot[1], roll=0.0))))
            elif self.cam_view == "fpv" and self.body is None:
                f, rr, u = self.sim.basis
                loc = add(self.sim.prop_location(), add(add(mul(f, FPV_MOUNT[0]), mul(rr, FPV_MOUNT[1])),
                                                        mul(u, FPV_MOUNT[2])))
                cp, cy, cr = rot_from_basis(*self.sim.camera_basis(self.uptilt))
                cmds.append(carla.command.ApplyTransform(self.cam.sensor.id, carla.Transform(
                    carla.Location(*loc), carla.Rotation(pitch=cp, yaw=cy, roll=cr))))
        if cmds:
            self.client.apply_batch(cmds)

    def tick(self):
        """Step the flight by the world's time since the last call (0 when the
        world did not advance) and send the poses. / ワールド時間で飛行を進める。"""
        t = self.world.get_snapshot().timestamp.elapsed_seconds
        if self.last_t is None or t < self.last_t:
            self.last_t = t
            return False
        dt = min(t - self.last_t, DT_MAX)
        self.last_t = t
        if dt <= 0.0:
            return False
        events = self.sim.step(dt, self.sticks, self.ray)
        for e in events:
            if e == "crash":
                print("[play_drone] crashed (%s) / 墜落" % self.sim.crash_reason)
        if self.view == "third":
            tm = self.sim
            self.chase_pose = self.chase.update(tm.pos, tm.vel, heading_of(tm.basis[0], tm.basis[1]), dt)
        self.push()
        return True

    # -- input / 入力
    def act(self, name):
        if name == "mode":
            self.sim.set_mode(next_mode(self.sim.mode))
            if self.pad.joy is None:        # keyboard only: start acro at hover / キーボードのみ
                self.keys.acro_thr = self.sim.hover_stick()
            print("[play_drone] flight mode %s / フライトモード" % MODE_NAME[self.sim.mode])
        elif name == "camera":
            self.view = next_view(self.view)
        elif name == "help":
            self.show_help = not self.show_help
        elif name == "respawn" or (name == "respawn_crashed" and (self.sim.crashed or self.sim.landed)):
            self.sim.reset()
            self.chase.reset()
            self.keys.acro_thr = self.sim.hover_stick() if self.pad.joy is None else 0.0
            print("[play_drone] respawn / 再スタート")

    def on_key(self, e):
        aid = self.action_of(e.key)
        if aid == "dr_quit":
            return "quit"
        if aid == "dr_fullscreen":
            self.pg.display.toggle_fullscreen()
        names = {"dr_mode": "mode", "dr_camera": "camera", "dr_respawn": "respawn", "dr_help": "help"}
        if aid in names:
            self.act(names[aid])
        if aid is None and not any(e.key in c for c in self.codes.values()):
            # a key this window does not use: the world keys / この窓で使わないキー: 世界のキー
            msg = self.world_keys.handle(e)
            if msg:
                self.rates_note, self.rates_note_until = msg.split(" / ")[0], time.time() + 2.5
                print("[play_drone] %s" % msg)
        return None

    def poll_input(self, dt):
        ax, bt = self.pad.read()
        for a in self.edges(bt):
            self.act(a)
        self.sticks = merge_sticks(pad_sticks(ax, self.sim.rates["dead_zone"]),
                                   self.keys.sticks(self.held(), self.sim.mode, dt))

    # -- drawing / 描画
    def frame_basis(self):
        """Camera basis of the shown frame (its own pose), else the sim's.
        表示中フレームのカメラ基底。"""
        cam = self.cam
        tf = getattr(cam, "frame_tf", None) if cam is not None else None
        if tf is not None:
            return basis_from_rot(tf.rotation.pitch, tf.rotation.yaw, tf.rotation.roll)
        return self.sim.camera_basis(self.uptilt)

    def draw(self, now):
        pg = self.pg
        surf = self.cam.surface if self.cam is not None and self.cam.surface is not None else self.last_surface
        if surf is not None:
            self.display.blit(surf, (0, 0))
        else:
            self.display.fill((8, 11, 18))
        tm = self.sim.telemetry()
        tm["crash_reason"] = self.sim.crash_reason
        if self.view == "fpv":
            self.osd.video(self.display, tm["lq"], now)
            self.osd.fpv(self.display, tm, self.frame_basis(), self.cam_fov if self.cam else self.fpv_fov, now)
        else:
            self.osd.third(self.display, tm, VIEW_NAME["third"])
        if self.sim.crashed:
            ks = (self.binds.get("dr_respawn") or {}).get("keys") or []
            self.osd.crash(self.display, tm, "A" + (" / " + keybinds.pretty_key(ks[0]) if ks else ""))
        if self.status:
            self.osd.hud.text(self.display, self.status, (self.size[0] // 2, int(self.size[1] * 0.4)), AMBER,
                              self.osd.hud.fpj, "center")
        if self.rates_note and time.time() < self.rates_note_until:
            self.osd.hud.text(self.display, self.rates_note, (self.size[0] // 2, int(self.size[1] * 0.24)), CYAN,
                              self.osd.hud.fpj, "center")
        self.osd.hud.text(self.display, "Start / H: help", (self.size[0] - int(20 * self.osd.k),
                                                            self.size[1] - int(10 * self.osd.k)),
                          GREY, self.osd.hud.fs, "bottomright", False)
        if self.show_help:
            info = dict(self.pad.raw(), name=self.pad.name, api=self.pad.api, sticks=self.sticks, mode=self.sim.mode)
            self.osd.help(self.display, info, self.binds)
        pg.display.flip()


def run(args):
    import pygame
    # SIGTERM (session stop, map switch) unwinds through finally: our actors are
    # destroyed, exit code 0 / SIGTERM でも finally でアクターを破棄（終了コード 0）
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    win = Window(args)
    clock = pygame.time.Clock()
    t0 = last = time.time()
    next_check = 0.0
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
            win.load_rates(now)             # drone_rates.json changed? (~1x/s) / レート設定の確認
            win.poll_input(dt)
            try:
                if now >= next_check:       # world changed? camera view? / ワールド・視点の確認
                    next_check = now + 0.5
                    win.connect()
                    win.load_binds()
                if win.world is not None:
                    win.keep_camera()
                    win.tick()
            except RuntimeError as exc:
                print("[play_drone] carla: %s / CARLA 接続エラー" % exc)
                win.world, win.world_id, win.body, win.rotors, win.cam = None, None, None, [], None
                win.status = "CARLA unreachable - retrying... / CARLA に再接続中"
                next_check = time.time() + 3.0
            win.draw(now - t0)
            if args.snapshot and now - t0 >= args.snapshot_after:
                pygame.image.save(win.display, args.snapshot)
                print("[play_drone] snapshot -> %s" % args.snapshot)
                args.snapshot = ""
            if args.duration and now - t0 >= args.duration:
                return 0
            clock.tick(args.fps)
    finally:
        try:
            win.destroy_all()
        except Exception as exc:
            print("[play_drone] cleanup: %s / 後始末エラー" % exc)
        pygame.quit()


# ---------------------------------------------------------------------------
# self-test: OSD frames from a fake state (no CARLA) / 偽の状態で OSD を描く
# ---------------------------------------------------------------------------
def fake_sim():
    """A drone in flight for --selftest and the tests: 40 m up, tilted, half
    the pack used, 180 m from home. / 試験用の飛行中の機体。"""
    s = FlightSim(spawn=(0.0, 0.0, 40.0), yaw=30.0, home=(-150.0, -100.0, 0.0), mode="acro", wind=0.0, seed=3)
    s.basis = rotate_body(*s.basis, droll=18.0, dpitch=-22.0, dyaw=0.0)
    s.vel = (14.0, 9.0, -1.2)
    s.thrust = s.thrust_cmd = 0.55 * T_MAX_G * MASS * G
    s.battery.mah = 760.0
    s.battery.step(0.0, 0.55)
    s.t, s.armed_at = 133.0, 0.0
    return s


def _scene(pg, surf, basis, fov, pos):
    """Sky, ground split at the true horizon, a road and some blocks. / 空・地面・道路・建物。"""
    w, h = surf.get_size()
    hl = horizon_line(basis, fov, (w, h))
    surf.fill((86, 98, 80))
    if hl is not None:
        p0, d, sky = hl
        big = 4.0 * (w + h)
        a = (p0[0] - d[0] * big, p0[1] - d[1] * big)
        b = (p0[0] + d[0] * big, p0[1] + d[1] * big)
        pg.draw.polygon(surf, (132, 176, 226), [a, b, (b[0] + sky[0] * big, b[1] + sky[1] * big),
                                                (a[0] + sky[0] * big, a[1] + sky[1] * big)])
    p, y, r = rot_from_basis(*basis)
    view = pd.View(pos, (p, y, r), fov, (w, h))
    for quad, col in (([(-400, -5, 0), (400, -5, 0), (400, 5, 0), (-400, 5, 0)], (58, 60, 64)),
                      ([(-5, -400, 0), (5, -400, 0), (5, 400, 0), (-5, 400, 0)], (58, 60, 64))):
        poly = pd.project_poly(view, quad)
        if len(poly) >= 3:
            pg.draw.polygon(surf, col, poly)
    for bx, by, hh in ((40, 30, 25), (70, -40, 40), (110, 20, 18), (30, -30, 12), (160, 60, 55)):
        for face in (((bx, by, 0), (bx + 15, by, 0), (bx + 15, by, hh), (bx, by, hh)),
                     ((bx, by, 0), (bx, by + 15, 0), (bx, by + 15, hh), (bx, by, hh))):
            poly = pd.project_poly(view, face)
            if len(poly) >= 3:
                pg.draw.polygon(surf, (150, 140, 128), poly)
                pg.draw.polygon(surf, (90, 84, 76), poly, 1)


def selftest(out, analog=True):
    os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
    import pygame
    pygame.init()
    size = (1280, 720)
    osd = Osd(size, analog=analog)
    sim = fake_sim()
    tm = sim.telemetry()
    root, ext = os.path.splitext(out)
    paths = []
    # first person / 一人称
    surf = pygame.Surface(size)
    cb = sim.camera_basis()
    _scene(pygame, surf, cb, FPV_FOV, sim.pos)
    osd.video(surf, tm["lq"], 0.0)
    osd.fpv(surf, tm, cb, FPV_FOV, 0.0)
    paths.append(root + "_fpv" + ext)
    pygame.image.save(surf, paths[-1])
    # third person / 三人称
    surf = pygame.Surface(size)
    ch = Chase()
    pos, rot = ch.update(sim.pos, sim.vel, heading_of(sim.basis[0], sim.basis[1]), 0.1)
    _scene(pygame, surf, basis_from_rot(*rot), CHASE_FOV, pos)
    view = pd.View(pos, rot, CHASE_FOV, size)
    q = view.project(sim.pos)
    if q is not None:                   # a little quad where the drone is / 機体の位置に簡易表示
        u, v = int(q[0]), int(q[1])
        s = max(6, int(view.f * 0.35 / q[2]))
        pygame.draw.line(surf, (30, 30, 30), (u - s, v - s // 3), (u + s, v + s // 3), 3)
        pygame.draw.line(surf, (30, 30, 30), (u - s, v + s // 3), (u + s, v - s // 3), 3)
        for cx_ in (u - s, u + s):
            for cy_ in (v - s // 3, v + s // 3):
                pygame.draw.circle(surf, (200, 200, 200), (cx_, cy_), max(3, s // 2), 1)
    osd.third(surf, dict(tm, warnings=["LOW BATTERY"]))
    paths.append(root + "_third" + ext)
    pygame.image.save(surf, paths[-1])
    # crash in first person / 一人称の墜落表示
    sim.crashed, sim.crash_reason = True, "impact 54 km/h"
    tm = dict(sim.telemetry(), crash_reason=sim.crash_reason)
    surf = pygame.Surface(size)
    _scene(pygame, surf, cb, FPV_FOV, sim.pos)
    osd.video(surf, 35.0, 0.4)
    osd.fpv(surf, tm, cb, FPV_FOV, 0.0)
    osd.crash(surf, tm, "A / Space")
    paths.append(root + "_crash" + ext)
    pygame.image.save(surf, paths[-1])
    # help / ヘルプ
    surf = pygame.Surface(size)
    surf.fill((30, 34, 40))
    info = {"name": "Microsoft X-Box 360 pad (fake)", "api": "GameController", "mode": "acro",
            "raw_axes": [0.1, -0.5, -1.0, 0.0, 0.3, -1.0], "raw_buttons": [0, 0, 0, 0, 1, 0, 0, 0],
            "sticks": pad_sticks({"lx": 0.1, "ly": -0.5, "rx": 0.0, "ry": 0.3})}
    osd.help(surf, info, keybinds.defaults())
    paths.append(root + "_help" + ext)
    pygame.image.save(surf, paths[-1])
    pygame.quit()
    for p in paths:
        print("[play_drone] selftest -> %s" % p)
    return paths


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("-p", "--port", type=int, default=2000)
    ap.add_argument("--res", default="1080p", help="window size: 720p / 1080p / 1440p / 4k or WxH")
    ap.add_argument("--fps", type=int, default=60, help="window redraw cap")
    ap.add_argument("--fpv-fov", type=float, default=None,
                    help="first-person lens (deg); default: drone_rates.json (120) / FPV の画角（既定はレート設定）")
    ap.add_argument("--uptilt", type=float, default=None,
                    help="FPV camera uptilt (deg); default: drone_rates.json (25) / カメラの上向き角（既定はレート設定）")
    ap.add_argument("--mode", choices=MODES, default="angle", help="first flight mode / 最初のモード")
    ap.add_argument("--view", choices=VIEWS, default="fpv", help="first camera / 最初のカメラ")
    ap.add_argument("--wind", type=float, default=1.5, help="mean wind m/s, 0 = calm / 平均風速")
    ap.add_argument("--spawn-height", type=float, default=SPAWN_UP, help="start this high above the map start")
    ap.add_argument("--spawn", default="", help="x,y,z[,yaw] instead of the map start / 開始地点を指定")
    ap.add_argument("--no-analog", action="store_true", help="no analogue-video noise / scanlines")
    ap.add_argument("--pad", type=int, default=None, help="joystick index to use (default: first non-wheel)")
    ap.add_argument("--snapshot", default="", help="save the window to this PNG (testing)")
    ap.add_argument("--snapshot-after", type=float, default=6.0)
    ap.add_argument("--duration", type=float, default=0.0, help="close after this many seconds (testing)")
    ap.add_argument("--selftest", action="store_true", help="render OSD frames from a fake state to PNGs, no CARLA")
    ap.add_argument("--selftest-out", default=os.path.join(HERE, "_out", "play_drone_selftest.png"))
    args = ap.parse_args(argv)
    if args.selftest:
        os.makedirs(os.path.dirname(os.path.abspath(args.selftest_out)), exist_ok=True)
        selftest(args.selftest_out, analog=not args.no_analog)
        return 0
    return run(args)


if __name__ == "__main__":
    sys.exit(main())

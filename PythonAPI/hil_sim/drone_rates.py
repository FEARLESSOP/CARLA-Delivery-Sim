"""Free-roam drone rates: the settings play_drone.py flies with, shared with
dashboard.py (Settings > Drone rates).

Values live in drone_rates.json next to this file (gitignored, defaults when it
is missing). play_drone.py re-reads it by mtime about once a second while
flying, so a change on the dashboard is felt at once (no restart). One file:

    {"preset": "<active preset or 'custom'>", "values": {key: number},
     "user_presets": {name: {key: number}}}

ACRO uses Betaflight's "Betaflight rates" per axis (RC rate, super rate, expo,
same maths as Betaflight 4.x ``applyBetaflightRates``):

    s'   = s * |s|^3 * expo + s * (1 - expo)
    rc'  = rc_rate            (rc_rate <= 2.0)
         = rc_rate + (rc_rate - 2.0) * 14.54   (above 2.0)
    rate = 200 * rc' * s' / clamp(1 - |s| * super_rate, 0.01, 1)   [deg/s]

so the rate at full stick is 200 * rc' / (1 - super_rate). The "betaflight"
preset is exactly what play_drone.py flew before this file existed (RC rate
1.0, super rate 0.7, expo 0.2 on every axis -> 667 deg/s).

ドローン自由飛行のレート設定（play_drone.py と dashboard.py で共有）。値は
drone_rates.json に保存され（無ければ既定値）、play_drone.py が更新時刻を約 1 秒ごとに
確認して飛行中にそのまま反映する。ACRO は Betaflight 4.x と同じレート式。
"""

import json
import os

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
PATH = os.path.join(BASE_DIR, "drone_rates.json")
PRESET_NAME_MAX = 40
AXES = ("roll", "pitch", "yaw")
RC_RATE_INCREMENTAL = 14.54     # Betaflight: RC rate above 2.0 grows faster / 2.0 超で急増

# (key, default, min, max, step, group, English label, Japanese label, help EN, help JA)
# defaults = play_drone.py before this module (the "betaflight" preset)
# 既定値＝このモジュール以前の play_drone.py（"betaflight" プリセット）
_AXIS_LABEL = {"roll": ("Roll", "ロール"), "pitch": ("Pitch", "ピッチ"), "yaw": ("Yaw", "ヨー")}
PARAMS = []
for _ax in AXES:
    _en, _ja = _AXIS_LABEL[_ax]
    PARAMS += [
        (_ax + "_rc_rate", 1.0, 0.01, 2.55, 0.01, _ax, "%s RC rate" % _en, "%s RC レート" % _ja,
         "Overall sensitivity (200 deg/s per 1.0 before super rate).",
         "全体の感度（スーパーレート前で 1.0 あたり 200°/s）。"),
        (_ax + "_super_rate", 0.7, 0.0, 0.95, 0.01, _ax, "%s super rate" % _en, "%s スーパーレート" % _ja,
         "Raises the rate towards full stick (the max deg/s) while the centre stays soft.",
         "スティック端ほど回転を速くする（最大°/s を上げ、中央は柔らかいまま）。"),
        (_ax + "_expo", 0.2, 0.0, 1.0, 0.01, _ax, "%s expo" % _en, "%s エクスポ" % _ja,
         "Softens the centre of the stick; full stick is unchanged.",
         "スティック中央付近を穏やかにする（最大値は変わらない）。"),
    ]
PARAMS += [
    # ACRO 3D throttle / ACRO 3D のスロットル
    ("thr_expo", 0.0, 0.0, 1.0, 0.01, "acro", "Throttle expo (3D)", "スロットルエクスポ（3D）",
     "Finer thrust control around the centred stick (centre = zero thrust).",
     "スティック中央（推力 0）付近の推力を細かく調整しやすくする。"),
    ("thrust_up_g", 2.5, 1.2, 5.0, 0.1, "acro", "Max up thrust (g)", "最大推力 (g)",
     "Thrust at full stick up; also the motors' limit in ANGLE mode.",
     "スティック上端での推力（ANGLE モードのモーター上限も兼ねる）。"),
    ("thrust_rev_g", 1.5, 0.0, 3.0, 0.1, "acro", "Max reverse thrust (g)", "最大逆推力 (g)",
     "Reverse thrust at full stick down (inverted flight in 3D mode).",
     "スティック下端での逆推力（3D モードの背面飛行）。"),
    # ANGLE (DJI-like) / ANGLE モード
    ("angle_max_tilt", 30.0, 5.0, 60.0, 1.0, "angle", "Max tilt (deg)", "最大傾斜 (deg)",
     "How far the drone leans at full stick.", "スティック最大時の傾き。"),
    ("angle_max_speed", 12.0, 2.0, 30.0, 0.5, "angle", "Max speed (m/s)", "最大速度 (m/s)",
     "Horizontal speed at full stick.", "スティック最大時の水平速度。"),
    ("angle_climb", 4.0, 0.5, 10.0, 0.1, "angle", "Max climb (m/s)", "最大昇降速度 (m/s)",
     "Climb / descent rate at full left stick; centred = altitude hold.",
     "左スティック最大時の昇降速度（中央で高度保持）。"),
    ("angle_yaw_rate", 120.0, 20.0, 400.0, 5.0, "angle", "Yaw rate (deg/s)", "旋回速度 (deg/s)",
     "Turn rate at full left stick X.", "左スティック左右最大時の旋回速度。"),
    ("angle_brake", 2.0, 0.5, 6.0, 0.1, "angle", "Horizontal braking (/s)", "水平ブレーキ (/s)",
     "How hard it chases the stick speed: high = brakes and stops quickly, low = glides.",
     "目標速度への追従の強さ：大きいほど早く止まり、小さいほど滑るように減速。"),
    # sticks / スティック
    ("dead_zone", 0.08, 0.0, 0.3, 0.01, "sticks", "Stick dead zone", "スティックの不感帯",
     "Stick travel around centre that does nothing (gamepad drift).",
     "中央付近で反応しない範囲（スティックのドリフト対策）。"),
    # FPV camera / FPV カメラ
    ("cam_uptilt", 25.0, -10.0, 60.0, 1.0, "camera", "FPV camera uptilt (deg)", "FPV カメラ上向き角 (deg)",
     "Higher uptilt = faster forward flight looks level.", "大きいほど速い前進飛行で水平に見える。"),
    ("cam_fov", 120.0, 60.0, 150.0, 1.0, "camera", "FPV lens (deg)", "FPV 画角 (deg)",
     "Horizontal field of view of the first-person camera.", "一人称カメラの水平画角。"),
]

GROUPS = [("roll", "Roll", "ロール"), ("pitch", "Pitch", "ピッチ"), ("yaw", "Yaw", "ヨー"),
          ("acro", "ACRO 3D thrust", "ACRO 3D の推力"), ("angle", "ANGLE mode", "ANGLE モード"),
          ("sticks", "Sticks", "スティック"), ("camera", "FPV camera", "FPV カメラ")]

DEFAULTS = {p[0]: p[1] for p in PARAMS}
LIMITS = {p[0]: (p[2], p[3]) for p in PARAMS}
STEPS = {p[0]: p[4] for p in PARAMS}


def _axes(rp, yaw):
    """Rate keys from (rc, super, expo) for roll+pitch and for yaw."""
    out = {}
    for ax, (rc, sr, ex) in (("roll", rp), ("pitch", rp), ("yaw", yaw)):
        out.update({ax + "_rc_rate": rc, ax + "_super_rate": sr, ax + "_expo": ex})
    return out


# Built-in presets: full value sets (missing keys = defaults). Max deg/s at full
# stick in the comment (200 * rc / (1 - super)). / 組み込みプリセット（最大°/s は注記）
PRESETS = {
    # gentle: 400 / 327 deg/s, lots of expo, a calm ANGLE mode / 低レート・強いエクスポ
    "beginner": dict(_axes((1.0, 0.5, 0.4), (0.9, 0.45, 0.3)), thr_expo=0.3, thrust_up_g=2.0,
                     thrust_rev_g=1.0, angle_max_tilt=20.0, angle_max_speed=8.0, angle_climb=2.5,
                     angle_yaw_rate=90.0, angle_brake=2.5, dead_zone=0.10, cam_uptilt=15.0, cam_fov=110.0),
    # today's behaviour (667 deg/s every axis) / 従来の動作（全軸 667°/s）
    "betaflight": {},
    # 889 / 750 deg/s / フリースタイル
    "freestyle": dict(_axes((1.2, 0.73, 0.3), (1.2, 0.68, 0.2)), thr_expo=0.2, thrust_up_g=3.0,
                      thrust_rev_g=2.0, angle_max_tilt=40.0, angle_max_speed=16.0, angle_climb=5.0,
                      angle_yaw_rate=150.0, angle_brake=2.0, dead_zone=0.06, cam_uptilt=30.0),
    # 600 / 492 deg/s, near-linear (high RC rate, low super rate, little expo) / ほぼ線形
    "racing": dict(_axes((1.8, 0.4, 0.05), (1.6, 0.35, 0.0)), thr_expo=0.0, thrust_up_g=3.5,
                   thrust_rev_g=1.5, angle_max_tilt=45.0, angle_max_speed=22.0, angle_climb=6.0,
                   angle_yaw_rate=180.0, angle_brake=1.5, dead_zone=0.05, cam_uptilt=40.0, cam_fov=130.0),
    # 311 / 240 deg/s, high expo, soft thrust, slow and smooth / 映像向け・滑らか
    "cinematic": dict(_axes((0.7, 0.55, 0.5), (0.6, 0.5, 0.4)), thr_expo=0.4, thrust_up_g=1.8,
                      thrust_rev_g=0.8, angle_max_tilt=18.0, angle_max_speed=6.0, angle_climb=2.0,
                      angle_yaw_rate=60.0, angle_brake=1.2, dead_zone=0.08, cam_uptilt=10.0, cam_fov=100.0),
    # 1000 / 867 deg/s, no expo: a sharp centre like Actual rates / 鋭い（Actual レート風）
    "snappy": dict(_axes((1.4, 0.72, 0.0), (1.3, 0.7, 0.0)), thr_expo=0.1, thrust_up_g=3.5,
                   thrust_rev_g=2.5, angle_max_tilt=50.0, angle_max_speed=25.0, angle_climb=7.0,
                   angle_yaw_rate=220.0, angle_brake=3.0, dead_zone=0.05, cam_uptilt=35.0, cam_fov=130.0),
}
PRESET_LABELS = {
    "beginner": ("Beginner", "初心者"),
    "betaflight": ("Betaflight default", "Betaflight 既定"),
    "freestyle": ("Freestyle", "フリースタイル"),
    "racing": ("Racing", "レース"),
    "cinematic": ("Cinematic", "シネマティック"),
    "snappy": ("Snappy", "スナッピー"),
}
DEFAULT_PRESET = "betaflight"


# ---------------------------------------------------------------------------
# maths (pure) / 計算
# ---------------------------------------------------------------------------
def _clamp(v, lo=-1.0, hi=1.0):
    return lo if v < lo else hi if v > hi else v


def bf_rate(stick, rc_rate=1.0, super_rate=0.7, expo=0.2):
    """Betaflight rates: stick -1..1 -> deg/s. / Betaflight のレート曲線。"""
    s = _clamp(float(stick))
    a = abs(s)
    if expo:
        s = s * a ** 3 * expo + s * (1.0 - expo)
    rc = rc_rate if rc_rate <= 2.0 else rc_rate + (rc_rate - 2.0) * RC_RATE_INCREMENTAL
    rate = 200.0 * rc * s
    if super_rate:
        rate /= _clamp(1.0 - a * super_rate, 0.01, 1.0)
    return rate


def axis_rate(values, axis, stick):
    """deg/s of one axis ('roll' / 'pitch' / 'yaw') at ``stick``. / 1 軸の角速度。"""
    return bf_rate(stick, values[axis + "_rc_rate"], values[axis + "_super_rate"], values[axis + "_expo"])


def max_rates(values):
    """{axis: deg/s at full stick}. / 各軸の最大角速度。"""
    return {ax: round(axis_rate(values, ax, 1.0), 1) for ax in AXES}


def throttle_3d(stick, up_g=2.5, rev_g=1.5, expo=0.0):
    """3D collective: stick -1..1 (up +) -> thrust in g. Centred = 0; expo
    softens the centre (Betaflight thr_expo shape, symmetric about centre).
    3D モードの推力（中央で 0、エクスポで中央付近を穏やかに）。"""
    s = _clamp(float(stick))
    if expo:
        s = s * (1.0 - expo) + s * s * s * expo
    return s * (up_g if s >= 0.0 else rev_g)


# ---------------------------------------------------------------------------
# validation / 検証
# ---------------------------------------------------------------------------
def clamp_value(key, value):
    """``value`` as a finite float inside the key's range (ValueError for an
    unknown key or a non-number). / 範囲内に丸めた値。"""
    if key not in LIMITS:
        raise ValueError("unknown drone rate '%s'" % key)
    v = float(value)
    if v != v or v in (float("inf"), float("-inf")):
        raise ValueError("'%s' is not a finite number" % key)
    lo, hi = LIMITS[key]
    return round(min(max(v, lo), hi), 4)


def clean(values, base=None):
    """``base`` (default: DEFAULTS) overlaid with the valid entries of
    ``values``; unknown keys and bad numbers are dropped. / 有効な値だけ反映。"""
    out = dict(DEFAULTS if base is None else base)
    for k, v in (values or {}).items():
        if k in DEFAULTS:
            try:
                out[k] = clamp_value(k, v)
            except (TypeError, ValueError):
                pass
    return out


def preset_values(name, user=None):
    """Full values of a built-in or user preset, None if there is none.
    組み込みまたはユーザープリセットの全値（無ければ None）。"""
    if name in PRESETS:
        return clean(PRESETS[name])
    saved = (user or {}).get(name)
    return clean(saved) if isinstance(saved, dict) else None


def match_preset(values, user=None):
    """Name of the preset whose values equal ``values`` (built-ins first), else
    None. / 値が一致するプリセット名。"""
    for name in list(PRESETS) + sorted(user or {}):
        pv = preset_values(name, user)
        if pv is not None and all(abs(pv[k] - values.get(k, pv[k])) < 1e-6 for k in DEFAULTS):
            return name
    return None


def preset_label(name, lang="en"):
    """Display name: the EN/JA label of a built-in, the user's own name else."""
    if name in PRESET_LABELS:
        return PRESET_LABELS[name][1 if lang == "ja" else 0]
    return name or "custom"


# ---------------------------------------------------------------------------
# the file / ファイル
# ---------------------------------------------------------------------------
def read(path=None):
    """{"preset", "values", "user_presets"} from the file; defaults when it is
    missing or broken. / ファイルの内容（無い・壊れていれば既定値）。"""
    path = path or PATH
    try:
        with open(path) as fh:
            data = json.load(fh)
        if not isinstance(data, dict):
            raise ValueError("not an object")
    except (OSError, ValueError):
        data = {}
    user = {}
    for name, vals in (data.get("user_presets") or {}).items():
        if isinstance(vals, dict):
            user[str(name)[:PRESET_NAME_MAX]] = clean(vals)
    values = clean(data.get("values") if isinstance(data.get("values"), dict) else {})
    preset = match_preset(values, user) or "custom"
    return {"preset": preset, "values": values, "user_presets": user}


def load(path=None):
    """Just the values (what play_drone.py flies with). / 値だけ。"""
    return read(path)["values"]


def write(values, user_presets=None, path=None):
    """Save ``values`` (+ the user presets) atomically; returns what was saved.
    値（とユーザープリセット）を原子的に保存。"""
    path = path or PATH
    vals = clean(values)
    user = {str(k)[:PRESET_NAME_MAX]: clean(v) for k, v in (user_presets or {}).items() if isinstance(v, dict)}
    data = {"preset": match_preset(vals, user) or "custom", "values": vals, "user_presets": user}
    tmp = path + ".tmp"
    with open(tmp, "w") as fh:
        json.dump(data, fh, indent=1, sort_keys=True)
    os.replace(tmp, path)
    return data


def clean_name(name):
    """A user preset name: one line, at most 40 characters, not a built-in
    preset's key or label. / ユーザープリセット名の検証。"""
    name = " ".join(str(name or "").split())[:PRESET_NAME_MAX]
    if not name:
        raise ValueError("empty preset name")
    labels = {n.lower() for n in PRESETS} | {x.lower() for pair in PRESET_LABELS.values() for x in pair}
    if name.lower() in labels or name.lower() == "custom":
        raise ValueError("'%s' is a built-in preset" % name)
    return name


def apply_request(body, path=None):
    """One dashboard POST: ``{"preset": name}`` / ``{"reset": true}`` /
    ``{"values": {...}}`` / ``{"save_preset": name}`` / ``{"delete_preset": name}``
    (combinable, in that order). Saves and returns (state, error or None).
    ダッシュボードの POST を 1 回分適用して保存。"""
    st = read(path)
    values, user, error = dict(st["values"]), dict(st["user_presets"]), None
    body = body if isinstance(body, dict) else {}
    if body.get("reset"):
        values = dict(DEFAULTS)
    if body.get("preset"):
        pv = preset_values(str(body["preset"]), user)
        if pv is None:
            error = "no preset '%s'" % body["preset"]
        else:
            values = pv
    if isinstance(body.get("values"), dict):
        values = clean(body["values"], values)
    if body.get("save_preset") is not None:
        try:
            user[clean_name(body["save_preset"])] = dict(values)
        except ValueError as exc:
            error = str(exc)
    if body.get("delete_preset"):
        user.pop(str(body["delete_preset"]), None)
    return write(values, user, path), error


def api_state(path=None, state=None):
    """Everything the dashboard page needs. / ダッシュボード用の全情報。"""
    st = state or read(path)
    user = st["user_presets"]
    return {
        "values": st["values"], "defaults": dict(DEFAULTS),
        "preset": st["preset"], "max_dps": max_rates(st["values"]),
        "params": [{"key": p[0], "min": p[2], "max": p[3], "step": p[4], "group": p[5],
                    "en": p[6], "ja": p[7], "help": p[8], "help_ja": p[9]} for p in PARAMS],
        "groups": [{"key": g[0], "en": g[1], "ja": g[2]} for g in GROUPS],
        "presets": [{"key": n, "en": PRESET_LABELS[n][0], "ja": PRESET_LABELS[n][1],
                     "values": preset_values(n), "max_dps": max_rates(preset_values(n))} for n in PRESETS],
        "user_presets": [{"key": n, "en": n, "ja": n, "values": v, "max_dps": max_rates(v)}
                         for n, v in sorted(user.items())],
    }


class Watcher(object):
    """Re-reads the file when its mtime changes (at most every ``every`` s).
    ``poll(now)`` returns the new state dict when the values or preset changed,
    else None. / 更新時刻が変わったら読み直す（値かプリセットが変われば返す）。"""

    def __init__(self, path=None, every=1.0):
        self.path, self.every = path or PATH, every
        self.mtime, self.next = None, 0.0
        self.state = read(self.path)
        try:
            self.mtime = os.path.getmtime(self.path)
        except OSError:
            self.mtime = None

    def poll(self, now):
        if now < self.next:
            return None
        self.next = now + self.every
        try:
            m = os.path.getmtime(self.path)
        except OSError:
            m = None
        if m == self.mtime:
            return None
        self.mtime = m
        new = read(self.path)
        changed = new["values"] != self.state["values"] or new["preset"] != self.state["preset"]
        self.state = new
        return new if changed else None

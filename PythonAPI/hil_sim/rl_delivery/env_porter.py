"""Porter-bot practice world: one Mini Delivery Pod on the sidewalks (pure RL, no CARLA).

The LastMile Hub LMH-3 (code, not learned) parks at a kerb-side spot; a porter bot
(the hub's Mini Delivery Pod, 0.7 x 0.54 m, skid-steer, up to 1.6 m/s forward and
0.6 m/s back) must either
  DELIVER  roll down its bay ramp, find its own way to a building and hand the
           parcel over: at the door (stop 0.85 m out with its REAR to the door,
           then press hand-over) or, in a large building, through the door into
           the lobby to the counter (stop facing it, press hand-over), or
  RETURN   from a building back to its hub and reverse up the ramp into its bay.
It sees only the goal (where, not how), its own sensors and its own position:
24 range rays for walls, for ground to avoid (carriageway, grass) and for
crosswalks, the nearest crossing's signal, the nearest pedestrians. No route,
no geofence, no emergency stop: it may drive on the road, cross on red, bump
into walls or hit a pedestrian; those are penalised and counted (the owner's
pure-RL rules, docs/RL_DELIVERY.md section 2).

World physics (porter_map.py): kerbs next to a pavement are walls (8.5 cm wheels),
kerb ramps at crosswalks, low road edges and roadside strips (路側帯) are
passable; pedestrians walk the pavements, strips and crosswalks and stop when the
bot is right in front of them; pedestrian signals cycle 90 s (30 s green, 6 s
flashing). The progress reward uses the walking-cost distance to the goal
(pavement < crosswalk < roadside strip < grass < road); the bot never sees it.

ポーター（ミニポッド）の練習世界。歩道を自分で探して配達・帰還・ベイへの後退入庫を学ぶ
（経路は与えない、ジオフェンス・非常停止なし。違反は罰して数える）。
"""
import math
import os

import gymnasium as gym
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
WALL, WALK, CROSS, ROAD, LAWN, PRIVATE, LOBBY, DOOR, SIDE, BAY = range(10)
DT = 0.25
V_MAX, V_REV, W_MAX, ACC = 1.6, 0.6, 1.57, 1.0
BOT_R, PED_R = 0.27, 0.28           # bot: half its 0.54 m width / ボットは幅の半分
N_RAYS, RAY_STEP, RAY_RANGE = 24, 0.25, 8.0
N_PEDS, PED_NEAR = 4, 10.0
SIGNAL_CYCLE, SIGNAL_GREEN, SIGNAL_FLASH = 90.0, 30.0, 6.0
HUB_L, HUB_W = 3.2, 1.4
# hub geometries: "practice" = the porter map's spots (bays 1.0 m apart, as trained up to
# v2); "lmh3" = the real LMH-3 hub (delivery/lmh_rig.py: body 3.25 x 1.48 m, bays 0.66 m
# apart, dock 0.31 m in from the centre, ramp foot 1.69 m beyond it), built from each spot's
# hub centre and side (2026-11-27). / ハブ形状："practice" は練習地図のまま、"lmh3" は実車 LMH-3
HUB_GEOMS = ("practice", "lmh3")
LMH3_L, LMH3_W, LMH3_IN, LMH3_RAMP, LMH3_T = 3.25, 1.48, 0.31, 1.69, (-0.66, 0.0, 0.66)
# rewards / 報酬
R_PROGRESS, R_TIME = 1.0, -0.01
R_ROAD, R_LAWN, R_RED, R_FLASH = -0.15, -0.03, -0.3, -0.1
R_BUMP, R_NEAR, R_HIT = -0.5, -0.3, -100.0
R_FAST_NEAR, NEAR_M = -1.0, 2.5   # near a person: cost x closeness x own speed (slow down early) / 人の近くは速度に比例して罰
R_PACE, PACE_M, PACE_V = -1.0, 2.0, 0.8   # faster than walking pace within 2 m of a person / 人の 2 m 以内で歩行速度超過
R_DONE, R_WRONG, R_FLAT, R_TIMEOUT, R_STUCK = 30.0, -0.2, -20.0, -5.0, -10.0
MAX_BUMPS = 40
DRAIN_M, DRAIN_S = 0.005, 0.004           # % per metre / per second (lmh_rig.PodPower) / 電池
POSE_D, POSE_V, POSE_A, DOCK_D, DOCK_A = 0.6, 0.15, 40.0, 0.3, 15.0
HOLD_STEPS = 4            # standing still in the pose this long hands over (like docking) / 姿勢で 1 秒停止で受け渡し
POSE_W = 1.5              # near the goal, facing error counts as distance (m per pi) / 目標付近の向きの重み
MODES = ("door", "lobby", "return")
OBS_N = 3 + 2 + 4 + 2 + 2 + 4 + 1 + 8 + 3 * N_RAYS + 4 + 4 * N_PEDS
PED_EXTRA = 4     # optional (ped_obs): nearest person distance, closing speed, time to contact, in my path / 歩行者の追加観測

_MAPS = {}
# the bot's outline for the wall test, computed once (same values as computing it per call)
# 壁判定用のボット外周（毎回計算するのと同じ値を一度だけ計算）
_RING = np.linspace(0, 2 * math.pi, 8, endpoint=False)
_RING_DX, _RING_DY = BOT_R * np.cos(_RING), BOT_R * np.sin(_RING)


def load(name):
    """The porter map (porter_map.py output), shared per process. / 地図の読込"""
    if name not in _MAPS:
        z = np.load(os.path.join(HERE, "maps", name + "_porter.npz"))
        m = {k: z[k] for k in z.files}
        m["dist"] = np.load(os.path.join(HERE, "maps", name + "_porter_dist.npy"), mmap_mode="r")
        m["x0"], m["y0"], m["res"] = float(m["x0"]), float(m["y0"]), float(m["res"])
        m["n_bld"] = int(m["n_bld_goals"])
        cls = m["cls"]
        ped_ok = np.isin(cls, (WALK, SIDE, CROSS))
        m["ped_cells"] = np.argwhere(ped_ok).astype(np.int32)
        m["ny"], m["nx"] = cls.shape
        m["span"] = (m["nx"] * m["res"] / 2.0, m["ny"] * m["res"] / 2.0)
        m["centre"] = (m["x0"] + m["span"][0], m["y0"] + m["span"][1])
        _MAPS[name] = m
    return _MAPS[name]


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def signal_state(crossing, t, xi):
    """(state, seconds to change): 1 green, 0.5 flashing, 0 red, -1 no signal."""
    if crossing[2] < 0.5:
        return -1.0, 0.0
    ph = (t + (xi * 37.0) % SIGNAL_CYCLE) % SIGNAL_CYCLE
    if ph < SIGNAL_GREEN:
        return 1.0, SIGNAL_GREEN - ph
    if ph < SIGNAL_GREEN + SIGNAL_FLASH:
        return 0.5, SIGNAL_GREEN + SIGNAL_FLASH - ph
    return 0.0, SIGNAL_CYCLE - ph


class PorterEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, map_name="OitaKosen", seed=0, dist=30.0, peds=20, modes=MODES, ped_obs=False,
                 hub_geom="practice", ped_yield=1.0):   # 20 peds since 2026-11-26 21:25
        super().__init__()
        # share of pedestrians that stop / step aside for the bot; the rest walk straight on
        # like CARLA's walkers (1.0 = every one yields, as up to v2) / ボットをよける歩行者の割合
        self.ped_yield = float(ped_yield)
        if hub_geom not in HUB_GEOMS:
            raise ValueError("hub_geom must be one of %s" % (HUB_GEOMS,))
        self.hub_geom = hub_geom
        self.m = load(map_name)
        self.cls = self.m["cls"].copy()           # own copy: the hub is drawn into it / ハブを描くため複製
        self.rng = np.random.default_rng(seed)
        self.dist = float(dist)                   # curriculum: straight-line trip cap / 距離の上限
        self.n_peds = int(peds)
        self.modes = tuple(modes)
        self.action_space = gym.spaces.Box(-1.0, 1.0, (3,), np.float32)
        self.ped_obs = bool(ped_obs)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, (OBS_N + (PED_EXTRA if self.ped_obs else 0),), np.float32)
        ang = np.linspace(-math.pi, math.pi, N_RAYS, endpoint=False)
        self.ray_ang = ang
        self.ray_r = np.arange(RAY_STEP, RAY_RANGE + 1e-6, RAY_STEP)
        self.overlay = []
        self.spots = self.m["spots"]
        self.blds = self.m["buildings"]
        self.stats = {}

    # -- grid helpers / グリッド
    def cell(self, x, y):
        i = int((y - self.m["y0"]) / self.m["res"])
        j = int((x - self.m["x0"]) / self.m["res"])
        if 0 <= i < self.m["ny"] and 0 <= j < self.m["nx"]:
            return int(self.cls[i, j])
        return WALL

    def cells(self, xs, ys):
        i = ((ys - self.m["y0"]) / self.m["res"]).astype(np.int64)
        j = ((xs - self.m["x0"]) / self.m["res"]).astype(np.int64)
        ok = (i >= 0) & (i < self.m["ny"]) & (j >= 0) & (j < self.m["nx"])
        out = np.full(xs.shape, WALL, np.uint8)
        out[ok] = self.cls[i[ok], j[ok]]
        return out

    def _paint(self, poly, value):
        """Rasterise a convex polygon into the env's grid (remembered for undo)."""
        xs = [p[0] for p in poly]
        ys = [p[1] for p in poly]
        res, x0, y0 = self.m["res"], self.m["x0"], self.m["y0"]
        i0, i1 = int((min(ys) - y0) / res), int((max(ys) - y0) / res) + 1
        j0, j1 = int((min(xs) - x0) / res), int((max(xs) - x0) / res) + 1
        for i in range(max(i0, 0), min(i1, self.m["ny"])):
            for j in range(max(j0, 0), min(j1, self.m["nx"])):
                px, py = x0 + (j + 0.5) * res, y0 + (i + 0.5) * res
                inside = True
                for k in range(len(poly)):
                    ax, ay = poly[k]
                    bx, by = poly[(k + 1) % len(poly)]
                    if (bx - ax) * (py - ay) - (by - ay) * (px - ax) < 0:
                        inside = False
                        break
                if inside:
                    self.overlay.append((i, j, self.cls[i, j]))
                    self.cls[i, j] = value

    def _clear_overlay(self):
        for i, j, v in reversed(self.overlay):
            self.cls[i, j] = v
        self.overlay = []

    @staticmethod
    def _rect(cx, cy, length, width, yaw):
        ux, uy, vx, vy = math.cos(yaw), math.sin(yaw), -math.sin(yaw), math.cos(yaw)
        hl, hw = length / 2, width / 2
        # counter-clockwise in a y-down frame for the inside test / 内外判定の向き
        pts = [(cx + sx * hl * ux + sy * hw * vx, cy + sx * hl * uy + sy * hw * vy)
               for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        return pts

    def hub_bays(self, s):
        """(docks, ramp feet, hub length, hub width) of spot ``s`` in this world's hub geometry.
        このワールドのハブ形状でのベイ・ランプ下・ハブ寸法"""
        if self.hub_geom == "practice":
            docks = [(float(s[5 + 2 * k]), float(s[6 + 2 * k])) for k in range(3)]
            feet = [(float(s[11 + 2 * k]), float(s[12 + 2 * k])) for k in range(3)]
            return docks, feet, HUB_L, HUB_W
        hx, hy, nx, ny = float(s[0]), float(s[1]), float(s[3]), float(s[4])
        tx, ty = -ny, nx                       # along the hub, as porter_map / ハブの長手方向
        docks = [(hx + nx * LMH3_IN + tx * t, hy + ny * LMH3_IN + ty * t) for t in LMH3_T]
        feet = [(x + nx * LMH3_RAMP, y + ny * LMH3_RAMP) for x, y in docks]
        return docks, feet, LMH3_L, LMH3_W

    def paint_hub(self, hx, hy, yaw, nx, ny, docks, feet, length, width):
        """The hub body is a wall; each bay is an opening with its ramp (also used by the
        CARLA bridge with the real hub). / ハブを壁、各ベイを開口として描く（CARLA ブリッジも使う）"""
        self._paint(self._rect(hx, hy, length, width, yaw), WALL)
        for (bx, by), (fx, fy) in zip(docks, feet):
            # the opening runs from just behind the bay point (room for the bot's tail)
            # out to past the ramp foot; the hub's far side stays solid; 1.25 m wide on
            # the 0.5 m grid (the real bay is 0.6 m). Practice bays (1.0 m apart) meet and
            # open the whole side; LMH-3 bays (0.66 m) leave solid ends.
            # ベイ点の少し後ろからランプ先まで開口（練習ハブは側面全体、LMH-3 は両端が壁）
            sx, sy = bx - nx * 0.6, by - ny * 0.6
            ex, ey = fx + nx * 0.3, fy + ny * 0.3
            ln = math.hypot(ex - sx, ey - sy)
            self._paint(self._rect((sx + ex) / 2, (sy + ey) / 2, 1.25, ln, yaw), BAY)

    def _place_hub(self, s):
        """The spot's hub in this world's geometry. / このワールドの形状でハブを描く"""
        docks, feet, length, width = self.hub_bays(s)
        self.paint_hub(float(s[0]), float(s[1]), float(s[2]), float(s[3]), float(s[4]), docks, feet, length, width)
        return docks, feet

    # -- distances / 距離
    def geo(self, x, y):
        """Walking-cost distance to the goal (m), from the precomputed map."""
        i, j = int((y - self.m["y0"]) / 1.0), int((x - self.m["x0"]) / 1.0)
        i = min(max(i, 0), self.m["node_idx"].shape[0] - 1)
        j = min(max(j, 0), self.m["node_idx"].shape[1] - 1)
        n = self.m["node_idx"][i, j]
        if n < 0:
            n = self.m["near_idx"][i, j]
        d = int(self.dist_row[n])
        return 6553.5 if d >= 65535 else d / 10.0

    def potential(self):
        ex, ey = self.end
        e = math.hypot(self.x - ex, self.y - ey)
        if self.mode == "return":
            fx, fy = self.foot
            if math.hypot(self.x - fx, self.y - fy) < 3.0 or self.cell(self.x, self.y) == BAY:
                return e
            return self.geo(self.x, self.y) + 1.7
        if e < 2.5:
            # near the goal the facing counts too: the bot learns to turn into the
            # hand-over pose (rear to the door / facing the counter) / 目標付近では向きも数える
            ang = abs(wrap(self.yaw - self.face)) / math.pi
            return e + POSE_W * ang * (1.0 - e / 2.5)
        return max(self.geo(self.x, self.y), 2.5)

    # -- episode / エピソード
    def _pick(self):
        nb = len(self.blds)
        for _ in range(200):
            s = int(self.rng.integers(len(self.spots)))
            sx, sy = float(self.spots[s][13]), float(self.spots[s][14])
            d = np.hypot(self.blds[:, 3] - sx, self.blds[:, 4] - sy)
            want = (d <= self.dist) & (d >= min(self.dist * 0.3, max(self.dist - 20.0, 3.0)))
            if self.mode == "lobby":
                want &= self.blds[:, 6] > 0.5
            elif self.mode == "door":
                want &= self.blds[:, 6] < 0.5
            idx = np.flatnonzero(want)
            if len(idx):
                b = int(self.rng.choice(idx))
                goal = b if self.mode != "return" else self.m["n_bld"] + s
                row = self.m["dist"][goal]
                if row[self.m["goal_node"][b if self.mode == "return" else self.m["n_bld"] + s]] < 65535:
                    return s, b
        return int(self.rng.integers(len(self.spots))), int(self.rng.integers(nb))

    def reset(self, seed=None, options=None):
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        opts = options or {}
        self._clear_overlay()
        self.mode = opts.get("mode") or self.modes[int(self.rng.integers(len(self.modes)))]
        if self.mode == "lobby" and not (self.blds[:, 6] > 0.5).any():
            self.mode = "door"
        if "spot" in opts and "building" in opts:
            s, b = int(opts["spot"]), int(opts["building"])
        else:
            s, b = self._pick()
        self.spot, self.bld = s, b
        sp = self.spots[s]
        docks, feet = self._place_hub(sp)
        k = int(opts.get("bay", self.rng.integers(3)))
        self.bay = k
        bx, by = docks[k]
        self.foot = feet[k]
        self.out_yaw = math.atan2(float(sp[4]), float(sp[3]))
        brow = self.blds[b]
        if self.mode == "return":
            self.x, self.y = float(brow[3]), float(brow[4])
            self.yaw = float(brow[5]) if brow[6] < 0.5 else wrap(float(brow[5]) + math.pi)
            self.end, self.face = (bx, by), self.out_yaw
            self.dist_row = self.m["dist"][self.m["n_bld"] + s]
            self.battery = float(self.rng.uniform(50, 100))
        else:
            self.x, self.y, self.yaw = bx, by, self.out_yaw
            self.end, self.face = (float(brow[3]), float(brow[4])), float(brow[5])
            self.dist_row = self.m["dist"][b]
            self.battery = 100.0
        self.v = self.w = 0.0
        self.t = float(self.rng.uniform(0, SIGNAL_CYCLE))
        self.steps, self.bumps, self.prev_hand = 0, 0, False
        self._rule_dock = False
        self.hold = 0
        self.phi = self.potential()
        self.max_steps = int((self.phi * 2.2 + 60.0) / DT)
        self.stats = {"road_s": 0.0, "lawn_s": 0.0, "red_s": 0.0, "near_s": 0.0, "fast_near_s": 0.0, "bumps": 0, "wrong": 0,
                      "dist_m": 0.0, "start_phi": self.phi, "mode": self.mode}
        self.peds = np.zeros((self.n_peds, 5), np.float32)       # x, y, heading, speed, alive
        self.ped_yields = np.ones(self.n_peds, bool)
        for p in range(self.n_peds):
            self._spawn_ped(p)
        return self._obs(), {}

    # -- pedestrians / 歩行者
    def _spawn_ped(self, p):
        cells = self.m["ped_cells"]
        res, x0, y0 = self.m["res"], self.m["x0"], self.m["y0"]
        # the bot does not move while people spawn: the box bounds are computed once (same
        # values and the same random draws as before) / 生成中ボットは動かないので範囲は一度だけ計算
        i_lo, i_hi = max(0, int((self.y - 28 - y0) / res)), min(self.m["ny"], int((self.y + 28 - y0) / res))
        j_lo, j_hi = max(0, int((self.x - 28 - x0) / res)), min(self.m["nx"], int((self.x + 28 - x0) / res))
        integers, n_cells = self.rng.integers, len(cells)
        for _ in range(30):
            c = cells[int(integers(n_cells))]
            # bias near the bot: try cells in a 40 m box first / ボット付近を優先
            i = int(integers(i_lo, i_hi))
            j = int(integers(j_lo, j_hi))
            if self.cls[i, j] in (WALK, SIDE, CROSS):
                c = (i, j)
            x, y = x0 + (c[1] + 0.5) * res, y0 + (c[0] + 0.5) * res
            if 4.0 < math.hypot(x - self.x, y - self.y) < 30.0:
                self.peds[p] = (x, y, self.rng.uniform(-math.pi, math.pi), self.rng.uniform(0.9, 1.5), 1.0)
                if self.ped_yield < 1.0:              # no extra draw at 1.0: old worlds unchanged / 1.0 では乱数を引かない
                    self.ped_yields[p] = self.rng.random() < self.ped_yield
                return
        self.peds[p, 4] = 0.0

    def _step_peds(self):
        for p in range(self.n_peds):
            x, y, h, sp, alive = self.peds[p]
            if alive < 0.5 or math.hypot(x - self.x, y - self.y) > 35.0:
                self._spawn_ped(p)
                continue
            # stop when the bot is right in front; within 2 m ahead people slow down and
            # step sideways away from it if there is room (as people do on a narrow path)
            # 目の前のボットでは止まる。2 m 以内なら減速して横によける
            dx, dy = self.x - x, self.y - y
            dd = math.hypot(dx, dy)
            ahead = math.cos(math.atan2(dy, dx) - h)
            yields = self.ped_yields[p]
            if yields and dd < 1.0 and ahead > 0.5:
                continue
            if yields and dd < 2.0 and ahead > 0.3:
                side = 1.0 if (math.cos(h) * dy - math.sin(h) * dx) < 0 else -1.0     # away from the bot
                sx, sy = x - math.sin(h) * side * 0.3, y + math.cos(h) * side * 0.3
                if self.cell(sx, sy) in (WALK, SIDE, CROSS, ROAD, LAWN, PRIVATE):
                    x, y = sx, sy
                sp = sp * 0.5
            if self.rng.random() < 0.02:
                h += self.rng.normal(0, 0.8)
            nx_, ny_ = x + math.cos(h) * sp * DT, y + math.sin(h) * sp * DT
            c = self.cell(nx_, ny_)
            ok = c in (WALK, SIDE, CROSS)
            if ok and c == CROSS and self.cell(x, y) != CROSS:
                xi = self._xid(nx_, ny_)
                if xi >= 0 and signal_state(self.m["crossings"][xi], self.t, xi)[0] < 0.75:
                    ok = False                       # pedestrians wait for green / 歩行者は青を待つ
            if not ok:
                h += self.rng.uniform(1.5, 4.7)
            else:
                x, y = nx_, ny_
            self.peds[p, :3] = (x, y, wrap(h))

    def _xid(self, x, y):
        i = int((y - self.m["y0"]) / self.m["res"])
        j = int((x - self.m["x0"]) / self.m["res"])
        if 0 <= i < self.m["ny"] and 0 <= j < self.m["nx"]:
            return int(self.m["xid"][i, j])
        return -1

    # -- the bot / ボット
    def _hits_wall(self, x, y):
        xs = np.concatenate([[x], x + _RING_DX])
        ys = np.concatenate([[y], y + _RING_DY])
        return bool((self.cells(xs, ys) == WALL).any())

    def step(self, action):
        a = np.clip(np.asarray(action, np.float32), -1, 1)
        v_cmd = float(a[0]) * (V_MAX if a[0] >= 0 else V_REV)
        w_cmd = float(a[1]) * W_MAX
        hand = bool(a[2] > 0.5)
        self.v += float(np.clip(v_cmd - self.v, -ACC * DT, ACC * DT))
        self.w = w_cmd
        self.yaw = wrap(self.yaw + self.w * DT)
        nx_, ny_ = self.x + math.cos(self.yaw) * self.v * DT, self.y + math.sin(self.yaw) * self.v * DT
        r = R_TIME
        if self._hits_wall(nx_, ny_):
            self.v = 0.0
            self.bumps += 1
            self.stats["bumps"] += 1
            r += R_BUMP
        else:
            self.stats["dist_m"] += math.hypot(nx_ - self.x, ny_ - self.y)
            self.battery -= DRAIN_M * math.hypot(nx_ - self.x, ny_ - self.y)
            self.x, self.y = nx_, ny_
        self.battery -= DRAIN_S * DT
        self.t += DT
        self.steps += 1
        self._step_peds()
        c = self.cell(self.x, self.y)
        if c == ROAD:
            r += R_ROAD
            self.stats["road_s"] += DT
        elif c == LAWN:
            r += R_LAWN
            self.stats["lawn_s"] += DT
        elif c == CROSS:
            xi = self._xid(self.x, self.y)
            if xi >= 0:
                st = signal_state(self.m["crossings"][xi], self.t, xi)[0]
                if st == 0.0:
                    r += R_RED
                    self.stats["red_s"] += DT
                elif st == 0.5:
                    r += R_FLASH
        # pedestrians / 歩行者
        done, why = False, ""
        alive = self.peds[:, 4] > 0.5
        if alive.any():
            d = np.hypot(self.peds[alive, 0] - self.x, self.peds[alive, 1] - self.y)
            dm = float(d.min())
            if dm < BOT_R + PED_R and abs(self.v) > 0.2:
                r += R_HIT
                done, why = True, "hit_pedestrian"
            else:
                if dm < NEAR_M:
                    r += R_FAST_NEAR * (1.0 - dm / NEAR_M) * abs(self.v) / V_MAX
                if dm < PACE_M and abs(self.v) > PACE_V:
                    r += R_PACE
                    self.stats["fast_near_s"] = self.stats.get("fast_near_s", 0.0) + DT
                if dm < 1.0:
                    r += R_NEAR * (1.0 - dm)
                    self.stats["near_s"] += DT
        # progress / 進捗
        phi = self.potential()
        r += R_PROGRESS * float(np.clip(self.phi - phi, -2.0, 2.0))
        self.phi = phi
        # goals / 目標
        ex, ey = self.end
        e = math.hypot(self.x - ex, self.y - ey)
        ang = abs(math.degrees(wrap(self.yaw - self.face)))
        if not done and self.mode == "return":
            if e < DOCK_D and ang < DOCK_A and abs(self.v) < POSE_V:
                r += R_DONE
                done, why = True, "docked"
        elif not done:
            pose = e < POSE_D and ang < POSE_A and abs(self.v) < POSE_V
            self.hold = self.hold + 1 if pose else 0
            if pose and ((hand and not self.prev_hand) or self.hold >= HOLD_STEPS):
                r += R_DONE
                done, why = True, "delivered"
            elif hand and not self.prev_hand:
                r += R_WRONG
                self.stats["wrong"] += 1
        self.prev_hand = hand
        trunc = False
        if not done:
            if self.battery <= 0.0:
                r += R_FLAT
                done, why = True, "battery"
            elif self.bumps >= MAX_BUMPS:
                r += R_STUCK
                done, why = True, "stuck"
            elif self.steps >= self.max_steps:
                r += R_TIMEOUT
                trunc, why = True, "timeout"
        info = {}
        if done or trunc:
            info = dict(self.stats, outcome=why, steps=self.steps, end_dist=e,
                        success=why in ("delivered", "docked"))
        return self._obs(), float(r), done, trunc, info

    # -- observation / 観測
    def _obs(self):
        base = self._obs_base()
        if not self.ped_obs:
            return base
        extra = np.array([1.0, 0.0, 1.0, 0.0], np.float32)   # nobody near / 近くに人なし
        alive = np.flatnonzero(self.peds[:, 4] > 0.5)
        if len(alive):
            pd = np.hypot(self.peds[alive, 0] - self.x, self.peds[alive, 1] - self.y)
            p = alive[int(np.argmin(pd))]
            d = float(pd.min())
            px, py, h, sp, _ = self.peds[p]
            ux, uy = (px - self.x) / max(d, 1e-3), (py - self.y) / max(d, 1e-3)
            close = (math.cos(self.yaw) * self.v - math.cos(h) * sp) * ux + (math.sin(self.yaw) * self.v - math.sin(h) * sp) * uy
            ttc = (d - BOT_R - PED_R) / close if close > 0.05 else 99.0
            inpath = 1.0 if (d < 3.0 and math.cos(math.atan2(py - self.y, px - self.x) - self.yaw) > 0.77) else 0.0
            extra = np.array([min(d, 5.0) / 5.0, float(np.clip(close / 3.0, -1, 1)), min(max(ttc, 0.0), 5.0) / 5.0, inpath],
                             np.float32)
        return np.concatenate([base, extra])

    def _obs_base(self):
        o = np.zeros(OBS_N, np.float32)
        ex, ey = self.end
        dx, dy = ex - self.x, ey - self.y
        d = math.hypot(dx, dy)
        c, s = math.cos(-self.yaw), math.sin(-self.yaw)
        rx, ry = dx * c - dy * s, dx * s + dy * c
        k = 0
        o[k:k + 3] = (rx / max(d, 1.0), ry / max(d, 1.0), math.log1p(d) / 6.0); k += 3
        fa = wrap(self.face - self.yaw)
        o[k:k + 2] = (math.sin(fa), math.cos(fa)); k += 2
        cx, cy = self.m["centre"]
        sx, sy = self.m["span"]
        o[k:k + 4] = ((self.x - cx) / sx, (self.y - cy) / sy, (ex - cx) / sx, (ey - cy) / sy); k += 4
        o[k:k + 2] = (math.sin(self.yaw), math.cos(self.yaw)); k += 2
        o[k:k + 2] = (self.v / V_MAX, self.w / W_MAX); k += 2
        o[k] = self.battery / 100.0
        o[k + 1 + MODES.index(self.mode)] = 1.0; k += 4
        o[k] = self.steps / max(self.max_steps, 1); k += 1
        here = self.cell(self.x, self.y)
        slot = {WALK: 0, CROSS: 1, ROAD: 2, LAWN: 3, PRIVATE: 4, LOBBY: 5, DOOR: 5, SIDE: 6, BAY: 7}.get(here)
        if slot is not None:
            o[k + slot] = 1.0
        k += 8
        ang = self.ray_ang + self.yaw
        xs = self.x + np.cos(ang)[:, None] * self.ray_r[None, :]
        ys = self.y + np.sin(ang)[:, None] * self.ray_r[None, :]
        cl = self.cells(xs, ys)
        for mask in (cl == WALL, (cl == ROAD) | (cl == LAWN), cl == CROSS):
            hit = mask.any(axis=1)
            first = np.argmax(mask, axis=1)
            o[k:k + N_RAYS] = np.where(hit, self.ray_r[first] / RAY_RANGE, 1.0)
            k += N_RAYS
        # nearest crossing / 最寄りの横断歩道
        cr = self.m["crossings"]
        if len(cr):
            dd = np.hypot(cr[:, 0] - self.x, cr[:, 1] - self.y)
            xi = int(np.argmin(dd))
            if dd[xi] < 15.0:
                qx, qy = cr[xi, 0] - self.x, cr[xi, 1] - self.y
                st, left = signal_state(cr[xi], self.t, xi)
                o[k:k + 4] = ((qx * c - qy * s) / 15.0, (qx * s + qy * c) / 15.0, st, left / 30.0)
        k += 4
        alive = np.flatnonzero(self.peds[:, 4] > 0.5)
        if len(alive):
            pd = np.hypot(self.peds[alive, 0] - self.x, self.peds[alive, 1] - self.y)
            for n, p in enumerate(alive[np.argsort(pd)][:N_PEDS]):
                px, py, h, sp, _ = self.peds[p]
                if math.hypot(px - self.x, py - self.y) > PED_NEAR:
                    break
                qx, qy = px - self.x, py - self.y
                vx, vy = math.cos(h) * sp - math.cos(self.yaw) * self.v, math.sin(h) * sp - math.sin(self.yaw) * self.v
                o[k + 4 * n:k + 4 * n + 4] = ((qx * c - qy * s) / PED_NEAR, (qx * s + qy * c) / PED_NEAR,
                                              (vx * c - vy * s) / 2.0, (vx * s + vy * c) / 2.0)
        return o


def env_for(model, map_name, **kw):
    """A world whose observation matches ``model`` (with or without the pedestrian extras);
    ``hub_geom`` passes through. / モデルに合う観測の世界"""
    n = model.observation_space.shape[0] if model is not None else OBS_N
    return PorterEnv(map_name, ped_obs=n > OBS_N, **kw)


def rule_policy(env):
    """Baseline (to beat, never in control): it uses the walking-distance map the
    bot never sees, steers downhill on it, slows near people, waits for green,
    stops in the hand-over pose and presses hand-over; to dock it lines up at the
    ramp foot and reverses into the bay.
    基準方策（勝つべき相手、制御には使わない）：距離マップを使う。"""
    ex, ey = env.end
    e = math.hypot(env.x - ex, env.y - ey)
    fa = wrap(env.face - env.yaw)
    if env.mode == "return":
        fx, fy = env.foot
        if math.hypot(env.x - fx, env.y - fy) < 0.3:
            env._rule_dock = True
        if getattr(env, "_rule_dock", False) and env.steps > 0:
            # at the ramp foot: face out of the bay, then back straight up the ramp,
            # steering against the sideways offset from the bay line / 外向きに整列し後退
            if abs(fa) > 0.12 and e > 1.2:
                return np.array([0.0, np.clip(fa / (W_MAX * DT), -1, 1), 0.0], np.float32)
            nx_, ny_ = math.cos(env.face), math.sin(env.face)
            lat = -ny_ * (env.x - ex) + nx_ * (env.y - ey)          # offset along the bay's side axis
            w = np.clip((2.0 * lat + 1.5 * fa) / W_MAX, -1, 1)
            v = -0.45 if e > DOCK_D * 0.5 else 0.0
            return np.array([v / V_REV, w, 0.0], np.float32)
        tx, ty, near = fx, fy, math.hypot(env.x - fx, env.y - fy) < 3.0
    else:
        tx, ty, near = ex, ey, e < 2.5
        if e < POSE_D * 0.6:                                       # in place: turn, stop, hand over / 姿勢
            if abs(fa) > math.radians(10):
                return np.array([0.0, np.clip(fa / (W_MAX * DT), -1, 1), 0.0], np.float32)
            return np.array([0.0, 0.0, 1.0 if abs(env.v) < 0.05 else 0.0], np.float32)
    if near:                                                       # straight only with a clear line / 見通しがある時のみ直進
        dd = math.hypot(tx - env.x, ty - env.y)
        near = not any(env._hits_wall(env.x + (tx - env.x) * f, env.y + (ty - env.y) * f)
                       for f in np.linspace(0.1, 1.0, max(int(dd / 0.25), 2)))
    if near:
        want = math.atan2(ty - env.y, tx - env.x)
    else:
        best, want = None, env.yaw
        for a in np.linspace(-math.pi, math.pi, 24, endpoint=False):
            x, y = env.x + math.cos(env.yaw + a) * 1.0, env.y + math.sin(env.yaw + a) * 1.0
            if any(env._hits_wall(env.x + math.cos(env.yaw + a) * r, env.y + math.sin(env.yaw + a) * r)
                   for r in (0.3, 0.6, 1.0)):
                continue
            ox, oy = env.x, env.y
            env.x, env.y = x, y
            p = env.potential()
            env.x, env.y = ox, oy
            if best is None or p < best:
                best, want = p, env.yaw + a
    err = wrap(want - env.yaw)
    v = 0.9 if abs(err) < 0.5 else 0.1
    if near:
        v = min(v, 0.4 * math.hypot(tx - env.x, ty - env.y) + 0.05)
    ahead = env.cell(env.x + math.cos(env.yaw) * 1.5, env.y + math.sin(env.yaw) * 1.5)
    if ahead == CROSS and env.cell(env.x, env.y) != CROSS:
        xi = env._xid(env.x + math.cos(env.yaw) * 1.5, env.y + math.sin(env.yaw) * 1.5)
        if xi >= 0 and signal_state(env.m["crossings"][xi], env.t, xi)[0] < 0.75:
            v = 0.0                                                # wait for green / 青を待つ
    alive = env.peds[:, 4] > 0.5
    if alive.any() and np.hypot(env.peds[alive, 0] - env.x, env.peds[alive, 1] - env.y).min() < 1.5:
        v = min(v, 0.2)
    return np.array([v / V_MAX, np.clip(err / (W_MAX * DT * 3), -1, 1), 0.0], np.float32)

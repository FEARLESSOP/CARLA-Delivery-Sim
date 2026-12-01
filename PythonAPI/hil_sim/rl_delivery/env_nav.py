"""Drone navigation brain: find its own way to the drop in hidden wind.

Pure RL (user rule): no route is given and nothing steers or vetoes for the
brain. Each episode the drone takes off from a pod roof somewhere in a pod
zone and must reach a delivery drop (hover 4-10 m above the ground there,
almost stopped). Everything solid is real: buildings, tree trunks and
canopies, poles, lamps, signs (prepare_heights.py, 2 m cells). Touching any of
it is a crash; entering a no-fly zone ends the flight too. The wind
(wind.py) is never in the observation.

What the brain senses (like a real delivery drone):
- noisy GPS/IMU: velocity, acceleration, attitude, battery;
- the drop as a vector from itself (goal_route, opt-in: towards the next corner of the
  shortest legal path round the no-fly zones, with that path's length); height above ground and above whatever
  is right below it (downward rangefinder);
- 16 range readings around it at its own height, out to 40 m (a small
  LiDAR ring), and 8 readings 5 m lower (what it would descend onto);
- distances to the known no-fly zones in 8 directions (a map, not a guard).
Control: roll, pitch, thrust, yaw rate (drone_dyn.py), 20 Hz.

ドローン航法ブレイン：経路は与えず、センサーで建物・樹木・飛行禁止を避けて投下点へ。
"""
import json
import math
import os

import gymnasium as gym
import numpy as np

from rl_delivery.drone_dyn import Drone, MAX_TILT
from rl_delivery.env_flight import load_map
from rl_delivery.wind import BuildingGrid, Wind

HERE = os.path.dirname(os.path.abspath(__file__))
DT = 0.05
RAYS = 16
RANGE = 40.0
NOFLY_DIRS = 8
NOFLY_RANGE = 150.0
MAX_S = 480.0             # both legs / 往復の制限時間
PAD_Z = 2.6               # pod roof above the road / ポッド屋根の高さ
CEILING_AGL = 150.0
PROG_K = 0.3              # reward per metre closer / 1 m 近づくごとの報酬
NEAR_BONUS, NEAR_SCALE = 25.0, 15.0   # extra pull in the last metres / 最後の数十 m の引き
CIRCLE_COST = 0.02        # per (m/s sideways round the drop) per step / 周回のコスト       # Japan's drone ceiling above ground (航空法) / 飛行高度の上限


def heights_variant(v=None):
    """The height-map variant in use: ``v``, else HIL_NAV_HEIGHTS (e.g. "1m": the 1 m grid
    <Map>_heights_1m.npz from prepare_heights --cell 1), else "" = the 2 m grid.
    使う高さ地図の種類（既定は 2 m 格子）。"""
    if v is None:
        v = os.environ.get("HIL_NAV_HEIGHTS", "")
    return str(v or "")


def ray_samples(cell):
    """Distances sampled along each obstacle ray: every 2 m (the 2 m grid, unchanged), or every
    cell on a finer grid so a 1 m post is not stepped over. / レイの標本間隔（細かい格子では 1 セルごと）"""
    step = min(2.0, float(cell))
    return np.arange(step, RANGE + 1e-9, step)


class Heights(object):
    def __init__(self, map_name, variant=None):
        self.variant = heights_variant(variant)
        path = os.path.join(HERE, "maps", map_name + "_heights%s.npz" % ("_" + self.variant if self.variant else ""))
        if self.variant and not os.path.exists(path):
            # a brain set to a finer grid flown on a map that has none yet (only OitaKosen has a 1 m grid,
            # 2026-12-01): the map's 2 m grid instead of a crash / 細かい格子が無い地図では 2 m 格子を使う
            print("[Heights] %s has no %s height map: using the 2 m grid / %s の高さ地図が無いため 2 m 格子を使う"
                  % (map_name, self.variant, self.variant), flush=True)
            self.variant = ""
            path = os.path.join(HERE, "maps", map_name + "_heights.npz")
        h = np.load(path)
        self.x0, self.y0, self.c = float(h["x0"]), float(h["y0"]), float(h["cell"])
        self.ground, self.top = h["ground"], h["top"]
        self.nx, self.ny = self.top.shape

    _SCALAR = (float, int, np.floating, np.integer)

    def idx(self, x, y):
        # scalar fast path (the per-step queries): the same arithmetic in the same dtype, then
        # the same truncation and clamp as the array path; huge / NaN values take the array path
        # (astype(int) and int() differ there), so results are bit-identical (2026-11-27)
        # スカラー高速経路（毎ステップの問い合わせ）：同じ演算・同じ型・同じ切り捨てとクランプ。
        # 巨大値・NaN は配列経路へ（結果は完全に同一）
        if isinstance(x, self._SCALAR) and isinstance(y, self._SCALAR):
            fx, fy = (x - self.x0) / self.c, (y - self.y0) / self.c
            if -9e18 < fx < 9e18 and -9e18 < fy < 9e18:
                return min(max(int(fx), 0), self.nx - 1), min(max(int(fy), 0), self.ny - 1)
        ix = np.clip(((np.asarray(x) - self.x0) / self.c).astype(int), 0, self.nx - 1)
        iy = np.clip(((np.asarray(y) - self.y0) / self.c).astype(int), 0, self.ny - 1)
        return ix, iy

    def top_at(self, x, y):
        return self.top[self.idx(x, y)]

    def ground_at(self, x, y):
        return self.ground[self.idx(x, y)]


def rot(yaw, v):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([c * v[0] + s * v[1], -s * v[0] + c * v[1], v[2]])


def nofly_zones(map_name, m=None):
    """The map's no-fly zones from data/delivery_zones.json, the file the CARLA delivery sim
    reads (delivery.zones.load, dashboard City Map), so practice and CARLA flights use the same
    airspace; the copy in maps/<Map>.json (prepare_map) is only the fallback (it was stale:
    OitaKosen's big zone ended at y -178 there, -214.1 in the sim, 2026-11-24).
    飛行禁止区域は CARLA 配送シムと同じ data/delivery_zones.json から読む（maps/<Map>.json の
    写しは古かったので予備のみ）。"""
    try:
        from delivery import zones as zonelib
        nf = zonelib.Zones(zonelib.load(map_name)).nofly
        if nf:
            return [dict(r) for r in nf]
    except Exception:                  # noqa: BLE001  (no hil_sim on the path: use the copy)
        pass
    return list(((m or {}).get("zones") or {}).get("nofly") or [])


def open_sky(H, p, r):
    """Training's open-sky rule: nothing above 1.5 m within r metres of p (2 m samples of the
    height map). / 学習の上空確認：p から r m 以内に高さ 1.5 m を超えるものが無い"""
    xs = np.arange(-r, r + 0.1, 2.0)
    X, Y = np.meshgrid(p[0] + xs, p[1] + xs)
    return bool((H.top_at(X, Y) - H.ground_at(X, Y) < 1.5).all())


DROP_OPEN_R = 2.0         # training's drops: open sky within 2 m (_pick) / 投下点の上空確認半径


def open_sky_drop(H, drop, toward, nofly=(), r=DROP_OPEN_R, rings=(1.5, 3.0, 4.5, 6.0, 7.5, 9.0)):
    """A drop / hover point that obeys training's open-sky rule, for drops chosen elsewhere (the
    CARLA trips): the drop itself if open; else the nearest open point on the way to ``toward``
    (up to 12 m, 0.75 m steps, like the delivery sim's SkyCheck.hover_point), then on rings
    round the drop. Returns ((x, y), metres moved), or (None, None) if nothing open nearby.
    Never inside a no-fly zone. 学習と同じ上空確認を満たす投下点（満たさなければ toward 方向、
    次に周囲の円上で最も近い開けた点）。区域内は選ばない。"""
    dx, dy = toward[0] - drop[0], toward[1] - drop[1]
    n = math.hypot(dx, dy)
    cands = [(float(drop[0]), float(drop[1]))]
    if n > 0.5:
        cands += [(drop[0] + dx / n * 0.75 * k, drop[1] + dy / n * 0.75 * k)
                  for k in range(1, int(min(n, 12.0) / 0.75) + 1)]
    for rr in rings:
        cands += [(drop[0] + rr * math.cos(math.radians(a)), drop[1] + rr * math.sin(math.radians(a)))
                  for a in range(0, 360, 45)]
    for x, y in cands:
        inside = any(z["x0"] <= x <= z["x1"] and z["y0"] <= y <= z["y1"] for z in nofly)
        if not inside and open_sky(H, (x, y), r):
            return (float(x), float(y)), math.hypot(x - drop[0], y - drop[1])
    return None, None


class GeoRoute(object):
    """Shortest legal horizontal path round the no-fly zones (visibility graph over corners
    ``margin`` m outside each zone, default 1 m; sight lines tested against the zones 0.2 m
    inside their edge). Information only: it gives the reward its distance (geo_progress) and
    the brain its goal direction (goal_route); nothing here steers or vetoes. Used by env_nav
    and the CARLA bridge (delivery/rl_bridge.py) so both see identical inputs; the margin is
    stored in the checkpoint JSON (train.py --route-margin) so the bridge uses the same one.
    Where two zones are closer than 2 x margin the offset across the gap is cut to half the gap
    (never below MIN_MARGIN), so corners stay outside every zone and the gap stays passable.
    飛行禁止区域を回る最短の合法経路（可視グラフ）。角は区域から margin m 外（既定 1 m）。
    情報のみで操縦はしない。学習と CARLA で共通（余白はチェックポイント JSON に保存）。
    区域同士が 2×margin より近い所では、隙間方向の余白を隙間の半分に縮める（区域外・通行可能）。"""
    MARGIN = 1.0      # default: corners 1 m outside each zone (the path hugs the true edge) / 既定の余白
    MIN_MARGIN = 1.0  # a crowded corner is never moved closer than this / 縮めても最低この余白
    SHRINK_STEP = 0.25
    HYST = 5.0        # goal_route: switch to another way round only when it is 5 m shorter / 別ルートへは 5 m 短いときだけ

    def __init__(self, nofly, margin=None):
        self.nofly = nofly
        self._margin = float(self.MARGIN if margin is None else margin)
        if self._margin <= 0.0:
            raise ValueError("route margin must be > 0 / 余白は正の値")
        self.reset()

    @property
    def margin(self):
        return self._margin

    @margin.setter
    def margin(self, m):
        m = float(self.MARGIN if m is None else m)
        if m <= 0.0:
            raise ValueError("route margin must be > 0 / 余白は正の値")
        if m != self._margin:
            self._margin = m
            self.reset()

    def reset(self):
        self._geo = None
        self.corner = None        # goal_route: current first waypoint (node index, -1 = the goal) / 現在の経由点

    def in_nofly(self, p, grow=0.0):
        return any(r["x0"] - grow <= p[0] <= r["x1"] + grow and r["y0"] - grow <= p[1] <= r["y1"] + grow
                   for r in self.nofly)

    @staticmethod
    def seg_hits_rect(a, b, r, grow):
        """Liang-Barsky: does the segment a-b pass through rectangle r (grown)?"""
        x0, x1, y0, y1 = r["x0"] - grow, r["x1"] + grow, r["y0"] - grow, r["y1"] + grow
        dx, dy = b[0] - a[0], b[1] - a[1]
        t0, t1 = 0.0, 1.0
        for p, q in ((-dx, a[0] - x0), (dx, x1 - a[0]), (-dy, a[1] - y0), (dy, y1 - a[1])):
            if abs(p) < 1e-12:
                if q < 0:
                    return False
                continue
            t = q / p
            if p < 0:
                t0 = max(t0, t)
            else:
                t1 = min(t1, t)
            if t0 > t1:
                return False
        return t1 - t0 > 1e-9

    def clear_seg(self, a, b):
        # against the zones themselves (0.2 m inside their edge), not the 10 m corner margin: with
        # the margin a drone near a zone saw no corner and fell back to the straight line,
        # so the distance jumped by up to 60 m in one step (2026-11-19) / 区域そのものと判定
        # （余白で判定すると区域付近で直線に戻り、1 ステップで最大 60 m 跳んでいた）
        return not any(self.seg_hits_rect(a, b, r, -0.2) for r in self.nofly)

    @staticmethod
    def _clearance(p, r):
        """Square (Chebyshev) clearance of p from rectangle r, the measure in_nofly(grow) uses
        (> 0 outside). / 矩形からの距離（in_nofly の grow と同じ尺度）"""
        return max(r["x0"] - p[0], p[0] - r["x1"], r["y0"] - p[1], p[1] - r["y1"])

    def corners(self):
        """The visibility graph's corner nodes as [((x, y), (gx, gy))]: each zone corner moved
        ``margin`` m out along x and y. Where another zone faces that side closer than 2 x margin
        (a gap between zones), the offset across the gap is cut to half the gap, so the corner sits
        on the gap's centre line and a path can still turn through the gap; never below MIN_MARGIN
        (or the margin itself if smaller). If the corner then lies closer to another zone than its
        own offset (zones diagonally close), both offsets shrink (SHRINK_STEP) down to MIN_MARGIN;
        a corner still on or inside another zone is dropped. Default 1 m = exactly the old rule.
        角の一覧（各区域の角を x・y とも margin m 外へ）。他の区域が 2×margin より近くで向き合う側
        （区域間の隙間）では、その方向の余白を隙間の半分にして隙間の中心線に置く（隙間を通る経路が
        残る、MIN_MARGIN 未満にはしない）。斜めに近い区域があれば両方の余白を縮め、それでも区域上・
        区域内なら捨てる。既定 1 m は従来と完全に同じ。"""
        m = self._margin
        lo = min(m, self.MIN_MARGIN)
        out = []
        for zi, r in enumerate(self.nofly):
            others = [o for k, o in enumerate(self.nofly) if k != zi]
            for (bx, sx), (by, sy) in (((r["x0"], -1), (r["y0"], -1)), ((r["x1"], 1), (r["y0"], -1)),
                                       ((r["x0"], -1), (r["y1"], 1)), ((r["x1"], 1), (r["y1"], 1))):
                gx = gy = m
                for o in others:
                    # o faces this corner's x side (beyond it, y ranges overlapping) / x 側で向き合う区域
                    if o["y0"] <= r["y1"] + m and o["y1"] >= r["y0"] - m:
                        gap = (o["x0"] - r["x1"]) if sx > 0 else (r["x0"] - o["x1"])
                        if gap >= 0.0:
                            gx = min(gx, gap / 2.0)
                    if o["x0"] <= r["x1"] + m and o["x1"] >= r["x0"] - m:
                        gap = (o["y0"] - r["y1"]) if sy > 0 else (r["y0"] - o["y1"])
                        if gap >= 0.0:
                            gy = min(gy, gap / 2.0)
                gx, gy = max(gx, lo), max(gy, lo)
                while True:
                    c = (bx + sx * gx, by + sy * gy)
                    if max(gx, gy) <= lo or all(self._clearance(c, o) >= min(gx, gy) for o in others):
                        break
                    gx, gy = max(lo, gx - self.SHRINK_STEP), max(lo, gy - self.SHRINK_STEP)
                g = min(gx, gy)
                # default 1 m: the old test (dropped only if 0.5 m inside another zone); a wider
                # margin never keeps a corner on or inside a zone / 既定は従来どおり、広い余白では区域上の角を捨てる
                if not self.in_nofly(c, g - 1.5 if m <= self.MARGIN else max(g - 1.5, 0.0)):
                    out.append((c, (gx, gy)))
        return out

    def prepare(self, goal):
        """Shortest legal distances from the corners of the (grown) no-fly zones to
        ``goal`` (Dijkstra on the visibility graph), and each corner's next hop
        (-1 = straight to the goal). / 角から目標までの最短距離と次の経由点"""
        nodes = [c for c, _g in self.corners()]
        gx = (float(goal[0]), float(goal[1]))
        dist = [float("inf")] * len(nodes)
        nxt = [-1] * len(nodes)
        for i, n in enumerate(nodes):
            if self.clear_seg(n, gx):
                dist[i] = math.dist(n, gx)
        done = [False] * len(nodes)
        for _ in range(len(nodes)):
            i = min((k for k in range(len(nodes)) if not done[k]), key=lambda k: dist[k], default=None)
            if i is None or dist[i] == float("inf"):
                break
            done[i] = True
            for j in range(len(nodes)):
                if not done[j] and self.clear_seg(nodes[i], nodes[j]):
                    dj = dist[i] + math.dist(nodes[i], nodes[j])
                    if dj < dist[j]:
                        dist[j], nxt[j] = dj, i
        self._geo = (gx, nodes, dist, nxt)       # node indices stay the same for the same zones / 角の番号は不変

    def _ensure(self, goal):
        gx = (float(goal[0]), float(goal[1]))
        if self._geo is None or self._geo[0] != gx:
            self.prepare(goal)
        return gx

    def length(self, goal, p):
        """Horizontal length of the shortest legal path p -> goal (geo_progress). / 合法経路の水平長"""
        gx = self._ensure(goal)
        _g, nodes, dist, _n = self._geo
        q = (float(p[0]), float(p[1]))
        if self.clear_seg(q, gx):
            return math.dist(q, gx)
        h = min((math.dist(q, n) + dist[i] for i, n in enumerate(nodes)
                 if dist[i] < float("inf") and self.clear_seg(q, n)), default=None)
        if h is None:                       # no corner in sight: via the nearest one, never straight
            h = min((math.dist(q, n) + dist[i] for i, n in enumerate(nodes) if dist[i] < float("inf")),
                    default=math.dist(q, gx))
        return h

    def goal_vec(self, goal, p):
        """goal_route (2026-11-24): the goal vector the brain sees, (goal - p, horizontal length).
        Straight line legal: exactly goal - p (normal trips unchanged). Otherwise its horizontal
        part points at the NEXT CORNER of the shortest legal path, with the legal path's length
        (continuous: the corner advances as soon as the following one is in sight, and another
        way round is taken only when it is HYST metres shorter, so GPS noise cannot flip it).
        観測用の目標ベクトル：直線が合法ならそのまま、そうでなければ最短合法経路の次の角の方向に
        経路長を掛けたもの（次の角が見えたら進め、別ルートは 5 m 以上短いときだけ）。"""
        gp = np.asarray(goal, float) - np.asarray(p, float)
        if not self.nofly:
            return gp, float(np.linalg.norm(gp[:2]))
        gx = self._ensure(goal)
        _g, nodes, dist, nxt = self._geo
        q = (float(p[0]), float(p[1]))
        if self.clear_seg(q, gx):
            self.corner = -1
            return gp, float(np.linalg.norm(gp[:2]))
        # a (GPS) position inside a zone is measured from the nearest point of its edge, so the
        # input does not jump when the drone grazes an edge / 区域内の位置は最寄りの辺から測る
        q_in, q = q, self._edge_point(q)
        extra = math.dist(q_in, q)
        cand = {i: extra + math.dist(q, n) + dist[i] for i, n in enumerate(nodes)
                if dist[i] < float("inf") and self.clear_seg(q, n)}
        if not cand:                        # no corner in sight: via the nearest one (as length()) / 最寄りの角へ
            cand = {i: extra + math.dist(q, n) + dist[i] for i, n in enumerate(nodes) if dist[i] < float("inf")}
        if not cand:                        # no legal path at all: straight / 合法経路なし
            return gp, float(np.linalg.norm(gp[:2]))
        best = min(cand, key=cand.get)
        cur = self.corner
        if cur is not None and cur >= 0 and cur != best and cur in cand:
            chain, k = set(), cur
            while k >= 0 and k not in chain:
                chain.add(k)
                k = nxt[k]
            if best not in chain and cand[cur] <= cand[best] + self.HYST:
                best = cur                  # same way round: keep it / 同じ回り方を保つ
        self.corner = best
        h = cand[best]
        tx, ty = self._look_ahead(q, best, nodes, nxt, gx, visible=self.clear_seg(q, nodes[best]))
        q = q_in
        v = np.array([tx - q[0], ty - q[1]])
        nv = float(np.linalg.norm(v))
        if nv < 1e-6:                       # exactly on the corner: aim at the goal / 角の上
            v, nv = np.array([gx[0] - q[0], gx[1] - q[1]]), max(math.dist(q, gx), 1e-6)
        return np.array([v[0] / nv * h, v[1] / nv * h, gp[2]]), h

    def _edge_point(self, q):
        """q, or (inside a zone) the nearest point of that zone's edge. / 区域内なら最寄りの辺の点"""
        for r in self.nofly:
            if r["x0"] < q[0] < r["x1"] and r["y0"] < q[1] < r["y1"]:
                opts = [(q[0] - r["x0"], (r["x0"], q[1])), (r["x1"] - q[0], (r["x1"], q[1])),
                        (q[1] - r["y0"], (q[0], r["y0"])), (r["y1"] - q[1], (q[0], r["y1"]))]
                return min(opts)[1]
        return q

    LOOK = 25.0       # goal_route: aim at the furthest point of the path within 25 m that is in sight / 25 m 先まで

    def _look_ahead(self, q, best, nodes, nxt, gx, visible):
        """The point the goal direction aims at: the corner itself while it is more than LOOK m
        away; closer, the furthest point of the path up to LOOK m (along it) that is in plain
        sight of the true zone edges, so the direction turns gradually round the corner
        instead of swinging as the drone passes it (and never points through a zone).
        目標方向の狙い点：角が LOOK m より遠ければ角、近ければ経路上 LOOK m 以内で見通せる最も
        先の点（角で急に向きが変わらず、区域を通る方向は指さない）。"""
        c = nodes[best]
        d0 = math.dist(q, c)
        if not visible or d0 >= self.LOOK:
            return c
        pts, k = [c], nxt[best]
        while k >= 0 and len(pts) <= len(nodes):
            pts.append(nodes[k])
            k = nxt[k]
        pts.append(gx)
        cand, left = [], self.LOOK - d0
        for a, b in zip(pts[:-1], pts[1:]):
            seg = math.dist(a, b)
            n = int(min(seg, left))
            cand += [(a[0] + (b[0] - a[0]) * t / seg, a[1] + (b[1] - a[1]) * t / seg) for t in range(1, n + 1)]
            left -= seg
            if left <= 0:
                break
        for pt in reversed(cand):
            if not any(self.seg_hits_rect(q, pt, r, 0.0) for r in self.nofly):
                return pt
        return c


class NavEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, map_name="OitaKosen", wind_level=0.0, seed=None, goal_route=False, route_margin=None):
        self.m = load_map(map_name)
        self.H = Heights(map_name)
        self.grid = BuildingGrid(self.m["buildings"], self.m["bounds"])
        self.nofly = nofly_zones(map_name, self.m)        # the CARLA sim's zones / CARLA と同じ区域
        # route_margin (train.py --route-margin, 2026-11-25): GeoRoute corners this far outside the
        # zones (None = 1 m, the old value) / 経路の角の区域からの余白（既定 1 m）
        self.route = GeoRoute(self.nofly, margin=route_margin)
        # goal_route (opt-in, train.py --goal-route): the goal in the observation points at
        # the next corner of the shortest legal path round the no-fly zones (same size and
        # scaling; unchanged when the straight line is legal) / 観測の目標を合法経路の次の角へ
        self.goal_route = bool(goal_route)
        self.zones = self.m["zones"]["pods"]
        self.wind_level = wind_level
        self.rng = np.random.default_rng(seed)
        ang = np.arange(RAYS) * 2 * math.pi / RAYS
        self.ray_dirs = np.stack([np.cos(ang), np.sin(ang)], 1)
        self.ray_d = ray_samples(self.H.c)
        ang8 = np.arange(NOFLY_DIRS) * 2 * math.pi / NOFLY_DIRS
        self.nf_dirs = np.stack([np.cos(ang8), np.sin(ang8)], 1)
        n_obs = 3 + 3 + 3 + 2 + 2 + 3 + RAYS + 8 + NOFLY_DIRS + 4 + 1 + 1
        self.observation_space = gym.spaces.Box(-10.0, 10.0, (n_obs,), np.float32)
        self.action_space = gym.spaces.Box(-1.0, 1.0, (4,), np.float32)
        self.drops = [b for b in self.m["buildings"] if b["deliverable"]]
        self.log = None

    @property
    def route_margin(self):
        return self.route.margin

    @route_margin.setter
    def route_margin(self, m):      # settable through SubprocVecEnv env_method("__setattr__") / 学習側から設定可
        self.route.margin = m

    # -- world queries / 世界の問い合わせ
    def _in_nofly(self, p, grow=0.0):
        return any(r["x0"] - grow <= p[0] <= r["x1"] + grow and r["y0"] - grow <= p[1] <= r["y1"] + grow
                   for r in self.nofly)

    def _zone_of(self, p):
        for k, r in self.zones.items():
            if r["x0"] <= p[0] <= r["x1"] and r["y0"] <= p[1] <= r["y1"]:
                return k
        return None

    def _open_sky(self, p, r):
        """Nothing above 1.5 m within r metres (no canopy overhead). / 上空が開いているか"""
        return open_sky(self.H, p, r)

    def _phi(self, d):
        """Closeness score: rises as d falls, steeply near the drop. / 近さの得点"""
        return -PROG_K * d + NEAR_BONUS * math.exp(-d / NEAR_SCALE)

    def _ranges(self, p, dz=0.0):
        """Free distance along each ray at height p.z + dz. / 各方向の空き距離"""
        X = p[0] + self.ray_dirs[:, 0:1] * self.ray_d[None, :]
        Y = p[1] + self.ray_dirs[:, 1:2] * self.ray_d[None, :]
        hit = self.H.top_at(X, Y) > p[2] + dz
        first = np.where(hit.any(1), hit.argmax(1), len(self.ray_d))
        return np.where(first < len(self.ray_d), self.ray_d[np.minimum(first, len(self.ray_d) - 1)], RANGE)

    # -- progress around no-fly zones (2026-11-18) / 飛行禁止区域を回る距離 (GeoRoute)
    def _dist(self, goal, p):
        """Distance used by the progress reward: straight, or (geo_progress) the
        horizontal shortest path round the no-fly zones, with the height difference.
        報酬用の距離：直線、または飛行禁止区域を回る最短経路（高さの差を含む）。"""
        if not getattr(self, "geo_progress", False) or not self.nofly:
            return float(np.linalg.norm(goal - p))
        return math.hypot(self.route.length(goal, p), float(goal[2] - p[2]))

    def _crosses_nofly(self, a, b):
        """Does the straight line a -> b pass through a no-fly zone? / 直線が飛行禁止区域を通るか"""
        for f in np.linspace(0.05, 0.95, 40):
            if self._in_nofly((a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f)):
                return True
        return False

    def _nofly_dist(self, p):
        """First sample (5-150 m, 30 steps) inside a no-fly zone along each of the 8 directions.
        Vectorised 2026-11-27: the same sample points and the same inclusive tests as the old
        per-point loop over _in_nofly, so the readings are identical (was 44 % of step time).
        8 方向それぞれで飛行禁止区域に入る最初の距離。2026-11-27 にベクトル化（同じ点・同じ判定で
        結果は同一、以前は step 時間の 44 %）。"""
        out = np.full(NOFLY_DIRS, NOFLY_RANGE)
        if not self.nofly:
            return out
        steps = np.linspace(5.0, NOFLY_RANGE, 30)
        X = p[0] + self.nf_dirs[:, 0:1] * steps[None, :]
        Y = p[1] + self.nf_dirs[:, 1:2] * steps[None, :]
        inside = np.zeros(X.shape, bool)
        for r in self.nofly:
            inside |= (r["x0"] <= X) & (X <= r["x1"]) & (r["y0"] <= Y) & (Y <= r["y1"])
        hit = inside.any(1)
        out[hit] = steps[inside.argmax(1)[hit]]
        return out

    # -- episodes / エピソード
    def _pick(self):
        """Take-off spot on a road in a pod zone, a drop in the same zone and
        the meeting point (where the pod waits) on another road of that zone near
        the drop, all clear of no-fly zones and under open sky. Never falls back
        to a made-up trip: if none fits, the distance cap widens a little.
        / 離陸地点・投下点・合流地点（作り物の代替はしない）"""
        keep = self.m["keep"]
        if not hasattr(self, "_zone_nodes"):
            self._zone_nodes = {}
            for i in keep:
                q = np.array(self.m["nodes"][i][:2], float)
                z = self._zone_of(q)
                if z is not None and not self._in_nofly(q, 20.0):
                    self._zone_nodes.setdefault(z, []).append(q)
            self._zone_nodes = {z: np.array(v) for z, v in self._zone_nodes.items()}
        cap = self.max_dist
        # detour_share: this share of trips is picked so the straight line from the
        # take-off to the drop crosses a no-fly zone (the brain must fly round it, as on
        # CARLA's pod 1 routes); 0 = the usual random trips (2026-11-18)
        # この割合の飛行は、離陸点から投下点への直線が飛行禁止区域を横切るように選ぶ（迂回の練習）
        detour = self.rng.random() < float(getattr(self, "detour_share", 0.0))
        for attempt in range(2000):
            if attempt and attempt % 200 == 0:
                cap *= 1.2
            z = list(self._zone_nodes)[int(self.rng.integers(len(self._zone_nodes)))]
            Z = self._zone_nodes[z]
            start = Z[int(self.rng.integers(len(Z)))]
            if not self._open_sky(start, 3.0):
                continue
            r = self.zones[z]
            cand = [b for b in self.drops if r["x0"] <= b["x"] <= r["x1"] and r["y0"] <= b["y"] <= r["y1"]
                    and not self._in_nofly((b["x"], b["y"]), 15.0)
                    and 30.0 < math.dist((b["x"], b["y"]), start) < cap
                    and (not detour or attempt >= 1500 or self._crosses_nofly(start, (b["x"], b["y"])))]
            if not cand:
                continue
            b = cand[int(self.rng.integers(len(cand)))]
            # the drop: just outside the building, on the side facing the start / 建物の手前
            v = start - np.array([b["x"], b["y"]])
            v /= np.linalg.norm(v) + 1e-9
            drop = np.array([b["x"], b["y"]]) + v * (max(b["len"], b["wid"]) / 2.0 + 3.0)
            if not self._open_sky(drop, 2.0) or math.dist(drop, start) < 20.0:
                continue
            d = np.linalg.norm(Z - drop, axis=1)
            near = np.nonzero((d > 30.0) & (d < cap))[0]
            self.rng.shuffle(near)
            for j in near[:25]:
                meet = Z[j]
                if self._open_sky(meet, 3.0):
                    return start.copy(), drop, meet.copy(), z
        raise RuntimeError("no trip found / 経路が見つからない")

    # -- CARLA-style missions (opt-in, 2026-11-30) / CARLA 型の任務（任意）
    # carla_share of the trips are set up like delivery_sim's RLMission: the brain takes over after
    # the scripted vertical climb (clear of everything within CLIMB_R m, + CLIMB_M m), flies to the
    # drop hover point, then to a hover point high over the meeting point, where "arrived" is
    # CARLA's rule (within MEET_R m, MEET_CLEAR m above everything below) and the sim lands it.
    # Half of them are CARLA's own recorded trips (carla_trip_file: trips.jsonl lines from
    # delivery_sim --nav-record; never the benchmark runs), half generated the same way. A world
    # change (which trips are practised), not steering. / 一部の練習を CARLA の任務と同じ形にする
    CLIMB_R, CLIMB_M = 15.0, 6.0
    MEET_R, MEET_CLEAR = 8.0, 3.0

    def _top_near(self, x, y, r):
        xs = x + np.linspace(-r, r, 13)
        ys = y + np.linspace(-r, r, 13)
        X, Y = np.meshgrid(xs, ys)
        return float(np.max(self.H.top_at(X, Y)))

    def _carla_trips(self):
        if not hasattr(self, "_ctrips"):
            self._ctrips = []
            for fp in str(getattr(self, "carla_trip_file", "") or "").split(","):
                if fp and os.path.exists(fp):
                    with open(fp) as f:
                        self._ctrips += [json.loads(l) for l in f if l.strip()]
        return self._ctrips

    def _carla_style(self, start, drop, meet):
        """(start xyz after the scripted climb, drop goal, meet goal) of a CARLA-style trip, from a
        recorded trip (jittered) or from a generated one. / CARLA 型の開始点・投下目標・合流目標"""
        trips = self._carla_trips()
        if trips and self.rng.random() < 0.5:
            t = trips[int(self.rng.integers(len(trips)))]
            j = lambda: self.rng.uniform(-2.0, 2.0)
            # the practice world is in CARLA's own frame (x east, y south), as the trips / 同じ座標系
            sx, sy = t["start"][0] + j(), t["start"][1] + j()
            hx, hy = t["hover"][0], t["hover"][1]
            mx, my, mz = t["meet"][0] + j(), t["meet"][1] + j(), t["meet_z"]
            # the start needs no open sky (the scripted climb clears it, as in CARLA); the drop
            # goal is 7 m over the map's ground there, as the bridge sets it (RLNavFlight)
            # 投下目標は地面から 7 m（ブリッジと同じ）
            drop_goal = np.array([hx, hy, float(self.H.ground_at(hx, hy)) + 7.0])
        else:
            sx, sy = start
            gm = float(self.H.ground_at(meet[0], meet[1]))
            mx, my = meet
            mz = max(self._top_near(mx, my, 15.0) + 10.0, gm + self.rng.uniform(25.0, 45.0))
            gd = float(self.H.ground_at(drop[0], drop[1]))
            drop_goal = np.array([drop[0], drop[1], gd + 7.0])
        g0 = float(self.H.ground_at(sx, sy))
        sz = max(g0 + 2.6 + 5.0, self._top_near(sx, sy, self.CLIMB_R) + self.CLIMB_M)
        return np.array([sx, sy, sz]), drop_goal, np.array([mx, my, mz])

    def _update_goal(self):
        """The goal of the current leg: the drop hover point, then the pod roof.
        No descent profile (2026-11-13: the goal-height cone of 11-11 was a
        hand-written flight rule, against "nothing hardcoded"; the brain
        learns its own climb and descent). / 現在の区間の目標（投下点、次にポッド屋根）。
        降下プロファイルは与えない（11-11 の高度コーンは固定ルールのため削除）。"""
        self.goal = self.drop_goal if self.phase == 0 else self.meet_goal

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        self.max_dist = float(getattr(self, "curriculum_dist", 600.0))
        start, drop, meet, self.zone = self._pick()
        cs = None
        if float(getattr(self, "carla_share", 0.0) or 0.0) > 0.0 and self.rng.random() < float(self.carla_share):
            cs = self._carla_style(start, drop, meet)
        self.carla_mode = cs is not None
        if cs is not None:
            s0, self.drop_goal, self.meet_goal = cs
            self.drone = Drone(list(s0))                                   # after the scripted climb / 垂直離陸後
            g0 = float(self.H.ground_at(s0[0], s0[1]))
            gd = float(self.H.ground_at(self.drop_goal[0], self.drop_goal[1]))
            gm = float(self.H.ground_at(self.meet_goal[0], self.meet_goal[1]))
        else:
            g0 = float(self.H.ground_at(start[0], start[1]))
            self.drone = Drone([start[0], start[1], g0 + 2.6])            # on the pod roof / ポッド屋根
            gd = float(self.H.ground_at(drop[0], drop[1]))
            self.drop_goal = np.array([drop[0], drop[1], gd + 7.0])          # hover to lower the parcel / 投下ホバー
            gm = float(self.H.ground_at(meet[0], meet[1]))
            self.meet_goal = np.array([meet[0], meet[1], gm + PAD_Z])         # land on the pod / ポッドに着陸
        self.g0, self.gd, self.gm = g0, gd, gm
        self.phase = 0                                                     # 0 to the drop, 1 to the pod
        self._update_goal()
        self.wind = Wind(self.rng, level=self.wind_level, grid=self.grid)
        self.n = 0
        self.route.reset()
        self.d_best = self._dist(self.goal, self.drone.p)
        self._d_last = self.d_best
        self.d0 = self.d_best
        self.phi_last = self._phi(self.d_best)
        self.last_act = np.zeros(4)
        self.stats = {"reached": False, "delivered": False, "crash": None, "min_clear": RANGE, "energy": 0.0,
                      "deliver_t": None, "path_m": 0.0, "dact": 0.0,
                      # horizontal distance to each leg's target at its start / end (KPIs) / 区間ごとの距離
                      "leg": [{"start": float(np.linalg.norm(self.drop_goal[:2] - self.drone.p[:2])), "end": None},
                              {"start": None, "end": None}]}
        self.trail = []
        return self._obs(), {}

    def _obs(self):
        p, v, acc, roll, pitch, yaw = self.drone.sensors(self.rng)
        if getattr(self, "goal_route", False):
            gp, dist = self.route.goal_vec(self.goal, p)    # next corner, legal length / 次の角・経路長
        else:
            gp = self.goal - p
            dist = float(np.linalg.norm(gp[:2]))
        g_here = float(self.H.ground_at(p[0], p[1]))
        t_here = float(self.H.top_at(p[0], p[1]))
        rng = self._ranges(self.drone.p)
        rng_low = self._ranges(self.drone.p, -5.0)[::2]
        nfd = self._nofly_dist(self.drone.p)
        o = np.concatenate([
            rot(yaw, gp) / 100.0, rot(yaw, v) / 15.0, rot(yaw, acc) / 10.0,
            [math.sin(roll) / math.sin(MAX_TILT), math.sin(pitch) / math.sin(MAX_TILT)],
            [min(dist, 1000.0) / 1000.0, math.atan2(*rot(yaw, gp)[1::-1]) / math.pi],
            [(p[2] - g_here) / 50.0, (p[2] - t_here) / 20.0, (self.goal[2] - p[2]) / 30.0],
            np.roll(rng, -int(round(yaw / (2 * math.pi / RAYS)))) / RANGE,
            np.roll(rng_low, -int(round(yaw / (2 * math.pi / 8)))) / RANGE,
            np.roll(nfd, -int(round(yaw / (2 * math.pi / NOFLY_DIRS)))) / NOFLY_RANGE,
            self.last_act, [self.drone.battery / 100.0], [float(self.phase)]])
        self._clear = float(min(rng.min(), max(p[2] - t_here, 0.0) + 0.0))
        return np.clip(o, -10, 10).astype(np.float32)

    def step(self, action):
        act = np.asarray(action, float)
        dr = self.drone
        p_before = dr.p[:2].copy()
        agl = max(dr.p[2] - float(self.H.ground_at(dr.p[0], dr.p[1])), 0.5)
        self.wind.step(DT, agl)
        w = self.wind.at(dr.p[0], dr.p[1], agl)
        dr.step(act, w, DT)
        self.n += 1
        self._update_goal()
        obs = self._obs()
        d = self._dist(self.goal, dr.p)
        if getattr(self, "geo_progress", False) and self._in_nofly(dr.p):
            d = getattr(self, "_d_last", d)     # inside a zone: no progress (the step crashes) / 区域内は進捗なし
        self._d_last = d
        r = 0.0
        # closer = more reward, away = the same loss; steeper in the last ~15 m
        # (potential-based). Restored 2026-11-13: the best-so-far reward of 11-11
        # paid nothing while the drone was further than its best, so there was no
        # signal to come back; with no exploration bonus the brain collapsed.
        # 近づくと報酬、離れると同じだけ減る（ポテンシャル型）。11-11 の「最良更新のみ」
        # は後退時に信号が無く、探索ゼロと重なって崩壊したため戻した。
        phi = self._phi(d)
        r += phi - self.phi_last
        self.phi_last = phi
        self.d_best = min(self.d_best, d)
        # circling the target: sideways speed round it within 30 m costs / 目的地の周回にコスト
        hv = self.goal[:2] - dr.p[:2]
        hd = float(np.linalg.norm(hv))
        if hd < 30.0 and hd > 0.5:
            radial = hv / hd
            tang = dr.v[:2] - radial * float(np.dot(dr.v[:2], radial))
            r -= CIRCLE_COST * float(np.linalg.norm(tang)) * (1.0 - hd / 30.0 + 0.3)
        r -= 0.005                                                      # time / 時間
        r -= 0.003 * (dr.thr - 1.0) ** 2 + 0.003 * float(np.sum(np.square(act - self.last_act)))
        if self._clear < 3.0:
            r -= 0.02 * (3.0 - self._clear)                             # too close / 近すぎ
        agl_now = dr.p[2] - float(self.H.ground_at(dr.p[0], dr.p[1]))
        if agl_now > 60.0:
            r -= 0.002 * (agl_now - 60.0)                               # needlessly high / 高すぎ
        r -= 0.02 * max(0.0, float(self.drone.battery_drop))            # battery is a cost / 電池消費
        self.stats["min_clear"] = min(self.stats["min_clear"], self._clear)
        self.stats["path_m"] += float(np.linalg.norm(dr.p[:2] - p_before))
        self.stats["dact"] += float(np.abs(act - self.last_act).sum())
        self.last_act = act
        term = trunc = False
        top = float(self.H.top_at(dr.p[0], dr.p[1]))
        hd_meet = float(np.linalg.norm(self.meet_goal[:2] - dr.p[:2]))
        hd_drop = float(np.linalg.norm(self.drop_goal[:2] - dr.p[:2]))
        tilt_deg = max(abs(dr.roll), abs(dr.pitch)) * 180.0 / math.pi
        # touchdown on the pod roof: within 1.3 m of centre, sinking < 1.5 m/s, drifting < 1.2 m/s, tilt <= 12 deg
        if getattr(self, "carla_mode", False):
            # CARLA's "at the meeting point": close and safely clear of everything below (the sim
            # then lands it) / CARLA の合流判定（近く、下の全てから十分上）
            landed = (self.phase == 1 and hd_meet < self.MEET_R
                      and dr.p[2] > self._top_near(dr.p[0], dr.p[1], 3.0) + self.MEET_CLEAR)
        else:
            landed = (self.phase == 1 and hd_meet < 1.3 and dr.p[2] - self.meet_goal[2] < 0.6
                      and dr.v[2] > -1.5 and float(np.linalg.norm(dr.v[:2])) < 1.2
                      and tilt_deg <= 12.0)
        if landed:
            pass
        elif self.phase == 1 and not getattr(self, "carla_mode", False) and hd_meet < 1.6 \
                and dr.p[2] < self.meet_goal[2] + 0.3:
            self.stats["crash"] = "pod"                                 # hit the pod or hard slammed / ポッドに衝突
        elif dr.p[2] < top + 0.2 and self.n > 10:
            self.stats["crash"] = "obstacle" if top > float(self.H.ground_at(dr.p[0], dr.p[1])) + 0.5 else "ground"
        elif self._in_nofly(dr.p):
            self.stats["crash"] = "nofly"
        elif dr.p[2] - float(self.H.ground_at(dr.p[0], dr.p[1])) > CEILING_AGL:
            self.stats["crash"] = "ceiling"
        elif dr.battery <= 0:
            self.stats["crash"] = "battery"
        if self.stats["crash"] and not term:
            r -= 50.0
            term = True
        elif landed:                                                    # back on the pod / 帰還
            r += 100.0 + 20.0 * dr.battery / 100.0
            term = True
            self.stats["reached"] = True
        elif self.phase == 0 and hd_drop < 2.5 and abs(self.drop_goal[2] - dr.p[2]) < 3.0 \
                and float(np.linalg.norm(dr.v)) < 1.5:
            # parcel lowered: now fly to the meeting point / 投下完了、合流地点へ
            r += 60.0
            self.stats["delivered"], self.stats["deliver_t"] = True, self.n * DT
            self.phase = 1
            self._update_goal()
            self.d_best = self._dist(self.goal, dr.p)
            self._d_last = self.d_best
            self.phi_last = self._phi(self.d_best)                     # new leg, new reference / 新区間の基準
            self.stats["leg"][0]["end"] = hd_drop
            self.stats["leg"][1]["start"] = float(np.linalg.norm(self.meet_goal[:2] - dr.p[:2]))
        elif self.n * DT >= MAX_S:
            # terminal penalty for airborne timeout to prevent "hover out the clock" exploit
            r -= 100.0
            term = True
            self.stats["crash"] = "timeout"
        if self.log is not None and self.n % 2 == 0:
            self.log.append({"t": round(self.n * DT, 2), "p": dr.p.round(2).tolist(), "wind": w.round(2).tolist(),
                             "cmd": np.round(act, 3).tolist(), "clear": round(self._clear, 1),
                             "phase": self.phase})
        info = {}
        if term or trunc:
            info = {"kpi": {"reached": self.stats["reached"], "delivered": self.stats["delivered"],
                            "deliver_t": self.stats["deliver_t"], "crash": self.stats["crash"] or "",
                            "time_s": self.n * DT, "battery_used": 100.0 - dr.battery,
                            "min_clear": self.stats["min_clear"], "start_dist": self.d0,
                            "end_dist": d, "path_m": self.stats["path_m"],
                            "dact_mean": self.stats["dact"] / max(self.n, 1),
                            "leg0_start": self.stats["leg"][0]["start"],
                            "leg0_end": self.stats["leg"][0]["end"] if self.phase == 1 else hd_drop,
                            "leg1_start": self.stats["leg"][1]["start"],
                            "leg1_end": hd_meet if self.phase == 1 else None}}
        return obs, float(r), term, trunc, info


class ScriptedPilot(object):
    """Baseline only (never in control of a trained agent): climb to 45 m above
    ground, fly straight at the drop, descend. No obstacle avoidance.
    比較用の単純な操縦（上昇・直進・降下、回避なし）。"""

    def __init__(self, env):
        self.env = env

    def act(self, obs):
        e = self.env
        d = e.drone
        g = e.goal - d.p
        gnd = float(e.H.ground_at(d.p[0], d.p[1]))
        hd = float(np.linalg.norm(g[:2]))
        tz = gnd + 45.0 if hd > 15 else (e.goal[2] + (0.0 if hd < 0.6 or e.phase == 0 else 4.0))
        vref = np.zeros(3)
        if d.p[2] > gnd + 30 or hd < 15:
            vref[:2] = g[:2] / max(hd, 1e-3) * min(10.0, 0.4 * hd)
        vref[2] = float(np.clip(tz - d.p[2], -0.8 if e.phase == 1 and hd < 3 else -3, 4))
        a = 1.2 * (vref - d.v)
        c, s = math.cos(d.yaw), math.sin(d.yaw)
        ab = (c * a[0] + s * a[1], -s * a[0] + c * a[1])
        k = 9.81 * math.tan(MAX_TILT)
        return np.array([np.clip(-ab[1] / k, -1, 1), np.clip(ab[0] / k, -1, 1), np.clip(a[2] / 9.81, -1, 1), 0.0])

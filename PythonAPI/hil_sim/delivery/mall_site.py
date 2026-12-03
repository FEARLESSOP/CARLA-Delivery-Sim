"""The Mirai Mall for the LastMile hub's Mini Pods (porter bots): shops, indoor routes, the lift.

The map MiraiMall (maps/mall/) is a 3-floor mall on a one-way loop road. The LMH-3 hub parks
in the MINI POD ZONE at the kerb in front of the entrance and sends its porters in with the
shops' restock: through the open automatic doors, along the green robot lanes, by the robot
lift to the shop's floor, to the yellow RESTOCK square just inside the shop (the parcel is
pushed out there), and back the same way. Rule code only (no RL).

Server-free parts (unit-tested in tests/test_mall_site.py):
  MallSite.buildings(Building)  one delivery point per shop (drop = its restock square,
                                curb = the corridor point in front of it)
  MallSite.route(a, b, max_m)   the walkway graph over the floors (ring corridors, shop fronts,
                                lobby, pavement), lift legs tagged on the route points
  Lift                          one car, FIFO: call, doors, board, ride, alight
  MallSite.lift_step(pod, ...)  drives a MiniPod through one lift ride (lmh_rig move "lift")
CARLA parts: attach(world) spawns the props static.prop.malllift{car,door} if installed, and
render_cmds(t) poses them (car height, door leaves sliding open).

Frames: mall_layout.json is in the Blender frame (x east, y north); CARLA is (x, -y, z), yaw
= -heading. All positions this module hands out are CARLA's.

ミライモールでのミニポッド（ポーター）：店舗、屋内経路、エレベーター。ルールベースのみ。
"""
import heapq
import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
HIL = os.path.dirname(HERE)
MAP_NAME = "MiraiMall"
LAYOUT_PATHS = (os.path.join(HIL, "maps", "build", MAP_NAME, "mall_layout.json"),    # a fresh export_mall.py run
                os.path.join(HIL, "maps", "mall", "mall_layout.json"),               # the copy in git / git 内の写し
                os.path.expanduser("~/MallModel/mall_layout.json"))
CAR_BP, DOOR_BP = "static.prop.mallliftcar", "static.prop.mallliftdoor"
ROLE = "mall_lift"

STEP = 1.0                 # walkway node spacing / 経路ノード間隔 (m)
LANDING = 1.1              # lift landing point in front of the door / 乗り場（扉の前）
KERB_Y, PAVE_Y = -6.0, -4.8    # Blender frame: kerb line, pavement walkway (ring.py) / 歩道
PAVE_X = (34.0, 62.0)
ENTRANCE_X = 48.0
LIFT_PENALTY = 18.0        # metres-equivalent per lift ride (waiting) / 乗車のコスト換算
V_LIFT_CAR = 1.0           # car speed m/s / かごの速度
DOOR_S = 1.8               # doors open / close / 扉の開閉時間
V_IN = 0.5                 # pod into / out of the car / かごへの出入り
BOARD_TIMEOUT = 40.0       # a pod that does not board (fault) is skipped / 乗らない場合は飛ばす
HOLD_S = 1.0               # doors stay open after boarding / 乗車後の待ち
KEEP_LEFT = 0.45           # pods drive this far left of the ring lane's centre (pass oncoming) / 左寄り走行
WAIT_SLOTS = 4             # queue spots beside the lift door, along the ROBOT WAIT box / 待機位置の数
WAIT_X0, WAIT_DX, WAIT_DY = -1.6, -1.0, -0.05  # first spot from the landing (Blender x, y), then each next;
                                               # 0.4 m clear of the keep-left lane, 0.1 m off the wall / 待機位置


def _c(p):
    """Blender (x, y[, z]) -> CARLA. / ブレンダー座標 -> CARLA"""
    return (p[0], -p[1]) + (tuple(p[2:3]) if len(p) > 2 else ())


def _wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def find_layout():
    for p in LAYOUT_PATHS:
        if os.path.isfile(p):
            return p
    return None


def is_mall(map_name):
    return (map_name or "").split("/")[-1] == MAP_NAME


class Lift(object):
    """One lift car serving requests first-come first-served. Time-driven: ``update(t)`` may be
    called any number of times per sim step (only the time difference counts).
    1 台のかご（先着順）。時刻で進む状態機械。"""

    def __init__(self, floors, z=None):
        self.floors = sorted(floors)
        self.z = self.floors[0] if z is None else z
        self.door = 0.0
        self.queue, self.cur = [], None
        self.phase, self.ph_t, self.t = "idle", 0.0, None
        self.rides = 0

    def request(self, pod_id, z_from, z_to):
        for r in ([self.cur] if self.cur else []) + self.queue:
            if r["pod"] == pod_id and not r.get("done"):
                return r
        r = {"pod": pod_id, "from": z_from, "to": z_to, "in": False, "out": False, "done": False}
        self.queue.append(r)
        return r

    def cancel(self, pod_id):
        self.queue = [r for r in self.queue if r["pod"] != pod_id]

    def _go(self, phase, t):
        self.phase, self.ph_t = phase, t

    def _move(self, target, dt):
        d = target - self.z
        s = V_LIFT_CAR * dt
        if abs(d) <= s:
            self.z = target
            return True
        self.z += math.copysign(s, d)
        return False

    def update(self, t):
        if self.t is None:
            self.t = t
            return
        dt = t - self.t
        if dt <= 0.0:
            return
        self.t = t
        r, ph, el = self.cur, self.phase, t - self.ph_t
        if ph == "idle":
            if self.queue:
                self.cur = self.queue.pop(0)
                self._go("to_pick", t)
        elif ph == "to_pick":
            if self._move(r["from"], dt):
                self._go("open1", t)
        elif ph in ("open1", "open2"):
            self.door = min(1.0, self.door + dt / DOOR_S)
            if self.door >= 1.0:
                self._go("board" if ph == "open1" else "alight", t)
        elif ph == "board":
            if r["in"] and el >= HOLD_S:
                self._go("close1", t)
            elif not r["in"] and el > BOARD_TIMEOUT:        # never came: skip / 来なければ飛ばす
                r["done"] = True
                self._go("close2", t)
        elif ph in ("close1", "close2"):
            self.door = max(0.0, self.door - dt / DOOR_S)
            if self.door <= 0.0:
                if ph == "close1":
                    self._go("travel", t)
                else:
                    if r is not None:
                        r["done"] = True
                    self.cur = None
                    self._go("idle", t)
        elif ph == "travel":
            if self._move(r["to"], dt):
                self._go("open2", t)
        elif ph == "alight":
            if r["out"] or el > BOARD_TIMEOUT:
                self.rides += 1
                self._go("close2", t)

    def door_at(self, z):
        return self.door if abs(self.z - z) < 0.05 else 0.0

    def state(self):
        return {"z": round(self.z, 2), "door": round(self.door, 2), "phase": self.phase,
                "serving": self.cur["pod"] if self.cur else None, "queue": [r["pod"] for r in self.queue],
                "rides": self.rides}


class MallSite(object):
    def __init__(self, layout_path=None):
        path = layout_path or find_layout()
        if not path:
            raise FileNotFoundError("mall_layout.json not found (maps/mall/export_mall.py writes it)")
        self.path = path
        L = json.load(open(path))
        self.layout = L
        self.floor_names = list(L["floors"].keys())                 # GF, 1F, 2F
        self.floor_z = [float(L["floors"][n]) for n in self.floor_names]
        lift = L["lift"]
        x0, y0, x1, y1 = lift["shaft"]
        self.car_xy = _c(((x0 + x1) / 2.0, (y0 + y1) / 2.0))
        dx, dy = lift["door"][self.floor_names[0]][:2]                 # door + 0.6 (Blender)
        self.door_b = (dx, dy - 0.6)
        self.landing_b = (dx, dy - 0.6 + LANDING)
        self.lift = Lift(self.floor_z)
        self.nodes, self.adj = [], {}
        self.shops = []
        self._build_graph()
        self.world = None
        self.car = None
        self.doors = []
        self._rt = None
        self.attached = False

    # -- graph / 経路グラフ
    def _node(self, x, y, f):
        self.nodes.append((x, y, self.floor_z[f], f))
        self.adj[len(self.nodes) - 1] = []
        return len(self.nodes) - 1

    def _edge(self, a, b, cost=None, lift=False):
        if cost is None:
            pa, pb = self.nodes[a], self.nodes[b]
            cost = math.hypot(pa[0] - pb[0], pa[1] - pb[1])
        self.adj[a].append((b, cost, lift))
        self.adj[b].append((a, cost, lift))

    def _polyline(self, pts, f, closed=False):
        """Nodes every STEP m along a Blender-frame polyline; returns their ids. / 折れ線のノード"""
        ids = []
        seq = list(pts) + ([pts[0]] if closed and pts[0] != pts[-1] else [])
        for (ax, ay), (bx, by) in zip(seq, seq[1:]):
            L = math.hypot(bx - ax, by - ay)
            n = max(1, int(round(L / STEP)))
            for k in range(n):
                x, y = _c((ax + (bx - ax) * k / n, ay + (by - ay) * k / n))
                if ids and math.hypot(self.nodes[ids[-1]][0] - x, self.nodes[ids[-1]][1] - y) < 1e-6:
                    continue
                ids.append(self._node(x, y, f))
        if not closed:
            x, y = _c(seq[-1])
            ids.append(self._node(x, y, f))
        for a, b in zip(ids, ids[1:]):
            self._edge(a, b)
        if closed:
            self._edge(ids[-1], ids[0])
        return ids

    def nearest(self, x, y, f, among=None):
        best, bi = None, None
        for i in (among if among is not None else range(len(self.nodes))):
            n = self.nodes[i]
            if n[3] != f:
                continue
            d = (n[0] - x) ** 2 + (n[1] - y) ** 2
            if best is None or d < best:
                best, bi = d, i
        return bi

    def _build_graph(self):
        L = self.layout
        self.ring = {}
        self.ring_nodes = set()
        for f, fn in enumerate(self.floor_names):
            ring = [tuple(p) for p in L["lanes"][fn][0]]
            if ring[0] == ring[-1]:
                ring = ring[:-1]
            self.ring[f] = self._polyline(ring, f, closed=True)
            self.ring_nodes.update(self.ring[f])
        # lift landings, linked to the ring and to each other / 乗り場
        self.landing = {}
        for f in range(len(self.floor_names)):
            lx, ly = _c(self.landing_b)
            n = self._node(lx, ly, f)
            r = self.nearest(lx, ly - 1.4, f, self.ring[f])               # the ring in front (CARLA y)
            self._edge(n, r)
            self.landing[f] = n
        fl = sorted(self.landing)
        for i in fl:
            for j in fl:
                if j > i:
                    dz = abs(self.floor_z[j] - self.floor_z[i])
                    self._edge(self.landing[i], self.landing[j], LIFT_PENALTY + 2.0 * dz, lift=True)
        # pavement and entrance (GF) / 歩道と入口
        pave = self._polyline([(PAVE_X[0], PAVE_Y), (PAVE_X[1], PAVE_Y)], 0)
        entry = self._polyline([(ENTRANCE_X, PAVE_Y), (ENTRANCE_X, 0.0), (ENTRANCE_X, 3.2), (ENTRANCE_X, 15.0)], 0)
        self._edge(entry[0], self.nearest(*_c((ENTRANCE_X, PAVE_Y)), 0, pave))
        ex, ey = _c((ENTRANCE_X, 15.0))
        self._edge(entry[-1], self.nearest(ex, ey - 2.0, 0, self.ring[0]))
        self.outdoor = set(pave + entry[:2])
        # shops: corridor point -> entrance; restock square inside / 店舗
        for s in L["shops"]:
            f = self.floor_names.index(s["floor"])
            cx, cy = _c(s["corridor_point"])
            ex, ey = _c(s["entrance"])
            c = self._node(cx, cy, f)
            e = self._node(ex, ey, f)
            self._edge(c, self.nearest(cx, cy, f, self.ring[f]))
            self._edge(c, e)
            bx0, by0, bx1, by1 = s["bbox"]
            box = (min(bx0, bx1), min(-by0, -by1), max(bx0, bx1), max(-by0, -by1))
            self.shops.append(dict(s, f=f, node_e=e, node_c=c, box_c=box, drop_c=_c(s["drop_point"]) + (s["z"],),
                                   curb_c=(cx, cy, s["z"])))

    def floor_of(self, z):
        return min(range(len(self.floor_z)), key=lambda f: abs(self.floor_z[f] - z))

    def shop_at(self, x, y, z):
        f = self.floor_of(z)
        for s in self.shops:
            x0, y0, x1, y1 = s["box_c"]
            if s["f"] == f and x0 - 0.05 <= x <= x1 + 0.05 and y0 - 0.05 <= y <= y1 + 0.05:
                return s
        return None

    def _snap(self, p):
        s = self.shop_at(*p[:3])
        if s is not None:
            return s["node_e"]
        f = self.floor_of(p[2] if len(p) > 2 else 0.0)
        return self.nearest(p[0], p[1], f)

    def route(self, a, b, max_m=1e9):
        """Walkway points from near ``a`` to ``b`` (CARLA frame). A point whose 4th element is a
        dict is a lift landing: ride from there to tag["to_z"], come out at tag["exit"].
        経路（4 番目の要素が辞書の点はエレベーター乗り場）。"""
        a = tuple(a) + ((0.0,) if len(a) < 3 else ())
        b = tuple(b) + ((0.0,) if len(b) < 3 else ())
        s, g = self._snap(a), self._snap(b)
        if s is None or g is None:
            return None
        dist, prev, pq = {s: 0.0}, {}, [(0.0, s)]
        while pq:
            d, u = heapq.heappop(pq)
            if u == g:
                break
            if d > dist.get(u, 1e18):
                continue
            for v, w, _ in self.adj[u]:
                nd = d + w
                if nd < dist.get(v, 1e18):
                    dist[v], prev[v] = nd, u
                    heapq.heappush(pq, (nd, v))
        if g not in dist:
            return None
        seq = [g]
        while seq[-1] != s:
            seq.append(prev[seq[-1]])
        seq.reverse()
        land = set(self.landing.values())
        pts = []
        for i, n in enumerate(seq):
            x, y, z, f = self.nodes[n]
            nxt = seq[i + 1] if i + 1 < len(seq) else None
            if nxt is not None and self.nodes[nxt][3] != f:            # a lift leg / 昇降
                X, Y, Z, _ = self.nodes[nxt]
                tag = {"lift": True, "to_z": Z, "exit": (X, Y, Z), "floor_z": z}
                if n in land and pts:              # the pod queues from the ring, not on the landing / 列は脇で
                    p = pts.pop()
                    pts.append((p[0], p[1], p[2], tag))
                else:
                    pts.append((x, y, z, tag))
                continue
            if n in land and i > 0 and self.nodes[seq[i - 1]][3] != f:   # exit landing: lift_step ends there
                continue
            pts.append((x, y, z) + ((None,) if n in self.ring_nodes else ()))
        out, walked = [], 0.0
        for i, p in enumerate(pts):
            if len(p) == 4 and p[3] is None:       # ring point: keep left of the travel direction / 左寄り
                pa = pts[max(i - 1, 0)]
                pb = pts[min(i + 1, len(pts) - 1)]
                dx, dy = pb[0] - pa[0], pb[1] - pa[1]
                n = math.hypot(dx, dy)
                if n > 1e-6:
                    p = (p[0] - dy / n * KEEP_LEFT, p[1] + dx / n * KEEP_LEFT, p[2])
                else:
                    p = p[:3]
            if out and len(out[-1]) < 4:
                walked += math.hypot(p[0] - out[-1][0], p[1] - out[-1][1])
            out.append(p)
        out.append((b[0], b[1], b[2]))
        walked += math.hypot(b[0] - out[-2][0], b[1] - out[-2][1]) if len(out) > 1 else 0.0
        if walked > max_m:
            return None
        return out

    # -- delivery points / 配送先
    def buildings(self, Building, start_id=1):
        return [Building(start_id + k, "%s %s (%s)" % (s["code"], s["name"], s["floor"]), s["drop_c"], s["curb_c"])
                for k, s in enumerate(self.shops)]

    def zone(self):
        """Hub parking pose in the MINI POD ZONE (CARLA x, y, yaw). / ハブの停車位置"""
        return (48.0, 7.75, 0.0)

    @staticmethod
    def in_zone(x, y):
        """The hub (centre) is in the painted MINI POD ZONE box, with 2 m slack along it (CARLA frame).
        ハブがゾーン内か。"""
        return 40.0 <= x <= 56.0 and abs(y - 7.75) < 2.5

    # -- one lift ride for a MiniPod (lmh_rig move "lift") / エレベーター乗車
    def lift_step(self, pod, m, t, dt):
        L = self.lift
        L.update(t)
        tag = m["tag"]
        cx, cy = self.car_xy
        ex, ey, ez = tag["exit"]
        ph = m.get("ph")
        pod.speed = 0.0
        lx, ly = _c(self.landing_b)
        if ph is None:
            m["req"] = L.request(pod.id, tag.get("floor_z", self.floor_z[self.floor_of(pod.z)]), tag["to_z"])
            m["ph"], m["t0"] = "wait", t
            return False
        req = m["req"]
        if req.get("done") and ph in ("wait", "in", "turn"):      # skipped (timeout): call again / 再呼出
            m.pop("ph")
            m.pop("wp", None)
            return False
        if ph == "wait":
            # my place in the queue for this floor: spot 0 nearest the door, moving up as it empties
            # この階の待ち順：0 番が扉に最も近く、空けば前へ詰める
            fz = req["from"]
            line = [r for r in ([L.cur] if L.cur is not None and not L.cur["in"] else []) + L.queue
                    if abs(r["from"] - fz) < 0.1]
            k = min(next((i for i, r in enumerate(line) if r is req), 0), WAIT_SLOTS - 1)
            sx, sy = _c((self.landing_b[0] + WAIT_X0 + WAIT_DX * k, self.landing_b[1] + WAIT_DY))
            # along the corridor to the spot's x first, then straight in: never across another
            # pod's spot / まず通路沿いに横へ、それから待機位置へ（他の待機位置を横切らない）
            if m.get("slot") != k:
                m["slot"] = k
                m["to_slot"] = ([(sx, pod.y)] if abs(pod.y - sy) > 0.1 and abs(pod.x - sx) > 0.1 else []) + [(sx, sy)]
            while m["to_slot"] and self._drive(pod, m["to_slot"][0], dt):
                m["to_slot"].pop(0)
            if not m["to_slot"]:
                pod._spin(dt, math.degrees(math.atan2(cy - pod.y, cx - pod.x)))
            if L.cur is req and L.phase == "board":
                m["ph"], m["wp"] = "in", [(lx, ly), (cx, cy)]
        elif ph == "in":
            pod.in_lift = True
            if self._drive(pod, m["wp"][0], dt):
                m["wp"].pop(0)
                if not m["wp"]:
                    m["ph"] = "turn"
        elif ph == "turn":
            if pod._spin(dt, math.degrees(math.atan2(ey - cy, ex - cx))):
                req["in"] = True
                m["ph"] = "ride"
        elif ph == "ride":
            pod.z = L.z
            if L.cur is req and L.phase == "alight":
                m["ph"] = "out"
        elif ph == "out":
            pod.z = ez
            if self._drive(pod, (ex, ey), dt):
                req["out"] = True
                pod.in_lift = False
                return True
        return False

    @staticmethod
    def _drive(pod, to, dt):
        d = math.hypot(to[0] - pod.x, to[1] - pod.y)
        if d < 0.02:
            pod.x, pod.y = to
            return True
        head = math.degrees(math.atan2(to[1] - pod.y, to[0] - pod.x))
        if abs(_wrap(head - pod.yaw)) > 20.0:
            pod._spin(dt, head)
            return False
        s = min(V_IN * dt, d)
        pod.speed = V_IN
        pod.yaw = head
        pod._move_by(s, head)
        return s >= d - 1e-6

    # -- CARLA props / プロップ
    def attach(self, world):
        """Spawn the lift car and the landing door leaves if MallProps is installed."""
        import carla
        self.world = world
        lib = world.get_blueprint_library()
        if not (lib.filter(CAR_BP) and lib.filter(DOOR_BP)):
            print("[mall] lift props not installed (maps/mall/import_mall.sh): the pods ride an invisible car "
                  "/ エレベーターのプロップ未導入", flush=True)
            return False
        for a in world.get_actors().filter("static.prop.malllift*"):
            a.destroy()

        def spawn(bp_id, tf):
            bp = lib.find(bp_id)
            if bp.has_attribute("role_name"):
                bp.set_attribute("role_name", ROLE)
            a = world.try_spawn_actor(bp, tf)
            if a is not None:
                a.set_simulate_physics(False)
            return a
        self.car = spawn(CAR_BP, carla.Transform(carla.Location(self.car_xy[0], self.car_xy[1], self.lift.z)))
        self.doors = []
        for z in self.floor_z:
            for side in (-1, 1):
                self.doors.append((z, side, spawn(DOOR_BP, self._door_tf(z, side, 0.0))))
        self.attached = self.car is not None
        print("[mall] lift car and %d door leaves placed / エレベーター配置" % sum(1 for d in self.doors if d[2]), flush=True)
        return self.attached

    def _door_tf(self, z, side, opening):
        import carla
        x = self.door_b[0] + side * (0.3 + 0.6 * opening)
        y = -(self.door_b[1] - 0.02)
        return carla.Transform(carla.Location(x, y, z))

    def render_cmds(self, t, cmds):
        """ApplyTransform commands for the car and the doors (once per sim time). / 姿勢コマンド"""
        if self._rt == t:
            return
        self._rt = t
        L = self.lift
        L.update(t)                          # every sim step: doors close after the last pod / 毎ステップ進める
        if not self.attached:
            return
        import carla
        cmds.append(carla.command.ApplyTransform(
            self.car.id, carla.Transform(carla.Location(self.car_xy[0], self.car_xy[1], L.z))))
        for z, side, a in self.doors:
            if a is not None:
                cmds.append(carla.command.ApplyTransform(a.id, self._door_tf(z, side, L.door_at(z))))

    def destroy(self):
        for a in [self.car] + [d[2] for d in self.doors]:
            if a is not None:
                try:
                    a.destroy()
                except RuntimeError:
                    pass
        self.car, self.doors, self.attached = None, [], False

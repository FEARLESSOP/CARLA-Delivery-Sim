"""Playable delivery: the player's pod and drone inside delivery_sim (docs/PLAYER_PROTOCOL.md).

``play_delivery.py`` (the player's window) sends small JSON input packets over UDP to
127.0.0.1:PLAYER_PORT; ``delivery_sim.py --player-pod N`` reads them here:

  - ``PlayerInput``: non-blocking UDP listener. Keeps the latest packet; after
    ``STALE_S`` without one the input is neutral (pod: full brake; drone: hover).
    The buttons are press counters; an increase is one edge (``launch``, ``drop``,
    ``leave``), so a lost datagram never loses a press.
  - ``PlayerMission``: the drone flown with Mode-2 sticks. Same interface as
    drone.Mission / rl_bridge.RLMission, so backends.DroneUnit flies it like any
    other flight (wind drift, battery, crash checks, tilt). Body-frame velocity
    control smoothed with drone._ramp_step's acceleration limits; the drop is
    accepted only near the drop point; it snaps onto the pod's deck when it comes
    down slowly right over it.
  - ``PlayerPod``: the van side: drives the pod from the input, parks it, gates the
    launch / locker / leave steps on the player's buttons, plans the guide route
    and builds the ``player`` block of state.json.

No carla import at module level (tests/test_player_delivery.py runs without it).

プレイ可能な配送モード：プレイヤーのポッドとドローン。ウィンドウ（play_delivery.py）が
UDP で入力を送り、ここで受け取る。PlayerInput（最新パケット・0.5 秒で無入力扱い・ボタンは
押下カウンタ）、PlayerMission（モード 2 のスティックで飛ぶドローン。AI 機と同じ飛行インター
フェース）、PlayerPod（ポッドの運転・駐車・ボタン待ち・案内経路・state.json の player）。
"""

import json
import math
import socket
import time

from delivery.drone import A_HORIZ, A_VERT, TAKEOFF, CRUISE, ASCEND, DROP, DONE
from delivery.drone_motion import YAW_ACC_MAX, wrap180

PLAYER_PORT = 47800
STALE_S = 0.5            # input older than this: neutral / これより古い入力は無入力扱い
# parking / 駐車
PARK_RADIUS = 5.0        # m from the stop / 停車地からの距離
PARK_SPEED = 0.5         # m/s
PARK_BRAKE_S = 1.0       # brake held this long parks the pod / この時間ブレーキで駐車
# the drone / ドローン
H_MAX = 12.0             # m/s horizontal (body frame) / 水平速度
V_MAX = 3.0              # m/s vertical / 鉛直速度
YAW_RATE = 90.0          # deg/s
TAKEOFF_M = 3.0          # automatic climb off the deck / デッキからの自動上昇
CEILING_M = 120.0        # above the launch deck / 発進デッキからの上限高度
DROP_RADIUS = 4.0        # m horizontally from the drop point / 投下地点からの水平距離
DROP_ABOVE = 15.0        # m above the drop point / 投下地点からの高さ
LAND_RADIUS = 1.5        # m horizontally from the deck / デッキからの水平距離
LAND_ABOVE = 2.0         # m above the deck / デッキからの高さ
LAND_SPEED = 1.5         # m/s: slower than this snaps onto the deck / これより遅ければ着地
LAND_HINT_M = 10.0       # "land" instead of "fly_to_pod" within this / この距離で「着陸」表示
MESSAGE_S = 4.0          # a message stays this long / メッセージの表示時間
# the guide / 案内経路
ROUTE_STEP_M = 2.0
ROUTE_AHEAD_M = 300.0
OFF_ROUTE_M = 15.0       # further off: plan again / これ以上外れたら再計画
REPLAN_S = 2.0

AXES = ("throttle", "brake", "steer", "climb", "yaw", "fwd", "right")
BUTTONS = ("launch", "drop", "leave")
POD_NEUTRAL = {"throttle": 0.0, "brake": 1.0, "steer": 0.0, "reverse": False}
DRONE_NEUTRAL = {"climb": 0.0, "yaw": 0.0, "fwd": 0.0, "right": 0.0}
STOP_KIND = {"drone": "drone", "face_to_face": "locker", "charge": "charge"}


def _num(v, lo, hi):
    try:
        v = float(v)
    except (TypeError, ValueError):
        return 0.0
    if v != v or v in (float("inf"), float("-inf")):
        return 0.0
    return lo if v < lo else hi if v > hi else v


def _clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def dist2d(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def resample(pts, step=ROUTE_STEP_M):
    """Points every ``step`` metres along the polyline ``pts`` (first and last kept).
    折れ線に沿って ``step`` m ごとの点。"""
    pts = [tuple(float(c) for c in p) for p in pts]
    if len(pts) < 2:
        return pts
    out, carry = [pts[0]], 0.0
    for a, b in zip(pts[:-1], pts[1:]):
        seg = math.sqrt(sum((b[i] - a[i]) ** 2 for i in range(3)))
        if seg < 1e-9:
            continue
        s = step - carry
        while s <= seg + 1e-9:
            u = s / seg
            out.append(tuple(a[i] + (b[i] - a[i]) * u for i in range(3)))
            s += step
        carry = seg - (s - step)
    if dist2d(out[-1], pts[-1]) > 1e-6 or abs(out[-1][2] - pts[-1][2]) > 1e-6:
        out.append(pts[-1])
    return out


class PlayerInput(object):
    """The player's latest input packet (UDP, non-blocking). / プレイヤーの最新入力。"""

    def __init__(self, port=PLAYER_PORT, host="127.0.0.1", clock=time.monotonic, bind=True):
        self.clock = clock
        self.port = port
        self.sock = None
        self.last = dict(POD_NEUTRAL, **DRONE_NEUTRAL)
        self.t_last = None
        self.base = {b: None for b in BUTTONS}
        self.pending = set()
        self.packets = 0
        if bind:
            try:
                s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                s.setblocking(False)
                s.bind((host, port))
                self.sock, self.port = s, s.getsockname()[1]
            except OSError as e:
                print("[player] cannot listen on UDP %s:%s (%s): the pod stays braked "
                      "/ 入力ポートを開けません（ポッドは停止のまま）" % (host, port, e), flush=True)

    def poll(self):
        """Read every waiting datagram (latest wins). / 届いたパケットをすべて読む。"""
        if self.sock is None:
            return
        while True:
            try:
                data = self.sock.recvfrom(65536)[0]
            except (BlockingIOError, InterruptedError):
                return
            except OSError:
                return
            try:
                pkt = json.loads(data.decode("utf-8"))
            except (ValueError, UnicodeDecodeError):
                continue
            if isinstance(pkt, dict):
                self.feed(pkt)

    def feed(self, pkt, now=None):
        """Take one packet (dict). / パケット 1 つを取り込む。"""
        now = self.clock() if now is None else now
        for k in AXES:
            lo = 0.0 if k in ("throttle", "brake") else -1.0
            self.last[k] = _num(pkt.get(k, 0.0), lo, 1.0)
        self.last["reverse"] = bool(pkt.get("reverse", False))
        for b in BUTTONS:
            try:
                n = int(pkt.get(b + "_n", 0))
            except (TypeError, ValueError):
                continue
            base = self.base[b]
            if base is not None and n > base:
                self.pending.add(b)          # one press (or several lost ones) / 押下
            self.base[b] = n                 # first packet / window restart: new baseline / 基準
        self.t_last = now
        self.packets += 1

    def fresh(self):
        return self.t_last is not None and self.clock() - self.t_last <= STALE_S

    def pod(self):
        if not self.fresh():
            return dict(POD_NEUTRAL)
        return {k: self.last[k] for k in POD_NEUTRAL}

    def drone(self):
        if not self.fresh():
            return dict(DRONE_NEUTRAL)
        return {k: self.last[k] for k in DRONE_NEUTRAL}

    def take(self, name):
        """True once per press of button ``name``. / ボタン押下を 1 回分消費。"""
        if name in self.pending:
            self.pending.discard(name)
            return True
        return False

    def clear_edges(self):
        self.pending.clear()

    def close(self):
        if self.sock is not None:
            self.sock.close()
            self.sock = None


class PlayerMission(object):
    """One delivery flight flown by the player (Mode 2). Interface of drone.Mission /
    rl_bridge.RLMission; DroneUnit adds wind drift (``drift``), drains the battery
    and checks for crashes (empty battery, collisions) as for every flight.
    プレイヤーが操縦する配達飛行。風・電池・墜落判定は DroneUnit が他の飛行と同様に行う。"""
    is_player = True

    def __init__(self, start, drop, deck_fn, inp, yaw=0.0, hover_s=4.0):
        self.pos = tuple(float(c) for c in start)
        self.start = self.pos
        self.drop_point = tuple(float(c) for c in drop)
        self.drops = [self.drop_point]
        self.deck_fn = deck_fn
        self.inp = inp
        self.yaw = wrap180(float(yaw))
        self.yaw_rate = 0.0
        self.v = [0.0, 0.0, 0.0]
        self.hover_s = hover_s
        self.state = TAKEOFF
        self.has_parcel = True
        self.target_i = 0
        self._timer = 0.0
        self.distance = 0.0
        self.hold_s = 0.0
        self.drift = (0.0, 0.0)          # set by DroneUnit each tick / DroneUnit が毎 tick 設定
        self.message, self.message_age = "", 0.0

    # -- the RLMission interface / 共通インターフェース
    @property
    def done(self):
        return self.state == DONE

    @property
    def loaded(self):
        return self.has_parcel

    @property
    def holding(self):
        return False                     # the player decides when to land / 着陸はプレイヤー次第

    def clear(self, land_fn):
        """Landing clearance: not needed, the player lands. / 着陸許可（不要）。"""

    def heading(self):
        return self.yaw

    # -- helpers / 補助
    def actual(self):
        """Where the drone really is (the wind's drift included). / 風の流され込みの位置。"""
        return (self.pos[0] + self.drift[0], self.pos[1] + self.drift[1], self.pos[2])

    def speed(self):
        return math.sqrt(sum(c * c for c in self.v))

    def say(self, text):
        self.message, self.message_age = text, 0.0

    def drop_window(self):
        """(inside the drop window, metres sideways, metres above). / 投下可能範囲か。"""
        p, d = self.actual(), self.drop_point
        horiz, above = dist2d(p, d), p[2] - d[2]
        return horiz <= DROP_RADIUS and 0.0 < above < DROP_ABOVE, horiz, above

    def _try_drop(self):
        if not self.has_parcel:
            self.say("No parcel on board / 荷物を積んでいません")
            return
        ok, horiz, above = self.drop_window()
        if not ok:
            if horiz > DROP_RADIUS:
                self.say("Too far from the drop point: %.1f m (need <= %.0f m) / 投下地点から遠すぎます"
                         % (horiz, DROP_RADIUS))
            else:
                self.say("Too high over the drop point: %.1f m (need < %.0f m) / 投下地点の上空で高すぎます"
                         % (above, DROP_ABOVE))
            return
        p = self.actual()
        self.drops[0] = (p[0], p[1], self.drop_point[2])   # the parcel lands under the drone / 機体の真下
        self.state, self._timer = DROP, self.hover_s
        self.say("Lowering the parcel... / 荷物を降ろしています")

    def _ramp(self, want, dt):
        """Velocity towards ``want`` with drone._ramp_step's limits: A_HORIZ / A_VERT when
        speeding up, twice that when braking or turning. / 加速度制限つきで目標速度へ。"""
        vx, vy, vz = self.v
        dvx, dvy = want[0] - vx, want[1] - vy
        a = A_HORIZ if math.hypot(want[0], want[1]) > math.hypot(vx, vy) else 2.0 * A_HORIZ
        n, lim = math.hypot(dvx, dvy), a * dt
        if n > lim:
            dvx, dvy = dvx / n * lim, dvy / n * lim
        av = A_VERT if abs(want[2]) > abs(vz) else 2.0 * A_VERT
        dvz = _clamp(want[2] - vz, -av * dt, av * dt)
        self.v = [vx + dvx, vy + dvy, vz + dvz]

    def update(self, dt):
        events = []
        if self.state == DONE or dt <= 0.0:
            return events
        self.message_age += dt
        if self.state == DROP:
            self._timer -= dt
            if self._timer <= 0.0:
                self.has_parcel = False
                self.state = CRUISE
                events.append(("delivered", 0))
                self.say("Parcel delivered: fly back to the pod / 配達完了：ポッドへ戻ってください")
        elif self.state != TAKEOFF and self.inp is not None and self.inp.take("drop"):
            self._try_drop()
        ywant = 0.0
        if self.state == TAKEOFF:
            # automatic climb clear of the pod, braking for the top / 自動上昇
            left = self.start[2] + TAKEOFF_M - self.pos[2]
            want = (0.0, 0.0, min(V_MAX, math.sqrt(2.0 * A_VERT * max(left, 0.0))))
        elif self.state == DROP:
            want = (0.0, 0.0, 0.0)       # hovers while the winch lowers it / 降ろす間はホバリング
        else:
            c = self.inp.drone() if self.inp is not None else dict(DRONE_NEUTRAL)
            y = math.radians(self.yaw)
            f, r = c["fwd"] * H_MAX, c["right"] * H_MAX
            # CARLA: forward (cos, sin), right (-sin, cos) / 前方と右方向
            want = (f * math.cos(y) - r * math.sin(y), f * math.sin(y) + r * math.cos(y),
                    c["climb"] * V_MAX)
            ywant = c["yaw"] * YAW_RATE
        self._ramp(want, dt)
        self.yaw_rate += _clamp(ywant - self.yaw_rate, -YAW_ACC_MAX * dt, YAW_ACC_MAX * dt)
        self.yaw = wrap180(self.yaw + self.yaw_rate * dt)
        new = [self.pos[i] + self.v[i] * dt for i in range(3)]
        top = self.start[2] + CEILING_M
        if new[2] > top:
            new[2], self.v[2] = top, min(self.v[2], 0.0)
        self.distance += math.sqrt(sum((new[i] - self.pos[i]) ** 2 for i in range(3)))
        self.pos = tuple(new)
        if self.state == TAKEOFF:
            if self.pos[2] >= self.start[2] + TAKEOFF_M - 0.05:
                self.state = CRUISE
                self.say("Your drone: fly to the parcel icon / 操縦開始：荷物アイコンへ")
            return events
        if self.state != DROP:
            self.state = ASCEND if self.v[2] > 0.5 else CRUISE
            deck = self.deck_fn()
            p = self.actual()
            dz = p[2] - deck[2]
            if dist2d(p, deck) <= LAND_RADIUS and -0.3 <= dz < LAND_ABOVE and self.speed() <= LAND_SPEED:
                # snaps onto the deck / デッキに着地
                self.pos = (deck[0] - self.drift[0], deck[1] - self.drift[1], deck[2])
                self.v = [0.0, 0.0, 0.0]
                self.state = DONE
                events.append(("landed", None))
        return events


class PlayerPod(object):
    """The van side of the player's pod (delivery_sim.Van with ``player`` set).
    プレイヤーのポッドの車両側（運転・駐車・ボタン待ち・案内・状態）。"""

    def __init__(self, inp, grp=None, log=None):
        self.inp, self.grp = inp, grp
        self.drone = None            # the DroneUnit the player flies now / 操縦中の機体
        self.order = None
        self.awaiting = None         # "launch" / "locker" / "leave" this tick / ボタン待ち
        self.leave_ok = False
        self.route, self.route_i = [], 0
        self._stop = None
        self._plan_t = -1e9
        self._brake_t = 0.0
        self.message, self._msg_t = "", -1e9
        self._t = 0.0

    def say(self, t, text):
        self.message, self._msg_t = text, t

    # -- every tick, before Van.step's work / 毎 tick（Van.step の前）
    def tick(self, van, t, dt):
        self._t = t
        self.inp.poll()
        self.awaiting = None
        if van.state != "jacks_up":
            self.leave_ok = False
        stop = van.stops[0] if van.stops else None
        if stop is None:
            self.route, self.route_i, self._stop = [], 0, None
        elif stop is not self._stop:
            self._stop = stop
            self.plan(van, t)
        elif van.state == "driving":
            self._progress(van, t)

    def plan(self, van, t):
        """Guide route to the stop (SafeRoutePlanner.trace_route), every 2 m.
        停車地までの案内経路（2 m 間隔）。"""
        self._plan_t = t
        here = van.car.get_location()
        goal = tuple(self._stop.location)
        pts = []
        if self.grp is not None:
            try:
                import carla
                tr = self.grp.trace_route(here, carla.Location(*goal))
                pts = [(w.transform.location.x, w.transform.location.y, w.transform.location.z)
                       for w, _ in tr]
            except Exception as e:      # never stop the sim for the guide / 案内で止めない
                print("[player] route: %s / 経路計画に失敗" % e, flush=True)
        start = (here.x, here.y, here.z)
        if goal[2] == 0.0 and pts:
            goal = (goal[0], goal[1], pts[-1][2])      # 2-D stop spot: road height / 道路の高さ
        self.route = resample([start] + pts + [goal], ROUTE_STEP_M)
        self.route_i = 0

    def _progress(self, van, t):
        if not self.route:
            return
        p = van.car_pos()
        lo, hi = self.route_i, min(len(self.route), self.route_i + 60)
        best = min(range(lo, hi), key=lambda i: dist2d(p, self.route[i]))
        self.route_i = best
        if dist2d(p, self.route[best]) > OFF_ROUTE_M and t - self._plan_t > REPLAN_S:
            self.plan(van, t)                       # wrong turn: plan again / 道を外れた：再計画

    def route_ahead(self):
        n = int(ROUTE_AHEAD_M / ROUTE_STEP_M) + 1
        return self.route[self.route_i:self.route_i + n]

    # -- driving / 運転
    # Player steering like a real 4.5 m pod (2026-11-26): the LastMile blueprint keeps
    # CARLA's default 70 deg front-wheel lock (turning radius ~1 m: it pivoted almost on the
    # spot and the gamepad snapped to full lock, so the pod slid sideways into kerbs and
    # wedged itself). Wheel angle limited to STEER_LOCK_DEG at walking pace, falling to
    # STEER_FAST_DEG at STEER_FAST_KMH, and full lock takes STEER_RAMP_S.
    # プレイヤーのハンドルを実車並みに（既定の 70° は旋回半径約 1 m で縁石に突っ込んでいた）。
    STEER_LOCK_DEG, STEER_FAST_DEG, STEER_FAST_KMH, STEER_RAMP_S = 32.0, 10.0, 50.0, 0.5

    def steer_filter(self, cmd, speed, dt, van=None):
        """Stick / keys -1..1 -> VehicleControl.steer: speed-dependent lock and a
        rate limit. スティック -> 速度に応じた最大舵角と操舵速度の制限。"""
        max_deg = 70.0
        try:
            wheels = van.car.get_physics_control().wheels if van is not None else []
            max_deg = max((w.max_steer_angle for w in wheels), default=70.0) or 70.0
        except Exception:
            pass
        kmh = speed * 3.6
        a = min(1.0, kmh / self.STEER_FAST_KMH)
        lock = self.STEER_LOCK_DEG + (self.STEER_FAST_DEG - self.STEER_LOCK_DEG) * a
        target = max(-1.0, min(1.0, float(cmd))) * min(1.0, lock / max_deg)
        prev = getattr(self, "_steer", 0.0)
        step = (self.STEER_LOCK_DEG / max_deg) * max(dt, 0.0) / self.STEER_RAMP_S
        self._steer = prev + max(-step, min(step, target - prev))
        return self._steer

    def drive(self, van, t, dt):
        """Apply the player's pedals and steering; True once parked at the stop
        (within PARK_RADIUS, slower than PARK_SPEED, brake held PARK_BRAKE_S).
        プレイヤーの操作を適用。停車地で停止しブレーキを保持したら True。"""
        import carla
        c = self.inp.pod()
        # Never drive with the stabiliser jacks out: the sim starts parked vans with
        # them down and an AI van raises them in its JACKS_UP stage, which the player
        # pod skips when it is first given an order. Driven with the jacks down it
        # dragged and wedged itself at an angle (2026-11-24). Retract at once.
        # ジャッキを出したまま走らない（最初の注文時に上げる段階が無かった）。
        pod = getattr(van, "pod", None)
        mech = getattr(pod, "mech", None)
        if mech is not None and getattr(mech, "jacks", 0.0) > 0.0:
            pod.pose(jacks=0.0)
        v0 = van.car.get_velocity()
        steer = self.steer_filter(c["steer"], math.sqrt(v0.x * v0.x + v0.y * v0.y), dt, van)
        van.car.apply_control(carla.VehicleControl(
            throttle=c["throttle"], brake=c["brake"], steer=steer,
            reverse=bool(c["reverse"]), hand_brake=False))
        s = van.stops[0]
        dist = dist2d(van.car_pos(), s.location)
        v = van.car.get_velocity()
        speed = math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)
        if dist <= PARK_RADIUS and speed < PARK_SPEED and c["brake"] >= 0.5 and self.inp.fresh():
            self._brake_t += dt
        else:
            self._brake_t = 0.0
        if self._brake_t < PARK_BRAKE_S:
            return False
        self._brake_t = 0.0
        self.inp.clear_edges()
        van.log(t, "player_park", batch=s.batch, pos=van.car_pos(),
                detail="the player parked at the %s stop, %.1f m off" % (s.kind, dist))
        return True

    # -- the gates / ボタン待ち
    def want_launch(self, van):
        self.awaiting = "launch"
        return self.inp.take("launch")

    def want_locker(self, van):
        self.awaiting = "locker"
        return self.inp.take("launch")

    def leave(self, van, t):
        """At the end of a stop: True when the player says go (leave or throttle).
        停車地の作業後、出発の合図（leave かアクセル）で True。"""
        self.awaiting = "leave"
        c = self.inp.pod()
        if self.inp.take("leave") or (self.inp.fresh() and c["throttle"] > 0.3):
            self.leave_ok = True
            self.inp.clear_edges()
            van.log(t, "player_leave", pos=van.car_pos(), detail="the player leaves the stop")
            return True
        return False

    # -- the drone / ドローン
    def mission(self, van, unit, order, hover):
        """A PlayerMission for ``unit`` carrying ``order`` (drop over ``hover``)."""
        if getattr(van, "lmp", False) and van.pod is not None:
            deck_fn = lambda: van._world(van.pod.pad)       # the raised lift / 上げたリフト
        else:
            deck_fn = van.roof
        m = PlayerMission(van.unit_pos(unit), (hover[0], hover[1], order.drop[2]), deck_fn, self.inp,
                          yaw=van.car.get_transform().rotation.yaw, hover_s=getattr(unit, "hover_s", 4.0))
        self.drone, self.order = unit, order
        self.inp.clear_edges()
        return m

    def on_drone_event(self, van, t, unit, kind, data):
        """The player's drone landed or crashed: control back to the pod.
        プレイヤーの機体が着陸・墜落：操作をポッドへ戻す。"""
        if unit is not self.drone or kind not in ("trip_done", "crashed"):
            return
        self.drone = None
        self.inp.clear_edges()
        job = getattr(van, "_job", None)
        if job is not None and job.get("kind") == "hub":
            job["phase"] = "receive"     # stow the drone / lower the lift, then the next / 格納して次へ
        if kind == "crashed":
            self.say(t, "Drone crashed (%s) / ドローンが墜落しました" % data)
            return
        if data is not None and data in van.pending:
            # landed with the parcel: it is loaded and flown again / 荷物を持ち帰った：再度配達
            if getattr(van, "lmp", False):
                van.launched.discard(data.id)
            elif data not in van.drone_queue:
                van.drone_queue.insert(0, data)
            van.log(t, "player_abort", data, pos=van.car_pos(),
                    detail="the player landed with order #%d: it goes again" % data.id)
            self.say(t, "Parcel brought back: it will be flown again / 荷物を持ち帰りました（再配達）")
        else:
            self.say(t, "Drone home / ドローン帰還")
        if not getattr(van, "lmp", False):
            unit.dock_into(van)          # props back on the van / 機体を車に戻す

    def _next_order(self, van):
        if self.drone is not None and self.drone.order is not None:
            return self.drone.order
        if getattr(van, "lmp", False):
            if getattr(van, "loaded", None):
                return van.loaded[1]
            s = van.stops[0] if van.stops else None
            left = van.hub_orders(s) if s is not None and s.kind == "drone" else []
            return left[0] if left else None
        q = getattr(van, "drone_queue", None)
        return q[0] if q else None

    # -- state.json / 状態
    def state(self, van, t):
        """The ``player`` block of state.json (docs/PLAYER_PROTOCOL.md). / state.json の player。"""
        r = lambda v: round(float(v), 2)
        pt = lambda p: None if p is None else [r(p[0]), r(p[1]), r(p[2])]
        st = van.state
        s = van.stops[0] if van.stops else None
        car = van.car_pos()
        vel = van.car.get_velocity()
        speed = math.sqrt(vel.x * vel.x + vel.y * vel.y + vel.z * vel.z)
        u = self.drone if self.drone is not None and getattr(self.drone, "flight", None) is not None else None
        f = u.flight if u is not None else None
        drone_stop = s is not None and s.kind == "drone"
        lmp = getattr(van, "lmp", False) and van.pod is not None
        deck = None
        if u is not None or (drone_stop and st in ("lmp_drone", "drone_out")):
            deck = van._world(van.pod.pad) if lmp else van.roof()
        drop = None
        order = self._next_order(van) if (u is not None or drone_stop) else None
        if order is not None:
            if f is not None and getattr(f, "is_player", False):
                drop = f.drop_point
            else:
                try:
                    hover = van.trip_plan(order)[0]
                except Exception:
                    hover = None
                if hover is not None:
                    drop = (hover[0], hover[1], order.drop[2])
        message = self.message if t - self._msg_t < MESSAGE_S else ""
        hint = None
        if u is not None:
            stage = "drone_out"
            if f.loaded:
                if f.state != DROP:
                    hint = "press_drop" if getattr(f, "drop_window", lambda: (False,))()[0] else "fly_to_drop"
            else:
                hint = "land" if deck is not None and dist2d(u.pos, deck) <= LAND_HINT_M else "fly_to_pod"
            if getattr(f, "message", "") and getattr(f, "message_age", 1e9) < MESSAGE_S:
                message = f.message
        elif st in ("idle", "waiting_charger", "queued", "stranded"):
            stage, hint = "idle", "wait_order"
            if st == "stranded":
                message = message or "Pod battery empty: waiting for the tow / 電池切れ：牽引待ち"
        elif st == "driving":
            near = s is not None and dist2d(car, s.location) <= PARK_RADIUS
            stage, hint = ("at_stop", "hold_brake") if near else ("driving", "drive")
        elif st in ("lmp_drone", "drone_out"):
            stage, hint = "parked", ("press_launch" if self.awaiting == "launch" else None)
            drones = getattr(getattr(van, "sky", None), "drones", None)
            if hint is None and getattr(drones, "grounded", False):
                message = message or "Launch held: %s / 発進待ち（天候）" % drones.ground_reason()
        elif st == "lmp_direct":
            stage, hint = "locker", ("press_locker" if self.awaiting == "locker" else None)
        elif st == "ev_charging":
            stage = "parked"
            message = message or "Charging %.0f%% / 充電中 %.0f%%" % (van.energy.level, van.energy.level)
        elif st == "jacks_up":
            stage, hint = "leaving", ("press_leave" if self.awaiting == "leave" else None)
        else:
            stage = "parking"
        if lmp:
            jacks = getattr(van.pod.mech, "jacks", 0.0)
        else:
            jacks = getattr(van.pod, "jacks_u", 0.0) if van.pod is not None else 0.0
        drone = None
        if u is not None:
            mo = getattr(u, "motion", None)
            drone = {"id": u.id, "actor": u.body.id if getattr(u, "body", None) is not None else None,
                     "pos": pt(u.pos), "alt": r(u.pos[2] - car[2]),
                     "battery": round(u.battery.level / 100.0, 3),
                     "speed": r(f.speed() if hasattr(f, "speed") else 0.0),
                     "heading": r(u.yaw), "loaded": bool(f.loaded),
                     "pitch": r(getattr(mo, "pitch", 0.0)), "roll": r(getattr(mo, "roll", 0.0))}
        return {
            "pod": "van%d" % van.vid, "pod_actor": van.car.id,
            "control": "drone" if u is not None else "pod",
            "stage": stage, "hint": hint,
            "route": [pt(p) for p in self.route_ahead()] if st == "driving" else [],
            "target": pt(s.location) if s is not None else None,
            "stop_kind": STOP_KIND.get(s.kind) if s is not None else None,
            "jacks": r(jacks), "hand_brake": st != "driving" or u is not None,
            "speed": r(speed), "reverse": bool(self.inp.pod()["reverse"]),
            "drop": pt(drop), "deck": pt(deck), "drone": drone,
            "parcels_left": len(van.pending), "delivered": len(van.delivered),
            "message": message}

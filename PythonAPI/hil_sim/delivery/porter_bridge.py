"""The porter brain (rl_delivery/env_porter.py) driving the LMH-3 hub's Mini Pods in CARLA.

Pure RL, like the drones' nav bridge: the trained RecurrentPPO brain decides every
0.25 s (its training step), from the same inputs it learned on, and the pod moves
with the same physics (1.6 m/s forward, 0.6 back, 90 deg/s, 1 m/s2):
  - the surface grid of the map's porter map (rl_delivery/maps/<Map>_porter.npz)
    with the REAL hub painted in from its CARLA pose and bays (crew.bay_world),
  - the REAL walkers near the pod (ObstacleCache.peds: position, heading, speed),
  - the crossings' pedestrian signals (the practice world's 90 s cycle),
  - the goal: the order's building in the porter map (door drop 0.85 m out with the
    rear to the door, or the lobby counter of a large building), or the pod's bay
    (reverse in, facing out).
Legs (delivery/lmh_rig.py MiniPod): after the ramp ``deliver`` until the hand-over
pose (then the usual shutter / belt hand-over), and when the hub is parked
``return`` until docked. No code autopilot behind it: a leg that times out or a
pedestrian hit is a fault (the hub's service crew recovers the pod), counted.
Lobbies: CARLA's buildings are solid, so inside a lobby the pod drives into the
mesh (the porter grid has the lobby); a real interior needs map work.

ポーターの学習済みブレインで CARLA のミニポッドを走らせる（純粋 RL、学習と同じ入力・物理）。
"""
import glob
import json
import math
import os

import numpy as np

try:
    import torch
    torch.set_num_threads(1)
except Exception:                  # noqa: BLE001
    pass

HERE = os.path.dirname(os.path.abspath(__file__))
HIL = os.path.dirname(HERE)
CKPT = os.path.join(HIL, "rl_delivery", "checkpoints", "porter")
LEG_TIMEOUT_S = 900.0
DEBUG_DIR = os.path.join(HIL, "data", "porter_debug")   # a snapshot per failed leg / 失敗した区間の記録
MAX_BUMP_S = 10.0     # seconds against a wall = training's 40 bumps x 0.25 s / 壁に接した時間の上限


def find_checkpoint(policy):
    if policy and policy != "latest":
        return policy if os.path.isabs(policy) else os.path.join(CKPT, os.path.basename(policy))
    files = glob.glob(os.path.join(CKPT, "step_*.zip"))
    return max(files, key=os.path.getmtime) if files else None


class PorterBridge(object):
    """One brain for every pod; per pod its own practice-world view and memory.
    ブレインは 1 つ、ポッドごとに世界の写しと記憶を持つ。"""

    def __init__(self, policy, map_name, log=print):
        from sb3_contrib import RecurrentPPO
        from rl_delivery import env_porter as P
        self.P, self.log = P, log
        path = find_checkpoint(policy)
        if not path or not os.path.exists(path):
            raise FileNotFoundError("no porter checkpoint (%s)" % policy)
        if not os.path.exists(os.path.join(HIL, "rl_delivery", "maps", map_name + "_porter.npz")):
            raise FileNotFoundError("no porter map for %s (python -m rl_delivery.porter_map --map %s)"
                                    % (map_name, map_name))
        self.model = RecurrentPPO.load(path, device="cpu")
        self.map_name, self.ckpt = map_name, os.path.basename(path)
        # the hub the brain practised with (checkpoint JSON; none = practice, bays 1.0 m apart)
        # 学習時のハブ形状（チェックポイント JSON、なければ練習ハブ）
        self.hub_geom = "practice"
        try:
            with open(path[:-4] + ".json") as f:
                self.hub_geom = json.load(f).get("hub_geom", "practice") or "practice"
        except (OSError, ValueError):
            pass
        self.legs = {}                                    # pod id -> leg state / 区間の状態
        self.events = []                                  # (t, pod, what, detail) for the log / 記録
        self.stats = {"legs": 0, "delivered": 0, "docked": 0, "lost": 0, "hit": 0, "bumps": 0,
                      "road_s": 0.0, "red_s": 0.0}
        m = P.load(map_name)
        self.blds = m["buildings"]
        # ground height (2 m grid of the map's meshes, rl_delivery/prepare_heights.py): the pod
        # follows the terrain on hills (it kept the ramp's height and sank, 2026-11-27)
        # 地面の高さ（坂でポッドが地面に沈んでいた）
        hp = os.path.join(HIL, "rl_delivery", "maps", map_name + "_heights.npz")
        self.hgt = None
        if os.path.exists(hp):
            h = np.load(hp)
            self.hgt = (float(h["x0"]), float(h["y0"]), float(h["cell"]), h["ground"].astype(np.float32))                        # bi, door x/y, stop x/y, face, lobby, centre x/y
        log("[porter] brain %s on %s (%d buildings with doors, %d lobbies) / ポーターの脳"
            % (self.ckpt, map_name, len(self.blds), int((self.blds[:, 6] > 0.5).sum())))

    # -- per pod / ポッドごと
    def _env(self, pod):
        leg = self.legs.get(pod.id)
        if leg is None:
            env = self.P.env_for(self.model, self.map_name, seed=pod.id, dist=300.0, hub_geom=self.hub_geom)
            env.reset(seed=pod.id)                        # fills every field once / 一度初期化
            leg = self.legs[pod.id] = {"env": env, "state": None}
        return leg

    def _paint_hub(self, env, hub_env, pod):
        """The real hub and its three bays into the pod's grid. / 実際のハブとベイを描く"""
        P = self.P
        env._clear_overlay()
        hx, hy, _, hyaw = hub_env.hub_pose()
        hl, hw = hub_env.hub_half()
        crew = hub_env.crew
        bays = []
        for q in sorted(crew.pods, key=lambda q: q.bay):
            dock, _, foot = crew.bay_world(q, hub_env)
            bays.append((dock, foot))
        yr = math.radians(hyaw)
        ux, uy = math.cos(yr), math.sin(yr)
        dock0, foot0 = bays[0]
        nx, ny = foot0[0] - dock0[0], foot0[1] - dock0[1]
        n = math.hypot(nx, ny) or 1.0
        nx, ny = nx / n, ny / n
        if self.hub_geom == "lmh3":
            # the brain practised with the real LMH-3 hub: paint it exactly as in training
            # 実車 LMH-3 で学習したブレイン：学習と同じ描き方
            env.paint_hub(hx, hy, yr, nx, ny, [(d[0], d[1]) for d, _ in bays], [(f[0], f[1]) for _, f in bays],
                          2 * hl, 2 * hw)
            dock, yaw, foot = crew.bay_world(pod, hub_env)
            return dock, foot, math.atan2(foot[1] - dock[1], foot[0] - dock[0])
        env._paint(env._rect(hx, hy, 2 * hl, 2 * hw, yr), P.WALL)
        # Practice-hub brains (up to v2): one opening along the whole bay side, as in training: the practice hub's bays
        # are 1.0 m apart, so their 1.25 m strips open the full side; the real LMH-3 bays
        # are 0.66 m apart and strips at their spacing leave solid ends the brain never saw
        # (offline replay 11-27: 0/18 docked; full-side opening: 16/18). The goal stays the
        # real dock. / 練習と同じくベイ側全体を開口にする（実車ベイ間隔 0.66 m、練習 1.0 m）
        a = min((d[0] - hx) * nx + (d[1] - hy) * ny for d, _ in bays) - 0.6
        b = max((f[0] - hx) * nx + (f[1] - hy) * ny for _, f in bays) + 0.3
        ts = [(d[0] - hx) * ux + (d[1] - hy) * uy for d, _ in bays]
        tc = (max(ts) + min(ts)) / 2
        half = max(max(ts) - tc + 0.625, hl)
        cx, cy = hx + ux * tc + nx * (a + b) / 2, hy + uy * tc + ny * (a + b) / 2
        env._paint(env._rect(cx, cy, 2 * half, b - a, yr), P.BAY)
        dock, yaw, foot = crew.bay_world(pod, hub_env)
        return dock, foot, math.atan2(foot[1] - dock[1], foot[0] - dock[0])

    def _target(self, order, mission):
        """(mode, goal xy, facing rad) of the order's building in the porter map. / 目標"""
        d = getattr(getattr(order, "building", None), "drop", None) if order is not None else None
        if d is not None and len(self.blds):
            dd = np.hypot(self.blds[:, 1] - d[0], self.blds[:, 2] - d[1])
            k = int(np.argmin(dd))
            if dd[k] < 30.0:
                b = self.blds[k]
                return ("lobby" if b[6] > 0.5 else "door"), (float(b[3]), float(b[4])), float(b[5])
        st = (mission or {}).get("stop")
        if st is None:
            return None
        return "door", (st[0], st[1]), math.radians((mission or {}).get("face_yaw", 0.0))

    def begin(self, pod, leg, t, hub_env):
        """Start a leg: ``deliver`` (from the ramp foot) or ``return`` (to the bay).
        区間の開始：配達（ランプ下から）・帰還（ベイへ）"""
        st = self._env(pod)
        env = st["env"]
        dock, foot, out_yaw = self._paint_hub(env, hub_env, pod)
        if leg == "deliver":
            tgt = self._target(pod.order, pod.mission)
            if tgt is None:
                return False
            env.mode, env.end, env.face = tgt[0], tgt[1], tgt[2]
            # the hand-over is a front drop where the brain stops (door or lobby counter)
            # 受け渡しはブレインが止まった場所での前置き（玄関・ロビー）
            from delivery import lmh_rig as L
            pod.mission = dict(pod.mission or {}, kind=L.ORDER_FRONT, stop=(tgt[1][0], tgt[1][1], pod.z),
                               face_yaw=math.degrees(tgt[2]), back=0.0, box=None, locker=False,
                               drop=(tgt[1][0], tgt[1][1], pod.z), rl_mode=tgt[0])
        else:
            env.mode, env.end, env.face = "return", (dock[0], dock[1]), out_yaw
        env.foot = (foot[0], foot[1])
        env.x, env.y, env.yaw = pod.x, pod.y, math.radians(pod.yaw)
        env.v = env.w = 0.0
        env.steps, env.bumps, env.hold, env.prev_hand = 0, 0, 0, False
        # trip-time input as in training: steps / (2.2 x walking distance + 60 s), held at 1
        # past it (the walking distance here: 1.3 x straight line) / 学習と同じ経過時間の入力
        phi = 1.3 * math.hypot(env.end[0] - pod.x, env.end[1] - pod.y)
        env.max_steps = max(int((phi * 2.2 + 60.0) / self.P.DT), 1)
        env.battery = pod.battery
        env.peds[:] = 0.0
        st.update(state=None, start=True, leg=leg, t0=t, acc=0.0, seg=None, act=np.zeros(3, np.float32), near_door=False,
                  bump_s=0.0, track=[], hub=(hub_env.hub_pose(), hub_env.hub_half()))
        self.stats["legs"] += 1
        self.events.append((t, pod.id, "rl_" + leg, "%s goal (%.1f, %.1f)" % (env.mode, env.end[0], env.end[1])))
        return True

    def ground(self, x, y, default):
        """Ground height under (x, y), bilinear between the 2 m cell centres. / 地面の高さ"""
        if self.hgt is None:
            return default
        x0, y0, c, g = self.hgt
        fx, fy = (x - x0) / c - 0.5, (y - y0) / c - 0.5
        i, j = int(math.floor(fx)), int(math.floor(fy))
        if not (0 <= i < g.shape[0] - 1 and 0 <= j < g.shape[1] - 1):
            return default
        ax, ay = fx - i, fy - j
        return float(g[i, j] * (1 - ax) * (1 - ay) + g[i + 1, j] * ax * (1 - ay)
                     + g[i, j + 1] * (1 - ax) * ay + g[i + 1, j + 1] * ax * ay)

    def _peds(self, env, hub_env):
        peds = getattr(hub_env.shared["obstacles"], "peds", []) or []
        env.peds[:] = 0.0
        near = sorted(peds, key=lambda p: (p[0] - env.x) ** 2 + (p[1] - env.y) ** 2)[:len(env.peds)]
        for k, (x, y, h, sp) in enumerate(near):
            env.peds[k] = (x, y, h, sp, 1.0)

    def step(self, pod, t, dt, hub_env):
        """Advance the pod by ``dt``; returns None, "delivered", "docked", "near_bay",
        "lost" or "hit". / ポッドを dt だけ進める"""
        P = self.P
        st = self.legs[pod.id]
        env = st["env"]
        env.t = t
        st["acc"] += dt
        if st["acc"] >= P.DT or st["start"]:
            st["acc"] = 0.0
            self._peds(env, hub_env)
            env.battery = pod.battery
            obs = env._obs()
            act, st["state"] = self.model.predict(obs[None], state=st["state"],
                                                  episode_start=np.array([st["start"]]), deterministic=True)
            st["act"], st["start"] = act[0], False
            env.steps = min(env.steps + 1, env.max_steps)
            st["track"].append((round(t, 2), round(env.x, 2), round(env.y, 2), round(env.yaw, 3), round(env.v, 2),
                                [round(float(v), 2) for v in st["act"]]))
            # outcome checks at the decision rate, as in training / 学習と同じ頻度で判定
            r = self._check(pod, env, st, t)
            if r:
                return r
            # one practice-world move per decision, exactly as env_porter.step (speed, turn,
            # then the wall test at the end point); the pod is drawn along it at the sim rate.
            # Moving and testing walls every 0.05 s instead made the bots stick to kerbs and
            # the bay mouth (2026-11-27 bridge evaluation). / 学習と同じ 0.25 s の移動、表示は補間
            a = np.clip(st["act"], -1, 1)
            v_cmd = float(a[0]) * (P.V_MAX if a[0] >= 0 else P.V_REV)
            env.v += float(np.clip(v_cmd - env.v, -P.ACC * P.DT, P.ACC * P.DT))
            env.w = float(a[1]) * P.W_MAX
            x0, y0, yaw0 = env.x, env.y, env.yaw
            env.yaw = P.wrap(env.yaw + env.w * P.DT)
            nx, ny = env.x + math.cos(env.yaw) * env.v * P.DT, env.y + math.sin(env.yaw) * env.v * P.DT
            if env._hits_wall(nx, ny):
                env.v = 0.0
                st["bump_s"] = st.get("bump_s", 0.0) + P.DT
                self.stats["bumps"] += 1
            else:
                env.x, env.y = nx, ny
            st["seg"] = (x0, y0, yaw0, env.x, env.y, env.yaw, 0.0)
        seg = st.get("seg")
        if seg is None:
            return None
        x0, y0, yaw0, x1, y1, yaw1, done = seg
        f = min(done + dt / P.DT, 1.0)
        st["seg"] = (x0, y0, yaw0, x1, y1, yaw1, f)
        px, py = x0 + (x1 - x0) * f, y0 + (y1 - y0) * f
        ds = math.hypot(px - pod.x, py - pod.y)
        if ds > 1e-6:
            arc = env.w * dt * 0.235
            fwd = env.v >= 0
            pod.odo_l += (ds if fwd else -ds) - arc
            pod.odo_r += (ds if fwd else -ds) + arc
            pod.km += ds / 1000.0
            pod.battery = max(pod.battery - pod.power.per_km * ds / 1000.0, 0.0)
        pod.x, pod.y = px, py
        pod.yaw, pod.speed = math.degrees(yaw0 + P.wrap(yaw1 - yaw0) * f), abs(env.v)
        c = env.cell(px, py)
        if c != P.BAY:                                    # on the ramp / in the bay: the hub's own height / ランプ上はハブの高さ
            pod.z = self.ground(px, py, pod.z)
        if c == P.ROAD:
            self.stats["road_s"] += dt
        return None

    def _dump(self, pod, env, st, t, why):
        """Save what the bot saw when a leg failed (grid crop, track, walkers, hub). / 失敗時の記録"""
        try:
            import json
            os.makedirs(DEBUG_DIR, exist_ok=True)
            res, x0, y0 = env.m["res"], env.m["x0"], env.m["y0"]
            i, j = int((env.y - y0) / res), int((env.x - x0) / res)
            r = int(25 / res)
            crop = env.cls[max(i - r, 0):i + r, max(j - r, 0):j + r]
            alive = env.peds[:, 4] > 0.5
            out = {"t": t, "pod": pod.id, "why": why, "leg": st["leg"], "mode": env.mode, "goal": list(env.end),
                   "face": env.face, "foot": list(env.foot), "hub": st["hub"], "track": st["track"][-400:],
                   "peds": env.peds[alive, :4].round(2).tolist(),
                   "crop": {"x0": x0 + max(j - r, 0) * res, "y0": y0 + max(i - r, 0) * res, "res": res,
                            "shape": list(crop.shape), "data": crop.astype(int).ravel().tolist()}}
            with open(os.path.join(DEBUG_DIR, "%s_P%d_%s_%d.json" % (self.map_name, pod.id, why, int(t))), "w") as f:
                json.dump(out, f)
        except Exception as exc:                      # never break the sim for a debug file / 記録失敗で止めない
            self.log("[porter] debug dump failed: %s" % exc)

    def _check(self, pod, env, st, t):
        P = self.P
        ex, ey = env.end
        e = math.hypot(env.x - ex, env.y - ey)
        ang = abs(math.degrees(P.wrap(env.yaw - env.face)))
        alive = env.peds[:, 4] > 0.5
        if alive.any() and abs(env.v) > 0.2:
            dm = float(np.hypot(env.peds[alive, 0] - env.x, env.peds[alive, 1] - env.y).min())
            if dm < P.BOT_R + P.PED_R:
                self.stats["hit"] += 1
                self.events.append((t, pod.id, "rl_hit", "pedestrian at %.2f m, %.1f m/s" % (dm, abs(env.v))))
                self._dump(pod, env, st, t, "hit")
                return "hit"
        if st["leg"] == "return":
            if e < P.DOCK_D and ang < P.DOCK_A and abs(env.v) < P.POSE_V:
                self.stats["docked"] += 1
                self.events.append((t, pod.id, "rl_docked", "%.0f s" % (t - st["t0"])))
                return "docked"
            if not st["near_door"] and e < 3.5:
                st["near_door"] = True
                return "near_bay"                       # the crew opens the bay door / 扉を開ける
        else:
            pose = e < P.POSE_D and ang < P.POSE_A and abs(env.v) < P.POSE_V
            env.hold = env.hold + 1 if pose else 0
            if pose and (env.hold >= P.HOLD_STEPS or st["act"][2] > 0.5):
                self.stats["delivered"] += 1
                self.events.append((t, pod.id, "rl_delivered", "%s %.0f s" % (env.mode, t - st["t0"])))
                return "delivered"
        if t - st["t0"] > LEG_TIMEOUT_S or st.get("bump_s", 0.0) > MAX_BUMP_S:
            self.stats["lost"] += 1
            self.events.append((t, pod.id, "rl_lost", "%s: %.0f s, %.1f s against walls, %.1f m to go"
                                % (st["leg"], t - st["t0"], st.get("bump_s", 0.0), e)))
            self._dump(pod, env, st, t, "lost")
            return "lost"
        return None

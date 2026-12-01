"""Flight recorder for the drone nav brain in CARLA (opt-in).

Records every RL flight of a LastMile drone (delivery/rl_bridge.py RLMission) so the
playground-trained brain can be compared with a brain trained further in CARLA on the
same trips. Turned on by ``delivery_sim.py --nav-record DIR`` (or HIL_NAV_RECORD=DIR);
off, nothing here runs.

Writes into DIR:
- ``trips.jsonl``  one line per flight: everything needed to fly the same trip again
                   (start, hover point, cruise / meeting heights, meeting point, battery,
                   drain, wind level, seed of the flight's rng)
- ``flights.csv``  one row per flight: outcome, times, battery, path, clearances, errors
- ``steps/<id>.npz`` every brain step (20 Hz): the 54 inputs, the action, position,
                   velocity, attitude, battery, wind, phase, state, goal, height-map ground
                   and top; plus ``probe_*`` (1 Hz): CARLA raycasts in the brain's 16 ray
                   directions next to the height map's ranges, and the ground from both
- ``meta.json``    brain, map, wind level, options, start time

The practice reward is not computed here: the steps hold what env_nav's reward needs,
so the comparison script scores the playground and the CARLA flights the same way.

CARLA での航法脳の飛行記録（任意）。同じ試行で「練習場で学習した脳」と「CARLA で追加学習した脳」
を比べるため、各飛行の条件・結果・全ステップ（入力 54 次元・行動・状態）と、CARLA のレイキャスト
と高さ地図の距離の差（1 Hz）を保存する。``--nav-record DIR`` で有効。
"""
import csv
import json
import math
import os
import time

import numpy as np

STATE_CODES = {}            # state name -> small int, filled as states appear / 状態名→番号
FLIGHT_FIELDS = (
    "flight", "unit", "order", "t_launch", "wind_level", "seed",
    "start_x", "start_y", "start_z", "drop_x", "drop_y", "drop_z", "meet_x", "meet_y", "meet_z",
    "straight_m", "route_m", "crosses_nofly",
    "delivered", "at_meet", "completed", "end", "end_detail",
    "t_drop_s", "t_meet_s", "t_land_s", "t_total_s", "wait_at_meet_s",
    "battery_start", "battery_end", "battery_used",
    "path_m", "path_ratio", "v_mean", "v_max", "max_tilt_deg",
    "min_obst_map_m", "min_obst_carla_m", "min_nofly_m",
    "drop_err_m", "drop_dz_m", "meet_err_m", "rl_steps", "probes",
    "ray_gap_mean_m", "ground_gap_mean_m",
)


def _state_code(s):
    if s not in STATE_CODES:
        STATE_CODES[s] = len(STATE_CODES)
    return STATE_CODES[s]


class FlightRec(object):
    """One flight's buffers. / 1 回の飛行の記録。"""

    def __init__(self, rec, fid, unit, order, t, mission, trip):
        self.rec, self.id, self.unit, self.order = rec, fid, unit, order
        self.t0, self.mission, self.trip = t, mission, trip
        self.steps = {k: [] for k in ("t", "obs", "act", "p", "v", "rpy", "battery", "wind",
                                      "phase", "state", "goal", "ground", "top")}
        self.probe = {k: [] for k in ("t", "p", "carla_rays", "map_rays", "carla_ground",
                                      "map_ground", "map_top", "carla_label")}
        self.ft = 0.0                    # brain time (sum of steps) / 脳の時間
        self.t_drop = self.t_meet = self.t_land = None
        self.delivered = self.at_meet = self.completed = False
        self.drop_err = self.drop_dz = self.meet_err = None
        self.next_probe = 0.0
        self.closed = False

    # called by RLNavFlight._update_once after every brain step / 脳の各ステップ後
    def step(self, flight, obs, act, wind, dt):
        self.ft += dt
        d = flight.drone
        s = self.steps
        s["t"].append(self.ft)
        s["obs"].append(np.asarray(obs, np.float32).ravel())
        s["act"].append(np.asarray(act, np.float32).ravel())
        s["p"].append(np.asarray(d.p, np.float32).copy())
        s["v"].append(np.asarray(d.v, np.float32).copy())
        s["rpy"].append(np.array([d.roll, d.pitch, d.yaw], np.float32))
        s["battery"].append(float(d.battery))
        w = np.zeros(3, np.float32)
        wv = np.asarray(wind, np.float32).ravel()
        w[:min(3, wv.size)] = wv[:3]
        s["wind"].append(w)
        s["phase"].append(int(flight.phase))
        s["state"].append(_state_code(str(flight.state)))
        s["goal"].append(np.asarray(flight.goal, np.float32).copy())
        s["ground"].append(float(flight.H.ground_at(d.p[0], d.p[1])))
        s["top"].append(float(flight.H.top_at(d.p[0], d.p[1])))

    def probe_carla(self, world, carla, t, pos):
        """CARLA raycasts in the brain's 16 directions + the ground, beside the height map's
        values (1 Hz). / 脳の 16 方向の CARLA レイキャストと地面（高さ地図の値と並べる）。"""
        if t < self.next_probe:
            return
        self.next_probe = t + 1.0 / max(self.rec.probe_hz, 1e-3)
        leg = getattr(self.mission, "leg", self.mission)
        from rl_delivery.env_nav import RANGE, RAYS
        p = np.asarray(pos, float)
        yaw0 = 0.0          # world-frame directions, as RLNavFlight._ranges / 世界座標の方向
        carla_r, label = np.full(RAYS, RANGE, np.float32), ""
        a = carla.Location(float(p[0]), float(p[1]), float(p[2]))
        best = RANGE
        for k in range(RAYS):
            ang = yaw0 + k * 2 * math.pi / RAYS
            b = carla.Location(float(p[0] + RANGE * math.cos(ang)), float(p[1] + RANGE * math.sin(ang)),
                               float(p[2]))
            try:
                hits = world.cast_ray(a, b)
            except RuntimeError:
                hits = []
            for h in hits:
                dd = math.dist((h.location.x, h.location.y, h.location.z), (p[0], p[1], p[2]))
                if dd > 0.3:            # not the drone's own body / 自機を除く
                    carla_r[k] = min(carla_r[k], dd)
                    if dd < best:
                        best, label = dd, str(h.label)
                    break
        try:
            down = world.cast_ray(a, carla.Location(float(p[0]), float(p[1]), float(p[2]) - 300.0))
            gz = next((h.location.z for h in down if p[2] - h.location.z > 0.3), float("nan"))
        except RuntimeError:
            gz = float("nan")
        q = self.probe
        q["t"].append(t - self.t0)
        q["p"].append(p.astype(np.float32))
        q["carla_rays"].append(carla_r)
        q["map_rays"].append(np.asarray(leg._ranges(p), np.float32))
        q["carla_ground"].append(float(gz))
        q["map_ground"].append(float(leg.H.ground_at(p[0], p[1])))
        q["map_top"].append(float(leg.H.top_at(p[0], p[1])))
        q["carla_label"].append(label)

    def event(self, t, name):
        dt = t - self.t0
        if name == "delivered":
            self.delivered, self.t_drop = True, dt
            leg = getattr(self.mission, "leg", self.mission)
            if hasattr(leg, "drop_goal"):    # held where the hover began / ホバー開始位置で保持
                p, g = leg.drone.p, leg.drop_goal
                self.drop_err = float(math.hypot(p[0] - g[0], p[1] - g[1]))
                self.drop_dz = float(p[2] - g[2])
        elif name == "at_meet":
            self.at_meet, self.t_meet = True, dt
            leg = getattr(self.mission, "leg", None)
            m = getattr(self.mission, "meet", None)
            if leg is not None and m is not None:
                p = leg.drone.p
                self.meet_err = float(math.hypot(p[0] - m[0], p[1] - m[1]))
        elif name == "landed":
            self.completed, self.t_land = True, dt

    def summary(self, t, end, detail, battery_end):
        s, q, tr = self.steps, self.probe, self.trip
        P = np.array(s["p"]) if s["p"] else np.zeros((0, 3))
        V = np.array(s["v"]) if s["v"] else np.zeros((0, 3))
        sp = np.linalg.norm(V, axis=1) if len(V) else np.zeros(0)
        O = np.array(s["obs"]) if s["obs"] else None
        # obs layout (rl_bridge._obs): goal 3, velocity 3, accel 3, tilt 2, distance/bearing 2,
        # heights 3 = 16; rays 16:32, low rays 32:40, no-fly 40:48, last action, battery, phase
        # 入力の並び：16 個の後にレイ 16:32、下向き 32:40、飛行禁止 40:48
        from rl_delivery.env_nav import RANGE, NOFLY_RANGE
        min_map = float(np.min(O[:, 16:32]) * RANGE) if O is not None and len(O) else None
        min_nf = float(np.min(O[:, 40:48]) * NOFLY_RANGE) if O is not None and len(O) else None
        CR = np.array(q["carla_rays"]) if q["carla_rays"] else None
        MR = np.array(q["map_rays"]) if q["map_rays"] else None
        tilt = (np.degrees(np.max(np.abs(np.array(s["rpy"])[:, :2]))) if s["rpy"] else None)
        path = float(np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1))) if len(P) > 1 else 0.0
        route = tr.get("route_m")
        cg = np.array(q["carla_ground"], float) if q["carla_ground"] else None
        mg = np.array(q["map_ground"], float) if q["map_ground"] else None
        r = lambda v, n=2: (None if v is None or (isinstance(v, float) and math.isnan(v))  # noqa: E731
                            else round(float(v), n))
        return {
            "flight": self.id, "unit": self.unit, "order": self.order, "t_launch": r(self.t0),
            "wind_level": tr["wind_level"], "seed": tr["seed"],
            "start_x": r(tr["start"][0]), "start_y": r(tr["start"][1]), "start_z": r(tr["start"][2]),
            "drop_x": r(tr["hover"][0]), "drop_y": r(tr["hover"][1]), "drop_z": r(tr["hover"][2]),
            "meet_x": r(tr["meet"][0]), "meet_y": r(tr["meet"][1]), "meet_z": r(tr["meet_z"]),
            "straight_m": r(tr["straight_m"], 1), "route_m": r(route, 1), "crosses_nofly": tr["crosses_nofly"],
            "delivered": int(self.delivered), "at_meet": int(self.at_meet), "completed": int(self.completed),
            "end": end, "end_detail": detail or "",
            "t_drop_s": r(self.t_drop, 1), "t_meet_s": r(self.t_meet, 1), "t_land_s": r(self.t_land, 1),
            "t_total_s": r(t - self.t0, 1),
            "wait_at_meet_s": r(self.t_land - self.t_meet, 1) if self.t_land and self.t_meet else None,
            "battery_start": r(tr["battery"], 1), "battery_end": r(battery_end, 1),
            "battery_used": r(tr["battery"] - battery_end, 1) if battery_end is not None else None,
            "path_m": r(path, 1), "path_ratio": r(path / route, 3) if route else None,
            "v_mean": r(float(np.mean(sp)) if len(sp) else None), "v_max": r(float(np.max(sp)) if len(sp) else None),
            "max_tilt_deg": r(tilt, 1), "min_obst_map_m": r(min_map), "min_nofly_m": r(min_nf, 1),
            "min_obst_carla_m": r(float(np.min(CR)) if CR is not None else None),
            "drop_err_m": r(self.drop_err), "drop_dz_m": r(self.drop_dz), "meet_err_m": r(self.meet_err),
            "rl_steps": len(s["t"]), "probes": len(q["t"]),
            "ray_gap_mean_m": r(float(np.mean(np.abs(CR - MR))) if CR is not None else None),
            "ground_gap_mean_m": r(float(np.nanmean(np.abs(cg - mg))) if cg is not None
                                   and np.isfinite(cg).any() else None),
        }

    def save_steps(self, path):
        arr = {}
        for k, v in self.steps.items():
            if v:
                arr[k] = np.array(v)
        for k, v in self.probe.items():
            if v:
                arr["probe_" + k] = np.array(v)
        arr["state_names"] = np.array(sorted(STATE_CODES, key=STATE_CODES.get))
        np.savez_compressed(path, **arr)


class NavRecorder(object):
    """All flights of one run. / 1 回の実行の全飛行。"""

    def __init__(self, out_dir, wind_level=0.0, probe_hz=1.0, meta=None):
        self.dir = out_dir
        os.makedirs(os.path.join(out_dir, "steps"), exist_ok=True)
        self.wind_level, self.probe_hz = float(wind_level), float(probe_hz)
        self.n = 0
        self.open = {}
        m = dict(meta or {}, wind_level=self.wind_level, probe_hz=self.probe_hz,
                 started=time.strftime("%Y-%m-%d %H:%M:%S"))
        with open(os.path.join(out_dir, "meta.json"), "w") as fh:
            json.dump(m, fh, indent=2)
        new = not os.path.exists(os.path.join(out_dir, "flights.csv"))
        self.fcsv = open(os.path.join(out_dir, "flights.csv"), "a", newline="")
        self.w = csv.DictWriter(self.fcsv, FLIGHT_FIELDS)
        if new:
            self.w.writeheader()
        self.trips = open(os.path.join(out_dir, "trips.jsonl"), "a")
        print("[nav_record] recording drone nav flights into %s / 航法脳の飛行を記録" % out_dir, flush=True)

    def begin(self, unit, order, t, mission, start, hover, cruise_z, meet, meet_z, battery, drain, seed):
        """A new RL mission (DroneUnit.start_mission). / 新しい RL 飛行。"""
        self.n += 1
        fid = "f%04d_u%d" % (self.n, unit)
        leg = getattr(mission, "leg", mission)
        straight = math.dist(start[:2], hover[:2]) + math.dist(hover[:2], meet[:2])
        route_m, crosses = None, 0
        if getattr(leg, "route", None) is not None:
            try:
                g1 = np.array([hover[0], hover[1], hover[2]], float)
                g2 = np.array([meet[0], meet[1], meet_z], float)
                route_m = float(leg.route.length(g1, np.array(start, float))) + \
                    float(leg.route.length(g2, g1))
                crosses = int(not (leg.route.clear_seg(np.array(start[:2], float), g1[:2]) and
                                   leg.route.clear_seg(g1[:2], g2[:2])))
            except Exception:
                route_m = None
        trip = {"flight": fid, "unit": unit, "order": order, "t": None if t is None else round(float(t), 2),
                "start": [float(v) for v in start], "hover": [float(v) for v in hover],
                "cruise_z": float(cruise_z), "meet": [float(v) for v in meet], "meet_z": float(meet_z),
                "battery": float(battery), "drain": None if drain is None else float(drain),
                "wind_level": self.wind_level, "seed": int(seed), "straight_m": round(straight, 1),
                "route_m": None if route_m is None else round(route_m, 1), "crosses_nofly": crosses}
        self.trips.write(json.dumps(trip) + "\n")
        self.trips.flush()
        fr = FlightRec(self, fid, unit, order, t, mission, trip)
        leg._rec = fr
        self.open[id(mission)] = fr
        return fr

    def get(self, mission):
        return self.open.get(id(mission))

    def end(self, fr, t, end, detail="", battery_end=None):
        if fr is None or fr.closed:
            return
        fr.closed = True
        self.open.pop(id(fr.mission), None)
        leg = getattr(fr.mission, "leg", None)
        if leg is not None:
            leg._rec = None
        row = fr.summary(t, end, detail, battery_end)
        self.w.writerow(row)
        self.fcsv.flush()
        try:
            fr.save_steps(os.path.join(self.dir, "steps", fr.id + ".npz"))
        except Exception as exc:
            print("[nav_record] steps of %s not saved: %s / ステップ保存失敗" % (fr.id, exc), flush=True)
        print("[nav_record] %s order %s: %s%s (%d flights) / 記録" % (
            fr.id, fr.order, end, (" " + detail) if detail else "", self.n), flush=True)

    def close(self, t):
        for fr in list(self.open.values()):
            self.end(fr, t, "unfinished", "run ended")
        for f in (self.fcsv, self.trips):
            try:
                f.close()
            except Exception:
                pass


RECORDER = None     # set by delivery_sim (--nav-record) / delivery_sim が設定


def setup(out_dir, **kw):
    global RECORDER
    RECORDER = NavRecorder(out_dir, **kw)
    return RECORDER

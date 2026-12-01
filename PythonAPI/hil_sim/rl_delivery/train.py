"""Train a brain in the pretend world.

  python3 -m rl_delivery.train --brain flight --map OitaKosen --hours 3
  python3 -m rl_delivery.train --brain flight --resume          # from the latest checkpoint

flight: RecurrentPPO (LSTM memory: it must feel the hidden wind from its own
motion), 16 parallel worlds, wind curriculum (calm -> full as it improves).
Checkpoints every ~100k steps in rl_delivery/checkpoints/<brain>/, progress
(reward + KPIs per evaluation) in rl_delivery/results/<brain>_progress.csv.
mission / pod: added next (docs/RL_DELIVERY.md).

疑似環境でブレインを学習する。チェックポイントと進捗 CSV を保存。
"""
import os
os.environ.setdefault("OMP_NUM_THREADS", "1")       # one thread per world process / 1 プロセス 1 スレッド
os.environ.setdefault("MKL_NUM_THREADS", "1")
import argparse
import csv
import glob
import json
import os
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CKPT = os.path.join(HERE, "checkpoints")
RES = os.path.join(HERE, "results")
STATE = os.path.join(RES, "train_state.json")      # read by the dashboard / ダッシュボード用


class _atomic_open(object):
    """Write a file whole or not at all: to <path>.tmp, then os.replace on success. The
    dashboard and watch.py / the CARLA bridge read the state and checkpoint JSON files while
    the trainer writes them; a plain open(..., "w") let them read a half-written file
    (2026-11-27). / ファイルを丸ごと書く（.tmp に書いてから置換）。ダッシュボードやブリッジが
    書き込み途中のファイルを読まないように。"""

    def __init__(self, path):
        self.path, self.tmp = path, "%s.%d.tmp" % (path, os.getpid())

    def __enter__(self):
        self.f = open(self.tmp, "w")
        return self.f

    def __exit__(self, kind, value, tb):
        self.f.close()
        if kind is None:
            os.replace(self.tmp, self.path)
        else:
            try:
                os.remove(self.tmp)
            except OSError:
                pass
        return False


def make_flight(map_name, seed):
    def _f():
        from rl_delivery.env_flight import FlightEnv
        return FlightEnv(map_name, wind_level=0.0, seed=seed)
    return _f


def evaluate_flight(model, map_name, level, n=12, seed=12345):
    """KPIs of the current policy over n flights at a wind level. / 評価"""
    from rl_delivery.env_flight import FlightEnv
    env = FlightEnv(map_name, wind_level=level, seed=seed)
    res = []
    for k in range(n):
        obs, _ = env.reset(seed=seed + k)
        state, start = None, np.ones((1,), bool)
        while True:
            act, state = model.predict(obs, state=state, episode_start=start, deterministic=True)
            start = np.zeros((1,), bool)
            obs, _r, te, tr, info = env.step(act)
            if te or tr:
                res.append(info["kpi"])
                break
    return {"wind_level": level, "reached": float(np.mean([r["reached"] for r in res])),
            "crash": float(np.mean([r["crash"] for r in res])),
            "xtrack_mean": float(np.mean([r["xtrack_mean"] for r in res])),
            "xtrack_max": float(np.max([r["xtrack_max"] for r in res])),
            "guard_steps": int(sum(r["guard_steps"] for r in res)),
            "battery_used": float(np.mean([r["battery_used"] for r in res]))}


NAV_ALGOS = ("recurrent_ppo", "ppo", "sac", "td3")
DRIVE_ALGOS = ("sac", "ppo", "td3", "recurrent_ppo")


def algo_class(algo):
    from sb3_contrib import RecurrentPPO as _R
    from stable_baselines3 import PPO as _P, SAC as _S, TD3 as _T
    return {"recurrent_ppo": _R, "ppo": _P, "sac": _S, "td3": _T}[algo]


def new_model(algo, venv, seed, gamma):
    """The algorithms compared in the paper, with their settings here in one place
    (also saved in each run's config). / 比較するアルゴリズムと設定"""
    cls = algo_class(algo)
    common = dict(device="cpu", verbose=0, seed=seed, gamma=gamma)
    if algo == "recurrent_ppo":
        return cls("MlpLstmPolicy", venv, n_steps=512, batch_size=2048, n_epochs=5, learning_rate=3e-4,
                   gae_lambda=0.95, ent_coef=0.0, policy_kwargs={"lstm_hidden_size": 192, "net_arch": [256, 256]},
                   **common)
    if algo == "ppo":
        return cls("MlpPolicy", venv, n_steps=1024, batch_size=2048, n_epochs=8, learning_rate=3e-4,
                   gae_lambda=0.95, ent_coef=0.0, policy_kwargs={"net_arch": [256, 256]}, **common)
    if algo == "sac":
        return cls("MlpPolicy", venv, buffer_size=1_000_000, batch_size=256, learning_starts=20000, train_freq=1,
                   gradient_steps=1, tau=0.005, learning_rate=3e-4, policy_kwargs={"net_arch": [256, 256]}, **common)
    if algo == "td3":
        return cls("MlpPolicy", venv, buffer_size=1_000_000, batch_size=256, learning_starts=20000, train_freq=1,
                   gradient_steps=1, learning_rate=3e-4, policy_kwargs={"net_arch": [256, 256]}, **common)
    raise ValueError(algo)


def latest(brain):
    files = glob.glob(os.path.join(CKPT, brain, "step_*.zip"))
    return max(files, key=os.path.getmtime) if files else None


def write_state(**kw):
    os.makedirs(RES, exist_ok=True)
    kw["t"] = time.time()
    with open(STATE + ".tmp", "w") as f:
        json.dump(kw, f)
    os.replace(STATE + ".tmp", STATE)


def train_flight(a):
    from sb3_contrib import RecurrentPPO
    from stable_baselines3.common.callbacks import BaseCallback
    from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor

    import torch
    torch.set_num_threads(4)                          # the learner itself / 学習本体
    os.makedirs(os.path.join(CKPT, "flight"), exist_ok=True)
    venv = VecMonitor(SubprocVecEnv([make_flight(a.map, 1000 + i) for i in range(a.envs)]))
    resume = latest("flight") if a.resume else None
    level = 0.0
    if resume:
        model = RecurrentPPO.load(resume, env=venv, device="cpu")
        meta = resume[:-4] + ".json"
        if os.path.exists(meta):
            with open(meta) as f:
                level = json.load(f).get("wind_level", 0.0)
    else:
        model = RecurrentPPO("MlpLstmPolicy", venv, n_steps=512, batch_size=2048, n_epochs=5,
                             learning_rate=3e-4, gamma=0.99, gae_lambda=0.95, ent_coef=0.0,
                             clip_range=0.2, device="cpu", verbose=0,
                             policy_kwargs={"lstm_hidden_size": 128, "net_arch": [128, 128]})
    venv.env_method("__setattr__", "wind_level", level)
    prog = os.path.join(RES, "flight_progress.csv")
    new_file = not os.path.exists(prog) or not resume
    pf = open(prog, "w" if new_file else "a", newline="")
    pw = csv.writer(pf)
    if new_file:
        pw.writerow(["steps", "wall_s", "wind_level", "reached", "crash", "xtrack_mean", "xtrack_max",
                     "guard_steps", "battery_used", "ep_reward"])
    t0 = time.time()
    deadline = t0 + a.hours * 3600.0

    class Cb(BaseCallback):
        def __init__(self):
            super().__init__()
            self.next_eval = model.num_timesteps + a.eval_every

        def _on_step(self):
            nonlocal level
            if self.num_timesteps >= self.next_eval:
                self.next_eval += a.eval_every
                k = evaluate_flight(self.model, a.map, level)
                rew = [e["r"] for e in self.model.ep_info_buffer] if self.model.ep_info_buffer else [0]
                pw.writerow([self.num_timesteps, round(time.time() - t0), round(level, 2), k["reached"], k["crash"],
                             round(k["xtrack_mean"], 2), round(k["xtrack_max"], 1), k["guard_steps"],
                             round(k["battery_used"], 1), round(float(np.mean(rew)), 1)])
                pf.flush()
                path = os.path.join(CKPT, "flight", "step_%09d.zip" % self.num_timesteps)
                self.model.save(path)
                with _atomic_open(path[:-4] + ".json") as f:
                    json.dump(dict(k, steps=self.num_timesteps), f)
                # curriculum: more wind once it flies well / 上達したら風を強く
                if k["reached"] >= 0.8 and k["xtrack_mean"] < 3.0 and level < 1.0:
                    level = min(1.0, level + 0.2)
                    self.training_env.env_method("__setattr__", "wind_level", level)
                write_state(brain="flight", running=True, steps=self.num_timesteps, wind_level=level,
                            last=k, checkpoint=path, started=t0, deadline=deadline)
                print("[train] %d steps  wind %.1f  reached %.0f%%  xtrack %.2f m  crash %.0f%%" % (
                    self.num_timesteps, level, 100 * k["reached"], k["xtrack_mean"], 100 * k["crash"]), flush=True)
            return time.time() < deadline and not os.path.exists(os.path.join(RES, "STOP"))

    write_state(brain="flight", running=True, steps=model.num_timesteps, wind_level=level, started=t0,
                deadline=deadline)
    try:
        model.learn(total_timesteps=10 ** 10, callback=Cb(), reset_num_timesteps=not resume)
    finally:
        path = os.path.join(CKPT, "flight", "step_%09d.zip" % model.num_timesteps)
        model.save(path)
        with _atomic_open(path[:-4] + ".json") as f:
            json.dump({"steps": model.num_timesteps, "wind_level": level}, f)
        write_state(brain="flight", running=False, steps=model.num_timesteps, wind_level=level, checkpoint=path)
        pf.close()
        venv.close()


def make_nav(map_name, seed):
    def _f():
        from rl_delivery.env_nav import NavEnv
        return NavEnv(map_name, wind_level=0.0, seed=seed)
    return _f


NAV_PROBE = os.path.join(HERE, "results", "nav_probe_obs.npy")      # 300 fixed observations / 固定の観測 300 個
NAV_ZERO = os.path.join(HERE, "results", "nav_zero_baseline.json")  # "do nothing" scores / 何もしない場合の得点
# Training-health alarms (calibrated on the 2026-11 collapse: the healthy 24 M brain
# had probe_std_min 0.31 / probe_abs_mean 0.38; at 50 M 0.04 / 0.06). Below = alarm.
# 学習の健全性の警報値（2026-11 の崩壊から設定。正常 24M: 0.31 / 0.38、50M: 0.04 / 0.06）
NAV_ALARM = {"probe_std_min": 0.12, "probe_abs_mean": 0.15, "zero_gap": 15.0, "crash": 0.8}


def evaluate_nav(model, map_name, level, dist, n=16, seed=4242, goal_route=False, route_margin=None):
    """Outcome KPIs over n fixed test trips at a wind level and distance cap
    (``model`` None = the "do nothing" policy, all-zero commands). Definitions:
    docs/RL_DELIVERY.md section 13. / 固定の n 回の試験飛行で成果 KPI を計算
    （model が None なら「何もしない」方策）。定義は docs/RL_DELIVERY.md 13 章。"""
    from rl_delivery.env_nav import NavEnv
    env = NavEnv(map_name, wind_level=level, seed=seed, goal_route=goal_route,
                 route_margin=route_margin)   # tests see what training sees / 学習と同じ入力
    env.curriculum_dist = dist
    res, rets, lstm = [], [], []
    for k in range(n):
        obs, _ = env.reset(seed=seed + k)
        state, start, ret, hs = None, np.ones((1,), bool), 0.0, []
        while True:
            if model is None:
                act = np.zeros(4, np.float32)
            else:
                act, state = model.predict(obs, state=state, episode_start=start, deterministic=True)
                start = np.zeros((1,), bool)
                if isinstance(state, tuple) and len(hs) < 4000:
                    hs.append(np.asarray(state[0]).ravel())
            obs, r, te, tr, info = env.step(act)
            ret += r
            if te or tr:
                res.append(info["kpi"])
                rets.append(ret)
                if len(hs) > 2:
                    lstm.append(float(np.std(np.array(hs), axis=0).mean()))
                break
    crash = [r["crash"] for r in res]

    def ratio(a, b):
        return float(np.clip((a - b) / max(a, 1.0), -1.0, 1.0))
    landed = [r for r in res if r["reached"]]
    pod_legs = [r for r in res if r.get("leg1_start") is not None and r.get("leg1_end") is not None]
    useful = [(max(r["leg0_start"] - r["leg0_end"], 0.0)
               + (max(r["leg1_start"] - r["leg1_end"], 0.0) if r in pod_legs else 0.0)) / max(r["time_s"], 1.0)
              for r in res]
    return {"wind_level": level, "dist": dist, "reached": float(np.mean([r["reached"] for r in res])),
            "delivered": float(np.mean([r.get("delivered", False) for r in res])),
            "crash_pod": float(np.mean([c == "pod" for c in crash])),
            "crash": float(np.mean([bool(c) and c != "timeout" for c in crash])),
            "crash_obstacle": float(np.mean([c == "obstacle" for c in crash])),
            "crash_nofly": float(np.mean([c == "nofly" for c in crash])),
            "crash_ceiling": float(np.mean([c == "ceiling" for c in crash])),
            "crash_battery": float(np.mean([c == "battery" for c in crash])),
            "timeout": float(np.mean([c == "timeout" for c in crash])),
            "min_clear": float(np.mean([r["min_clear"] for r in res])),
            "battery_used": float(np.mean([r["battery_used"] for r in res])),
            "time_s": float(np.mean([r["time_s"] for r in res])),
            "ret_mean": float(np.mean(rets)),
            "progress_drop": float(np.mean([ratio(r["leg0_start"], r["leg0_end"]) for r in res])),
            "progress_pod": float(np.mean([ratio(r["leg1_start"], r["leg1_end"]) for r in pod_legs]))
            if pod_legs else float("nan"),
            "speed_useful": float(np.mean(useful)),
            "landing_batt": float(np.mean([100.0 - r["battery_used"] for r in landed])) if landed else float("nan"),
            "min_clear_p10": float(np.percentile([r["min_clear"] for r in res], 10)),
            "dact_mean": float(np.mean([r["dact_mean"] for r in res])),
            "lstm_std": float(np.mean(lstm)) if lstm else float("nan")}


def nav_probe(model):
    """Training health: is the brain still reacting to what it senses (action
    spread over 300 fixed observations, fresh memory each) and still exploring
    (log_std)? Empty if the probe file is missing. / 学習の健全性：固定観測 300 個に
    対する行動のばらつき（反応しているか）と log_std（探索しているか）。"""
    out = {}
    if hasattr(model.policy, "log_std"):
        ls = model.policy.log_std.detach().cpu().numpy()
        out.update(log_std_min=float(ls.min()), log_std_max=float(ls.max()))
    if os.path.exists(NAV_PROBE):
        obs = np.load(NAV_PROBE)
        acts = np.array([model.predict(o, state=None, episode_start=np.ones((1,), bool), deterministic=True)[0]
                         for o in obs])
        out.update(probe_std_min=float(acts.std(0).min()), probe_abs_mean=float(np.abs(acts).mean()))
    return out


def make_nav_probe(checkpoint, map_name="OitaKosen", n_obs=300):
    """Build NAV_PROBE once from a healthy checkpoint's flights (trips seed 900..,
    300 m cap, every 10th step). / 正常なチェックポイントの飛行から固定観測を作る。"""
    from sb3_contrib import RecurrentPPO
    from rl_delivery.env_nav import NavEnv
    m = RecurrentPPO.load(checkpoint, device="cpu")
    env = NavEnv(map_name, wind_level=0.0, seed=7)
    env.curriculum_dist = 300.0
    obs_list, s = [], 900
    while len(obs_list) < n_obs and s < 960:
        obs, _ = env.reset(seed=s)
        st, start, i = None, np.ones((1,), bool), 0
        while True:
            a, st = m.predict(obs, state=st, episode_start=start, deterministic=True)
            start = np.zeros((1,), bool)
            if i % 10 == 0:
                obs_list.append(obs.copy())
            obs, _r, te, tr, _info = env.step(a)
            i += 1
            if te or tr:
                break
        s += 1
    np.save(NAV_PROBE, np.array(obs_list[:n_obs], np.float32))
    return NAV_PROBE


def nav_zero_baseline(map_name, level, dist):
    """The "do nothing" policy's mean return on the test trips, cached per world
    version (hash of env_nav.py + drone_dyn.py), wind level and distance cap.
    「何もしない」方策の平均収益（世界の版・風・距離ごとにキャッシュ）。"""
    import hashlib
    h = hashlib.sha1()
    for f in ("env_nav.py", "drone_dyn.py", "wind.py"):
        with open(os.path.join(HERE, f), "rb") as fh:
            h.update(fh.read())
    key = "%s|%s|%.1f|%.0f" % (map_name, h.hexdigest()[:12], level, dist)
    try:
        with open(NAV_ZERO) as f:
            cache = json.load(f)
    except (OSError, ValueError):
        cache = {}
    if key not in cache:
        cache[key] = evaluate_nav(None, map_name, level, dist)["ret_mean"]
        with open(NAV_ZERO + ".tmp", "w") as f:
            json.dump(cache, f, indent=1)
        os.replace(NAV_ZERO + ".tmp", NAV_ZERO)
    return cache[key]


def _finite(v):
    """NaN / inf -> None, recursively: browsers cannot parse NaN in JSON, and the
    dashboard reads these files. / NaN を None に（ブラウザは JSON の NaN を読めない）"""
    if isinstance(v, dict):
        return {k: _finite(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_finite(x) for x in v]
    if isinstance(v, float) and not np.isfinite(v):
        return None
    return v


NAV_COLS = ["steps", "wall_s", "wind_level", "dist", "reached", "delivered", "crash_pod", "crash", "crash_obstacle",
            "crash_nofly", "crash_ceiling", "crash_battery", "timeout", "min_clear", "battery_used", "time_s",
            # added 2026-11-13: outcome KPIs, training health, alarms / 追加：成果 KPI・健全性・警報
            "ret_mean", "zero_gap", "progress_drop", "progress_pod", "speed_useful", "landing_batt", "min_clear_p10",
            "dact_mean", "lstm_std", "probe_std_min", "probe_abs_mean", "log_std_min", "log_std_max", "ent_coef",
            "explained_var", "approx_kl", "alarm", "ep_reward"]


def train_nav(a):
    import torch
    from sb3_contrib import RecurrentPPO
    from stable_baselines3.common.callbacks import BaseCallback
    from stable_baselines3.common.utils import get_schedule_fn
    from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor

    torch.set_num_threads(4)
    os.makedirs(os.path.join(CKPT, "nav"), exist_ok=True)
    # height map: --heights, else the checkpoint's, else the 2 m grid; the worlds read HIL_NAV_HEIGHTS
    # 高さ地図：--heights、無ければ再開元、無ければ 2 m 格子（各ワールドは環境変数を読む）
    src0 = getattr(a, "checkpoint", "") or (latest("nav") if a.resume else None)
    heights = a.heights
    if heights is None and src0 and os.path.exists(src0[:-4] + ".json"):
        with open(src0[:-4] + ".json") as f:
            heights = json.load(f).get("heights")
    heights = str(heights or "")
    os.environ["HIL_NAV_HEIGHTS"] = heights
    print("[nav] height map %s / 高さ地図" % (heights or "2 m grid"), flush=True)
    venv = VecMonitor(SubprocVecEnv([make_nav(a.map, 3000 + 1000 * a.seed + i) for i in range(a.envs)]))
    # --checkpoint FILE starts from that file (e.g. the last healthy one), --resume
    # from the newest. / --checkpoint で指定ファイルから、--resume で最新から再開
    src = getattr(a, "checkpoint", "") or (latest("nav") if a.resume else None)
    level, dist = 0.0, 80.0
    route_margin = None                 # GeoRoute corner margin, from the checkpoint JSON / 角の余白
    ck_goal_route = False               # the checkpoint's goal_route input / 再開元の goal_route
    algo = a.algo or "recurrent_ppo"
    if algo not in NAV_ALGOS:
        raise SystemExit("nav --algo: %s" % "/".join(NAV_ALGOS))
    if src:
        model = algo_class(algo).load(src, env=venv, device="cpu")
        meta = src[:-4] + ".json"
        if os.path.exists(meta):
            with open(meta) as f:
                j = json.load(f)
            level, dist = j.get("wind_level", 0.0), j.get("dist", 200.0)
            route_margin = j.get("route_margin")
            ck_goal_route = bool(j.get("goal_route", False))
        print("[nav] starting from %s (%d steps) / 再開元" % (src, model.num_timesteps), flush=True)
    else:
        model = new_model(algo, venv, a.seed, gamma=0.995)
    if getattr(a, "dist", 0.0) > 0.0:
        dist = float(a.dist)
    if getattr(a, "wind_level", None) is not None:
        level = float(a.wind_level)
    # Settings that load() would otherwise keep from the file (2026-11-13: ent_coef 0
    # let exploration die and the brain collapse). / load() はファイルの設定を引き継ぐ
    # ため、ここで上書き（探索 0 で崩壊した）
    on_policy = algo in ("recurrent_ppo", "ppo")
    if on_policy:
        model.ent_coef = 0.005 if a.ent_coef is None else float(a.ent_coef)
    if a.lr:
        model.learning_rate = float(a.lr)
        model.lr_schedule = get_schedule_fn(float(a.lr))
    log_std_min = a.log_std_min if on_policy and hasattr(model.policy, "log_std") else None

    def floor():
        """Keep the exploration noise from dying out. / 探索ノイズの下限"""
        if log_std_min is not None:
            with torch.no_grad():
                model.policy.log_std.clamp_(min=float(log_std_min))
    floor()

    detour = float(getattr(a, "detour_share", 0.0) or 0.0)
    goal_route = bool(getattr(a, "goal_route", False))
    if ck_goal_route and not goal_route:
        # same input size either way, so a resume without the flag would silently change
        # what the brain sees: keep the checkpoint's / 入力数が同じため黙って変わる：再開元に合わせる
        print("[nav] checkpoint was trained with goal_route: keeping it on / 再開元に合わせ goal_route を維持",
              flush=True)
        goal_route = True
    # --route-margin wins; else the checkpoint's (a resumed run keeps its margin); else 1 m (old brains)
    # --route-margin を優先、無ければ再開元の値、それも無ければ 1 m（従来）
    from rl_delivery.env_nav import GeoRoute
    if getattr(a, "route_margin", None) is not None:
        route_margin = float(a.route_margin)
    route_margin = float(GeoRoute.MARGIN if route_margin is None else route_margin)
    print("[nav] goal_route %s, route corner margin %.1f m / 角の余白" % (goal_route, route_margin), flush=True)

    def setc():
        venv.env_method("__setattr__", "wind_level", level)
        venv.env_method("__setattr__", "curriculum_dist", dist)
        venv.env_method("__setattr__", "detour_share", detour)   # trips that cross a no-fly zone / 迂回の練習
        venv.env_method("__setattr__", "geo_progress", bool(getattr(a, "geo_progress", False)))
        # goal input = next corner of the legal path round the no-fly zones / 目標＝合法経路の次の角
        venv.env_method("__setattr__", "goal_route", goal_route)
        venv.env_method("__setattr__", "route_margin", route_margin)   # corners this far out / 角の余白
        venv.env_method("__setattr__", "carla_share", float(getattr(a, "carla_share", 0.0) or 0.0))
        venv.env_method("__setattr__", "carla_trip_file", str(getattr(a, "carla_trips", "") or ""))
    setc()
    if not os.path.exists(NAV_PROBE) and src:
        make_nav_probe(src, a.map)
    prog = os.path.join(RES, "nav_progress.csv")
    header = None
    if os.path.exists(prog):
        with open(prog, newline="") as f:
            header = next(csv.reader(f), None)
    if os.path.exists(prog) and (header != NAV_COLS or not src):
        # keep the old file (other columns, or a fresh brain) / 旧ファイルは残す
        os.replace(prog, prog[:-4] + "_until_%s.csv" % time.strftime("%Y%m%d_%H%M%S"))
    new_file = not os.path.exists(prog)
    pf = open(prog, "a", newline="")
    pw = csv.writer(pf)
    if new_file:
        pw.writerow(NAV_COLS)
    t0 = time.time()
    deadline = t0 + a.hours * 3600.0
    sfile = os.path.join(RES, "train_state_nav.json")
    stop_file = os.path.join(RES, "STOP_nav")

    class Cb(BaseCallback):
        def __init__(self):
            super().__init__()
            self.next_eval = model.num_timesteps + a.eval_every
            self.ev, self.kl = [], []
            self.collapse_n = self.crash_n = 0

        def _on_rollout_start(self):
            # after each update: floor the noise, keep the update statistics / 更新後
            floor()
            nv = self.model.logger.name_to_value
            if "train/explained_variance" in nv:
                self.ev.append(float(nv["train/explained_variance"]))
            if "train/approx_kl" in nv:
                self.kl.append(float(nv["train/approx_kl"]))

        def _on_step(self):
            nonlocal level, dist
            if self.num_timesteps >= self.next_eval:
                self.next_eval += a.eval_every
                k = evaluate_nav(self.model, a.map, level, dist, goal_route=goal_route, route_margin=route_margin)
                k["goal_route"] = goal_route        # read by watch.py / watch.py が読む
                k["route_margin"] = route_margin    # read by watch.py and the CARLA bridge / ブリッジも読む
                k["heights"] = heights              # the bridge loads the same map / ブリッジも同じ地図
                k["carla_share"] = float(getattr(a, "carla_share", 0.0) or 0.0)
                k.update(nav_probe(self.model))
                k["zero_gap"] = k["ret_mean"] - nav_zero_baseline(a.map, level, dist)
                k["ent_coef"] = float(getattr(self.model, "ent_coef", 0.0) or 0.0)
                k["explained_var"] = float(np.mean(self.ev)) if self.ev else float("nan")
                k["approx_kl"] = float(np.mean(self.kl)) if self.kl else float("nan")
                self.ev, self.kl = [], []
                # alarms / 警報
                alarms = []
                collapse = (k.get("probe_std_min", 1.0) < NAV_ALARM["probe_std_min"]
                            or k.get("probe_abs_mean", 1.0) < NAV_ALARM["probe_abs_mean"])
                self.collapse_n = self.collapse_n + 1 if collapse else 0
                self.crash_n = self.crash_n + 1 if k["crash"] >= NAV_ALARM["crash"] else 0
                if collapse:
                    alarms.append("collapse")
                if self.crash_n:
                    alarms.append("crash")
                if k["zero_gap"] < NAV_ALARM["zero_gap"]:
                    alarms.append("zero_gap")
                k["alarm"] = "+".join(alarms)
                rew = [e["r"] for e in self.model.ep_info_buffer] if self.model.ep_info_buffer else [0]
                pw.writerow([self.num_timesteps, round(time.time() - t0)]
                            + [k[c] if c == "alarm" else
                               ("" if not np.isfinite(float(k.get(c, float("nan")))) else round(float(k[c]), 4))
                               for c in NAV_COLS[2:-1]]
                            + [round(float(np.mean(rew)), 1)])
                pf.flush()
                path = os.path.join(CKPT, "nav", "step_%09d.zip" % self.num_timesteps)
                self.model.save(path)
                with _atomic_open(path[:-4] + ".json") as f:
                    json.dump(_finite(dict(k, steps=self.num_timesteps)), f)
                # curriculum: longer trips first, then wind / まず距離、次に風
                if k["reached"] >= 0.7 and not alarms:
                    if dist < 900.0:
                        dist = min(900.0, dist + (60.0 if dist < 200 else 150.0))
                    elif level < 1.0:
                        level = min(1.0, level + 0.2)
                    setc()
                reason = ""
                if self.collapse_n >= 2:
                    reason = "collapse alarm twice in a row (probe_std_min %.3f, probe_abs_mean %.3f)" % (
                        k.get("probe_std_min", -1), k.get("probe_abs_mean", -1))
                elif self.crash_n >= 6:       # 3 was too twitchy with 16 test trips (2026-11-13) / 3 回では敏感すぎた
                    reason = "crash >= %.0f%% six times in a row" % (100 * NAV_ALARM["crash"])
                with _atomic_open(sfile) as f:
                    json.dump(_finite({"brain": "nav", "running": not reason, "steps": self.num_timesteps,
                                       "wind_level": level, "dist": dist, "last": k, "checkpoint": path,
                                       "started": t0, "deadline": deadline, "alarm": reason, "t": time.time()}), f)
                print("[nav] %d steps  dist %.0f  wind %.1f  delivered %.0f%%  landed on pod %.0f%%  crash %.0f%% "
                      "(obstacle %.0f%%, no-fly %.0f%%, battery %.0f%%)  time-out %.0f%% | probe %.2f/%.2f "
                      "log_std %.2f  zero-gap %.0f  EV %.2f%s" % (
                          self.num_timesteps, dist, level, 100 * k["delivered"], 100 * k["reached"],
                          100 * k["crash"], 100 * k["crash_obstacle"], 100 * k["crash_nofly"],
                          100 * k["crash_battery"], 100 * k["timeout"], k.get("probe_std_min", -1),
                          k.get("probe_abs_mean", -1), k.get("log_std_min", 0.0), k["zero_gap"],
                          k["explained_var"], ("  ALARM " + k["alarm"]) if k["alarm"] else ""), flush=True)
                if reason:
                    print("[nav] STOPPING: %s. Roll back to the last healthy checkpoint. / 警報で停止" % reason,
                          flush=True)
                    with open(stop_file, "w") as f:
                        f.write(reason + "\n")
                    return False
            return time.time() < deadline and not os.path.exists(stop_file)

    try:
        model.learn(total_timesteps=10 ** 10, callback=Cb(), reset_num_timesteps=not src)
    finally:
        path = os.path.join(CKPT, "nav", "step_%09d.zip" % model.num_timesteps)
        model.save(path)
        with _atomic_open(path[:-4] + ".json") as f:
            json.dump({"steps": model.num_timesteps, "wind_level": level, "dist": dist, "goal_route": goal_route,
                       "route_margin": route_margin, "heights": heights}, f)
        with _atomic_open(sfile) as f:
            json.dump({"brain": "nav", "running": False, "steps": model.num_timesteps, "checkpoint": path,
                       "t": time.time()}, f)
        pf.close()
        venv.close()


def make_drive(map_name, seed):
    def _f():
        from rl_delivery.env_drive import DriveEnv
        return DriveEnv(map_name, seed=seed)
    return _f


DRIVE_COLS = ["steps", "wall_s", "route_len", "traffic", "reached", "kerb", "collision", "stop_violations",
              "red_violations", "centre_s", "speeding_s", "speed", "p10_speed", "ep_reward"]


def evaluate_drive(model, map_name, route_len, traffic, n=48, seed=8080, a_lat=None):
    # 48 test routes (16 swung +-20 points between evaluations) / 48 経路で評価
    from rl_delivery.env_drive import DriveEnv, A_LAT_MAX
    env = DriveEnv(map_name, seed=seed)
    env.route_len, env.traffic = route_len, traffic
    env.a_lat_max = A_LAT_MAX if a_lat is None else a_lat
    res = []
    for k in range(n):
        obs, _ = env.reset(seed=seed + k)
        while True:
            act, _ = model.predict(obs, deterministic=True)
            obs, _r, te, tr, info = env.step(act)
            if te or tr:
                res.append(info["kpi"])
                break
    return {"route_len": route_len, "traffic": traffic,
            "reached": float(np.mean([r["reached"] for r in res])),
            "kerb": float(np.mean([r["end"] == "kerb" for r in res])),
            "collision": float(np.mean([r["end"] == "collision" for r in res])),
            "stalls": float(np.mean([r.get("stalls", 0) > 0 for r in res])),
            "stop_violations": float(np.mean([r["stop_violation"] for r in res])),
            "red_violations": float(np.mean([r["red_violation"] for r in res])),
            "centre_s": float(np.mean([r["centre_s"] for r in res])),
            "speeding_s": float(np.mean([r["speeding_s"] for r in res])),
            "speed": float(np.mean([r["progress"] / max(r["time_s"], 1.0) for r in res])),
            "p10_speed": float(np.mean([r.get("p10_speed", r["progress"] / max(r["time_s"], 1.0)) for r in res]))}


def train_drive(a):
    import torch
    from stable_baselines3 import PPO
    from stable_baselines3.common.callbacks import BaseCallback
    from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor

    from stable_baselines3 import SAC
    torch.set_num_threads(2)
    os.makedirs(os.path.join(CKPT, "drive"), exist_ok=True)
    venv = VecMonitor(SubprocVecEnv([make_drive(a.map, 7000 + 1000 * a.seed + i) for i in range(a.envs)]))
    # --checkpoint FILE starts from that file, --resume from the newest / 指定ファイルから再開
    resume = getattr(a, "checkpoint", "") or (latest("drive") if a.resume else None)
    route_len, traffic = 150.0, 0
    # grip curriculum (2026-11-16): from 9 m/s2 down to the van's 5 m/s2, 1 m/s2 at a
    # time while >= 60 % of the test routes are reached / グリップを段階的に現実の値へ
    from rl_delivery.env_drive import A_LAT_MAX
    a_lat = 9.0
    algo = a.algo or "sac"
    if algo not in DRIVE_ALGOS:
        raise SystemExit("drive --algo: %s" % "/".join(DRIVE_ALGOS))
    if resume:
        model = algo_class(algo).load(resume, env=venv, device="cpu")
        meta = resume[:-4] + ".json"
        if os.path.exists(meta):
            with open(meta) as f:
                j = json.load(f)
            route_len, traffic = j.get("route_len", 150.0), j.get("traffic", 0)
            a_lat = j.get("a_lat", a_lat)
    else:
        # SAC: tanh-squashed actions (PPO's clipped Gaussian pinned at full brake)
        # SAC（PPO は出力が端に張り付いた）
        model = new_model(algo, venv, a.seed, gamma=0.99)

    def setc():
        venv.env_method("__setattr__", "route_len", route_len)
        venv.env_method("__setattr__", "traffic", traffic)
        venv.env_method("__setattr__", "a_lat_max", a_lat)
    setc()
    prog = os.path.join(RES, "drive_progress.csv")
    new_file = not os.path.exists(prog) or not resume
    pf = open(prog, "w" if new_file else "a", newline="")
    pw = csv.writer(pf)
    if new_file:
        pw.writerow(DRIVE_COLS)
    t0 = time.time()
    deadline = t0 + a.hours * 3600.0
    sfile = os.path.join(RES, "train_state_drive.json")

    class Cb(BaseCallback):
        def __init__(self):
            super().__init__()
            self.next_eval = model.num_timesteps + a.eval_every

        def _on_step(self):
            nonlocal route_len, traffic, a_lat
            if self.num_timesteps >= self.next_eval:
                self.next_eval += a.eval_every
                k = evaluate_drive(self.model, a.map, route_len, traffic, a_lat=a_lat)
                k["a_lat"] = a_lat
                rew = [e["r"] for e in self.model.ep_info_buffer] if self.model.ep_info_buffer else [0]
                pw.writerow([self.num_timesteps, round(time.time() - t0)] + [round(k[c], 3) for c in DRIVE_COLS[2:-1]]
                            + [round(float(np.mean(rew)), 1)])
                pf.flush()
                path = os.path.join(CKPT, "drive", "step_%09d.zip" % self.num_timesteps)
                self.model.save(path)
                with _atomic_open(path[:-4] + ".json") as f:
                    json.dump(dict(k, steps=self.num_timesteps), f)
                # curriculum: longer routes, then more traffic, only when lawful and safe / 合法かつ安全なら難しく
                clean_runs = k["reached"] >= 0.75
                safe_runs = (k.get("kerb", 0.0) + k.get("collision", 0.0) + k.get("stalls", 0.0)) <= 0.10
                lawful_runs = (k["stop_violations"] + k["red_violations"]) < 0.10
                if a_lat > A_LAT_MAX and k["reached"] >= 0.6:
                    a_lat = max(A_LAT_MAX, a_lat - 1.0)            # grip first / まずグリップ
                    setc()
                elif a_lat <= A_LAT_MAX and clean_runs and safe_runs and lawful_runs:
                    if route_len < 800.0:
                        route_len = min(800.0, route_len + 100.0)
                    elif traffic < 6:
                        traffic += 1
                    setc()
                with _atomic_open(sfile) as f:
                    json.dump({"brain": "drive", "running": True, "steps": self.num_timesteps, "route_len": route_len,
                               "traffic": traffic, "a_lat": a_lat, "last": k, "checkpoint": path, "started": t0,
                               "deadline": deadline, "t": time.time()}, f)
                print("[drive] %d steps  grip %.0f m/s2  route %.0f m  traffic %d  reached %.0f%%  kerb %.0f%%  collision %.0f%%  "
                      "stop viol %.2f  red viol %.2f  centre %.1f s  speed %.1f m/s" % (
                          self.num_timesteps, a_lat, route_len, traffic, 100 * k["reached"], 100 * k["kerb"],
                          100 * k["collision"], k["stop_violations"], k["red_violations"], k["centre_s"],
                          k["speed"]), flush=True)
            return time.time() < deadline and not os.path.exists(os.path.join(RES, "STOP_drive"))

    try:
        model.learn(total_timesteps=10 ** 10, callback=Cb(), reset_num_timesteps=not resume)
    finally:
        path = os.path.join(CKPT, "drive", "step_%09d.zip" % model.num_timesteps)
        model.save(path)
        with _atomic_open(path[:-4] + ".json") as f:
            json.dump({"steps": model.num_timesteps, "route_len": route_len, "traffic": traffic, "a_lat": a_lat}, f)
        with _atomic_open(sfile) as f:
            json.dump({"brain": "drive", "running": False, "steps": model.num_timesteps, "t": time.time()}, f)
        pf.close()
        venv.close()


def make_fleet(me, map_name, seed):
    def _f():
        from sb3_contrib.common.wrappers import ActionMasker
        from rl_delivery.env_fleet import PodView, DroneView
        other = os.path.join(CKPT, "fleet_drone" if me == "pod" else "fleet_pod")
        env = (PodView if me == "pod" else DroneView)(map_name, seed=seed, other_dir=other)
        return ActionMasker(env, lambda e: e.action_masks())
    return _f


FLEET_KEYS = ("deliveries_per_h", "f2f_per_h", "drone_per_h", "lead_mean_s", "crashes_per_100", "landing_min",
              "hover_s_per_h", "swaps", "recoveries", "replacements", "stranded", "charges", "takeoff_crash",
              "waiting", "deliveries_at_30", "waiting_at_30", "stranded_at_30", "deliveries_at_72", "waiting_at_72",
              "stranded_at_72")


def evaluate_fleet(pod_path=None, drone_path=None, map_name="OitaKosen", n=4, seed=555, rate=47.0):
    """Whole-fleet KPIs with given brains (None = rules) over n 3-hour episodes at a
    fixed order rate (47/h = the CARLA delivery sim). / 固定の注文数で評価"""
    from sb3_contrib import MaskablePPO
    from rl_delivery.env_fleet import PodView
    from rl_delivery.fleet_rules import rule_pod
    pm = MaskablePPO.load(pod_path, device="cpu") if pod_path else None
    dm = MaskablePPO.load(drone_path, device="cpu") if drone_path else None
    # sampled, like in training: early on the single most likely action is not the
    # brain's behaviour / 学習時と同じく確率的に選ぶ
    other = (lambda o, m: int(dm.predict(o, action_masks=m, deterministic=False)[0])) if dm else None
    res = []
    for k in range(n):
        env = PodView(map_name, seed=seed + k, other=other)
        env.W.rate_fixed = rate
        obs, _ = env.reset(seed=seed + k)
        while True:
            if pm is not None:
                a = int(pm.predict(obs, action_masks=env.action_masks(), deterministic=False)[0])
            else:
                a = rule_pod(env.W, env.cur[1])
            obs, _r, te, tr, info = env.step(a)
            if te or tr:
                res.append(info["kpi"])
                break
    out = {}
    for key in FLEET_KEYS:
        v = [r[key] for r in res if r.get(key) is not None]
        out[key] = float(np.mean(v)) if v else None
    return out


def train_fleet(a):
    """Pod and drone brains in turns: each round trains one brain for
    --round-steps against the other's newest checkpoint (rules at first).
    ポッドとドローンを交互に学習（相手は最新のチェックポイント）。"""
    import torch
    from sb3_contrib import MaskablePPO
    from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor

    torch.set_num_threads(2)
    t0 = time.time()
    deadline = t0 + a.hours * 3600.0
    prog = os.path.join(RES, "fleet_progress.csv")
    new_file = not os.path.exists(prog)
    pf = open(prog, "a", newline="")
    pw = csv.writer(pf)
    if new_file:
        base = evaluate_fleet(map_name=a.map)
        with _atomic_open(os.path.join(RES, "fleet_rule_baseline.json")) as f:
            json.dump(base, f, indent=1)
        pw.writerow(["round", "brain", "steps", "wall_s"] + list(FLEET_KEYS))
        pf.flush()
    sfile = os.path.join(RES, "train_state_fleet.json")
    rnd = 0
    retries = 0
    try:
        while time.time() < deadline and not os.path.exists(os.path.join(RES, "STOP_fleet")):
            me = "pod" if rnd % 2 == 0 else "drone"
            d = os.path.join(CKPT, "fleet_" + me)
            os.makedirs(d, exist_ok=True)
            venv = None
            try:
                venv = VecMonitor(SubprocVecEnv([make_fleet(me, a.map, 5000 + 1000 * a.seed + 100 * rnd + i)
                                                 for i in range(a.envs)]))
                last = latest("fleet_" + me)
                if last:
                    model = MaskablePPO.load(last, env=venv, device="cpu")
                else:
                    model = MaskablePPO("MlpPolicy", venv, n_steps=512, batch_size=1024, n_epochs=6, seed=a.seed,
                                        learning_rate=3e-4, gamma=0.995, gae_lambda=0.95, ent_coef=0.01,
                                        device="cpu", verbose=0, policy_kwargs={"net_arch": [256, 256]})
                # status at the start of every round too (the dashboard showed "stopped",
                # 0 steps and no time left until the first round ended) / ラウンド開始時も状態を書く
                with _atomic_open(sfile) as f:
                    json.dump({"brain": "fleet", "running": True, "round": rnd, "training": me,
                               "steps": model.num_timesteps, "started": t0, "deadline": deadline, "t": time.time()}, f)
                from stable_baselines3.common.callbacks import BaseCallback

                class Stop(BaseCallback):
                    """Stops on the deadline / STOP_fleet; updates the status file about every
                    20k steps so the dashboard's step count moves during a round.
                    期限・停止ファイルで停止、約 2 万ステップごとに状態を更新"""
                    next_w = 0

                    def _on_step(self):
                        if self.num_timesteps >= self.next_w:
                            self.next_w = self.num_timesteps + 20000
                            with _atomic_open(sfile) as f:
                                json.dump({"brain": "fleet", "running": True, "round": rnd, "training": me,
                                           "steps": self.num_timesteps, "started": t0, "deadline": deadline,
                                           "t": time.time()}, f)
                        return time.time() < deadline and not os.path.exists(os.path.join(RES, "STOP_fleet"))
                model.learn(total_timesteps=a.round_steps, reset_num_timesteps=False, callback=Stop())
                path = os.path.join(d, "step_%09d.zip" % model.num_timesteps)
                model.save(path)
                venv.close()
                venv = None
                k = evaluate_fleet(latest("fleet_pod"), latest("fleet_drone"), a.map)
                for rr in (30.0, 72.0):
                    kk = evaluate_fleet(latest("fleet_pod"), latest("fleet_drone"), a.map, n=2, rate=rr)
                    k["deliveries_at_%d" % rr] = kk["deliveries_per_h"]
                    k["waiting_at_%d" % rr] = kk["waiting"]
                    k["stranded_at_%d" % rr] = kk["stranded"]
                pw.writerow([rnd, me, model.num_timesteps, round(time.time() - t0)]
                            + [None if k.get(x) is None else round(k[x], 2) for x in FLEET_KEYS])
                pf.flush()
                with _atomic_open(sfile) as f:
                    json.dump({"brain": "fleet", "running": True, "round": rnd, "training": me, "steps": model.num_timesteps,
                               "last": k, "started": t0, "deadline": deadline, "t": time.time()}, f)
                print("[fleet] round %d (%s, %d steps): %.1f deliveries/h, crashes %.1f/100, lead %.0f s, "
                      "stranded %.1f, hover %.0f s/h" % (rnd, me, model.num_timesteps, k["deliveries_per_h"] or 0,
                                                        k["crashes_per_100"] or 0, k["lead_mean_s"] or 0,
                                                        k["stranded"] or 0, k["hover_s_per_h"] or 0), flush=True)
                rnd += 1
                retries = 0
            except Exception as exc:
                retries += 1
                print("[fleet] worker/round error in round %d (%s): %s (retry %d/3) / ワーカのエラー"
                      % (rnd, me, exc, retries), flush=True)
                if venv is not None:
                    try:
                        venv.close()
                    except Exception:
                        pass
                if retries >= 3:
                    print("[fleet] exceeded 3 retries, stopping / リトライ上限に達したため停止", flush=True)
                    raise
                time.sleep(2.0)
    finally:
        reason = "deadline" if time.time() >= deadline else (
            "stop_file" if os.path.exists(os.path.join(RES, "STOP_fleet")) else "interrupted"
        )
        print("[fleet] stopped (reason: %s, round: %d) / 停止" % (reason, rnd), flush=True)
        with _atomic_open(sfile) as f:
            json.dump({"brain": "fleet", "running": False, "round": rnd, "reason": reason, "t": time.time()}, f)
        pf.close()


def make_mission(map_name, seed):
    def _f():
        from sb3_contrib.common.wrappers import ActionMasker
        from rl_delivery.env_mission import MissionEnv
        return ActionMasker(MissionEnv(map_name, seed=seed), lambda e: e.action_masks())
    return _f


MISSION_KEYS = ("deliveries", "lead_mean_s", "crashes_per_100", "landing_min", "hold_s", "meet_wait_mean_s",
                "queue_end")


def evaluate_mission(model, map_name, n=6, seed=777, rule=False):
    """Mean KPIs over n one-hour episodes (fixed seeds). / ミッションの評価"""
    from rl_delivery.env_mission import MissionEnv, RuleMission
    env = MissionEnv(map_name, seed=seed)
    res = []
    for k in range(n):
        obs, _ = env.reset(seed=seed + k)
        pol = RuleMission(env) if rule else None
        while True:
            if rule:
                act = pol.act(obs)
            else:
                act, _ = model.predict(obs, action_masks=env.action_masks(), deterministic=True)
            obs, _r, te, tr, info = env.step(act)
            if te or tr:
                res.append(info["kpi"])
                break
    out = {}
    for key in MISSION_KEYS:
        v = [r[key] for r in res if r[key] is not None]
        out[key] = float(np.mean(v)) if v else None
    out["crash_why"] = {}
    for r in res:
        for w, c in r["crash_why"].items():
            out["crash_why"][w] = out["crash_why"].get(w, 0) + c
    return out


def train_mission(a):
    import torch
    from sb3_contrib import MaskablePPO
    from stable_baselines3.common.callbacks import BaseCallback
    from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor

    torch.set_num_threads(2)
    os.makedirs(os.path.join(CKPT, "mission"), exist_ok=True)
    venv = VecMonitor(SubprocVecEnv([make_mission(a.map, 2000 + i) for i in range(a.envs)]))
    resume = latest("mission") if a.resume else None
    if resume:
        model = MaskablePPO.load(resume, env=venv, device="cpu")
    else:
        model = MaskablePPO("MlpPolicy", venv, n_steps=1024, batch_size=1024, n_epochs=8, learning_rate=3e-4,
                            gamma=0.995, gae_lambda=0.95, ent_coef=0.01, device="cpu", verbose=0,
                            policy_kwargs={"net_arch": [128, 128]})
    prog = os.path.join(RES, "mission_progress.csv")
    new_file = not os.path.exists(prog) or not resume
    pf = open(prog, "w" if new_file else "a", newline="")
    pw = csv.writer(pf)
    if new_file:
        base = evaluate_mission(None, a.map, rule=True)
        with _atomic_open(os.path.join(RES, "mission_rule_baseline.json")) as f:
            json.dump(base, f, indent=1)
        pw.writerow(["steps", "wall_s"] + list(MISSION_KEYS) + ["ep_reward"])
    t0 = time.time()
    deadline = t0 + a.hours * 3600.0
    sfile = os.path.join(RES, "train_state_mission.json")

    class Cb(BaseCallback):
        def __init__(self):
            super().__init__()
            self.next_eval = model.num_timesteps + a.eval_every

        def _on_step(self):
            if self.num_timesteps >= self.next_eval:
                self.next_eval += a.eval_every
                k = evaluate_mission(self.model, a.map)
                rew = [e["r"] for e in self.model.ep_info_buffer] if self.model.ep_info_buffer else [0]
                pw.writerow([self.num_timesteps, round(time.time() - t0)]
                            + [None if k[x] is None else round(k[x], 2) for x in MISSION_KEYS]
                            + [round(float(np.mean(rew)), 1)])
                pf.flush()
                path = os.path.join(CKPT, "mission", "step_%09d.zip" % self.num_timesteps)
                self.model.save(path)
                with _atomic_open(path[:-4] + ".json") as f:
                    json.dump(dict(k, steps=self.num_timesteps), f)
                with _atomic_open(sfile) as f:
                    json.dump({"brain": "mission", "running": True, "steps": self.num_timesteps, "last": k,
                               "checkpoint": path, "started": t0, "deadline": deadline, "t": time.time()}, f)
                print("[mission] %d steps  deliveries %.1f/h  crashes %.1f/100  lead %.0f s" % (
                    self.num_timesteps, k["deliveries"] or 0, k["crashes_per_100"] or 0, k["lead_mean_s"] or 0),
                    flush=True)
            return time.time() < deadline and not os.path.exists(os.path.join(RES, "STOP_mission"))

    try:
        model.learn(total_timesteps=10 ** 10, callback=Cb(), reset_num_timesteps=not resume)
    finally:
        path = os.path.join(CKPT, "mission", "step_%09d.zip" % model.num_timesteps)
        model.save(path)
        with _atomic_open(sfile) as f:
            json.dump({"brain": "mission", "running": False, "steps": model.num_timesteps, "checkpoint": path,
                       "t": time.time()}, f)
        pf.close()
        venv.close()


def make_porter(map_name, seed, dist, ped_obs=False, hub_geom="practice", ped_yield=1.0):
    def _f():
        from rl_delivery.env_porter import PorterEnv
        return PorterEnv(map_name, seed=seed, dist=dist, ped_obs=ped_obs, hub_geom=hub_geom, ped_yield=ped_yield)
    return _f


def evaluate_porter(model, map_name, dist, n=24, seed=777, rule=False, hub_geom="practice", ped_yield=1.0):
    """Fixed test trips (n/3 door, lobby, return) at a distance cap; ``rule`` scores the
    baseline instead (rule_policy, never in control of the brain). Outcome shares and
    behaviour per trip. / 固定の試験（扉・ロビー・帰還）で成果を測る"""
    from rl_delivery.env_porter import MODES, rule_policy, env_for
    env = env_for(None if rule else model, map_name, seed=seed, dist=dist, hub_geom=hub_geom,
                  ped_yield=ped_yield)
    out = {"success": 0.0, "door": 0.0, "lobby": 0.0, "return": 0.0, "hit_pedestrian": 0.0, "stuck": 0.0,
           "timeout": 0.0, "road_s": 0.0, "red_s": 0.0, "lawn_s": 0.0, "bumps": 0.0, "near_s": 0.0, "wrong": 0.0,
           "time_s": 0.0}
    per = {m: [0, 0] for m in MODES}
    for k in range(n):
        mode = MODES[k % 3]
        obs, _ = env.reset(seed=seed + k, options={"mode": mode})
        state, start = None, np.ones((1,), dtype=bool)
        while True:
            if rule:
                act = rule_policy(env)
            else:
                act, state = model.predict(obs[None], state=state, episode_start=start, deterministic=True)
                act = act[0]
            start = np.zeros((1,), dtype=bool)
            obs, r, d, t, info = env.step(act)
            if d or t:
                break
        per[mode][1] += 1
        per[mode][0] += int(info["success"])
        out["success"] += info["success"] / n
        if info["outcome"] in ("hit_pedestrian", "stuck", "timeout"):
            out[info["outcome"]] += 1.0 / n
        for key in ("road_s", "red_s", "lawn_s", "bumps", "near_s", "wrong"):
            out[key] += info[key] / n
        out["time_s"] += info["steps"] * 0.25 / n
    for m in MODES:
        out[m] = per[m][0] / max(per[m][1], 1)
    return out


def train_porter(a):
    """Porter bots (the LMH-3 hub's Mini Delivery Pods): one driving brain shared by
    the three bots, pure RL on the sidewalks (env_porter.py). RecurrentPPO; the
    curriculum lengthens the trips (straight-line cap) when 70 % succeed.
    ポーター走行ブレイン（純粋 RL）。成功率 70 % で距離を伸ばす。"""
    from sb3_contrib import RecurrentPPO
    from stable_baselines3.common.callbacks import BaseCallback
    from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor
    import torch
    torch.set_num_threads(4)
    os.makedirs(os.path.join(CKPT, "porter"), exist_ok=True)
    resume = (a.checkpoint or latest("porter")) if a.resume else None
    dist = a.dist or 30.0
    if resume and os.path.exists(resume[:-4] + ".json"):
        with open(resume[:-4] + ".json") as f:
            j = json.load(f)
        if not a.dist:
            dist = j.get("dist", dist)
        if j.get("ped_obs") and not a.ped_obs:
            # the brain has the four pedestrian inputs: keep them / 再開元は歩行者入力あり：維持
            print("[porter] checkpoint has ped_obs: keeping it on / 再開元に合わせ ped_obs を維持", flush=True)
            a.ped_obs = True
        if not a.hub_geom:
            a.hub_geom = j.get("hub_geom", "practice")      # keep the checkpoint's hub / 再開元のハブ形状
        if a.ped_yield is None:
            a.ped_yield = j.get("ped_yield", 1.0)
    a.hub_geom = a.hub_geom or "practice"
    a.ped_yield = 1.0 if a.ped_yield is None else a.ped_yield
    print("[porter] hub geometry %s, pedestrians yielding %.0f %% / ハブ形状・よける歩行者" % (a.hub_geom, 100 * a.ped_yield),
          flush=True)
    venv = VecMonitor(SubprocVecEnv([make_porter(a.map, 5000 + a.seed * 100 + i, dist, a.ped_obs, a.hub_geom, a.ped_yield)
                                     for i in range(a.envs)]))
    if resume:
        model = RecurrentPPO.load(resume, env=venv, device="cpu")
        if a.lr:                                   # a smaller step after a collapse / 崩壊後は学習率を下げる
            model.learning_rate = a.lr
            model.lr_schedule = lambda _: a.lr
        if a.ent_coef is not None:                 # load() keeps the file's otherwise / 指定時は上書き
            model.ent_coef = float(a.ent_coef)
    else:
        model = RecurrentPPO("MlpLstmPolicy", venv, n_steps=512, batch_size=4096, n_epochs=5,
                             learning_rate=a.lr or 3e-4, gamma=0.995, gae_lambda=0.95,
                             ent_coef=0.005 if a.ent_coef is None else a.ent_coef, clip_range=0.2,
                             device="cpu", verbose=0, seed=a.seed,
                             policy_kwargs={"lstm_hidden_size": 256, "net_arch": [256, 256]})
    def _porter_state(**kw):                      # its own status file (the dashboard reads it) / 専用の状態ファイル
        kw["t"] = time.time()
        p = os.path.join(RES, "train_state_porter.json")
        with open(p + ".tmp", "w") as f:
            json.dump(kw, f, default=float)
        os.replace(p + ".tmp", p)

    prog = os.path.join(RES, "porter_progress.csv")
    new_file = not os.path.exists(prog) or not resume
    pf = open(prog, "w" if new_file else "a", newline="")
    pw = csv.writer(pf)
    cols = ["success", "door", "lobby", "return", "hit_pedestrian", "stuck", "timeout", "road_s", "red_s",
            "lawn_s", "bumps", "near_s", "wrong", "time_s"]
    if new_file:
        pw.writerow(["steps", "wall_s", "map", "dist"] + cols + ["rule_success", "ep_reward"])
    t0 = time.time()
    deadline = t0 + a.hours * 3600.0
    rule_cache = {}

    class Cb(BaseCallback):
        def __init__(self):
            super().__init__()
            self.next_eval = model.num_timesteps + a.eval_every

        def _on_step(self):
            nonlocal dist
            if self.num_timesteps >= self.next_eval:
                self.next_eval += a.eval_every
                k = evaluate_porter(self.model, a.map, dist, n=36, hub_geom=a.hub_geom, ped_yield=a.ped_yield)
                key = round(dist, 1)
                if key not in rule_cache:
                    rule_cache[key] = evaluate_porter(None, a.map, dist, n=36, rule=True, hub_geom=a.hub_geom,
                                                     ped_yield=a.ped_yield)["success"]
                rew = [e["r"] for e in self.model.ep_info_buffer] if self.model.ep_info_buffer else [0]
                pw.writerow([self.num_timesteps, round(time.time() - t0), a.map, round(dist, 1)]
                            + [round(k[c], 3) for c in cols] + [round(rule_cache[key], 3), round(float(np.mean(rew)), 1)])
                pf.flush()
                path = os.path.join(CKPT, "porter", "step_%09d.zip" % self.num_timesteps)
                self.model.save(path)
                with _atomic_open(path[:-4] + ".json") as f:
                    json.dump(dict(k, steps=self.num_timesteps, dist=dist, map=a.map, rule_success=rule_cache[key],
                                   ped_obs=a.ped_obs, hub_geom=a.hub_geom, ped_yield=a.ped_yield), f)
                if k["success"] >= 0.7 and dist < a.dist_max:          # longer trips / 距離を伸ばす
                    dist = min(a.dist_max, dist * 1.3)
                    self.training_env.env_method("__setattr__", "dist", dist)
                _porter_state(brain="porter", running=True, steps=self.num_timesteps, dist=dist, last=k,
                            checkpoint=path, started=t0, deadline=deadline, map=a.map)
                print("[train] porter %d steps  dist %.0f m  success %.0f%% (door %.0f lobby %.0f dock %.0f)  "
                      "rule %.0f%%  hit %.0f%%  road %.1f s  red %.1f s" % (
                          self.num_timesteps, dist, 100 * k["success"], 100 * k["door"], 100 * k["lobby"],
                          100 * k["return"], 100 * rule_cache[key], 100 * k["hit_pedestrian"], k["road_s"],
                          k["red_s"]), flush=True)
            return time.time() < deadline and not os.path.exists(os.path.join(RES, "STOP_porter"))

    _porter_state(brain="porter", running=True, steps=model.num_timesteps, dist=dist, started=t0, deadline=deadline,
                map=a.map)
    try:
        model.learn(total_timesteps=10 ** 10, callback=Cb(), reset_num_timesteps=not resume)
    finally:
        path = os.path.join(CKPT, "porter", "step_%09d.zip" % model.num_timesteps)
        model.save(path)
        with _atomic_open(path[:-4] + ".json") as f:
            json.dump({"steps": model.num_timesteps, "dist": dist, "map": a.map, "ped_obs": a.ped_obs,
                       "hub_geom": a.hub_geom, "ped_yield": a.ped_yield}, f)
        _porter_state(brain="porter", running=False, steps=model.num_timesteps, dist=dist, checkpoint=path, map=a.map)
        pf.close()
        venv.close()


ENV_MODULE = {"fleet": "rl_delivery.env_fleet", "drive": "rl_delivery.env_drive", "nav": "rl_delivery.env_nav",
              "mission": "rl_delivery.env_mission", "flight": "rl_delivery.env_flight",
              "porter": "rl_delivery.env_porter"}


def _record_run(a, phase, run_id=None, started=None):
    """Research record (rl_delivery/research/runs/<run_id>/ + runs_live.csv): the
    config snapshot at the start (arguments, reward / world constants of the env
    module, git commit), the progress file and end time at the end.
    研究記録：開始時の設定（報酬定数・コミット）と終了時の進捗。"""
    import importlib
    import subprocess
    rdir = os.path.join(HERE, "research", "runs") if not getattr(a, "tag", "") else os.path.dirname(a.run_dir)
    os.makedirs(rdir, exist_ok=True)
    if phase == "start":
        run_id = os.path.basename(a.run_dir) if getattr(a, "tag", "") else \
            "%s_%s" % (a.brain, time.strftime("%Y%m%d_%H%M%S"))
        consts = {}
        try:
            mod = importlib.import_module(ENV_MODULE[a.brain])
            consts = {k: v for k, v in vars(mod).items()
                      if k.isupper() and isinstance(v, (int, float, str, tuple, list))}
        except Exception as exc:                      # never block training / 学習は止めない
            consts = {"error": str(exc)}
        try:
            commit = subprocess.run(["git", "-C", HERE, "rev-parse", "--short", "HEAD"], capture_output=True,
                                    text=True, timeout=5).stdout.strip()
            dirty = bool(subprocess.run(["git", "-C", HERE, "status", "--porcelain", "--", "."], capture_output=True,
                                        text=True, timeout=5).stdout.strip())
        except Exception:
            commit, dirty = "", None
        os.makedirs(os.path.join(rdir, run_id), exist_ok=True)
        with _atomic_open(os.path.join(rdir, run_id, "config.json")) as f:
            json.dump({"run_id": run_id, "args": vars(a), "started": time.strftime("%Y-%m-%d %H:%M:%S"),
                       "git_commit": commit, "uncommitted_changes": dirty, "env_constants": consts}, f, indent=1,
                      default=str)
        return run_id, time.time()
    prog = os.path.join(RES, "%s_progress.csv" % a.brain)
    if os.path.exists(prog):
        import shutil
        shutil.copy(prog, os.path.join(rdir, run_id, "progress.csv"))
    live = os.path.join(HERE, "research", "runs_live.csv")
    new = not os.path.exists(live)
    with open(live, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["run_id", "brain", "resume", "hours", "envs", "started", "ended", "wall_h", "config"])
        w.writerow([run_id, a.brain, a.resume, a.hours, a.envs,
                    time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(started)),
                    time.strftime("%Y-%m-%d %H:%M:%S"), round((time.time() - started) / 3600.0, 2),
                    "runs/%s/config.json" % run_id])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--brain", choices=["flight", "mission", "nav", "fleet", "drive", "porter"], default="flight")
    ap.add_argument("--round-steps", type=int, default=200000)
    ap.add_argument("--map", default="OitaKosen")
    ap.add_argument("--hours", type=float, default=3.0)
    ap.add_argument("--envs", type=int, default=16)
    ap.add_argument("--eval-every", type=int, default=100000)
    ap.add_argument("--resume", action="store_true")
    ap.add_argument("--algo", default="", help="nav: %s; drive: %s; fleet: maskable_ppo" % (
        "/".join(NAV_ALGOS), "/".join(DRIVE_ALGOS)))
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--dist", type=float, default=0.0, help="Override curriculum distance (m)")
    ap.add_argument("--geo-progress", action="store_true",
                    help="nav: progress reward measured round the no-fly zones (shortest legal path) / 迂回距離で進捗を測る")
    ap.add_argument("--goal-route", action="store_true",
                    help="nav: the goal in the observation points at the next corner of the shortest legal path "
                         "round the no-fly zones (same size, resumable) / 観測の目標を迂回経路の次の角に")
    ap.add_argument("--route-margin", type=float, default=None,
                    help="nav: GeoRoute corners this far outside the no-fly zones in m (default: the resumed "
                         "checkpoint's, else 1.0 = the old value); stored in the checkpoint JSON, the CARLA "
                         "bridge reads it / 経路の角の区域からの余白 [m]（チェックポイント JSON に保存）")
    ap.add_argument("--detour-share", type=float, default=0.0,
                    help="nav: share of practice trips whose straight line crosses a no-fly zone (0-1) / 迂回練習の割合")
    ap.add_argument("--wind-level", type=float, default=None, help="Override wind level (0.0-1.0)")
    ap.add_argument("--ped-obs", action="store_true", help="porter: four extra pedestrian inputs (nearest distance, "
                    "closing speed, time to contact, in my path) / 歩行者の追加観測")
    ap.add_argument("--dist-max", type=float, default=800.0, help="porter: longest trips of the curriculum (m) "
                    "/ ポーターの最長距離")
    ap.add_argument("--hub-geom", default="", choices=["", "practice", "lmh3"],
                    help="porter: hub in the practice world, practice (bays 1.0 m apart) or lmh3 (the real LMH-3, "
                         "0.66 m); default: the resumed checkpoint's, else practice / ポーターのハブ形状")
    ap.add_argument("--ped-yield", type=float, default=None,
                    help="porter: share of pedestrians that stop / step aside for the bot, the rest walk on like "
                         "CARLA's walkers (default: the resumed checkpoint's, else 1.0) / よける歩行者の割合")
    ap.add_argument("--checkpoint", default="", help="nav: start from this checkpoint file (not the newest) "
                    "/ 指定チェックポイントから再開")
    ap.add_argument("--ent-coef", type=float, default=None, help="nav (PPO): entropy bonus, default 0.005 "
                    "(0 let the 2026-11 run collapse) / 探索ボーナス")
    ap.add_argument("--lr", type=float, default=0.0, help="override the learning rate / 学習率の上書き")
    ap.add_argument("--log-std-min", type=float, default=-2.0, help="nav (PPO): floor of the policy's log_std, "
                    "keeps exploration alive / 探索ノイズの下限")
    ap.add_argument("--heights", default=None,
                    help="nav: height-map variant, e.g. 1m (rl_delivery/maps/<Map>_heights_1m.npz from "
                         "prepare_heights --cell 1); default: the resumed checkpoint's, else the 2 m grid; stored "
                         "in the checkpoint JSON, the CARLA bridge reads it / 高さ地図の種類（JSON に保存）")
    ap.add_argument("--carla-share", type=float, default=0.0,
                    help="nav: share of practice trips set up like CARLA's LastMile missions (start after the "
                         "scripted climb, high meeting point, CARLA's arrival rule) / CARLA 型任務の割合")
    ap.add_argument("--carla-trips", default="",
                    help="nav: trips.jsonl file(s) (comma-separated) from delivery_sim --nav-record used by half "
                         "of the CARLA-style trips / CARLA で記録した任務")
    ap.add_argument("--tag", default="", help="experiment name: the run gets its own folder "
                    "research/exp/<tag>/<run_id>/ (checkpoints, progress, state, STOP file)")
    a = ap.parse_args()
    if a.tag:
        # an experiment run never touches the main brains' checkpoints / 本番のチェックポイントに触れない
        global CKPT, RES, STATE
        rid = "%s_%s_s%d_%s" % (a.brain, a.algo or "default", a.seed, time.strftime("%Y%m%d_%H%M%S"))
        base = os.path.join(HERE, "research", "exp", a.tag, rid)
        CKPT, RES = os.path.join(base, "checkpoints"), base
        STATE = os.path.join(RES, "train_state.json")
        os.makedirs(CKPT, exist_ok=True)
        a.run_dir = base
    stop = os.path.join(RES, "STOP" if a.brain == "flight" else "STOP_" + a.brain)
    if os.path.exists(stop):
        os.remove(stop)
    run_id, started = _record_run(a, "start")
    try:
        _dispatch(a)
    finally:
        _record_run(a, "end", run_id, started)


def _dispatch(a):
    if a.brain == "fleet":
        train_fleet(a)
    elif a.brain == "drive":
        train_drive(a)
    elif a.brain == "mission":
        train_mission(a)
    elif a.brain == "nav":
        train_nav(a)
    elif a.brain == "porter":
        train_porter(a)
    else:
        train_flight(a)


if __name__ == "__main__":
    main()

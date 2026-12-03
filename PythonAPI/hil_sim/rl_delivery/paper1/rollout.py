"""Rollout-assisted recovery for Paper 1: B4 (proposed) and B5 (no learning).

At a drone's recovery decision the method copies the world, plays each candidate
option a few minutes forward in the copy, scores the imagined futures with the
training reward (rl_delivery/paper1/env.py REWARD) and picks the best one.

- **B4** (rollout + critic + prior): candidates = the top-K options of the trained
  B2 policy (its prior), the other drones' later decisions in the copy are made by
  B2 (the continuation), and the end of each rollout is scored by B2's critic V.
  If the rollouts do not finish within the deadline, B4 falls back to B2's choice.
- **B5** (fixed continuation, no network): every feasible option is a candidate, the
  continuation is the B0 rule, no critic (a longer horizon instead). B4 vs B5 shows
  whether the learned parts are needed at all.

Honesty rules for the imagined futures (they must not see the real future):
each copy gets fresh random seeds (orders, wind gusts, crash draws), the next order
arrival is re-drawn, and crash outcomes already drawn for flights in the air are
removed (assumed none). Seeds come from (decision time, drone, sample), so a run is
reproducible, and every candidate sees the same samples (common random numbers).

Paper 1 のロールアウト手法：B4（提案：事前分布＋継続方策＋評価関数に B2 を使う）と
B5（学習なし：継続は B0 ルール）。判断時に世界を複製し、各候補を数分先まで再生して
報酬で採点する。複製は本当の未来を知らない（乱数を新たに与え、飛行中の墜落結果は消す）。
"""
import copy
import math
import time
import types
import zlib

import numpy as np

from rl_delivery import env_fleet as F
from rl_delivery.paper1 import env as E

# attributes that change during an episode: copied for each rollout; everything
# else (map, roads, buildings, route caches, settings) is shared with the real world
# エピソード中に変わる属性（複製する）。地図・道路・経路キャッシュなどは共有する。
DYNAMIC = ("drones", "pods", "orders", "stations", "k", "p1", "next_order", "oid", "requests",
           "decisions", "events", "reward", "rng", "t", "wind", "wind_hist", "rain", "rain_target",
           "rate", "rate_fixed", "outage_station", "log")


def _rebind(obj, memo):
    """Copy a value; a function (an arrival callback) is rebuilt with its captured
    world / pod / order replaced by their copies. / 関数は複製先に結び直す"""
    if isinstance(obj, types.FunctionType):
        key = id(obj)
        if key in memo:
            return memo[key]
        cells = None
        if obj.__closure__:
            cells = tuple(types.CellType(_rebind(c.cell_contents, memo)) for c in obj.__closure__)
        f = types.FunctionType(obj.__code__, obj.__globals__, obj.__name__,
                               _rebind(obj.__defaults__, memo) if obj.__defaults__ else None, cells)
        f.__kwdefaults__ = obj.__kwdefaults__
        memo[key] = f
        return f
    if isinstance(obj, types.MethodType):
        return types.MethodType(obj.__func__, _rebind(obj.__self__, memo))
    if isinstance(obj, tuple):
        return tuple(_rebind(x, memo) for x in obj)
    return copy.deepcopy(obj, memo)


def clone_world(w, seed, robust_sd=0.0):
    """An independent copy of the world for imagining, with fresh randomness. The copy runs on what the
    method believes: the world's forecast error (stress fc_err: pod travel times, demand), and with
    ``robust_sd`` > 0 an extra relative error drawn per imagined future (robust rollouts, 2026-12-02).
    想像用の独立した複製（乱数は新しく与える）。手法が信じる値（予測誤差）で動き、robust_sd > 0 なら
    想像ごとに誤差を加える（頑健なロールアウト）。"""
    c = copy.copy(w)                                     # shares the static parts / 静的部分は共有
    memo = {id(w): c}
    if getattr(w, "wind", None) is not None and getattr(w.wind, "grid", None) is not None:
        memo[id(w.wind.grid)] = w.wind.grid
    for name in DYNAMIC:
        if hasattr(w, name):
            setattr(c, name, copy.deepcopy(getattr(w, name), memo))
    for d in c.drones:                                   # arrival callbacks -> the copy / 到着処理を結び直す
        for k, v in list(d.items()):
            if callable(v):
                d[k] = _rebind(v, memo)
        d.pop("pending_crash", None)                     # hidden: not known in advance / 墜落は事前に分からない
    for r in c.requests:
        for k, v in list(r.items()):
            if callable(v):
                r[k] = _rebind(v, memo)
    c.log, c.events = None, []
    c.rng = np.random.default_rng(seed)
    if getattr(c, "wind", None) is not None and hasattr(c.wind, "rng"):
        c.wind.rng = np.random.default_rng(seed + 7919)
    b = dict(getattr(w, "belief", None) or {"traffic": 1.0, "rate": 1.0, "wind": 1.0})
    if robust_sd > 0:
        g = np.random.default_rng(seed + 15485863)
        for k in ("traffic", "rate"):
            b[k] *= float(np.exp(np.clip(g.normal(0.0, robust_sd), -3 * robust_sd, 3 * robust_sd)))
    if b["traffic"] != 1.0 or b["rate"] != 1.0:
        # the copy's truth = the belief: travel times scale with the believed traffic, orders come at the
        # believed rate / 複製では信じた値が真実：走行時間と注文の頻度
        c.sc = dict(c.sc, traffic=float(c.sc.get("traffic", 1.0)) * b["traffic"])
        for pod in c.pods:
            if pod.get("drive") is not None:
                pod["drive"]["t_left"] *= b["traffic"]
        c.order_gap = (c.order_gap[0] / b["rate"], c.order_gap[1] / b["rate"])
    c.belief = {"traffic": 1.0, "rate": 1.0, "wind": b["wind"]}
    burst = int(c.sc.get("burst", 1))
    for z in list(c.next_order):                         # the next arrival is not known / 次の注文時刻は未知
        c.next_order[z] = c.t + burst * float(c.rng.uniform(*c.order_gap))
    return c


def _seed(t, drone, j, base):
    return zlib.crc32(("%d|%d|%d|%d" % (int(round(t * 10)), drone, j, base)).encode()) & 0x7FFFFFFF


class RolloutMethod(object):
    """B4 / B5. ``model`` = a trained B2 (MaskablePPO) for B4, None for B5.
    B4/B5 のロールアウト手法。"""

    def __init__(self, name, model=None, top_k=3, samples=4, horizon_s=600.0, gamma=0.99,
                 deadline_s=20.0, base_seed=0, world_name="v2", max_steps=None, margin_se=None,
                 fixed_time=False, prior_gate=None, obs_mode="base", sched=False, fleet_w=None, robust_sd=0.0):
        self.name = name
        # sched (2026-12-02, fleet-aware predictive recovery scheduling, B4S / B4FS): every feasible
        # meeting option (this stop, next stop, the stop after) is always imagined, besides the policy's
        # top-K; fleet_w: extra fleet terms in the imagined score per minute over the look-ahead:
        # {"order": per order-minute of waiting parcels, "pod": per minute the pod stands at its
        # meeting point waiting for drones} (the training reward has neither)
        # sched：合流の全候補（この・次の・次の次の停車地）を常に想像する。fleet_w：想像の採点に加える
        # 艦隊の項（待ち注文の延べ分、合流地点で機体を待つポッドの分。学習の報酬には無い）
        self.sched, self.fleet_w = sched, dict(fleet_w or {})
        # robust_sd: relative forecast error sampled in each imagined future (travel time, demand), so the
        # choice holds up when the forecasts are wrong (evaluation point 6) / 想像ごとの予測誤差（頑健性）
        self.robust_sd = float(robust_sd or 0.0)
        # obs_mode: the observation the prior / critic / continuation network reads: "base" (B2's,
        # for B4) or "forecast" (B3's, for B4F) / ネットワークが読む観測（B4 は base、B4F は forecast）
        self.obs_mode = obs_mode
        self.model = model
        self.learned = model is not None
        self.top_k, self.samples, self.horizon_s = top_k, samples, horizon_s
        self.gamma, self.deadline_s, self.base_seed = gamma, deadline_s, base_seed
        self.world_name = world_name
        # max_steps: cap on decisions per rollout (incl. this one); margin_se: B4 keeps
        # B2's choice unless another candidate is better by more than margin_se
        # standard errors of the paired difference. / 打ち切り判断数と信頼性の条件
        self.max_steps, self.margin_se = max_steps, margin_se
        # fixed_time: every option's rollout ends at exactly t + horizon and the critic
        # scores the state then (no uneven look-ahead); prior_gate: keep B2's choice
        # without rollouts when B2 gives it at least this probability
        # fixed_time：全候補を同じ時刻で打ち切る。prior_gate：B2 が十分確かなら想像しない
        self.fixed_time, self.prior_gate = fixed_time, prior_gate
        self._env = None
        if self.learned:
            import torch
            torch.set_num_threads(1)                       # one core per evaluation worker / 1 ワーカー 1 コア

    # -- the learned parts (B4) / 学習済みの部分
    def _policy_parts(self, obs, mask):
        import torch
        with torch.no_grad():
            t = torch.as_tensor(obs[None, :], dtype=torch.float32)
            dist = self.model.policy.get_distribution(t, action_masks=mask[None, :])
            probs = dist.distribution.probs[0].cpu().numpy()
        return probs

    def _value(self, obs):
        import torch
        with torch.no_grad():
            t = torch.as_tensor(obs[None, :], dtype=torch.float32)
            return float(self.model.policy.predict_values(t)[0, 0])

    def _continue(self, env):
        """The continuation's choice at a later decision inside a rollout. / 継続方策"""
        mask = env.action_masks()
        if self.learned:
            obs = env._obs()
            return int(self.model.predict(obs, action_masks=mask, deterministic=True)[0])
        from rl_delivery.paper1.methods import B0NearestFeasibleQueue
        w, d = env.world, env.cur[1]
        opt, _info = B0NearestFeasibleQueue().decide(w, d)  # counts only inside the copy / 複製内のみ
        return w.options(d).index(opt)

    def _rollout(self, world, d, opt, seed):
        """Imagined return of choosing option ``opt`` (kind, i) now. / この選択の想像上の収益"""
        if self._env is None:
            self._env = E.Paper1RecoveryEnv(obs_mode=self.obs_mode, world=self.world_name)
        env = self._env
        c = clone_world(world, seed, self.robust_sd)
        cd = c.drones[d["id"]]
        env.world, env.cur, env._acc_not_ready = c, ("drone", cd, F.D_AFTER), 0.0
        t_end = c.t + self.horizon_s
        if self.fixed_time:
            c.t_stop = min(t_end, F.EP_S)
        w0 = (c.p1.get("order_wait_s", 0.0), c.p1.get("pod_wait_s", 0.0))
        # the first step by option (it may be a scheduler-only option, e.g. the stop after next)
        # 最初の一手は選択肢で実行（計画専用の候補もある）
        s0 = env._snap()
        c.recover(cd, opt)
        env.cur = env._advance()
        r = env._reward(s0)
        term = env.cur is None
        ret, disc, n = r, self.gamma, 1
        while not term and env.cur is not None and c.t < t_end and (self.max_steps is None or n < self.max_steps):
            n += 1
            _obs, r, term, _tr, _info = env.step(self._continue(env))
            ret += disc * r
            disc *= self.gamma
        if self.fleet_w:
            ret -= (self.fleet_w.get("order", 0.0) * (c.p1.get("order_wait_s", 0.0) - w0[0])
                    + self.fleet_w.get("pod", 0.0) * (c.p1.get("pod_wait_s", 0.0) - w0[1])) / 60.0
        if self.fixed_time:
            if self.learned and c.t >= c.t_stop - 1e-6 and c.t < F.EP_S:
                # stopped at the common end time: the critic scores the state from the
                # deciding drone's view / 共通の終了時刻で、判断したドローンの視点から評価
                ret += disc * self._value(E.make_obs(c, cd, self.obs_mode))
            return ret, c.t
        if self.learned and not term and env.cur is not None:
            ret += disc * self._value(env._obs())          # the critic scores the rest / 残りは評価関数
        return ret, c.t

    # -- the method interface (evaluate.py) / 評価ハーネス用
    def decide(self, world, d):
        t0 = time.perf_counter()
        n_base = len(world.options(d))                      # the policy's options / 方策の選択肢数
        opts = world.sched_options(d) if self.sched else world.options(d)
        est = [world.estimate(d, o) for o in opts]
        mask = np.array([e["feasible"] for e in est], bool)
        fallback = not mask.any()
        if fallback:
            stn = [k for k, o in enumerate(opts) if o[0] == "station"]
            mask[stn[int(np.argmax([est[k].get("batt_arrive", -1e9) for k in stn]))]] = True
            world.p1["fallbacks"] += 1
        obs = E.make_obs(world, d, self.obs_mode)
        prior = None
        if self.learned:
            base_mask = mask[:n_base].copy()
            if not base_mask.any():                         # only a scheduler option is feasible / 計画専用のみ可
                base_mask[:] = feasibility_fallback(world, d, n_base)
            prior = self._policy_parts(obs, base_mask)
            ranked = [int(a) for a in np.argsort(-prior) if base_mask[a]]
            cands = ranked[:self.top_k]
            policy_choice = ranked[0]
        else:
            cands = [int(a) for a in np.flatnonzero(mask)]
            # B5's base choice = B0's (shortest estimated time to ready among the
            # feasible options), used only by the confident-override variant
            # B5 の基準選択 = B0 の選択（信頼性条件つきの変種でのみ使う）
            policy_choice = min(cands, key=lambda k: (est[k].get("ready_s", math.inf), k))
        q = {}
        timed_out = False
        gated = bool(self.learned and self.prior_gate is not None and prior[policy_choice] >= self.prior_gate)
        if gated:
            cands = [policy_choice]                         # B2 is sure: no rollouts / B2 が確かなら想像しない
        if self.sched:
            # the scheduler always imagines every feasible meeting option (fleet-aware), even when
            # the policy is sure / 計画は合流の全候補を常に想像する（方策が確かでも）
            cands = cands + [k for k, o in enumerate(opts) if o[0] == "pod" and mask[k] and k not in cands]
        if len(cands) > 1:
            for j in range(self.samples):
                seed = _seed(world.t, d["id"], j, self.base_seed)
                for a in cands:
                    if time.perf_counter() - t0 > self.deadline_s:
                        timed_out = True
                        break
                    q.setdefault(a, []).append(self._rollout(world, d, opts[a], seed)[0])
                if timed_out:
                    break
        rounds = min((len(q.get(k, [])) for k in cands), default=0)
        if self.sched and timed_out and rounds >= 2:
            # anytime (B4S / B4FS): decide from the sampling rounds finished before the deadline
            # 期限内に終えた回数分の想像で判断する
            q = {k: v[:rounds] for k, v in q.items()}
            timed_out = False
            world.p1["rollout_partial"] = world.p1.get("rollout_partial", 0) + 1
        complete = [a for a in cands if len(q.get(a, [])) == len(q.get(cands[0], [])) and q.get(a)]
        if len(cands) == 1:
            a = cands[0]
        elif timed_out:
            a = policy_choice                               # deadline: B2's own choice / 期限切れは B2 の選択
        else:
            a = max(complete, key=lambda k: (float(np.mean(q[k])), -cands.index(k)))
            if self.margin_se is not None and a != policy_choice and policy_choice in complete:
                # override B2 only when the rollouts are confident (paired samples)
                # B2 の選択を覆すのはロールアウトが確かな場合だけ
                diff = np.array(q[a]) - np.array(q[policy_choice])
                se = float(diff.std(ddof=1) / math.sqrt(len(diff))) if len(diff) > 1 else float("inf")
                if not float(diff.mean()) > self.margin_se * se:
                    a = policy_choice
        if timed_out:
            world.p1["rollout_timeouts"] = world.p1.get("rollout_timeouts", 0) + 1
        ms = (time.perf_counter() - t0) * 1000.0
        info = {"mask": [bool(m) for m in mask], "mask_reasons": [e["reason"] for e in est],
                "candidates": [e["option"] for e in est], "rollout_set": [est[k]["option"] for k in cands],
                "q": {est[k]["option"]: round(float(np.mean(v)), 3) for k, v in q.items()},
                "prior": None if prior is None else [round(float(p), 3) for p in prior],
                "policy_choice": est[policy_choice]["option"],
                "agrees_with_policy": bool(a == policy_choice),
                "fallback": fallback, "timed_out": timed_out, "gated": gated, "rollout_ms": round(ms, 1),
                "score_ready_s": [round(e["ready_s"], 1) if "ready_s" in e else None for e in est],
                "predicted_ready_s": round(est[a].get("ready_s", float("nan")), 1)}
        return opts[a], info


def feasibility_fallback(world, d, n_base):
    """B0's fallback over the policy's options: the charger with the most battery on arrival.
    方策の選択肢での退避先（到着時の電池が最も多い充電器）"""
    opts = world.options(d)[:n_base]
    m = np.zeros(n_base, bool)
    stn = [k for k, o in enumerate(opts) if o[0] == "station"]
    m[stn[int(np.argmax([world.estimate(d, opts[k]).get("batt_arrive", -1e9) for k in stn]))]] = True
    return m


# Fleet-aware predictive recovery scheduling (2026-12-02, user: "Fleet-Aware Predictive Recovery
# Scheduling for Multi-Drone Last-Mile Delivery"): B4S = on B2, B4FS = on B3 (the proposed method).
# Same rollouts as B4 / B4F plus: every meeting option incl. the stop after next is imagined, and the
# score adds the fleet terms FLEET_W. Settings chosen on the validation days only.
# 艦隊考慮の予測的回収計画：B4S（B2 上）、B4FS（B3 上、提案）。設定は検証日のみで選ぶ。
# Validation (tuning_b4fs_validation.log, 210 paired days): the extra fleet terms did not help (S0 none: on-time
# +0.73 vs B3, ready -60 s, unresolved 1.25 %; S1 0.05: +0.70, -50 s, 1.56 %; S2 0.1: +0.74, -61 s, but failures
# 3.08 %), nor robust rollouts (R1 sd 0.15: +0.54, -37 s; with 30 % forecast error R1 +0.84 = S1 +0.87). Chosen:
# S0 = no extra terms, no robust sampling (the training reward is already fleet-level). / 検証の結果、追加項なし
FLEET_W = {}
# deadline_s 1.5: anytime rollouts stay inside the 2 s decision deadline (world.DECISION_DEADLINE_S, evaluation
# point 5); past it the policy's own choice is used / 判断期限 2 秒に収める（超えたら方策の選択）
SCHED_KW = {"margin_se": 2.0, "fixed_time": True, "prior_gate": 0.95, "sched": True, "deadline_s": 1.5,
            "robust_sd": 0.0}


def make_rollout_method(name, checkpoint=None, world_name="v2", **kw):
    """B4 needs a B2 checkpoint, B4F a B3 checkpoint; B5 needs none. / B4 は B2、B4F は B3 のチェックポイントが必要"""
    if name == "B4":
        if checkpoint is None:
            raise ValueError("B4 needs --checkpoint (a B2 model) / B2 のモデルが必要")
        from sb3_contrib import MaskablePPO
        model = MaskablePPO.load(checkpoint, device="cpu") if isinstance(checkpoint, str) else checkpoint
        # chosen on validation days only (seeds 2020-2029, 7 situations; docs/PAPER1_BASELINES.md):
        # 10 min look-ahead, 4 samples, top-3, override B2 only when 2 standard errors better
        # 検証日のみで選んだ設定（B2 を覆すのは 2 標準誤差以上良い場合だけ）
        kw.setdefault("margin_se", 2.0)
        # 2026-11-18 (validation days only, after the CARLA diagnosis): every option's
        # look-ahead ends at the same time, and B2's choice is kept without rollouts when
        # B2 is at least 95 % sure (the previous setting is "B4conf" in the results)
        # 全候補を同じ時刻で打ち切り、B2 が 95 % 以上確かならその選択を保つ（旧設定は B4conf）
        kw.setdefault("fixed_time", True)
        kw.setdefault("prior_gate", 0.95)
        return RolloutMethod("B4", model=model, world_name=world_name, **kw)
    if name in ("B4S", "B4FS"):
        if checkpoint is None:
            raise ValueError("%s needs --checkpoint (a %s model) / モデルが必要" % (name, "B2" if name == "B4S" else "B3"))
        from sb3_contrib import MaskablePPO
        model = MaskablePPO.load(checkpoint, device="cpu") if isinstance(checkpoint, str) else checkpoint
        for k, v in SCHED_KW.items():
            kw.setdefault(k, v)
        kw.setdefault("fleet_w", dict(FLEET_W))
        kw.setdefault("obs_mode", "forecast" if name == "B4FS" else "base")
        return RolloutMethod(name, model=model, world_name=world_name, **kw)
    if name == "B4F":
        # 2026-12-02: B4 built on B3 (forecast-input MaskablePPO) instead of B2: B3's prior, critic and
        # continuation read the forecast observation, so B4F vs B3 differs ONLY by the rollouts (the
        # paper's primary contrast). Same rollout settings as the final B4, none re-tuned.
        # B4 を B3 の上に構築（事前分布・評価関数・継続方策が予測入力を読む）。設定は最終 B4 と同じ。
        if checkpoint is None:
            raise ValueError("B4F needs --checkpoint (a B3 model) / B3 のモデルが必要")
        from sb3_contrib import MaskablePPO
        model = MaskablePPO.load(checkpoint, device="cpu") if isinstance(checkpoint, str) else checkpoint
        for k, v in (("margin_se", 2.0), ("fixed_time", True), ("prior_gate", 0.95), ("obs_mode", "forecast")):
            kw.setdefault(k, v)
        return RolloutMethod("B4F", model=model, world_name=world_name, **kw)
    # chosen on the same validation days as B4 (seeds 2020-2029, 7 situations): no critic,
    # so 20 min look-ahead; keep B0's choice unless 2 standard errors better
    # B4 と同じ検証日で選んだ設定：評価関数なしで 20 分先まで、B0 の選択を覆すのは確かな場合だけ
    kw.setdefault("horizon_s", 1200.0)
    kw.setdefault("margin_se", 2.0)
    return RolloutMethod("B5", model=None, world_name=world_name, **kw)

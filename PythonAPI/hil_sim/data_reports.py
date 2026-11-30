"""Read-only reports for the dashboard's data tabs (Statistics, AI training), built
from the files on disk each time they change. No CARLA, no Flask: dashboard.py
wraps these in JSON routes and tests/test_data_reports.py runs them on temporary
folders.

- ``delivery_runs(root)``: every delivery run in data/delivery/<stamp>/ — from
  summary.json when the run ended cleanly, else from events.csv (a live or killed
  run), with the play mode (manual delivery = player_* events) and the Paper 1
  CARLA test it belongs to (rl_delivery/research/paper1/carla_ab_*.json).
- ``brain_info(rl_dir, brain)``: the checkpoint ``latest`` resolves to (same rule
  as rl_delivery/train.py latest(): newest step_*.zip by mtime), its JSON (e.g.
  the nav brain's route_margin), archived checkpoint folders, the last training
  run's state file and the brain's baseline row from research/baselines.csv.
- ``nav_evals(rl_dir)``: the nav brain's evaluation history — every route / detour
  check (research/nav_detour_check*.json, results/nav_route_margin/check_*.json,
  results/nav_carla_fail/nav_detour_check_route_dropfix.json) and the CARLA-trip
  failure analyses (results/nav_carla_fail/summary*.json).

ダッシュボードのデータ系タブ（統計・AI 学習）用の読み取り専用レポート。ディスク上の
ファイルから作り、ファイルが変わった時だけ作り直す。CARLA・Flask 不要。
"""
import csv
import glob
import json
import math
import os
import re
import time

_CACHE = {}


def _sig(paths):
    out = []
    for p in paths:
        try:
            st = os.stat(p)
            out.append((p, st.st_mtime_ns, st.st_size))
        except OSError:
            out.append((p, None, None))
    return tuple(out)


def _cached(key, paths, build):
    """Rebuild only when one of ``paths`` changed. / ファイルが変わった時だけ作り直す"""
    sig = _sig(paths)
    hit = _CACHE.get(key)
    if hit and hit[0] == sig:
        return hit[1]
    val = build()
    _CACHE[key] = (sig, val)
    return val


def _json(path):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def _num(v):
    try:
        f = float(v)
        return f if math.isfinite(f) else None
    except (TypeError, ValueError):
        return None


def _mtime(path):
    try:
        return os.path.getmtime(path)
    except OSError:
        return None


# --------------------------------------------------------------- delivery runs
STAMP = re.compile(r"^\d{8}_\d{6}$")
LIVE_S = 60.0          # events.csv written within this many seconds = run in progress / 実行中


def _paper1_arms(paper1_dir):
    """run stamp -> {seed, arm, file} from the CARLA A/B result files. / CARLA 比較の対応表"""
    out = {}
    for p in sorted(glob.glob(os.path.join(paper1_dir, "carla_ab_*.json"))):
        d = _json(p) or {}
        st = d.get("settings") or {}
        seed = st.get("seed")
        if seed is None:
            m = re.search(r"--seed (\d+)", str(st.get("extra", "")))
            seed = int(m.group(1)) if m else None
        for arm, r in (d.get("runs") or {}).items():
            if isinstance(r, dict) and r.get("run"):
                out.setdefault(r["run"], {"seed": seed, "arm": "B4" if arm == "B4" else "rule",
                                          "file": os.path.basename(p), "hardware": st.get("hardware", "carla")})
    return out


def _parse_events(path):
    ev = {"map": None, "vans": None, "seed": None, "tick": None, "last_t": 0.0, "stopped": False,
          "delivered": 0, "delivered_drone": 0, "delivered_pod": 0, "failed": 0, "crashes": 0,
          "player_events": 0, "waits": [], "stranded_vans": set(), "launches": 0, "swaps": 0}
    try:
        with open(path, newline="") as f:
            for r in csv.DictReader(f):
                t = _num(r.get("sim_t"))
                if t is not None:
                    ev["last_t"] = max(ev["last_t"], t)
                e = r.get("event") or ""
                if e == "start":
                    det = r.get("detail") or ""
                    ev["map"] = det.split(",")[0].strip() or None
                    m = re.search(r"(\d+) van", det)
                    ev["vans"] = int(m.group(1)) if m else None
                    m = re.search(r"seed=(\d+)", det)
                    ev["seed"] = int(m.group(1)) if m else None
                    ev["tick"] = "passive" if "passive" in det else ("sync" if "sync" in det else None)
                elif e == "delivered":
                    ev["delivered"] += 1
                    if r.get("kind") == "drone":
                        ev["delivered_drone"] += 1
                    else:
                        ev["delivered_pod"] += 1
                    m = re.search(r"wait=([\d.]+)s", r.get("detail") or "")
                    if m:
                        ev["waits"].append(float(m.group(1)))
                elif e == "failed":
                    ev["failed"] += 1
                elif e == "drone_crash":
                    ev["crashes"] += 1
                elif e == "drone_launch":
                    ev["launches"] += 1
                elif e == "battery_swap":
                    ev["swaps"] += 1
                elif e == "pod_stranded":
                    ev["stranded_vans"].add(r.get("van"))
                elif e.startswith("player_"):
                    ev["player_events"] += 1
                elif e == "stop":
                    ev["stopped"] = True
    except OSError:
        return None
    return ev


def _short_map(m):
    return (m or "").split("/")[-1] or None


def _one_run(folder, arms, now):
    stamp = os.path.basename(folder)
    evp, smp = os.path.join(folder, "events.csv"), os.path.join(folder, "summary.json")
    ev = _parse_events(evp) if os.path.exists(evp) else None
    sm = _json(smp) if os.path.exists(smp) else None
    if ev is None and sm is None:
        return None
    ev = ev or _parse_events(os.devnull) or {}
    t_ev = _mtime(evp) or 0.0
    status = "complete" if sm else ("live" if now - t_ev < LIVE_S else "incomplete")
    sim_s = _num((sm or {}).get("sim_seconds")) if sm else None
    if sim_s is None:
        sim_s = ev.get("last_t") or 0.0
    s = sm or {}
    delivered = s.get("delivered", ev.get("delivered", 0))
    d_drone = s.get("delivered_drone", ev.get("delivered_drone", 0))
    d_pod = s.get("delivered_face_to_face", ev.get("delivered_pod", 0))
    waits = ev.get("waits") or []
    wait = _num(s.get("mean_wait_s")) if sm else (round(sum(waits) / len(waits), 1) if waits else None)
    arm = arms.get(stamp)
    mode = "paper1" if arm else ("player" if ev.get("player_events") else "auto")
    hours = sim_s / 3600.0 if sim_s else 0.0
    return {
        "stamp": stamp,
        "start": "%s-%s-%sT%s:%s:%s" % (stamp[0:4], stamp[4:6], stamp[6:8], stamp[9:11], stamp[11:13], stamp[13:15]),
        "map": _short_map(s.get("map") or ev.get("map")),
        "vans": s.get("vans", ev.get("vans")), "seed": s.get("seed", ev.get("seed")), "tick": ev.get("tick"),
        "status": status, "mode": mode, "paper1": arm,
        "sim_s": round(sim_s, 1), "delivered": delivered, "delivered_drone": d_drone, "delivered_pod": d_pod,
        "per_h": round(delivered / hours, 1) if hours > 0.01 else None,
        "failed": s.get("failed", ev.get("failed", 0)), "crashes": s.get("crashes", ev.get("crashes", 0)),
        "mean_wait_s": wait,
        "stranded": s.get("pods_stranded", len(ev.get("stranded_vans") or ())),
        "charge_trips": s.get("charge_trips"), "drone_trips": s.get("trips", ev.get("launches")),
        "player_events": ev.get("player_events", 0),
        "updated": max(t_ev, _mtime(smp) or 0.0),
    }


def delivery_runs(root, paper1_dir=None, now=None):
    """Every delivery run under ``root`` (data/delivery), newest first. / 配送ランの一覧"""
    now = time.time() if now is None else now
    try:
        names = sorted((n for n in os.listdir(root) if STAMP.match(n)), reverse=True)
    except OSError:
        names = []
    arm_files = sorted(glob.glob(os.path.join(paper1_dir, "carla_ab_*.json"))) if paper1_dir else []
    arms = _cached(("arms", paper1_dir), arm_files, lambda: _paper1_arms(paper1_dir)) if paper1_dir else {}
    runs = []
    for n in names:
        folder = os.path.join(root, n)
        paths = [os.path.join(folder, "events.csv"), os.path.join(folder, "summary.json")] + arm_files
        r = _cached(("run", folder), paths, lambda folder=folder: _one_run(folder, arms, now))
        if r is None:
            continue
        if r["status"] != "complete":       # live / incomplete depends on the clock / 時刻で変わる
            r = dict(r, status="live" if now - (r.get("updated") or 0) < LIVE_S else "incomplete")
        runs.append(r)
    return {"runs": runs, "as_of": now, "root": root,
            "updated": max((r["updated"] for r in runs), default=None)}


# ----------------------------------------------------------------- RL brains
CKPT_DIR = {"fleet": "fleet_pod"}
BASELINE_ROW = {"nav": "nav_scripted", "drive": "drive_scripted", "flight": "flight_pid",
                "mission": "mission_rule", "fleet": "fleet_rule_flow"}
STATE_FILE = {"flight": "train_state.json"}


def _steps_of(name):
    m = re.search(r"step_(\d+)", name or "")
    return int(m.group(1)) if m else None


def latest_checkpoint(ckpt_dir):
    """Same rule as rl_delivery/train.py latest(): newest step_*.zip by mtime. / train.py と同じ規則"""
    files = glob.glob(os.path.join(ckpt_dir, "step_*.zip"))
    return max(files, key=os.path.getmtime) if files else None


def brain_info(rl_dir, brain):
    ck_dir = os.path.join(rl_dir, "checkpoints", CKPT_DIR.get(brain, brain))
    res = os.path.join(rl_dir, "results")
    path = latest_checkpoint(ck_dir)
    latest = None
    if path:
        meta = _json(path[:-4] + ".json") or {}
        latest = {"file": os.path.basename(path), "steps": _steps_of(path), "mtime": _mtime(path),
                  "metrics": {k: v for k, v in meta.items() if isinstance(v, (int, float, bool, str)) or v is None}}
    archives = []
    for d in sorted(glob.glob(os.path.join(ck_dir, "*"))):
        if os.path.isdir(d):
            zs = sorted(glob.glob(os.path.join(d, "step_*.zip")))
            if zs:
                archives.append({"name": os.path.basename(d), "count": len(zs),
                                 "first": _steps_of(zs[0]), "last": _steps_of(zs[-1])})
    st_path = os.path.join(res, STATE_FILE.get(brain, "train_state_%s.json" % brain))
    st = _json(st_path) or {}
    last_run = None
    if st:
        ck = os.path.basename(st.get("checkpoint") or "")
        last_run = {"steps": st.get("steps"), "t": st.get("t"), "reason": st.get("reason"),
                    "checkpoint": ck or None, "round": st.get("round"),
                    # the run's last checkpoint is not what ``latest`` gives (moved / rolled back)
                    # 最後の学習の保存先が latest と違う（移動・巻き戻し）
                    "archived": bool(ck) and not os.path.exists(os.path.join(ck_dir, ck))}
    baseline = None
    try:
        with open(os.path.join(rl_dir, "research", "baselines.csv"), newline="") as f:
            for r in csv.DictReader(f):
                if r.get("baseline") == BASELINE_ROW.get(brain):
                    baseline = {"name": r["baseline"], "what": r.get("what"), "result": r.get("result")}
    except OSError:
        pass
    prog = os.path.join(res, "%s_progress.csv" % brain)
    return {"latest": latest, "archives": archives, "last_run": last_run, "baseline": baseline,
            "progress_updated": _mtime(prog), "state_updated": _mtime(st_path)}


# ---------------------------------------------------------- nav evaluations
SETS = ("detour_32", "normal_32", "carla_trips_30", "carla_trips_30_opensky")


def _set_counts(v):
    if not isinstance(v, dict):
        return None
    return {k: int(n) for k, n in v.items() if isinstance(n, (int, float))}


def _check_rows(path, source):
    d = _json(path)
    if not isinstance(d, dict):
        return []
    rows = []
    for ck, v in d.items():
        if not isinstance(v, dict):
            continue
        base = {"file": os.path.relpath(path, source), "mtime": _mtime(path), "checkpoint": ck,
                "steps": _steps_of(ck), "route": v.get("route"), "route_margin": v.get("route_margin"),
                "seeded": v.get("seeded")}
        winds = [k for k in v if re.fullmatch(r"wind_[\d.]+", k)]
        if winds:
            for w in sorted(winds):
                rows.append(dict(base, wind=w[5:], sets={s: _set_counts(v[w].get(s)) for s in SETS if s in v[w]}))
        else:
            # older checks: CARLA trips at wind 1.0, practice trips calm / 旧形式: CARLA は風 1.0、練習は無風
            rows.append(dict(base, wind="mixed", sets={s: _set_counts(v.get(s)) for s in SETS if s in v}))
    return rows


def nav_evals(rl_dir):
    res = os.path.join(rl_dir, "results")
    files = (sorted(glob.glob(os.path.join(rl_dir, "research", "nav_detour_check*.json")))
             + sorted(glob.glob(os.path.join(res, "nav_carla_fail", "nav_detour_check*.json")))
             + sorted(glob.glob(os.path.join(res, "nav_route_margin", "check_*.json"))))
    fails = sorted(glob.glob(os.path.join(res, "nav_carla_fail", "summary*.json")))
    ck_dir = os.path.join(rl_dir, "checkpoints", "nav")

    def build():
        checks = []
        for p in files:
            checks += _check_rows(p, rl_dir)
        checks.sort(key=lambda r: (r["mtime"] or 0, r["steps"] or 0, str(r["wind"])))
        analyses = []
        for p in fails:
            d = _json(p) or {}
            name = os.path.basename(p)
            # the file name carries the wind for the wind0 runs (their "wind" field keeps 1.0)
            # wind0 の実行はファイル名が風を示す（"wind" 欄は 1.0 のまま）
            m = re.search(r"wind(\d+(?:\.\d+)?)", name)
            wind = float(m.group(1)) if m else d.get("wind")
            practice = "practice_counts" in d
            counts = _set_counts(d.get("practice_counts") if practice else d.get("counts"))
            if counts:
                analyses.append({"file": os.path.relpath(p, rl_dir), "mtime": _mtime(p), "checkpoint": d.get("ckpt"),
                                 "steps": _steps_of(d.get("ckpt")), "wind": wind,
                                 "kind": "practice" if practice else "carla", "dropfix": "dropfix" in name,
                                 "counts": counts, "causes": _set_counts(d.get("causes")) or {},
                                 "trips": sum(counts.values())})
        return {"checks": checks, "analyses": analyses}

    out = dict(_cached(("nav", rl_dir), files + fails, build))
    lp = latest_checkpoint(ck_dir)
    out["latest"] = os.path.basename(lp) if lp else None
    out["latest_steps"] = _steps_of(lp)
    out["latest_margin"] = (_json(lp[:-4] + ".json") or {}).get("route_margin") if lp else None
    out["notes"] = [os.path.relpath(p, rl_dir) for p in
                    sorted(glob.glob(os.path.join(res, "nav_*.md")) + glob.glob(os.path.join(res, "nav_carla_fail", "README.md")))]
    out["updated"] = max([m for m in (_mtime(p) for p in files + fails) if m], default=None)
    return out

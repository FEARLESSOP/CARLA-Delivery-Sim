# RL for the LastMile pods and drones (`rl_delivery/`)

The handbook for this work, for any agent (Claude Code, Google Antigravity) or
person picking it up. Read it fully before touching `rl_delivery/`, the AI
training page or a running trainer. KPIs: [DELIVERY_KPI.md](DELIVERY_KPI.md). Getting the
brains into CARLA: [RL_CARLA_BRIDGE.md](RL_CARLA_BRIDGE.md).
State as of 2026-11-10 13:30 JST (see section 11 for the latest numbers).

## 1. What is being built

Reinforcement learning for the delivery fleet on the OitaKosen map: pods and
drones learn **every** behaviour themselves in a fast pretend world (no CARLA
needed), are watched on the dashboard, and are later tested in CARLA.

The user's delivery flow (the world's rules, not scripts):
1. Three zones, **one pod per zone**, **4 drones per pod**. The pod carries all
   parcels of its zone.
2. **Charging stations** (LastMile charge docks) charge pods (pod bay, 50 kW)
   and hold **standby drones** (3-pad drone deck + overflow pads).
3. Two order types: **face-to-face (F2F)** = the pod drops the parcel in a
   **parcel locker**; **drone** = a drone flies it.
4. Drone round: the pod finds a stop near the middle of the current drone
   deliveries, **under open sky** (a tree above can crash a drone at take-off),
   stops and launches as many drones as it decides (one parcel each).
5. While drones fly, the pod drives to lockers for F2F drops (one or more),
   then to the **meeting point**, timing it so hovering drones' batteries last.
6. Drones finish their drop, fly to the meeting point and **hover until the
   pod is there**, land in it and charge from the pod's battery.
7. **Standby swap**: a drone too low now, or that won't be charged enough in
   time for its next trip, is replaced by a standby drone flying out from a
   station; the tired one flies to the station and becomes a standby.
8. **Crash before the drop**: a standby drone flies to the crash site, picks
   the parcel up and delivers it. **Crash after the drop**: a standby replaces
   it. A human collects wrecks after 30 min; after a 2 h repair they are
   standbys again.
9. Pods are EVs: driving, idling and charging drones drain the 10 kWh battery;
   a flat pod is stranded. Pods must fit charging into the work.
10. Pods only enter other zones to pass through to their own or to a charger.
11. Pods must not mount kerbs and must obey the road (止まれ stop signs,
    signals, speed limits). Drones must find their own best path and never
    hit buildings or trees, and avoid no-fly zones.

## 2. The user's rules for the RL (non-negotiable)

- **What is RL (user decision 2026-11-16):** pure RL = **the drones** (flying and
  path finding, `env_nav.py`) and **the whole fleet system** (`env_fleet.py`: every pod
  and drone decision — where to stop, launches, meeting points, charging, drone
  recovery). **Only the pod's driving is code** (CARLA's BasicAgent with the Japan
  rules, `--policy-drive off`); the pod-driving RL brain (`env_drive.py`,
  `checkpoints/drive`) is retired — do not train it again. Paper 1 (a separate
  study, `docs/PAPER1_BASELINES.md`) follows its guide, hard masks included.
  ユーザー決定 2026-11-16：純粋 RL はドローン（飛行・経路）と艦隊の全判断。ポッドの運転だけ
  コード（BasicAgent）で、運転 RL は廃止。Paper 1 はガイドどおり（ハードマスクあり）。
- 2026-11-16: the behaviour masks added to `env_fleet.py` on 11-11 were removed
  (charging blocked above 50 %, swap cool-down / cap, no launches below 25 %, only
  charging below 15 %, the drone after-drop reserve mask, which also crashed on a
  missing field). The fleet checkpoints were trained with them: retrain before use.
- **Nothing hardcoded** inside the RL parts: their behaviour is learned. Rule-based /
  scripted / PID code exists there **only as baselines to beat**, never in control.
  Before adding any helper that steers, plans, chooses or vetoes, check it is
  world physics, an option list or a reward, not behaviour.
- **Pure RL, no safety layer**: no geofence for no-fly zones, no emergency stop
  for the pod. Breaches are possible; they are penalised and counted.
- **Pretend world first**, CARLA for testing.
- The agents must be **allowed to fail** in training (flat batteries, crashes,
  strandings): that is how they learn battery management.
- **Wind is realistic and hidden**: no brain ever sees it.
- Train on **OitaKosen** first; Mini Pods and porter bots come later.
- The user wants: a check of all trainings **every 30 minutes** (tweak if
  stuck or exploiting), pictures / replays of progress, plain-English reports.

## 3. The brains (agents)

| Brain | Decides | World | Algorithm | Checkpoints |
|---|---|---|---|---|
| **Pod (fleet)** | where to stop for a drone round (6 spots round the middle of the drone deliveries, with how open the sky is), how many drones to launch (1–4) + which meeting point (3), which locker (4), go to the meeting point, call a standby swap, go charge (3 stations), wait | `env_fleet.py` PodView | MaskablePPO (masked discrete, 28 actions) | `checkpoints/fleet_pod` |
| **Drone (fleet)** | cruise height at launch, after the drop: meeting point or home to a station, while hovering: keep waiting or go home, standby: accept or decline a task | `env_fleet.py` DroneView | MaskablePPO (Discrete 3, masked per decision) | `checkpoints/fleet_drone` |
| Pod driving (retired 2026-11-16: the pod is driven by code) | steering + pedal 10×/s | `env_drive.py` | SAC | `checkpoints/drive` |
| **Drone navigation** | thrust / tilt / yaw 20×/s; finds its own way to the drop, then to the meeting point and lands on the pod | `env_nav.py` | RecurrentPPO (LSTM, to feel the hidden wind) | `checkpoints/nav` |
| Drone mission (retired) | old one-pod world, replaced by the fleet brains | `env_mission.py` | | `checkpoints/mission` |
| Drone flight (retired) | followed a given route; replaced by navigation | `env_flight.py` | | `checkpoints/flight` |

A navigation flight has two legs, like the delivery sim: every flight is new
(random take-off road in a pod zone, random building out of 1,204, random
meeting point near the drop in that zone, new wind; tests use unseen seeds).
1. Pod roof -> drop: hover 4–10 m above the ground within 2.5 m, slower than
   1.5 m/s = parcel lowered (+60).
2. Drop -> meeting point: land on the pod roof (2.6 m above the road) within
   1.3 m of its centre, sinking < 1.5 m/s, drifting < 1.2 m/s (+100 + battery
   bonus); any other touch of the pod = crash "pod". Time limit 480 s.
Touching anything else, entering a no-fly zone, the 150 m ceiling, a flat
battery and the time limit all end the flight as failures.

The pod and drone fleet brains train **in turns** (`train.py --brain fleet`):
each round trains one for `--round-steps` against the other's newest checkpoint
(the rules at first). One brain per type is shared by every unit of that type.

Joining is still to do: inside the fleet world the pod's driving and the
drones' flying are quick stand-ins (road-graph travel time; a flight estimate
from length, height, hidden wind, rain and the height map). Next: the driving
brain drives and the navigation brain flies inside the fleet world, then a
top-up training, then CARLA.

## 4. Files

All under `~/Downloads/CARLA_0.9.16/PythonAPI/hil_sim/rl_delivery/` (run as
`python3 -m rl_delivery.<module>` from `hil_sim`, carla-venv python):

| File | What |
|---|---|
| `prepare_map.py` | road graph (offline `carla.Map` from the xodr), buildings, zones -> `maps/<Map>.json` |
| `prepare_heights.py` | 2 m height map from the map builder's meshes: ground + top of buildings, trees, poles -> `maps/<Map>_heights.npz` |
| `prepare_sites.py` | charging stations + lockers from the last live run (`data/delivery_live/map.json`) -> `maps/<Map>_sites.json` |
| `prepare_drive.py` | lane-level data every 2 m (width, edge kind kerb / lane / oncoming found geometrically), 止まれ lines, signals grouped by junction -> `maps/<Map>_drive.json` |
| `wind.py` | realistic hidden wind: log profile, Dryden turbulence, 1-cosine gusts, building wake |
| `drone_dyn.py` | quadcopter physics (thrust, tilt lag, drag, battery) |
| `env_fleet.py` | the fleet world (+ PodView / DroneView) |
| `fleet_rules.py` | rule version of the flow (baseline only) |
| `env_drive.py` | pod driving world (+ `ScriptedDriver` baseline) |
| `env_nav.py` | drone navigation world (+ `ScriptedPilot` baseline) |
| `train.py` | trainer: `--brain fleet / drive / nav` (+ old mission / flight), curricula, checkpoints, progress CSVs |
| `watch.py` | records one episode of any brain for the dashboard's watch mode |
| `baseline.py` | today's rule fleet in a headless CARLA (5 seeds) -> `results/baseline_OitaKosen.json` |

Git-ignored (generated): `checkpoints/`, `results/`, `maps/`. Rebuild maps
with the prepare_* commands (sites need one live delivery_sim run with
`--charge-stations N`).

## 5. Running and watching

```bash
cd ~/Downloads/CARLA_0.9.16/PythonAPI/hil_sim
PY=../../carla-venv/bin/python
$PY -m rl_delivery.prepare_map --map OitaKosen        # after a map rebuild
$PY -m rl_delivery.prepare_heights --map OitaKosen
$PY -m rl_delivery.prepare_sites --map OitaKosen
$PY -m rl_delivery.prepare_drive --map OitaKosen
$PY -W ignore -m rl_delivery.train --brain fleet --hours 10 --envs 6 --round-steps 200000
$PY -W ignore -m rl_delivery.train --brain drive --hours 10 --envs 6 --eval-every 100000
$PY -W ignore -m rl_delivery.train --brain nav --hours 8 --envs 12 --eval-every 100000
$PY -W ignore -m rl_delivery.train --brain nav ... --resume   # carry on from the newest checkpoint
touch rl_delivery/results/STOP_<brain>                     # stop (saves first): STOP_fleet / STOP_drive / STOP_nav
$PY -W ignore -m rl_delivery.watch --brain fleet --checkpoint latest --drone-checkpoint latest --seed 7
```

Logs: `results/train_<brain>.log`, progress `results/<brain>_progress.csv`,
status `results/train_state_<brain>.json`. Dashboard (http://localhost:5000)
**AI training** page: a tab per brain, Start / Resume / Stop, learning chart
with the baseline to beat, and **watch mode** (Record & play any checkpoint or
baseline): fleet = whole-map hour with pods, drones, standbys, parcels, events;
driving = route with kerbs (red), centre line (yellow), stop lines, lights,
cars; navigation = height map, trail, side view. Routes: `/rl/state`,
`/rl/train`, `/rl/watch` in `dashboard.py`.

Run trainers with the Bash tool's background mode (not `nohup ... &`), keep
**exactly one trainer per brain** (`ps -eo pid,etime,args | grep "[r]l_delivery.train"`),
kill duplicates by PID only. Trainers die when the agent session ends:
check after a restart and resume.

### Research record and experiments (for the paper)

`rl_delivery/research/` (git-tracked): `runs.csv` (every run), `changes.csv`
(every change with reason and evidence), progress curves, baselines; every new
run records its config (constants, git commit) automatically. Experiments:
`train.py --algo --seed --tag`, the queue `research/queue.csv` run by
`queue_runner.py` (service `systemctl --user start rl-queue`), comparison
tables / charts with `compare.py`. Details: `rl_delivery/research/README.md`.

## 6. Baselines (scores to beat)

| What | Numbers |
|---|---|
| Today's rule fleet in CARLA (5 seeds × 30 min, 3 pods) | pods 23.6 deliveries/h, lead 10.3 min; drones 23.6/h, 5.2 crashes / 100 flights, lowest landing 66 % |
| Rule flow in the fleet world (`fleet_rules.py`, `results/fleet_rule_baseline.json`) | 41.5 deliveries/h, 15.3 crashes / 100, 0 pods stranded, ~830 s/h drones hovering |
| Scripted driver | 31 / 40 routes reached, 0 stop / red violations, 3 kerb strikes, 2.4 m/s |
| Scripted pilot (navigation, both legs, ≤ 200 m) | 19 / 20 delivered and landed |

## 7. Rewards, and the tricks the brains found (and the fixes)

RL agents exploit any gap. Every one so far, fixed with world rules or costs,
never with steering:

| Brain | Trick | Fix |
|---|---|---|
| nav | climbed to ~1,770 m to avoid every obstacle | 150 m ceiling above ground (航空法) ends the flight; cost for needless height; battery is a running cost |
| nav | hovered until the time limit | time-out = failure with the full crash penalty |
| nav | circled the drop | reward rises as it gets closer and falls equally when it moves away (potential-based, steeper in the last ~15 m); sideways speed round the target costs |
| nav | (bug) 41 % of practice trips were a made-up fallback with the drop inside a building | trip picker searches the zone, never falls back |
| mission | crashes while hovering were free; crash too cheap vs deliveries | every crash costs, everywhere; crash −150; low-battery landings cost |
| fleet pod | waited until all pods were flat | waiting parcels cost 0.05 / parcel / min; delivery +20; stranded −500 |
| fleet (eval) | "always wait" was only the deterministic test's artefact | tests sample actions like training |
| drive | stood still (time-out cheaper than a kerb) | time-out = −40 like a kerb; standing still without a reason (no stop line / red / car ahead) costs |
| drive | PPO outputs pinned at full brake | switched to SAC |
| nav | delivered 88 % but never landed (~2.6 M steps) | landing tolerance 1.0 m / 1.0 / 0.8 -> 1.3 m / 1.5 / 1.2 m/s (realistic touchdown): 0 -> 56 % landed in one check |
| fleet pod | never charged: all pods stranded | low pod battery costs below 25 % (the stranding alone came too late to learn from) |
| fleet pod | waited 328 / 359 decisions | per-decision credit made a 30 s wait look cheaper than minutes-long drives: waiting while there is work costs −3 (else −0.2); fresh pod brain |
| drive | crawled at 0.6–0.9 m/s | progress 0.1 -> 0.3 per metre |
| drive | (design) never got moving with SAC: 0.08 m/s | pedal was +2.5 / −6.0 m/s²: random exploration braked more than it accelerated; now symmetric ±3 m/s² |
| nav | (11-19 → 11-24) still flew into no-fly zones on ~70 % of crossing trips after detour practice + geo progress (66.8 M) | information, not steering: `--goal-route` shows the goal as the next corner of the legal path round the zones (same obs size, resumed from 66.8 M); zones from `data/delivery_zones.json` like the CARLA sim / 観測の目標を迂回経路の次の角に |
| nav | (11-25) clipped zone corners: the route's corners were 1 m outside the zones, so the brain flew 0.0-0.2 m from them and wind or a cut corner meant a no-fly crash | `--route-margin` (8 m chosen): corners further out, same margin in training and CARLA via the checkpoint JSON; run-time test on 70.5 M: no-fly 6 → 3/30 (CARLA, calm), 2 → 0/32 (crossing) / 角の余白を 8 m に |
| nav | (11-11 → 11-13) **policy collapse**: after a reward change (progress only for beating the best distance so far) on a resumed brain with `ent_coef` 0, the action stopped depending on the observation; the drone crept at ~1 m/s into the first building; 0 % landed for ~55 M steps | restart from the last healthy checkpoint (24 M), potential-based progress again, `ent_coef` 0.005 + log_std floor −2.0, goal-height cone removed (a hand-written rule), and **health alarms that stop training** (section 13). "Do nothing" was *not* a better strategy (−2.7 vs +39.4 discounted): exploration died, so the brain could not get back |

Watch for new tricks: a failure type (time-out, battery, ceiling, standing
still) rising while the success number stays flat.

### Nav: flying round no-fly zones (2026-11-18/19)

In CARLA the nav brain flew LastMile missions (new `RLMission`, delivery/rl_bridge.py: scripted
vertical take-off clear of everything within 15 m, the brain to the drop and on to the meeting
point, scripted hold and landing on the pod). On 30 real trips 13 ended in a no-fly zone: pod
1's drops lie behind the zone x 115-310, y −384..−280, and the brain flies straight. Random
practice trips almost never cross a zone (2/32), and on 32 crossing trips the 50 M brain hit
the zone 20 times. **Detour practice** (`--detour-share 0.5`: half the trips cross a zone,
env_nav `detour_share`) for 7.7 M steps changed nothing (19/32; CARLA trips 12/30), because the
progress reward measured the straight-line distance: going round a zone looks like losing
ground, cutting through costs one −50. **Progress round the zones** (`--geo-progress`, env_nav
`geo_progress`): the horizontal distance in the potential is the shortest legal path round the
no-fly zones (10 m margin, visibility graph over the zones' corners) plus the height
difference; still pure RL (only the reward changes). Run started 2026-11-19 from the 57.8 M
brain; check: `rl_delivery/research/nav_detour_check.py` (CARLA trips, crossing trips, normal
trips) → `nav_detour_check.json`.
航法ブレインが飛行禁止区域を直進して突入する問題：迂回練習だけでは改善せず、進捗報酬を「区域を回る最短距離」で測るように変更して再学習。

**First geo run failed (2026-11-19 09:00-10:01, auto-stopped: crash ≥ 80 % six times).** The
brain started diving onto the pod (touch-down −4 m/s vs −0.5) and stopped landing; checkpoints
moved to `checkpoints/nav/rejected_geo_20261119/` so `latest` stays the healthy 57.8 M brain.
Analysis on the same flights (57.8 M brain): the episode totals barely change with geo progress
(+3 per trip), but the distance **jumped** up to 63 m in one step (reward ±19): the visibility
check used the corners' 10 m margin, so near a zone no corner was visible and the distance fell
back to the straight line, and paths flipped between corners 10 m out; noisy reward spikes
plausibly drowned the small careful-flight terms. Fixed: visibility against the zones
themselves (0.2 m inside the edge), corners 1 m out, fallback via the nearest corner, no
progress on the step that enters a zone; the per-step change is now ≤ 1.9 m on 16 crossing
trips (straight line: 1.1 m). Second geo run started 2026-11-19 from the 57.8 M brain.
最初の geo 学習は着陸が崩れ自動停止。原因は距離の跳び（最大 63 m/ステップ）。修正して再学習。

**Second geo run (2026-11-19 10:32-14:32, 57.8 → 66.8 M steps, healthy: no collapse, landings
56-69 %, pod crashes 0-6 % in the last hours).** Check (`nav_detour_check.json`):

| brain | CARLA trips (30): completed / no-fly / obstacle | crossing trips (32): completed / no-fly | normal (32): completed |
|---|---|---|---|
| 50.1 M | 11 / 14 / 5 | 6 / 20 | 20 |
| 57.8 M (detour practice) | 8 / 13 / 8 | 5 / 19 | 20 |
| 66.8 M (geo progress) | 10 / 10 / 10 | 6 / 23 | 21 |

Not solved: after about 16 M steps of detour practice (half of them with progress measured
round the zones) the brain still enters the zone on about 70 % of the crossing trips; on
the CARLA trips the no-fly crashes fell a little (10 vs 13-14) but obstacle crashes rose.
Likely limit: the brain sees the zones only through 8 distance rays (150 m) and its goal as a
straight-line vector, so it cannot tell which way round a 200 m zone is shorter; going round
needs route information or far longer training. `latest` is the 66.8 M brain (healthy, as good
as before on normal trips).
2 回目の geo 学習は健全だが迂回は改善せず。原因はおそらく観測（距離レイと直線方向のみ）。

**Route goal (2026-11-24, `--goal-route`, opt-in).** Better information, not steering: the goal
part of the observation (vector, distance, bearing) points at the next corner of the shortest
legal path round the no-fly zones (`GeoRoute` in env_nav.py, the same visibility graph as geo
progress), with the legal path's length; same size and scaling (54 numbers), so it resumes from
66.8 M. Straight line legal = exactly the old observation. Smoothing: within 25 m of the corner
it aims at the furthest path point in plain sight, another way round only when 5 m shorter, a
GPS fix inside a zone is measured from its edge. On 16 crossing trips (66.8 M brain) the bearing
changes 0.3° per step on average (p99 2.9°, max 22° while grazing an edge), the length ≤ 2.6 m
per step (straight distance ≤ 2.7 m); 27 corner switches, none > 45°. **Zones:** env_nav and the
bridge now read the delivery sim's own file `data/delivery_zones.json` (`nofly_zones()`); the copy
in `maps/OitaKosen.json` was stale (big zone y0 −178 instead of −214.1), so numbers before
2026-11-24 used a smaller zone. CARLA: `delivery_sim.py --policy-nav-route` or `HIL_NAV_ROUTE=1`
(default off). Same 66.8 M brain, no retraining, 32 practice trips (new zones): crossing
completed 3 → 17, no-fly 26 → 3; normal completed 18 → 20. Test: `tests/test_nav_goal_route.py`. Check: `nav_detour_check.py --route CKPT`
→ `nav_detour_check_route.json`.
観測の目標を「飛行禁止区域を回る最短合法経路の次の角」に変更（任意、同じ 54 次元で 66.8M から再開可）。
直線が合法なら観測は従来と同一。区域は CARLA シムと同じ data/delivery_zones.json から読む（旧写しは古かった）。

**Route-aware goal (2026-11-24).** With `--goal-route` (goal = next corner of the shortest legal path) from 66.8 M:
the 70.5 M brain completes 24/32 crossing trips (66.8 M: 3), 30/32 normal trips (18) and 13/30 CARLA trips (11);
no-fly crashes on crossing trips 2 (26). Training on past ~71 M raised obstacle crashes, so the run was stopped at 81.2 M
and `latest` = step_070498324 (table: `rl_delivery/results/nav_route_overnight.md`). CARLA: `--policy-nav-route`.
迂回目標入力で 70.5 M のブレインが迂回試行 24/32（旧 3）・通常 30/32 を達成。71 M 以降は障害物衝突が増えたため停止し、70.5 M を latest に。

**CARLA-trip analysis and saved next steps (2026-11-25).** Bridge bug fixed (delivery/rl_bridge.py: the drone now
holds position during the 3 s parcel drop; before, it drifted into trees/buildings): CARLA trips 13 → 22/30 completed
(no-fly 9 → 6, obstacle 8 → 2) with the 70.5 M brain (rl_delivery/results/nav_carla_fail/README.md). **Saved for later:**
(1) route corner margin as a parameter, ~8-10 m instead of 1 m, then fine-tune from 70.5 M (training and CARLA must use
the same margin); (2) fly both check sets at the same wind (CARLA trips used wind 1.0, practice trips 0); (3) apply the
open-sky-within-2 m rule to CARLA drop points (5 of 6 break it).
CARLA 試験の解析：投下中のドリフト不具合を修正し CARLA 試験 13→22/30。後回し：角の余白 8〜10 m で再学習、同じ風で比較、投下点の上空確認。

**Route corner margin (2026-11-25).** `train.py --route-margin M` (default: the resumed checkpoint's, else
1 m = old brains unchanged) puts GeoRoute's corners M m outside the zones; it is stored in the checkpoint
JSON next to `goal_route`, and the CARLA bridge, watch.py and the eval read it from there (override:
`delivery_sim --policy-nav-route-margin` / `HIL_NAV_ROUTE_MARGIN`). Zones closer than 2·M: the offset
across the gap is cut to half the gap (never < 1 m), so corners stay outside and the gap passable
(`tests/test_nav_route_margin.py`). `nav_detour_check.py` is now seeded, flies every set at wind 0 and 1.0
(`wind_<w>` keys; old keys kept) and adds `carla_trips_30_opensky` (CARLA drops moved to training's
open-sky-within-2 m rule, `env_nav.open_sky_drop`; 5 of 6 move 1.5-7.5 m; check only: the live sim picks
hover points by CARLA raycast, `SkyCheck.hover_point`, 1 m radius). 70.5 M brain, margin at run time only
(completed / 32, 32, 30, 30; no-fly in brackets):

| margin | calm: crossing, normal, CARLA, CARLA open-sky | wind 1.0: crossing, normal, CARLA, CARLA open-sky |
|---|---|---|
| 1 m | 24 (2), 30, 23 (6), 24 (6) | 19 (5), 23 (4), 19 (10), 20 (10) |
| 5 m | 27 (1), 31, 27 (2), 30 (0) | 22 (5), 24 (3), 23 (6), 25 (5) |
| **8 m** | 28 (0), 30, 26 (3), 30 (0) | 22 (4), 25 (3), 24 (5), 24 (6) |
| 10 m | 27 (0), 30, 24 (5), 29 (1) | 24 (4), 23 (3), 24 (5), 25 (5) |

Chosen: 8 m (fewest no-fly crashes overall, best calm). Wind still pushes ~5/30 into zones at any margin:
that is for the fine-tune (`results/nav_route_margin/`). Smoke fine-tunes (4 worlds, 28-56 k steps) from 70.5 M
lost landings at 8 m (88 → 62 %, battery crashes) and equally at 1 m (81 → 25 %, obstacle): watch the first evals.
角の余白をパラメータ化（既定 1 m、JSON に保存しブリッジも同じ値を使用）。チェックは乱数固定・両方の風・上空確認付き投下点。8 m を採用。

**8 m corner margin (2026-11-25).** The 70.5 M brain with the route corners 8 m out (run time, no retraining) completes
28/32 crossing, 30/32 normal and 24/30 CARLA trips (wind 1.0; open-sky drops in calm air 30/30). A fine-tune at 8 m from
70.5 M (14:56-16:42, to 76.4 M) peaked at 74.6 M but no checkpoint beat it (best: 25 / 25 / 24) and obstacle crashes rose
after ~75 M, as in the 11-24 run; checkpoints moved to checkpoints/nav/after_margin8_20261125/. `latest` = 70.5 M with
`route_margin` 8.0 in its JSON, so CARLA flies 8 m corners by default (rl_delivery/results/nav_route_margin/).
角の余白 8 m（再学習なし）で 70.5 M が最良。8 m での追加学習は上回らず、75 M 以降は障害物衝突が増加。latest は 70.5 M＋8 m。

## 8. Curricula

- nav: trips 80 m, +60 m steps to 200 m, then +150 m to 900 m, each when 70 %
  of test flights land back on the pod; then wind in 20 % steps.
- drive: routes 150 m, +100 m to 800 m, then traffic +1 car up to 6, each when
  75 % reach the end with ~0 violations.
- fleet: none yet (full world from the start).

## 9. Traps

- carla-venv's PyTorch is the CPU build: training runs on the 20 CPU threads.
  `OMP_NUM_THREADS=1` per world process (set in train.py) or worlds fight over
  threads.
- Deterministic tests mislead early masked-discrete brains: sample.
- numpy bools break `json.dump` (watch.py converts them).
- netconvert maps make each direction its own road: CARLA reports no "left
  lane" across the centre line; prepare_drive finds neighbours geometrically.
  xodr lane headings are off at piece ends: env_drive resamples routes at 1 m.
- Dashboard helpers must not call CARLA while its port is closed (a failed
  connect holds Python's lock and freezes every page for 5–25 s).
- Mesh coordinates in `maps/build/<Map>/meshes` have y = north; CARLA y = south.
- `RecurrentPPO.load()` / `PPO.load()` keep the saved settings (`ent_coef`,
  learning rate): train.py now sets them after loading (`--ent-coef`, `--lr`).
  `--resume` takes the **newest file by time**; to start from a given brain use
  `--checkpoint FILE`. Resuming a brain across a reward change is a new run:
  watch explained variance and the health probe (section 13).
- No-fly zones: `rl_delivery/maps/<Map>.json` holds a copy made by prepare_map that goes stale
  when the zones are redrawn on the dashboard; env_nav and the CARLA bridge read
  `data/delivery_zones.json` (2026-11-24). The fleet world still uses the copy: rerun prepare_map.
  飛行禁止区域の写しは古くなるので、航法と CARLA ブリッジは delivery_zones.json を読む。
- OpenDRIVE `<speed max>` is in **m/s** unless it has a `unit`: until 2026-11-13
  prepare_map / prepare_drive stored it as km/h, so the driving brain learnt
  8.3 km/h limits on 30 km/h roads. `road_speeds()` converts now.
- `research_log.py` copies each run's progress from the file named in `RUNS`
  every time it runs: when a trainer starts a fresh progress file (no
  `--resume`), first freeze the old run's rows in their own file
  (`results/<brain>_progress_<run>.csv`) and point the run there.
- A success number at 0 % for a whole evaluation series means stop and look,
  not "keep training": the 11-11 nav run went ~55 M steps like that.
- The CARLA bridge exists (`delivery/rl_bridge.py`, `--policy-nav`,
  `--policy-drive`, `--policy-recovery`; status in `docs/RL_CARLA_BRIDGE.md`).
  Testing needs the demo stopped or restarted: ask the user.

## 10. Findings so far (material for the paper)

Lessons that hold across the brains (evidence: `rl_delivery/research/changes.csv`,
`runs.csv`, progress curves):
1. **Reward hacking is the norm, not the exception**: 7 distinct tricks in 2
   days (climbing, hovering until time-out, circling, idling until stranded,
   standing still, waiting, crawling). Each fix was a world rule or a cost, never
   scripted behaviour. Detect them by a failure type rising while success stays flat.
2. **Avoidance-by-inaction** (do nothing = no crash) appeared in every brain
   whose failure costs outweighed early progress; costing time-outs / idling
   as much as a failure removed it each time.
3. **Potential-based shaping** (closeness reward that falls equally when moving
   away) stopped circling and hovering and took navigation from 0 % to ~70 %
   reached (one leg).
4. **Curriculum** (short trips first) was needed: 0 % reached on 200 m trips
   from scratch vs 69 % after starting at 80 m.
5. **Success criteria matter**: an over-strict landing rule gave 0 % for 2.6 M
   steps; a realistic one gave 56 % within ~1 M steps.
6. **Semi-MDP credit**: in an event-driven world, per-decision rewards made
   short actions (waits) look cheap; costs must reflect time, or idle-with-work
   must be priced.
7. **Action design matters for exploration**: an asymmetric pedal kept SAC at
   standstill; PPO's clipped Gaussian saturated at the action bounds.
8. **Evaluation protocol matters**: deterministic (argmax) tests of an early
   masked policy showed "always wait" while its sampled behaviour delivered 29/h.
9. **Environment bugs look like learning failures**: a trip-picker fallback
   (41 % broken trips) and a 100× battery-draw bug were found only by looking at
   replays / traces, not curves.
10. Algorithm notes: RecurrentPPO (memory) learnt wind compensation for route
    following (beat PID: 100 % vs 90 % finished, 0.72 vs 1.38 m, 0 vs 10 %
    crashes in full wind); SAC for continuous driving after PPO saturation.
11. **Nav on the detailed (1 m) OitaKosen map, 2026-11-30 overnight** (`rl_delivery/results/nav_hd_overnight.md`):
    on the 161 recorded CARLA trips re-flown in the practice world, the 1 m height map alone lifts today's brain
    (`step_070498324`) from 135 to 142 completed (the 2 m grid caused ~6 false obstacle crashes), with no training.
    Fine-tuning on the 1 m map did not beat that: best clean run 135, best run with CARLA-style missions 140
    (52/59 in wind vs 46, but 8 calm trips fewer). Fine-tuned brains fly ~25 % faster on ~45 % less battery but
    3-6 m from buildings instead of ~12 m. Needed for any fine-tune of this brain: lr <= 2e-5 and `--ent-coef 0`
    (the default 0.005 bonus on resume and lr 1e-4 made it steadily worse). Live CARLA check 12-01 (161-162 flights each):
    current brain 2 m map 84.2 %, 1 m map 88.2 %, best A 88.3 % (faster, less battery, better in wind), best B 81.0 %;
    no difference significant (Fisher p >= 0.09), and the practice replay ranked A and B the wrong way round.
    **Chosen 12-01: the default brain `step_070498324` now flies on the 1 m grid** (checkpoint JSON `heights: 1m`;
    maps without a 1 m grid fall back to 2 m). / 12-01 決定：既定の脳は 1 m 格子で飛ぶ（1 m 格子の無い地図は 2 m）。
    / 詳細（1 m）高さ地図での航法脳（11-30 夜）：CARLA で記録した 161 試行を練習世界で再飛行すると、地図を 1 m に
    するだけで現行脳が 135 → 142 完了（2 m 格子の誤った障害物衝突が約 6 件）。1 m 地図での追加学習はこれを超えず、
    最良は 135（地図のみ）と 140（CARLA 型任務あり、強風 52/59 対 46、穏やかな日は 8 少ない）。追加学習した脳は約 25 %
    速く電池を約 45 % 節約するが、建物から 3〜6 m（現行は約 12 m）を飛ぶ。追加学習には lr 2e-5 以下と
    `--ent-coef 0` が必要。実際の CARLA（12-01、各 161〜162 飛行）：現行脳 2 m 地図 84.2 %、1 m 地図 88.2 %、
    最良 A 88.3 %（速く電池が少なく、強風に強い）、最良 B 81.0 %。いずれも有意差なし（Fisher p ≥ 0.09）。練習世界の再飛行は
    A と B の順位を逆に予測した。

To make these claims in a paper: rerun each as a controlled comparison with
3–5 seeds through the experiment queue (`rl_delivery/research/README.md`),
e.g. with / without shaping, curriculum, landing tolerance, symmetric pedal,
idle cost; RecurrentPPO vs PPO vs SAC for navigation; SAC vs PPO vs TD3 for driving.

## 11. Status (2026-11-13 15:40 JST)

| Brain | Latest (test set) | Stage |
|---|---|---|
| Drone navigation | run nav_v7_fix from the 24 M brain (15:33): first evaluation 75 % delivered, 62 % landed at 300 m, health normal | re-climbing the distance curriculum with alarms on |
| Fleet | 14–17 deliveries/h (pod / drone brains, 11-12) vs 36 for the rule flow at the CARLA rate | needs work |
| Pod driving | retired 2026-11-16 (the pod is driven by code); last runs: resumed 32.5 M 58 % reached / 31 % kerb, fresh experiment 83 % / 10 % on 150 m routes | — |
| Drone mission | retired | — |

## 12. Next

1. Get each brain to its milestone in the pretend world (navigation: ≥ 70 %
   landed at ≥ 300 m with wind; driving: ≥ 75 % of 400 m+ routes with traffic,
   lawful; fleet: beat the rule flow).
2. Driving brain inside the fleet world (pod driving), navigation brain inside
   it (drone flying), top-up training of the fleet brains.
3. Driving world: pedestrians at crossings, cross traffic at junctions.
4. CARLA bridge (`delivery_sim --policy`, `docs/RL_CARLA_BRIDGE.md`), tests with the user's go-ahead.
5. Paper experiments through the queue once a brain's design is stable
   (algorithms, ablations, 3–5 seeds), tables / charts with `compare.py`.
6. Mini Pods and porter bots as more agent types (same fleet world design).
7. Optional: CUDA PyTorch for the RTX 5080 (faster network updates).

## 13. Navigation KPIs and health alarms (2026-11-13)

Computed by `train.py` at every evaluation (16 fixed test trips, deterministic)
and written to `results/nav_progress.csv` and each checkpoint's `.json`.
The design started from a proposal by Argon (`docs/NAV_FIX_BRIEF.md` was its
brief); thresholds are calibrated on the 2026-11 collapse (one run: treat them
as first values). / 評価ごとに計算する航法の KPI と、崩壊を検知して学習を止める警報。

**Outcome / 成果**

| Column | Definition | Target |
|---|---|---|
| `delivered`, `reached` | share of trips that hovered at the drop / landed on the pod | ≥ 80 % / ≥ 70 % at 900 m |
| `crash`, `crash_<cause>`, `timeout` | share of trips ending that way (pod, obstacle, no-fly, ceiling, battery) | crash ≤ 20 %; no cause rising alone |
| `ret_mean` | mean undiscounted return of the trips | ↑ |
| `zero_gap` | `ret_mean` minus the "do nothing" policy's return on the same trips (cached per world version / wind / distance in `results/nav_zero_baseline.json`) | ≥ 15 (alarm below) |
| `progress_drop`, `progress_pod` | per leg: (start − end horizontal distance) ÷ start; the pod leg only on delivered trips | → 1 |
| `speed_useful` | horizontal distance closed on both legs ÷ trip time (m/s) | ≥ 2 (the collapsed brain: ~1) |
| `landing_batt` | battery left on landed trips (%) | ↑ |
| `min_clear_p10` | 10th percentile of each trip's closest approach to anything (m) | ≥ 0.8 |

**Training health / 学習の健全性**

| Column | Definition | Healthy (24 M) | Collapsed |
|---|---|---|---|
| `probe_std_min` | smallest per-command spread of the deterministic action over 300 fixed observations (`results/nav_probe_obs.npy`, from the 24 M brain's flights) | 0.31 | 0.003 (alarm < 0.12) |
| `probe_abs_mean` | mean \|action\| over the same observations | 0.38 | 0.01 (alarm < 0.15) |
| `log_std_min/max` | the policy's exploration noise (floored at `--log-std-min`, default −2.0) | −1.3 | −6.5 |
| `dact_mean` | mean command change per step in the test trips | — | ~0 |
| `lstm_std` | spread of the LSTM state over a trip (memory in use) | — | — |
| `explained_var`, `approx_kl` | PPO update statistics averaged since the last evaluation | EV 0.6–0.85 | — |
| `alarm` | `collapse` (probe below its limits), `crash` (≥ 80 %), `zero_gap` | empty | — |

**Automatic stop / 自動停止:** two `collapse` alarms in a row, or three
evaluations with crash ≥ 80 %, write `results/STOP_nav` with the reason (also in
`train_state_nav.json` → `alarm`); roll back to the last healthy checkpoint
(`--checkpoint`) and fix the world or reward. The curriculum does not advance
while any alarm is on.

## 14. Porter bots (Mini Delivery Pods of the LMH-3 hub) / ポーター（ミニポッド）

**Started 2026-11-26 (user decisions):** the LMH-3 hub ("mini pod") stays code; its three
porter bots are pure RL, drive **on the sidewalk**, see the **goal only** (no route), no
safety layer; hand-overs: **door drop** and **lobby** (through the door to the counter;
the locker port is not used). Two brains: driving (this section) and hub crew (later).

- **Map** `rl_delivery/porter_map.py` (maps/.venv, scipy) -> `maps/<Name>_porter.npz` +
  `<Name>_porter_dist.npy` (memory-mapped): 0.5 m surface grid in CARLA's frame (WALL,
  WALK, CROSS, ROAD, LAWN, PRIVATE, LOBBY, DOOR, SIDE = roadside strip 路側帯), crossings
  with their pedestrian signal (hokousha.json), a door per building (drop 0.85 m out, rear
  to the door), lobbies in buildings >= 250 m2, kerb-side and roadside hub spots with three
  bays (ramp foot 1.7 m out), walking-cost distances per goal (reward only). World physics:
  a kerb next to a pavement is a wall (8.5 cm wheels) except kerb ramps within 1 m of a
  crosswalk; a road edge with no pavement is passable; posts are walls, flat street items
  and tree crowns are not; building footprints are walls.
- **World** `rl_delivery/env_porter.py`: skid-steer bot (1.6 m/s forward, 0.6 back, 90 deg/s),
  DT 0.25 s; tasks door / lobby / return (reverse into the bay facing out); pedestrians
  walk pavements, strips and crosswalks, wait for green, stop in front of the bot; signals
  90 s cycle (30 green, 6 flashing). Observation 118: goal (robot frame, distance, wanted
  facing), own and goal position (map-normalised), heading, speed, battery, mode, time,
  surface under it, 3 x 24 rays (walls; road + grass; crosswalks), nearest crossing +
  signal, 4 nearest pedestrians. Action: speed, turn, hand-over. Reward: walking-cost
  progress, -0.01/step, road -0.15/step, grass -0.03, red crossing -0.3, flashing -0.1,
  bump -0.5, near a person -0.3 x closeness, hit -30 (ends), delivered / docked +30,
  wrong hand-over -1, flat -20, 40 bumps = stuck -10, timeout -5.
- **Baseline to beat** `rule_policy` (uses the distance map the bot never sees): 79 % at
  30 m, about 60 % door / 45 % dock at 40-150 m on Sakuragaoka.
- **Train** `python -m rl_delivery.train --brain porter --map OitaKosen --envs 16 --hours N`
  (RecurrentPPO, LSTM 256; curriculum from 30 m, x1.3 when 70 % succeed, up to
  `--dist-max` 800 m); `results/porter_progress.csv`, `checkpoints/porter/`, stop with
  `results/STOP_porter`. Tests: `tests/test_env_porter.py`.
- **Not yet:** cars on the road (red crossing is a penalty, no vehicle), slopes (top-down),
  the hub-crew brain (in CARLA the lobby is simulated at the entrance: the buildings are solid).
- **CARLA bridge (2026-11-27):** `delivery/porter_bridge.py` (`--policy-porter`, `tests/test_porter_bridge.py`;
  failed legs leave a snapshot in `data/porter_debug/`). Two training/CARLA gaps fixed: (1) the real LMH-3
  bays are 0.66 m apart (practice hub 1.0 m), so per-bay openings left solid ends and the bots circled the
  hub (replay 0/18 docked); the bridge now opens the whole bay side as in training (18/18). (2) The trip-time
  input was always 0 (`max_steps` 1e9); it now follows training (2.2 x 1.3 x straight line + 60 s, held at 1).
  Stand-in test 5/8 -> 7/8 deliveries, 3/5 -> 6/7 docks. Long-term: train with the real bay spacing.
  CARLA ブリッジ：実車ベイ間隔（0.66 m）との差と経過時間入力を修正。今後は実際の間隔で学習する。
- **Porter v3 (2026-11-27 15:20 -> Mon 11-30):** training with the real hub. `PorterEnv(hub_geom="lmh3")`
  builds the LMH-3 (3.25 x 1.48 m, bays 0.66 m apart, dock 0.31 m in, ramp foot 2.0 m out) on every hub spot;
  `ped_yield` = share of pedestrians that stop / step aside (the rest walk on like CARLA's walkers). Both are
  `train.py` flags (`--hub-geom`, `--ped-yield`) saved in the checkpoint JSON; the bridge paints the hub the way
  the brain trained (`lmh3`: per-bay openings as in training; older brains: the full-side opening). The bridge
  now moves the pod by exact training steps (0.25 s, wall test at the end point) and only interpolates the
  pose at the sim rate: the 0.05 s wall tests made bots stick to kerbs and the dock (bridge bumps per trip
  115 -> 13, v2 both legs 25 -> 55 % without walkers). New test `rl_delivery/research/porter_bridge_eval.py`
  (same trips for every brain through the bridge at the real hub, CARLA-like walkers, `--native` = the same
  trips in the practice world). Runs: research/exp/porter_v3 (lmh3) and porter_v3w (lmh3 + ped_yield 0.5),
  both from v2 21.83 M at lr 1e-4; checks in results/porter_checks.md. `--paint lmh3` paints the real hub for
  every brain: the full-side opening is an easier hub, so v2 is compared at the real hub (22:40: v2 both legs /
  hits at walkers 4 = OitaKosen 38/25 %, Sakuragaoka 25/48 % there, against 42/18 and 57/28 % with its own painting).
  ポーター v3：実車 LMH-3 ハブ（ベイ間隔 0.66 m）とよけない歩行者で再学習。ブリッジの移動を学習と同じ 0.25 s 刻みに。
  `--paint lmh3` で全ての脳を実車ハブの壁で採点（側面全開の描き方は易しいため、v2 も実車ハブで比較する）。
  **Result (Mon 11-30 05:35):** the winner is porter_v3w (50 % non-yielding pedestrians) run 20261129_072254
  step 81,925,672, installed as `checkpoints/porter/step_081925672_v3.zip` (JSON: hub_geom lmh3, ped_yield 0.5,
  ped_obs). Bridge test at the real hub, 40 trips, both legs / hits: walkers 4 = OitaKosen 50/22 %, Sakuragaoka
  75/22 % (v2 38/25, 25/48; sum 125 vs 63; v2 with its own easier painting 42/18, 57/28 = 99); walkers 0 = 57/0,
  70/0 (v2 38/0, 48/0); walkers 12 = 22/55, 25/68 (v2 12/55, 10/78). Lost legs (stuck / timeout) at walkers 0:
  42/30 % (v2 62/52). Selection: walkers-4 sum without more hits than v2, over about 50 bridge-tested checkpoints of
  both runs (the training score did not predict the bridge score). Runner-ups: v3w 052232/80,725,672 (120),
  v3w 192238/84,525,672 (113), v3 062243/122,325,672 (110). Dense crowds (12 walkers) still cause most hits.
  結果：50 % よけない歩行者で学習した v3w 81,925,672 を `step_081925672_v3.zip` として採用。実車ハブ・歩行者 4 人で
  両区間成功 OitaKosen 50 %・Sakuragaoka 75 %（v2 は 38 %・25 %）、接触 22 %・22 %（v2 は 25 %・48 %）。
  歩行者 12 人の混雑ではまだ接触が多い。
- **Paper 2 results page (preliminary, 2026-11-26):** `/paper2` (header link "Paper 2 results"), data
  from `rl_delivery/paper2_report.py` (`/rl/paper2/data`): the learning curve, evaluations of the
  latest porter brain vs the rule on the same trips at 30-400 m (`--eval`, saved as
  `research/paper2/eval_<time>.json`), the data sheet `research/paper2/paper2_results.csv`, and the
  30-minute checks (`results/porter_checks.md`). The matched B baselines of Paper 2 come later.
- **2026-11-26 17:25 fix (check at 3.5 M steps):** docking was learned (50-88 %) but door / lobby
  stayed at 0 %: the bot reached the drop point (within 0.1 m) yet never pressed hand-over (a wrong
  press cost -1 and nothing rewarded the pose, so the press output collapsed). Now: hand-over is
  automatic after 1 s standing still in the pose (like docking; pressing still works), within
  2.5 m the progress potential adds the facing error (POSE_W 1.5 m per pi), wrong press -0.2, pose
  0.6 m / 40 deg. Resumed from the 3.5 M brain.
- **2026-11-26 18:55 fix (10 M steps, 145 m):** success 42-62 % vs the rule 33 %, but pedestrian hits
  rose to 12-38 % of trips; 12 replayed hits were all at full speed (1.6 m/s) with ~0.2 s of
  near-miss before contact, mostly head-on on roadside strips. Added a cost within 2.5 m of a person
  proportional to closeness x own speed (R_FAST_NEAR -0.4) and raised the hit to -50. Resumed.
- **2026-11-26 19:25 fix (12 M steps, 188 m):** hits stayed at 12-46 % (the -0.4 near cost was still
  smaller than the progress reward at full speed). Near cost -1.0; pedestrians now slow down and step
  sideways (0.3 m per step, if there is room) when the bot comes at them within 2 m (people do this on
  narrow paths; head-on meetings on 1.25 m roadside strips were otherwise unavoidable); training tests
  36 trips instead of 24 (less noise). Resumed.
- **2026-11-26 20:25 fix (16 M steps, 414 m):** success plateaued at 50-67 % (rule 17 %), hits 17-33 %
  per trip; the bot did not slow near people at all (1.52 m/s within 2.5 m vs 1.41 overall). Added a
  walking-pace rule (faster than 0.8 m/s within 2 m of a person: -1 per step, counted as fast_near_s)
  and raised the hit to -100. Resumed.
- **2026-11-26 21:25 change (20 M steps):** the bot still drove above walking pace on 94 % of steps
  within 2 m of a person (encounters were only ~2.5 % of steps, a weak signal). Pedestrians 10 -> 20,
  spawned within 30 m (was 45 m), respawned beyond 35 m. Evaluations from here on are in the busier
  world (not comparable 1:1 with earlier rows). Resumed.
- **2026-11-26 21:55:** with 20 pedestrians at 414 m success fell to 6-17 % (timeouts, stuck, twice the bumps). Rolled back to step_020029776 and restarted the curriculum at 150 m in the busier world.
- **2026-11-26 22:55:** hits still 17-39 % at 150 m. Added optional pedestrian inputs (PorterEnv ped_obs, train --ped-obs: nearest distance, closing speed, time to contact, in-path; env_for() picks the right world for a checkpoint) and started a parallel fresh run porter_v2 (research/exp/porter_v2/, 8 envs) beside the main run.
- **2026-11-27 00:20:** main run stopped (no gain at 150 m since 21.3 M steps, success 28-69 %, hits 17-44 %; checkpoints kept as fallback). porter_v2 (ped_obs) learning with ~0 % hits: resumed from its latest checkpoint with 16 envs (new run dir under research/exp/porter_v2/).
- **2026-11-27 04:50:** porter_v2 reached 414 m but hits rose to 22-31 % per trip there; rolled back to step_017225672 (318 m, 78 % success, 8 % hits) with the curriculum capped at 318 m (--dist-max 318) to consolidate before the morning evaluation.
- **2026-11-27 05:50:** porter_v2 collapsed at 19.8 M steps (success 50 % -> 3 % in one evaluation; timeouts and bumps up): rolled back to step_018625672 and resumed with learning rate 1e-4 (train_porter now applies --lr to a resumed model).
- **2026-11-27 08:50 result:** head-to-head in the 20-pedestrian world (same 36 trips per length):
  porter_v2 at 21.83 M steps (pedestrian inputs) succeeds 78 / 64 / 78 % at 150 / 300 / 414 m with
  8 / 8 / 11 % pedestrian hits; the rule baseline 61 / 25 / 14 %; the old main brain (no pedestrian
  inputs) 50 / 47 / 33 % with 42 / 31 / 58 % hits; v2's final 28.9 M checkpoint 69 / 75 / 67 %
  (8 / 6 / 14 %). Kept v2 21.83 M as `checkpoints/porter/step_021825672_v2.zip` (dashboard, Paper 2).
  Lessons: the hand-over must not be a separately rewarded press (automatic in pose); pedestrian
  safety needed explicit distance / closing-speed / time-to-contact inputs, not only penalties;
  PPO collapsed once at 19.8 M (rollback + lr 1e-4); trips beyond ~320 m raised hits again.

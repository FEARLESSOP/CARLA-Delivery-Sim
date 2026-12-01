# Brains of the delivery fleet: what each one does, how good it is, what is next

**Written 2026-12-01.** One page for every "brain" (decision maker) of the delivery fleet in the HIL rig:
the LastMile pod, the drones, the Mini Pod hub and the porter bots. For each: its purpose, whether it is
reinforcement learning (RL) or code, what it does well, what still needs work, and, where no RL exists yet,
what is recommended instead. Details and evidence: `PythonAPI/hil_sim/docs/RL_DELIVERY.md` (all RL brains),
`docs/PAPER1_BASELINES.md` (drone recovery study), `docs/RL_CARLA_BRIDGE.md` (running brains in CARLA),
`rl_delivery/results/nav_hd_overnight.md` (latest drone-navigation test).

**2026-12-01 作成。** 配送車両群の「頭脳」（判断する仕組み）を一覧にした。LastMile ポッド・ドローン・
ミニポッド（ハブ）・ポーターロボットのそれぞれについて、目的、RL かコードか、得意なこと、課題、
RL が未着手の場合の推奨を記す。詳細と根拠は上記の文書を参照。

---

## At a glance / 一覧

| Vehicle | Brain | RL or code | State (2026-12-01) | Used in CARLA? |
|---|---|---|---|---|
| Drone | **Navigation** (flies the drone, finds its own path) | RL, RecurrentPPO | **in use**: `step_070498324` on the 1 m height map, 88 % of flights completed live | yes (`policy_nav`) |
| Drone | **Recovery decision** (where to go after a drop; Paper 1) | RL + look-ahead (B4) | **research result**: beats every baseline in the practice world; CARLA run positive | optional (`paper1_recovery`) |
| Drone | Fleet decisions (height, wait / go home, accept tasks) | RL, MaskablePPO | trained once, **out of date** (rules changed 11-16) | no |
| LastMile pod | Fleet decisions (stops, launches, meeting points, lockers, charging) | RL, MaskablePPO | trained once, **below the rule flow**, out of date | no |
| LastMile pod | Driving | **code** (CARLA BasicAgent + Japan rules) | in use; RL driving retired 11-16 (user decision) | yes |
| Mini Pod hub (LMH-3) | Driving and hub operation | **code** (user decision 11-26) | in use | yes |
| Porter bot (P1-P3) | **Driving** (sidewalk robot, door / lobby drop, back into the hub) | RL, RecurrentPPO | **in use**: v3 `step_081925672_v3`, 50-75 % of trips both legs at the real hub | yes (`policy_porter`) |
| Porter bot | Hub crew (which bot takes which parcel, rescue, charging) | planned RL | **not built**: code rules today | — |

In one line: two RL brains already fly / drive in CARLA (drone navigation, porter driving), one research
brain is proven in the practice world (drone recovery, Paper 1), the fleet brains need retraining, and the
hub and pod driving are code by the user's choice.
要約：CARLA で動いている RL はドローン航法とポーター走行の 2 つ。ドローン回収判断（Paper 1）は練習世界で
有効性を確認済み。艦隊判断の脳は再学習が必要。ハブとポッドの運転はユーザーの判断でコード。

---

## 1. Drone / ドローン

### 1.1 Navigation brain (RL, in use) / 航法の脳（RL・使用中）
- **Purpose:** fly each drone from the pod roof to the customer, lower the parcel, then fly to the meeting
  point and land on the moving pod's roof, in hidden, realistic wind, round buildings, trees and no-fly zones.
  Thrust, tilt and yaw 20 times a second. Pure RL: no geofence, no emergency stop (user rule).
- **How:** `rl_delivery/env_nav.py`, RecurrentPPO with an LSTM (memory lets it feel the wind it cannot see),
  trained in the practice world on OitaKosen, 70.5 M steps. Checkpoint `rl_delivery/checkpoints/nav/step_070498324`.
- **Good at:**
  - Finishing flights in CARLA: **88.2 %** completed live on the 1 m height map (93/103 calm, 49/58 windy),
    up from 84.2 % on the old 2 m map, with no retraining.
  - Wind compensation: in the earlier route test it beat a PID controller (100 % vs 90 % finished, 0 vs 10 %
    crashes in full wind).
  - Keeping a safe distance: it passes about 12 m from buildings.
- **Needs work:**
  - Obstacle crashes are most of the failures (8 calm, 2 windy per ~160 flights), plus no-fly breaches in
    wind (6 per 58 windy flights).
  - Fine-tuning is fragile: learning rates above 2e-5 or the default entropy bonus made it worse; fine-tuned
    brains fly faster and on less battery but closer to buildings (3-6 m).
  - The practice-world replay test ranked fine-tuned brains wrongly (B: best in practice, worst live), so
    every candidate must be judged in live CARLA.
  - Only OitaKosen has a 1 m height map; other maps use the 2 m grid. SakuragaokaV2 has no drone map yet,
    so the brain cannot fly there.
  - No difference between the candidates was statistically significant (about 160 flights each).
- **Next:** more live seeds to separate the current brain from fine-tune A; reward near-misses in the
  practice world so fine-tunes keep their margin; build the drone maps (`prepare_map`, `prepare_heights`)
  for other towns.
- 要約：ドローンを顧客まで飛ばし、荷物を降ろし、走行中のポッドに着地させる。CARLA で 88.2 % の飛行を完了。
  課題は障害物衝突、強風時の飛行禁止区域侵入、追加学習の不安定さ、練習世界の評価が実機と食い違う点。

### 1.2 Recovery decision (Paper 1, RL + look-ahead) / 回収先の判断（Paper 1）
- **Purpose:** when a drone has dropped its parcel, choose where it recovers (the pod at a stop, charger A,
  charger B, ...) so the **whole fleet** delivers more on time. This is the research question of Paper 1.
- **How:** six methods on one decision world (`rl_delivery/paper1/`): B0 rule, B1 PPO, B2 Maskable PPO,
  B3 Maskable PPO + forecast inputs, **B4 = Maskable PPO + short rollouts (proposed)**, B5 rollouts without
  learning. 3 seeds each, 7 scenarios x 30 paired test days.
- **Good at:** B4 beats every baseline on every main measure in the practice world, e.g. vs B3:
  +0.58 on-time parcels/h, -22 s from drop to ready, +0.45 delivered/h (all significant). In CARLA the
  revised B4 delivered 70.6/h vs 66.9 for the sim's rule, with shorter order waits (one run per arm).
- **Needs work:** the first B4 sent 40-50 % of drones to a charger in CARLA (practice world ~15 %): the
  look-ahead amplifies value errors when CARLA differs from the practice world. The fix (trust B2 when it is
  ≥ 95 % sure) costs about a quarter of B4's lead. More CARLA runs are needed for firm conclusions.
- 要約：配達後のドローンの回収先を選ぶ。提案手法 B4 は練習世界で全比較手法に有意に勝ち、CARLA でも良好
  （1 回ずつの比較）。実機との差で先読みが誤る問題は、B2 が確信している時は従う安全策で解決したが、その分
  効果が少し減る。

### 1.3 Fleet decisions for the drone (RL, out of date) / 艦隊判断（ドローン側）
- **Purpose:** the drone's own choices inside the fleet: cruise height at launch; after the drop, go to the
  meeting point or home to a station; while hovering, keep waiting or give up; as a standby, accept a task.
- **How:** `env_fleet.py` DroneView, MaskablePPO, trained in turns with the pod brain; checkpoint
  `checkpoints/fleet_drone` (2026-11-12).
- **Good at:** learned the flow end to end in the pretend fleet world.
- **Needs work:** trained with behaviour masks that were removed on 11-16 (pure-RL rule), so it must be
  retrained before use; inside the fleet world flights are still a quick estimate, not the navigation brain.
- 要約：打ち上げ高度・待機か帰還か・待機中の任務受諾を選ぶ。11-16 に規則が変わったため再学習が必要。

---

## 2. LastMile pod (LMP-4) / LastMile ポッド

### 2.1 Fleet decisions (RL, needs retraining) / 艦隊判断（RL・再学習が必要）
- **Purpose:** run the delivery round: where to stop for a drone round (open sky), how many drones to launch,
  which meeting point, which parcel locker for face-to-face orders, when to call a standby swap, when to
  charge. One shared brain for every pod.
- **How:** `env_fleet.py` PodView, MaskablePPO (28 masked actions), checkpoint `checkpoints/fleet_pod` (11-12).
- **Good at:** it learned to deliver and manage its battery in the pretend world (14-17 deliveries/h).
- **Needs work:** **below the rule flow** (36.5 deliveries/h at the CARLA rate); trained with masks that
  were removed on 11-16, so retrain; reward hacks seen before (idling until stranded, ignoring chargers) need
  watching; not yet tested in CARLA.
- **Recommended next:** retrain both fleet brains together under the current rules; put the real drone
  navigation inside the fleet world (or its measured success / time) before judging; beat the rule flow
  before any CARLA test.
- 要約：停車位置・発進数・合流地点・ロッカー・交代・充電を判断する。現在はルールの流れ（36.5 件/時）に
  届かず（14〜17 件/時）、規則変更後の再学習が必要。

### 2.2 Driving (code) / 運転（コード）
- **Purpose:** drive the pod on the road: lanes, signals, 止まれ stop signs, speed limits, yield to walkers.
- **How:** CARLA's BasicAgent with the Japan traffic rules (`delivery/rules.py`, `traffic_profile.py`).
  The RL driving brain (`env_drive.py`, SAC) was **retired on 2026-11-16** by the user: it kept failing in
  CARLA (best 83 % of 150 m routes, 10 % kerb strikes). Do not retrain it.
- **Good at:** lawful, predictable driving on every map; no training needed.
- **Needs work:** it is a rule system: stuck situations are handled by recovery code (map guide ch. 33).
- 要約：ポッドの運転は CARLA の BasicAgent と日本の交通ルール。RL の運転はユーザー判断で廃止。

---

## 3. Mini Pod hub (LastMile Hub LMH-3) / ミニポッド（LMH-3 ハブ）

- **Purpose:** the road vehicle that carries parcels to a neighbourhood, parks at a kerb spot and releases
  three porter bots; charges at a station with its bots on pads behind it.
- **How:** **code** (`delivery/lmh_rig.py`, `HubCrew`): a state machine ported from the user's web viewer
  (scan, divert, load, release, roll out, return, reverse into the bay, charge). The user decided on
  2026-11-26 that the hub stays code, like the pod's driving.
- **Good at:** exact, repeatable animation and timing; charging at stations.
- **No RL so far. Recommended instead:**
  1. Keep the hub's driving as code (BasicAgent + Japan rules, as for the pod).
  2. Put its **decisions** (which kerb spot to park at, when to recall the bots, when to charge) into the
     planned porter **hub-crew brain** (section 4.2), where they interact with the bots' work.
  3. Until then, improve the rules with data: log trip times per spot and choose the spot with the lowest
     total porter walking cost (`porter_map` already has the costs).
- 要約：近所まで荷物を運び、路肩に停まってポーター 3 台を出す車両。ユーザー判断でコードのまま。推奨：運転は
  コード、停車位置・呼び戻し・充電の判断は計画中のハブ運用の脳にまとめる。

---

## 4. Porter bots P1-P3 (the hub's small sidewalk robots) / ポーターロボット

### 4.1 Driving brain (RL, in use) / 走行の脳（RL・使用中）
- **Purpose:** take one parcel from the hub along pavements, roadside strips and crosswalks to the customer
  and hand it over (**door drop** or **lobby** delivery), then reverse back into its bay; sees only the goal
  (no route), obeys pedestrian signals, keeps clear of people. Pure RL, no safety layer.
- **How:** `rl_delivery/env_porter.py` (0.5 m surface map from `porter_map.py`), RecurrentPPO (LSTM 256),
  trained with the real LMH-3 hub geometry and pedestrians that half the time do not step aside.
  Checkpoint `checkpoints/porter/step_081925672_v3` (2026-11-30); CARLA bridge `delivery/porter_bridge.py`.
- **Good at:** both legs (deliver + dock) on **50 % of trips on OitaKosen and 75 % on Sakuragaoka** at the
  real hub with 4 walkers (previous v2: 38 % / 25 %); docking into 0.66 m-apart bays; beats the rule baseline
  on long trips (practice world 78 / 64 / 78 % at 150 / 300 / 414 m vs 61 / 25 / 14 %).
- **Needs work:** hits in crowds (12 walkers: 55-68 % of trips touch someone); lost legs (stuck or timeout:
  30-42 % with no walkers); trips beyond ~320 m raise hits again; no cars or slopes in its world yet; in CARLA
  the lobby is simulated at the entrance (buildings are solid).
- **Next:** cars at crossings and slopes in the practice world; denser-crowd training with the
  time-to-contact inputs; judge every candidate through the bridge test (the training score did not predict it).
- 要約：歩道・路側帯・横断歩道を通って玄関前またはロビーへ届け、ハブのベイに後退で戻る。実車ハブで両区間成功
  50 %（OitaKosen）・75 %（Sakuragaoka）。課題は混雑時の接触、立ち往生、車と坂の無い学習世界。

### 4.2 Hub crew (planned RL, not built) / ハブ運用（計画中・未着手）
- **Purpose:** decide for the three bots together: which bot takes which parcel, reassign when a trip goes
  badly (the Paper 2 question), defer an order, send a bot to rescue a stuck one, when to charge.
- **Today:** fixed code rules in `HubCrew` (next free bot, fixed order).
- **Recommended instead (until built):**
  1. A clear rule baseline to beat: nearest-free-bot by walking cost (from `porter_map`'s distance field),
     battery threshold for charging, rescue after N s stuck.
  2. Then RL like the fleet brains: MaskablePPO on an event-driven world that uses the driving brain's
     measured success and trip times, trained in the practice world, judged in CARLA.
- 要約：3 台への割り当て・再割り当て（Paper 2）・保留・救援・充電を決める。現状はコードの固定ルール。
  まず歩行コスト最短の空き機などのルールを比較基準として作り、その後 RL にする。

---

## 5. Retired brains / 廃止した頭脳

| Brain | Why retired | Replaced by |
|---|---|---|
| Pod driving (SAC, `env_drive.py`) | kept failing in CARLA; user decision 2026-11-16 | code (BasicAgent + Japan rules) |
| Drone mission (`env_mission.py`) | old one-pod world | fleet brains |
| Drone flight (`env_flight.py`) | followed a given route | navigation brain |

---

## 6. What holds for every brain / 全ての頭脳に共通すること

- **Practice world first, CARLA to judge.** Training directly in CARLA is far too slow: about 9 days per
  drone-navigation seed (70 M steps at ~90 steps/s live) and months for a recovery-decision seed
  (~37 decisions per 45 min). The practice world does the same in about a day or under an hour.
- **The practice world can mislead.** Fine-tunes that won there lost in CARLA (drone navigation), and the
  look-ahead over-reacted to CARLA's differences (Paper 1). Always confirm in live CARLA, with enough runs
  for statistics.
- **User rules:** nothing hardcoded inside an RL brain (rules only as baselines), no safety layer, wind
  hidden, agents may fail in training, OitaKosen first, checks every 30 minutes during training.
- 要約：学習は練習世界で行い、評価は CARLA で行う（CARLA 内の学習は遅すぎる）。練習世界の結果は実機と
  食い違うことがあるので必ず CARLA で確かめる。ユーザーの規則（RL 内にルールを入れない、安全層なし等）を守る。

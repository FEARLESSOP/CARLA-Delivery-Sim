# Playable delivery: player ↔ delivery_sim protocol / プレイヤーと配送シムの通信

Two processes (both passive: neither ever ticks the world or changes its settings):

- `play_delivery.py` — the player's window: reads the gamepad (Steam Input = Xbox layout) or the keyboard,
  sends **input packets**, renders the camera + HUD from **state.json**.
- `delivery_sim.py --player-pod N` — owns van N's `VehicleControl` and its drones' motion; reads the input
  packets, publishes the `player` block in `data/delivery_live/state.json`.

2 つのプロセス（どちらもワールドを tick しない）。プレイヤーのウィンドウが入力パケットを送り、配送シムが
ポッドとドローンを動かして state.json の `player` に状態を書く。

## Input packets (player → sim) / 入力パケット

UDP to `127.0.0.1:47800` (`delivery/player.py PLAYER_PORT`), one JSON object per datagram, ~30 Hz, latest wins.
The sim treats the input as stale after 0.5 s (pod: full brake, no throttle; drone: hover).

```json
{"v": 1, "seq": 123, "t": 1795480000.12,
 "throttle": 0.0, "brake": 0.0, "steer": 0.0, "reverse": false,
 "climb": 0.0, "yaw": 0.0, "fwd": 0.0, "right": 0.0,
 "launch_n": 0, "drop_n": 0, "leave_n": 0}
```

- Pod: `throttle` 0..1 (RT), `brake` 0..1 (LT), `steer` -1..1 (left stick X, + = right), `reverse` (toggled by Y).
- Drone (Mode 2): `climb` -1..1 (left stick Y, + = up), `yaw` -1..1 (left stick X, + = clockwise/right),
  `fwd` -1..1 (right stick Y, + = forward), `right` -1..1 (right stick X, + = right). Dead zones applied by the
  window.
- Buttons are **press counters** that only increase (robust to lost datagrams): `launch_n` (A: launch drone /
  put the parcel in the locker), `drop_n` (B: drop the parcel), `leave_n` (X: jacks up and leave the stop;
  pressing throttle after the work is done does the same).

## State (sim → player) / 状態

`state.json` gains a top-level `player` object (absent when no player pod):

```json
"player": {
  "pod": "van1", "pod_actor": 123,
  "control": "pod" | "drone",
  "stage": "driving" | "at_stop" | "parking" | "parked" | "drone_out" | "locker" | "leaving" | "idle",
  "hint": "drive" | "hold_brake" | "press_launch" | "press_locker" | "fly_to_drop" | "press_drop" |
          "fly_to_pod" | "land" | "press_leave" | "wait_order",
  "route": [[x, y, z], ...],          // next ~300 m of the route to the stop, 2 m spacing (CARLA coords)
  "target": [x, y, z] | null,         // the stop where the pod must park
  "stop_kind": "drone" | "locker" | "charge" | null,
  "jacks": 0.0..1.0, "hand_brake": true|false, "speed": m/s, "reverse": bool,
  "drop": [x, y, z] | null,           // the current parcel's drop point (drone)
  "deck": [x, y, z] | null,           // the pod's landing deck (drone)
  "drone": {"id": "...", "actor": 456, "pos": [x, y, z], "alt": m, "battery": 0..1,
            "speed": m/s, "heading": deg, "loaded": bool, "pitch": deg, "roll": deg} | null,
  "parcels_left": 2, "delivered": 5, "message": "optional EN text / JA"
}
```

Coordinates are CARLA world coordinates (x, y, z; y as in CARLA, not flipped).

Notes (sim side, `delivery/player.py`) / 補足（シム側）:

- `hint` may be **`null`** while the sim works on its own (jacks moving, roof / lift / crane, docking at a
  box station, charging, the locker arm, the parcel being lowered); `message` then says what is going on.
  The window should look prompts up with `PROMPTS.get(hint)`.
  `hint` は自動の作業中（ジャッキ・屋根・リフト・横付け・充電・ロッカー・荷下ろし）は `null`。
- The `player` block is rewritten ~10 Hz (the rest of state.json ~2 Hz). `player` は約 10 Hz で更新。
- `drone.id` is the drone's number (int, as in `drones[].id`); `drone.alt` = metres above the road at the
  pod; `route` is `[]` unless the pod is driving. `drone.id` は整数、`alt` はポッド位置の路面からの高さ。
- Rules: park = within 5 m of `target`, < 0.5 m/s, brake ≥ 0.5 held 1 s. Drop window = ≤ 4 m sideways
  from `drop` and < 15 m above it. Landing = ≤ 1.5 m from `deck`, < 2 m above it, ≤ 1.5 m/s (snaps on).
  After launch the drone climbs 3 m by itself, then the sticks fly it. 駐車・投下・着陸の条件。

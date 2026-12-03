# Mirai Mall: Mini Pods (porter bots) indoors

A fictional 3-floor mall (`~/MallModel`, `build_mall.py`) as the CARLA map **MiraiMall**, for the
LastMile hub's Mini Pods. The LMH-3 hub parks in the yellow **MINI POD ZONE** at the kerb in front of
the entrance; its porter bots take the shops' restock in through the open automatic doors, along the
green robot lanes, by the **robot lift** to the shop's floor, to the yellow RESTOCK square just
inside the shop, push the parcel out there and come back. Rule code only (no RL brain).
架空の 3 階建てモール。ハブがミニポッドゾーンに停まり、ポーターがエレベーターで各階の店舗へ補充品を届ける。

## Run it
Dashboard → Launch → preset **Mall · Mini Pods** → Launch (map MiraiMall, 1 hub, 0 drone vans,
4 cars on the loop road, `--delivery-args "--site mall --cam-targets porters ..."`, sim speed 1.0).
In the CARLA window **N / M** (keybinds `pod_cam_prev` / `pod_cam_next`) lock the camera onto the
previous / next porter that is out; move the camera yourself to free it. With no porter out they
cycle the hub.

## Pieces
| File | What |
|---|---|
| `maps/mall/ring.py` | the loop road (one way, 2 lanes, counter-clockwise, mall on the left = keep-left; pavement +1, zone in lane -1) |
| `maps/mall/make_xodr.py` | road logic: 4 roads (straight + 90° arc) linked in a loop, no junctions |
| `maps/mall/export_mall.py` | Blender: mall (lift car / doors left out, shaft open) + CARLA ground, every material baked to a texture, metric box UVs, CARLA names, `lamps.json`, props `MallLiftCar` / `MallLiftDoor`, `mall_layout.json` |
| `maps/mall/ue_mall.py` | editor steps: glass slots translucent, lamp / LED / screen slots emissive, 156 shadowless point lights (CARLA lights only with sun and sky: an enclosed mall is dark) |
| `maps/mall/import_mall.sh` | `build <dir>` on the source-tree PC (import, ue_mall, cook map + props; the packaged CARLA there is not touched); `install <Dist>` here with CARLA stopped |
| `delivery/mall_site.py` | shops → delivery points, walkway graph over the floors with lift legs, `Lift` (FIFO: call, doors, board, ride, alight), `lift_step` for a pod, lift props |
| `delivery/lmh_rig.py` | `route_moves`: a route with lift-tagged points becomes path → `lift` → path; move `lift` hands the pod to `env.lift_step` |
| `delivery/lmh_hub.py` | `lift_step` (to the site), lift props posed with the pods, no ground ray while riding |
| `delivery_sim.py` | `--site mall` (auto on MiraiMall), hub stops only in the zone, `--cam-targets porters`, `CamRay` + indoor porter chase view |
| `launch_presets.json` | the preset (Launch page buttons; `launch_options.presets()`) |
| `tests/test_mall_site.py` | server-free: 45 shops reachable, one lift ride per floor change, pod trips up and back, two pods sharing the lift |

## The porter's trip (rule code)
hub ramp foot → pavement walkway (y −4.8) → entrance (x 48, doors open, flush) → lobby → GF ring lane
→ (other floor) lift landing in front of the robot lift → **wait** (turn to the door) → doors open →
drive into the car → turn to face out → doors close → ride (pod z = car z) → doors open → drive out
→ ring lane of that floor → corridor point → shop entrance → stop 0.85 m from the RESTOCK square,
face the corridor, belt pushes the parcel back onto the square → the same way home, reverse into
its bay. One car, first come first served; a pod that never boards (fault) is skipped after 40 s.

## Checks done (2026-12-03)
- Road logic offline with `carla.Map`: lane −1 loop closes (350 m), left of it the sidewalk.
- Every porter route leg (514 unique, 45 shops out + lift legs) ray-cast at pod height 0.3 m with
  ±0.27 m offsets in the exported model: 0 blocked (after fixing corner shops, partitions through
  the supermarket / food courts, florist planters, checkouts, directory boards).
- `tests/test_mall_site.py` OK; `tests/test_lmh.py` 0 failures.
- Live (2026-12-03, imported + preset launched): porters wait at the lift, ride it, deliver on the
  restock squares (first batch 3/3), N / M camera indoors, lamps light the interior, glass see-through.
- Open: NPC cars stick on the loop's tight corners (inner radius 8 m, TM cuts onto the kerb): raise
  `ring.R` and re-import; the first camera frame can clip a wall until the first clearance ray returns.

## Fixes after the first live run (2026-12-03)
- **Pods drove through each other**: pods never saw each other (the obstacle cache has cars and
  walkers only). At an indoor site a pod is now an obstacle to the others (`lmh_hub._pod_in_way`):
  followers stop behind, the lower id goes first when two block each other, and a pod blocked by a
  pod waits 30 s (not 6) before the stuck recovery. Ring corridors: each pod keeps 0.45 m left of
  the lane centre so oncoming pods pass side by side.
- **Lift queue**: waiting pods park in spots beside the door along the ROBOT WAIT box (spot 0
  nearest the door, moving up as the queue empties), reached along the corridor first so no pod
  crosses another's spot; the doorway path stays free for pods coming out.
- **Pods through the east facade**: the hub had parked at the south-east corner. CARLA's route
  planner cannot plan round a loop back onto the road it starts on (the route comes out empty and
  the van "arrives" on the spot); `drive_to_next` now uses `_detour_to` (round the block) when the
  route ends short of the stop, and at the mall the hub releases pods only inside the zone box.
- **Floor across the lift shaft**: the core's floor tile covered the shaft on every level (the car
  rode through it at 1F / 2F); cut out, re-imported.
- Checks: live tracks recorded from `data/delivery_live/state.json` and ray-cast against the model
  (0 wall crossings in 1,353 segments), closest two porters 0.8 m; tests extended (pods queue
  >= 0.7 m apart at the lift, with the hub's own pod-avoidance code).

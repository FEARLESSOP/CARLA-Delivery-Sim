"""Server-free tests of the MiraiMall porter logic (delivery/mall_site.py + lmh_rig lift moves).

  python3 tests/test_mall_site.py        (needs maps/build/MiraiMall/mall_layout.json)

- every shop is reachable from the hub's ramp foot; a route to another floor has exactly one
  lift leg, ending on the shop's floor;
- a MiniPod driven by route_moves() reaches each shop's stop through the lift and comes back;
- two pods that need the lift at once both get there (FIFO), the car ends idle with doors shut.
ミライモールのポーター（経路・エレベーター）のテスト（CARLA 不要）。
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from delivery import lmh_rig as L  # noqa: E402
from delivery import mall_site as M  # noqa: E402
from delivery.planning import Building  # noqa: E402

FOOT = (47.34, 5.75, 0.0)          # ramp foot of bay 1 with the hub parked in the zone (CARLA frame)


class Env(object):
    """What a hub gives its pods, minus CARLA. / ハブが渡す環境（CARLA なし）"""

    def __init__(self, site, pods=()):
        self.site = site
        self.shared = {"mall": site, "pods": list(pods)}

    def route(self, pod, a, b):
        return self.site.route(a, b)

    def blocked(self, pod, pts):
        from delivery import lmh_hub             # the hub's own pod-to-pod check / ハブと同じ判定
        return lmh_hub.LmhVanMixin._pod_in_way(self, pod, pts)

    def slow(self, pod):
        return False

    def door(self, hub, bay):
        return 1.0

    def lift_step(self, pod, m, t, dt):
        return self.site.lift_step(pod, m, t, dt)


MIN_GAP = {"d": 1e9}


def drive(pods, env, t0=0.0, dt=0.05, limit=900.0):
    t = t0
    while t < t0 + limit:
        t += dt
        busy = False
        for i, p in enumerate(pods):          # closest approach while queuing / riding the lift / 最接近
            for q in pods[i + 1:]:
                if p.moves and q.moves and p.moves[0]["k"] == "lift" and q.moves[0]["k"] == "lift" \
                        and abs(p.z - q.z) < 0.5:
                    MIN_GAP["d"] = min(MIN_GAP["d"], math.hypot(p.x - q.x, p.y - q.y))
        for p in pods:
            if p.moves:
                busy = True
                p.status = L.RETURNING        # route end: no handover / 経路の終わりで受け渡ししない
                p.step(t, dt, env)
        if not busy:
            return t
    raise AssertionError("pods still moving after %.0f s: %s" % (limit, [(p.id, p.moves[:1]) for p in pods]))


def new_pod(pid, at):
    p = L.MiniPod(pid, 1, 1, power=L.PodPower(), hazards=L.PodHazards(random_on=False))
    p.x, p.y, p.z = at
    p.status = L.TO_DOOR
    return p


def stop_of(b):
    d, c = b.drop, b.curb
    n = math.hypot(c[0] - d[0], c[1] - d[1]) or 1.0
    return (d[0] + (c[0] - d[0]) / n * L.FRONT_GAP, d[1] + (c[1] - d[1]) / n * L.FRONT_GAP, d[2])


def test_routes(site):
    bs = site.buildings(Building)
    assert len(bs) == 45, len(bs)
    for b in bs:
        stop = stop_of(b)
        r = site.route(FOOT, stop)
        assert r, "no route to %s" % b.name
        lifts = [p for p in r if len(p) > 3]
        floor = site.floor_of(b.drop[2])
        assert len(lifts) == (1 if floor else 0), (b.name, len(lifts))
        if lifts:
            assert abs(lifts[0][3]["to_z"] - b.drop[2]) < 1e-6
        assert math.hypot(r[-1][0] - stop[0], r[-1][1] - stop[1]) < 1e-6
        walk = sum(math.hypot(q[0] - p[0], q[1] - p[1]) for p, q in zip(r, r[1:]) if len(p) < 4)
        assert walk < 160.0, (b.name, walk)
    print("routes: 45 shops reachable from the zone, 1 lift ride per floor change")


def test_pod_trip(site):
    env = Env(site)
    bs = site.buildings(Building)
    t = 0.0
    for b in [x for x in bs if x.drop[2] > 0][:4] + [bs[0]]:
        p = new_pod(101, FOOT)
        stop = stop_of(b)
        p.moves = L.route_moves(site.route(p.pos, stop), p.v_max)
        p.path, p.i = p.moves[0]["pts"], 0
        t = drive([p], env, t)
        assert math.hypot(p.x - stop[0], p.y - stop[1]) < 0.05 and abs(p.z - stop[2]) < 1e-6, (b.name, p.pos)
        back = site.route(p.pos, FOOT)
        p.moves = L.route_moves(back, p.v_max)
        p.path, p.i = p.moves[0]["pts"], 0
        t = drive([p], env, t)
        assert math.hypot(p.x - FOOT[0], p.y - FOOT[1]) < 0.05 and abs(p.z) < 1e-6, p.pos
        assert not getattr(p, "in_lift", False)
    print("pod trips: up the lift to 4 shops on 1F / 2F and back, one on GF (t = %.0f s)" % t)


def test_shared_lift(site):
    bs = [b for b in site.buildings(Building) if b.drop[2] > 6.0]
    a, b = new_pod(101, FOOT), new_pod(102, (FOOT[0] + 1.32, FOOT[1], 0.0))
    env = Env(site, (a, b))
    for p, bl in ((a, bs[0]), (b, bs[5])):
        p.moves = L.route_moves(site.route(p.pos, stop_of(bl)), p.v_max)
        p.path, p.i = p.moves[0]["pts"], 0
    for k in range(1, 200):                  # settle the previous test's last ride / 前のテストの乗車を終える
        site.render_cmds(990.0 + 0.05 * k, [])
    rides0 = site.lift.rides
    t = drive([a, b], env, 1000.0)
    for p, bl in ((a, bs[0]), (b, bs[5])):
        st = stop_of(bl)
        assert math.hypot(p.x - st[0], p.y - st[1]) < 0.05 and abs(p.z - st[2]) < 1e-6
    for k in range(1, 200):                  # the hub ticks the lift every step (render_cmds) / 毎ステップ
        site.render_cmds(t + 0.05 * k, [])
    assert site.lift.rides - rides0 == 2 and site.lift.phase == "idle" and site.lift.door == 0.0, site.lift.state()
    assert MIN_GAP["d"] > 0.7, "pods overlap at the lift: %.2f m" % MIN_GAP["d"]
    print("shared lift: two pods to 2F, queued %.1f m apart at least, served one after the other, "
          "car idle with doors shut" % MIN_GAP["d"])


if __name__ == "__main__":
    s = M.MallSite()
    test_routes(s)
    test_pod_trip(s)
    test_shared_lift(s)
    print("OK")

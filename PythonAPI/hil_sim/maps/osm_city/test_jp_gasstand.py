"""jp_gasstand.py offline test (maps/.venv): one station on a fake layout.
Faces outward (UE culls back faces), canopy height, nothing over the road, the
price texture, and a canopy that reaches the carriageway is dropped.
ガソリンスタンドの試験（面の向き・高さ・車道に掛からないこと）。

  maps/.venv/bin/python maps/osm_city/test_jp_gasstand.py
"""
import os
import sys
import tempfile
import types

import numpy as np
from shapely.geometry import Polygon, box

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import jp_gasstand as G  # noqa: E402

FAILS = []


def ok(c, m):
    print(("PASS " if c else "FAIL ") + m)
    if not c:
        FAILS.append(m)


canopy = Polygon([(5, 10), (25, 10), (25, 21), (5, 21)])
lot = box(0, 6, 36, 30)
road = box(-50, -8, 100, 4)                      # carriageway south of the lot / 敷地の南の車道


class FakeOsm(object):
    def __init__(self, items):
        self.items = items

    def areas(self, test):
        for p, t in self.items:
            if test(t):
                yield p, t


L = types.SimpleNamespace(osm=FakeOsm([(canopy, {"hil:gasstand": "canopy"}),
                                        (lot, {"amenity": "parking"})]), carriageway=road)
GS = G.GasStands(L)
ok(len(GS.items) == 1 and GS.items[0][1] is lot, "one canopy, its forecourt found")
m = GS.build(box(-100, -100, 100, 100))
arr = m.arrays()
ok({"gs_soffit", "gs_canopy_white", "gs_fascia_red", "gs_pump_body", "gs_price", "gs_column"} <= set(arr),
   "materials present: %s" % sorted(arr))
V = np.concatenate([a[0] for a in arr.values()])
ok(abs(V[:, 2].max() - (G.CANOPY_Z + G.CANOPY_D)) < 1e-6 or V[:, 2].max() <= 6.4, "top at %.2f m" % V[:, 2].max())
ok(not any(road.contains(Polygon([(x - 0.01, y - 0.01), (x + 0.01, y - 0.01), (x + 0.01, y + 0.01)]))
           for x, y in V[:, :2]), "no vertex over the carriageway")
# every vertical face points away from the centre of its own part / 鉛直面は外向き
c = np.array([15.0, 15.5])
for mat in ("gs_fascia_red", "gs_fascia_blue"):
    P, N, UV, I = arr[mat]
    cen = P[I].reshape(-1, 3, 3).mean(axis=1)
    n = N[I].reshape(-1, 3, 3)[:, 0]
    out = ((cen[:, :2] - c) * n[:, :2]).sum(axis=1)
    ok((out > 0).all(), "%s faces outward (%d tris)" % (mat, len(cen)))
P, N, UV, I = arr["gs_soffit"]
ok((N[:, 2] < -0.99).all(), "soffit faces down")
P, N, UV, I = arr["gs_canopy_white"]
up = N[I].reshape(-1, 3, 3)[:, 0]
ok((up[:, 2] > 0.99).sum() >= 2, "roof faces up")
# price faces: outward from the pylon / 価格面は外向き
P, N, UV, I = arr["gs_price"]
pc = P.mean(axis=0)
cen = P[I].reshape(-1, 3, 3).mean(axis=1)
n = N[I].reshape(-1, 3, 3)[:, 0]
ok((((cen[:, :2] - pc[:2]) * n[:, :2]).sum(axis=1) > 0).all(), "price panels face outward (%d tris)" % len(cen))
ok(lot.buffer(0.01).contains(Polygon(P[:4, :2]).centroid), "pylon inside the forecourt")
d = tempfile.mkdtemp()
G.write_textures(d)
ok(os.path.getsize(os.path.join(d, "gs_price.png")) > 1000, "price texture written")
ok(not [k for k in G.MATERIALS if "light" in k or "sign" in k], "no light/sign in material names")
# a canopy over the road is dropped / 車道に掛かるキャノピーは作らない
L2 = types.SimpleNamespace(osm=FakeOsm([(box(0, 0, 20, 10), {"hil:gasstand": "canopy"})]), carriageway=road)
ok(len(G.GasStands(L2).items) == 0, "canopy reaching the carriageway dropped")
sys.exit(1 if FAILS else 0)

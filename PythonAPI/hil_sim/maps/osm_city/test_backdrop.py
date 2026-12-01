"""backdrop.py offline test (maps/.venv): the hills start at the flat band's edge at the
apron's height, never inside it, face up, stay within the height range, and the
triangle budget is small. / 山並みの試験

  maps/.venv/bin/python maps/osm_city/test_backdrop.py
"""
import os
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import backdrop as B  # noqa: E402

FAILS = []


def ok(c, m):
    print(("PASS " if c else "FAIL ") + m)
    if not c:
        FAILS.append(m)


meta = {"half_x": 290.0, "half_y": 240.0}
M = B.Mountains(meta, {"mountains": True, "height": [60, 750]})
ms = M.meshes()
ok(len(ms) == 8, "8 sector objects")
P = np.concatenate([a[0] for _, m in ms for a in m.arrays().values()])
N = np.concatenate([a[1] for _, m in ms for a in m.arrays().values()])
I_tot = sum(len(a[3]) for _, m in ms for a in m.arrays().values())
inside = (np.abs(P[:, 0]) < M.bx - 0.01) & (np.abs(P[:, 1]) < M.by - 0.01)
ok(not inside.any(), "no vertex inside the flat band")
edge = (np.abs(np.maximum(np.abs(P[:, 0]) - M.bx, np.abs(P[:, 1]) - M.by)) < 0.01)
ok(edge.any() and np.allclose(P[edge, 2], B.BASE_Z, atol=1e-6), "foot at the apron height (%d edge vertices)" % edge.sum())
ok(P[:, 2].max() <= B.BASE_Z + M.hmax + 1e-6 and P[:, 2].max() > 0.5 * M.hmax,
   "peaks %.0f m (<= %.0f)" % (P[:, 2].max(), M.hmax))
ok((N[:, 2] > 0.2).all(), "normals face up")
for _, m in ms:
    for mat, (V, Nn, UV, I) in m.arrays().items():
        t = V[I.reshape(-1, 3)]
        cz = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])[:, 2]
        if (cz <= 0).any():
            ok(False, "winding up in %s" % mat)
ok(True, "every triangle wound counter-clockwise from above")
ok(I_tot < 120000, "triangles %d (< 120 k)" % I_tot)
d = tempfile.mkdtemp()
mats = M.write_textures(d)
print("   zones: %s" % M.stats)
ok(all(os.path.getsize(os.path.join(d, k + ".png")) > 1000 for k in mats), "textures written")
ok(not [k for k in mats if "light" in k or "sign" in k], "no light/sign in names")
sys.exit(1 if FAILS else 0)

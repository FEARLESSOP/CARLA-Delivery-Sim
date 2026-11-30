"""The porter bots' practice-world map: sidewalks, crossings, doors, lobbies, hub spots.

  maps/.venv/bin/python -m rl_delivery.porter_map --map OitaKosen [--preview out.png]

Reads one built map (maps/build/<Name>/: surface_grid.npz, nav_areas.json,
hokousha.json) and the drone RL's map file (rl_delivery/maps/<Name>.json: the
building footprints) and writes rl_delivery/maps/<Name>_porter.npz plus
<Name>_porter_dist.npy (walking distances, memory-mapped by the trainer). All in
CARLA's frame (x east, y south). This is world physics and geometry only: what
is solid, where the kerbs are, where the crossings and doors are. Nothing here
tells a bot where to go.

Surface classes on a 0.5 m grid (``CLS``):
  WALL     buildings (footprints), kerbs, street furniture, tree trunks: a bot
           cannot pass (a 15 cm kerb is higher than its 8.5 cm wheels), except
           the kerb ramps within 1 m of a crosswalk
  WALK     pavement (tree crowns count as the ground under them)
  CROSS    crosswalk (``xid`` = its crossing; signalised or not)
  ROAD     carriageway outside crosswalks (passable, penalised in the env)
  SIDE     the roadside strip (路側帯): the outer 1.25 m of a road that has no
           pavement (no kerb on that edge); in Japan pedestrians and delivery
           robots use it where there is no sidewalk
  LAWN     grass (passable, penalised)
  PRIVATE  lots, sites, courts, campus ground that is not a building
  LOBBY    a lobby carved inside a large building behind its door
  DOOR     the door opening (1.6 m) in a building wall
Doors: every building gets one, on the side nearest a pavement; the drop
point is 0.85 m outside it (the bot stops there with its rear to the door,
lmh_rig.FRONT_GAP). Buildings of 250 m2 and more also get a lobby (3 m x 4.5 m)
with a counter; there the bot stops 0.8 m from the counter, facing it.
Hub spots: kerb-side places on the road where an LMH-3 hub (3.2 x 1.4 m) fits,
each with three bays; a bay's ramp foot is 1.7 m from the bay on the pavement.
Walking distances: for every goal (each drop / counter point, each hub spot's
middle ramp foot) a shortest-path distance over the walkable 1 m cells (WALK,
CROSS, PRIVATE, LOBBY, DOOR), in decimetres, used only for the progress reward.

ポーター（ミニポッド）練習世界の地図：歩道・横断歩道・扉・ロビー・ハブ停車位置と
目標ごとの歩行距離（報酬の進捗のみに使用。ボットに経路は与えない）。
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
from shapely import wkt

HERE = os.path.dirname(os.path.abspath(__file__))
HIL = os.path.dirname(HERE)
RES = 0.5
CLS = {"WALL": 0, "WALK": 1, "CROSS": 2, "ROAD": 3, "LAWN": 4, "PRIVATE": 5, "LOBBY": 6, "DOOR": 7, "SIDE": 8}
# cost per metre of each class in the distance maps (WALL: none). They shape only the
# progress reward: a sidewalk is the best way, then a crosswalk, a roadside strip,
# grass, the carriageway last. / 距離マップの 1 m あたりのコスト（報酬の進捗のみ）
COST = {1: 1.0, 2: 1.0, 5: 1.0, 6: 1.0, 7: 1.0, 8: 1.3, 4: 2.5, 3: 8.0}
SIDE_M = 1.25                                   # roadside strip width / 路側帯の幅
KERB_RAMP_M = 1.0
DOOR_W, FRONT_GAP = 1.6, 0.85
LOBBY_MIN_M2, LOBBY_W, LOBBY_D, COUNTER_STOP = 250.0, 3.0, 4.5, 3.2
HUB_L, HUB_W, BAY_IN, RAMP = 3.2, 1.4, 0.35, 1.7
BAY_T = (-1.0, 0.0, 1.0)
SPOT_SEP = 18.0


def build_dir(name):
    m = json.load(open(os.path.join(HIL, "maps", "maps.json")))
    for e in m.values():
        if isinstance(e, dict) and e.get("name") == name:
            return os.path.join(HIL, "maps", "build", name)
    raise SystemExit("no maps.json entry named %s" % name)


def rect(cx, cy, length, width, yaw_deg):
    r = math.radians(yaw_deg)
    ux, uy, vx, vy = math.cos(r), math.sin(r), -math.sin(r), math.cos(r)
    hl, hw = length / 2.0, width / 2.0
    return [(cx + sx * hl * ux + sy * hw * vx, cy + sx * hl * uy + sy * hw * vy)
            for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))]


class Grid(object):
    def __init__(self, x0, y0, nx, ny, res=RES):
        self.x0, self.y0, self.nx, self.ny, self.res = x0, y0, nx, ny, res

    def ij(self, x, y):
        return int((y - self.y0) / self.res), int((x - self.x0) / self.res)

    def poly_mask(self, polys):
        img = Image.new("L", (self.nx, self.ny), 0)
        d = ImageDraw.Draw(img)
        for p in polys:
            d.polygon([((x - self.x0) / self.res, (y - self.y0) / self.res) for x, y in p], fill=1)
        return np.array(img, dtype=bool)


def make(name, preview=None, log=print):
    t0 = time.time()
    bdir = build_dir(name)
    sg = np.load(os.path.join(bdir, "surface_grid.npz"))
    kinds = [str(k) for k in sg["kinds"]]
    km = sg["kind"]                                  # map frame: row = (y_north - y0) / res
    if abs(float(sg["res"]) - RES) > 1e-6:
        raise SystemExit("surface grid must be 0.5 m")
    rows, cols = km.shape
    # to CARLA frame (y south): flip rows / CARLA 座標へ（行を反転）
    k = km[::-1].copy()
    g = Grid(float(sg["x0"]), -(float(sg["y0"]) + rows * RES), cols, rows)
    K = {n: kinds.index(n) for n in kinds}
    # trees: crown cells take the class of the nearest non-tree ground / 樹冠は下の地面
    tree = k == K["tree"]
    # street furniture: small pieces (posts, poles, <= 1.5 m2) are walls; long flat
    # pieces (gutter lids, edge plates lying across a strip) take the ground under them
    # 路上設備：小さいもの（柱）は壁、長く平たいものは下の地面
    street = k == K["street"]
    slab, n_st = ndimage.label(street)
    st_size = ndimage.sum(street, slab, range(1, n_st + 1)) if n_st else np.array([])
    posts = np.isin(slab, np.flatnonzero(st_size <= 6) + 1) & street
    under = tree | street
    if under.any():
        _, (ii, jj) = ndimage.distance_transform_edt(under, return_indices=True)
        k = k[ii, jj]
    cls = np.full(k.shape, CLS["WALL"], np.uint8)
    cls[k == K["walk"]] = CLS["WALK"]
    cls[(k == K["road"]) | (k == K["marking"])] = CLS["ROAD"]
    cls[k == K["lawn"]] = CLS["LAWN"]
    for n in ("lot", "site", "court", "building"):
        cls[k == K[n]] = CLS["PRIVATE"]
    # trunks: one cell at each crown's centre / 幹: 樹冠の中心に 1 セル
    lab, n_tr = ndimage.label(tree)
    trunks = ndimage.center_of_mass(tree, lab, range(1, n_tr + 1)) if n_tr else []
    # crosswalks (map frame polygons -> CARLA) / 横断歩道
    nav = json.load(open(os.path.join(bdir, "nav_areas.json")))
    polys = []
    for p in nav.get("crosswalk", []):
        gg = wkt.loads(p)
        for q in getattr(gg, "geoms", [gg]):
            polys.append([(x, -y) for x, y in q.exterior.coords])
    hk = json.load(open(os.path.join(bdir, "hokousha.json"))) if os.path.exists(
        os.path.join(bdir, "hokousha.json")) else {"crossings": []}
    hx = [(c["c"][0], c["c"][1], bool(c.get("signal"))) for c in hk.get("crossings", [])]
    xid = np.full(k.shape, -1, np.int16)
    crossings = []
    for i, p in enumerate(polys):
        cx = sum(x for x, _ in p[:-1]) / max(len(p) - 1, 1)
        cy = sum(y for _, y in p[:-1]) / max(len(p) - 1, 1)
        sig = False
        if hx:
            d = [(math.hypot(cx - a, cy - b), s) for a, b, s in hx]
            dm, s = min(d)
            sig = s and dm < 6.0
        m = g.poly_mask([p])
        xid[m] = len(crossings)
        crossings.append((cx, cy, 1.0 if sig else 0.0))
    cw = xid >= 0
    # kerb ramps: kerb (still WALL) within 1 m of a crosswalk becomes pavement / 縁石スロープ
    near = ndimage.binary_dilation(cw, iterations=int(KERB_RAMP_M / RES))
    kerb = k == K["kerb"]
    # a kerb next to a pavement is raised (a wall); a road edge with no pavement is a
    # low edge block the bot rolls over: it becomes roadside strip
    # 歩道の縁石は段差（壁）、歩道のない道路端は低い境界（路側帯として通行可）
    near_walk = ndimage.distance_transform_edt(k != K["walk"]) * RES <= 1.0
    low = kerb & ~near_walk
    kerb = kerb & near_walk
    cls[low] = CLS["SIDE"]
    cls[kerb & near] = CLS["WALK"]
    cls[cw] = CLS["CROSS"]
    # roadside strips: road cells near grass / lots / a low edge / 路側帯
    soft = (cls == CLS["LAWN"]) | (cls == CLS["PRIVATE"]) | low
    soft_d = ndimage.distance_transform_edt(~soft) * RES
    cls[(cls == CLS["ROAD"]) & (soft_d <= SIDE_M)] = CLS["SIDE"]
    # buildings: footprints are walls; a door on the side nearest a pavement / 建物と扉
    rl = json.load(open(os.path.join(HERE, "maps", name + ".json")))
    blds = rl["buildings"]
    foot = g.poly_mask([rect(b["x"], b["y"], b["len"], b["wid"], b["yaw"]) for b in blds])
    cls[foot] = CLS["WALL"]
    cls[posts] = CLS["WALL"]
    for (ci, cj) in trunks:
        cls[int(ci), int(cj)] = CLS["WALL"]
    walk_d = ndimage.distance_transform_edt(cls != CLS["WALK"]) * RES
    goals, bld_rows = [], []
    door_polys, lobby_polys = [], []
    for bi, b in enumerate(blds):
        r = math.radians(b["yaw"])
        ux, uy, vx, vy = math.cos(r), math.sin(r), -math.sin(r), math.cos(r)
        best = None
        for (ox, oy, half, along) in ((ux, uy, b["len"] / 2, (vx, vy)), (-ux, -uy, b["len"] / 2, (vx, vy)),
                                     (vx, vy, b["wid"] / 2, (ux, uy)), (-vx, -vy, b["wid"] / 2, (ux, uy))):
            mx, my = b["x"] + ox * half, b["y"] + oy * half
            px, py = mx + ox * 0.9, my + oy * 0.9
            i, j = g.ij(px, py)
            if not (0 <= i < g.ny and 0 <= j < g.nx) or cls[i, j] not in (CLS["WALK"], CLS["PRIVATE"]):
                continue
            score = walk_d[i, j]
            if best is None or score < best[0]:
                best = (score, mx, my, ox, oy, along)
        if best is None:
            continue
        _, mx, my, ox, oy, (ax, ay) = best
        area = b["len"] * b["wid"]
        lobby = area >= LOBBY_MIN_M2 and min(b["len"], b["wid"]) >= 8.0
        hw = DOOR_W / 2
        door = [(mx + ax * hw + ox * 0.3, my + ay * hw + oy * 0.3), (mx - ax * hw + ox * 0.3, my - ay * hw + oy * 0.3),
                (mx - ax * hw - ox * 0.6, my - ay * hw - oy * 0.6), (mx + ax * hw - ox * 0.6, my + ay * hw - oy * 0.6)]
        door_polys.append(door)
        if lobby:
            lw = LOBBY_W / 2
            lobby_polys.append([(mx + ax * lw - ox * 0.5, my + ay * lw - oy * 0.5),
                                (mx - ax * lw - ox * 0.5, my - ay * lw - oy * 0.5),
                                (mx - ax * lw - ox * LOBBY_D, my - ay * lw - oy * LOBBY_D),
                                (mx + ax * lw - ox * LOBBY_D, my + ay * lw - oy * LOBBY_D)])
            sx, sy, face = mx - ox * COUNTER_STOP, my - oy * COUNTER_STOP, math.atan2(-oy, -ox)
        else:
            sx, sy, face = mx + ox * FRONT_GAP, my + oy * FRONT_GAP, math.atan2(oy, ox)
        bld_rows.append((bi, mx, my, sx, sy, face, 1.0 if lobby else 0.0, b["x"], b["y"]))
    if lobby_polys:
        cls[g.poly_mask(lobby_polys)] = CLS["LOBBY"]
    if door_polys:
        cls[g.poly_mask(door_polys)] = CLS["DOOR"]
    # hub spots / ハブ停車位置:
    # (a) at a kerb: road on one side, pavement on the other; ramps onto the pavement
    # (b) on a road without pavement: the hub stands on the carriageway / roadside
    #     strip, its ramps come down onto the strip or the lot behind it
    # (a) 縁石: 車道と歩道の間（スロープは歩道へ） (b) 歩道のない道: 路側帯・敷地へ
    road = cls == CLS["ROAD"]
    walk = cls == CLS["WALK"]
    soft = (cls == CLS["LAWN"]) | (cls == CLS["PRIVATE"]) | low
    dr, (ri, rj) = ndimage.distance_transform_edt(~road, return_indices=True)
    dw, (wi, wj) = ndimage.distance_transform_edt(~walk, return_indices=True)
    dsf, (si, sj) = ndimage.distance_transform_edt(~soft, return_indices=True)
    cand_a = np.argwhere(kerb & (dr * RES < 1.2) & (dw * RES < 1.2) & ~near)
    cand_b = np.argwhere((cls == CLS["SIDE"]) & (dsf * RES > 0.6) & (dsf * RES < 1.1) & ~near)
    rng = np.random.default_rng(7)
    cand = [(int(i), int(j), "a") for i, j in cand_a] + [(int(i), int(j), "b") for i, j in cand_b]
    order = rng.permutation(len(cand))
    spots, taken = [], []

    def free(x, y, ok):
        i, j = g.ij(x, y)
        return 0 <= i < g.ny and 0 <= j < g.nx and cls[i, j] in ok

    body_ok = {"a": (CLS["ROAD"],), "b": (CLS["ROAD"], CLS["SIDE"])}
    foot_ok = {"a": (CLS["WALK"],), "b": (CLS["WALK"], CLS["SIDE"], CLS["LAWN"], CLS["PRIVATE"])}
    for o in order[:40000]:
        i, j, kind = cand[o]
        x, y = g.x0 + (j + 0.5) * RES, g.y0 + (i + 0.5) * RES
        if any((x - a) ** 2 + (y - b) ** 2 < SPOT_SEP ** 2 for a, b in taken):
            continue
        # normal: road -> pavement / soft ground / 法線（車道→歩道・敷地）
        if kind == "a":
            nx_, ny_ = (wj[i, j] - rj[i, j]), (wi[i, j] - ri[i, j])
            back = HUB_W / 2 + 0.35
        else:
            nx_, ny_ = (sj[i, j] - j), (si[i, j] - i)
            back = HUB_W / 2 - 0.2
        nn = math.hypot(nx_, ny_)
        if nn < 1e-6:
            continue
        nx_, ny_ = nx_ / nn, ny_ / nn
        tx, ty = -ny_, nx_
        hcx, hcy = x - nx_ * back, y - ny_ * back
        body = rect(hcx, hcy, HUB_L + 0.4, HUB_W + 0.2, math.degrees(math.atan2(ty, tx)))
        if not all(free(px, py, body_ok[kind]) for px, py in body + [(hcx, hcy)]):
            continue
        bays, feet, ok = [], [], True
        for t in BAY_T:
            bx = hcx + nx_ * BAY_IN + tx * t
            by = hcy + ny_ * BAY_IN + ty * t
            fx, fy = bx + nx_ * RAMP, by + ny_ * RAMP
            if not all(free(fx + dx, fy + dy, foot_ok[kind]) for dx, dy in ((0, 0), (0.4, 0), (-0.4, 0), (0, 0.4),
                                                                             (0, -0.4))):
                ok = False
                break
            # the ramp itself must not cross a wall (kerb ramps for (a) only) / スロープ上に壁なし
            for d in (0.5, 0.8, 1.1, 1.4):                 # metres from the bay / ベイからの距離
                pi, pj = g.ij(bx + nx_ * d, by + ny_ * d)
                if kind == "b" and cls[pi, pj] == CLS["WALL"]:
                    ok = False
            if not ok:
                break
            bays.append((bx, by))
            feet.append((fx, fy))
        if not ok:
            continue
        taken.append((x, y))
        spots.append((hcx, hcy, math.atan2(ty, tx), nx_, ny_) + tuple(v for p in bays for v in p)
                     + tuple(v for p in feet for v in p))
    log("%s: %d crossings (%d signalised), %d buildings with doors (%d lobbies), %d hub spots, %d trunks (%.0f s)"
        % (name, len(crossings), int(sum(c[2] for c in crossings)), len(bld_rows),
           int(sum(r[6] for r in bld_rows)), len(spots), len(trunks), time.time() - t0))
    # distance maps on 1 m cells / 1 m セルで歩行距離
    cost05 = np.full(cls.shape, np.inf, np.float32)
    for c, v in COST.items():
        cost05[cls == c] = v
    ny1, nx1 = g.ny // 2, g.nx // 2
    # a 1 m cell counts only if all four 0.5 m parts are passable (no leaks through thin
    # walls; a bot needs ~0.6 m anyway) / 1 m セルは 4 つ全て通行可のときのみ（薄い壁を抜けない）
    cost1 = cost05[:ny1 * 2, :nx1 * 2].reshape(ny1, 2, nx1, 2).max(axis=(1, 3))
    ok1 = np.isfinite(cost1)
    idx = -np.ones(ok1.shape, np.int32)
    nodes = np.argwhere(ok1)
    idx[ok1] = np.arange(len(nodes))
    src, dst, w = [], [], []
    for di, dj, c in ((0, 1, 1.0), (1, 0, 1.0), (1, 1, 1.4142), (1, -1, 1.4142)):
        a = idx[max(0, -di):ny1 - max(0, di), max(0, -dj):nx1 - max(0, dj)]
        b = idx[max(0, di):ny1 - max(0, -di), max(0, dj):nx1 - max(0, -dj)]
        ca = cost1[max(0, -di):ny1 - max(0, di), max(0, -dj):nx1 - max(0, dj)]
        cb = cost1[max(0, di):ny1 - max(0, -di), max(0, dj):nx1 - max(0, -dj)]
        m = (a >= 0) & (b >= 0)
        src.append(a[m]); dst.append(b[m]); w.append((c * 0.5 * (ca[m] + cb[m])).astype(np.float32))
    src, dst, w = np.concatenate(src), np.concatenate(dst), np.concatenate(w)
    G = csr_matrix((np.concatenate([w, w]), (np.concatenate([src, dst]), np.concatenate([dst, src]))),
                   shape=(len(nodes), len(nodes)))
    # nearest graph node for every 1 m cell (off-path robots) / 経路外の最寄りノード
    _, (ni, nj) = ndimage.distance_transform_edt(~ok1, return_indices=True)
    near_idx = idx[ni, nj]
    goal_pts = [(r[3], r[4]) for r in bld_rows] + [(s[11 + 2], s[11 + 3]) for s in spots]   # middle foot
    gn = []
    for x, y in goal_pts:
        i, j = int((y - g.y0) / 1.0), int((x - g.x0) / 1.0)
        i, j = min(max(i, 0), ny1 - 1), min(max(j, 0), nx1 - 1)
        gn.append(int(near_idx[i, j]))
    out = os.path.join(HERE, "maps", name + "_porter")
    dist = np.lib.format.open_memmap(out + "_dist.npy", mode="w+", dtype=np.uint16, shape=(len(gn), len(nodes)))
    t1 = time.time()
    for a in range(0, len(gn), 64):
        dd = dijkstra(G, directed=False, indices=gn[a:a + 64])
        dd = np.where(np.isfinite(dd), np.minimum(dd * 10.0, 65000), 65535).astype(np.uint16)
        dist[a:a + len(dd)] = dd
    dist.flush()
    del dist
    log("distance maps: %d goals x %d walkable 1 m cells (%.0f s)" % (len(gn), len(nodes), time.time() - t1))
    np.savez_compressed(out + ".npz", cls=cls, xid=xid, x0=g.x0, y0=g.y0, res=RES,
                        crossings=np.array(crossings, np.float32).reshape(-1, 3),
                        buildings=np.array(bld_rows, np.float32).reshape(-1, 9),
                        spots=np.array(spots, np.float32).reshape(-1, 17),
                        node_idx=idx, near_idx=near_idx.astype(np.int32), goal_node=np.array(gn, np.int32),
                        n_bld_goals=len(bld_rows), classes=json.dumps(CLS))
    log("wrote %s.npz and %s_dist.npy" % (out, out))
    if preview:
        pal = np.array([(40, 40, 40), (225, 225, 225), (0, 200, 220), (90, 90, 90), (120, 190, 90),
                        (200, 180, 140), (240, 200, 60), (255, 120, 0), (150, 120, 200)], np.uint8)
        img = Image.fromarray(pal[cls])
        d = ImageDraw.Draw(img)
        for s in spots:
            px, py = (s[0] - g.x0) / RES, (s[1] - g.y0) / RES
            d.ellipse([px - 6, py - 6, px + 6, py + 6], outline=(255, 0, 255), width=2)
        img.save(preview)
        log("preview %s" % preview)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default="OitaKosen")
    ap.add_argument("--preview", default="")
    a = ap.parse_args()
    make(a.map, a.preview or None)


if __name__ == "__main__":
    main()

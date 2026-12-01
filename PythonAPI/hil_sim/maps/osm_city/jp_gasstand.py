"""Japanese gas stations (ガソリンスタンド) in the model (maps/.venv), from build.py.

Opt-in per OSM area: a closed way tagged ``hil:gasstand=canopy`` (written by
maps/synth_town_v2.py; real OSM data has no such tag, so other maps build exactly
as before). The canopy footprint is the area; it should lie inside the station's
paved forecourt (an amenity=parking area), clear of the carriageway.

  canopy   flat roof on the footprint at CANOPY_Z (0.7 m deep), a white fascia with
           a red band and a blue line round it, a pale soffit with lamp panels
  columns  two square columns on the long axis, each in a pump island
  islands  0.2 m concrete kerb islands with yellow nose bollards, two dispensers each
           (white body, dark display, hose holsters both sides)
  pylon    the price pylon (three LED price rows) at the forecourt corner nearest
           the road, inside the forecourt

Kind ``Terrain_GasStand`` (CARLA tag Terrain, with collision). No brand, no copied
artwork; the price digits are drawn here (seven segments). Names avoid "light" and
"sign" (CARLA's importer drops such meshes).

日本のガソリンスタンド（キャノピー・柱・給油島・計量機・価格看板）。OSM の
hil:gasstand=canopy の面だけに作る（他の地図は従来どおり）。
"""
import math
import os

import numpy as np
from PIL import Image, ImageDraw
from shapely.geometry import Point, Polygon

from mesh import Mesh

CANOPY_Z = 5.4           # soffit height [m] (trucks pass under) / 天井の高さ
CANOPY_D = 0.7           # canopy depth / 屋根の厚さ
BASE_Z = 0.15            # forecourt surface (ground.RAISED_Z) / 舗装面
ISLAND_H = 0.2

MATERIALS = {
    "gs_canopy_white": (None, (236, 238, 240), 0.45, 0.0, False),
    "gs_fascia_red": (None, (200, 38, 42), 0.4, 0.0, False),
    "gs_fascia_blue": (None, (28, 70, 150), 0.4, 0.0, False),
    "gs_soffit": (None, (214, 216, 218), 0.6, 0.0, False),
    "gs_lamp_panel": (None, (252, 252, 246), 0.2, 0.0, False),
    "gs_column": (None, (226, 228, 230), 0.4, 0.1, False),
    "gs_pump_body": (None, (240, 242, 244), 0.35, 0.0, False),
    "gs_pump_band": (None, (200, 38, 42), 0.4, 0.0, False),
    "gs_pump_screen": (None, (22, 28, 34), 0.15, 0.0, False),
    "gs_hose": (None, (20, 20, 22), 0.7, 0.0, True),
    "gs_island": ("concrete", None, 0.85, 0.0, False),
    "gs_bollard": (None, (235, 190, 30), 0.5, 0.0, True),
    "gs_pylon": (None, (240, 242, 244), 0.4, 0.0, False),
    "gs_price": ("gs_price", None, 0.3, 0.0, False),
}


def canopies(L):
    """[(canopy polygon, forecourt polygon or None)] of the map. / キャノピーと敷地"""
    out = []
    lots = [p for p, t in L.osm.areas(lambda t: t.get("amenity") == "parking")]
    for p, t in L.osm.areas(lambda t: t.get("hil:gasstand") == "canopy"):
        fc = next((q for q in lots if q.contains(p.centroid)), None)
        out.append((p, fc))
    return out


def axes(p):
    """Centre, long-axis unit vector, half length, half width of a near-rectangle. / 軸"""
    r = p.minimum_rotated_rectangle
    c = list(r.exterior.coords)[:4]
    e1 = (c[1][0] - c[0][0], c[1][1] - c[0][1])
    e2 = (c[2][0] - c[1][0], c[2][1] - c[1][1])
    l1, l2 = math.hypot(*e1), math.hypot(*e2)
    if l2 > l1:
        e1, l1, l2 = e2, l2, l1
    u = (e1[0] / l1, e1[1] / l1)
    k = r.centroid
    return (k.x, k.y), u, l1 / 2, l2 / 2


class GasStands(object):
    def __init__(self, L):
        self.L = L
        self.items = canopies(L)
        road = getattr(L, "carriageway", None)
        if road is not None:
            # never over a road: drop a canopy that reaches the carriageway / 車道に掛かれば作らない
            self.items = [(p, f) for p, f in self.items if not p.buffer(0.5).intersects(road)]

    def footprint(self):
        """What props keep off (trees, lamps): canopies + 1 m. / 樹木・街灯の除外範囲"""
        from shapely.ops import unary_union
        return unary_union([p.buffer(1.5) for p, _ in self.items]) if self.items else Polygon()

    def summary(self):
        return "gas stations: %d (canopies %.0f m2)" % (len(self.items), sum(p.area for p, _ in self.items))

    def build(self, tile):
        m = Mesh()
        x0, y0, x1, y1 = tile.bounds
        for p, fc in self.items:
            c = p.centroid
            if not (x0 <= c.x < x1 and y0 <= c.y < y1):
                continue
            self.station(m, p, fc)
        return m

    def station(self, m, p, fc):
        (cx, cy), (ux, uy), hl, hw = axes(p)
        vx, vy = -uy, ux
        at = lambda a, b: (cx + ux * a + vx * b, cy + uy * a + vy * b)
        rect = lambda a0, a1, b0, b1: Polygon([at(a0, b0), at(a1, b0), at(a1, b1), at(a0, b1)])
        z0, z1 = CANOPY_Z, CANOPY_Z + CANOPY_D
        # canopy: soffit (down), roof (up), fascia bands round the edge / 天井・屋根・鼻隠し
        slab = rect(-hl, hl, -hw, hw)
        m.flat("gs_soffit", slab, z0, up=False)
        m.flat("gs_canopy_white", slab, z1)
        ring = list(slab.exterior.coords)
        if not Polygon(ring).exterior.is_ccw:
            ring = ring[::-1]
        for a, b in zip(ring, ring[1:]):
            m.wall("gs_canopy_white", a, b, z0, z0 + 0.12)
            m.wall("gs_fascia_blue", a, b, z0 + 0.12, z0 + 0.22)
            m.wall("gs_canopy_white", a, b, z0 + 0.22, z0 + 0.3)
            m.wall("gs_fascia_red", a, b, z0 + 0.3, z1 - 0.08)
            m.wall("gs_canopy_white", a, b, z1 - 0.08, z1)
        # lamp panels in the soffit / 天井の照明パネル
        for a in np.arange(-hl + 2.0, hl - 1.0, 3.0):
            for b in (-hw / 2, hw / 2):
                m.flat("gs_lamp_panel", rect(a, a + 1.2, b - 0.3, b + 0.3), z0 - 0.02, up=False)
        # two pump islands on the long axis, a column in each / 給油島と柱
        for s in (-1, 1):
            a = s * hl / 2
            isl = rect(a - 2.4, a + 2.4, -0.65, 0.65)
            m.prism("gs_island", isl, BASE_Z, BASE_Z + ISLAND_H)
            top = BASE_Z + ISLAND_H
            ix, iy = at(a, 0.0)
            m.box("gs_column", ix, iy, top, z0, 0.5, 0.5, math.atan2(uy, ux))
            for e in (-1, 1):                              # nose bollards / 車止め
                bx, by = at(a + e * 2.2, 0.0)
                m.cylinder("gs_bollard", bx, by, top, top + 0.9, 0.09, seg=8)
            for e in (-1, 1):                              # dispensers / 計量機
                self.dispenser(m, at(a + e * 1.3, 0.0), math.atan2(uy, ux), top)
        # price pylon at the forecourt corner nearest the road / 価格看板
        if fc is not None:
            road = getattr(self.L, "carriageway", None)
            corners = list(fc.minimum_rotated_rectangle.exterior.coords)[:4]
            if road is not None:
                corners.sort(key=lambda q: road.distance(Point(q)))
            qx, qy = corners[0]
            k = fc.centroid
            d = math.hypot(k.x - qx, k.y - qy) or 1.0
            px, py = qx + (k.x - qx) / d * 2.2, qy + (k.y - qy) / d * 2.2
            if fc.buffer(-0.6).contains(Point(px, py)):
                self.pylon(m, px, py, math.atan2(uy, ux))

    def dispenser(self, m, xy, ang, z):
        x, y = xy
        m.box("gs_pump_body", x, y, z, z + 1.75, 0.9, 0.5, ang)
        m.box("gs_pump_band", x, y, z + 1.75, z + 1.95, 0.92, 0.52, ang)
        ca, sa = math.cos(ang), math.sin(ang)
        for s in (-1, 1):                                  # screens + holsters both sides / 表示と給油ノズル
            nx, ny = -sa * s * 0.26, ca * s * 0.26
            m.box("gs_pump_screen", x + nx, y + ny, z + 1.2, z + 1.55, 0.5, 0.02, ang)
            for o in (-0.3, 0.0, 0.3):
                m.box("gs_hose", x + nx + ca * o, y + ny + sa * o, z + 0.7, z + 1.05, 0.08, 0.06, ang)

    def pylon(self, m, x, y, ang):
        m.box("gs_pylon", x, y, BASE_Z, BASE_Z + 6.2, 1.4, 0.45, ang)
        ca, sa = math.cos(ang), math.sin(ang)
        for s in (-1, 1):                                  # price faces both sides / 価格面（両面）
            nx, ny = -sa * s * 0.235, ca * s * 0.235
            a = (x + nx - ca * 0.6, y + ny - sa * 0.6)
            b = (x + nx + ca * 0.6, y + ny + sa * 0.6)
            if s > 0:                                      # face outward, digits read left to right / 外向き
                a, b = b, a
            m.quad("gs_price", (a[0], a[1], BASE_Z + 3.2), (b[0], b[1], BASE_Z + 3.2),
                   (b[0], b[1], BASE_Z + 5.9), (a[0], a[1], BASE_Z + 5.9))


SEG = {"0": "abcdef", "1": "bc", "2": "abged", "3": "abgcd", "4": "fgbc", "5": "afgcd", "6": "afgedc",
       "7": "abc", "8": "abcdefg", "9": "abcdfg"}


def write_textures(tex_dir):
    """The price panel: three rows (regular / high-octane / diesel) of LED digits
    on dark glass, colour bars at the left. / 価格パネル（7 セグメント）"""
    w, h = 256, 576
    im = Image.new("RGB", (w, h), (18, 20, 24))
    d = ImageDraw.Draw(im)
    rows = (("168", (220, 40, 40)), ("179", (250, 190, 30)), ("148", (40, 160, 70)))
    for r, (txt, col) in enumerate(rows):
        y0 = 24 + r * 184
        d.rectangle([10, y0, 46, y0 + 150], fill=col)
        for k, ch in enumerate(txt):
            x0 = 62 + k * 62
            sx, sy, t = 46, 64, 9
            segs = {"a": (x0, y0 + 6, x0 + sx, y0 + 6 + t), "g": (x0, y0 + 6 + sy, x0 + sx, y0 + 6 + sy + t),
                    "d": (x0, y0 + 6 + 2 * sy, x0 + sx, y0 + 6 + 2 * sy + t),
                    "f": (x0, y0 + 6, x0 + t, y0 + 6 + sy + t), "b": (x0 + sx - t, y0 + 6, x0 + sx, y0 + 6 + sy + t),
                    "e": (x0, y0 + 6 + sy, x0 + t, y0 + 6 + 2 * sy + t),
                    "c": (x0 + sx - t, y0 + 6 + sy, x0 + sx, y0 + 6 + 2 * sy + t)}
            for sname in "abcdefg":
                on = sname in SEG[ch]
                d.rectangle(segs[sname], fill=(255, 120, 40) if on else (40, 30, 28))
    im.save(os.path.join(tex_dir, "gs_price.png"))
    return {"gs_price": MATERIALS["gs_price"]}

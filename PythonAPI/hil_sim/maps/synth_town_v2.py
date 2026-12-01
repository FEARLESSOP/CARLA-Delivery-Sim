#!/usr/bin/env python3
"""Synthetic Japanese town v2 (Sakuragaoka V2) as an OpenStreetMap file, for the map chain.

  maps/.venv/bin/python maps/synth_town_v2.py <out.osm> [--seed 7]
      [--features maps/build/SakuragaokaV2/road_features.json]   (ring-road zebras)

Sakuragaoka V2 (fictional, 2026-11-30): about 530 x 430 m inside the ring road (v1:
360 x 300 m grid). Streets follow smooth curves (Catmull-Rom through their junctions)
with T-junctions, the way a grown Japanese town looks, not a grid:
  - Sakura-dori: 4-lane S-curve main street (50 km/h), signals at 4 junctions
  - Eki-mae-dori (north-south, 40 km/h), Kita-dori and Minami-dori collectors
    (40 km/h); the main street and the collectors run on into the ring road
  - two overpasses: the Sakuragaoka Bypass (50 km/h) over Sakura-dori and
    Midori-dori (40 km/h) over Eki-mae-dori; the middle of each is tagged
    bridge=yes layer=1 and meets the road below without a shared node, so
    grade_sep.py raises it (6.5 m, ramps <= 8 %, maps.json "roadnet")
  - winding residential lanes (30 km/h), one one-way lane
  - station + station square, 3 konbini with car parks, a gas station
    (forecourt, canopy hil:gasstand=canopy for osm_city/jp_gasstand.py, kiosk),
    a supermarket, a school with a sports ground, a park with a pond, a shrine,
    a shopping street along the main street, mansions, apaato and houses
  - bus stops 2.5 m beyond the kerb on the keep-left side, clear of junctions
    (layout.add_bus_bays cuts a bay into the kerb)
Buildings are rectangles set back along the street they face (tangent of the
curve), never inside a road corridor, a junction disc or another building.
The place is made up: lat/lon only anchor the projection (near Oita).

架空の日本の町・桜ヶ丘 V2 を OSM ファイルとして生成する。曲線の道路、T 字路、
立体交差 2 か所（バイパス・緑通り）、駅前広場、コンビニ 3 軒、ガソリンスタンド、
スーパー、学校、池のある公園、神社、商店街、マンション・アパート・戸建て、バス停。
"""
import argparse
import math
import random
from xml.sax.saxutils import quoteattr

from shapely.geometry import LineString, Point, Polygon, box
from shapely.ops import nearest_points, unary_union

LAT0, LON0 = 33.2600, 131.5800                 # projection anchor only / 投影の基準のみ
M_LAT = 111132.95
M_LON = 111319.49 * math.cos(math.radians(LAT0))
HALF_X, HALF_Y = 265.0, 215.0                  # town extent [m]; bounds +25 m / 町の範囲
RING_INSET, RING_RC = 10.0, 15.0               # roadnet.py's ring: inset from the bounds, corner radius / 外周道路
EDGE = 30.0                                    # streets run this far past the extent (into the ring) / 外周へ

# ---------------------------------------------------------------- the street network
# junction points (shared nodes) / 交差点（共有ノード）
P = {
    "A": (-180.0, 4.0), "B": (-90.0, 20.0), "C": (0.0, 14.0), "D": (95.0, -4.0), "E": (185.0, -18.0),
    "F": (-10.0, -122.0), "L1": (-6.0, -55.0), "L2": (10.0, 62.0), "G": (24.0, 112.0), "L4": (30.0, 180.0),
    "H": (-170.0, -134.0), "H2": (-95.0, -130.0), "H3": (-235.0, -141.0), "I2": (125.0, -129.0),
    "P": (170.0, -132.0), "P2": (222.0, -124.0),
    "J": (-130.0, 132.0), "J2": (-92.0, 126.0), "Q": (100.0, 126.0), "K": (150.0, 128.0),
    "M1": (-165.0, 70.0), "M2": (-88.0, 75.0), "M5": (-100.0, -60.0), "M6": (-195.0, -65.0),
    "M10": (110.0, -65.0), "M12": (178.0, 55.0), "L3": (65.0, 48.0),
    # deck ends; the bypass is one straight line P-Q and Midori-dori straight through
    # its deck: on a curved ramp the two directions reach the ground at different
    # points (grade_sep climbs along each lane), a 6-8 cm step across the road
    # 橋の端。斜路は直線（曲線の斜路は上下線の高さがずれて段差になる）
    "BS": (149.0, -54.6), "BN": (126.6, 28.0),
    "MS": (-50.0, -186.0), "MN": (15.0, -186.0),
}
X0, X1 = -HALF_X - EDGE, HALF_X + EDGE
Y0, Y1 = -HALF_Y - EDGE, HALF_Y + EDGE

MAIN = {"highway": "secondary", "lanes": "4", "maxspeed": "50", "name": "Sakura-dori"}
MAIN_HALF = {"highway": "secondary", "lanes": "2", "width": "6.8", "oneway": "yes",   # 2 x LANE_W_MAIN
             "maxspeed": "50", "name": "Sakura-dori"}
EKI = {"highway": "tertiary", "lanes": "2", "maxspeed": "40", "name": "Eki-mae-dori"}
KITA = {"highway": "tertiary", "lanes": "2", "maxspeed": "40", "name": "Kita-dori"}
MINAMI = {"highway": "tertiary", "lanes": "2", "maxspeed": "40", "name": "Minami-dori"}
BYPASS = {"highway": "primary", "lanes": "2", "maxspeed": "50", "name": "Sakuragaoka Bypass"}
MIDORI = {"highway": "tertiary", "lanes": "2", "maxspeed": "40", "name": "Midori-dori"}


def res(name, **kw):
    # sidewalk=both: a raised pavement both sides (pavements.py), not only the 路側帯 strip
    # 生活道路にも両側に歩道（路側帯だけにしない）
    t = {"highway": "residential", "maxspeed": "30", "name": name, "sidewalk": "both"}
    t.update(kw)
    return t


BRIDGE = {"bridge": "yes", "layer": "1"}

# (points: names or (x, y) control points, tags, [(split name, tags after it), ...])
# 道路: 通過点（名前は交差点、座標は形状の制御点）、タグ、途中で切るノード
WAYS = [
    ([(X0, -14.0), "A", (-135.0, 14.0), "B", (-45.0, 20.0), "C", (48.0, 6.0), "D", (140.0, -12.0), "E",
      (240.0, -14.0), (X1, -4.0)], MAIN, []),
    ([(-24.0, Y0), (-18.0, -200.0), "F", (-12.0, -90.0), "L1", (-4.0, -20.0), "C", (4.0, 38.0), "L2",
      (18.0, 88.0), "G", (26.0, 145.0), "L4", (38.0, Y1)], EKI, []),
    ([(X0, -142.0), "H3", "H", "H2", (-50.0, -124.0), "F", (30.0, -122.0), "I2", "P",
      "P2", (260.0, -118.0), (X1, -110.0)], MINAMI, []),
    ([(X0, 144.0), (-200.0, 138.0), "J", "J2", (-35.0, 116.0), "G", (62.0, 118.0), "Q", "K", (220.0, 134.0),
      (X1, 140.0)], KITA, []),
    # the bypass: ramp, deck over Sakura-dori, ramp / バイパス: 斜路・橋・斜路
    (["P", "BS", "BN", "Q"], BYPASS,
     [("BS", dict(BYPASS, **BRIDGE)), ("BN", BYPASS)]),
    # Midori-dori: over Eki-mae-dori / 緑通り: 駅前通りを跨ぐ
    (["H3", (-205.0, -178.0), (-170.0, -186.0), (-150.0, -186.0), "MS", "MN", (80.0, -186.0), (96.0, -186.0), (108.0, -186.0),
      (122.0, -168.0), "I2"], MIDORI,
     [("MS", dict(MIDORI, **BRIDGE)), ("MN", MIDORI)]),
    (["A", (-182.0, 40.0), "M1", (-150.0, 105.0), "J"], res("Sakura-zaka"), []),
    (["B", (-80.0, 48.0), "M2", (-98.0, 100.0), "J2"], res("Koen-dori"), []),
    (["M1", (-128.0, 84.0), "M2"], res("Ike-no-michi"), []),
    (["B", (-104.0, -20.0), "M5", (-92.0, -96.0), "H2"], res("Gakko-dori"), []),
    (["A", (-200.0, -30.0), "M6", (-188.0, -102.0), "H"], res("Nishi-dori"), []),
    (["M6", (-150.0, -52.0), "M5"], res("Ichiban-cho", oneway="yes"), []),
    (["M5", (-55.0, -76.0), "L1"], res("Niban-cho"), []),
    (["L1", (45.0, -76.0), "M10"], res("Sanban-cho"), []),
    (["D", "M10", (114.0, -100.0), "I2"], res("Higashi-dori"), []),
    (["L2", (38.0, 60.0), "L3", (88.0, 42.0), "D"], res("Eki-ura-dori"), []),
    (["E", (186.0, 20.0), "M12", (162.0, 98.0), "K"], res("Oka-no-michi"), []),
    (["M12", (230.0, 64.0), (X1, 72.0)], res("Yuhi-dori"), []),
    (["E", (204.0, -72.0), "P2"], res("Kawa-dori"), []),
    (["J", (-60.0, 170.0), "L4"], res("Kita-no-michi"), []),
    (["L4", (100.0, 186.0), (148.0, 168.0), "K"], res("Hill-dori"), []),
]
SIGNALS = ["B", "C", "D", "E", "F", "G"]
# Sakura-dori is a dual carriageway: two one-way halves MED_OFF m either side of its centre
# line, a MED_W m raised median between them (layout medians), so the light poles of its
# signal junctions stand in the median with the head over their own lanes (a far-pavement
# pole across 4 lanes left 8 heads over the oncoming lanes). Cross streets cross both halves
# (nodes X_n / X_s, netconvert joins them into one junction).
# 桜通りは中央分離帯付き（信号柱を分離帯に立て、灯器を自車線の上に）
MAIN_JUNCTIONS = ["A", "B", "C", "D", "E"]
LANE_W_MAIN, MED_W = 3.4, 2.4
MED_OFF = MED_W / 2 + LANE_W_MAIN              # centre line to each half's centre line / 中心線から各半分の中心
CROSS_AT = 12.0                                # zebra crossing from the signal node [m] / 横断歩道の位置


JDIR = {}                                      # signal junction -> direction of its first street / 交差点の主方向


def straight_at_signals(pts, d=(16.0, 34.0)):
    """Control points d m before and after every signal junction: the street runs
    straight through it, the first street listed along the line through its
    neighbours and every later one at right angles to it. A curved or skewed
    street through a signalised junction gave netconvert a junction shape whose
    far-pavement light pole spot fell on a turning lane (lht_poles: no corner for
    the pole). / 信号交差点の前後を直線にし、交差道路は直角に"""
    xy = lambda p: P[p] if isinstance(p, str) else p
    # hand-placed shape points this near a signal junction fought the straight points
    # (S-jogs of 20-34 deg): left out / 信号交差点近くの形状点は除く（S 字の折れになった）
    sig = [P[q] for q in pts if isinstance(q, str) and q in SIGNALS]
    pts = [q for q in pts if isinstance(q, str) or
           all(math.hypot(q[0] - c[0], q[1] - c[1]) > d[-1] + 12.0 for c in sig)]
    out = []
    for j, p in enumerate(pts):
        if not (isinstance(p, str) and p in SIGNALS):
            out.append(p)
            continue
        c = xy(p)
        a = xy(pts[j - 1]) if j > 0 else None
        b = xy(pts[j + 1]) if j + 1 < len(pts) else None
        u = (b[0] - a[0], b[1] - a[1]) if a and b else (b[0] - c[0], b[1] - c[1]) if b else (c[0] - a[0], c[1] - a[1])
        n = math.hypot(*u) or 1.0
        u = (u[0] / n, u[1] / n)
        if p in JDIR:
            v = (-JDIR[p][1], JDIR[p][0])              # at right angles / 直角
            u = v if v[0] * u[0] + v[1] * u[1] >= 0 else (-v[0], -v[1])
        else:
            JDIR[p] = u
        # two points in line each side: the curve is exactly straight to the first
        # (its tangents there come from collinear neighbours) / 両側に 2 点（最初の点まで厳密に直線）
        if a:
            ds = [v for v in d if math.hypot(a[0] - c[0], a[1] - c[1]) > v + 12.0]
            out += [(c[0] - u[0] * v, c[1] - u[1] * v) for v in sorted(ds, reverse=True)]
        out.append(p)
        if b:
            ds = [v for v in d if math.hypot(b[0] - c[0], b[1] - c[1]) > v + 12.0]
            out += [(c[0] + u[0] * v, c[1] + u[1] * v) for v in sorted(ds)]
    return out


def catmull(pts, step=6.0):
    """Points along a centripetal Catmull-Rom curve through pts; returns the samples
    and the sample index of every input point. / 制御点を通る滑らかな曲線。"""
    ext = [(2 * pts[0][0] - pts[1][0], 2 * pts[0][1] - pts[1][1])] + list(pts) + \
          [(2 * pts[-1][0] - pts[-2][0], 2 * pts[-1][1] - pts[-2][1])]
    out, idx = [pts[0]], [0]
    for i in range(1, len(ext) - 2):
        p0, p1, p2, p3 = ext[i - 1], ext[i], ext[i + 1], ext[i + 2]

        def tj(ti, a, b):
            return ti + max(math.hypot(b[0] - a[0], b[1] - a[1]), 1e-6) ** 0.5
        t0 = 0.0
        t1 = tj(t0, p0, p1)
        t2 = tj(t1, p1, p2)
        t3 = tj(t2, p2, p3)
        n = max(2, int(math.ceil(math.hypot(p2[0] - p1[0], p2[1] - p1[1]) / step)))
        for k in range(1, n + 1):
            t = t1 + (t2 - t1) * k / n
            if k == n:
                out.append(p2)
                break

            def lerp(a, b, ta, tb):
                w = (t - ta) / (tb - ta)
                return (a[0] + (b[0] - a[0]) * w, a[1] + (b[1] - a[1]) * w)
            a1, a2, a3 = lerp(p0, p1, t0, t1), lerp(p1, p2, t1, t2), lerp(p2, p3, t2, t3)
            b1, b2 = lerp(a1, a2, t0, t2), lerp(a2, a3, t1, t3)
            out.append(lerp(b1, b2, t1, t2))
        idx.append(len(out) - 1)
    return out, idx


class Osm:
    def __init__(self):
        self.nodes, self.ways, self.tags = {}, [], {}
        # positive ids: the chain maps netconvert roads back to OSM ways through sumoId with the
        # direction "-" stripped (pavements.py, markings_jp), so a negative way id never matched
        # its tags (sidewalk=both was ignored) / 正の ID（負の ID ではタグが読まれなかった）
        self.nid, self.wid = 1, 1
        self.named = {}                          # junction name -> node id / 交差点名 -> ノード

    def node(self, x, y, tags=None):
        i = self.nid
        self.nid += 1
        self.nodes[i] = (LAT0 + y / M_LAT, LON0 + x / M_LON)
        if tags:
            self.tags[i] = dict(tags)
        return i

    def way(self, ids, tags):
        self.ways.append((self.wid, ids, tags))
        self.wid += 1

    def poly(self, poly, tags):
        pts = list(poly.exterior.coords)[:-1]
        ids = [self.node(x, y) for x, y in pts]
        self.way(ids + [ids[0]], tags)

    def write(self, path):
        lat0, lon0 = LAT0 - (HALF_Y + 25) / M_LAT, LON0 - (HALF_X + 25) / M_LON
        lat1, lon1 = LAT0 + (HALF_Y + 25) / M_LAT, LON0 + (HALF_X + 25) / M_LON
        with open(path, "w") as f:
            f.write("<?xml version='1.0' encoding='UTF-8'?>\n<osm version='0.6' generator='synth_town_v2'>\n")
            f.write(" <bounds minlat='%.7f' minlon='%.7f' maxlat='%.7f' maxlon='%.7f'/>\n" % (lat0, lon0, lat1, lon1))
            for i, (la, lo) in self.nodes.items():
                t = self.tags.get(i)
                if t:
                    f.write(" <node id='%d' lat='%.7f' lon='%.7f' version='1'>\n" % (i, la, lo))
                    for k, v in t.items():
                        f.write("  <tag k=%s v=%s/>\n" % (quoteattr(k), quoteattr(str(v))))
                    f.write(" </node>\n")
                else:
                    f.write(" <node id='%d' lat='%.7f' lon='%.7f' version='1'/>\n" % (i, la, lo))
            for i, ids, t in self.ways:
                f.write(" <way id='%d' version='1'>\n" % i)
                for n in ids:
                    f.write("  <nd ref='%d'/>\n" % n)
                for k, v in t.items():
                    f.write("  <tag k=%s v=%s/>\n" % (quoteattr(k), quoteattr(str(v))))
                f.write(" </way>\n")
            f.write("</osm>\n")


def half_width(t):
    """Centre line to the back of the footway [m]. / 中心線から歩道の外側まで。"""
    lanes = int(t.get("lanes", "2"))
    if t["highway"] == "residential":
        return 7.5
    return lanes * 1.75 + 1.2 + 4.0


# the ring road as roadnet.py builds it (its centre line; measured on the 2026-12-01 build)
# 外周道路の中心線（roadnet.py と同じ）
RING_X, RING_Y = HALF_X + 25.0 - RING_INSET - 0.5, HALF_Y + 25.0 - RING_INSET
RING = {"highway": "ring", "lanes": "2", "name": "ring road"}


def pave_out(t):
    """Centre line to the outer edge of the BUILT pavement [m], measured on the build
    (half_width is the planning corridor, 1.5-2 m wider). Paths and lanes end 0.5 m
    inside it, so they join the pavement network. / 実際に作られた歩道の外縁までの距離"""
    if t is MAIN:
        return MED_OFF + 7.4              # from Sakura-dori's centre line (its frontage) / 中心線から
    if t is MAIN_HALF or t.get("name") == "Sakura-dori":
        return 7.4                        # from the half's centre line / 半分の中心線から
    if t is RING:
        return 6.5
    if t.get("highway") == "residential":
        return 4.5 if t.get("oneway") == "yes" else 6.0
    if t.get("highway") == "primary":
        return 6.75
    return 6.5


class Town:
    def __init__(self, seed):
        self.rng = random.Random(seed)
        self.o = Osm()
        self.lines = []                          # (LineString, tags) per way piece / 道路の線
        self.corr = []                           # road corridors / 道路の範囲
        self.taken = []                          # footprints and sites / 建物・敷地
        self.stats = {}
        self.failed = []                         # sites with no room (for the plan plot) / 置けない敷地
        self.obst = []                           # building / site footprints (lanes go round them) / 建物・敷地
        self.pending = []                        # back-of-block buildings waiting for access / 奥の建物（通路待ち）
        self.lanes = []                          # access lanes (路地) placed / 通路
        self.bus_pts = []                        # bus stops: their bays cut the kerb (no paths there) / バス停
        ring = box(-RING_X, -RING_Y, RING_X, RING_Y).buffer(-RING_RC).buffer(RING_RC)
        self.inside = ring                       # buildings stay inside the ring road / 外周道路の内側
        self.ring_line = LineString(ring.exterior.coords)

    # ------------------------------------------------------------ streets
    def main_halves(self, pts):
        """Sakura-dori: the centre line (placement and corridor only, not written) and its two
        one-way halves with nodes X_n / X_s at every main junction. / 桜通りの上下線"""
        o = self.o
        xy = [P[p] if isinstance(p, str) else p for p in pts]
        samp, idx = catmull(xy)
        cl = LineString(samp)
        self.main_cl = cl
        self.lines.append((cl, MAIN))
        self.corr.append(cl.buffer(half_width(MAIN)))
        north = cl.offset_curve(MED_OFF)                       # left of eastbound = eastbound half / 東行き
        south = LineString(list(cl.offset_curve(-MED_OFF).coords)[::-1])   # westbound / 西行き
        for half, suf in ((north, "_n"), (south, "_s")):
            marks = []
            for x in MAIN_JUNCTIONS:
                sx = half.project(Point(P[x]))
                q = half.interpolate(sx)
                P[x + suf] = (q.x, q.y)
                marks.append((sx, x + suf))
            pts_s = [(half.project(Point(c)), c, None) for c in half.coords]
            pts_s = [v for v in pts_s if all(abs(v[0] - m[0]) > 1.5 for m in marks)]
            pts_s += [(sx, P[nm], nm) for sx, nm in marks]
            pts_s.sort(key=lambda v: v[0])
            ids = []
            for _, c, nm in pts_s:
                if nm is not None:
                    o.named[nm] = o.node(*c)
                    ids.append(o.named[nm])
                else:
                    ids.append(o.node(*c))
            o.way(ids, MAIN_HALF)
        # P[x] stays the centre (junction discs, straightening) / 中心はそのまま

    def onto_halves(self, pts):
        """A cross street's main-junction names become the half nodes it crosses, in order of
        travel: one ending at X from the north ends ... X_n, X_s; one leaving X to the south
        starts X_s; one passing through goes X_s, X_n (or the reverse). / 交差道路を上下線へ"""
        cl = self.main_cl
        xy = lambda p: P[p] if isinstance(p, str) else p

        def side(pt, x):
            s0 = cl.project(Point(P[x]))
            a, b = cl.interpolate(max(0.0, s0 - 1.0)), cl.interpolate(min(cl.length, s0 + 1.0))
            c = xy(pt)
            return (b.x - a.x) * (c[1] - P[x][1]) - (b.y - a.y) * (c[0] - P[x][0])   # > 0: north / 北

        out = []
        for j, p in enumerate(pts):
            if not (isinstance(p, str) and p in MAIN_JUNCTIONS):
                out.append(p)
                continue
            prev = pts[j - 1] if j > 0 else None
            nxt = pts[j + 1] if j + 1 < len(pts) else None
            if prev is not None and nxt is not None:
                out += [p + "_s", p + "_n"] if side(prev, p) < 0 else [p + "_n", p + "_s"]
            elif nxt is not None:                       # leaves X / X から出る
                out += [p + "_s", p + "_n"] if side(nxt, p) > 0 else [p + "_s"]
            else:                                       # ends at X / X で終わる
                out += [p + "_n", p + "_s"] if side(prev, p) > 0 else [p + "_s"]
        return out

    def streets(self):
        o = self.o
        for wi, (pts, tags, splits) in enumerate(WAYS):
            pts = straight_at_signals(pts)
            if tags is MAIN:
                self.main_halves(pts)
                continue
            pts = self.onto_halves(pts)
            xy = [P[p] if isinstance(p, str) else p for p in pts]
            samp, idx = catmull(xy)
            ids = []
            for k, (x, y) in enumerate(samp):
                name = None
                for j, p in enumerate(pts):
                    if isinstance(p, str) and idx[j] == k:
                        name = p
                if name is not None:
                    if name not in o.named:
                        o.named[name] = o.node(*P[name])
                    ids.append(o.named[name])
                else:
                    ids.append(o.node(x, y))
            # pieces split at the deck ends / 橋の端で分割
            cuts = [(0, tags)]
            for nm, tg in splits:
                cuts.append((idx[pts.index(nm)], tg))
            for c, (k0, tg) in enumerate(cuts):
                k1 = cuts[c + 1][0] if c + 1 < len(cuts) else len(ids) - 1
                o.way(ids[k0:k1 + 1], tg)
                line = LineString(samp[k0:k1 + 1])
                self.lines.append((line, tg))
                self.corr.append(line.buffer(half_width(tg) + (6.0 if tg.get("highway") == "primary" or
                                                                tg.get("bridge") else 0.0)))
        self.sig_nodes = [x + suf for x in SIGNALS if x in MAIN_JUNCTIONS for suf in ("_n", "_s")] + \
            [x for x in SIGNALS if x not in MAIN_JUNCTIONS]
        for s in self.sig_nodes:
            o.tags[o.named[s]] = {"highway": "traffic_signals"}
        # the ring road: its corridor, and discs where the streets join it (corners open)
        # 外周道路の範囲と、道路が合流する所の見通し
        self.corr.append(self.ring_line.buffer(half_width(RING)))
        joins = []
        for g, t in self.lines:
            hit = g.intersection(self.ring_line)
            joins += [q for q in getattr(hit, "geoms", [hit]) if not q.is_empty and q.geom_type == "Point"]
        self.corr_u = unary_union(self.corr)
        # junction discs: corners stay open (sight lines) / 交差点の見通し
        self.jdisc = unary_union([Point(P[n]).buffer(16.0) for n in o.named
                                  if n not in ("BS", "BN", "MS", "MN")] + [q.buffer(16.0) for q in joins])
        # carriageways (+0.3 m) that a lane or path must never cross / 通路が横切らない車道
        self.carr = unary_union([g.buffer(pave_out(t) - 2.5) for g, t in self.lines] +
                                [self.ring_line.buffer(pave_out(RING) - 2.5)])

    def crossings(self):
        """Zebra crossings exactly CROSS_AT m out on every arm of a signal: a node
        inserted into the way there (signs.py finds the crossing and sets the stop
        line 9 m out, before the light pole). / 信号の各方向の CROSS_AT m に横断歩道"""
        o = self.o
        xy = lambda nid: ((o.nodes[nid][1] - LON0) * M_LON, (o.nodes[nid][0] - LAT0) * M_LAT)
        for wid, ids, t in o.ways:
            if "highway" not in t or t.get("bridge"):
                continue
            for sname in self.sig_nodes:
                n = o.named[sname]
                for d in (-1, 1):
                    if n not in ids:
                        break
                    k = ids.index(n)
                    acc, j = 0.0, k
                    while 0 <= j + d < len(ids):
                        a, b = xy(ids[j]), xy(ids[j + d])
                        seg = math.hypot(b[0] - a[0], b[1] - a[1])
                        if acc + seg >= CROSS_AT:
                            if ids[j + d] in o.named.values() and acc + seg < CROSS_AT + 2.0:
                                break                      # another junction there / 交差点が近い
                            w = (CROSS_AT - acc) / seg
                            c = o.node(a[0] + (b[0] - a[0]) * w, a[1] + (b[1] - a[1]) * w,
                                       {"highway": "crossing", "crossing": "traffic_signals"})
                            ids.insert(j + 1 if d > 0 else j, c)
                            break
                        acc += seg
                        j += d

    def line_of(self, name):
        for g, t in self.lines:
            if t.get("name") == name and not t.get("bridge"):
                yield g, t

    # ------------------------------------------------------------ placement helpers
    def frame(self, line, s, side):
        """Point, tangent, outward normal at distance s along line. / 位置・接線・外向き法線"""
        s = min(max(s, 0.5), line.length - 0.5)
        a, b = line.interpolate(s - 0.5), line.interpolate(s + 0.5)
        tx, ty = b.x - a.x, b.y - a.y
        n = math.hypot(tx, ty) or 1.0
        tx, ty = tx / n, ty / n
        nx, ny = (-ty, tx) if side > 0 else (ty, -tx)
        c = line.interpolate(s)
        return (c.x, c.y), (tx, ty), (nx, ny)

    def rect(self, line, s, side, w, d, off, shift=0.0):
        (cx, cy), (tx, ty), (nx, ny) = self.frame(line, s, side)
        cx, cy = cx + tx * shift, cy + ty * shift
        pts = []
        for u, v in ((-w / 2, off), (w / 2, off), (w / 2, off + d), (-w / 2, off + d)):
            pts.append((cx + tx * u + nx * v, cy + ty * u + ny * v))
        return Polygon(pts)

    def free(self, g, margin=1.0, road=0.8):
        if not self.inside.contains(g):
            return False
        if g.buffer(road).intersects(self.corr_u) or g.intersects(self.jdisc):
            return False
        gb = g.buffer(margin)
        return not any(gb.intersects(q) for q in self.taken)

    def put(self, g, tags, reserve=None):
        self.o.poly(g, tags)
        self.taken.append(reserve if reserve is not None else g)
        self.obst.append(reserve if reserve is not None else g)
        k = tags.get("building") or tags.get("amenity") or tags.get("leisure") or "other"
        self.stats[k] = self.stats.get(k, 0) + 1

    def site(self, label, lt, s, side, parts, road=0.8, quiet=False):
        """A special site: parts = [(w, d, gap, shift, tags)], gap from the road corridor's
        edge; all parts free or none. / 特別な敷地（道路範囲の外側からの距離）"""
        line, t = lt
        base = half_width(t)
        # back off the road (curves bring the front corners in) and slide along it
        # (junction discs) until it fits / 曲線で前の角が道路に入る: 後退・前後にずらして探す
        for extra in (0.0, 1.0, 2.0, 3.0, 4.5, 6.0, 8.0):
            for ds in (0.0, 5.0, -5.0, 10.0, -10.0, 15.0, -15.0, 20.0, -20.0, 28.0, -28.0):
                gs = [self.rect(line, s + ds, side, w, d, base + off + extra, sh) for w, d, off, sh, _ in parts]
                allg = unary_union(gs)
                if self.free(allg.convex_hull, 1.0, road):
                    break
            else:
                continue
            break
        self.last = (s + ds, base + extra)
        if not self.free(allg.convex_hull, 1.0, road):
            if not quiet:
                print("site left out (no room): %s" % label)
                self.failed.append((label, allg))
            if not quiet:
                self.stats["sites_left_out"] = self.stats.get("sites_left_out", 0) + 1
            return None
        for g, (_, _, _, _, tags) in zip(gs, parts):
            self.o.poly(g, tags)
            k = tags.get("building") or tags.get("amenity") or tags.get("leisure") or "other"
            self.stats[k] = self.stats.get(k, 0) + 1
        self.taken.append(allg.convex_hull)
        self.obst.append(allg.convex_hull)
        return gs

    def s_near(self, line, x, y):
        return line.project(Point(x, y))

    # ------------------------------------------------------------ special sites
    def specials(self):
        main = max(self.line_of("Sakura-dori"), key=lambda v: v[0].length)
        kita = max(self.line_of("Kita-dori"), key=lambda v: v[0].length)
        minami = max(self.line_of("Minami-dori"), key=lambda v: v[0].length)
        eki = max(self.line_of("Eki-mae-dori"), key=lambda v: v[0].length)
        ike = next(self.line_of("Ike-no-michi"))
        oka = next(self.line_of("Oka-no-michi"))
        kmichi = next(self.line_of("Kita-no-michi"))
        sn = lambda lt, x, y: lt[0].project(Point(x, y))
        rng = self.rng
        # station and its square, north of Sakura-dori / 駅と駅前広場
        st = self.site("station", main, sn(main, -42, 20), +1, [
            (46.0, 9.0, 1.0, 0.0, {"highway": "pedestrian", "area": "yes", "place": "square",
                                     "name": "Eki-mae Hiroba"}),
            (46.0, 14.0, 11.5, 0.0, {"building": "train_station", "building:levels": "2",
                                      "name": "Sakuragaoka Station"})])
        if st:
            # the square reaches the pavement (no lawn strip: one walkers' network)
            # 駅前広場を歩道までつなぐ（芝の隙間を残さない）
            s0, b0 = self.last
            g = self.rect(main[0], s0, +1, 46.0, 3.7, b0 - 2.2)
            self.o.poly(g, {"highway": "pedestrian", "area": "yes", "name": "Eki-mae Hiroba"})
        # gas station south of Sakura-dori: forecourt, canopy, kiosk / ガソリンスタンド
        gs_gas = self.site("gas station", main, sn(main, 48, 6), -1, [
            (36.0, 24.0, 1.0, 0.0, {"amenity": "parking", "parking": "surface", "access": "customers",
                                      "name": "Sakura SS forecourt"}),
            (11.0, 8.0, 26.5, 9.0, {"building": "retail", "building:levels": "1", "shop": "yes",
                                     "amenity": "fuel", "name": "Sakura SS"})])
        if gs_gas:
            sg, bg = self.last
            g = self.rect(main[0], sg, -1, 20.0, 11.0, bg + 7.5, -4.0)
            self.o.poly(g, {"hil:gasstand": "canopy", "name": "Sakura SS"})
            self.drives(main, -1, (-14.0, 13.0))           # in and out / 入口と出口
        # konbini 1-3 with their car parks / コンビニ
        for lab, line, (x, y), side in (("konbini 1", minami, (35, -122), +1),
                                        ("konbini 2", kita, (-40, 120), +1),
                                        ("konbini 3", oka, (183, 15), -1)):
            if self.site(lab, line, sn(line, x, y), side, [
                    (24.0, 11.0, 1.0, 0.0,
                     {"amenity": "parking", "parking": "surface", "access": "customers"}),
                    (16.0, 12.0, 13.0, 0.0,
                     {"building": "retail", "building:levels": "1", "shop": "convenience", "name": "Konbini"})]):
                self.drives(line, side, (-7.0,))
        # supermarket east of the bypass / スーパー
        # the first of these spots with room / 余地のある最初の候補
        sm = [(40.0, 15.0, 1.0, 0.0, {"amenity": "parking", "parking": "surface", "access": "customers"}),
              (40.0, 24.0, 17.5, 0.0, {"building": "supermarket", "building:levels": "1", "shop": "supermarket",
                                        "name": "Sakura Mart"})]
        for lt, (x, y), side in ((main, (236, -12), -1), (main, (236, -12), +1), (minami, (245, -116), +1),
                                 (kita, (225, 134), -1), (minami, (-200, -140), +1)):
            if self.site("supermarket", lt, sn(lt, x, y), side, sm, quiet=True):
                self.drives(lt, side, (-14.0, 14.0))
                break
        else:
            print("site left out (no room): supermarket")
        # school: building on Minami-dori, sports ground behind / 学校と校庭
        self.site("school", minami, sn(minami, -138, -134), +1, [
            (54.0, 14.0, 1.0, 0.0, {"building": "school", "building:levels": "3", "amenity": "school",
                                      "name": "Sakuragaoka Elementary"}),
            (54.0, 30.0, 18.0, 0.0, {"leisure": "pitch", "sport": "soccer"})])
        # park with a pond north of Ike-no-michi / 池のある公園
        gs = self.site("park", ike, ike[0].length / 2, -1, [
            (50.0, 28.0, 1.0, 0.0, {"leisure": "park", "name": "Sakura Koen"})], road=0.5)
        if gs:
            pond = gs[0].centroid.buffer(9.0, quad_segs=6)
            self.o.poly(Polygon([(pond.centroid.x + 13 * math.cos(a) * (1 + 0.15 * math.sin(3 * a)),
                                  pond.centroid.y + 8 * math.sin(a)) for a in
                                 [i * 2 * math.pi / 20 for i in range(20)]]),
                        {"natural": "water", "name": "Sakura-ike"})
            inner = gs[0].buffer(-3.0)
            pondz = pond.buffer(8.0)
            n = 0
            while n < 22:
                x0, y0, x1, y1 = inner.bounds
                p = Point(rng.uniform(x0, x1), rng.uniform(y0, y1))
                if inner.contains(p) and not pondz.contains(p):
                    self.o.node(p.x, p.y, {"natural": "tree"})
                    n += 1
        # shrine in the north, in its grove / 神社と鎮守の森
        gs = self.site("shrine", kmichi, sn(kmichi, -95, 155), +1, [
            (26.0, 24.0, 1.0, 0.0, {"amenity": "place_of_worship", "religion": "shinto", "landuse": "religious",
                                     "name": "Sakura Jinja"})], road=0.5)
        if gs:
            c = gs[0].centroid
            (cx, cy), (tx, ty), (nx, ny) = self.frame(kmichi[0], self.last[0], +1)
            hall = Polygon([(c.x + tx * u + nx * v, c.y + ty * u + ny * v)
                            for u, v in ((-4, 2), (4, 2), (4, 9), (-4, 9))])
            self.o.poly(hall, {"building": "shrine", "building:levels": "1", "religion": "shinto",
                               "amenity": "place_of_worship", "name": "Sakura Jinja"})
            # the approach (参道) from the pavement to the hall: the hall stood 16 m into its
            # grove with no path (2026-12-01) / 歩道から社殿までの参道
            a0 = pave_out(kmichi[1]) - 0.5
            sando = LineString([(cx + nx * a0, cy + ny * a0), (c.x + nx * 0.8, c.y + ny * 0.8)])
            self.o.way([self.o.node(*sando.coords[0]), self.o.node(*sando.coords[1])],
                       {"highway": "footway", "name": "Sakura Jinja sando"})
            n_t = 0
            while n_t < 10:
                a = rng.uniform(0, 2 * math.pi)
                r = rng.uniform(9.0, 12.0)
                p = Point(c.x + r * math.cos(a), c.y + r * math.sin(a))
                if p.distance(sando) < 2.5:
                    continue                  # the grove leaves the approach clear / 参道は空ける
                self.o.node(p.x, p.y, {"natural": "tree"})
                n_t += 1
        # coin car park by the station / 駅前のコインパーキング
        cp = [(26.0, 18.0, 1.0, 0.0, {"amenity": "parking", "parking": "surface", "fee": "yes"})]
        for (x, y), side in (((14, 90), -1), ((14, 90), +1), ((6, 40), +1), ((6, 40), -1), ((-8, -90), -1)):
            if self.site("car park", eki, sn(eki, x, y), side, cp, quiet=True):
                self.drives(eki, side, (0.0,))
                break
        else:
            print("site left out (no room): car park")

    def drives(self, lt, side, shifts, depth=4.0):
        """Drives (highway=service service=driveway: model only, not in the road logic)
        from the kerb lane across the pavement into the lot of the site just placed
        (self.last); on Japan maps the pavement runs on across the mouth (layout.py).
        直前に置いた敷地への車両乗入れ部（道路情報には入らない）"""
        line, t = lt
        s, base = self.last
        kerb = (MED_OFF + LANE_W_MAIN / 2 if t is MAIN else int(t.get("lanes", "2")) * 1.75) - 0.3
        for sh in shifts:
            (cx, cy), (tx, ty), (nx, ny) = self.frame(line, s, side)
            ids = [self.o.node(cx + tx * sh + nx * v, cy + ty * sh + ny * v) for v in (kerb, base + 1.0 + depth)]
            self.o.way(ids, {"highway": "service", "service": "driveway"})
            self.stats["driveway"] = self.stats.get("driveway", 0) + 1

    # ------------------------------------------------------------ buildings along the streets
    def frontage(self, line, t, side):
        rng = self.rng
        name = t.get("name", "")
        hw = half_width(t)
        s = 6.0
        while s < line.length - 6.0:
            (cx, cy), _, _ = self.frame(line, s, side)
            central = abs(cx) < 120 and abs(cy) < 90
            if name == "Sakura-dori":
                kind = "shop"
                w, d = rng.choice([7.0, 8.0, 9.0, 10.0]), 12.0
            elif t["highway"] == "tertiary":
                r = rng.random()
                if r < 0.35:
                    kind, w, d = "mansion", rng.choice([22.0, 26.0, 30.0]), 12.0
                elif r < 0.6:
                    kind, w, d = "shop", rng.choice([8.0, 10.0, 12.0]), 11.0
                else:
                    kind, w, d = "apaato", 18.0, 8.5
            else:
                r = rng.random()
                if r < 0.62:
                    kind, w, d = "house", rng.uniform(8.0, 9.5), rng.uniform(8.0, 9.5)
                elif r < 0.84:
                    kind, w, d = "apaato", 18.0, 8.5
                elif r < 0.92 and central:
                    kind, w, d = "mansion", 22.0, 12.0
                else:
                    s += rng.choice([6.0, 9.0])     # garden, monthly car park / 庭・駐車場
                    continue
            off = hw + (1.0 if kind == "shop" else 2.0)
            g = self.rect(line, s + w / 2, side, w - 0.6, d, off)
            if self.free(g, 0.8):
                self.put(g, self.btags(kind, central))
                self.approach(line, t, s + w / 2, side, off)
                if kind == "shop" and name == "Sakura-dori" and rng.random() < 0.55:
                    # a mid-rise mansion behind the shops: kept only if a lane reaches it
                    # (access pass) / 商店の裏の中層マンション（通路が届く場合のみ）
                    g2 = self.rect(line, s + 13.0, side, 24.0, 12.0, off + d + 3.0)
                    if self.free(g2, 1.0):
                        self.defer(g2, self.btags("mansion", True, levels=rng.choice([5, 6, 7, 8])))
                s += w
            else:
                s += 3.0

    def btags(self, kind, central, levels=None):
        rng = self.rng
        if kind == "shop":
            return {"building": "retail", "building:levels": str(levels or rng.choice([2, 2, 3, 3, 4])),
                    "shop": "yes"}
        if kind == "mansion":
            return {"building": "apartments",
                    "building:levels": str(levels or (rng.choice([5, 6, 7, 9]) if central else rng.choice([4, 5])))}
        if kind == "apaato":
            return {"building": "apartments", "building:levels": "2"}
        return {"building": "house", "building:levels": "2"}

    def approach(self, line, t, s, side, off):
        """A path (アプローチ) from the pavement to the front of the building just placed:
        front-row houses stood 3.5-4 m behind the pavement with only lawn between.
        Ends 1.2 m short of the facade (balconies stand out up to 1 m: check_roads).
        歩道から建物正面までの通路。"""
        (cx, cy), _, (nx, ny) = self.frame(line, s, side)
        a, b = pave_out(t) - 0.5, off - 1.2
        if b - a < 0.5:
            return
        g = LineString([(cx + nx * a, cy + ny * a), (cx + nx * b, cy + ny * b)])
        if g.intersects(self.bays):
            return                                # a bus bay cuts the kerb here / バス停車帯
        if g.intersects(self.carr.difference(line.buffer(pave_out(t) - 2.5))):
            return                                # it would cross another carriageway / 他の車道を横切る
        self.o.way([self.o.node(*g.coords[0]), self.o.node(*g.coords[1])], {"highway": "footway"})
        self.taken.append(g.buffer(0.9))
        self.stats["approach path"] = self.stats.get("approach path", 0) + 1

    def defer(self, g, tags):
        """A back-of-block building: reserved now, written by access() only if a lane can
        reach it. / 奥の建物: 場所だけ確保し、通路が届けば access() で書き出す"""
        self.pending.append((g, tags))
        self.taken.append(g)
        self.obst.append(g)

    def access(self, max_len=30.0, near=2.0):
        """Back-of-block buildings (infill houses, mansions behind the shops) get a lane
        (路地, highway=footway) from the nearest pavement or lane, nearest first, so later
        ones can branch off earlier lanes; a building no lane can reach (longer than
        max_len, through another building or across a carriageway) is left out. They
        stood in the middle of lawns with no way to them (user, 2026-12-01).
        奥の建物に最寄りの歩道か通路から路地を引く。届かない建物は置かない。"""
        tg = []
        for g, t in self.lines:
            if t.get("bridge"):
                continue                          # no pavement on the decks / 橋上に歩道なし
            for sd in (1.0, -1.0):
                tg.append(g.offset_curve(sd * (pave_out(t) - 0.5)))
        tg.append(LineString(self.inside.buffer(-(pave_out(RING) - 0.5)).exterior.coords))
        acc = unary_union(tg).intersection(self.inside).difference(self.carr.buffer(0.3)).difference(self.bays)
        todo = sorted(self.pending, key=lambda v: v[0].distance(acc))
        kept = dropped = 0
        for g, tags in todo:
            d = g.distance(acc)
            ok, lane = False, None
            if d <= max_len:
                pg, pa = nearest_points(g, acc)
                ux, uy = pa.x - pg.x, pa.y - pg.y
                n = math.hypot(ux, uy) or 1.0
                start = (pg.x + ux / n * min(1.2, n), pg.y + uy / n * min(1.2, n))
                if d <= near:
                    ok = True                     # the pavement is right there / 歩道がすぐ前
                    if n > 1.4:
                        lane = LineString([start, (pa.x, pa.y)])
                else:
                    lane = LineString([start, (pa.x, pa.y)])
                    others = [q for q in self.obst if q is not g]
                    ok = not lane.intersects(self.carr) and \
                        not any(lane.buffer(0.9).intersects(q) for q in others)
            if not ok:
                dropped += 1
                self.obst = [q for q in self.obst if q is not g]
                continue
            self.o.poly(g, tags)
            k = tags.get("building", "other")
            self.stats[k] = self.stats.get(k, 0) + 1
            kept += 1
            if lane is not None and lane.length > 0.3:
                self.o.way([self.o.node(*lane.coords[0]), self.o.node(*lane.coords[1])], {"highway": "footway"})
                self.lanes.append(lane)
                acc = unary_union([acc, lane])
        self.stats["back-of-block kept"] = kept
        self.stats["back-of-block left out (no access)"] = dropped
        self.stats["lanes"] = len(self.lanes)

    def infill(self):
        """Houses in the backs of the blocks, on a jittered 12 m grid. / 街区の奥の戸建て"""
        rng = self.rng
        y = -HALF_Y + 12.0
        while y < HALF_Y - 12.0:
            x = -HALF_X + 12.0
            while x < HALF_X - 12.0:
                if rng.random() < 0.8:
                    w, d = rng.uniform(8.0, 9.5), rng.uniform(8.0, 9.5)
                    a = rng.uniform(-0.4, 0.4)
                    ca, sa = math.cos(a), math.sin(a)
                    g = Polygon([(x + ca * u - sa * v, y + sa * u + ca * v)
                                 for u, v in ((-w / 2, -d / 2), (w / 2, -d / 2), (w / 2, d / 2), (-w / 2, d / 2))])
                    if self.free(g, 1.5, road=3.0):
                        self.defer(g, self.btags("house", False))
                x += 12.0
            y += 12.0

    def bus_stops(self):
        """Bus stops 2.5 m beyond the kerb on the keep-left side (left of travel),
        >= 30 m from junctions, both directions. / バス停（左側通行の左側、交差点から 30 m 以上）"""
        spots = [("Sakura-dori", (-60, 22), "Sakuragaoka-eki-mae"), ("Sakura-dori", (215, -16), "Higashi-machi"),
                 ("Sakura-dori", (-140, 14), "Nishi-machi"), ("Eki-mae-dori", (-8, -88), "Minami-guchi"),
                 ("Kita-dori", (-20, 116), "Kita-dori"), ("Minami-dori", (-55, -124), "Gakko-mae")]
        n = 0
        for name, (x, y), label in spots:
            line = max(self.line_of(name), key=lambda v: v[0].length)
            g, t = line
            s0 = g.project(Point(x, y))
            hw = half_width(t) - 4.0 + 2.5 - 1.2          # kerb + 2.5 m / 縁石から 2.5 m
            if t is MAIN:
                hw = MED_OFF + LANE_W_MAIN / 2 + 2.5          # the half's outer kerb + 2.5 m / 外側の縁石から
            for side, ds in ((+1, -10.0), (-1, 10.0)):
                s = s0 + ds
                (cx, cy), (tx, ty), (nx, ny) = self.frame(g, s, side)
                if min(Point(cx, cy).distance(Point(P[k])) for k in self.o.named) < 30.0:
                    continue
                # left of travel for keep-left: the +x way direction has its left at +normal
                # 左側通行: 進行方向の左
                self.o.node(cx + nx * hw, cy + ny * hw, {"highway": "bus_stop", "name": label,
                                                         "bench": "yes", "shelter": "yes"})
                self.bus_pts.append(Point(cx + nx * hw, cy + ny * hw))
                n += 1
        self.stats["bus_stop"] = n

    def ring_crossings(self, along=18.0):
        """Zebras across the ring road (made by roadnet.py, not in this OSM) next to every
        street that joins it: the ring's outer pavement is otherwise its own walkers'
        piece (check_paths: 2 pieces). [{lat, lon, signal, where}] for road_features.json
        (markings_jp reads them). / 外周道路の横断歩道（外側の歩道を歩道網につなぐ）"""
        rx, ry = HALF_X + 25.0 - RING_INSET, HALF_Y + 25.0 - RING_INSET
        ring = box(-rx, -ry, rx, ry).buffer(-RING_RC).buffer(RING_RC).exterior
        out = []
        for g, t in self.lines:
            hit = g.intersection(ring)
            for q in getattr(hit, "geoms", [hit]):
                if q.is_empty or q.geom_type != "Point":
                    continue
                s0 = ring.project(q)
                # to the side with more straight ring left (away from the corner) / 角と反対側へ
                for d in (along, -along):
                    c = ring.interpolate((s0 + d) % ring.length)
                    if abs(abs(c.x) - rx) < 0.5 or abs(abs(c.y) - ry) < 0.5:
                        break
                out.append({"lat": round(LAT0 + c.y / M_LAT, 7), "lon": round(LON0 + c.x / M_LON, 7),
                            "signal": False,
                            "where": "ring road beside %s (synth_town_v2: joins the outer pavement)" % t.get("name")})
        return out

    def build(self):
        self.streets()
        self.crossings()
        self.specials()
        # bus stops first: no front path or lane may end in a bus bay (layout cuts a 35 m
        # bay into the kerb there; paths met the bay's carriageway, gate 2026-12-01)
        # バス停を先に（停車帯に通路を出さない）
        self.bus_stops()
        self.bays = unary_union([q.buffer(25.0) for q in self.bus_pts]) if self.bus_pts else Polygon()
        order = sorted(self.lines, key=lambda v: {"secondary": 0, "primary": 1, "tertiary": 2}.get(
            v[1]["highway"], 3))
        for g, t in order:
            if t.get("bridge") or t["highway"] == "primary" or t.get("name") == "Midori-dori":
                continue                       # nothing faces the bypass and the overpass / 高架沿いは空ける
            for side in (+1, -1):
                self.frontage(g, t, side)
        # houses facing the ring road from the inside (the edge blocks were back-of-block
        # houses in fields) / 外周道路に面した家（内側）
        for side in (+1, -1):
            self.frontage(self.ring_line, RING, side)
        self.infill()
        self.access()
        return self.o


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--features", help="build dir road_features.json: ring-road zebras written into it "
                                       "(other keys kept) / 外周道路の横断歩道を書き込む")
    a = ap.parse_args()
    T = Town(a.seed)
    o = T.build()
    o.write(a.out)
    if a.features:
        import json
        import os
        f = json.load(open(a.features)) if os.path.exists(a.features) else {}
        f["crossings"] = T.ring_crossings()
        f["_crossings_why"] = "synth_town_v2.py: zebras across the ring next to every street joining it"
        os.makedirs(os.path.dirname(os.path.abspath(a.features)), exist_ok=True)
        json.dump(f, open(a.features, "w"), indent=1, ensure_ascii=False)
        print("wrote %s: %d ring crossings" % (a.features, len(f["crossings"])))
    print("wrote %s: %d nodes, %d ways; %s" % (a.out, len(o.nodes), len(o.ways),
                                               ", ".join("%s %d" % kv for kv in sorted(T.stats.items()))))


if __name__ == "__main__":
    main()

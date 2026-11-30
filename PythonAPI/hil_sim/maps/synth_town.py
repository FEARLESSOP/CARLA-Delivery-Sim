#!/usr/bin/env python3
"""Synthetic Japanese town as an OpenStreetMap file, for the map chain.

  python3 maps/synth_town.py <out.osm> [--seed 7]

Sakuragaoka (fictional, 2026-11-26): about 360 x 300 m, a Town05-like grid made
Japanese: a 4-lane main street (east-west, 50 km/h) with signals, a 2-lane cross
street (40 km/h), narrow residential lanes (30 km/h zone), one one-way street,
a shopping street of shopfronts along the main street, a konbini, apaato,
tiled-roof houses, mid-rise mansions, a school with a sports ground, a park, a
car park and a small station-front square with a bus stop. The chain
(make_osm_city.sh --lefthand) adds the ring road, markings, signals and signs.
The place is made up: lat/lon only anchor the projection (near Oita).

架空の日本の町（桜ヶ丘）を OSM ファイルとして生成する。マップ生成チェーン用。
"""
import argparse
import math
import random
from xml.sax.saxutils import quoteattr

LAT0, LON0 = 33.2600, 131.5800                 # projection anchor only / 投影の基準のみ
M_LAT = 111132.95
M_LON = 111319.49 * math.cos(math.radians(LAT0))
HALF_X, HALF_Y = 180.0, 150.0                  # town extent [m] / 町の範囲

XS = [-170.0, -120.0, -60.0, 0.0, 60.0, 120.0, 170.0]     # north-south streets / 南北の道
YS = [-140.0, -100.0, -50.0, 0.0, 50.0, 100.0, 140.0]     # east-west streets / 東西の道
MAIN_Y, CROSS_X = 0.0, 0.0
SIGNALS = [(-120.0, 0.0), (0.0, 0.0), (120.0, 0.0), (0.0, -100.0), (0.0, 100.0)]


class Osm:
    def __init__(self):
        self.nodes, self.ways = {}, []
        self.nid, self.wid = -1, -1
        self.at = {}                            # (x, y) -> node id (shared junctions)
        self.tags = {}

    def node(self, x, y, tags=None, share=True):
        k = (round(x, 2), round(y, 2))
        if share and k in self.at and not tags:
            return self.at[k]
        i = self.nid
        self.nid -= 1
        self.nodes[i] = (LAT0 + y / M_LAT, LON0 + x / M_LON)
        if tags:
            self.tags[i] = tags
        if share:
            self.at[k] = i
        return i

    def way(self, ids, tags):
        self.ways.append((self.wid, ids, tags))
        self.wid -= 1

    def poly(self, pts, tags):
        ids = [self.node(x, y, share=False) for x, y in pts]
        self.way(ids + [ids[0]], tags)

    def write(self, path):
        lat0, lon0 = LAT0 - (HALF_Y + 25) / M_LAT, LON0 - (HALF_X + 25) / M_LON
        lat1, lon1 = LAT0 + (HALF_Y + 25) / M_LAT, LON0 + (HALF_X + 25) / M_LON
        with open(path, "w") as f:
            f.write("<?xml version='1.0' encoding='UTF-8'?>\n<osm version='0.6' generator='synth_town'>\n")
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


def street_tags(x=None, y=None):
    if y == MAIN_Y:
        return {"highway": "secondary", "lanes": "4", "maxspeed": "50", "name": "Sakura-dori"}
    if x == CROSS_X:
        return {"highway": "tertiary", "lanes": "2", "maxspeed": "40", "name": "Eki-mae-dori"}
    t = {"highway": "residential", "maxspeed": "30"}
    if y == 50.0:
        t.update({"oneway": "yes", "name": "Ichiban-cho"})
    return t


def build(seed):
    rng = random.Random(seed)
    o = Osm()
    # streets: every grid line split at every crossing (shared junction nodes)
    # 道路: 格子の各線を交差点ごとに分割（交差点ノードを共有）
    for y in YS:
        pts = [o.node(x, y) for x in XS]
        o.way(pts, street_tags(y=y))
    for x in XS:
        pts = [o.node(x, y) for y in YS]
        o.way(pts, street_tags(x=x))
    for x, y in SIGNALS:
        o.tags[o.at[(x, y)]] = {"highway": "traffic_signals"}
    # crossings 12 m before each signal on every arm / 信号の手前 12 m に横断歩道
    for (x, y) in SIGNALS:
        for dx, dy in ((12, 0), (-12, 0), (0, 12), (0, -12)):
            o.tags.setdefault(o.node(x + dx, y + dy, tags={"highway": "crossing", "crossing": "traffic_signals"}), {})
    # bus stop on the main street by the station square / 駅前のバス停
    o.node(-30.0, -7.0, tags={"highway": "bus_stop", "name": "Sakuragaoka-eki-mae"})

    # setbacks from each street's centre line (road + sidewalk) / 道路中心からの後退
    def back(kind):
        return {"main": 15.0, "cross": 11.0, "res": 8.0}[kind]

    def kind_x(x):
        return "cross" if x == CROSS_X else "res"

    def kind_y(y):
        return "main" if y == MAIN_Y else "res"

    def house(x0, y0, w, d, tags):
        o.poly([(x0, y0), (x0 + w, y0), (x0 + w, y0 + d), (x0, y0 + d)], tags)

    special = {
        (-60.0, -50.0): "station", (60.0, -140.0): "school", (120.0, -140.0): "pitch",
        (-120.0, 50.0): "park", (-60.0, 50.0): "parking",
    }
    for i in range(len(XS) - 1):
        for j in range(len(YS) - 1):
            bx0, bx1, by0, by1 = XS[i], XS[i + 1], YS[j], YS[j + 1]
            x0, x1 = bx0 + back(kind_x(bx0)), bx1 - back(kind_x(bx1))
            y0, y1 = by0 + back(kind_y(by0)), by1 - back(kind_y(by1))
            if x1 - x0 < 8 or y1 - y0 < 8:
                continue
            what = special.get((bx0, by0))
            ring = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
            if what == "station":
                o.poly([(x0, y0), (x1, y0), (x1, y0 + 14), (x0, y0 + 14)],
                       {"building": "train_station", "building:levels": "2", "name": "Sakuragaoka Station"})
                o.poly([(x0, y0 + 17), (x1, y0 + 17), (x1, y1), (x0, y1)],
                       {"highway": "pedestrian", "area": "yes", "place": "square", "name": "Eki-mae Hiroba"})
                continue
            if what == "school":
                o.poly([(x0, y1 - 14), (x1, y1 - 14), (x1, y1), (x0, y1)],
                       {"building": "school", "building:levels": "3", "amenity": "school", "name": "Sakuragaoka Elementary"})
                o.poly([(x0, y0), (x1, y0), (x1, y1 - 18), (x0, y1 - 18)], {"amenity": "school"})
                continue
            if what == "pitch":
                o.poly(ring, {"leisure": "pitch", "sport": "soccer"})
                continue
            if what == "park":
                o.poly(ring, {"leisure": "park", "name": "Sakura Koen"})
                for _ in range(14):
                    o.node(rng.uniform(x0 + 3, x1 - 3), rng.uniform(y0 + 3, y1 - 3), tags={"natural": "tree"})
                continue
            if what == "parking":
                o.poly(ring, {"amenity": "parking", "parking": "surface"})
                continue
            on_main = MAIN_Y in (by0, by1)
            if on_main:
                # shopping street: a row of narrow shops facing the main street
                # 商店街: 大通りに面した間口の狭い店の列
                yy = y0 if by0 == MAIN_Y else y1 - 12
                x = x0
                first = True
                while x + 7 <= x1:
                    w = min(rng.choice([7.0, 8.0, 9.0, 10.0]), x1 - x)
                    if first and bx0 == 60.0 and by0 == MAIN_Y:
                        house(x, yy, 14.0, 12.0, {"building": "retail", "building:levels": "1",
                                                   "shop": "convenience", "name": "Konbini"})
                        x += 15.5
                        first = False
                        continue
                    first = False
                    lv = rng.choice(["2", "2", "3", "3", "4"])
                    house(x, yy, w - 0.5, 12.0, {"building": "retail", "building:levels": lv, "shop": "yes"})
                    x += w
                # behind the shops: one mid-rise mansion / 店の裏に中層マンション
                ym = y0 + 16 if by0 == MAIN_Y else y0
                if y1 - 16 - ym > 10 and by0 == MAIN_Y:
                    house(x0 + 4, ym, min(30.0, x1 - x0 - 8), min(13.0, y1 - ym), {"building": "apartments", "building:levels": "6"})
                elif by1 == MAIN_Y and y1 - 16 - y0 > 10:
                    house(x0 + 4, y0, min(30.0, x1 - x0 - 8), min(13.0, y1 - 16 - y0), {"building": "apartments", "building:levels": "5"})
                continue
            # residential block: houses and apaato on a 11 m grid / 住宅街: 戸建てとアパート
            cy = y0
            while cy + 9 <= y1:
                cx = x0
                while cx + 9 <= x1:
                    r = rng.random()
                    if r < 0.22 and cx + 19 <= x1:
                        house(cx, cy, 18.0, 8.5, {"building": "apartments", "building:levels": "2"})
                        cx += 20.5
                    elif r < 0.30:
                        cx += 11.0                     # garden / small car park gap / 庭・駐車スペース
                    else:
                        house(cx + 0.5, cy + 0.5, rng.uniform(8.0, 9.5), rng.uniform(8.0, 9.5),
                              {"building": "house", "building:levels": "2"})
                        cx += 11.0
                cy += 11.0
    return o


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--seed", type=int, default=7)
    a = ap.parse_args()
    o = build(a.seed)
    o.write(a.out)
    print("wrote %s: %d nodes, %d ways" % (a.out, len(o.nodes), len(o.ways)))


if __name__ == "__main__":
    main()

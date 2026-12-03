"""Geometry of the MiraiMall road: one closed one-way loop round the mall block (pure Python).

Map frame = the Blender / OpenDRIVE frame: metres, x east, y north (CARLA flips y on import).
The reference line is the INNER kerb edge, driven counter-clockwise, so the mall is on the
LEFT of the traffic (keep-left: the LMH-3 hub parks against the kerb with its bay doors toward
the pavement). Lanes to the right (outside) of the reference: -1 driving, -2 driving, -3
shoulder. Left of it (+1): the pavement, 0.15 m above the road.

ミライモール周回道路の形（一方通行の 2 車線、反時計回り、左側がモール）。
"""
import math

XL, XR, YB, YT = -8.0, 104.0, -6.0, 64.0     # inner kerb edge (mall block x 0..96, y 0..56)
R = 8.0                                      # inner corner radius
LANE_W = (3.5, 3.5, 0.5)                     # -1, -2, -3 (shoulder)
ROAD_Z = -0.15                               # carriageway; pavement and mall floor at 0
SIDEWALK_W = 3.0
ZONE_X = (42.0, 54.0)                        # MINI POD ZONE on the south side, lane -1
HUB_PARK = (48.0, YB - LANE_W[0] / 2.0)      # lane -1 centre in front of the entrance

# the four roads: (start x, start y, heading deg, straight length); each straight is followed by a
# 90-degree left arc of radius R / 4 本の道路（直線 + 左 90 度の円弧）
ROADS = [
    (XL + R, YB, 0.0, (XR - R) - (XL + R)),
    (XR, YB + R, 90.0, (YT - R) - (YB + R)),
    (XR - R, YT, 180.0, (XR - R) - (XL + R)),
    (XL, YT - R, 270.0, (YT - R) - (YB + R)),
]
ARC = math.pi / 2.0 * R


def road_length(k):
    return ROADS[k][3] + ARC


def total_length():
    return sum(road_length(k) for k in range(4))


def ref_at(k, s):
    """Reference point (x, y, heading rad) at s along road k. / 基準線上の点"""
    x0, y0, h0, L = ROADS[k]
    h = math.radians(h0)
    if s <= L:
        return x0 + math.cos(h) * s, y0 + math.sin(h) * s, h
    a = (s - L) / R                                    # left arc: centre to the left
    xs, ys = x0 + math.cos(h) * L, y0 + math.sin(h) * L
    cx, cy = xs - math.sin(h) * R, ys + math.cos(h) * R
    return cx + math.sin(h + a) * R, cy - math.cos(h + a) * R, h + a


def loop_at(s):
    s %= total_length()
    for k in range(4):
        if s <= road_length(k):
            return ref_at(k, s)
        s -= road_length(k)
    return ref_at(3, road_length(3))


def sample(offset=0.0, step=1.0):
    """Closed polyline at ``offset`` m to the right of the reference (outside; negative = the
    pavement side), as [(x, y, heading rad)], without the closing duplicate. / 横にずらした周回線"""
    n = max(8, int(total_length() / step))
    out = []
    for i in range(n):
        x, y, h = loop_at(total_length() * i / n)
        out.append((x + math.sin(h) * offset, y - math.cos(h) * offset, h))
    return out

"""Write the MiraiMall road logic (OpenDRIVE 1.4) from ring.py.

  python3 maps/mall/make_xodr.py <out_dir>        -> <out_dir>/MiraiMall.xodr

Four roads (a straight and a 90-degree left arc each) linked end to start in a loop, no
junctions: lanes +1 sidewalk, -1 / -2 driving (one way, counter-clockwise), -3 shoulder.
ミライモールの道路ロジック（4 本の道路を輪につなぐ、交差点なし）。
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ring  # noqa: E402

NAME = "MiraiMall"


def lane(lid, typ, width, mark, change="none", link=True, height=None):
    ln = '        <lane id="%d" type="%s" level="false">\n' % (lid, typ)
    if link:
        ln += '          <link><predecessor id="%d"/><successor id="%d"/></link>\n' % (lid, lid)
    ln += '          <width sOffset="0" a="%.3f" b="0" c="0" d="0"/>\n' % width
    if mark:
        ln += ('          <roadMark sOffset="0" type="%s" weight="standard" color="white" width="0.12" '
               'laneChange="%s"/>\n' % (mark, change))
    if height:
        ln += '          <height sOffset="0" inner="%.2f" outer="%.2f"/>\n' % (height, height)
    return ln + "        </lane>\n"


def road(k):
    x0, y0, h0, L = ring.ROADS[k]
    h = math.radians(h0)
    xs, ys = x0 + math.cos(h) * L, y0 + math.sin(h) * L
    rid = k + 1
    pre, suc = (k - 1) % 4 + 1, (k + 1) % 4 + 1
    s = ('  <road name="Ring%d" length="%.4f" id="%d" junction="-1">\n' % (rid, ring.road_length(k), rid) +
         '    <link><predecessor elementType="road" elementId="%d" contactPoint="end"/>'
         '<successor elementType="road" elementId="%d" contactPoint="start"/></link>\n' % (pre, suc) +
         '    <type s="0" type="town"><speed max="30" unit="km/h"/></type>\n'
         '    <planView>\n'
         '      <geometry s="0" x="%.4f" y="%.4f" hdg="%.6f" length="%.4f"><line/></geometry>\n' % (x0, y0, h, L) +
         '      <geometry s="%.4f" x="%.4f" y="%.4f" hdg="%.6f" length="%.4f"><arc curvature="%.6f"/></geometry>\n'
         % (L, xs, ys, h, ring.ARC, 1.0 / ring.R) +
         '    </planView>\n'
         '    <elevationProfile><elevation s="0" a="%.3f" b="0" c="0" d="0"/></elevationProfile>\n' % ring.ROAD_Z +
         '    <lateralProfile/>\n'
         '    <lanes>\n      <laneSection s="0">\n'
         '        <left>\n' + lane(1, "sidewalk", ring.SIDEWALK_W, None, height=0.15) +
         '        </left>\n'
         '        <center>\n          <lane id="0" type="none" level="false">\n'
         '            <roadMark sOffset="0" type="solid" weight="standard" color="white" width="0.12" laneChange="none"/>\n'
         '          </lane>\n        </center>\n'
         '        <right>\n' +
         lane(-1, "driving", ring.LANE_W[0], "broken", "both") +
         lane(-2, "driving", ring.LANE_W[1], "solid", "none") +
         lane(-3, "shoulder", ring.LANE_W[2], None) +
         '        </right>\n      </laneSection>\n    </lanes>\n'
         '    <objects/>\n    <signals/>\n  </road>\n')
    return s


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "."
    os.makedirs(out, exist_ok=True)
    x = ('<?xml version="1.0" standalone="yes"?>\n<OpenDRIVE>\n'
         '  <header revMajor="1" revMinor="4" name="%s" version="1" north="%.1f" south="%.1f" east="%.1f" west="%.1f" '
         'vendor="hil_sim maps/mall"/>\n' % (NAME, ring.YT + 20, ring.YB - 20, ring.XR + 20, ring.XL - 20) +
         "".join(road(k) for k in range(4)) + "</OpenDRIVE>\n")
    path = os.path.join(out, NAME + ".xodr")
    open(path, "w").write(x)
    print("wrote %s: 4 roads, loop %.1f m" % (path, ring.total_length()))


if __name__ == "__main__":
    main()

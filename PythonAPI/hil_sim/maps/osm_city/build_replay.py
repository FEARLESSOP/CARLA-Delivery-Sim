"""Build replay in Blender's window, for screen recordings / timelapses.

  blender --python osm_city/build_replay.py -- build/<Name> [--speed 1.0] [--dist 0]

Loads a finished build's tiles (the same functions as live_preview.py, so it
shows exactly what goes into the FBX) and reveals them in build order while the
viewport camera orbits the map: ground, carriageway and kerbs, footways,
markings, then the buildings rise out of the ground, then trees, signals and
shop-front props. Afterwards the camera keeps orbiting and slowly comes lower.
The 3-D view is maximised with overlays off, so the recording is clean.
--speed scales the whole replay (2 = twice as fast); --dist overrides the
camera distance (0 = from the map's size). Esc in the window stops the orbit.

完成済みのビルドを Blender 画面で組み立て順に再生する（録画・タイムラプス用）。
地面→車道・縁石→歩道→区画線→建物（地面から伸びる）→樹木・信号・店先の小物の順に
表示し、その間カメラが町の周りを回る。
"""

import json
import math
import os
import sys
import time

import bpy
from mathutils import Euler

HERE = os.path.dirname(os.path.abspath(__file__))
_src = open(os.path.join(HERE, "blender_build.py")).read()
BB = {"__name__": "blender_build"}
exec(compile(_src.rsplit("\nmain()", 1)[0], "blender_build.py", "exec"), BB)

# build order: (label, name prefixes, grow from the ground?) / 組み立て順
PHASES = [
    ("ground", ("Road_Grass", "Terrain_Lots", "Terrain_Sites", "Terrain_Courts"), False),
    ("roads", ("Road_Road", "Road_Curb"), False),
    ("footways", ("Road_Sidewalk", "Terrain_Street"), False),
    ("markings", ("Road_Marking",), False),
    ("buildings", ("SM_Blocks",), True),
    ("trees", ("Terrain_Trees", "Terrain_CamphorLeaves", "Terrain_GinkgoLeaves", "Terrain_MapleLeaves",
               "Terrain_SakuraLeaves", "Terrain_ZelkovaLeaves"), True),
    ("signals and props", ("Terrain_JpHokousha", "Terrain_JpShopfront"), True),
]
FPS = 30.0


def args():
    a = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    out, speed, dist = None, 1.0, 0.0
    i = 0
    while i < len(a):
        if a[i] == "--speed":
            speed = float(a[i + 1]); i += 2
        elif a[i] == "--dist":
            dist = float(a[i + 1]); i += 2
        else:
            out = a[i]; i += 1
    return out, speed, dist


def load(out):
    man = json.load(open(os.path.join(out, "meshes", "manifest.json")))
    mats = {k: BB["material"](k, tuple(v) if isinstance(v, list) else v, os.path.join(out, "textures"), ue=False)
            for k, v in man["materials"].items()}
    smooth = {k for k, v in man["materials"].items() if v[4]}
    objs = []
    for o in man["objects"]:
        p = os.path.join(out, "meshes", o["name"] + ".npz")
        if os.path.exists(p):
            ob = BB["build_object"](o["name"], p, mats, smooth)
            ob.hide_viewport = True
            objs.append(ob)
    return objs


def order(objs):
    left = list(objs)
    steps = []
    for label, pre, grow in PHASES:
        got = [o for o in left if o.name.startswith(pre)]
        got.sort(key=lambda o: o.name)
        for o in got:
            steps.append((label, o, grow))
        left = [o for o in left if o not in got]
    for o in sorted(left, key=lambda o: o.name):
        steps.append(("other", o, True))
    return steps


def extent(objs):
    xs, ys = [], []
    for o in objs:
        for c in o.bound_box:
            xs.append(c[0]); ys.append(c[1])
    return (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, max(max(xs) - min(xs), max(ys) - min(ys))


def view3d():
    for area in bpy.context.screen.areas:
        if area.type == "VIEW_3D":
            return area
    return None


def setup(area):
    sp = area.spaces.active
    sp.clip_start, sp.clip_end = 0.5, 6000
    sp.shading.type = "MATERIAL"
    sp.overlay.show_overlays = False
    sp.show_gizmo = False
    region = next(r for r in area.regions if r.type == "WINDOW")
    with bpy.context.temp_override(area=area, region=region):
        try:
            bpy.ops.screen.screen_full_area(use_hide_panels=True)
        except RuntimeError:
            pass


def main():
    out, speed, dist = args()
    if not out:
        print(__doc__)
        return
    bpy.ops.wm.read_factory_settings(use_empty=True)
    objs = load(os.path.abspath(out))
    steps = order(objs)
    cx, cy, size = extent([o for o in objs if o.name.startswith(("Road_Road", "SM_Blocks"))] or objs)
    dist = dist or size * 1.05
    print("build_replay: %d tiles, map %.0f m, camera %.0f m" % (len(steps), size, dist))
    if bpy.app.background:
        return
    st = {"t0": None, "i": 0, "grow": [], "phase": None, "stop": False}
    step_s = 1.1 / speed            # one tile every ... s / 1 タイルごとの間隔
    grow_s = 2.0 / speed
    intro_s = 3.0 / speed

    def tick():
        area = view3d()
        if area is None:
            return 1.0 / FPS
        if st["t0"] is None:
            setup(area)
            st["t0"] = time.time()
            area = view3d()
        t = time.time() - st["t0"]
        # reveal / 表示
        while st["i"] < len(steps) and t >= intro_s + st["i"] * step_s:
            label, ob, grow = steps[st["i"]]
            if label != st["phase"]:
                st["phase"] = label
                print("build_replay: %s" % label)
            ob.hide_viewport = False
            if grow:
                ob.scale = (1.0, 1.0, 0.001)
                st["grow"].append((ob, time.time()))
            st["i"] += 1
        keep = []
        for ob, t1 in st["grow"]:
            u = min((time.time() - t1) / grow_s, 1.0)
            u = 1 - (1 - u) ** 3                       # ease out / 減速
            ob.scale = (1.0, 1.0, max(u, 0.001))
            if u < 1.0:
                keep.append((ob, t1))
        st["grow"] = keep
        # orbit / 周回
        r3 = area.spaces.active.region_3d
        done = st["i"] >= len(steps) and not st["grow"]
        if done and st.get("t_done") is None:
            st["t_done"] = t
        late = (t - st["t_done"]) if st.get("t_done") is not None else 0.0
        low = min(late / (25.0 / speed), 1.0)          # after the build: lower and closer / 完成後は低く近く
        pitch = math.radians(58 - 18 * low)
        yaw = math.radians(-30 + t * 6.0 * speed)      # 6 degrees per second / 毎秒 6 度
        r3.view_perspective = "PERSP"
        r3.view_location = (cx, cy, 0.0)
        r3.view_distance = dist * (1.0 - 0.35 * low)
        r3.view_rotation = Euler((pitch, 0.0, yaw), "XYZ").to_quaternion()
        return 1.0 / FPS

    bpy.app.timers.register(tick, first_interval=1.0, persistent=True)
    print("build_replay: replaying %s (%.0f s)" % (out, intro_s + len(steps) * step_s + grow_s))


main()

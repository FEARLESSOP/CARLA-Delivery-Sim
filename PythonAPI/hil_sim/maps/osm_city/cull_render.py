"""Previews with BACK-FACE CULLING, the way UE / CARLA draws the map (blender_build.py's Cycles
previews draw both sides of every face, so a face pointing the wrong way or a missing face does
not show there). Workbench engine, flat colours: flyover structure red, decks dark, grass green.

  blender -b -P osm_city/cull_render.py -- build/<Name> <out dir> name:x,y,z:tx,ty,tz ...
      (map frame, y north; lens 18 mm = CARLA's fov 90; 1600 x 900)

A CARLA view (spectator x, y, z, pitch, yaw) maps to x, -y, z and yaw -yaw (map guide ch. 53).
背面カリング付きのプレビュー（UE / CARLA と同じく裏面を描かない）。Cycles のプレビューでは
向きの間違った面や欠けた面が見えない。"""
import bpy, sys, os, json, math  # noqa: E401
from mathutils import Vector
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
src = open(os.path.join(HERE, "blender_build.py")).read().rsplit("\nmain()", 1)[0]
g = {"__name__": "bb", "__file__": os.path.join(HERE, "blender_build.py")}
exec(compile(src, "blender_build.py", "exec"), g)
a = sys.argv[sys.argv.index("--") + 1:]
out, dst, views = a[0], a[1], a[2:]
bpy.ops.wm.read_factory_settings(use_empty=True)
man = json.load(open(os.path.join(out, "meshes", "manifest.json")))
mats = {k: g["material"](k, v, os.path.join(out, "textures"), ue=False) for k, v in man["materials"].items()}
keep = ("Terrain_Flyover", "Road_RoadDeck", "Road_MarkingDeck", "Road_Road", "Road_Sidewalk", "Road_Grass", "Road_Curb")
for o in man["objects"]:
    if o["kind"] in keep:
        g["build_object"](o["name"], os.path.join(out, "meshes", o["name"] + ".npz"), mats, set())
sc = bpy.context.scene
sc.render.engine = "BLENDER_WORKBENCH"
sh = sc.display.shading
sh.show_backface_culling = True
sh.color_type = "OBJECT"
sh.light = "STUDIO"
sh.show_cavity = True
for ob in bpy.data.objects:
    k = ob.name
    ob.color = (0.85, 0.3, 0.3, 1) if "Flyover" in k else (0.3, 0.3, 0.35, 1) if "Deck" in k else \
        (0.5, 0.7, 0.4, 1) if "Grass" in k else (0.75, 0.75, 0.75, 1)
sc.render.resolution_x, sc.render.resolution_y = 1600, 900
os.makedirs(dst, exist_ok=True)
for v in views:
    n, p, t = v.split(":")
    p = [float(x) for x in p.split(",")]; t = [float(x) for x in t.split(",")]
    cam = bpy.data.cameras.new(n); cam.lens = 18; cam.clip_end = 3000
    co = bpy.data.objects.new(n, cam); sc.collection.objects.link(co)
    co.location = Vector(p); co.rotation_euler = (Vector(t) - Vector(p)).to_track_quat("-Z", "Y").to_euler()
    sc.camera = co; sc.render.filepath = os.path.join(dst, n + ".png")
    bpy.ops.render.render(write_still=True)

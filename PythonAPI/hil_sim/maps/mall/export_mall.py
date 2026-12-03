"""Export the Mirai Mall (~/MallModel) as the CARLA map MiraiMall: FBX, textures, lamp list, props.

  blender -b --python maps/mall/export_mall.py -- <out_dir> [--render]

Builds the mall with ~/MallModel/scripts/build_mall.py (LIFT_PROPS: the lift car and the landing
door leaves are left out and the shaft is open through the slabs: they move, as the props
MallLiftCar / MallLiftDoor), replaces the preview road with the CARLA ground made from ring.py
(the same geometry as the road logic), then for Unreal:

- every material becomes a texture (Unreal's FBX import takes textures only, never plain values:
  map guide ch. 2): flat colours, tiles with grout, speckled noise, from the material's own
  build parameters; UVs are box-projected in metres so a tile is its real size;
- object names give CARLA's semantic tags (Road_Road_, Road_Curb_, Road_Marking_, Road_Sidewalk_,
  Road_Grass_, Terrain_); the mall is SM_Mall_* ; glass keeps material names starting "glass"
  (ue_mall.py makes them translucent) and lamp materials "lamp_" (emissive);
- lamps.json: point lights for corridors, shops, lobby, atrium (CARLA frame, metres) for ue_mall.py;
- props/MallLiftCar.fbx (origin at the car floor centre) and props/MallLiftDoor.fbx (one leaf,
  origin at its bottom centre);
- mall_layout.json (the model's layout, Blender frame) for delivery/mall_site.py.
No name contains "sign" or "light" (the importer drops those).

ミライモールを CARLA マップとして書き出す（FBX・テクスチャ・照明一覧・エレベーターのプロップ）。
"""
import json
import math
import os
import shutil
import sys

import bpy
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.expanduser("~/MallModel/scripts"))
sys.path.insert(0, os.path.expanduser("~/ChangiAirport/scripts"))
import ring  # noqa: E402
import lib  # noqa: E402
import kit  # noqa: E402
import scene  # noqa: E402
from lib import MB  # noqa: E402
import build_mall as BM  # noqa: E402

NAME = "MiraiMall"
args = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
OUT = os.path.abspath(args[0] if args else os.path.join(HERE, "..", "build", NAME))
TEX = os.path.join(OUT, "textures")


def lin2srgb(c):
    c = np.clip(np.asarray(c, float), 0, 1)
    return np.where(c <= 0.0031308, c * 12.92, 1.055 * np.power(c, 1 / 2.4) - 0.055)


# ---------------------------------------------------------------- CARLA ground (from ring.py)
def ribbon(m, o0, o1, z, mat, step=1.0):
    a, b = ring.sample(o0, step), ring.sample(o1, step)
    n = len(a)
    for i in range(n):
        j = (i + 1) % n
        m.quad((a[i][0], a[i][1], z), (b[i][0], b[i][1], z), (b[j][0], b[j][1], z), (a[j][0], a[j][1], z), mat)


def dashes(m, off, w, z, mat, dash=3.0, gap=3.0, solid=False):
    pts = ring.sample(off, 0.5)
    L = ring.total_length()
    n = len(pts)
    ds = L / n
    for i in range(n):
        s = i * ds
        if not solid and (s % (dash + gap)) > dash:
            continue
        j = (i + 1) % n
        (x0, y0, h0), (x1, y1, h1) = pts[i], pts[j]
        nx0, ny0, nx1, ny1 = math.sin(h0) * w / 2, -math.cos(h0) * w / 2, math.sin(h1) * w / 2, -math.cos(h1) * w / 2
        m.quad((x0 - nx0, y0 - ny0, z), (x0 + nx0, y0 + ny0, z), (x1 + nx1, y1 + ny1, z), (x1 - nx1, y1 - ny1, z), mat)


def ground():
    c = bpy.data.collections.new("CARLA ground")
    bpy.context.scene.collection.children.link(c)
    road, curb, mark, side, grass, terr = MB(), MB(), MB(), MB(), MB(), MB(smooth=True)
    rz = ring.ROAD_Z
    ribbon(road, 0.0, sum(ring.LANE_W), rz, "asphalt")
    # kerb: face down to the road and a 0.2 m top strip on the pavement side / 縁石
    a = ring.sample(0.0, 1.0)
    b = ring.sample(-0.2, 1.0)
    n = len(a)
    for i in range(n):
        j = (i + 1) % n
        curb.quad((a[j][0], a[j][1], rz), (a[i][0], a[i][1], rz), (a[i][0], a[i][1], 0.0), (a[j][0], a[j][1], 0.0), "kerb_stone")
        curb.quad((a[i][0], a[i][1], 0.0), (b[i][0], b[i][1], 0.0), (b[j][0], b[j][1], 0.0), (a[j][0], a[j][1], 0.0), "kerb_stone")
    zm = rz + 0.006
    dashes(mark, 0.15, 0.12, zm, "line_w", solid=True)
    dashes(mark, ring.LANE_W[0], 0.12, zm, "line_w")
    dashes(mark, ring.LANE_W[0] + ring.LANE_W[1], 0.12, zm, "line_w", solid=True)
    # MINI POD ZONE box in lane -1 in front of the entrance / ミニポッドゾーン
    x0, x1 = ring.ZONE_X
    y0, y1 = ring.YB - 0.25, ring.YB - ring.LANE_W[0] + 0.25
    for (p, q) in (((x0, y0), (x1, y0)), ((x0, y1), (x1, y1)), ((x0, y0), (x0, y1)), ((x1, y0), (x1, y1))):
        mark.seg(p, q, rz, zm + 0.002, 0.15, "line_y")
    for k in range(int((x1 - x0) / 1.5)):
        xa = x0 + 0.75 + k * 1.5
        mark.seg((xa, y0 - 0.2), (xa + 0.9, y1 + 0.2), rz, zm + 0.001, 0.1, "line_y")
    # pavement: everything inside the kerb but the building / 歩道（建物以外）
    inner = [(p[0], p[1]) for p in ring.sample(-0.2, 1.0)]
    side.poly(inner, 0.0, "paving", holes=[[(0.2, 0.2), (95.8, 0.2), (95.8, 55.8), (0.2, 55.8)]])
    ribbon(grass, sum(ring.LANE_W), sum(ring.LANE_W) + 22.0, rz + 0.03, "grass", 2.0)
    terr.box(-200, -170, -1.0, 300, 240, rz - 0.05, "soil")
    trees = MB(smooth=True)
    for k, (x, y, h) in enumerate(ring.sample(sum(ring.LANE_W) + 6.0, 9.0)):
        trees.stamp(kit.tree(k % 7, 8.0), x, y, rz)
    for k, (x, y, h) in enumerate(ring.sample(-3.0, 12.0)):
        if y < 0.0 and 30.0 < x < 66.0:                 # keep the entrance and the pod zone clear / 入口前は空ける
            continue
        if -1.5 < x < 97.5 and -1.5 < y < 57.5:
            continue
        trees.stamp(kit.tree((k + 3) % 7, 6.5), x, y, 0.0)
    for nm, m in (("Road_Road_", road), ("Road_Curb_", curb), ("Road_Marking_", mark), ("Road_Sidewalk_", side),
                  ("Road_Grass_", grass), ("Terrain_Ground_", terr), ("Terrain_Trees_", trees)):
        m.build(nm + NAME, c)
    lib.text("MINI POD ZONE", 48.0, ring.YB - ring.LANE_W[0] / 2, zm + 0.003, 0.6, "line_y", c, 0.0, False)


# ---------------------------------------------------------------- textures from the material definitions
def defn(name):
    f = lib._DEFS.get(name)
    if f is None or not f.__closure__:
        return None, (), {}
    cells = dict(zip(f.__code__.co_freevars, (c.cell_contents for c in f.__closure__)))
    return getattr(cells.get("fn"), "__name__", ""), tuple(cells.get("a", ())), dict(cells.get("k", {}))


def save_png(name, rgb, alpha=None):
    h, w, _ = rgb.shape
    img = bpy.data.images.new(name, w, h, alpha=True)
    px = np.ones((h, w, 4), np.float32)
    px[..., :3] = lin2srgb(rgb)
    if alpha is not None:
        px[..., 3] = alpha
    img.pixels.foreach_set(px[::-1].ravel())
    img.filepath_raw = os.path.join(TEX, name + ".png")
    img.file_format = "PNG"
    img.save()
    return img


def texture_for(mat):
    """(image, metres per UV unit) for a material. / マテリアルのテクスチャと UV 尺度"""
    fn, a, k = defn(mat.name)
    rng = np.random.default_rng(abs(hash(mat.name)) % (1 << 32))
    if fn == "tile_mat":
        c1, c2 = np.array(a[0][:3]), np.array(a[1][:3])
        size = a[2] if len(a) > 2 else k.get("size", 1.2)
        grout = np.array((a[3] if len(a) > 3 else k.get("grout", (0.25, 0.25, 0.25)))[:3])
        gw = a[4] if len(a) > 4 else k.get("gw", 0.006)
        N = 128
        img = np.zeros((2 * N, 2 * N, 3))
        for i in range(2):
            for j in range(2):
                base = c1 if (i + j) % 2 == 0 else c2
                img[i * N:(i + 1) * N, j * N:(j + 1) * N] = base * rng.uniform(0.96, 1.04)
        img *= 1.0 + rng.normal(0, 0.015, img.shape[:2])[..., None]
        g = max(1, int(round(gw / size * N)))
        for t in (0, N):
            img[t:t + g, :] = grout
            img[:, t:t + g] = grout
        return save_png(mat.name, img), 2.0 * size
    if fn == "noise_mat":
        cols = [np.array(c[:3]) for c in a[0]]
        scale = a[1] if len(a) > 1 else k.get("scale", 1.0)
        N = 256
        noise = rng.random((N // 8, N // 8))
        noise = np.kron(noise, np.ones((8, 8)))
        noise = (noise + np.roll(noise, 4, 0) + np.roll(noise, 4, 1) + rng.random((N, N)) * 0.6) / 3.6
        idx = np.clip((noise * len(cols)).astype(int), 0, len(cols) - 1)
        img = np.stack(cols)[idx]
        return save_png(mat.name, img), max(0.5, 4.0 / max(scale, 0.1))
    if fn == "glass_mat":
        tint = np.array((a[0] if a else k.get("tint", (0.82, 0.92, 0.94)))[:3])
        return save_png(mat.name, np.ones((4, 4, 3)) * tint), 10.0
    col = np.array(mat.diffuse_color[:3])
    if fn == "solid_mat":
        col = np.array(a[0][:3])
        emit = a[3] if len(a) > 3 else k.get("emit", 0.0)
        if emit:
            ecol = a[4] if len(a) > 4 and a[4] else k.get("ecol") or a[0]
            col = np.clip(np.array(ecol[:3]) * 1.2, 0, 1)
    return save_png(mat.name, np.ones((4, 4, 3)) * col), 10.0


def ue_materials():
    """Each used material -> Principled BSDF + image texture (what Unreal's FBX import reads)."""
    os.makedirs(TEX, exist_ok=True)
    used = {s.material for ob in bpy.data.objects if ob.type == "MESH" for s in ob.material_slots if s.material}
    scales = {}
    for mat in used:
        img, sc = texture_for(mat)
        scales[mat.name] = sc
        mat.use_nodes = True
        nt = mat.node_tree
        nt.nodes.clear()
        out = nt.nodes.new("ShaderNodeOutputMaterial")
        b = nt.nodes.new("ShaderNodeBsdfPrincipled")
        t = nt.nodes.new("ShaderNodeTexImage")
        t.image = img
        nt.links.new(t.outputs["Color"], b.inputs["Base Color"])
        nt.links.new(b.outputs["BSDF"], out.inputs["Surface"])
    return scales


def box_uvs(ob, scales):
    """Box-projected UVs in metres / UV unit per material. / 箱投影の UV（メートル単位）"""
    me = ob.data
    if not me.polygons:
        return
    nl, npol = len(me.loops), len(me.polygons)
    co = np.empty(len(me.vertices) * 3)
    me.vertices.foreach_get("co", co)
    co = co.reshape(-1, 3) @ np.array(ob.matrix_world)[:3, :3].T + np.array(ob.matrix_world)[:3, 3]
    vi = np.empty(nl, np.int32)
    me.loops.foreach_get("vertex_index", vi)
    nor = np.empty(npol * 3)
    me.polygons.foreach_get("normal", nor)
    nor = np.abs(nor.reshape(-1, 3))
    ls = np.empty(npol, np.int32)
    lt = np.empty(npol, np.int32)
    mi = np.empty(npol, np.int32)
    me.polygons.foreach_get("loop_start", ls)
    me.polygons.foreach_get("loop_total", lt)
    me.polygons.foreach_get("material_index", mi)
    pol = np.repeat(np.arange(npol), lt)
    order = np.concatenate([np.arange(s, s + t) for s, t in zip(ls, lt)])
    loop_pol = np.empty(nl, np.int64)
    loop_pol[order] = pol
    ax = np.argmax(nor, axis=1)[loop_pol]
    p = co[vi]
    u = np.where(ax == 0, p[:, 1], p[:, 0])
    v = np.where(ax == 2, p[:, 1], p[:, 2])
    names = [s.material.name if s.material else "" for s in ob.material_slots]
    sc = np.array([scales.get(n, 10.0) for n in names] or [10.0])[np.clip(mi[loop_pol], 0, max(len(names) - 1, 0))]
    uv = me.uv_layers.new(name="UVMap") if not me.uv_layers else me.uv_layers[0]
    uv.data.foreach_set("uv", np.stack([u / sc, v / sc], 1).astype(np.float32).ravel())


# ---------------------------------------------------------------- texts -> meshes, names
def texts_to_meshes():
    dg = bpy.context.evaluated_depsgraph_get()
    fonts = [o for o in bpy.data.objects if o.type == "FONT"]
    made = []
    for o in fonts:
        ev = o.evaluated_get(dg)
        me = bpy.data.meshes.new_from_object(ev, preserve_all_data_layers=True, depsgraph=dg)
        me.transform(o.matrix_world)
        for i, s in enumerate(o.material_slots):
            if i >= len(me.materials):
                me.materials.append(s.material)
        n = bpy.data.objects.new("txt", me)
        o.users_collection[0].objects.link(n)
        made.append(n)
    for o in fonts:
        bpy.data.objects.remove(o, do_unlink=True)
    return made


def join(obs, name):
    obs = [o for o in obs if o.type == "MESH" and len(o.data.polygons)]
    if not obs:
        return None
    base = obs[0]
    if len(obs) > 1:
        with bpy.context.temp_override(active_object=base, selected_editable_objects=obs, selected_objects=obs):
            bpy.ops.object.join()
    base.name = base.data.name = name
    return base


def rename_all():
    """Mall_* -> SM_Mall_*, glass in its own SM_MallGlass_* objects, texts joined per collection."""
    for c in list(bpy.data.collections):
        txt = [o for o in c.objects if o.name.startswith("txt")]
        if txt:
            join(txt, "SM_MallTexts_" + c.name.replace(" ", "")[:24])
    for o in list(bpy.data.objects):
        if o.type != "MESH":
            continue
        if o.name.startswith("Mall_"):
            kind = "SM_MallGlass_" if o.name.endswith("_Glass") else "SM_"
            o.name = o.data.name = kind + o.name.replace("Mall_", "Mall", 1)


# ---------------------------------------------------------------- lamps (point lights for ue_mall.py)
def lamps():
    """Lights in the CARLA frame (x, -y, z) / 照明（CARLA 座標）。"""
    out = []
    def add(x, y, z, kind):
        out.append({"x": round(x, 2), "y": round(-y, 2), "z": round(z, 2), "kind": kind})
    for fl, z in enumerate(BM.FLOORS):
        zc = (BM.FLOORS[fl + 1] - BM.SL - 0.4) if fl < 2 else BM.ROOF - 0.7
        x0, y0, x1, y1 = BM.LANE_X[0], BM.LANE_Y[0], BM.LANE_X[1], BM.LANE_Y[1]
        for x in np.arange(x0, x1 + 0.1, 6.0):
            add(x, y0, zc, "corridor")
            add(x, y1, zc, "corridor")
        for y in np.arange(y0 + 6.0, y1 - 0.1, 6.0):
            add(x0, y, zc, "corridor")
            add(x1, y, zc, "corridor")
        add(BM.LIFT_DOOR[0], BM.LIFT_DOOR[1] + 1.5, z + 3.2, "lift")
    for s in BM.LAYOUT["shops"]:
        bx0, by0, bx1, by1 = s["bbox"]
        add((bx0 + bx1) / 2, (by0 + by1) / 2, s["z"] + BM.SHOP_H - 0.4, "shop")
        if abs(bx1 - bx0) * abs(by1 - by0) > 250:
            add((bx0 + bx1) / 2 + (bx1 - bx0) / 4, (by0 + by1) / 2, s["z"] + BM.SHOP_H - 0.4, "shop")
            add((bx0 + bx1) / 2 - (bx1 - bx0) / 4, (by0 + by1) / 2, s["z"] + BM.SHOP_H - 0.4, "shop")
    for (x, y) in ((40, 25), (56, 25), (40, 31), (56, 31)):
        add(x, y, 9.0, "atrium")
    add(48.0, 8.0, 4.2, "lobby")
    add(48.0, -2.2, 4.0, "canopy")
    return out


# ---------------------------------------------------------------- props: lift car, door leaf
def export_props(scales):
    pdir = os.path.join(OUT, "props")
    os.makedirs(pdir, exist_ok=True)
    x0, y0, x1, y1 = BM.LIFT
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    specs = {"MallLiftCar": lambda m: BM.lift_car(m, x0 - cx, y0 - cy, x1 - cx, y1 - cy, 0.0),
             "MallLiftDoor": lambda m: m.box(-0.3, -0.03, 0.0, 0.3, 0.03, 2.2, "lift_steel")}
    # in the main scene, only the prop selected: the FBX exporter uses the active view layer's
    # selection (a temporary scene exported the whole mall into each prop, 2026-12-03)
    # 書き出しは現在のビューレイヤーの選択を使う（別シーンでは全体が入った）
    c = bpy.data.collections.new("props")
    bpy.context.scene.collection.children.link(c)
    for name, fn in specs.items():
        m = MB()
        fn(m)
        ob = m.build(name, c)
        box_uvs(ob, scales)
        for o in bpy.context.scene.objects:
            o.select_set(o is ob)
        bpy.context.view_layer.objects.active = ob
        bpy.ops.export_scene.fbx(filepath=os.path.join(pdir, name + ".fbx"), use_selection=True,
                                 object_types={"MESH"}, apply_unit_scale=True, bake_space_transform=False,
                                 mesh_smooth_type="FACE", path_mode="COPY", embed_textures=True)
        n = len(ob.data.polygons)
        bpy.data.objects.remove(ob, do_unlink=True)
        print("wrote prop %s (%d faces)" % (name, n))
    bpy.data.collections.remove(c)


def main():
    os.makedirs(OUT, exist_ok=True)
    scene.reset()
    scene.world()
    BM.LIFT_PROPS = True
    BM.build()
    for c in list(bpy.data.collections):              # the preview road is replaced / プレビュー道路は置換
        if c.name.startswith("Mall Context"):
            for o in list(c.objects):
                bpy.data.objects.remove(o, do_unlink=True)
            bpy.data.collections.remove(c)
    ground()
    texts_to_meshes()
    rename_all()
    BM.sanitize()
    scales = ue_materials()
    for o in bpy.data.objects:
        if o.type == "MESH":
            box_uvs(o, scales)
    for o in bpy.data.objects:
        if o.type not in ("MESH",):
            bpy.data.objects.remove(o, do_unlink=True)
    bad = [o.name for o in bpy.data.objects if "sign" in o.name.lower() or "light" in o.name.lower()] + \
          [m.name for m in bpy.data.materials if "sign" in m.name.lower() or "light" in m.name.lower()]
    assert not bad, bad
    path = os.path.join(OUT, NAME + ".fbx")
    for o in bpy.context.scene.objects:
        o.select_set(o.type == "MESH")
    bpy.ops.export_scene.fbx(filepath=path, use_selection=True, object_types={"MESH"}, apply_unit_scale=True,
                             bake_space_transform=False, mesh_smooth_type="FACE", path_mode="COPY",
                             embed_textures=True)
    tris = sum(sum(len(p.vertices) - 2 for p in o.data.polygons) for o in bpy.context.scene.objects if o.type == "MESH")
    print("wrote %s: %d objects, %d triangles, %d MB" % (path, len([o for o in bpy.context.scene.objects
          if o.type == "MESH"]), tris, os.path.getsize(path) >> 20))
    L = lamps()
    json.dump(L, open(os.path.join(OUT, "lamps.json"), "w"), indent=1)
    json.dump(BM.LAYOUT, open(os.path.join(OUT, "mall_layout.json"), "w"), indent=1)
    json.dump({"name": NAME, "objects": sorted(o.name for o in bpy.context.scene.objects if o.type == "MESH")},
              open(os.path.join(OUT, "export_manifest.json"), "w"), indent=1)
    print("lamps", len(L), "shops", len(BM.LAYOUT["shops"]))
    export_props(scales)
    if "--blend" in args:
        bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT, NAME + "_export.blend"), compress=True)


main()

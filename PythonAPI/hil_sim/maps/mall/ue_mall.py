"""Unreal Editor steps for the MiraiMall map (PythonScript commandlet, run by import_mall.sh).

  MALL_STEP=materials MALL_PKG=Mall MALL_MAP=MiraiMall  UE4Editor <uproject> -run=pythonscript -script=ue_mall.py
  MALL_STEP=level     MALL_PKG=Mall MALL_MAP=MiraiMall MALL_LAMPS=<build>/lamps.json  ... (same)

materials: the FBX import gives every slot an opaque textured material. Slots whose material name
  contains "glass" get a translucent glass (shopfronts, balustrades, skylight, facade: blue tint),
  slots named lamp_* / led_* / screen_* an unlit emissive material, so the interior reads as lit.
level: CARLA lights a level with the sun and the sky only, so an enclosed mall is dark inside.
  One movable, shadowless point light per lamps.json entry (corridors, shops, lobby, atrium,
  canopy) is placed in the level and saved. Spawned with OpenDriveToMap's helper
  (EditorLevelLibrary.spawn_actor_* segfaults without a viewport: map guide ch. 24).
Log markers: "[ue_mall] materials done", "[ue_mall] N lamps placed".

ミライモールの UE 処理：ガラスを半透明に、照明面を発光に、通路・店舗に点光源を置く。
"""
import json
import os

import unreal

STEP = os.environ.get("MALL_STEP", "materials")
PKG = os.environ.get("MALL_PKG", "Mall")
NAME = os.environ.get("MALL_MAP", "MiraiMall")
MATDIR = "/Game/%s/Static/MallMaterials" % PKG

lib = unreal.EditorAssetLibrary
mel = unreal.MaterialEditingLibrary
tools = unreal.AssetToolsHelpers.get_asset_tools()

# candela and reach per lamp kind (tuned with live shots, guide: mall chapter) / 種類ごとの光度と到達距離
LAMP = {"corridor": (2200.0, 1500.0), "shop": (1600.0, 1100.0), "atrium": (6000.0, 2600.0),
        "lobby": (2500.0, 1400.0), "canopy": (1800.0, 1000.0), "lift": (1200.0, 700.0)}


def log(s):
    unreal.log_warning("[ue_mall] " + str(s))


def new_material(name):
    path = "%s/%s" % (MATDIR, name)
    if lib.does_asset_exist(path):
        lib.delete_asset(path)
    return tools.create_asset(name, MATDIR, unreal.Material, unreal.MaterialFactoryNew())


def const3(mat, rgb, x, y):
    e = mel.create_material_expression(mat, unreal.MaterialExpressionConstant3Vector, x, y)
    e.set_editor_property("constant", unreal.LinearColor(rgb[0], rgb[1], rgb[2], 1.0))
    return e


def const1(mat, v, x, y):
    e = mel.create_material_expression(mat, unreal.MaterialExpressionConstant, x, y)
    e.set_editor_property("r", v)
    return e


def glass(name, tint, opacity):
    m = new_material(name)
    m.set_editor_property("blend_mode", unreal.BlendMode.BLEND_TRANSLUCENT)
    m.set_editor_property("two_sided", True)
    m.set_editor_property("translucency_lighting_mode", unreal.TranslucencyLightingMode.TLM_SURFACE)
    mel.connect_material_property(const3(m, tint, -400, -200), "", unreal.MaterialProperty.MP_BASE_COLOR)
    mel.connect_material_property(const1(m, opacity, -400, 0), "", unreal.MaterialProperty.MP_OPACITY)
    mel.connect_material_property(const1(m, 0.04, -400, 100), "", unreal.MaterialProperty.MP_ROUGHNESS)
    mel.connect_material_property(const1(m, 1.0, -400, 200), "", unreal.MaterialProperty.MP_SPECULAR)
    mel.recompile_material(m)
    lib.save_loaded_asset(m)
    return m


def glow(name, rgb, strength):
    m = new_material(name)
    m.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_UNLIT)
    mel.connect_material_property(const3(m, [c * strength for c in rgb], -400, 0), "",
                                  unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    mel.recompile_material(m)
    lib.save_loaded_asset(m)
    return m


def materials():
    lib.make_directory(MATDIR)
    mats = {"glass": glass("M_MallGlass", (0.80, 0.90, 0.93), 0.18),
            "glass_blue": glass("M_MallGlassBlue", (0.35, 0.55, 0.70), 0.55),
            "glass_sky": glass("M_MallGlassSky", (0.85, 0.93, 1.0), 0.12),
            "lamp": glow("M_MallLampPanel", (1.0, 0.97, 0.92), 6.0),
            "lamp_warm": glow("M_MallLampWarm", (1.0, 0.78, 0.5), 5.0),
            "led": glow("M_MallLed", (0.15, 1.0, 0.45), 6.0),
            "screen": glow("M_MallScreen", (0.08, 0.35, 1.0), 3.0)}

    def pick(slot):
        s = slot.lower()
        if "glass" in s:
            return mats["glass_blue"] if "glass_blue" in s else mats["glass_sky"] if "glass_sky" in s else mats["glass"]
        if s.startswith("lamp_warm"):
            return mats["lamp_warm"]
        if s.startswith("lamp_"):
            return mats["lamp"]
        if s.startswith("led_"):
            return mats["led"]
        if s.startswith("screen_"):
            return mats["screen"]
        return None

    n_mesh = n_slot = 0
    for path in lib.list_assets("/Game/%s/Static" % PKG, recursive=True, include_folder=False):
        if "MallMaterials" in path:
            continue
        a = lib.load_asset(path)
        if not isinstance(a, unreal.StaticMesh):
            continue
        changed = False
        for i, sm in enumerate(a.get_editor_property("static_materials")):
            mi = sm.get_editor_property("material_interface")
            names = [str(sm.get_editor_property("material_slot_name")), mi.get_name() if mi else ""]
            new = next((pick(n) for n in names if pick(n) is not None), None)
            if new is not None:
                a.set_material(i, new)
                n_slot += 1
                changed = True
        if changed:
            lib.save_loaded_asset(a, only_if_is_dirty=False)
            n_mesh += 1
    log("materials done: %d slots on %d meshes (glass translucent, lamps emissive)" % (n_slot, n_mesh))


def level():
    lamps = json.load(open(os.environ["MALL_LAMPS"]))
    lvl = "/Game/%s/Maps/%s/%s" % (PKG, NAME, NAME)
    if not unreal.EditorLoadingAndSavingUtils.load_map(lvl):
        raise RuntimeError("cannot load " + lvl)
    for a in unreal.EditorLevelLibrary.get_all_level_actors():
        if a.get_actor_label().startswith("MallLamp_"):
            unreal.EditorLevelLibrary.destroy_actor(a)
    placed = 0
    cls = unreal.PointLight.static_class()
    for k, L in enumerate(lamps):
        cd, reach = LAMP.get(L.get("kind"), LAMP["corridor"])
        tf = unreal.Transform(unreal.Vector(L["x"] * 100.0, L["y"] * 100.0, L["z"] * 100.0),
                              unreal.Rotator(0, 0, 0), unreal.Vector(1, 1, 1))
        a = unreal.OpenDriveToMap.spawn_actor_with_check_no_collisions(cls, tf)
        if a is None:
            continue
        a.set_actor_label("MallLamp_%03d" % k)
        c = a.get_component_by_class(unreal.PointLightComponent)
        c.set_editor_property("mobility", unreal.ComponentMobility.MOVABLE)
        c.set_editor_property("intensity_units", unreal.LightUnits.CANDELAS)
        c.set_editor_property("intensity", cd)
        c.set_editor_property("attenuation_radius", reach)
        c.set_editor_property("source_radius", 25.0)
        c.set_editor_property("cast_shadows", False)
        c.set_editor_property("light_color", unreal.Color(r=255, g=244, b=228, a=255))
        placed += 1
    if not unreal.EditorLevelLibrary.save_current_level():
        raise RuntimeError("level save failed")
    log("%d of %d lamps placed" % (placed, len(lamps)))


if STEP == "materials":
    materials()
elif STEP == "level":
    level()
else:
    raise SystemExit("MALL_STEP must be materials or level")

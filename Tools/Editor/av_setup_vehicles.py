# Copyright AetherVoxel. All rights reserved.
"""
av_setup_vehicles.py - builds the shared hard-surface materials of the vehicles.

Run inside the Unreal Editor (Python Editor Script Plugin enabled):
    py "D:/AetherVoxel/Tools/Editor/av_setup_vehicles.py"
or headless:
    UnrealEditor-Cmd.exe AetherVoxel.uproject -ExecutePythonScript="Tools/Editor/av_setup_vehicles.py" -unattended -nosplash

Creates or rebuilds, under /Game/AVFlight/Vehicles:
  M_AVVehicleSurface  every opaque part: paint with livery, panel joints, flush rivets and hatches,
                      bare and anodised metal, chrome, rubber, crackle paint, leather, webbing,
                      carbon, tempered exhaust steel, lenses. The mesh's vertex colour B says which.
  M_AVVehicleGlass    canopy: tinted acrylic with scratches, frost ferns, dust, snow, running rain
  M_AVVehicleProp     the turning propeller's blur

The shading code is Tools/Editor/av_vehicle_hlsl.py (no textures: every pattern has a true size).
Contract with AAVAircraft (names must match; C++ sets them on one dynamic instance per aircraft):
  Vectors  PaintA, PaintB, PaintC (livery), DustColor, LocalUp (world direction away from the planet)
  Scalars  Wear, Dirt, Soot, Frost, Snow, Dust, Wetness, Damage 0..1, SkinHeat 0..1.5,
           NavLight, Beacon, LandingLight 0/1; glass also Airspeed (m/s); propeller Blur 0..1
Without these assets the aircraft falls back to plain tinted materials.
"""

import importlib
import os
import sys

import unreal

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import av_vehicle_hlsl as H  # noqa: E402

importlib.reload(H)  # the editor keeps modules between runs

MAT_DIR = "/Game/AVFlight/Vehicles"
MEL = unreal.MaterialEditingLibrary
EAL = unreal.EditorAssetLibrary
TOOLS = unreal.AssetToolsHelpers.get_asset_tools()
MP = unreal.MaterialProperty
WIDTH = {1: unreal.CustomMaterialOutputType.CMOT_FLOAT1, 3: unreal.CustomMaterialOutputType.CMOT_FLOAT3}

# A pixel's size per metre of distance: 2 tan(fov / 2) / width at 85 degrees, 1920 wide, with
# some margin for upscaling from a lower render resolution.
PIXEL_PER_METRE = 0.0011

DEFAULTS = {
    "Wear": 0.45, "Dirt": 0.35, "Soot": 0.3, "Frost": 0.0, "Snow": 0.0, "Dust": 0.0, "Wetness": 0.0, "Damage": 0.0,
    "SkinHeat": 0.0, "NavLight": 0.0, "Beacon": 0.0, "LandingLight": 0.0, "Airspeed": 0.0, "Blur": 0.0,
}
VECTORS = {"PaintA": (0.78, 0.77, 0.73), "PaintB": (0.78, 0.20, 0.022), "PaintC": (0.045, 0.052, 0.062), "DustColor": (0.42, 0.29, 0.17)}


def log(msg):
    unreal.log("[AetherVoxel] " + msg)


def warn(msg):
    unreal.log_warning("[AetherVoxel] " + msg)


def try_set(obj, prop, value):
    try:
        obj.set_editor_property(prop, value)
        return True
    except Exception as e:
        warn("could not set %s.%s (%s)" % (obj.get_name(), prop, e))
        return False


def fresh_material(name):
    if not EAL.does_directory_exist(MAT_DIR):
        EAL.make_directory(MAT_DIR)
    path = MAT_DIR + "/" + name
    if EAL.does_asset_exist(path) and not EAL.delete_asset(path):
        warn("could not delete %s; clearing it in place" % path)
        mat = EAL.load_asset(path)
        MEL.delete_all_material_expressions(mat)
        return mat
    return TOOLS.create_asset(name, MAT_DIR, unreal.Material, unreal.MaterialFactoryNew())


def node(mat, cls, x, y, **props):
    e = MEL.create_material_expression(mat, cls, x, y)
    for k, v in props.items():
        e.set_editor_property(k, v)
    return e


def link(src, src_out, dst, dst_in):
    if not MEL.connect_material_expressions(src, src_out, dst, dst_in):
        warn("could not connect %s.%s -> %s.%s" % (src.get_name(), src_out, dst.get_name(), dst_in))


def to_prop(src, src_out, prop):
    if not MEL.connect_material_property(src, src_out, prop):
        warn("could not connect %s.%s -> %s" % (src.get_name(), src_out, prop))


def custom(mat, desc, code, inputs, outputs):
    c = node(mat, unreal.MaterialExpressionCustom, -700, 0)
    c.set_editor_property("description", desc)
    c.set_editor_property("code", code)
    c.set_editor_property("output_type", WIDTH[3])
    ins = []
    for n in inputs:
        ci = unreal.CustomInput()
        ci.set_editor_property("input_name", n)
        ins.append(ci)
    c.set_editor_property("inputs", ins)
    outs = []
    for n, w in outputs:
        co = unreal.CustomOutput()
        co.set_editor_property("output_name", n)
        co.set_editor_property("output_type", WIDTH[w])
        outs.append(co)
    c.set_editor_property("additional_outputs", outs)
    return c


def feed(mat, c, inputs):
    """Create the node behind each declared input and connect it."""
    y = -700
    for n in inputs:
        y += 90
        if n == "UV0" or n == "UV1":
            e = node(mat, unreal.MaterialExpressionTextureCoordinate, -1500, y, coordinate_index=int(n[2]))
        elif n == "VC":
            e = node(mat, unreal.MaterialExpressionVertexColor, -1500, y)
        elif n == "PixelM":
            d = node(mat, unreal.MaterialExpressionPixelDepth, -1700, y)
            e = node(mat, unreal.MaterialExpressionMultiply, -1500, y, const_b=0.01 * PIXEL_PER_METRE)  # depth is in cm
            link(d, "", e, "A")
        elif n == "UpDot":
            up = node(mat, unreal.MaterialExpressionVectorParameter, -1700, y, parameter_name="LocalUp",
                      default_value=unreal.LinearColor(0.0, 0.0, 1.0, 0.0))
            nrm = node(mat, unreal.MaterialExpressionVertexNormalWS, -1700, y + 40)
            e = node(mat, unreal.MaterialExpressionDotProduct, -1500, y)
            link(nrm, "", e, "A")
            link(up, "", e, "B")
        elif n == "Fres":
            # Feed the vertex normal: left empty, Fresnel reads PixelNormalWS, which is invalid
            # when the same Custom node also drives the Normal output (glass failed to compile).
            nrm = node(mat, unreal.MaterialExpressionVertexNormalWS, -1700, y)
            e = node(mat, unreal.MaterialExpressionFresnel, -1500, y)
            link(nrm, "", e, "Normal")
        elif n == "TimeS":
            e = node(mat, unreal.MaterialExpressionTime, -1500, y)
        elif n in VECTORS:
            r, g, b = VECTORS[n]
            e = node(mat, unreal.MaterialExpressionVectorParameter, -1500, y, parameter_name=n, default_value=unreal.LinearColor(r, g, b, 1.0))
        else:
            e = node(mat, unreal.MaterialExpressionScalarParameter, -1500, y, parameter_name=n, default_value=DEFAULTS[n])
        link(e, "", c, n)


def finish(mat):
    MEL.layout_material_expressions(mat)
    if mat.get_editor_property("blend_mode") in (unreal.BlendMode.BLEND_OPAQUE, unreal.BlendMode.BLEND_MASKED):
        MEL.set_material_usage(mat, unreal.MaterialUsage.MATUSAGE_NANITE)  # baked parts (av_setup_nanite_vehicles.py)
    MEL.recompile_material(mat)
    EAL.save_loaded_asset(mat)
    log("saved " + mat.get_path_name())


def translucent(mat):
    mat.set_editor_property("blend_mode", unreal.BlendMode.BLEND_TRANSLUCENT)
    if not try_set(mat, "translucency_lighting_mode", unreal.TranslucencyLightingMode.TLM_SURFACE_PER_PIXEL_LIGHTING):
        try_set(mat, "translucency_lighting_mode", unreal.TranslucencyLightingMode.TLM_SURFACE)


def build_surface():
    mat = fresh_material("M_AVVehicleSurface")
    c = custom(mat, "AV vehicle surface", H.SURFACE_CODE, H.SURFACE_INPUTS, H.SURFACE_OUTPUTS)
    feed(mat, c, H.SURFACE_INPUTS)
    to_prop(c, "", MP.MP_BASE_COLOR)
    for out, prop in (("Metallic", MP.MP_METALLIC), ("Roughness", MP.MP_ROUGHNESS), ("NormalTS", MP.MP_NORMAL),
                      ("Emissive", MP.MP_EMISSIVE_COLOR), ("AO", MP.MP_AMBIENT_OCCLUSION), ("Specular", MP.MP_SPECULAR)):
        to_prop(c, out, prop)
    finish(mat)


def build_glass():
    mat = fresh_material("M_AVVehicleGlass")
    translucent(mat)
    try_set(mat, "two_sided", False)  # one-sided: clear from the pilot's seat
    c = custom(mat, "AV vehicle glass", H.GLASS_CODE, H.GLASS_INPUTS, H.GLASS_OUTPUTS)
    feed(mat, c, H.GLASS_INPUTS)
    to_prop(c, "", MP.MP_BASE_COLOR)
    for out, prop in (("Opacity", MP.MP_OPACITY), ("Roughness", MP.MP_ROUGHNESS), ("NormalTS", MP.MP_NORMAL)):
        to_prop(c, out, prop)
    spec = node(mat, unreal.MaterialExpressionConstant, -300, 300, r=0.9)
    to_prop(spec, "", MP.MP_SPECULAR)
    finish(mat)


def build_prop():
    mat = fresh_material("M_AVVehicleProp")
    translucent(mat)
    c = custom(mat, "AV propeller blur", H.PROP_CODE, H.PROP_INPUTS, H.PROP_OUTPUTS)
    feed(mat, c, H.PROP_INPUTS)
    to_prop(c, "", MP.MP_BASE_COLOR)
    to_prop(c, "Opacity", MP.MP_OPACITY)
    rough = node(mat, unreal.MaterialExpressionConstant, -300, 300, r=0.5)
    to_prop(rough, "", MP.MP_ROUGHNESS)
    finish(mat)


def main():
    build_surface()
    build_glass()
    build_prop()
    log("vehicle materials done")


main()

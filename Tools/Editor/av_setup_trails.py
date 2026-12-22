# Copyright AetherVoxel. All rights reserved.
"""
av_setup_trails.py - assets for footprints, tracks and trampled grass (UAVSurfaceTrailSubsystem).

Run inside the Unreal Editor (Python Editor Script Plugin enabled), BEFORE av_setup_environment.py:
    py "D:/AetherVoxel/Tools/Editor/av_setup_trails.py"
    py "D:/AetherVoxel/Tools/Editor/av_setup_environment.py"   (terrain + placeholder plants pick the trails up)

Creates or updates, under /Game/AVRender/Trails:
  RT_AVTrail0..2           cascade render targets (1024^2 RGBA32f, nearest, wrap)
  MF_AVGrassInteraction    add its WPO output to any grass / plant material's World Position Offset
  MF_AVTrailSample         trail depth at a pixel, for other surface materials
and adds the Trail* parameters to MPC_AVSky. See av_trails.py for what each one carries.

Hooking third-party grass (e.g. Fab / Megascans foliage on Kanpeki): open its master material,
add a MaterialFunctionCall to MF_AVGrassInteraction, and Add its WPO output to the material's
existing World Position Offset (or connect it alone if there is none). Make sure the material has
"Used with Instanced Static Meshes" (and Nanite, if the mesh is Nanite). Optional: multiply the
base colour by lerp(1, 0.8, Flatten) so trampled blades read darker.
"""

import os
import sys

import unreal

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import av_mpc  # noqa: E402
import av_trails  # noqa: E402

MEL = unreal.MaterialEditingLibrary
EAL = unreal.EditorAssetLibrary
TOOLS = unreal.AssetToolsHelpers.get_asset_tools()
F1, F3 = unreal.CustomMaterialOutputType.CMOT_FLOAT1, unreal.CustomMaterialOutputType.CMOT_FLOAT3


def fn_node(func, cls, x, y, **props):
    e = MEL.create_material_expression_in_function(func, cls, x, y)
    for k, v in props.items():
        e.set_editor_property(k, v)
    return e


def link(src, src_out, dst, dst_in):
    if not MEL.connect_material_expressions(src, src_out, dst, dst_in):
        av_trails.warn("could not connect %s.%s -> %s.%s" % (src.get_name(), src_out, dst.get_name(), dst_in))


def custom_node(func, x, y, desc, code, inputs, out_type, extra_outputs=()):
    c = fn_node(func, unreal.MaterialExpressionCustom, x, y)
    c.set_editor_property("description", desc)
    c.set_editor_property("code", code)
    c.set_editor_property("output_type", out_type)
    ins = []
    for n in inputs:
        ci = unreal.CustomInput()
        ci.set_editor_property("input_name", n)
        ins.append(ci)
    c.set_editor_property("inputs", ins)
    outs = []
    for n, t in extra_outputs:
        co = unreal.CustomOutput()
        co.set_editor_property("output_name", n)
        co.set_editor_property("output_type", t)
        outs.append(co)
    c.set_editor_property("additional_outputs", outs)
    return c


def fresh_function(name, desc):
    path = av_trails.TRAIL_DIR + "/" + name
    if EAL.does_asset_exist(path):
        EAL.delete_asset(path)
    f = TOOLS.create_asset(name, av_trails.TRAIL_DIR, unreal.MaterialFunction, unreal.MaterialFunctionFactoryNew())
    f.set_editor_property("description", desc)
    f.set_editor_property("expose_to_library", True)
    return f


def mpc_inputs(func, mpc, node, pairs, x, y):
    for i, (pin, param) in enumerate(pairs):
        e = fn_node(func, unreal.MaterialExpressionCollectionParameter, x, y + 70 * i)
        e.set_editor_property("collection", mpc)
        e.set_editor_property("parameter_name", param)
        link(e, "", node, pin)


def texture_inputs(func, targets, node, pins, x, y):
    for i, pin in enumerate(pins):
        t = fn_node(func, unreal.MaterialExpressionTextureObject, x, y + 120 * i, texture=targets[i])
        link(t, "", node, pin)


def output(func, src, src_out, name, x, y, desc=""):
    o = fn_node(func, unreal.MaterialExpressionFunctionOutput, x, y)
    o.set_editor_property("output_name", name)
    if desc:
        o.set_editor_property("description", desc)
    link(src, src_out, o, "")
    return o


def world_position(func, x, y):
    wp = fn_node(func, unreal.MaterialExpressionWorldPosition, x, y)
    try:
        # The rest pose: WPO from other nodes must not feed back into the bend.
        wp.set_editor_property("world_position_shader_offset",
                               unreal.WorldPositionIncludedOffsets.WPT_EXCLUDE_ALL_SHADER_OFFSETS)
    except Exception as e:
        av_trails.warn("WorldPosition offsets option unavailable (%s)" % e)
    return wp


def build_grass_function(targets, mpc):
    f = fresh_function("MF_AVGrassInteraction",
                       "AetherVoxel: trampled grass (trail map), parting around bodies, downwash / prop wash. "
                       "Add WPO to the material's World Position Offset.")
    inputs = ["WP", "Pivot", "Bounds", "Centre", "T"] + [p for p, _ in av_trails.GRASS_MPC_INPUTS] + ["T0", "T1"]
    c = custom_node(f, -400, 0, "AV grass interaction", av_trails.GRASS_HLSL, inputs, F3, [("Flatten", F1)])
    link(world_position(f, -1000, -300), "", c, "WP")
    link(fn_node(f, unreal.MaterialExpressionObjectPositionWS, -1000, -200), "", c, "Pivot")
    try:
        bounds = fn_node(f, unreal.MaterialExpressionObjectBounds, -1000, -100)
    except Exception:
        bounds = fn_node(f, unreal.MaterialExpressionConstant3Vector, -1000, -100, constant=unreal.LinearColor(60.0, 60.0, 60.0, 0.0))
    link(bounds, "", c, "Bounds")
    centre = fn_node(f, unreal.MaterialExpressionCollectionParameter, -1000, 0)
    centre.set_editor_property("collection", mpc)
    centre.set_editor_property("parameter_name", "PlanetCentre")
    link(centre, "", c, "Centre")
    link(fn_node(f, unreal.MaterialExpressionTime, -1000, 80), "", c, "T")
    mpc_inputs(f, mpc, c, av_trails.GRASS_MPC_INPUTS, -1300, 0)
    texture_inputs(f, targets[:2], c, ["T0", "T1"], -1000, 900)
    output(f, c, "", "WPO", 0, 0, "World position offset (cm): add to the material's own WPO")
    output(f, c, "Flatten", "Flatten", 0, 150, "0..1 how trampled this plant is")
    MEL.layout_material_function_expressions(f)
    MEL.update_material_function(f)
    EAL.save_loaded_asset(f)
    av_trails.log("saved " + f.get_path_name())


def build_sample_function(targets, mpc):
    f = fresh_function("MF_AVTrailSample",
                       "AetherVoxel: footprint/track depth at this pixel (Snow, Sand in metres, before the surface's own depth), "
                       "grass Flatten and track Heading.")
    inputs = ["WP"] + [p for p, _ in av_trails.TRAIL_MPC_INPUTS] + ["T0", "T1", "T2"]
    c = custom_node(f, -400, 0, "AV trail sample", av_trails.SAMPLE_HLSL, inputs, F1,
                    [("Sand", F1), ("Flatten", F1), ("Heading", F1)])
    link(fn_node(f, unreal.MaterialExpressionWorldPosition, -1000, -200), "", c, "WP")
    mpc_inputs(f, mpc, c, av_trails.TRAIL_MPC_INPUTS, -1300, 0)
    texture_inputs(f, targets, c, ["T0", "T1", "T2"], -1000, 700)
    output(f, c, "", "Snow", 0, 0, "metres of snow pressed down here")
    output(f, c, "Sand", "Sand", 0, 120, "metres of sand / soil pressed down here")
    output(f, c, "Flatten", "Flatten", 0, 240)
    output(f, c, "Heading", "Heading", 0, 360, "radians in the trail plane")
    MEL.layout_material_function_expressions(f)
    MEL.update_material_function(f)
    EAL.save_loaded_asset(f)
    av_trails.log("saved " + f.get_path_name())


def main():
    mpc = av_mpc.ensure_sky_mpc()
    targets = av_trails.ensure_targets()
    build_grass_function(targets, mpc)
    build_sample_function(targets, mpc)
    av_trails.log("trail assets ready. Run Tools/Editor/av_setup_environment.py next (terrain + placeholder plants).")


main()

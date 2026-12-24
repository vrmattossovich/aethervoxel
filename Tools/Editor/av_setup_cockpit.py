# Copyright AetherVoxel. All rights reserved.
"""
av_setup_cockpit.py - bakes the small cockpit parts (lever tips, display frames, keys, knobs).

Run inside the Unreal Editor, and again whenever Pure/AVCockpitParts.h changes:
    py "D:/AetherVoxel/Tools/Editor/av_setup_cockpit.py"

Creates, under /Game/AVCore/Cockpit:
  M_AVCockpitPart    satin plastic; vector parameter Color. Vertex red paints a knob's pointer white,
                     vertex green wears the edges: slightly lighter and smoother.
  SM_AVCockpit_*     one Nanite mesh per part, 1 m across: components scale it to its size.
Without them the cockpits keep Unreal's plain cubes and cylinders.
"""

import unreal

FOLDER = "/Game/AVCore/Cockpit"
MATERIAL = "M_AVCockpitPart"
EAL = unreal.EditorAssetLibrary
MEL = unreal.MaterialEditingLibrary
MP = unreal.MaterialProperty


def material():
    path = FOLDER + "/" + MATERIAL
    if EAL.does_asset_exist(path):
        mat = EAL.load_asset(path)
        MEL.delete_all_material_expressions(mat)
    else:
        mat = unreal.AssetToolsHelpers.get_asset_tools().create_asset(MATERIAL, FOLDER, unreal.Material, unreal.MaterialFactoryNew())

    def node(cls, x, y, **props):
        e = MEL.create_material_expression(mat, cls, x, y)
        for k, v in props.items():
            e.set_editor_property(k, v)
        return e

    def link(src, out, dst, pin):
        if not MEL.connect_material_expressions(src, out, dst, pin):
            unreal.log_warning("[AetherVoxel] could not connect %s to %s" % (src.get_name(), pin))

    def lerp(a, b, alpha_out, x, y):
        e = node(unreal.MaterialExpressionLinearInterpolate, x, y)
        link(a, "", e, "A")
        link(b, "", e, "B")
        link(vc, alpha_out, e, "Alpha")
        return e

    vc = node(unreal.MaterialExpressionVertexColor, -900, 300)
    colour = node(unreal.MaterialExpressionVectorParameter, -900, 0, parameter_name="Color", default_value=unreal.LinearColor(0.05, 0.052, 0.058, 1.0))
    rgb = node(unreal.MaterialExpressionComponentMask, -700, 0, r=True, g=True, b=True, a=False)
    link(colour, "", rgb, "")
    worn = node(unreal.MaterialExpressionMultiply, -500, 100, const_b=1.5)
    link(rgb, "", worn, "A")
    white = node(unreal.MaterialExpressionConstant3Vector, -500, 200, constant=unreal.LinearColor(0.72, 0.72, 0.68, 1.0))
    base = lerp(lerp(rgb, worn, "G", -300, 0), white, "R", -100, 0)
    rough = lerp(node(unreal.MaterialExpressionConstant, -500, 400, r=0.52), node(unreal.MaterialExpressionConstant, -500, 450, r=0.36), "G", -300, 400)
    if not (MEL.connect_material_property(base, "", MP.MP_BASE_COLOR) and MEL.connect_material_property(rough, "", MP.MP_ROUGHNESS)):
        unreal.log_warning("[AetherVoxel] could not connect %s's outputs" % MATERIAL)
    MEL.set_material_usage(mat, unreal.MaterialUsage.MATUSAGE_NANITE)
    MEL.recompile_material(mat)
    EAL.save_loaded_asset(mat)


def main():
    if not hasattr(unreal, "AVCockpitPartLibrary"):
        unreal.log_error("[AetherVoxel] AVCockpitPartLibrary is missing: build the C++ first.")
        return
    if not EAL.does_directory_exist(FOLDER):
        EAL.make_directory(FOLDER)
    material()
    meshes = unreal.AVCockpitPartLibrary.bake_all()
    for mesh in meshes:
        EAL.save_loaded_asset(mesh)
    unreal.log("[AetherVoxel] %d cockpit parts baked" % len(meshes))


main()

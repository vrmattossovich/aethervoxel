# Copyright AetherVoxel. All rights reserved.
"""
av_setup_plants.py - generated trees, shrubs, grasses, fungi, cacti, rocks and crystals.

Run inside the Unreal Editor, after av_setup_trails.py and av_setup_environment.py (it uses the baked
ground textures):
    py "D:/AetherVoxel/Tools/Editor/av_setup_plants.py"
    options: --only=Birch,Spruce   bake just these     --force   bake again even if current
             --materials           materials only
             --no-voxels           trees stay leaves at any distance (about 7 ms slower at the forest spawn)

Creates, under /Game/AVRender (nothing third-party, nothing kept in git):
  Materials/M_AVPlantWood    bark, twigs, spines; sways in the wind
  Materials/M_AVPlantLeaf    leaves, blades, petals, skin: two-sided, light shines through; sways
  Materials/M_AVPlantWoodLow, M_AVPlantLeafLow, M_AVPlantLeafGrass   the same for shrubs and for grass (see REACH)
  Materials/M_AVPlantStone   boulders and crystals: the Wood shader without motion
  Vegetation/Generated/SM_AVPlant_<Species>_<form>   Nanite meshes (UAVPlantBaker)

UAVVegetationSubsystem draws them for every species of that name with no scan bound to it.
Meshes are saved one by one: if the editor stops half way, run the script again and it carries on.
"""

import os
import sys

import unreal

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)
import av_mpc  # noqa: E402
import av_plant_hlsl  # noqa: E402
import av_trails  # noqa: E402
import av_usage  # noqa: E402

MAT_DIR = "/Game/AVRender/Materials"
MESH_DIR = "/Game/AVRender/Vegetation/Generated"
GROUND_ARRAYS = ("/Game/AVRender/Textures/TA_AVGround_ColourHeight", "/Game/AVRender/Textures/TA_AVGround_NormalRoughAo")
TAG = "AVPlant"
MEL = unreal.MaterialEditingLibrary
EAL = unreal.EditorAssetLibrary
TOOLS = unreal.AssetToolsHelpers.get_asset_tools()

# The furthest wind and feet may move a vertex, cm. Nanite grows every cluster's bounds by this, and with them
# the shadow map pages it is drawn into: one 2.5 m for all plants made shrub leaves touch hundreds of pages.
REACH = {"": 120.0, "Low": 50.0, "Grass": 200.0}  # trees and shrubs cast shadows; grass casts none and lies flat underfoot
TREES = ("Broadleaf Tree", "Lone Oak", "Canopy Giant", "Birch", "Willow", "Olive Tree", "Acacia", "Swamp Cypress", "Conifer", "Spruce",
         "Palm", "Beach Palm", "Date Palm", "Balloon Tree", "Saguaro")
GRASS = ("Meadow Grass", "Tall Grass", "Forest Grass", "Dry Grass", "Bunch Grass", "Tussock Grass", "Dune Grass", "Floating Grass",
         "Reeds", "Cattails", "Wildflowers", "Orchid Vine")

F1, F3 = unreal.CustomMaterialOutputType.CMOT_FLOAT1, unreal.CustomMaterialOutputType.CMOT_FLOAT3
MP = unreal.MaterialProperty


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
    path = MAT_DIR + "/" + name
    if EAL.does_asset_exist(path):
        # Cleared in place, not deleted: baked meshes refer to it.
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


def custom(mat, x, y, desc, code, sources, out_type=F3, outputs=()):
    """sources: {input name: (node, output name)}."""
    c = node(mat, unreal.MaterialExpressionCustom, x, y)
    c.set_editor_property("description", desc)
    c.set_editor_property("code", code)
    c.set_editor_property("output_type", out_type)
    ins = []
    for n in sources:
        ci = unreal.CustomInput()
        ci.set_editor_property("input_name", n)
        ins.append(ci)
    c.set_editor_property("inputs", ins)
    outs = []
    for n, t in outputs:
        co = unreal.CustomOutput()
        co.set_editor_property("output_name", n)
        co.set_editor_property("output_type", t)
        outs.append(co)
    c.set_editor_property("additional_outputs", outs)
    for n, (src, out) in sources.items():
        link(src, out, c, n)
    return c


def derivative(mat, cls, src, x, y):
    d = node(mat, cls, x, y)
    link(src, "", d, "")
    return (d, "")


class Graph:
    """The inputs the three materials share."""

    def __init__(self, mat):
        self.mat = mat
        self.mpc = av_mpc.ensure_sky_mpc()
        self.uv = [node(mat, unreal.MaterialExpressionTextureCoordinate, -2200, 100 * i, coordinate_index=i) for i in range(4)]
        vc = node(mat, unreal.MaterialExpressionVertexColor, -2200, 560)
        self.colour = node(mat, unreal.MaterialExpressionAppendVector, -2000, 560)
        link(vc, "", self.colour, "A")
        link(vc, "A", self.colour, "B")
        self.normal = node(mat, unreal.MaterialExpressionVertexNormalWS, -2200, 700)
        self.rand = node(mat, unreal.MaterialExpressionPerInstanceRandom, -2200, 780)
        self.wp = node(mat, unreal.MaterialExpressionWorldPosition, -2200, 860)
        # Position in the plant's own space, m (UV2, UV3.x).
        z = node(mat, unreal.MaterialExpressionComponentMask, -2050, 260, r=True, g=False, b=False, a=False)
        link(self.uv[3], "", z, "")
        self.local = node(mat, unreal.MaterialExpressionAppendVector, -1900, 220)
        link(self.uv[2], "", self.local, "A")
        link(z, "", self.local, "B")
        self.centre = av_mpc.collection_param(MEL, mat, self.mpc, "PlanetCentre", -2200, 940)

    def shared(self):
        s = {"UV%d" % i: (self.uv[i], "") for i in range(4)}
        s.update({"VC": (self.colour, ""), "Nw": (self.normal, ""), "Rand": (self.rand, "")})
        return s

    def weather(self, c):
        """Rain and snow on top of c, wired to colour and roughness."""
        w = custom(self.mat, -300, 0, "AV wetness and snow on plants", av_plant_hlsl.WEATHER,
                   {"BaseColor": (c, ""), "Rough": (c, "Roughness"), "NormalWS": (self.normal, ""), "WP": (self.wp, ""),
                    "Centre": (self.centre, ""), "Weather": (av_mpc.collection_param(MEL, self.mat, self.mpc, "Weather", -600, 300), ""),
                    "P": (self.local, "")},
                   F3, [("RoughOut", F1)])
        to_prop(w, "", MP.MP_BASE_COLOR)
        to_prop(w, "RoughOut", MP.MP_ROUGHNESS)

    def wind(self, reach, tree):
        """Sway, and for low plants the ground's footprints and downwash. Trees leave that out: the shader ignores it
        above 1.6 m, but every vertex of every near tree would still read the trail maps, each frame."""
        mat = self.mat
        press = None
        path = av_trails.TRAIL_DIR + "/MF_AVGrassInteraction"
        if not tree and EAL.does_asset_exist(path):
            press = node(mat, unreal.MaterialExpressionMaterialFunctionCall, -900, 1500)
            press.set_material_function(EAL.load_asset(path))
        elif not tree:
            warn("plants: MF_AVGrassInteraction missing (run av_setup_trails.py first): grass will not bend underfoot")
        zero = node(mat, unreal.MaterialExpressionConstant3Vector, -900, 1600, constant=unreal.LinearColor(0.0, 0.0, 0.0, 0.0))
        w = custom(mat, -300, 1100, "AV plant wind", av_plant_hlsl.WIND, {
            "UV1": (self.uv[1], ""), "UV2": (self.uv[2], ""), "UV3": (self.uv[3], ""),
            "Obj": (node(mat, unreal.MaterialExpressionObjectPositionWS, -900, 1100), ""),
            "T": (node(mat, unreal.MaterialExpressionTime, -900, 1180), ""),
            "Wind": (av_mpc.collection_param(MEL, mat, self.mpc, "Wind", -900, 1260), ""),
            "Sway": (node(mat, unreal.MaterialExpressionScalarParameter, -900, 1340, parameter_name="Sway", default_value=1.0), ""),
            "Press": (press, "WPO") if press else (zero, "")})
        to_prop(w, "", MP.MP_WORLD_POSITION_OFFSET)
        try_set(mat, "max_world_position_offset_displacement", reach)


def set_usage(mat, tree):
    mat.set_editor_property("used_with_instanced_static_meshes", True)
    try_set(mat, "used_with_nanite", True)
    if tree:
        # Far trees are drawn as Nanite voxels (see bake). Without the flag a voxelized tree is drawn whole, near and far, in the grey default material.
        usage = next((getattr(unreal.MaterialUsage, n) for n in ("MATUSAGE_VOXELS", "MATUSAGE_NANITE_VOXELS") if hasattr(unreal.MaterialUsage, n)), None)
        if usage is None:
            warn("plants: this engine has no voxel usage flag; bake with --no-voxels")
        else:
            av_usage.set_usage(mat, usage)
            log("plants: %s voxel flag: %s" % (mat.get_name(), MEL.has_material_usage(mat, usage)))


def finish(mat):
    MEL.layout_material_expressions(mat)
    MEL.recompile_material(mat)
    EAL.save_loaded_asset(mat)
    log("saved " + mat.get_path_name())
    av_usage.check(mat)


def build_solid(name, arrays, tiles, reach, tree=False):
    mat = fresh_material(name)
    set_usage(mat, tree)
    mat.set_editor_property("tangent_space_normal", False)
    g = Graph(mat)
    # Screen derivatives through graph nodes: the engine then uses exact ones for Nanite.
    local = node(mat, unreal.MaterialExpressionAppendVector, -1900, 1100)
    z = node(mat, unreal.MaterialExpressionComponentMask, -2050, 1160, r=True, g=False, b=False, a=False)
    link(g.uv[3], "", z, "")
    link(g.uv[2], "", local, "A")
    link(z, "", local, "B")
    s = g.shared()
    for i, (axis, cls) in enumerate((("x", unreal.MaterialExpressionDDX), ("y", unreal.MaterialExpressionDDY))):
        s["Dw" + axis] = derivative(mat, cls, g.wp, -1700, 1000 + 300 * i)
        s["Dp" + axis] = derivative(mat, cls, local, -1700, 1100 + 300 * i)
        s["Du" + axis] = derivative(mat, cls, g.uv[0], -1700, 1200 + 300 * i)
    s["CamV"] = (node(mat, unreal.MaterialExpressionCameraVectorWS, -1700, 700), "")
    kinds = (unreal.MaterialSamplerType.SAMPLERTYPE_COLOR, unreal.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR)
    for i, (pin, tex) in enumerate(zip(("TexCH", "TexNR"), arrays)):
        s[pin] = (node(mat, unreal.MaterialExpressionTextureObject, -1700, 1700 + 120 * i, texture=tex, sampler_type=kinds[i]), "")
    c = custom(mat, -900, 0, "AV wood, stone and crystal", av_plant_hlsl.solid_code(tiles),
               {n: s[n] for n in av_plant_hlsl.SOLID_INPUTS}, F3,
               [("Roughness", F1), ("NormalWS", F3), ("AO", F1), ("Metal", F1), ("Spec", F1)])
    g.weather(c)
    to_prop(c, "NormalWS", MP.MP_NORMAL)
    to_prop(c, "AO", MP.MP_AMBIENT_OCCLUSION)
    to_prop(c, "Metal", MP.MP_METALLIC)
    to_prop(c, "Spec", MP.MP_SPECULAR)
    if reach > 0.0:
        g.wind(reach, tree)
    finish(mat)
    return mat


def build_leaf(name, reach, tree=False):
    mat = fresh_material(name)
    set_usage(mat, tree)
    mat.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE)
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("tangent_space_normal", False)
    g = Graph(mat)
    s = g.shared()
    s["Face"] = (node(mat, unreal.MaterialExpressionTwoSidedSign, -1500, 600), "")
    s["Dist"] = (node(mat, unreal.MaterialExpressionPixelDepth, -1500, 700), "")
    c = custom(mat, -900, 0, "AV leaf and skin", av_plant_hlsl.LEAF, {n: s[n] for n in av_plant_hlsl.LEAF_INPUTS}, F3,
               [("Roughness", F1), ("NormalWS", F3), ("Through", F3), ("AO", F1), ("Glow", F3)])
    g.weather(c)
    to_prop(c, "NormalWS", MP.MP_NORMAL)
    to_prop(c, "Through", MP.MP_SUBSURFACE_COLOR)
    to_prop(c, "AO", MP.MP_AMBIENT_OCCLUSION)
    # Glowcaps: luminance of the glow (cd/m2). Bright in a cave or at night, lost in daylight.
    nits = node(mat, unreal.MaterialExpressionScalarParameter, -600, 800, parameter_name="GlowLuminance", default_value=6.0)
    mul = node(mat, unreal.MaterialExpressionMultiply, -300, 760)
    link(c, "Glow", mul, "A")
    link(nits, "", mul, "B")
    to_prop(mul, "", MP.MP_EMISSIVE_COLOR)
    g.wind(reach, tree)
    finish(mat)
    return mat


def bake(woods, leaves, stone, only, force, voxelize):
    # Far leaves are smaller than a pixel: as voxels a crown keeps its shape and costs a third.
    baker = unreal.AVPlantBaker
    if not EAL.does_directory_exist(MESH_DIR):
        EAL.make_directory(MESH_DIR)
    unreal.SystemLibrary.execute_console_command(None, "AV.Plants.BakeVoxelize %d" % voxelize)
    jobs = [(n, f) for n in baker.get_plant_names() if not only or n in only for f in range(baker.get_plant_forms(n))]
    done = kept = 0
    with unreal.ScopedSlowTask(len(jobs), "Growing plants and rocks") as task:
        for name, form in jobs:
            task.enter_progress_frame(1, "%s %d" % (name, form))
            path = MESH_DIR + "/" + baker.get_plant_asset_name(name, form)
            stamp = "v%d%s" % (baker.get_plant_version(), " voxels" if voxelize and name in TREES else "")
            if not force and EAL.does_asset_exist(path) and EAL.get_metadata_tag(EAL.load_asset(path), TAG) == stamp:
                kept += 1
                continue
            size = "" if name in TREES else "Grass" if name in GRASS else "Low"
            mesh = baker.bake_plant(MESH_DIR, name, form, woods.get(size, woods["Low"]), leaves[size], stone)
            if not mesh:
                warn("plants: %s form %d failed" % (name, form))
                continue
            EAL.set_metadata_tag(mesh, TAG, stamp)
            EAL.save_loaded_asset(mesh)
            done += 1
            if done % 10 == 0:
                unreal.SystemLibrary.collect_garbage()
    log("plants: %d meshes baked, %d already current, of %d" % (done, kept, len(jobs)))


def main(argv):
    if not hasattr(unreal, "AVPlantBaker"):
        warn("plants: UAVPlantBaker not found (is AVRender built?)")
        return
    arrays = [EAL.load_asset(p) if EAL.does_asset_exist(p) else None for p in GROUND_ARRAYS]
    if not all(arrays):
        warn("plants: no baked ground textures; run av_setup_environment.py first")
        return
    tiles = list(unreal.AVPlantBaker.get_surface_tile_metres())
    woods = {size: build_solid("M_AVPlantWood" + size, arrays, tiles, REACH[size], size == "") for size in ("", "Low")}
    leaves = {size: build_leaf("M_AVPlantLeaf" + size, reach, size == "") for size, reach in REACH.items()}
    stone = build_solid("M_AVPlantStone", arrays, tiles, 0.0)
    if "--materials" in argv:
        return
    only = [n.strip() for a in argv if a.startswith("--only=") for n in a.split("=", 1)[1].split(",")]
    bake(woods, leaves, stone, only, "--force" in argv, "--no-voxels" not in argv)


main(sys.argv[1:])
av_usage.require_all()

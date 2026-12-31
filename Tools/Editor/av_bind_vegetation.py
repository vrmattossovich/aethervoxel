# Copyright AetherVoxel. All rights reserved.
"""
av_bind_vegetation.py - fills /Game/AVRender/Vegetation/DA_AVVegetationLibrary with plant and rock
meshes found in the project, matched to archetype vegetation names by keyword.

Run inside the Unreal Editor after importing vegetation (e.g. Quixel Megascans plants from Fab):
    py "D:/AetherVoxel/Tools/Editor/av_bind_vegetation.py" [--root /Game/Fab] [--dry-run]

Matching (Tools/Editor/av_vegetation_keywords.json):
  * every archetype vegetation type ("Broadleaf Tree", "Reeds", ...) lists keywords; a StaticMesh
    whose asset name contains one (case-insensitive) becomes one of the type's variants, up to
    MAX_VARIANTS, earlier keywords first;
  * every kind (Tree, Shrub, Grass, ...) gets a fallback binding from its own keywords, used by
    types with no match of their own (AVRender picks name, then kind, then a placeholder shape).
Existing bindings you edited by hand are kept: a binding is only replaced when its Meshes list is
empty or was written by this script (tag "auto" in the asset's metadata).

Megascans plants are authored at real size and are Nanite-ready; keep ScaleMultiplier at 1.

"Loose Stones" is not a plant type: its meshes are the pebbles a walking player kicks (AVLooseStones.h).

Licensed packs (Fab) live under the gitignored /Game/ThirdParty and must never be referenced by a
committed asset. Bind them with --local: it scans /Game/ThirdParty and writes
/Game/AVLocal/DA_AVVegetationLibrary_Local, which AVRender prefers when it exists
(UAVRenderSettings::OwnVegetationLibrary) and ignores when it is missing. That folder belongs to one copy of
the game. The first run starts it as a copy of the library all copies share, /Game/ThirdParty/AVLocal/..., and
nothing here writes to the shared one: an older copy of the game keeps its plants.
    py "D:/AetherVoxel/Tools/Editor/av_bind_vegetation.py" --local [--keywords file.json]
Add --add to replace only the types the file lists and keep every other binding, scripted ones too.
--keywords names a keyword file (same layout as av_vegetation_keywords.json). With --local it is
the ONLY spec used, so a pack only replaces the types it lists (no kind fallbacks unless it lists
"kinds"): a conifer pack must not turn every placeholder tree on the planet into its dead tree.
Without --local it is merged in front of the shared keywords. Keep pack-specific keyword files
next to the pack under Content/ThirdParty, not in the repo. A type may also give "scale", "cull"
(m), "sink" (m), "shadow" (true/false), "variants" (how many meshes at most) and "look" (see make_look) for its binding, and the file may give "pack" (FAVPackParameters fields).
A type with "absent": true needs no keywords and isn't drawn at all: a gap instead of a generated or wrong plant.
"""

import json
import os
import sys

import unreal

HERE = os.path.dirname(os.path.abspath(__file__))
LIB_DIR = "/Game/AVRender/Vegetation"
LIB_NAME = "DA_AVVegetationLibrary"
LOCAL_LIB_DIR = "/Game/AVLocal"
SHARED_LIB_DIR = "/Game/ThirdParty/AVLocal"
LOCAL_LIB_NAME = "DA_AVVegetationLibrary_Local"
MAX_VARIANTS = 4
AUTO_TAG = "AVAutoBound"

EAL = unreal.EditorAssetLibrary

COLLIDES = {"Tree", "Rock", "Cactus", "Crystal"}
NO_SHADOW = {"Grass", "Flower"}  # grass and flowers: contact shadows only, saves VSM pages


def log(msg):
    unreal.log("[AetherVoxel] " + msg)


def warn(msg):
    unreal.log_warning("[AetherVoxel] " + msg)


def arg(name, default=None):
    a = sys.argv[1:]
    return a[a.index(name) + 1] if name in a and a.index(name) + 1 < len(a) else default


def static_meshes(root):
    reg = unreal.AssetRegistryHelpers.get_asset_registry()
    flt = unreal.ARFilter(class_paths=[unreal.TopLevelAssetPath("/Script/Engine", "StaticMesh")],
                          package_paths=[root], recursive_paths=True)
    out = []
    for a in reg.get_assets(flt):
        name = str(a.asset_name)
        pkg = str(a.package_name)
        if pkg.startswith("/Game/AVRender") or pkg.startswith((LOCAL_LIB_DIR, SHARED_LIB_DIR)):
            continue
        out.append((name.lower(), pkg + "." + name))
    out.sort()
    return out


def matches(meshes, keywords, limit=MAX_VARIANTS):
    found = []
    for kw in keywords:
        k = kw.lower()
        for low, path in meshes:
            if k in low and path not in found:
                found.append(path)
                if len(found) >= limit:
                    return found
    return found


def load_or_create_library(lib_dir, lib_name):
    full = lib_dir + "/" + lib_name
    if EAL.does_asset_exist(full):
        return EAL.load_asset(full)
    if not EAL.does_directory_exist(lib_dir):
        EAL.make_directory(lib_dir)
    shared = SHARED_LIB_DIR + "/" + lib_name
    if lib_dir == LOCAL_LIB_DIR and EAL.does_asset_exist(shared):
        own = EAL.duplicate_asset(shared, full)
        if not own:
            raise RuntimeError("could not copy " + shared)
        # Which bindings are scripted: a copy without the tag would take them all for hand-made and keep them.
        EAL.set_metadata_tag(own, AUTO_TAG, EAL.get_metadata_tag(EAL.load_asset(shared), AUTO_TAG) or "")
        log("started %s from the shared library: %d bindings" % (full, len(own.get_editor_property("bindings"))))
        return own
    factory = unreal.DataAssetFactory()
    factory.set_editor_property("data_asset_class", unreal.AVVegetationLibrary)
    return unreal.AssetToolsHelpers.get_asset_tools().create_asset(lib_name, lib_dir, unreal.AVVegetationLibrary, factory)


def load_spec(extra, local=False):
    with open(os.path.join(HERE, "av_vegetation_keywords.json"), "r") as f:
        spec = json.load(f)
    if not extra:
        if local:
            raise RuntimeError("--local needs --keywords <pack keyword file>")
        return spec
    with open(extra, "r") as f:
        more = json.load(f)
    if local:
        more.setdefault("types", [])
        more.setdefault("kinds", {})
        return more
    by_name = {t["name"]: t for t in spec["types"]}
    for t in more.get("types", []):
        if t["name"] in by_name:
            base = by_name[t["name"]]
            base["keywords"] = t.get("keywords", []) + [k for k in base["keywords"] if k not in t.get("keywords", [])]
            for key in ("scale", "cull", "sink", "shadow", "absent"):
                if key in t:
                    base[key] = t[key]
        else:
            spec["types"].append(t)
            by_name[t["name"]] = t
    for kind, kws in more.get("kinds", {}).items():
        spec["kinds"][kind] = kws + [k for k in spec["kinds"].get(kind, []) if k not in kws]
    return spec


def kind_enum(kind):
    return getattr(unreal.AVVegetationKind, kind.upper())


def sampler_type(tex):
    """The sampler a texture's own compression asks for; a mismatch fails the material."""
    c = unreal.TextureCompressionSettings
    comp = tex.get_editor_property("compression_settings")
    srgb = tex.get_editor_property("srgb")
    if comp == c.TC_NORMALMAP:
        name = "NORMAL"
    elif comp == c.TC_MASKS:
        name = "MASKS"
    elif comp in (c.TC_GRAYSCALE, c.TC_ALPHA):
        name = "GRAYSCALE" if srgb else "LINEAR_GRAYSCALE"
    else:
        name = "COLOR" if srgb else "LINEAR_COLOR"
    if tex.get_editor_property("virtual_texture_streaming"):
        name = "VIRTUAL_" + name
    return getattr(unreal.MaterialSamplerType, "SAMPLERTYPE_" + name)


def lie_snow(mat, lib, node, link, prop, colour, rough, rough_out, leaf_rough=None, grip=0.0):
    """
    Snow and rain on a scan's own material: the generated rocks' weather node between its textures and the outputs.
    leaf_rough: how dull the leaves of a "plant" look are when dry; they shine more in the wet than stone does.
    """
    if HERE not in sys.path:
        sys.path.insert(0, HERE)
    import av_mpc
    import av_plant_hlsl
    f1, f3 = unreal.CustomMaterialOutputType.CMOT_FLOAT1, unreal.CustomMaterialOutputType.CMOT_FLOAT3
    mpc = av_mpc.ensure_sky_mpc()
    w = node(unreal.MaterialExpressionCustom, 400, 0, description="AV snow and rain on a scan",
             code=av_plant_hlsl.WEATHER if leaf_rough is None else av_plant_hlsl.WEATHER_LEAF, output_type=f3)
    pins = []
    for n in av_plant_hlsl.WEATHER_INPUTS if leaf_rough is None else av_plant_hlsl.WEATHER_LEAF_INPUTS:
        i = unreal.CustomInput()
        i.set_editor_property("input_name", n)
        pins.append(i)
    w.set_editor_property("inputs", pins)
    o = unreal.CustomOutput()
    o.set_editor_property("output_name", "RoughOut")
    o.set_editor_property("output_type", f1)
    outs = [o]
    if leaf_rough is not None:
        o = unreal.CustomOutput()
        o.set_editor_property("output_name", "ThroughOut")
        o.set_editor_property("output_type", f3)
        outs.append(o)
    w.set_editor_property("additional_outputs", outs)
    if leaf_rough is not None: # colour is the leaf node of plant_look, which has the light through as its second output
        link(colour, "Through", w, "Sss")
        link(node(unreal.MaterialExpressionConstant, 150, 700, r=float(grip)), "", w, "Grip")
        prop(w, "ThroughOut", unreal.MaterialProperty.MP_SUBSURFACE_COLOR)
    link(colour, "", w, "BaseColor")
    if rough:
        link(rough, "R" if rough_out == "RGB" else rough_out, w, "Rough")
    else:
        link(node(unreal.MaterialExpressionConstant, 150, 300, r=0.85 if leaf_rough is None else float(leaf_rough)), "", w, "Rough")
    link(node(unreal.MaterialExpressionVertexNormalWS, 150, 380), "", w, "NormalWS")
    link(node(unreal.MaterialExpressionWorldPosition, 150, 460), "", w, "WP")
    link(av_mpc.collection_param(lib, mat, mpc, "PlanetCentre", 150, 540), "", w, "Centre")
    link(av_mpc.collection_param(lib, mat, mpc, "Weather", 150, 620), "", w, "Weather")
    # Patches from the scan's own UVs (about a metre or two per repeat on a boulder).
    uv = node(unreal.MaterialExpressionTextureCoordinate, 0, 700, u_tiling=2.0, v_tiling=2.0)
    p = node(unreal.MaterialExpressionAppendVector, 150, 700)
    link(uv, "", p, "A")
    link(node(unreal.MaterialExpressionConstant, 0, 780, r=0.5), "", p, "B")
    link(p, "", w, "P")
    prop(w, "", unreal.MaterialProperty.MP_BASE_COLOR)
    prop(w, "RoughOut", unreal.MaterialProperty.MP_ROUGHNESS)


def cut_out(mesh):
    """Whether a mesh's own material cuts its leaves out of cards with a mask."""
    own = mesh.get_material(0) if mesh else None
    if not own:
        return False
    if hasattr(own, "get_blend_mode"):
        mode = own.get_blend_mode()
    else:
        base = own.get_base_material()
        mode = base.get_editor_property("blend_mode") if base else None
    return mode == unreal.BlendMode.BLEND_MASKED


def matched(name, meshes, asset, target, what, most=2.0, grey=0.0):
    """
    The tint that gives a texture the mean colour of a real leaf. Packs paint pale textures and darken them in their
    own materials, which are left behind. target: linear [r, g, b], or None to only log what the texture shows.
    """
    checker = getattr(unreal, "AVMaterialCheckLibrary", None)
    tex = unreal.load_asset(asset.partition(":")[0])
    seen = checker.mean_colour_on_mesh(unreal.load_asset(meshes[0]), tex) if checker and tex and meshes else None
    if not seen or seen.a <= 0.0:
        warn("%s: the mean %s colour could not be read%s" % (name, what, "; the texture is used as it is" if target else ""))
        return [1.0, 1.0, 1.0]
    mean = [seen.r, seen.g, seen.b]
    plain = 0.3 * seen.r + 0.59 * seen.g + 0.11 * seen.b  # what the Desaturation node turns it towards
    mean = [m + (plain - m) * grey for m in mean]
    tint = [min(max(t / max(m, 1.0e-3), 0.05), most) for t, m in zip(target, mean)] if target else [1.0, 1.0, 1.0]
    log("%s: %s colour on the mesh %.3f %.3f %.3f, tint %.2f %.2f %.2f" % tuple([name, what] + mean + tint))
    return tint


def plant_look(mat, lib, node, link, prop, colour, colour_out, sss, sss_out, plant):
    """
    A scanned herb in our own light and wind: {"tall": height in the mesh (m; the first mesh is measured without it), "clear": light let through, "sway": 0..1,
    "snow_grip": 0..0.5, how well snow holds on steep blades,
    "deep": 0..1, the dark at the foot of a tuft}.
    Packs bend plants round the world's Z axis, which is wrong on a planet, and carry their own rain and snow switches.
    Returns the colour to lay snow on.
    """
    if HERE not in sys.path:
        sys.path.insert(0, HERE)
    import av_mpc
    import av_plant_hlsl
    import av_trails
    f3 = unreal.CustomMaterialOutputType.CMOT_FLOAT3

    def custom(x, y, desc, code, sources, outputs=()):
        c = node(unreal.MaterialExpressionCustom, x, y, description=desc, code=code, output_type=f3)
        pins, outs = [], []
        for n in sources:
            i = unreal.CustomInput()
            i.set_editor_property("input_name", n)
            pins.append(i)
        c.set_editor_property("inputs", pins)
        for n in outputs:
            o = unreal.CustomOutput()
            o.set_editor_property("output_name", n)
            o.set_editor_property("output_type", f3)
            outs.append(o)
        c.set_editor_property("additional_outputs", outs)
        for n, (src, out) in sources.items():
            link(src, out, c, n)
        return c

    mat.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE)
    mat.set_editor_property("two_sided", True)
    number = lambda v, x, y: (node(unreal.MaterialExpressionConstant, x, y, r=float(v)), "")
    mpc = av_mpc.ensure_sky_mpc()
    leaf = custom(150, 0, "AV scanned leaf", av_plant_hlsl.SCAN_LEAF, {
        "Base": (colour, colour_out), "Sss": (sss or colour, sss_out if sss else colour_out),
        "Rand": (node(unreal.MaterialExpressionPerInstanceRandom, -50, 260), ""), "Clear": number(plant.get("clear", 0.8), -50, 340),
        "Deep": number(plant.get("deep", 0.0), -50, 420), "Tall": number(plant.get("tall", 1.0), -50, 500),
        "WP": (node(unreal.MaterialExpressionWorldPosition, -50, 580), ""), "Obj": (node(unreal.MaterialExpressionObjectPositionWS, -50, 660), ""),
        "Centre": (av_mpc.collection_param(lib, mat, mpc, "PlanetCentre", -50, 740), "")}, ("Through",))
    prop(leaf, "Through", unreal.MaterialProperty.MP_SUBSURFACE_COLOR)

    path = av_trails.TRAIL_DIR + "/MF_AVGrassInteraction"
    if EAL.does_asset_exist(path):
        press = node(unreal.MaterialExpressionMaterialFunctionCall, 0, 1700)
        press.set_material_function(EAL.load_asset(path))
        press = (press, "WPO")
    else:
        warn("%s: MF_AVGrassInteraction missing (run av_setup_trails.py first): it will not bend underfoot" % mat.get_name())
        press = (node(unreal.MaterialExpressionConstant3Vector, 0, 1700, constant=unreal.LinearColor(0.0, 0.0, 0.0, 0.0)), "")
    wind = custom(400, 1200, "AV wind on a scan", av_plant_hlsl.SCAN_WIND, {
        "Local": (node(unreal.MaterialExpressionPreSkinnedPosition, 0, 1200), ""),
        "Tall": number(plant.get("tall", 1.0), 0, 1280),
        "Obj": (node(unreal.MaterialExpressionObjectPositionWS, 0, 1360), ""),
        "Centre": (av_mpc.collection_param(lib, mat, mpc, "PlanetCentre", 0, 1780), ""),
        "T": (node(unreal.MaterialExpressionTime, 0, 1440), ""),
        "Wind": (av_mpc.collection_param(lib, mat, mpc, "Wind", 0, 1520), ""),
        "Sway": number(plant.get("sway", 1.0), 0, 1600),
        "Press": press})
    prop(wind, "", unreal.MaterialProperty.MP_WORLD_POSITION_OFFSET)
    mat.set_editor_property("max_world_position_offset_displacement", 60.0)
    return leaf


def make_look(type_name, look, meshes=()):
    """
    Material for a type whose scans show another stone: {"colour", "normal", "roughness": texture paths
    (":G" picks a channel), "uv": repeats, "tint": [r, g, b], "grey": 0..1 desaturation,
    "rough": roughness without a texture, "opengl_normal": true,
    "lift": [r, g, b, amount] blend towards a plain colour, "glow_through": [r, g, b, opacity] light passing
    through, as in ice or snow, "plant": see plant_look, with "sss" for the light through its leaves,
    "albedo" and "through": linear [r, g, b] means which the colour and the light through are brought to, measured on
    the first of the meshes, "mask": a texture channel such as "...:A" that cuts leaves out of cards, used only if the
    mesh's own material is cut out too, "most": the strongest tint "albedo" may ask for (2)}. Written next to the local library.
    """
    lib = unreal.MaterialEditingLibrary
    name = "M_AVLook_" + "".join(ch for ch in type_name if ch.isalnum())
    path = LOCAL_LIB_DIR + "/" + name
    if EAL.does_asset_exist(path):
        mat = EAL.load_asset(path)
        # One call can leave nodes behind (it removes them from the list it walks), so repeat until empty.
        # A left-over node still wired to an output compiles with a missing input.
        for _ in range(12):
            if lib.get_num_material_expressions(mat) == 0:
                break
            lib.delete_all_material_expressions(mat)
        else:
            warn("%s: old nodes could not be removed" % name)
    else:
        mat = unreal.AssetToolsHelpers.get_asset_tools().create_asset(name, LOCAL_LIB_DIR, unreal.Material, unreal.MaterialFactoryNew())
    # Without these two flags the packaged game draws the grey default material.
    mat.set_editor_property("used_with_nanite", True)
    mat.set_editor_property("used_with_instanced_static_meshes", True)

    def node(cls, x, y, **props):
        e = lib.create_material_expression(mat, cls, x, y)
        for k, v in props.items():
            e.set_editor_property(k, v)
        return e

    def link(a, out, b, pin):
        if not lib.connect_material_expressions(a, out, b, pin):
            warn("%s: could not connect %s to %s" % (name, a.get_name(), pin or b.get_name()))

    def prop(a, out, p):
        if not lib.connect_material_property(a, out, p):
            warn("%s: could not connect %s" % (name, p))

    uv = float(look.get("uv", 1.0))
    coord = node(unreal.MaterialExpressionTextureCoordinate, -900, 0, u_tiling=uv, v_tiling=uv)

    def sample(key, y):
        asset, _, channel = look[key].partition(":")
        tex = unreal.load_asset(asset)
        if not tex:
            warn("%s: no texture %s" % (name, asset))
            return None, "", None
        kind = sampler_type(tex)
        s = node(unreal.MaterialExpressionTextureSample, -650, y, texture=tex, sampler_type=kind)
        link(coord, "", s, "UVs")
        return s, channel or "RGB", kind

    col, out, _ = sample("colour", 0)
    if col:
        grey = node(unreal.MaterialExpressionDesaturation, -400, 0)
        link(col, out, grey, "")
        link(node(unreal.MaterialExpressionConstant, -550, 160, r=float(look.get("grey", 0.0))), "", grey, "Fraction")
        tint = node(unreal.MaterialExpressionMultiply, -200, 0)
        t = look.get("tint", [1.0, 1.0, 1.0])
        if "plant" in look or "albedo" in look:
            t = [a * b for a, b in zip(t, matched(name, meshes, look["colour"], look.get("albedo"), "leaf", float(look.get("most", 2.0)), float(look.get("grey", 0.0))))]
        link(grey, "", tint, "A")
        link(node(unreal.MaterialExpressionConstant3Vector, -400, 220, constant=unreal.LinearColor(t[0], t[1], t[2], 1.0)), "", tint, "B")
        clamp = node(unreal.MaterialExpressionSaturate, -50, 0)
        link(tint, "", clamp, "")
        last = clamp
        if "lift" in look: # a dark scan cannot be tinted into clean ice: its own albedo is too low
            v = look["lift"]
            last = node(unreal.MaterialExpressionLinearInterpolate, 100, 0, const_alpha=float(v[3]))
            link(clamp, "", last, "A")
            link(node(unreal.MaterialExpressionConstant3Vector, -50, 160, constant=unreal.LinearColor(v[0], v[1], v[2], 1.0)), "", last, "B")
        if "plant" in look:
            sss, sss_out, _ = sample("sss", 1000) if "sss" in look else (None, "", None)
            if sss:
                v = matched(name, meshes, look["sss"], look.get("through"), "light-through", 5.0) # packs paint this one nearly black
                through = node(unreal.MaterialExpressionMultiply, -400, 1000)
                link(sss, sss_out, through, "A")
                link(node(unreal.MaterialExpressionConstant3Vector, -600, 1240, constant=unreal.LinearColor(v[0], v[1], v[2], 1.0)), "", through, "B")
                sss, sss_out = through, ""
            plant = dict(look["plant"])
            if "tall" not in plant and meshes:
                box = unreal.load_asset(meshes[0]).get_bounding_box()
                plant["tall"] = max(box.max.z * 0.01, 0.05)
                log("%s: %.2f m tall in the mesh, reaching %.2f m under its origin" % (name, plant["tall"], -box.min.z * 0.01))
            last = plant_look(mat, lib, node, link, prop, last, "", sss, sss_out, plant)
        prop(last, "", unreal.MaterialProperty.MP_BASE_COLOR)
    if "mask" in look and meshes:
        if cut_out(unreal.load_asset(meshes[0])):
            cut, cut_channel, _ = sample("mask", 1400)
            if cut:
                mat.set_editor_property("blend_mode", unreal.BlendMode.BLEND_MASKED)
                prop(cut, cut_channel, unreal.MaterialProperty.MP_OPACITY_MASK)
                log("%s: leaves cut out by a mask, as in the pack" % name)
        else:
            mat.set_editor_property("blend_mode", unreal.BlendMode.BLEND_OPAQUE)
            log("%s: the mesh is modelled blade by blade, no mask" % name)
    if "plant" in look:
        pass # lit as leaves already
    elif "glow_through" in look:
        # Subsurface is an opaque shading model, so Nanite draws it; real translucency it cannot.
        v = look["glow_through"]
        mat.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_SUBSURFACE)
        prop(node(unreal.MaterialExpressionConstant3Vector, -300, 900, constant=unreal.LinearColor(v[0], v[1], v[2], 1.0)), "", unreal.MaterialProperty.MP_SUBSURFACE_COLOR)
        prop(node(unreal.MaterialExpressionConstant, -300, 1050, r=float(v[3])), "", unreal.MaterialProperty.MP_OPACITY)
    else:
        mat.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_DEFAULT_LIT)
    nrm, out, kind = sample("normal", 400) if "normal" in look else (None, "", None)
    if nrm and "NORMAL" not in str(kind):
        warn("%s: %s is not compressed as a normal map; left out" % (name, look["normal"]))
    elif nrm:
        flip = node(unreal.MaterialExpressionMultiply, -300, 400)
        link(nrm, out, flip, "A")
        # OpenGL maps have green pointing up, Unreal's point down.
        g = -1.0 if look.get("opengl_normal") else 1.0
        link(node(unreal.MaterialExpressionConstant3Vector, -500, 560, constant=unreal.LinearColor(1.0, g, 1.0, 1.0)), "", flip, "B")
        prop(flip, "", unreal.MaterialProperty.MP_NORMAL)
    rgh, out, _ = sample("roughness", 750) if "roughness" in look else (None, "", None)
    if rgh:
        prop(rgh, "R" if out == "RGB" else out, unreal.MaterialProperty.MP_ROUGHNESS)
    else:
        prop(node(unreal.MaterialExpressionConstant, -300, 750, r=float(look.get("rough", 0.85))), "", unreal.MaterialProperty.MP_ROUGHNESS)
    if col and "glow_through" not in look:
        lie_snow(mat, lib, node, link, prop, last, rgh, out, look.get("rough", 0.85) if "plant" in look else None, look.get("plant", {}).get("snow_grip", 0.0))
    lib.recompile_material(mat)
    # Says whether the finished material compiled: messages above this line may come from half-built steps.
    if HERE not in sys.path:
        sys.path.insert(0, HERE)
    import av_usage
    state = av_usage.describe(mat)
    if state == "ok":
        log("%s: compiles" % name)
    elif state == "unknown":
        # The shader statistics are always 0 here, which used to be reported as "does not compile".
        log("%s: built; no shaders are compiled in this kind of run, so check it in the game: AV.Materials.Check M_AVLook_" % name)
    else:
        warn("%s: %s" % (name, state))
    EAL.save_loaded_asset(mat)
    return mat


def make_binding(type_name, kind, paths, extra=None):
    extra = extra or {}
    b = unreal.AVVegetationBinding()
    b.set_editor_property("type_name", type_name if type_name else "None")
    b.set_editor_property("kind", kind_enum(kind))
    b.set_editor_property("meshes", [unreal.load_asset(p) for p in paths])
    b.set_editor_property("scale_multiplier", float(extra.get("scale", 1.0)))
    b.set_editor_property("cull_distance", float(extra.get("cull", 0.0)))
    b.set_editor_property("cast_shadow", bool(extra.get("shadow", kind not in NO_SHADOW)))
    b.set_editor_property("collision", kind in COLLIDES)
    b.set_editor_property("sink_depth", float(extra.get("sink", 0.25 if kind in ("Tree", "Rock") else 0.05)))
    b.set_editor_property("absent", bool(extra.get("absent", False)))
    if extra.get("look"):
        b.set_editor_property("material", make_look(type_name, extra["look"], paths))
    return b


def main():
    local = "--local" in sys.argv[1:]
    root = arg("--root", "/Game/ThirdParty" if local else "/Game")
    dry = "--dry-run" in sys.argv[1:]
    spec = load_spec(arg("--keywords"), local)
    meshes = static_meshes(root)
    if not local:
        # The shared (committed) library must never point at licensed third-party content.
        meshes = [m for m in meshes if not m[1].startswith("/Game/ThirdParty/")]
    log("scanning %d static meshes under %s" % (len(meshes), root))

    lib = None if dry else (load_or_create_library(LOCAL_LIB_DIR, LOCAL_LIB_NAME) if local else load_or_create_library(LIB_DIR, LIB_NAME))
    auto_names = set()
    if lib:
        auto_names = set((EAL.get_metadata_tag(lib, AUTO_TAG) or "").split("|"))
    existing = list(lib.get_editor_property("bindings")) if lib else []
    add = "--add" in sys.argv[1:]
    keep = []
    carried = {}  # --add: scripted bindings the file doesn't mention, or finds no mesh for
    for b in existing:
        tn = str(b.get_editor_property("type_name"))
        key = tn if tn != "None" else "kind:" + str(b.get_editor_property("kind"))
        says = b.get_editor_property("meshes") or b.get_editor_property("absent")
        if says and key not in auto_names:
            keep.append(b)  # edited by hand: leave it
        elif add and says:
            carried[key] = b
    kept_keys = set(str(b.get_editor_property("type_name")) for b in keep)

    new = []
    written = []
    unmatched = []
    for t in spec["types"]:
        if t["name"] in kept_keys:
            continue
        if t.get("absent"):
            log("%-20s <- left out" % t["name"])
            if not dry:
                new.append(make_binding(t["name"], t["kind"], [], {"absent": True}))
            written.append(t["name"])
            continue
        paths = matches(meshes, t["keywords"], int(t.get("variants", MAX_VARIANTS)))
        if paths:
            log("%-20s <- %s" % (t["name"], ", ".join(p.split(".")[-1] for p in paths)))
            if not dry:
                new.append(make_binding(t["name"], t["kind"], paths, t))
            written.append(t["name"])
        else:
            unmatched.append(t["name"])
    for kind, kws in spec["kinds"].items():
        paths = matches(meshes, kws)
        if paths:
            log("%-20s <- %s" % ("(any " + kind + ")", ", ".join(p.split(".")[-1] for p in paths)))
            if not dry:
                new.append(make_binding(None, kind, paths))
                written.append("kind:" + str(kind_enum(kind)))
    if unmatched:
        warn("no mesh for: %s (they use their kind's fallback or a placeholder)" % ", ".join(unmatched))
    if dry:
        log("dry run: library not changed")
        return
    carried = {k: b for k, b in carried.items() if k not in written}
    new += list(carried.values())
    written += list(carried)
    lib.set_editor_property("bindings", keep + new)
    pack = spec.get("pack")
    if pack:
        pp = unreal.AVPackParameters()
        for k, v in pack.items():
            if k.endswith("_collection"):
                v = unreal.load_asset(v)
            elif k.endswith("_param"):
                v = unreal.Name(v)
            pp.set_editor_property(k, v)
        lib.set_editor_property("pack_parameters", pp)
        log("pack parameters set: %s" % ", ".join(sorted(pack)))
    EAL.set_metadata_tag(lib, AUTO_TAG, "|".join(written))
    EAL.save_loaded_asset(lib)
    log("saved %s: %d bindings (%d kept by hand, %d matched)" % (lib.get_path_name(), len(keep) + len(new), len(keep), len(new)))


main()

# Copyright AetherVoxel. All rights reserved.
"""
av_extract_pack.py - takes single meshes and textures out of a Fab project, without its materials.

Run inside the pack's own project (never in the game), e.g. from the command line:
    UnrealEditor-Cmd.exe <pack>.uproject -ExecutePythonScript="<repo>/Tools/Editor/av_extract_pack.py --list=<file.json>"
Add --dry-run to check the list and print what each mesh wears, changing nothing.

The list: {"to": "/Game/ThirdParty/<Pack>", "meshes": [paths], "textures": {path: {"max": 2048, "normal": true}}}.

Every asset is duplicated into "to"; the originals stay as they are. Meshes lose their materials: AVRender draws them with
the look that av_bind_vegetation.py builds from the textures, so none of the pack's shaders are needed. Textures leave the
virtual texture system (the game has none) and get a size limit. Then copy that one folder to the game's Content/ThirdParty.
It ends with an error if a copy still refers to anything else in the pack.
"""

import json
import sys

import unreal

EAL = unreal.EditorAssetLibrary


def log(msg):
    unreal.log("[AetherVoxel] extract: " + msg)


def copy(path, folder, dry):
    if not EAL.does_asset_exist(path):
        raise RuntimeError("not in this project: " + path)
    target = folder + "/" + path.split("/")[-1]
    if dry:
        return EAL.load_asset(path), target
    asset = EAL.load_asset(target) if EAL.does_asset_exist(target) else EAL.duplicate_asset(path, target)
    if not asset:
        raise RuntimeError("could not copy " + path)
    return asset, target


def wears(mesh):
    """Which textures the mesh's own materials use, so the list can be checked against them."""
    for slot in mesh.get_editor_property("static_materials"):
        mat = slot.get_editor_property("material_interface")
        if not mat:
            continue
        used = []
        if isinstance(mat, unreal.MaterialInstanceConstant):
            for v in mat.get_editor_property("texture_parameter_values"):
                tex = v.get_editor_property("parameter_value")
                used.append("%s=%s" % (v.get_editor_property("parameter_info").get_editor_property("name"), tex.get_name() if tex else "none"))
            # The pack's own tints say how much darker or greener it shows its textures than they are.
            for v in mat.get_editor_property("vector_parameter_values"):
                c = v.get_editor_property("parameter_value")
                used.append("%s=(%.3f %.3f %.3f)" % (v.get_editor_property("parameter_info").get_editor_property("name"), c.r, c.g, c.b))
            for v in mat.get_editor_property("scalar_parameter_values"):
                used.append("%s=%.3f" % (v.get_editor_property("parameter_info").get_editor_property("name"), v.get_editor_property("parameter_value")))
        log("  %s: %s: %s" % (mesh.get_name(), mat.get_name(), ", ".join(used) or "no texture of its own"))


def main():
    listed = next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--list=")), None)
    dry = "--dry-run" in sys.argv[1:]
    if not listed:
        raise RuntimeError("--list=<file.json> is missing")
    with open(listed, "r") as f:
        spec = json.load(f)
    to = spec["to"].rstrip("/")
    if not to.startswith("/Game/ThirdParty/"):
        raise RuntimeError("the target must lie under /Game/ThirdParty, which is never committed")
    done = []
    for path in spec["meshes"]:
        mesh, target = copy(path, to, dry)
        source = EAL.load_asset(path)
        wears(source)
        if dry:
            continue
        for i in range(len(mesh.get_editor_property("static_materials"))):
            mesh.set_material(i, None)
        EAL.save_loaded_asset(mesh)
        done.append(target)
        box = mesh.get_bounding_box()
        log("%s: %d slots, %.2f m over the pivot, %.2f m under it" % (target, len(mesh.get_editor_property("static_materials")), box.max.z * 0.01, -box.min.z * 0.01))
    for path, want in spec["textures"].items():
        tex, target = copy(path, to, dry)
        if dry:
            continue
        tex.modify()
        tex.set_editor_property("virtual_texture_streaming", False)
        tex.set_editor_property("max_texture_size", int(want.get("max", 2048)))
        if want.get("normal"):
            tex.set_editor_property("srgb", False)
            tex.set_editor_property("compression_settings", unreal.TextureCompressionSettings.TC_NORMALMAP)
        EAL.save_loaded_asset(tex)
        done.append(target)
        log("%s: at most %d pixels" % (target, int(want.get("max", 2048))))
        unreal.SystemLibrary.collect_garbage()
    registry = unreal.AssetRegistryHelpers.get_asset_registry()
    registry.scan_paths_synchronous([to], True)
    options = unreal.AssetRegistryDependencyOptions(include_soft_package_references=True, include_hard_package_references=True)
    loose = []
    for target in done:
        for dep in registry.get_dependencies(target, options) or []:
            if str(dep).startswith("/Game/") and not str(dep).startswith(to + "/"):
                loose.append("%s -> %s" % (target, dep))
    if loose:
        raise RuntimeError("copies still refer to the pack: " + "; ".join(loose))
    log("dry run: the list is good, nothing changed" if dry else "%d assets in %s, none refers to the rest of the pack" % (len(done), to))


main()

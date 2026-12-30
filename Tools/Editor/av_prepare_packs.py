# Copyright AetherVoxel. All rights reserved.
"""
av_prepare_packs.py - makes the local plant and rock packs Nanite, and fills empty material slots.

Run inside the UE 5.8 editor (-ExecutePythonScript or Output Log > Cmd), with no game running:
    py "D:/AetherVoxel/Tools/Editor/av_prepare_packs.py"              report only, changes nothing
    py "D:/AetherVoxel/Tools/Editor/av_prepare_packs.py" --apply      do it
    ... --root=/Game/ThirdParty                                       every mesh below a folder
                                                                      (default: the bound meshes)
    ... --apply --voxelize                                            also turn plants over 4 m into voxels
                                                                      far away (Nanite Foliage)
    ... --restore                                                     put the original files back

Every .uasset is copied to Saved/AetherVoxel/PackBackup before its first change, and never copied over
again, so --restore always returns the pack as it was bought. Restart the editor after a restore.

  * Nanite is switched on for every mesh whose materials allow it. Translucent surfaces cannot be
    Nanite: those meshes stay as they are and are listed.
  * Plants keep their leaf area far away (shape preservation), or thin crowns would go bald.
  * A slot with no material gets the material instance of the mesh's own folder that fits its name
    best. When none stands out the slot is listed, not guessed.
  * Base materials get the usage flags the game cannot set by itself (see av_check_pack_materials.py).
"""

import os
import re
import shutil
import sys

import unreal

EAL = unreal.EditorAssetLibrary
MEL = unreal.MaterialEditingLibrary
LIBRARIES = ("/Game/AVLocal/DA_AVVegetationLibrary_Local", "/Game/ThirdParty/AVLocal/DA_AVVegetationLibrary_Local", "/Game/AVRender/Vegetation/DA_AVVegetationLibrary")
CONTENT = unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_content_dir())
BACKUP = os.path.join(unreal.Paths.convert_relative_path_to_full(unreal.Paths.project_saved_dir()), "AetherVoxel", "PackBackup")
ROCK_WORDS = ("rock", "cliff", "stone", "boulder", "spire", "pebble", "stump", "trunk", "log")
VOXEL_MIN_HEIGHT = 400.0  # cm
COLLECT_EVERY = 25  # meshes between garbage collections: hundreds of scans do not fit in memory at once


def log(msg):
    unreal.log("[AetherVoxel] packs: " + msg)


def warn(msg):
    unreal.log_warning("[AetherVoxel] packs: " + msg)


def package(path):
    return path.split(".")[0]


def file_of(path):
    return os.path.join(CONTENT, package(path)[len("/Game/"):] + ".uasset")


def back_up(asset):
    """True when a copy of the original exists; without one the asset is not touched."""
    path = package(asset.get_path_name())
    if not path.startswith("/Game/"):
        return False
    src = file_of(path)
    dst = os.path.join(BACKUP, path[len("/Game/"):] + ".uasset")
    if os.path.exists(dst):
        return True
    if not os.path.exists(src):
        return False
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    shutil.copy2(src, dst + ".part")
    os.replace(dst + ".part", dst)  # a half-written copy never counts as a backup
    return True


def restore():
    count = 0
    for folder, _, files in os.walk(BACKUP):
        for name in files:
            if name.endswith(".uasset"):
                src = os.path.join(folder, name)
                shutil.copy2(src, os.path.join(CONTENT, os.path.relpath(src, BACKUP)))
                count += 1
    log("%d original files put back from %s; restart the editor now, without saving" % (count, BACKUP))


def class_name(path):
    return str(EAL.find_asset_data(path).asset_class_path.asset_name)


def mesh_paths(root):
    if root:
        return sorted(package(p) for p in EAL.list_assets(root, recursive=True) if class_name(p) == "StaticMesh")
    found = set()
    for path in LIBRARIES:
        lib = EAL.load_asset(path) if EAL.does_asset_exist(path) else None
        for b in lib.get_editor_property("bindings") if lib else []:
            found.update(package(m.get_path_name()) for m in b.get_editor_property("meshes") if m)
    return sorted(p for p in found if p.startswith("/Game/"))


def blend_mode(material):
    if hasattr(material, "get_blend_mode"):
        return material.get_blend_mode()
    return material.get_base_material().get_editor_property("blend_mode")


def words(name):
    return set(w for w in re.split(r"[^a-z0-9]+", name.lower()) if w and w not in ("sm", "mi", "m", "inst", "material"))


def fitting_instance(mesh_path):
    """The material instance beside the mesh (or one folder up) that shares most words with its name."""
    folder = mesh_path.rsplit("/", 1)[0]
    for where in (folder, folder.rsplit("/", 1)[0]):
        if where.count("/") < 3:  # /Game/Pack: too wide to be "beside the mesh"
            break
        found = sorted(package(p) for p in EAL.list_assets(where, recursive=True) if class_name(p) == "MaterialInstanceConstant")
        if len(found) == 1:
            return found[0]
        if found:
            wanted = words(mesh_path.rsplit("/", 1)[1])
            scored = sorted(((len(wanted & words(p.rsplit("/", 1)[1])), p) for p in found), reverse=True)
            return scored[0][1] if scored[0][0] > scored[1][0] else None
    return None


def set_shape_preservation(settings):
    """The property changed from a flag to an enum between engine versions."""
    enum = getattr(unreal, "NaniteShapePreservation", None)
    if enum and hasattr(enum, "PRESERVE_AREA"):
        try:
            if settings.get_editor_property("shape_preservation") == enum.NONE:
                settings.set_editor_property("shape_preservation", enum.PRESERVE_AREA)
            return
        except Exception:
            pass
    try:
        settings.set_editor_property("preserve_area", True)
    except Exception as e:
        warn("no area preservation in this engine (%s); far crowns may thin out" % e)


def voxelize(mesh, path):
    """
    Far leaves of a tall plant become Nanite voxels instead of thousands of masked cards: Epic's advice
    for forests. True when the mesh changed. Rocks and small plants gain nothing.
    """
    enum = getattr(unreal, "NaniteShapePreservation", None)
    if not enum or not hasattr(enum, "VOXELIZE"):
        return False
    if mesh.get_bounding_box().max.z < VOXEL_MIN_HEIGHT or any(w in path.rsplit("/", 1)[1].lower() for w in ROCK_WORDS):
        return False
    settings = mesh.get_editor_property("nanite_settings")
    if not settings.get_editor_property("enabled") or settings.get_editor_property("shape_preservation") == enum.VOXELIZE:
        return False
    if not back_up(mesh):
        warn("%s has no backup, so it was not voxelized" % path)
        return False
    settings.set_editor_property("shape_preservation", enum.VOXELIZE)
    mesh.set_editor_property("nanite_settings", settings)  # rebuilds the mesh
    log("%s: voxels far away" % path)
    return True


def usages():
    names = (("MATUSAGE_INSTANCED_STATIC_MESHES",), ("MATUSAGE_NANITE",), ("MATUSAGE_VOXELS", "MATUSAGE_NANITE_VOXELS"))
    found = [next((getattr(unreal.MaterialUsage, n) for n in group if hasattr(unreal.MaterialUsage, n)), None) for group in names]
    return [u for u in found if u is not None]


def main():
    if "--restore" in sys.argv[1:]:
        restore()
        return
    apply = "--apply" in sys.argv[1:]
    root = next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--root=")), None)
    paths = mesh_paths(root)
    bases = {}
    total = {"already": 0, "converted": 0, "translucent": 0, "failed": 0, "filled": 0, "empty": 0, "voxels": 0}
    for n, path in enumerate(paths):
        if n % COLLECT_EVERY == COLLECT_EVERY - 1:
            unreal.SystemLibrary.collect_garbage()
        mesh = EAL.load_asset(path)
        if not mesh:
            warn("%s does not load" % path)
            total["failed"] += 1
            continue
        changed = False
        translucent = []
        for i, slot in enumerate(mesh.get_editor_property("static_materials")):
            material = slot.get_editor_property("material_interface")
            if not material:
                pick = fitting_instance(path)
                log("%s slot %d '%s' is empty: %s" % (path, i, slot.get_editor_property("material_slot_name"), pick or "NO CLEAR MATCH, left empty"))
                if not pick:
                    total["empty"] += 1
                    continue
                total["filled"] += 1
                material = EAL.load_asset(pick)
                if apply and back_up(mesh):
                    mesh.set_material(i, material)
                    changed = True
            if blend_mode(material) not in (unreal.BlendMode.BLEND_OPAQUE, unreal.BlendMode.BLEND_MASKED):
                translucent.append(material.get_name())
            base = material.get_base_material()
            if base and base.get_path_name().startswith("/Game/"):
                bases.setdefault(package(base.get_path_name()), path)
        settings = mesh.get_editor_property("nanite_settings")
        if settings.get_editor_property("enabled"):
            total["already"] += 1
        elif translucent:
            total["translucent"] += 1
            warn("%s stays non-Nanite: %s is translucent" % (path, ", ".join(translucent)))
        elif not apply:
            total["converted"] += 1
            log("%s would become Nanite" % path)
        elif not back_up(mesh):
            total["failed"] += 1
            warn("%s has no backup, so it was not changed" % path)
        else:
            settings.set_editor_property("enabled", True)
            if not any(w in path.rsplit("/", 1)[1].lower() for w in ROCK_WORDS):
                set_shape_preservation(settings)
            mesh.set_editor_property("nanite_settings", settings)  # rebuilds the mesh
            changed = True
            total["converted"] += 1
        if apply and "--voxelize" in sys.argv[1:] and voxelize(mesh, path):
            total["voxels"] += 1
            changed = True
        if changed and not EAL.save_loaded_asset(mesh):
            warn("%s could not be saved" % path)
            total["failed"] += 1

    flagged = 0
    for path in sorted(bases):
        material = EAL.load_asset(path)
        lacks = [u for u in usages() if not MEL.has_material_usage(material, u)]
        if not lacks:
            continue
        flagged += 1
        log("%s lacks %s" % (path, ", ".join(str(u) for u in lacks)))
        if apply and back_up(material):
            for u in lacks:
                MEL.set_material_usage(material, u)
            MEL.recompile_material(material)
            EAL.save_loaded_asset(material)
    log("%s: %d meshes, %d already Nanite, %d %s, %d translucent (stay as they are), %d failed; empty slots: %d %s, %d left; %d materials %s flags; %d now voxels far away"
        % ("done" if apply else "REPORT ONLY", len(paths), total["already"], total["converted"], "converted" if apply else "to convert", total["translucent"],
           total["failed"], total["filled"], "filled" if apply else "to fill", total["empty"], flagged, "given" if apply else "missing", total["voxels"]))


main()

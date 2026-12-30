# Copyright AetherVoxel. All rights reserved.
"""
av_check_pack_materials.py - why a pack's plants draw in the engine's grey checker, and the repair.

The checker is Unreal's default material. A mesh gets it in -game when a slot is empty or its material
is gone, when the material does not compile, or when the material was never flagged for the way we
draw it: the editor switches those usage flags on by itself, the game cannot. AVRender draws plants as
instances, most of them Nanite.

Run inside the UE 5.8 editor (Output Log > Cmd, or -ExecutePythonScript):
    py "D:/AetherVoxel/Tools/Editor/av_check_pack_materials.py" [--fix] [--root=/Game/Some/Folder]
Without --root it checks every mesh bound in the vegetation libraries. It only reports; --fix sets the
missing flags and saves those materials. They belong to the local packs (gitignored), and the flags are
the ones the editor would set. Slots with no material can't be repaired here: the log names them.
"""

import sys

import unreal

EAL = unreal.EditorAssetLibrary
MEL = unreal.MaterialEditingLibrary
LIBRARIES = ("/Game/AVLocal/DA_AVVegetationLibrary_Local", "/Game/ThirdParty/AVLocal/DA_AVVegetationLibrary_Local", "/Game/AVRender/Vegetation/DA_AVVegetationLibrary")


def log(msg):
    unreal.log("[AetherVoxel] packs: " + msg)


def warn(msg):
    unreal.log_warning("[AetherVoxel] packs: " + msg)


def usage(*names):
    """The first of these MaterialUsage names this engine has (they come and go between versions)."""
    for n in names:
        if hasattr(unreal.MaterialUsage, n):
            return getattr(unreal.MaterialUsage, n)
    warn("no MaterialUsage %s in this engine; it has: %s" % ("/".join(names), ", ".join(n for n in dir(unreal.MaterialUsage) if n.startswith("MATUSAGE"))))
    return None


def bound_meshes():
    found = {}
    for path in LIBRARIES:
        lib = EAL.load_asset(path) if EAL.does_asset_exist(path) else None
        if not lib:
            continue
        for b in lib.get_editor_property("bindings"):
            for m in b.get_editor_property("meshes"):
                if m:
                    found.setdefault(m.get_path_name(), (m, str(b.get_editor_property("type_name"))))
                else:
                    warn("%s: a bound mesh is missing" % b.get_editor_property("type_name"))
    return found


def folder_meshes(root):
    found = {}
    for path in EAL.list_assets(root, recursive=True):
        data = EAL.find_asset_data(path)
        if str(data.asset_class_path.asset_name) == "StaticMesh":
            m = data.get_asset()
            found[m.get_path_name()] = (m, "")
    return found


def is_nanite(mesh):
    try:
        return bool(mesh.get_editor_property("nanite_settings").get_editor_property("enabled"))
    except Exception:  # renamed property: assume it is, an extra flag only costs shader compiling
        return True


def main():
    fix = "--fix" in sys.argv[1:]
    root = next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("--root=")), None)
    meshes = folder_meshes(root) if root else bound_meshes()
    instanced = usage("MATUSAGE_INSTANCED_STATIC_MESHES")
    nanite = usage("MATUSAGE_NANITE")
    voxels = usage("MATUSAGE_VOXELS", "MATUSAGE_NANITE_VOXELS")  # Nanite foliage far away
    want = {}  # base material path -> (material, usages, one mesh that needs it)
    empty = 0
    for path in sorted(meshes):
        mesh, type_name = meshes[path]
        flat = is_nanite(mesh)
        slots = mesh.get_editor_property("static_materials")
        names = []
        for i, slot in enumerate(slots):
            mi = slot.get_editor_property("material_interface")
            base = mi.get_base_material() if mi else None
            slot_name = str(slot.get_editor_property("material_slot_name"))
            if not base or base.get_path_name().startswith("/Engine/"):
                empty += 1
                warn("%s slot %d '%s' (%s): %s" % (mesh.get_name(), i, slot_name, type_name,
                                                  "NO MATERIAL" if not mi else "material %s falls back to %s" % (mi.get_path_name(), base.get_path_name() if base else "nothing")))
                names.append("NONE")
                continue
            names.append("%s < %s" % (mi.get_name(), base.get_name()))
            entry = want.setdefault(base.get_path_name(), (base, set(), mesh.get_name()))
            entry[1].update(u for u in ((instanced, nanite, voxels) if flat else (instanced,)) if u is not None)
        log("%s [%s] nanite %s: %s" % (path.split(".")[0], type_name, "on" if flat else "off", "; ".join(names) or "NO SLOTS"))
        if not slots:
            empty += 1

    missing = 0
    fixed = 0
    for path in sorted(want):
        mat, usages, example = want[path]
        lacks = [u for u in sorted(usages, key=str) if not MEL.has_material_usage(mat, u)]
        if not lacks:
            continue
        missing += 1
        warn("%s lacks %s (used by %s)" % (path.split(".")[0], ", ".join(str(u) for u in lacks), example))
        if fix:
            for u in lacks:
                MEL.set_material_usage(mat, u)
            still = [str(u) for u in lacks if not MEL.has_material_usage(mat, u)]
            if still:
                warn("%s did not accept %s" % (path, ", ".join(still)))
                continue
            MEL.recompile_material(mat)
            fixed += 1 if EAL.save_loaded_asset(mat) else 0
    log("%d meshes, %d base materials; %d slots without a material, %d materials with missing flags%s"
        % (len(meshes), len(want), empty, missing, ", %d repaired and saved" % fixed if fix else (" (run again with --fix)" if missing else "")))


main()

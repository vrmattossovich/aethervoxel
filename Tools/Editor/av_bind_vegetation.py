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
/Game/ThirdParty/AVLocal/DA_AVVegetationLibrary_Local, which AVRender prefers when it exists
(UAVRenderSettings::LocalVegetationLibrary) and ignores when it is missing.
    py "D:/AetherVoxel/Tools/Editor/av_bind_vegetation.py" --local [--keywords file.json]
Add --add to replace only the types the file lists and keep every other binding, scripted ones too.
--keywords names a keyword file (same layout as av_vegetation_keywords.json). With --local it is
the ONLY spec used, so a pack only replaces the types it lists (no kind fallbacks unless it lists
"kinds"): a conifer pack must not turn every placeholder tree on the planet into its dead tree.
Without --local it is merged in front of the shared keywords. Keep pack-specific keyword files
next to the pack under Content/ThirdParty, not in the repo. A type may also give "scale", "cull"
(m), "sink" (m), "shadow" (true/false) and "variants" (how many meshes at most) for its binding, and the file may give "pack" (FAVPackParameters fields).
"""

import json
import os
import sys

import unreal

HERE = os.path.dirname(os.path.abspath(__file__))
LIB_DIR = "/Game/AVRender/Vegetation"
LIB_NAME = "DA_AVVegetationLibrary"
LOCAL_LIB_DIR = "/Game/ThirdParty/AVLocal"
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
        if pkg.startswith("/Game/AVRender") or pkg.startswith(LOCAL_LIB_DIR):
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
            base["keywords"] = t["keywords"] + [k for k in base["keywords"] if k not in t["keywords"]]
            for key in ("scale", "cull", "sink", "shadow"):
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
        if b.get_editor_property("meshes") and key not in auto_names:
            keep.append(b)  # edited by hand: leave it
        elif add and b.get_editor_property("meshes"):
            carried[key] = b
    kept_keys = set(str(b.get_editor_property("type_name")) for b in keep)

    new = []
    written = []
    unmatched = []
    for t in spec["types"]:
        if t["name"] in kept_keys:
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

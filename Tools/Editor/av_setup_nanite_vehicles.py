# Copyright AetherVoxel. All rights reserved.
"""
av_setup_nanite_vehicles.py - bakes the generated aircraft, saucer and rocket into Nanite meshes.

Run inside the Unreal Editor, after av_setup_vehicles.py, av_setup_saucer.py and av_setup_rocket.py
(they give the materials the flag Nanite needs), and again whenever a vehicle's shape changes:
    py "D:/AetherVoxel/Tools/Editor/av_setup_nanite_vehicles.py"

Each vehicle is placed in the open level for a moment, which builds its geometry, and removed again;
the level is not saved. The meshes go to /Game/AVFlight/Vehicles/Nanite, named after a checksum of
their geometry (AVNaniteTwins.h), so unchanged parts are kept and stale ones are never drawn.
Without them the vehicles are drawn as before.
"""

import unreal

FOLDER = "/Game/AVFlight/Vehicles/Nanite"
EAL = unreal.EditorAssetLibrary


def main():
    if not hasattr(unreal, "AVNaniteTwinBaker"):
        unreal.log_error("[AetherVoxel] AVNaniteTwinBaker is missing: build the C++ first.")
        return
    if not EAL.does_directory_exist(FOLDER):
        EAL.make_directory(FOLDER)
    actors = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
    for cls in (unreal.AVAircraft, unreal.AVSaucer, unreal.AVRocket):
        actor = actors.spawn_actor_from_class(cls, unreal.Vector(0.0, 0.0, 0.0), transient=True)
        if not actor:
            unreal.log_warning("[AetherVoxel] could not place a %s" % cls.__name__)
            continue
        try:
            meshes = unreal.AVNaniteTwinBaker.bake_actor(actor)
            for mesh in meshes:
                EAL.save_loaded_asset(mesh)
            unreal.log("[AetherVoxel] %s: %d new Nanite parts" % (cls.__name__, len(meshes)))
        finally:
            actors.destroy_actor(actor)


main()

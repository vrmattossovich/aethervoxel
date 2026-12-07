# Copyright AetherVoxel. All rights reserved.
"""
av_setup_flight.py - creates the AVFlight editor assets (WS5). Optional: the game flies without
them (AAVAircraft builds its placeholder airframe and default key bindings in C++, and
UAVFlightSubsystem spawns the native class when no Blueprint exists). Run it to get assets that
designers can tune and reskin.

Run inside the Unreal Editor (Python Editor Script Plugin enabled):
    py "D:/AetherVoxel/Tools/Editor/av_setup_flight.py"
or headless:
    UnrealEditor-Cmd.exe AetherVoxel.uproject -ExecutePythonScript="Tools/Editor/av_setup_flight.py" -unattended -nullrhi -nosplash

Creates (skips anything that already exists, so it is safe to re-run):
  /Game/AVFlight/DA_AVAircraft_LightSport   UAVAircraftSpec with the built-in light sport values
  /Game/AVFlight/BP_AVAircraft              parent AAVAircraft, Spec = the data asset above
                                            (AV.Flight.AircraftClass points here by default)
"""

import unreal

AT = unreal.AssetToolsHelpers.get_asset_tools()
EAL = unreal.EditorAssetLibrary
DIR = "/Game/AVFlight"


def log(msg):
    unreal.log("[AV flight assets] " + msg)


def make_spec():
    path = DIR + "/DA_AVAircraft_LightSport"
    if EAL.does_asset_exist(path):
        return EAL.load_asset(path)
    factory = unreal.DataAssetFactory()
    factory.set_editor_property("data_asset_class", unreal.AVAircraftSpec.static_class())
    asset = AT.create_asset("DA_AVAircraft_LightSport", DIR, unreal.AVAircraftSpec, factory)
    EAL.save_loaded_asset(asset)
    log("created " + path)
    return asset


def make_aircraft_bp(spec):
    path = DIR + "/BP_AVAircraft"
    if EAL.does_asset_exist(path):
        bp = EAL.load_asset(path)
    else:
        f = unreal.BlueprintFactory()
        f.set_editor_property("parent_class", unreal.AVAircraft.static_class())
        bp = AT.create_asset("BP_AVAircraft", DIR, unreal.Blueprint, f)
        log("created " + path)
    unreal.BlueprintEditorLibrary.compile_blueprint(bp)
    cdo = unreal.get_default_object(unreal.BlueprintEditorLibrary.generated_class(bp))
    if cdo.get_editor_property("spec") is None:
        cdo.set_editor_property("spec", spec)
    unreal.BlueprintEditorLibrary.compile_blueprint(bp)
    EAL.save_loaded_asset(bp)
    return bp


def main():
    spec = make_spec()
    make_aircraft_bp(spec)
    log("done. In game: walk up to the aircraft and press E to board.")


main()

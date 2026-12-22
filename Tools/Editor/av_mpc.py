# Copyright AetherVoxel. All rights reserved.
"""
av_mpc.py - the shared sky/weather Material Parameter Collection (MPC_AVSky).

Imported by av_setup_sky.py and av_setup_environment.py (no side effects on import). UAVSkySubsystem
writes these every frame; the cloud, star, precipitation and terrain materials read them.

  Vectors
    PlanetCentre     engine cm of the active body's centre (xyz), bottom radius in cm (w)
    CloudLayer       layer base m, thickness m, cover offset, extinction per m
    CloudWind        wind drift of the cloud detail noise, m (wrapped to 51.2 km)
    CloudTint        cloud albedo (archetype)
    FrameToSystemX/Y/Z  columns of the frame-local -> System rotation (stars stay fixed in space)
    SunDirection     unit star direction (frame-local = engine axes), w = daylight 0..1
    StarParams       visibility, brightness, airmass (density / Earth), cloud cover at camera
    Weather          ground wetness, snow cover, precipitation, dust (camera)
    Wind             surface wind at the camera, engine axes m/s (xyz), gustiness (w): foliage sway
    GasLook          gas giants: cloud-deck tint from the body's cloud-top map (x amount, y 1/zone albedo, z saturation)
    Trail*       snow/sand/grass trails (UAVSurfaceTrailSubsystem); listed in av_trails.py
  Scalars
    Lightning        lightning glow luminance (flash x fraction of the sun)
    RainGlow         luminance of rain curtains under the deck (diffuse daylight they scatter)
    HzDebug          AV.Hazards.DebugPaint: luminance of the flat magenta disaster volumes (0 = off)

Parameters are added if missing and never deleted, so their GUIDs (which materials reference)
survive re-runs.
"""

import os
import sys

import unreal

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)
import av_trails  # noqa: E402  (trail parameters live with the trail system)

MAT_DIR = "/Game/AVRender/Materials"
MPC_NAME = "MPC_AVSky"
MPC_PATH = MAT_DIR + "/" + MPC_NAME

VECTORS = {
    "PlanetCentre": (0.0, 0.0, -50000000.0, 50000000.0),
    "CloudLayer": (1500.0, 8000.0, 0.0, 0.035),
    "CloudWind": (0.0, 0.0, 0.0, 0.0),
    "CloudTint": (1.0, 1.0, 1.0, 1.0),
    "FrameToSystemX": (1.0, 0.0, 0.0, 0.0),
    "FrameToSystemY": (0.0, 1.0, 0.0, 0.0),
    "FrameToSystemZ": (0.0, 0.0, 1.0, 0.0),
    "SunDirection": (0.0, 0.0, 1.0, 1.0),
    "StarParams": (0.0, 1.0, 1.0, 0.0),
    "Weather": (0.0, 0.0, 0.0, 0.0),
    "Wind": (0.0, 0.0, 0.0, 0.0),
    "GasLook": (0.0, 1.0, 0.45, 0.0),
}
VECTORS.update(av_trails.MPC_VECTORS)
# Disaster volumes raymarched by M_AVClouds: 4 volumes x 4 vectors (UAVHazardSubsystem::GetCloudVolumes).
VECTORS.update({"HzVol%d" % i: (0.0, 0.0, 0.0, 0.0) for i in range(16)})
SCALARS = {
    "Lightning": 0.0,
    "RainGlow": 0.0,
    "HzDebug": 0.0,
}


def ensure_sky_mpc():
    eal = unreal.EditorAssetLibrary
    if not eal.does_directory_exist(MAT_DIR):
        eal.make_directory(MAT_DIR)
    if eal.does_asset_exist(MPC_PATH):
        mpc = eal.load_asset(MPC_PATH)
    else:
        tools = unreal.AssetToolsHelpers.get_asset_tools()
        mpc = tools.create_asset(MPC_NAME, MAT_DIR, unreal.MaterialParameterCollection,
                                 unreal.MaterialParameterCollectionFactoryNew())
    vectors = list(mpc.get_editor_property("vector_parameters"))
    scalars = list(mpc.get_editor_property("scalar_parameters"))
    have_v = {str(p.get_editor_property("parameter_name")) for p in vectors}
    have_s = {str(p.get_editor_property("parameter_name")) for p in scalars}
    changed = False
    for name, v in VECTORS.items():
        if name not in have_v:
            p = unreal.CollectionVectorParameter()
            p.set_editor_property("parameter_name", name)
            p.set_editor_property("default_value", unreal.LinearColor(*v))
            vectors.append(p)
            changed = True
    for name, v in SCALARS.items():
        if name not in have_s:
            p = unreal.CollectionScalarParameter()
            p.set_editor_property("parameter_name", name)
            p.set_editor_property("default_value", v)
            scalars.append(p)
            changed = True
    if changed:
        mpc.set_editor_property("vector_parameters", vectors)
        mpc.set_editor_property("scalar_parameters", scalars)
        eal.save_loaded_asset(mpc)
        unreal.log("[AetherVoxel] MPC_AVSky parameters updated")
    return mpc


def collection_param(mel, mat, mpc, name, x, y):
    """A Collection Parameter node reading one MPC_AVSky value."""
    e = mel.create_material_expression(mat, unreal.MaterialExpressionCollectionParameter, x, y)
    e.set_editor_property("collection", mpc)
    e.set_editor_property("parameter_name", name)
    return e

"""Creates the M0 editor assets that are binary .uasset/.umap files and so can't live as text.

Run once on a machine with the project built (Development Editor):

    UnrealEditor-Cmd.exe AetherVoxel.uproject -EnablePlugins=PythonScriptPlugin
        -ExecutePythonScript="Tools/Editor/create_m0_assets.py" -unattended -nullrhi -nosplash

Creates (skips anything that already exists, so it is safe to re-run):
  /Game/Input/IA_Move, IA_Look, IA_Jump, IA_Sprint, IA_Interact, IA_Thrust, IMC_Player
  /Game/Blueprints/BP_AVPlayer          (parent AAVPlayerCharacter, input assigned)
  /Game/Blueprints/GM_Sandbox           (default pawn BP_AVPlayer)
  /Game/Blueprints/GM_VoxelDebug        (default pawn AVVoxelDebugPawn)
  /Game/Maps/Sandbox                    (M0 bring-up level, GameMode GM_Sandbox)
  /Game/Maps/VoxelDebug                 (same level, GameMode GM_VoxelDebug, for WS1 checks)

See Docs/M0.md and Plugins/AVPlayer/README.md for what each is for.
"""

import unreal

AT = unreal.AssetToolsHelpers.get_asset_tools()
EAL = unreal.EditorAssetLibrary


def log(msg):
    unreal.log("[AV M0 assets] " + msg)


def exists(path):
    return EAL.does_asset_exist(path)


def load(path):
    return EAL.load_asset(path)


# --------------------------------------------------------------------------- input

def make_action(name, value_type):
    path = "/Game/Input/" + name
    if exists(path):
        return load(path)
    a = AT.create_asset(name, "/Game/Input", unreal.InputAction, unreal.InputAction_Factory())
    a.set_editor_property("value_type", value_type)
    EAL.save_loaded_asset(a)
    log("created " + path)
    return a


def key(name):
    k = unreal.Key()
    k.set_editor_property("key_name", name)
    return k


def swizzle_yxz(outer):
    m = unreal.new_object(unreal.InputModifierSwizzleAxis, outer)
    m.set_editor_property("order", unreal.InputAxisSwizzle.YXZ)
    return m


def negate(outer):
    return unreal.new_object(unreal.InputModifierNegate, outer)


def make_imc(actions):
    path = "/Game/Input/IMC_Player"
    if exists(path):
        return load(path)
    imc = AT.create_asset("IMC_Player", "/Game/Input", unreal.InputMappingContext, unreal.InputMappingContext_Factory())

    # (action, key, modifier factories). Move: X = right, Y = forward (AAVPlayerCharacter).
    # Look: mouse up is +Y and the character treats +Y as look up, so no Negate (non-inverted).
    rows = [
        ("IA_Move", "W", [swizzle_yxz]),
        ("IA_Move", "S", [swizzle_yxz, negate]),
        ("IA_Move", "A", [negate]),
        ("IA_Move", "D", []),
        ("IA_Look", "Mouse2D", []),
        ("IA_Jump", "SpaceBar", []),
        ("IA_Sprint", "LeftShift", []),
        ("IA_Interact", "E", []),
        ("IA_Thrust", "SpaceBar", []),
        ("IA_Thrust", "LeftControl", [negate]),
    ]
    for action_name, key_name, _ in rows:
        imc.map_key(actions[action_name], key(key_name))

    # map_key hands Python a copy, so add modifiers by rewriting the stored mapping array.
    # Modifiers are instanced sub-objects: they must be outered to the IMC or they are not saved.
    data = imc.get_editor_property("default_key_mappings")
    mappings = list(data.get_editor_property("mappings"))
    for i, (_, _, mods) in enumerate(rows):
        if mods:
            m = mappings[i]
            m.set_editor_property("modifiers", [f(imc) for f in mods])
            mappings[i] = m
    data.set_editor_property("mappings", mappings)
    imc.set_editor_property("default_key_mappings", data)

    EAL.save_loaded_asset(imc)
    log("created " + path + " with %d mappings" % len(mappings))
    return imc


# --------------------------------------------------------------------------- blueprints

def make_bp(name, parent_class):
    path = "/Game/Blueprints/" + name
    if exists(path):
        return load(path)
    f = unreal.BlueprintFactory()
    f.set_editor_property("parent_class", parent_class)
    bp = AT.create_asset(name, "/Game/Blueprints", unreal.Blueprint, f)
    unreal.BlueprintEditorLibrary.compile_blueprint(bp)
    log("created " + path)
    return bp


def cdo(bp):
    return unreal.get_default_object(unreal.BlueprintEditorLibrary.generated_class(bp))


def finish_bp(bp):
    unreal.BlueprintEditorLibrary.compile_blueprint(bp)
    EAL.save_loaded_asset(bp)


# --------------------------------------------------------------------------- levels

def spawn(cls, location, rotation=unreal.Rotator(0, 0, 0)):
    return unreal.get_editor_subsystem(unreal.EditorActorSubsystem).spawn_actor_from_class(cls, location, rotation)


def make_level(path, game_mode_class):
    if exists(path):
        log(path + " exists, skipped")
        return
    les = unreal.get_editor_subsystem(unreal.LevelEditorSubsystem)
    try:
        ok = les.new_level(path, False)  # not a World Partition level: one small persistent level
    except TypeError:
        ok = les.new_level(path)
    if not ok:
        unreal.log_error("[AV M0 assets] could not create " + path)
        return

    # Engine origin sits on the home planet's north pole (frame-local (0, 0, 500 km)).
    spawn(unreal.PlayerStart, unreal.Vector(0, 0, 200))

    sun = spawn(unreal.DirectionalLight, unreal.Vector(0, 0, 1000), unreal.Rotator(0, -40, 30))
    sun.get_component_by_class(unreal.DirectionalLightComponent).set_editor_property("atmosphere_sun_light", True)

    sky = spawn(unreal.SkyAtmosphere, unreal.Vector(0, 0, 0))
    sky.get_component_by_class(unreal.SkyAtmosphereComponent).set_editor_property("bottom_radius", 500.0)  # km

    skylight = spawn(unreal.SkyLight, unreal.Vector(0, 0, 500))
    slc = skylight.get_component_by_class(unreal.SkyLightComponent)
    slc.set_editor_property("real_time_capture", True)
    slc.set_editor_property("mobility", unreal.ComponentMobility.MOVABLE)

    spawn(unreal.ExponentialHeightFog, unreal.Vector(0, 0, 0))

    world = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem).get_editor_world()
    world.get_world_settings().set_editor_property("default_game_mode", game_mode_class)

    les.save_current_level()
    log("created " + path)


# --------------------------------------------------------------------------- main

def main():
    actions = {
        "IA_Move": make_action("IA_Move", unreal.InputActionValueType.AXIS2D),
        "IA_Look": make_action("IA_Look", unreal.InputActionValueType.AXIS2D),
        "IA_Jump": make_action("IA_Jump", unreal.InputActionValueType.BOOLEAN),
        "IA_Sprint": make_action("IA_Sprint", unreal.InputActionValueType.BOOLEAN),
        "IA_Interact": make_action("IA_Interact", unreal.InputActionValueType.BOOLEAN),
        "IA_Thrust": make_action("IA_Thrust", unreal.InputActionValueType.AXIS1D),
    }
    imc = make_imc(actions)

    player = make_bp("BP_AVPlayer", unreal.AVPlayerCharacter.static_class())
    d = cdo(player)
    d.set_editor_property("default_mapping_context", imc)
    d.set_editor_property("move_action", actions["IA_Move"])
    d.set_editor_property("look_action", actions["IA_Look"])
    d.set_editor_property("jump_action", actions["IA_Jump"])
    d.set_editor_property("sprint_action", actions["IA_Sprint"])
    d.set_editor_property("interact_action", actions["IA_Interact"])
    d.set_editor_property("vertical_thrust_action", actions["IA_Thrust"])
    finish_bp(player)

    gm = make_bp("GM_Sandbox", unreal.GameModeBase.static_class())
    cdo(gm).set_editor_property("default_pawn_class", unreal.BlueprintEditorLibrary.generated_class(player))
    finish_bp(gm)

    gm_dbg = make_bp("GM_VoxelDebug", unreal.GameModeBase.static_class())
    cdo(gm_dbg).set_editor_property("default_pawn_class", unreal.AVVoxelDebugPawn.static_class())
    finish_bp(gm_dbg)

    make_level("/Game/Maps/VoxelDebug", unreal.BlueprintEditorLibrary.generated_class(gm_dbg))
    make_level("/Game/Maps/Sandbox", unreal.BlueprintEditorLibrary.generated_class(gm))
    log("done")


main()

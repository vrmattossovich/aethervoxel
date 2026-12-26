# AetherVoxel

First-person exploration and flight across seamless, 500 km+ voxel planets, with interplanetary
travel and an in-world 432 Hz radio. Unreal Engine 5.8, C++ core, Blueprints for content wiring,
Data Assets for tunables.

Specification: [Foundation Architecture (Phases 1–3)](https://claude.ai/artifact/MdXsAYWUYNKBY4opyJeYFP).

## Layout

| Path | What |
| --- | --- |
| `Plugins/AVCore` | Coordinates, frames, SOI handoff, rebasing, universal clock, event bus, service registry, contracts, stubs, debug hooks |
| `Plugins/AV*` | One feature plugin per workstream. Depends on `AVCore` and the engine only |
| `Plugins/AVCore/Source/AVCore/Public/Pure` | Engine-independent double-precision math and the shared M0 test cases |
| `Source/AetherVoxel` | Game module: the composition root |
| `Tools/CoreMathTests` | Runs the pure test cases without Unreal (CI) |
| `Tools/PlanetGenTests` | AVPlanetGen tests, benchmark and preview renderer without Unreal (CI); see `Docs/WS2.md` |
| `Tools/PlanetMap` | Makes the home planet's terrain map (`Content/AVPlanets/Aster.avmap`); see `Docs/HomeMap.md` |
| `Tools/check_plugin_deps.py` | Fails CI if a feature plugin depends on another |
| `Docs/M0.md` | M0 gate and editor bring-up steps |
| `Docs/THREADS.md` | Parallel workstream split and what each one starts from |
| `Docs/SeaLife.md` | The living sea: reefs, kelp, fish and sharks (`AVLife`); pure tests in `Plugins/AVLife/Tests` |
| `Docs/WS1.md` | Voxel engine: lattice, seams, streaming, edits, budgets |
| `Plugins/AVFlight/README.md` | Flight: aircraft, cockpit bus, landing gear, boarding; pure tests in `Plugins/AVFlight/Tests/FlightMathTests` |

## Rules every workstream follows

1. **Dependency rule.** Feature plugins include only `AVCore` and engine headers. Cross-plugin
   communication goes through `AVCore/Public/Contracts`, `UAVServiceRegistry` and `UAVEventBus`.
   A contract or event that two plugins share lives in `AVCore`.
2. **Coordinates.** Engine space is centimetres and changes on rebase. Frame-local space is metres
   in the active body's rotating frame and never changes on rebase. Generation and saves use
   frame-local. Convert only through `UAVFrameSubsystem` and `AVCoreConversions.h`.
3. **Time.** Universal time comes from `UAVUniversalClockSubsystem`. Fixed-rate simulation
   subscribes to `OnFixedStep` (120 Hz); nothing reads wall-clock time.
4. **Determinism.** Generation is a pure function of `(seed, frame-local position, lod)`.
   Use `AV::HashLattice`, never `rand()` or `std::hash`.
5. **Every planet is its own world.** Biomes, vegetation, climate and gameplay possibilities are
   data on a planet archetype, never hard-coded in generation.

## Build and test

```bash
# Pure core tests, no Unreal needed (what CI runs)
cmake -S Tools/CoreMathTests -B Build/CoreMathTests -DCMAKE_BUILD_TYPE=Release
cmake --build Build/CoreMathTests && ctest --test-dir Build/CoreMathTests --output-on-failure

# Dependency rule
python3 Tools/check_plugin_deps.py

# Unreal automation tests (with UE 5.8 installed)
UnrealEditor-Cmd AetherVoxel.uproject -ExecCmds="Automation RunTests AetherVoxel.Core;Quit" -unattended -nullrhi
```

Debug console: `AV.Debug.Overlay 1`, `AV.Clock.Warp <x>`, `AV.Frames.Handoff <FrameId>`,
`stat AetherVoxel`, `csvprofile start|stop`.

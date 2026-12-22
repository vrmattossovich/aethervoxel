# Parallel workstreams

WS0 (this repository's `AVCore`) is in place, so every stream below starts from contracts and
stubs, not from another stream's code. One thread per workstream. Each thread works only inside its
own plugin folder, plus `Content/<Plugin>/` for assets.

**Rules for every thread**
- Read `README.md` (five rules) and the [architecture doc](https://claude.ai/artifact/MdXsAYWUYNKBY4opyJeYFP) first.
- Dependency rule: include only `AVCore` and engine headers. `python3 Tools/check_plugin_deps.py` must pass.
- Need a new shared type, contract or event? Propose it as a small PR to `AVCore` first (WS0 owner
  reviews). Never reach into another plugin.
- Register real implementations in `UAVServiceRegistry` at priority `>= 0`; the WS0 stubs sit at `-100`
  and step aside automatically.
- Branch `ws<N>/<topic>`, one PR per deliverable, CI green before review.
- Add your own overlay lines through `UAVDebugSubsystem::OnCollectOverlayLines` and stats under
  `STATGROUP_AetherVoxel`.

## Wave 1: start now

### WS1 Voxel engine (`AVVoxel`)
- **Consumes:** `IAVDensitySource` (per body, from the registry), `IAVStreamingFocus`, `FAVFrameHandoffEvent`, `FAVOriginRebasedEvent`.
- **Builds:** cube-sphere face octrees (1,024 km root, 32³ chunks, 0.5 m at LOD 0), compressed chunk storage, Surface Nets mesher with Transvoxel transition cells, screen-space-error LOD with hysteresis, streaming director with velocity look-ahead and per-frame budgets, async collision cooking, delta persistence keyed by `(body, face, octree path)`.
- **Develops against:** the WS0 sphere stub (500 km, 2 m seeded bumps).
- **First deliverable:** the home planet streamed and LOD'd around a flying debug pawn, no seams, game-thread streaming work under 1.5 ms/frame, overlay shows chunk counts and queue depth.

### WS2 Planet generation (`AVPlanetGen`)
- **Provides:** `IAVDensitySource` per body.
- **Builds:** `UAVPlanetArchetype` data asset (climate model, biome palette, vegetation sets, gas-world variants, per-world possibilities), noise library (fBm, ridged, domain warp, analytic derivatives), planet fields (continents, temperature, moisture), biome lookup, strata, caves, landmark SDF stamps, an in-editor preview (equirectangular height and biome maps, cross-section slice).
- **Develops against:** nothing; the preview tool needs no streaming.
- **First deliverable:** a temperate home-planet archetype (forest, rainforest, desert, ocean) and an airless moon archetype, golden-hash determinism tests per planet seed.
- **Rule:** every planet is its own world. No biome or vegetation is hard-coded.

### WS4 Player (`AVPlayer`)
- **Consumes:** `IAVEnvironmentQuery` (gravity), `IAVInteractable`.
- **Provides:** `IAVStreamingFocus` and `IAVListenerContextProvider` while on foot; carries a `UAVFrameAnchorComponent` with `bIsFocus`.
- **Builds:** `UCharacterMovementComponent` subclass with per-tick `SetGravityDirection`, acceleration curves, coyote time and jump buffer, spring-damper camera rig, state machine (Grounded, Airborne, Swimming, ZeroG, Seated, Ladder), interaction trace and prompts, suit readouts (g, pressure, temperature, O₂).
- **Develops against:** the WS0 environment stub on the 500 km test sphere.
- **First deliverable:** walk, run and jump anywhere on the sphere (including the "south pole" upside down in engine space), tuned feel exposed as curves.

## Wave 2: start when Wave 1 has its first PR merged

### WS3 Rendering and atmosphere (`AVRender`)
- **Consumes:** frames (sun direction from the active `FrameState`), `IAVEnvironmentQuery`.
- **Builds:** triplanar terrain master material with texture arrays, height blending and macro variation; per-planet Sky Atmosphere and Volumetric Clouds driven by archetype data; spherical ocean; weather map and precipitation; post-processing and visor layer.
- **First deliverable:** ground-to-orbit sky and clouds on the home planet, terrain material on WS1 meshes.

### WS5 Flight (`AVFlight`)
- **Consumes:** `IAVEnvironmentQuery` (gravity, air density), `UAVUniversalClockSubsystem::OnFixedStep` (120 Hz).
- **Provides:** `IAVCockpitBus`, `FAVCockpitStateEvent`, `IAVStreamingFocus` (2–5 s look-ahead) and `IAVListenerContextProvider` while seated.
- **Builds:** 6-DOF rigid body, surface aerodynamics (Cl/Cd vs AoA, ½ρv²), thrust vs ρ, RCS for vacuum, fly-by-wire assist levels, raycast landing gear, foot-to-seat transition with the ship interior sub-frame, cockpit instruments on the data bus.
- **First deliverable:** one aircraft takes off, flies and lands on the home planet; stall speed rises with altitude.

## Wave 3: after WS1 + WS5 first deliverables

### WS6 Orbital and travel (`AVOrbital`)
- **Provides:** `IAVFrameSource` implementations (Kepler rails) to `UAVFrameSubsystem`; disables `AV.Stubs.TestSystem`.
- **Builds:** Kepler propagation, patched conics for ships, SOI handoffs end to end, cruise drive, time warp, fast high-altitude flight mode for 500 km+ worlds.
- **First deliverable:** ground → orbit → moon transfer with automated handoff round-trip tests.

### WS7 Audio and 432 Hz radio (`AVAudio`)
- **Consumes:** `IAVListenerContextProvider`, `FAVCockpitStateEvent`, `IAVEnvironmentQuery`, universal time.
- **Builds:** broadcast timelines derived from universal time, channel assets, MetaSounds generative channel on an A4 = 432 Hz tuning table, equal-power crossfade with tuning static, helmet/cockpit/open-air chains with cabin-seal muffling, distance and air absorption, Doppler, re-entry blackout.
- **First deliverable:** two channels, crossfade, cockpit muffling, tuning-table tests.

## Wave 4

### WS8 UI and UX (`AVUI`)
- **Consumes:** `IAVCockpitBus`, `FAVCockpitStateEvent`, the other contracts.
- **Builds:** HUD, suit readouts, radio wheel, menus, settings.
- **First deliverable:** HUD and radio UI on live cockpit data.

## Wave 5

### WS9 Living sea (`AVLife`)
- **Consumes:** `IAVPlanetSurface` (bed, climate, fauna list), `IAVWaterQuery`.
- **Provides:** `IAVVegetationMeshProvider` (generated corals, kelp, seagrass) to AVRender.
- **Builds:** species library, school / shark / glider simulation, instanced drawing. See `Docs/SeaLife.md`.

## Integration

All streams integrate continuously in `Content/Maps/Sandbox` behind console-variable feature flags.
The nightly soak (ground → orbit → moon → back) is owned by WS0 and lands with WS6.

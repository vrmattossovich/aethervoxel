# Footprints, tracks and trampled grass (snow, sand, grass)

Feet, wheels, landing pads, belly skids and downwash leave traces in snow and sand, and grass
bends under the player, vehicles and wash. Voxel terrain is never edited for this: the depression
is drawn by the terrain material (parallax, normal, rim, colour), driven by a few camera-following
textures. Code: `AVRender/Public/Pure/AVSurfaceTrails.h` (pure model, CI-tested),
`UAVSurfaceTrailSubsystem` (Unreal side), `AVCore/Contracts/AVSurfaceTrails.h` (who reports what),
`Tools/Editor/av_trails.py` + `av_setup_trails.py` (assets and shaders).

## Architecture

```
AVPlayer  footsteps, landings, legs in grass ─┐
AVFlight  tyres, pads, skids, prop/saucer wash ┼─> IAVSurfaceTrails (AVCore contract)
                                               │
                         UAVSurfaceTrailSubsystem (AVRender)
   ground under the contact (IAVDensitySource material + weather fresh snow)
     -> Trails::Stamp (depth from contact pressure and the material's loose layer)
     -> per-body stamp log, frame-local metres (survives walking away and back)
     -> 3 toroidal cascades over a tangent plane under the camera
          C0 1024² @ 2.5 cm (25.6 m)   boot soles
          C1 1024² @ 12.5 cm (128 m)   prints as dimples, ruts
          C2 1024² @ 50 cm (512 m)     ruts and scour only
     -> dirty rectangles -> RT_AVTrail0..2 (RGBA32f render target assets)
   weather -> snow / sand fill clocks          -> MPC_AVSky.TrailClock
   live pushers (player) and wash sources      -> MPC_AVSky.TrailPusher*, TrailWash*
                                               │
   M_AVTerrain (trail node after the weather node) and MF_AVGrassInteraction (any grass)
```

Every material reads the same assets, so third-party grass gets all of it through one material
function (see "Hooks" below).

## The maths

**Imprint depth.** Pressure p = load / contact area. Fresh snow compacts readily:
sink = depth × (0.35 + 0.65 (1 − e^(−p/15 kPa))), so a 95 kg boot (~30 kPa) sinks ~90% through,
a tyre all the way. Granular ground needs more: sink = depth × clamp(p / 40 kPa, 0.25, 1).
Loose-layer depth per terrain material (`ResponseOf`): snowfield 30 cm, fresh snow up to 25 cm
(weather snow cover), sand 7 cm, ash 9 cm, regolith 3.5 cm, mud 10 cm, forest floor 4 cm, turf 3 cm, rock 0.

**Refill without touching texels.** Two global monotonic clocks at the camera, metres of fill:
`SnowClock += (snowfall + drift + melt) dt` (snowfall at the rate the snow cover itself grows, in game
time) and `SandClock += (saltation + rain slump) dt`, where
drift and saltation follow Bagnold, `K (u − u_t)³` above a threshold `u_t ∝ 1/√ρ` (thin air needs
far stronger wind; no air, no transport). A texel stores clock-at-stamp + depth, so the visible
depth is `max(0, texel − clock)`. Heavy snow fills a 25 cm track in 15 minutes, a light fall in an hour or two; on an airless
moon both clocks stand still and prints last forever. The log forgets fully refilled stamps.

**Leg furrows.** In snow deeper than 10 cm a leg does not clear the surface: `MakeLegFurrow` ploughs a
capsule, 17 cm wide and 0.6 × (depth − 10 cm) deep, from each print to the next one of the same foot, so
a walk reads as one trail and not as a row of holes.

**Grass.** Texel B = time + hold; flatten = √saturate((B − t) / 45 s). A step bends grass for
~8 s; a tyre keeps it flat ~75 s, then it springs back over 45 s. Pushers part grass around the
body; wash bends it outward (radial) or along a slipstream with flutter. Bend angle scales with
(1.5 m / plant height)², so trees do not fold.

**Downwash.** Momentum theory, v_i = √(T / 2ρA); outwash along the ground ≈ 2 v_i, wall-jet
decay (R0/r)^1.1 past the disc edge, fading out above ~2 diameters. Above 8 m/s (snow) or 11 m/s
(sand) it scours a dish 1.6 disc radii wide: nearly flat-bottomed with a crisp edge and a deposit
ring (30 % / 40 % of the dish depth, 0.2 radii wide), deepening as 1 − e^(−t/8 s) while the wash
stays over it. Each wash keeps one dish and deepens it in place (`Field::Deepen`, re-rasterised
only when 5 % deeper), instead of adding a 20 m stamp every second.

**Berms.** Loose material pushed out of a print piles up around it. Snow mostly compacts (fresh
~100 kg/m³ to ~350 kg/m³ under a boot), so its berm is ~12 % of the print depth; sand barely
compacts and is shoved aside, ~35 %. The berm runs from the print edge to `RimWidth = clamp(0.25 ×
depth + 0.5 × half-width, 4 cm, 30 cm)`, profile 6.75 x (1 − x)², peak at a third of the width.
It is stored in the same channel as a negative value, −(clock-at-stamp + berm height), so it is
buried by the same fill clock as the print fills. Prints beat berms and the larger berm wins, so
writes stay order-independent. Scour dishes (blown away) leave none; a cascade only draws berms at
least 1.5 texels wide (feet: the 2.5 cm cascade only).

**Texel layout (RGBA32F).** R snow fill expiry (negative = berm), G sand fill expiry (negative = berm), B grass expiry, A packed
`(height/5 cm + 32768) × 256 + heading byte` (exact integers in float). The shader only applies a
texel when its stamp height is within 1.2 m of the pixel, so a trail on the surface never shows on
a cave floor below. Point-sampled; the terrain filters R and G by hand.

**Rebuilds are amortised.** Re-anchoring clears only the 32² tiles that ever held a stamp and
re-rasterises the log nearest-first, about 50k texel evaluations (~1.5 ms) per frame; a stamp
bigger than that (a scour dish) is drawn in bands of rows over several frames, resuming where it
stopped. A deepened scour is redrawn through the same queue. Texture uploads go up in 64-row
bands, at most 8 MB per frame, finest cascade first. Texel writes
are order-independent (max), so the result equals a one-shot rebuild exactly (tested). Resting
pads and slow wheels print once, not every physics step.

**Streaming.** The window scrolls in steps of 1/8 of its size: the entering strip is cleared and
re-rasterised from the log (bit-identical to a rebuild, tested), and only that strip is uploaded.
Past 1 km from the anchor the plane moves to the ground under the camera and all cascades rebuild.
A jump of a whole finest window (25.6 m) or more in one frame (a teleport) also re-anchors, so it
takes the budgeted rebuild instead of re-rasterising whole windows from the log at once.
Above `AV.Trails.MaxHeight` (2 km) the window stops following.

## Terrain shading (M_AVTerrain)

Per pixel: how deformable it is (palette weights × the same table + fresh snow on flats). Where it
is: finest cascade covering the pixel, blended at the window edge. Then parallax within 12 m: a
linear march whose steps move at most 1.5 texels sideways (6 to 28 steps; an 8-step march at
grazing angles skipped whole prints and drew them as flat, jagged decals), then 4 bisection steps.
Normal from the signed height gradient (print walls and the berm around them). Sun shadow inside
the print (`SunDirection` from MPC_AVSky): within 12 m a 6-step march from the floor toward the sun
through the depth field, further out the expected shaded share of the floor, depth × tan(zenith) /
12 cm. Packed-snow colour (slightly bluer and smoother) and damp disturbed sand, light up close
(the shape carries the print) and stronger with distance (the eye then reads prints by tone), a
lighter loose berm, wall and floor AO. The floor occlusion grows as direct sun fades (a deep print
sees under half the sky, and under overcast that is all the shading it gets), with a cooler tint. Untouched loose ground gets ripples (sand, 12 cm) or sastrugi (snow, 0.5 m) across the
prevailing wind (5-minute low-pass, `TrailDrift`), each only while a wave spans at least three pixels along the
wind, else as roughness: drawn out to 40 m regardless, they beat with the pixel grid (the likely cause of the
herringbone on sand under a low sun). Dry sand, ash and gravel do not hold a wall: their
prints deepen inward at the angle of repose (~34°, `ReposeSlope`), so they are shallow dishes that the
midday sun still reaches, while mud, snow and airless regolith keep sharp walls. Trails off or nothing deformable: one branch.

## Hooks (for the Frostscape / Fab assets on Kanpeki)

* **Grass and plants:** add `MF_AVGrassInteraction` to the material and Add its `WPO` output to
  the existing World Position Offset. `Flatten` (0..1) can darken trampled blades:
  `BaseColor × lerp(1, 0.8, Flatten)`. Needs "Used with Instanced Static Meshes" (and Nanite for
  Nanite meshes). AVRender turns WPO off beyond `AV.Vegetation.WindDistance` (60 m).
* **Other surfaces** (snow meshes, decals): `MF_AVTrailSample` gives Snow and Sand depth (m),
  Flatten and Heading at the pixel.
* **Gameplay:** `IAVSurfaceTrails::QueryGround` returns material, loose snow/sand depth, trace
  depth and grass flatten (footstep sounds, slower walking in deep snow).

## Setup and debugging

1. `py "D:/AetherVoxel/Tools/Editor/av_setup_trails.py"` (render targets, material functions, MPC).
2. `py "D:/AetherVoxel/Tools/Editor/av_setup_environment.py"` (terrain and placeholder plants pick it up).

Console: `AV.Trails.Test` (a loop of footprints 5 m ahead and two wheel tracks 9 m ahead),
`AV.Trails.Clear`, `AV.Trails.Enable 0/1`, `AV.Trails.MaxHeight`, `AV.Trails.FootDepthScale`.
`AV.Trails.Debug 1` tints the terrain: blue = inside a trail window (darker blue = finer cascade),
green = deformable ground, red = a stamp in this texel, bright red = its height matches, yellow
= still deep, gold = a berm. `AV.Trails.Check` logs assets, the window, the nearest stamp, its CPU texel and the
same texel read back from the GPU, the deepest print and highest berm around it, and the MPC values. `AV.Player.GotoGround Snow` (or Sand,
RedSand, Grass, Regolith, ... and an optional body id) stands you on the nearest flat, dry ground
of that material (names are case-insensitive; Sand also finds RedSand, Regolith also DarkRegolith). `AV.Player.GotoGround Rock - slope` finds a 28-45 degree slope instead.
Vehicles: `AV.Flight.Spawn` + `AV.Flight.Board`, `AV.Saucer.Spawn` + `AV.Saucer.Board`; scripted
without a keyboard: `AV.Flight.Input <Throttle> <Rudder> <Brake> <Seconds>`, `AV.Flight.Exit`,
`AV.Saucer.Input <Fwd> <Strafe> <Yaw> <Collective> <Seconds>`, `AV.Saucer.Hover <HeightM> <Seconds>`,
`AV.Saucer.Exit`.

**Self-test (no input needed):** `AV.Trails.SelfTest [Material=Snow] [Body=-] [Vehicles=1] [Shots=1]`
waits for streaming and collision, goes to that ground, walks and looks back at the prints (with a
debug-tint shot and a close-up), runs `AV.Trails.Test`, taxis the aircraft and looks back along the
ruts, hovers the saucer 4 m up, steps out, walks clear of the dish and looks back at it, then jumps 1.5 km away and back (two
re-anchors) logging the worst trail tick, follow step and texels, and lands 2 m beside the walk, at
the spot furthest from the parked vehicles, to look at its prints again (plus a debug-tint shot).
It sets noon (`AV.Sky.SetTime 12`) once streaming is done. Log lines start `AVTrailTest:`, shots are
`Saved/Screenshots/<platform>/AVTrailTest_<nn>_<phase>.png`, and the run ends with a PASS/FAIL list.
Example: `-ExecCmds="AV.Trails.SelfTest Snow"`, then `AV.Trails.SelfTest Sand DuneWorld 0`.
`AV.Weather.ForceRain 1` with `AV.Weather.ForceTemperature -8` makes snow (fresh snow cover builds in ~15
minutes; `AV.Sky.Warp` speeds up the weather and the filling of prints alike). More in Docs/Snow.md. The debug overlay has a `trails` line: stamps, fill clocks,
pushers/wash, upload KB per frame, tick ms, rebuild ms.

## Budget

Game thread: ~0.05 ms per frame walking; a scroll re-rasterises one strip; a re-anchor rebuilds
three cascades (once per km). GPU: 48 MB of render targets; the terrain branch costs only on
deformable pixels inside the window (4 loads when untouched, ~40 near a print with parallax).
Kanpeki target: spawn ≥ 79 fps.

# Interactive water, swimming and diving

Oceans and lakes you can swim in, dive under and splash through. One wave model drives the
physics, the surface shader and the underwater view, so a swell that lifts the diver is the same
swell that is drawn. Sea life (corals, fish, sharks) is deliberately not part of this work.

## Architecture

```
              AVCore                                  feature plugins (depend on AVCore only)
 Pure/AVWater.h  (no Unreal types, CI-tested)
   waves · optics · pressure · diver buoyancy        AVRender  UAVWaterSubsystem
   swim step · ripple field · splash plan · spray      implements IAVWaterQuery
 Contracts/AVWaterQuery.h  IAVWaterQuery ◄───────────  ocean/lake surfaces (M_AVWater, WPO waves)
   QueryWater(pos) -> FAVWaterSample                    ripple field -> RippleTex (RGBA16F)
   DisturbWater(pos, radius, depth, foam, vel, speed)   spray pool (ISM droplets)
 Events  FAVWaterSplashEvent ───────────────────────►  underwater post process (M_AVUnderwater)
 FAVSuitReadout  bSubmerged / DepthM / MaxDepthM     AVPlayer  swim movement mode, suit depth
 EAVAcousticSpace::Underwater                        AVAudio   UAVWaterSoundComponent, mix
                                                     AVUI      HUD DEPTH row
```

Tools/Editor/av_water_hlsl.py parses the wave table out of `AVWater.h` (between
`AV_WAVES_BEGIN` / `AV_WAVES_END`) and writes it into the material HLSL, so C++ and shaders can
not drift apart. `Tools/check_water_hlsl.py` (CI, dependency-rule job) fails if they do.

## Waves

Six sine waves in texture space (frame-local metres mod 1024 m). Each wave vector is a whole
number of cycles per 1024 m, so the field tiles exactly with the 1024 m texture origin and stays
continuous across floating-origin rebases. Frequencies follow deep-water dispersion,
`omega = sqrt(g k)`. Amplitude scales with a chop factor from the local wind,
`0.25 + 0.75 (U/10)^2` clamped to 0.25..2.2, smoothed over 20 s; lakes use a quarter of it and
frozen lakes are flat. Waves fade with camera distance so the far ocean does not shimmer.

`SampleWaves` returns height, gradient, vertical speed and normal. The physics uses the vertical
speed too: a rising swell lifts a floating diver instead of washing over them.

## Swimming and diving

Custom movement mode `AVPlayerMove::Swim`, entered when the water at the eye is deeper than
1.25 m wade depth with no floor, left below 1.05 m (hysteresis stops flicker on beaches).

* **Buoyancy** (Boyle's law): body tissue volume plus a gas volume (lungs, suit) that shrinks with
  pressure `p = p0 + rho g d`. Tuned neutral at 12 m: shallower you float, deeper you sink.
* **Floating line**: the body is a slab whose submerged fraction sets the buoyancy near the
  surface, so the player settles with the eyes about 20 cm above the water, clear of the waves.
* **Meniscus**: within 15 cm of the wavy surface the camera moves to the nearer side. The surface
  is one-sided and the near clip plane is 10 cm, so a lens inside the wave band would see the
  sea vanish (first Kanpeki test).
* **Drag**: quadratic (`0.5 rho Cd A v^2`) plus linear damping, integrated implicitly relative to
  the water's own vertical motion, with sub-steps of at most 1/120 s. Added mass (0.5) makes
  starts and stops feel heavy.
* **Thrust** is sized so the steady speed is exactly 1.6 m/s cruising, 3.2 m/s sprinting.
  Upward thrust fades as the eye clears the surface (no rocketing out of the water).
* **Treading water**: idle within 4 m of the surface (and not plunging), the swimmer kicks up at
  up to 0.8 m/s, fading over the last 0.4 m where buoyancy sets the float line. Deeper, buoyancy
  alone decides, so a still diver below 12 m sinks.
* **Climbing out**: when blocked near the surface, capsule sweeps look for a walkable top up to
  1.1 m above the water and vault the player onto it.

The suit reports depth and water pressure, seals the helmet and stops refilling O2 under water.
O2 use is 1.3x when swimming and 2x when sprinting. A depth warning fires at 80 % of the rated
300 m. The HUD swaps GRAVITY for DEPTH while submerged.

## Interactive surface

A camera-centred 192 x 192 grid of 0.25 m cells (48 m) runs a damped 2D wave equation at a fixed
60 Hz, with sponge edges and a separate foam field. It scrolls in whole cells as the camera moves
and re-anchors its tangent plane after 1.5 km. The result goes to the water material as
`RippleTex` (height, gradient X/Y, foam). Disturbances come from pawns within 400 m (entry and
breach splashes, wakes from moving swimmers and vehicles), from falling spray droplets, and from
anything calling `IAVWaterQuery::DisturbWater`. `PlanSplash` maps impact speed and size to droplet
count, jet speed, crown radius and ripple depth; spray droplets fly ballistically and re-disturb
the surface where they land. Every splash is published as `FAVWaterSplashEvent`. Each simulated drop is drawn as a clump of
spray (`AV.Water.SprayVisualScale`, 10x its radius, at least 6 cm): millimetre drops alone are invisible.
`AV.Water.SprayDraw 0` simulates the spray without drawing it (to measure its draw cost).
Each droplet is a camera-facing quad stretched along its velocity, all in one procedural mesh
section created at a power-of-two capacity; after that only positions and vertex colours (age
fade) are streamed each frame, and spare quads collapse to a point. (An instanced mesh rebuilt or
batch-updated every frame cost ~8 ms of render-thread time per splash.) `M_AVSpray` is built from stock nodes only (a Custom HLSL compile failure left grey default-material
squares), masked to a round blob that shrinks with age and deferred-lit with its normal facing the sun (`MPC_AVSky.SunDirection`),
so a clump takes full sunlight like a cloud of drops (lit as spheres or through the translucency
lighting volume, clumps caught mostly bounce light off the sand and read as tan gravel). The
first time the camera comes within 2 km of water, one tiny spray quad is drawn for 120 frames
(longer while the material still compiles) so its shaders and pipeline state exist before the
first splash; in the editor the spray stays hidden until M_AVSpray has compiled. The spray keeps its own
2 m column cache, adding at most 6 new surface queries a frame, so a splash cannot evict the
player's and audio's cached columns.

Far reflections: `AV.Water.ReflectionHitLighting` (0 off by default, 1 within 1.5 km of water,
2 always) switches Lumen to hit lighting for reflections. Kanpeki round 4 showed it does not cause
or cure the black far field seen from the beach and costs ~35 fps there, so it stays off. The
water test's diagnostic pass (below) A/B-tests the suspects instead.

The saucer's auto-parking pad search rejects any probe point at or under the water surface (the
ground trace goes through the water, which has no collision, and found flat seabed).

Lake discs reach 12 % past the shore so the bank hides their edge. Where a lake above sea level
sits next to the sea, that margin can float over the beach (lower ground that is not the lake),
so each new lake disc is checked a few vertices a frame (`AV.Water.LakeTrim`, queries per frame,
0 = off): vertices over ground below the lake level that is not this lake's water are rejected,
and the triangles touching them are dropped (`AV::Render::DropTriangles`). `AV.Water.Lakes 0`
hides the lakes.

Lake water has its own colour (`AV::Water::LakeOptics`): humus swallows blue most, red and green alike, so a
lake is dark olive-brown where the clear sea is blue; under water the visor compensates less there and the view is darker. A lake is also too small for the sea's swell, so
from about 40 m on the material fades waves longer than 4 to 10 m there (they drew rows of white
dashes, each crest mirroring a cloud); their slope stays in the roughness. Near the eye the waves are
still the ones a swimmer feels. `AV.Water.LakeWater 0` goes back to sea water.

Most "lakes" near the start are none of these. The sea is one sheet at sea level, drawn wherever the
ground lies lower, so hollows and caves on land hold ponds of it: bright cyan spots in a forest.
`Pure/AVInlandWater.h` maps the water within 24 km (up to 120 km from high up) on a 192 x 192 grid,
floods the connected bodies and calls those over 30 km2 open sea. Everything further than 0.5 to 1 km from
open sea counts as lake water: ponds up to 1 km2 in full, lakes from 5 km2 on with a third of the brown (clear and
greenish; a big lake holds less humus for its volume). It is made on a worker (about 0.1 s) and again after a third of its width; the
water material reads it as a small texture, and the view under water reads the same numbers.
`AV.Player.GotoLake [pond] [shore]` and `AV.Player.GotoCave` go there; `AV.Player.GotoClearing` finds bare
ground beside a tree (for tree shadows).

Coral, kelp and the animals are in `Docs/SeaLife.md`. The engine-shape stand-ins for plants without a mesh are off
(`AV.Vegetation.SeaLifePlaceholders 0`): under water a 2 m sphere below the diver filled the view.

Opacity is connected (foam only): Single Layer Water treats an unconnected Opacity as 1, an
opaque surface shaded with Base Color, so for rounds 3-9 the sea was an opaque black surface that
showed only its reflections. It read as water at sea, where the sky reflection dominates, and as
black over a shallow beach. The surface material scatters a little less than the underwater
optics (0.0025/0.010/0.014 per m) so shallows over sand read clearer, less teal.

Reflections are kept above the horizon: where wave or ripple tilt would send the reflected ray
below it (grazing views, such as the far sea from a beach or a swimmer's eye), the normal is
tilted back toward the up vector until the ray is `AV.Water.MinReflectDeg` (5) degrees up.
Near-level rays from a calm sea seen from a beach run into the nearby shore and sandbars, which
have no Lumen surface cache and reflect black, while Fresnel has already faded the transmitted
bed; the far sea stayed dark until ripples spread and tilted the rays into the sky (Kanpeki
round 12).

Shading adds 22 gravity-capillary ripples (1.9 m down to 9 cm) below the wave table, with pointed
crests, scaled by the wind and by gust patches tens of metres wide. Each fades out as it nears a
pixel's size, and the slope that is no longer drawn becomes roughness (`alpha² += 2·variance`, held
at 0.3), so the far sea blurs reflections instead of mirroring them. Their wave vectors are whole
cycles per 1,024 m, so they run on across chunk seams (`ripples()` in `av_water_hlsl.py`). From 40 m
out, the shading (not the surface) of the six physics waves bends and comes in groups: from the air
they drew a regular grid.
The sky light's cubemap is raised to 256 px: Lumen reflection rays that miss the scene read it, and
at 128 px reflected clouds showed as big blurred squares.

Non-finite guards: the ripple field refuses NaN/Inf disturbances and resets any cell that goes
non-finite (counted on the overlay as `ripple bad <cells>/<refused>`), heights are clamped to
1.5 m, and the water material and underwater post-process never output a NaN normal or colour.
A NaN on screen is kept by Lumen's and TSR's temporal histories, which showed on Kanpeki as a black
sea that cleared only when the water was hidden once.

## Underwater view

`M_AVUnderwater` is a post-process material (before bloom, in pre-exposed units):

* Beer-Lambert absorption per channel (sea water: red goes first, blue last) on the view path and
  on the light's path down from the surface, so the world darkens and turns blue with depth.
* In-scattering with a Henyey-Greenstein phase (g = 0.8): visible god rays toward the sun.
* Caustics: animated voronoi pattern projected along the refracted sun direction; the same
  projection carves the light shafts.
* Snell's window: looking up you see the sky inside 48.6 degrees, and total internal reflection
  outside it. The sun shows as a hard disc along the refracted ray and the horizon piles up into
  a bright rim at the window's edge. Wave tilt is limited by slant range and ripples fade out by
  12 m, so fine normals don't alias into dark swirls from depth. Caustic filaments are sharp in
  the shallows and blur with depth.
* A wet visor for five seconds after surfacing: drops run down the glass, swell and shrink away, and each is a small
  lens that shows a wider piece of the view upside down.

## Audio

`EAVAcousticSpace::Underwater` cuts airborne sound by about 22 dB with a 450 Hz low-pass, keeps
the radio in the suit's band, and switches the speed of sound to 1482 m/s. `WaterSound` adds the
sea's rumble and the surf overhead (fading with depth), regulator breathing with exhale bubbles,
slosh while swimming at the surface, and splashes: a crack and falling spray above water, a thump
and a roar of entrained air below. Bubbles ring at their Minnaert frequency,
`f = sqrt(3 gamma p / rho) / (2 pi r)` (1 mm is about 3.3 kHz), which rises with depth.

## From the air

A camera at height sees each wave smaller than a pixel. What a pixel can't show must still be in its average, or the sea
turns to glass and shimmers. `water_shade_hlsl()` (`Tools/Editor/av_water_hlsl.py`) handles it in this order:

* **Footprint.** A pixel covers `PrintB` metres across the view and `PrintA = PrintB / cos` along it. Each wave fades by
  `Keep(step) = exp(-0.4 |step|^2)`, where `step` is its phase change over one pixel in both directions. One number for both
  directions left the ripples aliasing at slanted views, which shimmers in motion.
* **Lost waves become roughness.** Their slope variance goes into the roughness, plus the wind's share after Cox and Munk
  (1954), `0.003 + 0.00512 U`. `AV.Water.MaxRoughness` (0.45) caps it. The normal also tilts toward the eye by the mean slope of
  the facets one can see, so grazing views don't glare.
* **Shading-only swell** (32 waves, 220 to 7 m; those across the wind are skipped) and wind gust patches give the far sea its structure. They don't move the
  surface, so buoyancy is unchanged. Their positions wrap after 65,536 m (custom primitive data 11 to 13); the near waves keep
  the 1024 m origin in 8 to 10.
* **Short crests.** Two noises shift the phase of each wave by its own mix, so the few waves don't weave a regular cloth. From afar
  the six physics waves draw at half height: with only six, the sun's glint showed the lines of a fingerprint.
* **Whitecaps from afar** cover the share of sea that Monahan and O'Muircheartaigh (1980) give, `3.84e-6 U^3.41`.
  They sit on crests and rise softly from thin foam to white: hard-edged ones looked like rice grains and flickered.
* `WindMs` is the wind that fits the current sea (`WindFromChop`) and `WindWay` its smoothed direction.

The ocean grid is flat between its vertices, so far facets cut below the true sphere and coasts shifted at each rebuild. Above
400 m the grid is finer (160 x 256), and vertices are raised by half of the sag (`RingSag`).

**See-through shallows.** The material's absorption and scattering are per metre, the engine's inputs per centimetre.
`AV.Water.CoefficientScale` (0.01) converts them; 1 is the old water, which hid its bed from the first centimetres.

**Sunlight under the sea.** With per-pixel transmittance no sun reaches a point below the atmosphere's ground radius. At sea
level that made every sea bed black from the waterline on. `AV.Atmosphere.BelowSea` (100 m) puts that ground under the sea; the
cloud layer's altitudes are corrected by the same amount.

**The sun's colour on water.** Water gets one sun colour for the whole scene, and the engine works it out as if up were world +Z.
`AV.Atmosphere.LocalSunColour` raises that height to the sun's real one over the camera's ground, so glint and lit water are white
at noon at any latitude. It can't lower it: at sunset the glint may stay a little lighter than the sky.

**Lakes** use `LakeSurfaceOptics` from above and `LakeOptics` under water. Small ponds (the sea's sheet in hollows on land) are four
times as dense at the same colour, so that shallow ones keep an edge. Sand fades into the bed material over about
half the radius (`AssignMaterial`), because a hard border drew a ring. The terrain material's height blend
turns into a plain mix from 40 to 350 m away (`SoftK`), for the same reason: from the air it cut sand and silt apart along a line.

Unreal's Lumen reflections on Single Layer Water are a mirror at any roughness. `AV.Water.SkyReflectionAbove <m>` switches to
the sky light's blurred reflection from that height up (0 = never, the default). It is cheaper, but the clouds' mirror images
and the tint change at once over the whole sea (Kanpeki, climb over a coast), and the engine can't blend the two.

The shader's cost is mostly noise look-ups: `Noise3` gives three noises for one, and the whitecaps' finer noises are only
read where foam can appear. The Single Layer Water output compiles each of its inputs into a function of its own and runs what
feeds it again for each, so scattering and absorption come from a small node of their own (`water_body_hlsl`); wired to the
surface node, all waves and noises ran three times per pixel. `check_water_hlsl.py` fails if that wire comes back.

Checks:

* `python Tools/water_air_preview.py OUT [--burst]` renders the real shader node without Unreal.
* `AV.Player.AirTest [scenes=all] [Frames=20] [Chop=0.6]` records sea, coast and lake from 60 m to 10 km, still and moving, one
  picture a frame. `python Tools/water_flicker.py <folder>` lines the frames up on the water and lists what changes.

## Testing

* Pure: `AV::Tests::Water::RunAll` (Tools/CoreMathTests, editor `AetherVoxel.Core.Water`),
  player suit-underwater cases, `AV::AudioTests::WaterSounds`.
* `Plugins/AVAudio/Tests --render <dir>` writes `water_swim_splash_dive.wav`.
* Scripted, no input needed (works from `-ExecCmds`): `AV.Player.WaterTest [MinDepthM=12] [Shots=1]`
  starts at the pinned dark-sea beach (`AV.Player.WaterTestSite`, nearest MinDepth-deep water with a shore within 600 m), logs `AVWaterTest: state` lines (site, view heading, sun, camera and sky light height above sea level) at the site and at every diagnostic shot, `AV.Player.WaterTestControl 1` replaces the in-window toggles with a shot a second for 25 s, then (`AV.Player.WaterTestCycles 1`) it goes back into the sea, dives 2.5 s and climbs out once per suspect (control, underwater post-process, auto exposure, Lumen reflections, real-time sky capture, fixed chop, ripples, control again), holding that suspect off from before the dive to the end of a 10 s watch (`cycle_<n>_<suspect>_tNN` shots at 1, 3, 6, 10 s); every shot also logs an `AVWater trace` line (camera and mean depth, post-process weight, wet visor, chop, light inputs, ocean rebuilds, lakes, ripple field),
  sets the local time to `AV.Player.WaterTestTime` (12.1 h; negative leaves the clock) so every run sees the same sun,
  picks a sunlit site (sun above 20 degrees) at least MinDepth deep with a shore within 500 m,
  then floats, looks down at the surface, swims, sprints, dives to 20 m, holds still, looks up
  (Snell's window) and down (caustics), surfaces, swims to the nearest shore and climbs out, then
  splashes. It logs an `AVWaterTest:` line per phase and saves `AVWaterTest_<nn>_<phase>.png` to
  Saved/Screenshots. With Shots=1 a diagnostic pass follows at the beach: `AVWaterTest: probe`
  lines list the lakes within 3 km (distance, disc size, level against the sea) and say what view rays across the lower screen hit (component, distance, where they enter
  the water, column depth), then `AVWaterTest_<nn>_diag_<feature>.png` shots: the base view; then, inside the ~20 s after climbing out while the far sea is still unlit, `diag_w_<feature>` shots with one suspect off for 0.8 s (Lumen reflections, Single Layer Water reflection, sky light real-time capture and its time slicing, clouds, virtual shadow maps, underwater post-process), each followed by `diag_w_after_<feature>` once it is restored (a lit `w_after` means the toggle rebuilt a stale cache); base again after 20 s and 40 s; the view right after a
  camera cut (drops the temporal history, so a value stuck in history shows up as a difference)
  and 1.5 s later, then each with one suspect off for 1.5 s and restored before the next (every
  restore is logged) (water meshes, underwater post-process, clouds, Lumen reflections,
  virtual shadow maps, Single Layer Water reflections, lakes, the atmosphere, per-pixel atmospheric
  transmittance), and a closing base shot. Last, the splash is repeated with `AV.Water.SprayDraw 0`
  and once more drawn (warm shaders), and the log gives the three frame times. Building blocks: `AV.Player.Input <Fwd> <Right> <Up> <Sprint> <Seconds>`,
  `AV.Player.Look <PitchDeg> [YawDeltaDeg]`.
* In game: `AV.Player.GotoWater [MinDepthM=8] [DropM=0.5]` teleports to open water;
  `AV.Water.Splash [SizeM] [SpeedMs]`; cvars `AV.Water.Ripples`, `AV.Water.Spray`,
  `AV.Water.Underwater`, `AV.Water.ForceChop`. Run `Tools/Editor/av_setup_environment.py` once to
  build `M_AVWater`, `M_AVUnderwater` and `M_AVSpray`.


## Foam and the dark beach sea

Kanpeki, PR 28/29: after wading out at a beach the sea looked unlit for ~10 s: no water over the
sand near the shore, near-black beyond. Dive cycles with one suspect held off each
(`AV.Player.WaterTestCycles`) named the ripple field, and a split run named ripple foam through
Single Layer Water opacity. That opacity is not a foam mask: it sets how much light enters the
water volume, and at 1 the water is dark. Wading out at a sprint had laid foam ~0.9 over a
metres-wide trail (0.25 per frame under a disc sized from the whole actor's bounds), so the
volume was shut off wherever the beach view looked.

Now foam is aerated water: it blends the scattering coefficients toward strong, nearly white
scattering (`ScatterOut` in `av_water_hlsl.py`), with rougher reflections, and never drives
opacity (`AV.Water.FoamOpacity`, default 0, brings the old term back for A/B). A body cutting the
surface adds `AV::Water::WakeFoamPerSecond(speed)` (none at a walk, a light trail at a sprint),
under a disc from its width across the surface, and only breaking slopes (> 0.55) whiten crests.
Foam on the field's outer ring decays too. Core tests cover the wake trail and the gentle-ring
case; `check_water_hlsl.py` fails if foam drives opacity by default again.

Live switches for the hunt: `AV.Water.RippleShading 0` (the simulation runs, the surface ignores
the ripple texture), `AV.Water.RippleNormals`, `AV.Water.RippleFoam`, `AV.Water.FoamOpacity`
(scales; FoamOpacity defaults to 0) and `AV.Water.DebugFlat <emissive>` (paints the ocean and lakes flat glowing
magenta, to see where the water mesh is drawn). The water test's dive cycles toggle one each and
take a pitch -45 shot beside every t01. The material has no ripple vertex offset.

## The wake's look

Kanpeki, be0a01c: with foam moved to scattering, the wake read as a broad milky pale-green wash
rather than a narrow trail of white froth, no rings showed in the wake close-up or the splash
shot, and in one cycle glowing red-orange blobs sat along the frame's bottom edge.

- **Froth, not haze.** Thin foam (0.05-0.2) spread over a wake and fed straight to the volume's
  scattering tints metres of water. The material now thresholds the foam amount against a
  drifting bubble-cell pattern (~0.15-0.6 m): foam under ~0.1 leaves clear water, ~0.3 covers a
  third of the area in white patches, 0.6 and up is solid white, all with sharp edges.
  `AV.Water.FoamCrisp 0` gives the old smooth field back.
- **Nothing at all below 0.002.** That thin foam skips the froth pattern, so it has to be cleared too. Left in, it
  was a faint haze around the trail that ended in a thin curved line with a dark inner side.
- **Only bubbles the pixel can show.** The 1 cm and 4.5 cm bubbles fade to their average between a quarter and two
  thirds of a pixel's length on the water, sheet edges are at least 1.5 pixels wide, and a thin film runs out past
  them. Before, a wader's own wake 2 to 5 m away flickered below the pixel, and in a moving view temporal upsampling
  most likely made hard, stepped blocks of it (Kanpeki check of 989e5cd). The strongest
  blocks, in WaterTest's `elim_*` pictures, belong to the test: it holds the world at 2 % speed there, and the same
  foam shot a moment earlier at normal speed (`cycle_0_*_wake`) has round bubbles and no vertical grain. `Tools/water_froth_preview.py` draws it.
- **Narrow trail.** A body's froth is laid under a narrower Gaussian than its push
  (`AV.Water.WakeFoamWidth`, 0.45 of the push radius), with the same foam per metre of track,
  so the strip is as white but narrower; the rings still spread from the full push.
- **Enough foam to see.** Round 1 showed no froth at all: after the dark-sea fix a sprinting
  wader peaked at ~0.08 foam (and a walk at 0), under the froth threshold (~0.1). Foam no longer
  touches opacity, so `WakeFoamPerSecond` now gives a walk ~0.27 (sparse streaks) and a sprint
  ~0.55 (a white trail) in the 0.25 m cell field. It decays at 0.25/s, so a sprint's trail still
  shows froth after 3 s. Core tests pin the walk, sprint, narrowness and lingering.
- **Rings.** `AV.Water.WakePush` scales the ring height a body makes and `AV.Water.RippleNormals`
  the shading of the slope. Both stay at 1 until a Kanpeki run picks values; the trace line
  logs the field's steepest slope to size them.
- **Spray at the lens.** Spray clumps are drawn 10x their drops' size. A clump a hand's width
  from the eye filled the edge of the frame. Clumps nearer than `AV.Water.SprayNearFade`
  (0.6 m) are not drawn, and beyond that none is wider than ~7 degrees of view.

Round 1 (2a1def9) compared these in cycles: `control`, `foam_smooth`, `rings_x3`
(RippleNormals 3), `push_x3` (WakePush 3), `spray_off` and `control_again`. Each cycle shoots
the fresh wake at pitch -45 (`cycle_N_label_wake`). An extra `AVWater trace` line gives spray
near the eye (count within 1 m, nearest), the ripple field's steepest slope and its foam
coverage above 0.1 and 0.4.

Round 2 (`AV.Player.WaterTestLook`, default on) replaces the cycles with three checks:

- **Held frame.** One dive and climb-out. At the moment of the wake close-up the world is slowed
  to 2 %, which nearly stops the wake, foam, visor drops and waves; the test itself runs in real
  time. The same frame is then shot once per suspect hidden: `visor_off`
  (`AV.Water.WetVisorDraw 0`), `waterline_off` (`AV.Water.MeniscusAbove 0`, where the underwater
  view draws when the near ray dips under a wave with the eye above water), `underwater_off`,
  `spray_off`, `ripple_shading_off`, `local_lights_off` (every point, spot and rect light),
  `bloom_off` and `lens_flare_off`. Suspects: the pale ovals look like the visor drops; the
  red-orange glows like caustic-brightened sand in the waterline band at the bottom edge.
- **Mid-wake.** Wade in to ~0.7 m and go along the shore. A walk strafes across the view; a sprint
  runs (the bow wave); then sprint again with `AV.Water.WakePush 3`. Each has a shot at 2.5 s
  while moving and one 0.4 s after stopping, looking back down the trail. Foam and slope within 4 m
  come from `IAVWaterQuery::SampleSurfaceStats` on the same frame. "FAILED: no foam to judge" is
  logged if there is none; the 3 s figure shows how long it lingers.
- **Splash.** Shots at impact and +0.3 s, each traced.

Round 2 (ccf8273) results and round 3 changes:

- **The oval** went only with ripple shading off. It was a splash's round foam blob (splashes
  lay 0.4-1.0 foam) that the froth threshold had turned solid, so it drew as a flat pale disc.
  The froth now keeps holes even at full foam: ~80 % cover at 1, ~35 % at 0.55, ~12 % at 0.27.
- **The red-orange glows** went only with bloom off, which left three single, very bright pixels.
  They are the sun's glint off ripples right under the eye. At roughness 0.04 a few pixels reach
  the sun's radiance, and bloom smears them into half-discs. Roughness now has a floor of 0.08
  (`AV.Water.MinRoughness`). The finite-value guard also covers base colour and emissive now.
- **No white froth**, although the field held foam 0.9-1.0 near the wader. Scattering alone
  barely shows over a pale sandy bed. `AV.Water.FoamMode` makes froth a white surface skin:
  0 = not drawn, 1 = also base colour through opacity (Epic's way), 2 = also emissive lit by
  the sun and sky (`FoamLight` = irradiance / pi, not shadowed; the default). `AV.Water.DebugFoam`
  draws the field's foam red and the froth green over the same frame.
- **Rings**: slope ~0.05 at push 1 was too faint, and push 3 (slope 0.15) broke the reflections
  into dark blotches. The default is now `AV.Water.WakePush 1.6`.
- **Wading drag** was missing: the player walked 4.2 m/s through 1.1 m of water. Ground speed now
  scales with `AV::Water::WadeSpeedFactor(depth over the soles)` = 1 / (1 + 3.5 d^1.5). That gives
  ~1.7 m/s walking at the knee and ~0.9 at the waist; a run gives ~2.9 and ~1.6.
  `UAVGravityMovementComponent::GetWadeDepth()` exposes the depth.

The round 3 test wades at 0.5-0.7 m (steering back when deeper or shallower): a walk, a sprint, and a
sprint at the old push (1). After each stop the frame is held and shot three more times:
`debug_foam`, `foam_mode_1_opacity` and `foam_mode_0_scatter`. The held climb-out frame checks
`old_roughness` (the glows should return), `bloom_off`, the foam views, `ripple_shading_off` and
`local_lights_off`.

Round 3 (84e2cfc) fixed the oval, the glows and the wading speed, but the froth read as a
glaring white patch: soft ~0.5 m sine blobs, with emissive added on top of the lit water and its
whitened scattering. Round 4:

- **Bubble-scale froth**, previewed offline from the wader's eye before Kanpeki with
  `Tools/water_froth_preview.py out.png`, which mirrors the shader's froth block. Holes are the
  interiors of 0.22 m Voronoi cells, their rims roughened by 4.5 cm bubbles. Foam over ~0.25
  closes into sheets with holes; thinner foam leaves flecks along the cell rims. Past 8 m it
  fades to an even coverage.
- **Brightness**: in FoamMode 2 the froth covers the water (opacity), has no base colour, and is
  drawn as albedo-0.75 white lit by `FoamLight`. That is exactly a white diffuse surface in the
  same sun, never brighter. Scattering whitening is cut to a quarter under it.
- **Debug view**: `AV.Water.DebugFoam 1` is unlit and divides out exposure (EyeAdaptationInverse):
  red = field foam, green = froth drawn, dark blue = none.
- **Test**: each wade step first walks to its depth band, and the stopped shot waits until the player
  is below 0.3 m/s. A waist-deep walk (0.9-1.1 m) is added.
- **Glows**: in round 3 none showed with or without the roughness floor, so the floor is unproven.
  The soft orange spot left in `ripple_shading_off` sits where flat water mirrors the 74 degree
  sun when looking 45 degrees down. That points to the sun's reflection under the eye.

Round 4 (4637325) froth read as foam, and the sprint wake and splash foam were accepted. Round 5:

- Near the eye, merged patches clipped to white. Sheets now cap at foam 0.75, so holes stay open.
  Froth albedo is 0.6 (`AV.Water.FoamAlbedo`), and the froth goes matte (roughness 0.95), so no
  sun highlight sits on top.
- A walk left almost as much foam as a sprint (0.74 against 0.98). `WakeFoamPerSecond` now rises
  with the square of speed: 9 x ((v - 0.8) / 2.2)^2. In the field a wading walk peaks ~0.13 and a
  sprint ~0.5; in game it is about twice that. The walk now leaves sparse flecks.
- The test's stopped shots now look back along the path actually travelled. Round 4's walk had
  looked ahead, away from its trail.
- Rings are not solved, and move to a follow-up: at push 1-1.6 they don't show, and a push of
  3 breaks the reflections. They probably need the bed refracted through the ripples, or cells
  finer than 0.25 m.

Round 5 (1433187): the walk flecks and the sprint wake were accepted. Round 6:

- **Default froth is now FoamMode 1.** The froth covers the water (opacity) as base colour lit by
  the engine itself. Kanpeki measured 0 % clipped pixels in mode 1, with the holes kept, against up
  to 17 % at 250+ in mode 2 near the eye. Mode 2's light is an estimate (sun irradiance plus an
  assumed sky at 0.18 of the sun, with no atmospheric transmittance or shadowing), and it ran
  brighter than the engine's own lighting of the sand beside it. Mode 1 is lit exactly like
  everything else. The PR 28 dark sea came from opacity driven by smooth foam over metres; here
  opacity comes from thresholded froth patches. Modes 1 and 2 put the same froth into opacity, and
  rounds 3-5 (mode 2) kept the beach base bright (31.3, 23.6, 25.0).
- **The bottom-centre glow is the sun's glint.** With a 16:9 frame and 90 degrees horizontal field
  of view, the bottom edge is 29 degrees below a 45 degree look-down, at 74 degrees. That is the
  sun's elevation, so flat water there mirrors the sun. The glow showed in the unlit debug view
  because Single Layer Water still draws its reflection over emissive. Fixes: specular 0.25
  (F0 0.02, water's real value; it was 0.5, F0 0.04, which doubled the glint), and no reflection
  in the debug view. The elimination frame checks `specular_old` (0.5) and `specular_off`.
- The waist-deep walk (~1 m/s) leaves almost no foam, as expected, and no longer fails the check.

### From a swimmer's eye (PR 50)

Kanpeki, 8c74e74, looking down while swimming over 12 m of water: beige flakes with straight sides, and a white
sheet two metres wide.

- **Flakes.** The froth was made for a wader's eye at 1 m; from 0.3 m its 22 cm cells are flat polygons. The cells
  are now bent, and within ~4 m bubbles of ~1 cm gnaw their edges and open their middles. The preview script has
  this view. Beige: water's base colour gets sunlight but no sky light from the engine, so the sky's share is added
  as emissive (`AV.Water.FoamSkyFill`, 1.5). Thin froth also filled the water below with scattering lit by the sun
  alone, which drew beige patches beside the white; in FoamMode 1 and 2 froth no longer changes the scattering.
- **White sheet.** Ripple caustics on the bed. Their depth was clamped to 3 m, so a wake ring over a 12 m bed was drawn
  as over 3 m. They now fade out between 2.5 and 5 m (`AV::Water::RippleCausticShare`). Its hard facets were the
  25 cm ripple cells: within 12 m the field is now read as a cubic B-spline. A second sheet, half a metre wide, came
  from the bow wave of a sprint in 1 m of water: the bands now add at most half the bed's own light.
- **Pale glows beside a wader.** The same ripple caustics: the 25 cm field only knows where a broad crest gathers light, so
  they were smooth glows a metre wide. Split into a net of thin lines they still shone in the shade of a cloud, because
  emissive knows no shadow. Off by default now (`AV.Water.RippleCaustics 0`); the caustics seen from under water are separate.

## Rings and the waterline glows (PR 34 follow-up)

**Waterline glows.** A row of red-orange glows sat along the frame's bottom edge whenever the eye
was at or just under the waterline (the `look_down` and `surfaced` shots, rounds 1-6), smeared
upward in streaks. The underwater view (`M_AVUnderwater`) samples the scene a second time for two
refracted looks: the visor drops after surfacing and the Snell's window warp from below. Both
offset the UV and `saturate()` it, and the lookup is point-sampled, so a UV pushed past the bottom
edge landed exactly on 1.0 and read the texel just outside the view. At a render scale under
100 % (Kanpeki runs at 83 %) that texel is outside the view rectangle and holds whatever the buffer
had there. The drops slide downward, so they pushed many samples past the edge: hence a row, with
streaks. Every refracted lookup now goes through `SceneAt`, which keeps the UV half a pixel inside
the view and guards the value (finite, below half-float range). `AV.Water.ViewEdgeClamp 0` brings
the old lookup back for A/B. `check_water_hlsl.py` fails if a lookup bypasses it.

**Rings.** Two things kept them invisible:

- *The simulation.* The ripple field solved the plain wave equation: every wavelength at 1.4 m/s,
  so a splash made one smooth ring and a wader at a walk (faster than 1.4 m/s) a single shock
  front. Water is dispersive (deep-water gravity waves: w^2 = g k, long waves outrun short ones),
  which is what makes a splash spread a *train* of rings and a wader leave a Kelvin wake of
  chevrons. `AV.Water.RippleModel 1` (default) replaces the Laplacian with an iWave-style kernel
  (Tessendorf 2004): weights over the cells within 0.75 m whose Fourier response is |k|, fitted by
  least squares at Init, symmetric under the grid's reflections, with zero response at k = 0.
  Wavelengths of 0.5-1.5 m run within 6 % of real gravity waves; longer ones run a little slow (the
  kernel is truncated). The field also goes idle: a cell under 0.2 microns at both time levels is
  zeroed (both levels, or a velocity would be left behind and pump energy back in), and each step
  only touches the box around moving cells. A body splash is exactly flat again after ~45 s. Cost
  in CI's container: ~0.1 ms idle, up to ~0.6 ms a step with rings over the whole 48 m field (the old
  model ~0.2 ms); `AV.Water.RippleModel 0` is the old model.
- *The look.* Rings of slope 0.03-0.1 (all a 25 cm grid can hold from a body-sized push) tilt the
  normal by 2-6 degrees, which barely moves the sky's reflection, and the bed showed nothing. In
  clear shallows rings are seen mostly on the bed: a crest is a weak lens that gathers the sun onto
  the sand under it. The water material now estimates this per pixel from the ripple texture's
  curvature (thin lens, high sun: I = 1 / (1 + d (1 - 1/n) lap h), d the bed depth under the eye)
  and multiplies the scene behind the water by it (Single Layer Water's Color Scale Behind Water),
  scaled by the direct sun's share of the light and faded by 30 m. `AV.Water.RippleCaustics` is the
  gain: 1 is the estimate on the simulated field, 2 stands in for the curvature of
  ripples shorter than a cell, 0 is off (the default now, see "Pale glows"). An offline top-down preview of the bed under a splash, a
  walk and a stop (old against new, gains 1 and 2) is in the project files, `water/rings_preview_topdown.png`.

The trace line `AVWater trace [..] rings:` logs the model, the field's largest curvature, the bed
depth, the gain, the caustic contrast it gives under the eye (~0.1 starts to show) and the ripple
step's cost.

Kanpeki test (`AV.Player.WaterTest 12 1`, WaterTestLook on): the `look_down` and `surfaced` frames
are held and shot again with the old edge lookup (`*_edge_old`: the glows should come back), the
old lookup without visor drops (`*_edge_old_no_visor`) and the fix again. The wade steps are a walk,
a sprint, a walk with the old ripples (`walk_model_0`) and a waist-deep walk, and each held stopped
frame is shot with the caustics off, at gain 1 and at gain 4.

### Round 1 on Kanpeki (d678e9d) and round 2

Round 1 built and ran clean but missed both goals:

- **Glows**: the `surfaced` shot still had two yellow-green blobs on the bottom edge, and `look_down`
  had orange and cream discs across the frame. The edge A/B could not be judged, because the camera
  dipped under the water between shots. The colours (orange, cream, yellow-green), the round discs and
  their spread across the frame look like the engine's **lens flare ghosts**. These are mirrored about
  the frame's centre from every bright highlight (here, the sun's glints on the water) and drawn in the
  bloom pass. That fits round 2's finding that the glows went only with bloom off, and round 1's
  spray_off cycle, which had no glints near the eye. Nothing in the project set lens flares, so they
  ran at the engine default. `AV.Sky.LensFlare` (default 0 = off, -1 = engine setting) now sets the
  global post-process. The edge clamp stays in, because it is right either way.
- **Rings**: not visible by eye, and caustic gains 0-4 looked identical, even though the trace logged a
  contrast of 0.27-0.48. So the pattern was computed but did not reach the bed through Color Scale
  Behind Water. `AV.Water.CausticPath` adds an emissive path: the bright bands' extra sunlight on a
  sandy bed (irradiance / pi x 0.45), dimmed by absorption over twice the bed depth. 0 = scale only,
  1 = emissive only, 2 = both (default until a run picks). `AV.Water.DebugCaustics 1` draws the
  pattern unlit (red brighter, blue darker, grey none).
- **Cost**: the ripple step measured 0.8-1.35 ms on Kanpeki (1.87 ms in the diagnostics).

Round 2 test: the glow check freezes the player in place (movement off) and holds the world for
`*_glow_ref`, `_flare_engine` (glows should return), `_flare_engine_bloom_off`,
`_flare_engine_spray_off`, `_edge_old` and `_ref_again`, at `look_down` and `surfaced`. Each held
stopped wade frame is shot as `debug_caustics`, `caustics_off`, `scale_only_x4` and `emissive_only_x4`.

### Round 2 (cb0583c) and round 3

Round 2: rings and caustics work. The debug view shows red and blue bands around the wader and a sharp
chevron behind the sprint, and the default shows soft white bands that go away with caustics off. Only the emissive
path shows anything (Color Scale Behind Water does nothing), so that path is removed. The bands
read as soft, wide and a little milky. They are now sharpened (`AV.Water.CausticCrisp` 1.8, which
raises the excess light to that power around 0.5; 1 = round 2) and tinted by the sand (`AV.Water.CausticTint`,
1 = sand, 0 = round 2's grey). The ordinary `surfaced` shot lost both big blobs once lens flare was
off, leaving only a short bright sliver on the bottom pixel rows. That row fits the underwater view reading
scene depth and normals at render resolution while it ran after TSR at output resolution. Its
last output row maps past the render view. The view now runs before TSR, the same change PR 41
makes, so the text matches and merges cleanly. The glow check could not be judged because the camera sat at or under the
waterline in every shot. Now the sea is flattened (`AV.Water.ForceChop 0`) and the frozen pawn
is moved so the camera sits 4 cm above it. `underwater_off` joins the steps. Ripple step at 30 Hz:
10-40 % cheaper, not half; 60 stays the default. The M_AVWater warning "missing input 36 (AbsC)"
came from the absorption node being wired after the custom node's first compile. It is now made
first.

### Leftovers after PR 40

- **Depth readout.** The HUD's "eye" and the suit's depth read the movement component's eye: the
  body eye without head bob, sampled in the last movement tick. Paused movement (the water test freezes it)
  left that value stale. The camera rig also lifts the lens out of the 15 cm meniscus band. Together they
  put the readout up to 0.3 m off the trace's camera depth. The helmet now reads the rig's
  own head sample, taken this frame with the bob and before the lens shift
  (`AAVPlayerCharacter::GetHelmetWater`). The HUD shows `eye … (lens …)`. The swim
  physics keep the body eye. The glow check had measured the already-shifted lens and moved the pawn
  by the wrong amount. It now places the head 4 cm above the water, which leaves the lens 15 cm up, and logs both.
- **Turquoise band below the horizon.** Likely cause: the ripple caustics' emissive.
  Emissive is added after the surface's Fresnel, so a band on the bed glowed at full strength even at
  grazing angles. There the bed is barely visible, so the result was a sheet of sand light filtered
  through red-absorbing water, turquoise, laid over the sky's reflection a few metres out. It shows where the
  ripple field still has curvature around a frozen, low eye. The bands are now multiplied by the
  surface's transmittance (1 − Schlick, F0 0.02) and dimmed along the refracted path up. `AV.Water.CausticFresnel 0`
  restores PR 40's look for A/B. Seen from above at 45° this keeps 97 % of the band, at 10° about 60 %, and at 2° about 15 %.
- **Pale oval spots.** These are not identified yet. They survive the caustics variants of round 3, so they are not
  the bands. The water test's eye-height shots now include `caustics_off`, `debug_foam`, `foam_off`, `glint_soft`
  (MinRoughness 0.25) and `calm_lake` (ForceChop 0.25, the calmest natural sea) to tell
  froth, sun glints and caustics apart.
- Noted, not changed: the minimum reflection angle (`AV.Water.MinReflectDeg`) tilts the normal toward
  "up". On water that is already level, that does nothing, so on calm water far from the rings it
  never lifts reflections. Fixing it would change the far sea's look, so it waits for its own A/B.

#### PR 43 round 1 on Kanpeki (4370d5c) and round 2

- The pale ovals are froth. `foam_off` removed them, while caustics_off and glint_soft did not, and
  debug_foam shows them faint. They are dying foam: the ripple field's long, faint tail, where only the lone
  flecks were still drawn. Froth now draws nothing under foam 0.04 and is as full as before from 0.2 up.
- The turquoise band could not be judged. The head was placed twice, but the surface (the swimmer's ripples, still
  moving in held time) rose over it again, so in 6 of 7 surfaced shots the lens sat 15 cm under. The
  head is now held 4 cm up every frame until the last shot ("held the head with N moves"). The visor's
  run-off, which the placement itself set off, is off for the check (`AV.Water.WetVisorDraw 0`).
- "underwater pp on" in the trace only means the post-process is active within 2.5 m of the surface. It
  decides per pixel which side each pixel is on. That is by design.
- The `Water   … eye … (lens …)` line is on the debug overlay (`AV.Debug.Overlay 1`), not the HUD.

### Floating at the waterline and calm-water reflections

- **Camera flipping while floating.** The camera rig keeps the lens out of a 15 cm band each side
  of the wavy surface. It used to pick the nearer side every frame. A floating head rides the waterline, so
  each passing wave flipped the view above and below the water. The side now has hysteresis
  (`AV::Water::MeniscusLensShift`, tested in the core suite), and the lens rides 15 cm clear of the surface on its side:
  - It goes under when the head is 35 cm down, when the head is sinking faster than 0.4 m/s below 8 cm (a dive), or when the
    head's mean depth over about 1.5 s passes 10 cm (waves average out).
  - It comes back up as soon as the head is 2 cm out.
  - A head with ±8 cm or ±15 cm of waves past it keeps one side.
  - `AV.Player.MeniscusHysteresis 0` restores the old rule.
  - The water test logs "floating 4 s: … lens side flips N".
- **Calm-water reflection lift: tried, dropped.** Tilting the minimum reflection angle's normal toward the eye
  did lift far reflections on level water. On Kanpeki (PR 44 round 1) it turned the far calm water
  into a flat white-grey sheet and lost the shore and tree reflections, so it was removed.
- **A floater rides the swell.** In a moderate sea (chop 1) the floating swimmer's head went
  0.2-1.4 m under between crests, and the view with it. The pure step had buoyancy and drag relative to the water's speed,
  but nothing for the water's acceleration. A submerged body has little spare buoyancy, about 0.4 m/s² of lift, so
  it lagged the swell. Now `StepSwim` adds the Froude-Krylov and added-mass force, (1 + Ca) ρ V a, using the
  water's vertical acceleration (`WaveSample::VerticalAccel` and `FAVWaterSample::SurfaceVerticalAccel`). In the core tests
  an idle floater's eye now stays within 10 cm of its float line (about 22 cm above the water) in a moderate sea
  and within 20 cm in a rough one. Before, the range was −0.41 to +0.76 m in a moderate sea and −0.56 to +2.08 m in a rough one.
- **The water test's Float phase** now waits until the swimmer has settled at the surface. It then logs 4 s with the
  side hysteresis and 4 s with the old rule, then 12 s in a moderate sea with a shot every 2 s.
- **Round 2 on Kanpeki (b8365e0).** Calm floating passed with 0 flips. In a moderate sea the head still went from −0.54 to +0.73 m with 4 flips. That is
  the range the pure step gives *without* the new force, so something in the game's swim path does not match the
  offline model. In the tester's own float, 4 of 21 frames showed no water surface at all. Round 3 adds:
  - `AV.Water.CpuWaveTime` (default 1). The water materials take their clock from the world time the physics
    uses (`WaveTime`) instead of the engine Time node. If the two clocks ever differ, the drawn surface, the surface
    swum in and the underwater view's side test drift apart, which would explain both symptoms. 0 restores the old clock for A/B.
  - Per-frame logs during the water test's moderate-sea float. `AVWaterTest frame` gives the head and body eye depth, the lens side,
    the vertical speed, the water's speed and acceleration, the submerged fraction and the forces. `AVWater frame` (`AV.Water.LogFrames <s>`)
    gives the camera's depth with waves and mean, the underwater view's switch and weight, the ocean's visibility, and world and real time.
- **Round 3 on Kanpeki (565ae35): the wave clock was not the cause.** CpuWaveTime 0 and 1 gave nearly identical frames.
  The frame logs showed two things:
  - Every screenshot stalls the game, and the next frame has dt 0.33-0.40 s. The swim step integrated that long frame
    against a frozen swell (the water's speed taken at one instant), and moved the body by its final velocity × dt.
    The wave values were also sampled at the end of the frame but used as if from its start. With a hitch every
    second, the floater was under in ~30 % of frames (tester's float: 223 of 720 normal frames with the camera under; the offline repro gives 570 of 1945).
    `StepSwim` now treats the samples as taken `SampleTime` into the step, follows the water's speed through the step to second order,
    and reports the path it took (`SwimForces::Displacement`), which the movement component uses. In the offline repro: under in 1 of 1945 frames.
    Real hitches (loading, a GC pause) benefit too.
  - The water test's 2 flips both came from switching ForceChop from 0 to 1 in one frame (the sea jumped 0.4 m over the head).
    Normal frames after that kept the head above water (−0.29 to −0.01 m).
  - Surface missing while the camera was 15-40 cm above the computed surface: not explained. The ocean was visible on every frame. One
    candidate is fixed: the underwater view's parameters were set in the water subsystem's tick, which can run before
    the camera manager's update and so use the previous frame's camera. They are now set after all actor ticks
    (`AV.Water.LateUnderwater`, 0 = old).
- **Round 5: the missing surface was a texture-space bug, not the stall.** In round 4 every
  shot frame had a normal 15-24 ms step (the screenshot stall comes after the shot), so the
  stall did not cause it. All 7 missing shots (of 21, same ones with `LateUnderwater` 1 and 0)
  were taken in a trough with the camera below mean sea level (wave -0.23 to -0.48 m), and no
  shot with the camera above mean sea level missed. That fits a drawn wave field that does not
  line up with the felt one. Cause: the water material rebuilds the frame-local position as
  `(WorldPosition - ObjectPositionWS) + CPD 8-10`. `ObjectPositionWS` is the centre of the
  component's *bounds*, not its pivot, but CPD 8-10 held the mesh origin (the cap's pole at the
  sea surface). So every drawn wave was shifted by the pole-to-bounds-centre offset (the cap's
  sag, tens of metres or more). Where the drawn crest stood above the camera, the camera was
  under the one-sided surface: dry seabed under open sky. The underwater view's per-pixel test
  uses the true waves, so it said "above" and drew no fog. The fix stores the bounds centre in
  CPD 8-10 (`AV.Water.TexOriginFromBounds`, 0 = old). The frame log prints the old offset and
  `cam above old drawn` (the camera's height over the surface the old origin drew); misses
  should line up with it going negative. The Float test adds a second moderate-sea part with
  the old origin as an A/B, a shot a second in both. Terrain uses the same convention
  (`AVTerrainLayer` CPD 8-10 = batch origin), so its triplanar texture space is probably
  shifted per batch too. That needs a separate check.

# Sky, clouds, day/night and weather (AVRender, Wave 2)

Status: first pass on branch `claude/project-thread-unm4jv`, stacked on PR #4. The pure layers
(solar time, weather model) are tested in CI; the Unreal code has not been compiled yet.

## Architecture

```
                  universal clock ──► frames (body spin + orbit)
                                            │
                       AV::Solar (AVCore, pure): star direction, elevation, local solar time
                                            │
IAVPlanetSurface ──climate per texel──┐     ▼
FAVAtmosphereInfo (weather data) ─────┼─► AV::Render::Weather (pure) ──► UAVWeatherSubsystem
                                      │      cube-sphere atlas on a worker     │ IAVWeatherQuery
                                      │      + point samples at the camera     │ FAVLightningEvent
                                      ▼                                        ▼
  UAVAtmosphereSubsystem          UAVSkySubsystem                       rain / snow / dust
  planet-centred SkyAtmosphere    sun + night light, VolumetricCloud,   cylinders, wetness,
  + weather haze (Mie)            stars, sky light, exposure, MPC_AVSky snow cover
```

Plugin rule unchanged: AVRender reads AVCore contracts only. The new shared pieces went into AVCore:
`Pure/AVSolar.h`, `Contracts/AVWeatherQuery.h`, `FAVLightningEvent`, and weather fields on
`FAVAtmosphereInfo`. AVPlanetGen fills those fields from each archetype.

### Day and night come from the frames

Nothing animates the sun. The body frame spins (`AV::BodySpin`) and orbits the star at the System
origin, so for a point P on the body, the star direction in frame-local axes is
`Frame.DirectionFromParent(normalize(-P_system))`. The clock alone moves the sun; time warp, saves
and multiplayer agree for free. `AV::Solar` also gives elevation, local solar time (hour angle
about the spin axis +Z), the solar day `2π / (ω_spin − n_orbit)` and the phase of other bodies.

* **Sun**: the atmosphere sun light (index 0) points along `−starDir`. Its intensity is the
  level's authored value, kept on until the sun is 14° below the horizon so the atmosphere keeps
  scattering a twilight glow; per-pixel transmittance and terrain shadows keep it off the ground
  once it has set. Exposure, stars and the night light use a separate daylight factor (+4° to −10°).
  Airless bodies cut sharply. Below −14° the light is hidden, so its virtual shadow maps cost nothing. Cloud shadows, shadows on clouds and
  per-pixel atmosphere transmittance are on: across a curved planet one transmittance per view is
  wrong near the terminator.
* **Night light**: the brightest body in `NightLightBodies` (phase / distance²: the moon on the
  home planet, planetshine on the moon) drives a second atmosphere light (index 1). It casts
  shadows only while the sun is off, so only one directional light ever casts.
* **Stars**: an after-tonemapping post-process (`M_AVStars` on its own unbound volume). It draws
  only on sky pixels (scene depth beyond 10,000 km), so trees, terrain and the planet seen from
  orbit hide it. It also draws only where the sky is dark. Running after upscaling means no
  temporal smear during warp. (The first version, a translucent dome, showed through trees on
  Kanpeki.) View directions are rotated into System axes, so the sky turns as the planet spins.
  Stars fade with daylight, airmass and cloud cover, and are always on for airless bodies.
* **Night fill**: when the moon is down, a dim, shadowless, non-atmosphere light from the zenith
  (`AV.Sky.NightFill`, 0.006 of the sun) stands in for starlight and airglow, so moonless nights
  are dark but readable.
* **Sky light**: moved to the camera. Its real-time capture is taken at the actor, and at the
  origin of a planet-centred sky it missed the clouds in reflections (Epic forum report on
  planet-centred SkyAtmosphere and clouds; the suggested fix is moving the sky light).
* **Shade by day**: Lumen has no surface cache for the voxel terrain, so its rays see sunlit ground
  as black and shade got no bounced light (forest and foliage were nearly black). `AV.Sky.ShadeFill`
  stands in for the bounce with Lumen's skylight leaking, off at night and in caves, and local
  exposure eases the contrast between shade and sunlit ground.
* **Exposure**: an unbound post-process volume (priority −10) widens auto exposure to EV100 −10..18,
  biases nights by `AV.Sky.NightExposureBias`, desaturates a little under heavy overcast, and turns
  motion blur off for half a second after camera jumps and while the clock warp is above 20.

### Clouds on a sphere

A VolumetricCloud inherits the planet centre and bottom radius from the planet-centred
SkyAtmosphere, so its layer is a spherical shell. The usual cloud material samples a weather map
by world XY, which only works on a flat world. `M_AVClouds` works in planet-relative metres
`P = (AbsoluteWorldPosition − PlanetCentre) / 100` and samples the weather atlas **by direction**:

* **Atlas**: 6 cube faces × 128² texels, each with a 1-texel gutter (390 × 260 RGBA8). Face
  coordinates use the equal-angle warp `w = atan(u)·4/π`, so texels stay within 1.4× of the same
  size. Gutters hold the field evaluated just past each edge, so bilinear filtering is continuous
  across faces. Channels: R cover, G convection (cloud type), B precipitation, A dust. The HLSL
  mapping mirrors `AV::Render::Weather::Atlas` line for line.
* **Vertical profile**: `H` = altitude fraction in the layer. Stratus (G = 0) tops out at 18% of
  the layer; cumulonimbus (G = 1) fills it and grows an anvil.
* **Shape**: air rises in columns and condenses at one level, so where clouds stand is decided per
  column: Perlin-Worley 128³ (12.8 and 51.2 km tiles) read on the sphere of the cloud base gives a
  strength `M = (noise − (1 − cover)) / max(cover, 0.5)`, read a little aside by an amount that
  changes with height so sides lean and bulge (one value per column made walls, like blocks). The base is flat, and the dome above it grows with
  `M` (thresholding a 3D noise alone gave floating potatoes). A third read (2.69 km tiles) carves
  billows a few hundred metres across. Empty columns exit after the two column reads. Gas giants
  keep the plain 3D deck. **Detail**: Worley 64³ erodes the thin rim, wispy at the base and billowy
  on top, at two sizes: 1.6 km tiles, and 320 m tiles that fade out by 14 km from the eye.
  Both are padded tile atlases sampled as pseudo-volumes, so `av_setup_sky.py` only imports PNGs.
  The wind drift is wrapped to 51.2 km so float precision never degrades.
* **Layer data** per archetype: base, thickness, tint. TemperateHome 1.4–9.9 km, DuneWorld
  4.5–7.5 km (dusty tint), CloudGiant 0–20 km (tan ammonia decks).
* **Sky light**: the engine's dark lower hemisphere is cut along world −Z, not down, so
  `AV.Sky.LowerHemisphere 2` uses it only where up is near +Z (home start 0.52; Cinder −0.74 and Rime
  0.01 lost all and half of their sky light). 0 = never, 1 = always.
* **Far field**: past ~30 km the shape blends toward a 51.2 km octave, detail erosion fades and the
  coverage edge softens, so the 12.8 km tile never reads as a grid of dots from orbit.
* **Lighting**: a multiple-scattering approximation (one octave) keeps thick clouds white rather
  than dark grey, a two-lobe phase function gives a bright rim towards the sun without greying the
  clouds opposite it, and light off the ground lifts the bases. Above the layer, rays march 30 km with 1.5× samples, which removes limb streaks.
* **Rain shafts**: while a cell raining hard enough lies within 90 km of the camera (`AnyShaftsNear`,
  checked every 2 s, kept 20 s after the last one so the layer does not flap) the traced layer
  reaches down to sea level; otherwise it starts at the base and all samples go to the clouds. The
  cloud base stays at `CloudBase` (passed in `MPC_AVSky.CloudLayer`). Below
  the base the material draws rain curtains under cells that rain at high cover: narrow (1-2 km)
  cores over about a fifth of the raining area, stretched ~10x along local up, thinning to 60% at
  the ground. Cells that do not rain exit
  after one atlas sample. `AV.Clouds.RainShafts 0` restores the plain layer.
* **Cloud shadows from orbit**: the sun's cloud shadow map (`CloudShadowExtent`) grows with altitude
  to the horizon distance + 50 km (150 km on the ground, at most `AV.Clouds.ShadowExtentMaxKm`
  1,500 km) in 20% steps; at the fixed 150 km the shadowed ground ended in a straight-edged square.
  More than `AV.Clouds.AirShadowsAboveKm` (15 km) above the cloud tops, clouds stop shadowing the
  atmosphere: seen from orbit those shadows were dark streaks and jagged fins across the disc.
* **Tracing**: the start distance grows with altitude to the horizon distance
  `√(h² + 2Rh)` plus 200 km (350–4,000 km), so the clouds are seen across the disc from orbit.

### Weather as a pure function

`AV::Render::Weather::Evaluate(params, direction, climate, time)` has no state, so there is
nothing to save, time warp just works, and every client agrees:

* **Zonal circulation**: `U(lat) = W(0.2 − 0.8 cos 6·lat) cos lat` gives easterly trades,
  westerlies and polar easterlies. The angular drift `U / (R cos lat)` has no polar singularity.
* **Synoptic field**: domain-warped fBm at about R/4 scale, advected upstream about the spin axis.
  Differential rotation would shear the field without bound, so it lives in **epochs** (6 h): the
  newest epoch blends in while the previous one fades. Every field is at most 12 h old, and a
  variance fix keeps the mid-blend from going grey.
* **Climate**: moisture and temperature come from `IAVPlanetSurface::QuerySurface`, once per body on
  a worker. On top of that: an ITCZ band, dry subtropical highs, convective storms where it is warm
  and moist (`Storminess`), rain from thick cover (`Precipitation`; 0 = never), snow below +1 °C at
  the ground, and dust storms where it is dry (`DustStorms`).
* **Camera effects**: rain, snow and dust visuals smoothed over 1.5 s; none under cover (below
  the ground or under water). Ground wetness and snow cover integrate in game time. Lightning
  strikes are Poisson events while a storm is overhead: a flash on the clouds plus
  `FAVLightningEvent`, so AVAudio can schedule thunder at distance / 343 m/s.
* **Haze**: rain and dust thicken and tint the SkyAtmosphere Mie layer around the camera. Rain
  and overcast add mostly absorption (grey, dim haze): the atmosphere's in-scatter is lit by the
  unshadowed sun, so scattering haze would wash storm ground out to a bright pale veil.
* **Storm look**: full-cover decks are thinned to 45% density (real overcast passes 10-30% of
  daylight), and rain streaks are 1-2 cm, translucent and dimmed by a `Shade` parameter under
  overcast, because translucency lighting ignores cloud shadows.
* **Wind in the air** (`IAVEnvironmentQuery::Wind`, used by AVFlight, later AVAudio): the weather
  subsystem registers above the AVCore stub and forwards gravity, air and altitude to it, then adds
  `Weather::WindAt`, about 1.2 µs a query:
  * Mean wind: the cell's 10 m wind follows a log law through the boundary layer
    (`clamp(0.4 × CloudBase, 150, 1000)` m; z0 0.03 m on land, 0.0002 m on water). A thermal-wind
    jet (2× the zonal circulation) grows from there to the cloud top, then decays above it. On
    TemperateHome that means about 25 m/s westerlies at 10 km and 30° latitude, and easterlies over
    the equator. CloudGiant gets jets of hundreds of m/s.
  * Gusts: frozen value-noise turbulence in the planet frame (150 m and 50 m scales) that drifts
    slowly in time, with σ = (0.10 + 0.25 × gustiness) × the mean wind, highest in the boundary layer.
    Vertical gusts are halved and vanish at the ground.
  * Storm cells: updraft cores in the cloud (up to ~12 m/s × storm) and rain-cooled downdrafts below
    the base (up to ~8 m/s), on a 3 km pattern.
  * All of it is continuous in space and time (under 0.2 m/s change per 120 Hz flight step, tested)
    and deterministic.
  * `AV.Weather.Wind` scales it; 0 gives calm air.
* **Wind on foliage**: `MPC_AVSky.Wind` carries the surface wind at the camera (engine axes, m/s;
  w = gustiness from storm and dust). The vegetation placeholder material bends each plant
  downwind by a tilt of `0.006 × speed × (1 + 3e^(−h/3 m))` rad with a quadratic profile, so a 10 m
  tree's top leans ~35 cm at 5 m/s and grass bends further for its size. The plant height comes
  from its world bounds, because instances are scaled placeholders. Speed is capped at 30 m/s. HISM components stop
  evaluating WPO past `AV.Vegetation.WindDistance` (60 m), so distant forests cost nothing.
  Megascans meshes bound by `av_bind_vegetation.py` keep their own wind unless they read `Wind`.
* **Terrain**: `M_AVTerrain` darkens and glosses wet ground (puddles on flats) and whitens
  up-facing surfaces with snow cover, with "up" measured from the planet centre.

### Worlds play differently

| Archetype | Clouds | Weather |
|---|---|---|
| TemperateHome | cumulus 1.4 km base, 45% cover | rain, thunderstorms in the rainforest belt, snow on cold ground |
| DuneWorld | thin dusty deck at 4.5 km, 10% | haboobs (`DustStorms` 0.7), a rare oasis shower, 22 m/s wind |
| CloudGiant | 20 km ammonia decks, full cover | constant lightning, ammonia snow, 120 m/s jets |
| AirlessMoon | none | none; stars by day, sharp sunset, planetshine at night |

## GPU budget and how to measure it

Kanpeki ran PR 4 at 88–102 fps (9.6 ms GPU at the spawn). The sky costs are designed to scale:

* Clouds: `AV.Clouds.Quality` 1/2/3 sets view/shadow/reflection sample scales (view 0.75/2/3, shadow 0.5/0.75/1, reflection 0.25/0.5/1) and the march
  distance (40/50/80 km). The material exits after the shape test in empty air, before any detail
  sample.
* Night: the sun's shadow maps turn off; the night light casts only while the sun is down.
* The stars are skipped by day; rain cylinders exist only while something falls.
* Weather CPU work runs on workers. An atlas is about 100k texels; the time is shown on the overlay.

**`AV.Render.Benchmark [frames]`** measures GPU time over the same view in four phases: baseline,
then clouds, stars and forced heavy rain added in turn. It prints each phase's increment to the
log and on screen. Run it at the spawn, at 2 km and from orbit.

## Console variables and commands

| Name | Default | Meaning |
|---|---|---|
| `AV.Sky.Enable` | 1 | sun, night light, stars, clouds, exposure from the frames |
| `AV.Sky.SetTime <h>` | | advance the clock to that local solar time at the camera |
| `AV.Sky.Warp <x>` | | clock warp (600 = a 12 h day in 72 s) |
| `AV.Sky.Stars` / `AV.Sky.StarBrightness` | 1 / 1 | star field |
| `AV.Sky.NightLight` | 0.08 | full-moon light as a fraction of the sun |
| `AV.Sky.NightFill` | 0.006 | moonless-night fill light (fraction of the sun) |
| `AV.Sky.NightShadows` | 1 | night light casts while the sun is down |
| `AV.Sky.PerPixelTransmittance` | 1 | per-pixel atmosphere transmittance on the sun |
| `AV.Sky.Exposure` / `AV.Sky.NightExposureBias` | 1 / −0.75 | post-process volume |
| `AV.Sky.SnowExposureBias` | 0.9 | stops of extra exposure by day while standing on snow, which auto exposure alone renders grey |
| `AV.Sky.ShadeFill` | 0.12 | daytime sky light added where Lumen rays hit something (stand-in for bounce off the terrain); 0 = off |
| `AV.Sky.LocalExposureShadows` / `AV.Sky.LocalExposureHighlights` | 0.7 / 0.85 | local exposure contrast by day; 1 = none |
| `AV.Clouds.Enable` / `AV.Clouds.Quality` | 1 / 2 | volumetric clouds |
| `AV.Clouds.SampleScale` | 1 | multiplies the view samples (0.5 at quality 2 = the engine's default count, for cost checks) |
| `AV.Clouds.Extinction` | 0.035 | extinction per metre at full density |
| `AV.Clouds.CoverOffset` | 0 | added to atlas cover in the material (tuning) |
| `AV.Clouds.RainShafts` | 1 | rain shafts below raining clouds (layer reaches sea level) |
| `AV.Vegetation.WindDistance` | 60 | metres past which foliage WPO (wind sway) is skipped |
| `AV.Vegetation.MaskDistance` | 0 | metres past which Nanite plants skip their leaf masks (0 = never); `AV.Perf.Bench` prices it |
| `AV.Weather.Enable` | 1 | weather model, atlas, effects |
| `AV.Weather.AtlasSeconds` | 2 | real seconds between atlas rebuilds (at most 120 game s apart) |
| `AV.Weather.Wind` | 1 | scale of the weather wind given to aircraft, player and audio |
| `AV.Weather.Precipitation` / `AV.Weather.Lightning` | 1 / 1 | effects |
| `AV.Weather.ForceRain` / `ForceDust` / `ForceStorm` | −1 | debug: forced weather in a zone anchored where the player was when the value changed (waits for the pawn, so startup commands work); the clouds, shafts, effects and wind all see it |
| `AV.Weather.ForceRadiusKm` | 20 | radius of that zone (fly out of it to see its rain shafts) |
| `AV.Clouds.MaxVisualWarp` | 8 | cloud noise drifts at most this many times real speed under time warp |
| `AV.Render.Benchmark [frames]` | | GPU A/B of clouds, stars and rain |

Overlay (`AV.Debug.Overlay`): `sky` (local time, sun elevation, night light, cloud layer),
`atmo` (haze), `weather` (cover, rain or snow, dust, storm, wind, wetness, atlas timings).

## Setting up in the editor

1. Build, open the project, then run `Tools/Editor/av_setup_sky.py`. It creates `MPC_AVSky`, the
   cloud noise textures (baked by `Tools/Editor/Sky/gen_cloud_noise.py`), `M_AVClouds`, `M_AVStars`
   and `M_AVPrecipitation`.
2. Re-run `Tools/Editor/av_setup_environment.py` so `M_AVTerrain` picks up wetness and snow.
3. Play. Missing VolumetricCloud and night-light actors are spawned at runtime (transient).

The brightest visible directional light gets `ForwardShadingPriority` 1 and the others 0, so the
sun, night light and night fill never compete for forward shading, translucency and fog. The
leader only changes when another light is 1.5x brighter, because a priority change recreates the
light's render proxy.

## Known limits and follow-ups

* Lumen hardware ray-traced reflections and the path tracer do not show volumetric clouds with a
  planet-centred SkyAtmosphere (an engine limitation in the Epic forum report). Moving the sky
  light covers the reflection capture; mirror-like water may still miss clouds.
* The stars are drawn over clouds in proportion to the clear sky at the camera, not per pixel. They
  are masked by scene depth, so trees, terrain and the planet seen from orbit hide them.
* Rain shafts are part of the cloud volume, so they are lit and shadowed like cloud but have no
  streak motion. Extending the layer to sea level spreads the same march samples over ~15% more
  height; `AV.Render.Benchmark` with `AV.Clouds.RainShafts 0/1` measures the difference.
* Forests are not visible from orbit yet: HISM vegetation streams out past LOD 4, and the far
  terrain material has no canopy tint. The fix is a vegetation-density channel in the AVVoxel vertex
  data (or the height shell) that the terrain material darkens with; it waits on WS1's PR 10.
* Wind is sampled at one point per query; AVFlight samples at the centre of mass, so there is no
  wing-to-wing gradient (fine for the 50 m+ gust scales). Terrain does not steer the wind yet
  (no ridge lift or lee rotors), and the altitude is above the mean radius, not the ground.

## Disasters and climate eras

Other worlds overlay disasters on this weather model: `WorldParams.Hazards` (eruption ash columns,
haboob walls, ice storms, superstorms) and era offsets to temperature, moisture, storms and dust.
See [Hazards.md](Hazards.md).

# Climate eras and natural disasters (other worlds)

Every world other than the home planet has its own climate and its own disasters, from calm to
extreme: quakes, eruptions (lava or cryovolcanic), meteor showers, ice storms, haboobs, solar
particle storms and gas-giant superstorms. Two new worlds show the range: **Cinder**, a volcanic
world, and **Rime**, a frozen moon. The home planet keeps its existing weather and has no
disasters yet (an empty profile).

## Architecture

```
AVPlanetGen archetype (data)                  AVCore Pure/AVHazards.h (pure C++17, CI-tested)
  HazardProfileDef: climate class,      ──►     BodyProfile = cycle + hazard defs + vents
  cycle, hazard defs, vent layer                ClimateAt(T)        era severity, offsets, scales
  Volcano landmark layer (real cones)           CollectEvents(T0,T1) deterministic event list
        │ MakeHazardProfile()                   Evaluate(dir, T)    what a point feels now
        ▼                                       Contribute()        per-event weather overlay
IAVPlanetDescription::HazardProfile             ImpactsNear()       meteorite impacts near a point
        │
        ▼
AVRender UAVHazardSubsystem (IAVHazardQuery) ── events ──► UAVWeatherSubsystem (WorldParams.Hazards,
   worker collect every 2 s, 10 Hz camera eval               era offsets, storm/dust scales, gas wind)
   camera shake, meteor streaks, impact flashes,   ──► event bus FAVHazardEvent ──► AVAudio (rumble,
   lava glow, AV.Hazards.* commands                                               blasts, booms)
                                                  ──► IAVHazardQuery ──► AVUI alerts, AVAudio radio static
```

Nothing is saved or replicated: every event is a pure function of (body seed, hazard def, place,
time). Two clients, or a save reloaded a week later, see the same eruption at the same minute.

## The model

**Recurrence.** Time is cut into windows of length `W = max(600 s, 2 (DurationMax + WarningLead))`.
Each (def, cell or vent, window, slot) hashes to a Poisson draw with mean
`W / MeanInterval x RateScale`, so the long-run rate is exact and no event can straddle more
than two windows. Placement is by kind:

* Regional (quake, haboob, ice storm, superstorm): one cube-sphere cell grid per body (at most
  48 x 48 per face), filtered by the def's latitude band. Storms drift along a great circle at
  `MoveSpeed`.
* Vent (eruption): the archetype's Volcano landmark layer, enumerated once per body with
  `PlanetGenerator::EnumerateLandmarks`. Every eruption comes out of a real cone in the terrain.
* Global (meteor shower, solar storm): one stream per body.

**Climate era.** Severity follows a two-tone cycle,
`S(T) = Baseline + Amplitude x (0.7 sin(2 pi T / P + phi1) + 0.3 sin(2 pi T / (0.37 P) + phi2))`, phases hashed per body, clamped to
0..1 and named Calm, Unsettled, Severe or Extreme. Hazard rates scale by `RateScale = 4^(2S - 1)`
(x0.25 when calm, x4 when extreme). The weather's storminess and dust storms scale by
`(0.6 + S) / (0.6 + Baseline)`, which is exactly 1 at the baseline and on bodies without a cycle,
so the home planet's weather does not change. Temperature and moisture shift by the cycle's
swing times the normalised signal.

**Physics.**

* Quakes: magnitude `M = 3 + 5 s`. Peak ground acceleration follows Joyner and Boore (1981),
  `log10 PGA = -1.02 + 0.249 M - log10 R - 0.00255 R`, with `R = sqrt(d^2 + 7.3^2)` km. The felt
  radius is where PGA falls to 0.002 g. Shaking is felt on a log scale (`FeltShake`), like Mercalli.
  Airless, dry bodies ring for longer (`Ringing`: the Moon's quakes last 10 minutes or more).
* Eruptions: a column of radius 1.5 + 6 s km, an umbrella cloud of radius 6 + 20 s km and a downwind
  ash ellipse whose front advances at 15 m/s. Plume height follows Mastin et al. (2009). Cryovolcanic
  eruptions snow ice instead of dropping ash and have no lava glow.
* Meteor showers: visible rate needs air (ablation at 80 to 110 km). Impacts are sampled on a
  10 km lattice in 4 s slots, with energies from 1 t to 1 kt TNT, mostly small.
* Solar storms: dose rate falls as `exp(-column / 1000 kg/m^2)` with the air column above the
  point. They add radio static and aurora on the night side.

## Worlds

| World | Climate | Disasters (mean interval) | Era cycle |
|---|---|---|---|
| Moon | Barren | moonquakes 6 h (ringing x8), meteor shower 18 h, solar storm 30 h | none |
| DuneWorld | Arid | haboob 8 h (25-70 km walls, 14 m/s, lat 5-50), quake 30 h, meteors 60 h, solar 80 h | 0.45 +/- 0.35 over 120 h, +/-8 C |
| CloudGiant | Tempestuous | superstorm 6 h (150-600 km, 30 m/s), meteors 40 h, solar 50 h | none |
| **Cinder** (new) | Volcanic | eruption 120 h per vent, quake 4 h, meteors 90 h, solar 40 h | 0.6 +/- 0.35 over 60 h, +/-15 C |
| **Rime** (new) | Glacial | ice storm 6 h, cryo eruption 150 h, tidal quake 5 h, meteors 40 h, solar 70 h | none |
| Home | (none yet) | none | none |

Cinder: 420 km, 0.69 g, a thin hot CO2/SO2 sky (30 kPa, 330 K). Biomes are lava fields, ash desert,
pumice slopes, fumarole fields and scoria highlands, with volcano cones 1.2 to 3.5 km high, calderas,
cinder cones and basalt columns. It orbits the sun at 0.64 AU.
Rime: 260 km moon of the gas giant, tidally locked, 0.13 g, N2/CH4 at 9 kPa and 95 K. Biomes are snow
plains, blue ice, penitente ridges and frost-dusted regolith, with cryovolcanoes, craters and ice spires.

All of this is data in the archetype (`HazardProfileDef`), never code, so a new world is a new
profile.

## Unreal side

* `UAVHazardSubsystem` (AVRender): collects events on a worker every 2 s (lookahead 3 min, longer
  under time warp, up to 6 h), evaluates the camera at 10 Hz and publishes warning, onset, clear and
  impulse events. It owns the camera shake (`UAVHazardCameraModifier`, faded out between 30 and
  300 m above the ground), meteor streaks (additive `M_AVMeteor`), impact flashes and up to four lava
  glow lights within 400 km.
* Volumes ride in the volumetric cloud pass. `UAVHazardSubsystem::GetCloudVolumes` hands up to
  four of them to `M_AVClouds` (MPC_AVSky `HzVol0..15`), which raymarches them with the clouds, so
  the renderer self-shadows and multiple-scatters them, they cast shadows on the ground and meet the
  terrain at its depth. While one is live the sky stretches the traced layer down to the ground and
  up past its top (in 2 km steps).
  * Eruption column: rises from the crater at ~120 m/s to its plume height (Mastin), widening with
    height (half-width ~0.1 z: Morton-Taylor-Turner entrainment; 0.16 made a 9 km-wide mass that
    read as a cloud bank), with a
    cauliflower outline from lobes about the column's own size, bent downwind, rounded at the
    overshooting top (two octaves of lobes: half the column radius and ~900 m, boiling upward at
    15 m/s). Past neutral buoyancy (~0.8 of the height) it spreads into a lumpy umbrella at ~25 m/s
    that drifts downwind. Single-scattering albedo 0.8 grey-brown (ash scatters most of what it
    intercepts; the column looks dark because it is optically thick and shadows itself, and 0.3
    rendered a flat haze), paler higher up where steam condenses; extinction 0.02 /m. The lowest
    1-2 km are lit from below (`AV.Hazards.LavaNits`, default 25 cd/m^2; the crater fountain's lowest
    ~100 m 30x that): barely visible against daylit ash, a glow standing over the horizon at night.
  * Cryo plume: drawn as the lit translucent mesh by default (the raymarched plume did not show on
    Rime in round 6; `AV.Hazards.CryoCloud 1` brings it back for investigation). A narrow white jet of ice (vent 150-400 m, half-width 0.07 z, extinction 0.03 /m
    thinning to 55% at the top) at 45% of the height, barely bent by the thin wind. 0.012 /m with a
    wide spread read as a grey overcast sheet.
  * Haboob: the whole outflow disc, with a ragged front whose head stands 1.5 to 3 km high just
    behind the edge, lower farther back and on the flanks, billowing and churning upward as it
    drifts; extinction 0.012 /m, so visibility inside is a few hundred metres. Albedo is 0.85 of the
    body's dust colour, at most 0.72, so the sunlit head does not clip.
  * Superstorm (gas giants): the cloud-top albedo of the deck is tinted with the storm (bright
    arms and eyewall, darker moats, a dark eye), which is what reads from above and as far as the
    deck is drawn (density inside an already opaque deck showed only a flat grey oval): three narrow
    log-spiral bands (phase 3 theta + 7 ln r) between wide dark moats, and the towers take the
    deck's own colour (grey towers greyed the whole disc); and spiral
    bands and a towering eyewall rising through the deck, with a
    clear eye (the deck's own cloud thinned to 12%), turning once in ~40 min. Between the arms the
    upper deck is cleared (to 15% above half its height, as the moats between rain bands), so from
    above the arms stand as bright ridges over a darker, lower floor.
  * Cost: every test is bounded before a texture is read, and with no live event the material does
    one uniform branch and the traced layer keeps its normal height, so an idle world pays nothing.
  * Bodies without a cloud layer (airless moons) fall back to lit translucent meshes
    (`M_AVHazardVolume`). `AV.Hazards.CloudVolumes 0` forces the meshes, for A/B.
* Onsets are fast where nature is: an event reaches full strength in a fraction of its duration,
  capped at 20 s for eruptions, 40 s for a haboob's wall, 90 s for ice storms and 120 s for superstorms.
* The alert picks the event that matters most here: strength times a weight (meteor shower 0.4,
  solar storm 0.9, others 1). A cryovolcanic eruption is announced as CRYOVOLCANO (`bLeadIsCryo`). A going eruption within 1.2x its reach keeps the alert up even where
  its ash does not fall (upwind of a column in plain view).
* `UAVWeatherSubsystem`: copies the live events into `WorldParams.Hazards` every frame and rebuilds
  the cloud atlas early when the event list or era changes. Ash goes into the dust channel and
  tints the blowing particles grey; eruptions raise cover and convection; ice storms snow at any
  temperature and add icing; superstorms scale the gas giant's jets.
* AVAudio: quake onset plays a low ground-borne rumble (heard through the floor even on airless
  bodies), eruption blasts and meteor impacts play as pressure waves (delayed by distance, silent in
  vacuum), and solar storms add radio static.
* AVUI: the alert strip shows the lead disaster (`HABOOB IN 2 MIN`, then `HABOOB`; a warning at
  severity 0.6 or more) and `RADIATION` (caution 1 mSv/h, warning 20 mSv/h, x0.1 in a sealed cabin).
  Warnings on the HUD pulse by flashing a red plate and outline behind the text for 0.22 s of every 0.6 s; the
  text stays at full strength (blinking it off, then dimming it to 60%, made it easy to miss over bright sky).
  A moving storm counts down to when its edge reaches the camera (during its warning and while it
  crosses the gap), not to its onset somewhere else; one passing to the side never alerts.
  `AV.UI.Alerts` logs what the strip holds (warnings blink, so a screenshot can miss them).
* Snow, rain and blowing dust are lit by the sky as well as by the translucency lighting volume
  (`AmbientScale` x `RainGlow`), so flakes stay white under a storm deck.

## Console

| Command | What it does |
|---|---|
| `AV.Hazards.Trigger <quake\|eruption\|cryo\|meteors\|blizzard\|haboob\|solar\|superstorm> [sev] [km] [s]` | start one near the camera after a 20 s warning (quakes 3 s). Eruptions use a real vent only within 25% (or 3 km) of the distance asked. For a haboob, km is the distance to its wall, which comes in at 20 m/s |
| `AV.Hazards.List` | log the live events, distance, phase and timing |
| `AV.Hazards.Quiet <s>` / `AV.Hazards.Clear` | hide natural events for s seconds (0 ends it) / end every triggered event; the self-test uses both so each stage shows only its own event |
| `AV.Hazards.Stats` | one line: volumes drawn, meteor streaks, lava lights, camera shake, the sample at the camera |
| `AV.Hazards.SelfTest [stages] [shots]` | scripted tour (AVPlayer): eruption, lava at night, quake (and none 600 m up), meteors at midnight, solar storm on the Moon, blizzard and cryo plume on Rime, haboob on DuneWorld, superstorm on CloudGiant; it travels, sets the time of day, triggers, turns toward each event, saves `AVHazardTest_*` screenshots, measures each frame (blown-out share, contrast against a "before" frame, meteor streaks as elongated bright components, dark flakes, lava-lit pixels) and logs PASS/FAIL. Viewpoints are chosen so the whole shape fits the frame: the eruption from 40 km, lava at night from 10 km, the cryo column from 12 km, the superstorm from 60 km up and 150 km out. The view is aimed every tick at the subject's marker (yaw and pitch from the camera's actual rotation). Every shot logs each marker's screen position, size, whether it is in the frame and above the geometric horizon; column, plume, storm and meteor shots are followed by the same view with `AV.Hazards.DebugPaint 1` (`_paint`) and, for columns and plumes, with `AV.Hazards.CloudVolumes 0` (`_mesh`). Checks then use the subject's own pixels: paint inside its projected box, and in the normal frame the painted pixels against those around them. Meteor shots wait for a streak in the frame near its brightest and look for it in its projected box. Motion blur is off for the run |
| `AV.Hazards.DebugPaint 0/1` | paint every disaster volume (cloud pass) and meteor a flat, opaque magenta, to see exactly which pixels they cover |
| `AV.Hazards.Era <0..1>` | force the climate era (-1 follows the cycle) |
| `AV.Hazards.Enable`, `Shake`, `Meteors`, `LavaGlow`, `Volumes`, `CloudVolumes`, `LavaNits`, `RefreshSeconds` | switches |
| `AV.Debug.Overlay` | `hazards` lines (era, events, PGA, ash, radiation, lead event) and a `weather hazards` line |

## Known limits

* Meteors are drawn at physical brightness, so in daylight only the rare fireball shows. Watch
  showers at night.
* Superstorms on a gas giant change the winds and the overlay. The gas giant's own cloud deck has no
  storm shape for them yet.
* Ash and blowing dust share the precipitation cylinders; there is no Niagara ash fall or lava
  fountain mesh yet. Lava on the ground is lit by point lights; the fountain is the column's emissive.
* Quakes shake the camera but do not move terrain or props; no landslides.
* The home planet has no profile yet: its disasters need a decision on how often play should be
  interrupted there.

# Gas-giant flying saucer (AVFlight + AVCore)

Most worlds in the AetherVoxel system are gas giants. They have no ground: going "down" means
sinking through cloud decks into ever denser, hotter gas until the pressure crushes whatever went
in. The saucer is the one craft built for that. This document covers the atmosphere model, the
saucer's flight and hull physics, the Unreal side, and how to test it.

## 1. The gas-giant atmosphere (AVCore, `Pure/AVGasGiantAtmosphere.h`)

**Datum.** A gas giant's "radius" (CloudGiant: 2,400 km) is a reference level where the gas is
at P0 = 160 kPa, T0 = 165 K, ρ0 = 1.6 kg/m³ (the preset's sea-level values). Above it the existing
exponential model holds. Below it (`BodyEnvironmentModel::bDeepAtmosphere`) the gas follows a
**dry adiabat** — the convective interior of a giant planet is well mixed, so temperature rises
linearly with depth at the adiabatic lapse rate and pressure and density follow the polytrope:

    Γ = g0 (γ−1) / (γ R)          R = P0 / (ρ0 T0)          (CloudGiant: R ≈ 606 J/kg/K, Γ ≈ 5.19 K/km)
    T(d) = T0 + Γ d
    P(d) = P0 (T/T0)^(γ/(γ−1))
    ρ(d) = ρ0 (T/T0)^(1/(γ−1))

So 5 bar is ~12 km down, 20 bar ~34 km (340 K), 200 bar ~94 km (655 K). γ comes from the
archetype (1.4; 1.3 for CO2 worlds).

**Layers by pressure** (Jupiter-like chemistry): upper haze (above the cloud top), ammonia decks
(< 2 bar), ammonium hydrosulfide (2–5 bar), water clouds (5–20 bar: convection and lightning),
deep atmosphere (20–200 bar), abyss (> 200 bar).

**Winds.** Zonal jets by latitude, U = J cos φ [0.6 cos(Nφ) + 0.4 cos⁸φ] (alternating belts and
zones plus a strong equatorial jet), strengthening by (1 + DeepJetGain) toward the water clouds
(thermal wind) and holding below. Turbulence: two octaves of advected value noise whose σ is set
per layer (water clouds roughest) plus wind shear; the water layer adds 6 km convective cells with
updrafts up to 35 m/s and lightning in the cores. Everything is a pure, seeded function of
(position, time): every system that asks sees the same storm. Continuity is tested (no wind jumps
between neighbouring 1.25 m samples).

**Who uses it.** AVRender's `UAVWeatherSubsystem` swaps its surface weather for this model on any
body without a solid surface, so `IAVEnvironmentQuery::Wind` gives every vehicle (aircraft too)
the jets and gusts, and `IAVWeatherQuery` reports the layer and lightning rate. The parameters come
from the planet's atmosphere data (`AV::GasGiant::MakeParams`: jet speed = WindSpeed, cloud top =
CloudBase + CloudThickness, convection = Storminess), seeded by the body id.

## 2. The saucer (AVFlight, `Pure/AVSaucerModel.h`)

15.5 t, 14 m disc, 3.4 m thick plus a 2.5 m glass dome. Same integrator, frames and contact solver
as the aircraft (rotating body frame, pseudo-forces, 120 Hz).

| Force | Model |
|---|---|
| Field-lift drive | up to 340 kN along body Z (2 g on CloudGiant), 60 % reverse (to sink through dense air), 0.35 s spool |
| Translation thrusters | 95 kN in the disc plane |
| Gyros + field vanes | 600 / 600 / 400 kN·m |
| Disc aerodynamics | low-aspect-ratio lift slope 1.83/rad, stall 32°, broadside drag 1.17 + 0.045, compressibility above M 0.62, pitching moment fed forward by the fly-by-wire |
| Buoyancy | ρ V g with V = 300 m³ (tens of % of weight deep down) |
| Contacts | three landing legs + rim, belly and dome hull points (shared solver with the aircraft) |

**Fly-by-wire.** STATION holds position over the frame (stick = velocity command, collective =
climb rate, altitude and heading hold when centred). DRIFT holds position relative to the local
air mass instead — in a 150 m/s jet that is the only sane way: holding station against it would
put hundreds of kPa of dynamic pressure on the hull. DIRECT is rates and a lift throttle. The disc
tilts into commanded accelerations, but the tilt fades with dynamic pressure (a tilted disc at
speed is a wing pushing down). A radar-altitude flare limits the sink rate near the ground.

**Hull.** Four stresses, each 1 at its limit: pressure (outside / 120 bar rating), skin temperature
(skin heat capacity 6 MJ/K, convective heating ∝ (ρV)^0.8, 1.5 MW active cooling, radiative loss;
limit 620 K), dynamic pressure (300 kPa), load factor (8 g). Above 1 the hull loses integrity at
0.08(s−1)+0.5(s−1)² per second; pressure stress ≥ 1.3 implodes it at once; below 35 % integrity the
cabin leaks. Entry heating is Sutton–Graves on a 7 m effective nose radius.

**Shield.** A field that multiplies the pressure rating by 1.6 (192 bar) and cuts convective heat
transfer to 25 %. It drains 1.5 MW from a 900 MJ store (10 min) and recharges at 0.5 MW when off;
an empty shield trips and stays off until switched off and on again.

What that means in play (pure tests): unshielded, the saucer is comfortable to ~60 km down,
in caution near 75 km, and a slow dive fails at ~80 km (129 bar, 578 K). Shielded it can work at
85 km for the shield's 10 minutes. At 100 km nothing survives.

## 2b. Anywhere, any speed: VECTOR mode and the inertial field drive

The fourth fly-by-wire mode is for going places. The pilot points the saucer and sets a speed; the
saucer flies that speed along its nose (body X), from 0.1 m/s to 12.5 km/s (45,000 km/h), or holds a
fixed point of the planet's frame when the setpoint is 0 — over a city, inside a 150 m/s jet stream,
or 1,400 km above a gas giant "in the ether".

**Inertial field drive.** It accelerates every mass element of the craft alike, up to 500 m/s², the
way gravity does. Crew and structure are in free fall inside it, so it loads neither: the felt load
factor and the hull's g-stress only see aero, buoyancy, lift-drive and contact forces. It cancels
gravity, the rotating frame's pseudo-forces, buoyancy and the aero force, and closes a velocity loop:

    a_cmd   = Kv (v_cmd − v) + ∫,   |a_cmd| ≤ 500 m/s²        (Kv 2/s, spool 0.25 s)
    a_field = a_cmd − g − a_pseudo − (F_aero + F_buoy)/m
    v_cmd   = nose · min(setpoint, envelope)      or   Kp (r_hold − r), Kp 0.5/s, when holding

Turn rates are capped at 0.8 · a_max / |v| so the velocity always keeps up with the nose (50°/s slow,
2.7°/s at 30,000 km/h): it really goes where it points. Wings level themselves when the roll stick
is released. Moving, it keeps 8 m off the ground (it lifts off a pad by itself); descending, the
Station flare limits the sink rate.

The velocity is led round with the nose (feed-forward ω × v, with the field's 0.25 s lag made up), not
dragged after it. That matters in air: a lagging velocity is an angle between the path and the disc.

**Envelope protection** (on by default, P toggles it) caps the setpoint where the hull survives —
the field moves the mass, but the air still pushes on the skin:

| Limit | Rule | Home planet, bare / shield on |
|---|---|---|
| drag load | ½ρv² S C_D(M) k / m ≤ 0.8 · 8 g (wave drag included) | sea level 295 / 328 m/s |
| dynamic pressure | ½ρv² k ≤ 0.8 · 300 kPa | |
| entry heating | Sutton–Graves flux · nose area · k_t ≤ 0.7 · cooling power | 40 km: 1,600 / 2,700 m/s |
| terrain | 150 m/s + 3/s × height above the ground | 1 km up: 3,150 m/s |

The first three rows are limits on the speed through the *air*, the setpoint is speed over the ground,
so the wind counts: a headwind comes off the cap, a tailwind adds to it, and wind through the disc costs
the lift it makes. Both are held peaks (6 s), so a gust does not find the saucer at the edge. Before,
10 m/s of headwind took the load from 0.8 to 1.3 of the limit (the drag is steep near Mach 1) and the
hull was gone after 20 to 30 s with nothing but `LIMIT DRAG` on the panel. The other way to lose it was
turning: at 295 m/s 5° of incidence are the g limit, and a full pull-up made 12°. Now the pitch rate is
held back as the incidence nears what is still free (at least 13°/s remain in the test), and where the
flare bends the path away from the nose (diving at the ground) the speed comes down with the angle.
Pure test: ±30 m/s of wind, gusts, full pitch and yaw at 3,000 km/h asked, worst load 1.04 of the limit
for an instant and 0.1 % of the hull.

**When the hull does wear** (protection off, the deep layers) the panel flashes `HULL OVER ITS LIMIT` with
the first load past one, then `HULL 75 %`, `50 %` and `25 %`, each with what to do about it, and the log
says which load it was. Wear is at most 15 % a second however hard the abuse, so there are 7 s to act
(it was gone 0.2 s after the first warning on Kanpeki). A lost hull has no drive: it falls,
takes no Vector, hold or jump, and says so. **Z** in the wreck gives a new one, hovering in Station at
least 50 m above land (clear of the trees) or 15 m above water.

k is the shield's **field sheath**: with the shield on the aero force and the q̄ load fall to 30 %
(and convective/entry heating to 25 %, as before). So 30,000+ km/h is open in space and above
~85-100 km of a home-like atmosphere with the shield on; low in thick air the saucer is held near
Mach 1. With protection off the pilot can push past every limit, and the hull pays (pure test: Mach 9
at 2 km wrecks it). Speed setpoint ladder: Shift/Space up, Ctrl down, ×10 per 2 s held plus 1 m/s²
linear, so a tap is a few tenths of a m/s and ~10 s reaches orbital speeds; Z is all stop.

Pure test results: 0 → 32,400 km/h in 18 s in space with 0.000 g felt, velocity 0.00° off the nose
after a 25° pull-up at 9 km/s, all stop and then < 0.2 m drift in 60 s; creeping at 0.3 m/s 10 m above
the ground; holding a point in a 110 m/s jet stream on CloudGiant to < 3 m.

## 2c. Wormhole jump

B opens a wormhole to the navigation target (N cycles bodies, skipping the one the saucer is at, and
flashes the pick). It needs the drive on and the saucer off the ground. A jump costs 300 MJ of the
900 MJ shield store, and the field then needs 8 s to recover.

### The sequence

The animation is a pure timeline (`AVFlight Pure/AVWormholeFx.h`, tested in `AVWormholeFxTestCases.h`).
It is shot as one continuous take in three acts:

| Act | Length | What you see |
|---|---|---|
| Charge | 4 s (`JumpChargeSeconds`) | A flickering point of light 45 m ahead ignites, then the mouth irises open with a soft overshoot. Its accretion ring spins up (plasma filaments flowing in three layers) and the throat starts bending the stars behind it. The view first narrows a little (anticipation), then begins to stretch. In the last quarter the throat fills with the destination's light, colour fringing creeps in at the frame edge and a low shake builds. B cancels: everything collapses back over 0.6 s. |
| Transit | 1.6 s | The saucer lunges: the mouth rushes at the camera and its rim sweeps past, the field of view kicks out to +34°, and the shake and radial blur peak. A tunnel closes round the saucer, with streaks rushing past toward a bright vanishing point. A white-out peaks halfway, and **the jump happens under it**, so the frame hand-off and terrain streaming are never seen. |
| Exit | 2.2 s | The saucer bursts out of a second mouth, which sweeps behind and collapses. The tunnel thins away, the view springs back to its rest field of view with one soft overshoot, and the planet fills the windscreen. |

The tests check that no camera channel jumps between acts or between frames at 120 fps, that the
white-out is total at the teleport (and above 90 % for 50 ms either side), that everything returns
to rest, that a cancel collapses cleanly, and that the shake stays within its bound.

How the pieces are built:

* **Mouth**: a procedural torus with `M_AVWormholeRing`, an additive ring of plasma filaments,
  hottest on its inner edge.
* **Throat**: a thin lens with `M_AVWormholeThroat`. Refraction (pixel-normal offset) pulls the
  background round the rim. It also shows log-spiral arms, a photon ring, stars streaming out of
  the centre and the destination's colour (`WormholeDestinationColors`).
* **Tunnel**: a 900 m spindle round the saucer (`HullMesh::Tunnel`) with `M_AVWormholeTunnel`, made
  of two layers of dashed streaks, pulsing rings and a vanishing-point glow. It is opaque enough to
  hide the outside.
* **Camera**: field of view and a smooth hand-held shake (`WormholeShakeDegrees`). The chase
  camera's lag is off during the transit, so it does not swoop across the teleport.
* **Post-process**: `M_AVWormholePost`, a camera blendable that runs after tonemapping. It adds a
  radial zoom blur, colour fringing, a tinted vignette and the white-out. Its weight is 0 when no
  jump is under way.
* **Light**: the wormhole light follows the mouth, then the tunnel's streaks wash over the cockpit.

All the materials come from `Tools/Editor/av_setup_saucer.py`. Without them, the old glow-ring look
stands in and the jump still works.

Where it comes out (AVOrbital `Pure/AVWormhole.h`, `PlanJumpArrival`):

* distance: 0.6 body radii above the surface (the disc spans 77° of a 90° view), never lower than
  30 km above the atmosphere top or highest peaks, never past half the body's sphere of influence.
  Home 300 km, Moon 90 km, DuneWorld 372 km, CloudGiant 1,440 km;
* on the **day side**: 35° from the sub-solar point, leaning toward the side the saucer came from,
  so the planet is lit with its terminator on one limb;
* **at rest** in the body's rotating frame, nose at its centre, disc up toward its north: the
  saucer arrives in VECTOR with setpoint 0 and holds the point on its field drive (arrival gravity
  0.6-4.3 m/s², about 1 % of the field).

AVOrbital does the move (`IAVOrbitalNavigation::JumpTo`): it stops the autopilot, cruise and rails,
teleports the focus into the target's frame (`UAVFrameSubsystem::TeleportFocus`, floating origin
included) and writes the arrival state through `IAVOrbitalVehicle`. Time warp and the cruise drive
work as before; the cruise drive (J) is still the way to cross the system at 10^9 m/s without a jump.

## 2d. The giant from orbit and the hand-off to the clouds

From orbit a gas giant is one analytic sphere, not a mesh: `M_AVGasGiant` traces the view ray
against the true cloud deck (14 km over the datum, above the highest sky islands) inside a 3 %
larger engine sphere, so the limb is a perfect circle at any size. It is shaded from two pure
sources (`AVCore/Public/Pure/AVGasGiantLook.h`, tests `GasGiantLook`):

* **The cloud-top map**, baked once per giant by `UAVGasGiantLookSubsystem` (AVCore, shared with
  AVRender): 1024 px within a fraction of a second, then 4096 x 2048 (`AV.GasGiant.MapSize`) with a
  linear-light mip chain. Belts and zones come from the same jets the saucer flies through (zone
  where the shear is anticyclonic), with folded, turbulent edges in proportion to the shear, long
  streaks inside, near-equatorial hot spots with plumes, mottled bluish polar caps and seeded
  vortices that swirl the flow around them: one great red-orange oval with a pale hollow at
  15-30 deg south, white ovals, dark barges, polar cyclone rings, many small eddies. Colours are the
  archetype's `Gas.BandColors`, muted and scaled to physical albedos (zones ~0.65, belts ~0.3).
* **Haze optics**: Minnaert limb darkening, two-way haze transmission and single-scattered haze
  light (dim, slightly ruddy limb at low phase, a glowing bluish crescent at high phase), plus a
  thin additive rim against space (`M_AVGasGiantRim`: grazing optical depth of the haze, lit at
  the tangent point). Luminance = radiance per unit irradiance x the scene sun's lux, so the giant
  sits right under auto exposure.

Hand-off: the impostor is a scaled-down model parked nearer than the body, so by its own depth it
would hide the volumetric cloud deck. From 270 km down to 210 km (`AV.Orbital.GasImpostorAltitude`
150 km plus twice `AV.Orbital.GasImpostorFade` 60 km) it blends to **true depth**: a pixel depth
offset pushes the depth it writes out to the true distance of the analytic deck. The volumetric deck,
tinted from the same map (`M_AVClouds`, MPC `GasLook`, `AV.Sky.GasDeckTint`), then draws over the
impostor wherever the clouds are traced, and the impostor fills in only where they are not, so there
is never a hole between the near deck and the far disc. The sky's aerial perspective now hazes the
impostor by its true distance, so its own haze is cut to `AV.Orbital.GasActiveHaze` (0.5). It stays
as the far backdrop down to `AV.Orbital.GasImpostorFloor` (40 km, over the 20 km cloud layer) and
dithers out over the 20 km above that. `AV.Orbital.GasTrueDepth 0` restores the earlier
near-to-far dither hand-off for comparison. `AV.Orbital.GasStorms goto` parks the vehicle 2,500 km up
looking down at the great oval. Precipitation
and dust are no longer drawn more than 3 km above the cloud tops (the "dark dots" seen from 1,440 km
were ammonia snow particles around the camera).

Setup: run `Tools/Editor/av_setup_orbital.py` (new) and re-run `av_setup_sky.py` (cloud material and
the new MPC parameter). `AV.Saucer.Jump CloudGiant` shows the giant from 1,440 km; the overlay's
`Giant` line gives the map size, bake time, opacity and sun illuminance. `AV.Orbital.GasRim 0`
turns the rim off for comparison.

## 2e. Parked vehicles stay on their own body

Before this, every frame handoff re-expressed every anchor that was not carried into the new frame. A saucer
or aircraft left parked at home was put at the same frame-local spot around the Moon, usually inside the
ground or in empty space, and it fell or drifted away: the player came back to nothing.

Now a vehicle belongs to the body it stands on (`UAVFrameAnchorComponent::bStaysOnBody`, set by the saucer
and the aircraft). AVCore's handoff asks `AV::BodyResidency` (`Pure/AVFrames.h`) what to do with each anchor:

| Case | Move |
|---|---|
| the focus, or attached to it (the vehicle the player rides, a seated pilot) | Travel, and it takes the new body as its own |
| not bound to a body | Travel (as before) |
| parked on the body being left | Leave: hidden, no collision, no tick, its body-local pose kept |
| away, and the new frame is its body | Return: put back where it stood, then shown |
| away, and the new frame is a third body | StayAway: nothing changes |

The ride case covers the wormhole jump: the piloted saucer is the focus, so it travels and now belongs to
the target body. A vehicle that is away cannot be found, boarded or picked as the nearest one, the movement
components skip their step, and Place* never reuses one. The log names each vehicle that stays or comes back,
and the handoff line counts them.

In game, `AV.Saucer.ParkTest [Body=Moon]` (on foot, near a parked saucer and aircraft) goes to Body on foot,
checks both wait at home, comes back and checks they stand where they did, then boards the saucer, jumps to
Body and home again, and checks the ridden saucer travelled while the aircraft stayed. It logs
`Park test: PASS/FAIL ...` per check and `Park test: PASSED|FAILED` at the end.

## 2e. Inside the giant, below the cloud deck

The volumetric cloud layer spans the datum to the cloud tops and the SkyAtmosphere's ground is the
datum, so below it nothing stood for the air: a saucer at 4 bar saw a black starfield under the cloud
base (full playtest, PR 50). Physically it is inside an optically thick haze lit only by daylight
diffused down through the decks.

`Pure/AVGasGiantDepth.h` (AVCore, tested) gives the medium at the camera's depth: haze extinction
(the same terms as the saucer's VIS instrument, smooth across layer boundaries), the optical depth of
the decks above, the sun's remaining beam `exp(-tau/mu0)`, and the diffuse light by two-stream
diffusion with each layer's absorption (the hydrosulfide haze absorbs blue, so the light browns with
depth; the deep layers fade to a dim red murk). On the CloudGiant at 10 km down (4 bar): visibility
about 12 km, tau about 9.6, no direct sun, diffuse daylight about 12 % and brown. At night it is black
apart from lightning.

`UAVAtmosphereSubsystem` draws it from the top of the deck down (easing in over its top 3 km). Seen from
inside, the volumetric march is dark and grainy, so the cloud material clears the deck within ~12 km of
the camera by the same blend (MPC `GasLook.w`) and its base thins into the haze below (`av_setup_sky.py`),
so there is no cloud wall at the datum: its own
exponential height fog, made uniform round the camera (density from the depth, height at the camera,
minimum falloff), lit with the haze luminance, with the remaining beam as a forward glow. The sun
light is dimmed and tinted to beam plus downwelling diffuse light and its disc widened, so the saucer
is lit softly from above. Stars are hidden. Precipitation follows the layers (`PrecipitationAtDepth`): ammonia snow in the decks,
thin through the hydrosulfide haze, rain in the warm water clouds, nothing in the deep atmosphere; the
streaks are shaded to the dim light. Everything is restored above the deck. Auto exposure adapts to the
haze, so `DeepHazeGain` barely changes a uniform view: brightness differences show at the hand-offs. CVars:
`AV.Atmosphere.DeepHaze` (on/off), `AV.Atmosphere.DeepFogScale`, `AV.Atmosphere.DeepHazeGain`.
The debug overlay shows a `deep haze` line.

## 3. Unreal side

* `AAVSaucer` (pawn): hull generated from `Pure/AVSaucerHullMesh.h` — the same profile the flight
  model uses — into one `UProceduralMeshComponent`: seven surfaces of revolution at 192 segments
  with analytic normals, tangents, panel UVs and edge/cavity masks; convex collision; legs and
  interior from the same generator. No imported mesh, no faceting, no voxels.
* Materials (`Tools/Editor/av_setup_saucer.py`): procedural PBR with panel seams, rivets, brushed
  titanium, ceramic heat tiles, edge wear, cavity AO, and live state layers — heat-bluing then
  incandescence, frost, entry soot, wetness, damage, shield fresnel, drive-ring glow, a dome that
  frosts and streaks. Without the assets, tinted BasicShapeMaterial stands in.
* `UAVSaucerMovementComponent`: like the aircraft's, plus pressure, the radar altimeter, a
  low-passed mean wind for DRIFT, and no ground on gas giants.
* Cockpit: three instrument columns (flight; hull stresses, skin, cabin, shield; outside air with
  the gas layer, jet, gusts, updraft, visibility, lightning, buoyancy), annunciator, five clickable
  controls. `FAVCockpitState` gained ExternalPressure/Temperature and HullIntegrity01/Stress01.
* Orbital travel: `IAVOrbitalVehicle` (the field drive is also its vacuum drive, 22 m/s²).

Keys: W/S forward/back, A/D strafe, Q/E yaw, Shift/Space climb, Ctrl descend, X assist
(STATION → DRIFT → VECTOR; hold X 1 s for DIRECT), G legs, H shield, I drive, L lights, V camera, C recentre,
F hold to leave, LMB cockpit control, J/N/U/./, orbital. In VECTOR: W/S nose down/up, A/D roll,
Q/E yaw, Shift/Space faster, Ctrl slower, Z all stop and hold (in a wreck: new hull), P envelope protection. B wormhole
jump to the nav target.

## 4. Testing

* Pure: `Plugins/AVFlight/Tests/FlightMathTests` (CI job `flight`; also the automation test
  `AetherVoxel.Flight.Saucer`) and AVCore's `GasGiantDeepAtmosphere` / `GasGiantWinds`.
* In the editor:
  1. `py "D:/AetherVoxel/Tools/Editor/av_setup_saucer.py"` once.
  2. Play; a saucer lands itself on a clear pad near you after a few seconds (or `AV.Saucer.Spawn`).
     Walk up to it (within ~3.5 m of the rim; you are stopped 1.3 m outside it, nobody gets under the disc; a floating "[E] Board saucer" shows) and press E (or `AV.Saucer.Board`).
  3. `AV.Saucer.Dive 10` puts you 10 km into CloudGiant riding the jet; `AV.Saucer.Dive 85 CloudGiant 1`
     with the shield; `AV.Saucer.Soak` runs the layer tour and logs PASS/FAIL.
  4. Speed and jumps: `AV.Saucer.Vector 30000` (km/h along the nose), `AV.Saucer.Hold`,
     `AV.Saucer.Jump CloudGiant`. `AV.Saucer.JumpTour` lifts off, jumps to Moon, DuneWorld, CloudGiant
     and HomePlanet (holding each 10 s: drift < 5 m), then flies a 32,400 km/h run and an all stop,
     logging PASS/FAIL per leg.
  5. Winding: Unreal's front faces are the mirror of the pure mesh's right-handed convention (Kanpeki,
     UE 5.8), so the hull is built with `(c - a) x (b - a)` outward. `AV.Saucer.FlipWinding 1` swaps it.

Hatches, legs and the cabin are described in `Docs/Vehicles.md`, section 5.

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

Keys: W/S forward/back, A/D strafe, Q/E yaw, Shift/Space climb, Ctrl descend, X assist, G legs,
H shield, I drive, L lights, V camera, C recentre, F hold to leave, LMB cockpit control,
J/N/U/./, orbital.

## 4. Testing

* Pure: `Plugins/AVFlight/Tests/FlightMathTests` (CI job `flight`; also the automation test
  `AetherVoxel.Flight.Saucer`) and AVCore's `GasGiantDeepAtmosphere` / `GasGiantWinds`.
* In the editor:
  1. `py "D:/AetherVoxel/Tools/Editor/av_setup_saucer.py"` once.
  2. Play; a saucer lands itself on a clear pad near you after a few seconds (or `AV.Saucer.Spawn`).
     Walk up to it (anywhere under it or within ~3.5 m of the rim; a floating "[E] Board saucer" shows) and press E (or `AV.Saucer.Board`).
  3. `AV.Saucer.Dive 10` puts you 10 km into CloudGiant riding the jet; `AV.Saucer.Dive 85 CloudGiant 1`
     with the shield; `AV.Saucer.Soak` runs the layer tour and logs PASS/FAIL.
  4. Winding: Unreal's front faces are the mirror of the pure mesh's right-handed convention (Kanpeki,
     UE 5.8), so the hull is built with `(c - a) x (b - a)` outward. `AV.Saucer.FlipWinding 1` swaps it.

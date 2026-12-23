# AVFlight (WS5): aircraft, cockpit, landing gear, foot ↔ seat

A flyable aircraft on 500 km+ curved, rotating voxel planets: 6-DOF rigid body at the universal
clock's fixed 120 Hz step, aerodynamics that read the planet's own air, fly-by-wire with three
assist levels, raycast landing gear, an interactive cockpit on the `IAVCockpitBus`, and boarding /
stepping out / ejecting through `IAVSeatOccupant`. Depends on `AVCore` and the engine only.

## Try it

1. Build and open the project, play `Sandbox`.
2. Once you have landed on the planet and stood still for two seconds, an aircraft appears on the
   nearest flat ground with a take-off run free of trees and rocks ahead of it: in the open that is
   25 m in front of you, in a forest it can be a clearing a few hundred metres away. `AV.Debug.Overlay 1`
   shows how far and in which direction (`AV.Flight.AutoSpawn 1`; `AV.Flight.Spawn` moves it again).
3. Look at it and press **E** to board. The canopy closes and the engine starts.
4. **Shift** to add throttle, keep straight with **Q/E**, hold **S** back: in Assist the nose rises
   to the lift-off attitude and the aircraft flies off by itself at ~110 km/h (flaps 1 are set).
   Raise the gear with **G** once climbing.
5. To land: **T** for flaps, **G** gear down, about 110–120 km/h on approach, flare, **B** to brake.
   Hold **F** to step out when stopped (hold longer in flight to eject; you keep the aircraft's velocity).

| Input | Action | Input | Action |
| --- | --- | --- | --- |
| W / S | pitch down / up | G | gear |
| A / D | roll | T | flaps 0 → 1 → 2 |
| Q / E | rudder, nose-wheel steering | I | engine master |
| Shift / Ctrl | throttle up / down | X | assist: ASSIST → DIRECT → STAB |
| B | brakes (hold) | P | parking brake |
| Mouse | look around the cockpit | L | landing light |
| LMB | press the cockpit control you look at | O | canopy |
| V | cockpit / chase camera | C | recentre view |
| F (hold) | step out (slow, on the ground) / eject (flying) | | |
| K | vacuum drive armed / off (32 kN, works in vacuum) | J | cruise drive (AVOrbital) |
| N | next navigation target | U | autopilot to the target / stop |
| . / , | time warp up / down | | |

To orbit: arm the drive (**K**), full throttle, climb steeply (Assist allows 80° with the drive on),
turn towards the horizon above about 60 km and cut the throttle once the apoapsis is high enough;
burn again at the apoapsis. See `Plugins/AVOrbital/README.md` for warp, cruise and the autopilot.

Gamepad: left stick pitch/roll, shoulders rudder, triggers throttle, right stick look, A gear,
X brakes, Y leave, B press control. Assign Enhanced Input assets on the Blueprint to rebind;
anything left empty is created at runtime with the keys above.

Console: `AV.Flight.Spawn`, `AV.Flight.Board` (board the nearest aircraft from anywhere), `AV.Flight.Repair` (clear a crash, refuel), `AV.Flight.AutoSpawn 0|1`,
`AV.Flight.AircraftClass <path>`, `AV.Flight.PseudoForces 0|1`, `AV.Flight.AnalyticGround 0|1`,
`AV.Debug.Overlay 1` (two flight lines), `stat AetherVoxel` (Flight: fixed step / ground queries / aircraft tick).

Optional editor assets: `py "D:/AetherVoxel/Tools/Editor/av_setup_flight.py"` creates
`/Game/AVFlight/BP_AVAircraft` and `DA_AVAircraft_LightSport` for tuning and reskinning.

## Architecture

```
 UAVUniversalClockSubsystem::OnFixedStep (120 Hz)
          │
          ▼
 UAVFlightMovementComponent ──► AV::Flight::Step (pure, double, frame-local metres)
   │  IAVEnvironmentQuery → gravity, ρ, wind, T          ▲ spec: UAVAircraftSpec → AircraftSpec
   │  ground: scene traces, analytic IAVPlanetSurface    │ controls: AAVAircraft input / cockpit
   │  obstacle sweep → crash, park when unpiloted        │
   │  interpolate last two steps → engine transform (UAVFrameSubsystem)
   ▼
 AAVAircraft (APawn)
   IAVCockpitBus + FAVCockpitStateEvent every step ─► AVUI, AVAudio
   IAVInteractable (board) ─► IAVSeatOccupant::EnterSeat / ExitSeat (AVPlayer)
   IAVStreamingFocus "Vehicle" (3 s look-ahead), IAVListenerContextProvider (while piloted)
   UAVFrameAnchorComponent (focus while piloted), generated airframe, cockpit gauges,
   UAVCockpitControlComponent × 7 (gear, flaps, engine, assist, parking brake, light, canopy)
 UAVFlightSubsystem: background search (Pure/AVFlightSpawnPlanner.h) over IAVPlanetSurface
   vegetation + ground for a clear take-off run, then spawns the aircraft there
```

| Piece | What it does |
| --- | --- |
| `Pure/AVFlightModel.h` | The whole flight model, engine-free: aero, propulsion, RCS, fly-by-wire, contacts, integrator, horizon. |
| `Pure/AVFlightSpawnPlanner.h` | Where to spawn: clearance raster of obstacles, corridor + ground checks, take-off distance per body. |
| `Pure/Tests/AVFlightTestCases.h` | 94 checks shared by CI (`Tests/FlightMathTests`) and `AetherVoxel.Flight.Math`. |
| `UAVFlightMovementComponent` | Runs the model on the clock, feeds it the planet, places the actor. |
| `AAVAircraft` | Pawn: airframe, cockpit, input, seat handshake, contracts. |
| `UAVAircraftSpec` | Data asset: mass, wing, aero derivatives, engine, FBW limits, contact points. |
| `UAVCockpitControlComponent` | One clickable cockpit control (`IAVInteractable`). |
| `UAVFlightSubsystem` | Auto-spawn (background site search), console commands, overlay pointer to the aircraft. |

### Why a kinematic actor, not Chaos

The simulation state is frame-local double precision: metres in the planet's rotating frame with
the origin at the planet centre. It never changes on a floating-origin rebase, resolves
millimetres 500 km from the centre, and is bit-deterministic (tested). Chaos bodies live in float
engine space that moves on every rebase. Each frame the component interpolates the last two fixed
steps with the clock's alpha and teleports the actor; `UMovementComponent::Velocity` holds the
engine-space velocity, which is exactly what `UAVFrameAnchorComponent` reads and writes on SOI
handoffs, after which the simulation re-seeds itself from the actor.

## The physics

**Frame.** Integrated in the body's rotating frame, so the terrain is static, with the two
pseudo-forces: `a = F/m + g − 2Ω×v − Ω×(Ω×r)`. They are tiny on a 500 km, 12 h world (≈0.01 m/s²)
but make the same integrator correct to orbit; a test flies 10 minutes with no forces and matches
the inertial straight line to 9 cm across 5 km of Coriolis deflection.

**Rigid body.** Semi-implicit Euler for translation, Euler's equations `Iω̇ = τ − ω×Iω` with the
quaternion exponential map for attitude. Torque-free spin keeps energy and angular momentum to
0.03 % over 60 s.

**Aerodynamics.** `q̄ = ½ρV²` from the planet's density at the aircraft. Lift is linear in α up to
the stall and blends smoothly into flat-plate flow beyond it, so the wing really lets go; drag is
parasite + induced (`k = 1/πeAR`) + separated + gear + flaps + Lock's wave drag. Moments use standard
stability derivatives (Cmα, Cmq, Clβ, Clp, Cnβ, Cnr, control powers); separated flow removes most
pitch and roll authority. `V_s = √(2mg / ρ S CL_max)`: the stall speed rises with altitude (the
test checks `√(ρ0/ρ)·R/(R+h)` exactly and that a slowing entry stalls 25 %+ faster at 8 km),
thin-air worlds need a longer runway (tested: ≥1.3× the home planet's ground roll at 0.6 kg/m³),
airless moons give no lift or air-breathing thrust at all and the RCS takes over.

**Propulsion.** `T = T0 · throttle · (ρ/ρ0)^0.8 · (1 − V/V0)` with a 1.2 s spool lag; fuel burns
with throttle and density. RCS torque fades in as q̄ drops below 150 Pa.

**Fly-by-wire.** *Direct*: stick = surfaces. *Stability*: rate dampers + automatic turn
coordination. *Assist* (default): stick commands roll and pitch rate; with the stick centred the wings roll
back level (at most 15°/s) and pitch attitude is held (integrator), the pitch law adds `g sinφ tanφ / V` so a released bank is a level turn,
an AoA limiter caps the pitch-rate command before the stall, attitude protection stops held pulls
at +30° and dives at −25°. With `FbwSpec::bAutoLevel = false` the roll axis holds bank instead,
and bank beyond 60° returns to 60°. Gains are scheduled by `q̄_ref/q̄`; the
roll channel has a model-based feed-forward from Clδa and Clp. On the wheels Assist uses a
*rotation law*: direct stick, except that nose-up elevator is capped by the room left to the
lift-off angle of attack (AoA limit − 1°) and to the tail-strike attitude (10°), minus a pitch-rate
damper. A held pull rotates to the lift-off attitude and waits there; the aircraft flies off above
1.1 V_s instead of being hauled off near V_s (Kanpeki round 2: lift-off at 101 km/h with the stall
warning, and a tail strike). The integrators track the output for a bumpless hand-over.

**Contacts.** Three gear legs and seven hull skid points (spinner, belly, tail, wingtips, canopy,
fin) are ray segments against the ground: spring-damper normal force sized from the static load
(12 cm sag, ζ 0.7 compressing, 2.5× that on rebound as an oleo strut meters it, so a bump at
speed does not throw the aircraft into the air), tyre friction with rolling/braking/lateral coefficients and nose-wheel
steering that fades with speed, friction clamped so it never reverses a contact within a step.
Arriving faster than a point's crash speed, or bottoming a strut hard, breaks the aircraft.
Ground comes from scene traces against terrain and vegetation; where collision has not streamed
in, the planet's analytic surface (`IAVPlanetSurface::QuerySurface`) stands in, and contact work
is skipped entirely above 50 m. A swept sphere along each fast step catches trees and cliffs the
short rays could tunnel past.

**Parking.** With nobody aboard and at rest on three wheels for a second, the aircraft freezes
(exactly: tested). Terrain under a far-away aircraft may unload; a parked one does not care.

**Leaving.** Step-out and eject points inherit `v + ω × r` of that point on the airframe (tested
against a finite difference), passed to `ExitSeat` in engine units; ejecting adds 18 m/s along
the aircraft's up.

## Cockpit bus

`FAVCockpitState` is filled every fixed step and published as `FAVCockpitStateEvent`: TAS, ground
speed, ASL (sea level from `IAVPlanetSurface`), AGL (ground probe minus resting height), vertical
speed, attitude relative to the local horizon (pitch, compass heading per `AV::Geo` in AVCore `Pure/AVGeographic.h`: north = the -Z pole, east = +longitude; roll right wing
down +), AoA, felt g, throttle, fuel, gear, stall warning (`StallWarning`: airborne and α within
2° of the stall, as an AoA vane drives it; never on the wheels, never from speed alone), cabin seal (canopy) and heating. The aircraft is registered as `IAVCockpitBus` while
piloted. The panel shows it on text gauges with an attitude bar until AVUI (WS8) replaces them.

## Where the aircraft spawns

Collision is the wrong tool for this: vegetation and terrain only have collision in the finest LOD
chunks, so a collision search sees far-away trees as open ground. `IAVPlanetSurface` is pure, so
the subsystem asks it instead, on a worker thread:

1. `EstimateTakeoff` flies the real model off a flat sphere in this body's gravity and air
   (flaps 1, stick held back, which the rotation law and AoA limiter make a best-angle climb).
   Home: 208 m ground roll, 311 m to 15 m. The run asked for is 1.3× the roll (rollable ground)
   and 1.1× the 15 m distance (free of obstacles); thin air asks for more.
2. `ScatterVegetation` over 128 m tiles around the player at LOD 2 (trees, shrubs, rocks, cacti,
   crystals; grass is skipped) fills a 2 m `ClearanceMap`: distance to the nearest obstacle edge.
   A tile that crosses a cube-face edge is marked solid rather than half-scattered.
3. `Plan` walks rings outwards from 25 m, 72 headings per spot, nearest and straight-ahead first. A
   corridor of half the span + 1.5 m is clear when every centreline sample has that much clearance
   (plus one cell for the raster). Ground (`QuerySurface`, LOD 0, cached on a 5 m lattice) must be
   dry, ≤ 6° at the site and ≤ 10° along the run, within 3 m + 3 % of the site's height.
4. Nothing within 600 m: widen to 1 km, then 1.5 km (tiles scatter in parallel with `ParallelFor`,
   and each step only scatters and stamps its new ring); then accept a run that only covers the ground roll; then
   the old collision search. The log line `Spawn search: ...` says which, and why.
5. On the game thread the site is checked against collision where it exists (exact height, the
   airframe fits) and the aircraft is placed with take-off flaps.

## Gas-giant flying saucer

`AAVSaucer` is the second vehicle in this plugin: a 14 m field-lift disc with a pressure hull and
shield, built to dive into gas giants. Design, physics and test steps: [Docs/Saucer.md](../../Docs/Saucer.md).
Materials: `Tools/Editor/av_setup_saucer.py`. Commands: `AV.Saucer.Spawn`, `.Board`, `.Repair`,
`.Dive [km] [body] [shield]`, `.Soak`, `.AutoSpawn`, `.FlipWinding`, `.Vector <km/h>`, `.Hold`,
`.Jump [body]`, `.JumpTour`. VECTOR mode flies 0.1 m/s to 45,000 km/h along the nose and holds
position anywhere; B opens a wormhole to the nav target.

## Look

The aircraft is generated in code (`Pure/AVAircraftMesh.h`, about 320k triangles) and shaded by one
procedural material that reads the finish of each part. See `Docs/Vehicles.md`. Materials:
`Tools/Editor/av_setup_vehicles.py`. Commands: `AV.Flight.Look <wet> <frost> <snow> <dust>`,
`AV.Flight.FlipWinding`.

## Follow-ups

- Walkable ship interior sub-frame (larger ships); this airframe is a single-seater.
- Water: seaplane floats / ditching (the ocean has no collision; `IAVPlanetSurface` knows where it is).
- Engine and wind audio (WS7 reads `FAVCockpitStateEvent`), HUD (WS8).
- Fast high-altitude flight mode and orbit (WS6) can reuse `Step` unchanged; the RCS is already there.
- A Blueprint subclass can still bring its own art: clear `bGeneratedAirframe` and swap the basic-shape meshes.

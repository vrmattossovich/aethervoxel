# Rockets and orbital shuttles (AVFlight)

The **Kestrel** is a two-stage launcher: an expendable booster and a reusable crewed shuttle that
reaches orbit, re-enters belly-first on four flaps, flips and lands propulsively on four legs.
It flies on any solid body (home planet, Moon). Gas giants stay saucer-only.

## 1. Vehicle (`Pure/AVRocketModel.h`, `AV::Rocket::MakeKestrelSpec`)

| Stage | Length | Engines | Propellant | Dry |
|---|---|---|---|---|
| 0 Booster | 25 m, Ø3 m, 4 base fins | 4 on a ring, 720 kN vac, Isp 285/312 s | 20 t | 3.2 t |
| 1 Shuttle | 16 m, ogive nose, cabin, belly tiles, 4 flaps, 4 legs | 3, 200 kN vac, Isp 300/340 s | 10 t + 400 kg RCS | |

Liftoff mass is about 40.6 t. Body axes: +X up the stack, +Y right, +Z dorsal; the tiled belly is
−Z. Position is the reference point x = 0 (shuttle base, also the actor origin); the integrator
works on the centre of mass, which moves as tanks drain.

**Physics.** ṁ = T_vac·τ/(Isp_vac·g0) with a first-order spool lag on τ, T = τ(T_vac − (T_vac − T_sl)p/p0),
so a vacuum burn gives exactly Δv = Isp·g0·ln(m0/m1) (pure test). Gimballed engines (roll by
differential gimbal on rings), RCS, body-axis aerodynamics with flaps, Sutton–Graves stagnation
heating on the nose and tiles, leg contacts with StaticHold on rest. Hot staging: the shuttle lights
while the booster separates; the booster becomes a debris actor with its own simulation.

**Guidance.** Hold, Prograde, Retrograde, Vertical, Ascent (gravity turn to a circular orbit with
apoapsis + circularisation burn), Land (deorbit burn, 70° belly-flop entry on the flaps, flip at
6 s, hover-slam with a profile feed-forward, engine cut on leg contact). Below 1.5 km the game picks a clear, level, dry spot within 120 m of the predicted touchdown from the planet's own vegetation scatter and slope, and the landing burn diverts to it (log "Rocket landing site: ..., clear N m around"). A site needs slope ≤ 4°, ≤ 0.6 m of height spread over the pads' circle (4.5 m) and 7 m clearance. Candidates are scored by the width of their clearing (up to 30 m) less 0.15 m per metre of divert, so a wide clearing beats a 6 m gap under the prediction. The search runs on a worker task (≈0.4 s), never on the game thread.

**Deorbit planning** (`Pure/AVRocketPlanner.h`). On a world with oceans, LAND first flies the whole
profile once at a coarse step (≈60 ms, ≈1 km from the real flight) to find where it comes down, then
scans burn delays over two orbits (the touchdown moves around the orbit normal by n·τ while the planet
turns by ω·τ) for one whose touchdown and 4/10 km rings are dry land, preferring open ground (no tree biome at the
centre or the 1.5/4 km rings, counting the neighbouring biome near an edge: the scatter mixes in its plants, so desert beside boreal forest grows spruce) and falling back to dry land among trees. The shuttle coasts prograde until
then ("DEORBIT BURN IN m:ss"; log "Rocket deorbit plan: ..."). Any guidance key cancels the wait.

Default orbit: H·ln(ρ0/1e−7) + 20 km (≈ 160 km at home), 30 km on airless bodies.

Scratch-sim results: orbit 160 km at 405 s with ≈ 3 t left; home landing 1.1 m/s upright; Moon
ascent to 30 km plus landing at 0.05 m/s.

## 2. Mesh (`Pure/AVRocketMesh.h`)

Procedural, hard-surface, never voxel: tank barrels with weld rings, ogive nose, interstage, fins,
regen-cooled bells with niobium extensions, entry flaps, legs, hex tile patch (vertex colour A),
plus an inward cabin lining with five window cut-outs, so the pilot sees out only through the
windows. Sections carry a SectionId so one hull material can tell tiles, steel, cabin and soot
zones apart. Winding follows the saucer rule: UE front face is the mirror of the pure winding
(`AV.Rocket.FlipWinding`).

Hatches, thruster pods, struts, engine hoops and the cabin come from `Pure/AVRocketDetailMesh.h`; see
[Vehicles.md](Vehicles.md) section 6.

## 3. Unreal side

- `AAVRocket` (pawn): IAVCockpitBus, IAVCockpitDisplayHost (PFD, MFD and radio on the panel),
  IAVInteractable (board with E at the base), IAVOrbitalVehicle (rails, warp, autopilot),
  IAVStreamingFocus, IAVListenerContextProvider. Flaps, gimbals, plumes, exhaust light and material
  heat/soot/frost follow the simulation.
- `UAVRocketMovementComponent`: 120 Hz fixed step on the universal clock, frame-local doubles,
  ground probe from the lowest foot, sweep-sphere impact test, frame hand-offs, debris stepping
  (at most 4, culled after 600 s / 20 km), parks when unpiloted at rest.
- `AAVRocketDebris`: spent booster, procedural mesh plus convex collision.
- `UAVRocketSubsystem`: pad search 60–400 m from the player (level, dry, clear 45 m up, 30 m from other
  craft), auto-spawn after 6 s standing still, mission checker.
- `UAVCockpitControlComponent`: adds RCS and stage (press twice) switches.
- Stats: `STAT_AV_RocketStep`, `STAT_AV_RocketTick` (`stat AetherVoxel`).

## 4. Controls

W/S pitch, A/D yaw, Q/E roll, Shift/Ctrl throttle, X full (lights cold engines), Z cut,
Space ignite or stage (a prompt says so on the pad), T RCS,
L lights, 1–7 guidance (MANUAL, HOLD, PROGRADE, RETROGRADE, VERTICAL, ASCENT, LAND), V camera,
C recentre, hold F to exit, LMB clicks panel switches, J/N/U cruise, nav target, autopilot, . and ,
warp.

## 5. Commands

| Command | Does |
|---|---|
| `AV.Rocket.Spawn` | Stand the full stack on a clear pad near the player |
| `AV.Rocket.Board` | Board the nearest rocket |
| `AV.Rocket.Repair [ship]` | Refit in place: full stack, or the shuttle alone |
| `AV.Rocket.Launch [km]` | Automatic ascent to a circular orbit |
| `AV.Rocket.Land` | Automatic deorbit, entry and landing |
| `AV.Rocket.Orbit [km]` | Debug: shuttle alone in a circular orbit overhead |
| `AV.Rocket.Mission [full\|ascent\|land]` | Automatic check, logs `Rocket mission PASS/FAIL` |
| `AV.Rocket.AutoSpawn`, `AV.Rocket.Class`, `AV.Rocket.PseudoForces`, `AV.Rocket.FlipWinding` | cvars |

Mission PASS rules: ascent needs a closed orbit with PE > 0.75·target (0.6 airless) and AP < 1.4·target + 20 km
within 1500 s; landing needs 15 s at rest on the legs, tilt < 10° from the local vertical (slope included) and touchdown < 3 m/s within 3000 s.

## 6. Assets

`Tools/Editor/av_setup_rocket.py` builds `/Game/AVFlight/Rocket/M_AVRocketHull`, `M_AVRocketNozzle`,
`M_AVRocketGlass` and `M_AVRocketPlume`. Without them the pawn falls back to BasicShapeMaterial.

## 7. Tests

- Pure: `AVRocketTestCases.h` (model, guidance, ascent, entry, landing, Moon) and
  `AVRocketMeshTestCases.h` (closure, winding, cabin view). CI job `flight`; also run as UE
  automation tests.
- Kanpeki plan: run the setup script; `AV.Rocket.Spawn`, board, check cabin windows and panel;
  `AV.Rocket.Mission full` at home and on the Moon; watch flaps, gimbals, plumes, staging debris,
  winding (`AV.Rocket.FlipWinding`), frame rate with `stat AetherVoxel` (Rocket: rows); exit on the ground and in
  orbit (inherited velocity).

**Rockets on other bodies.** A rocket belongs to the body it was spawned on. When the player leaves that
body without it (AV.Player.GotoBody, a jump), it is hidden, without collision or simulation, and comes
back where it stood when the player returns (log "Rocket ... stays on <body>"). Commands, missions and the
auto-spawn only see rockets on the current body, so each world gets its own.

**Lights and the floating origin.** A world-origin shift moves render-scene lights without marking the
GPU scene's light data dirty, which trips the GPUScene `LightData` compare ensure. AVCore re-registers
point, spot and rect lights after every shift (`AV.Frames.RefreshLightsOnRebase`, default 1).

**Legs and slopes.** Landing upright on a slope, the uphill pads touch first and the ship pivots onto
the rest; the swing carries on over the downhill edge if the stance is narrow. The shuttle's four legs
splay at 45° (pads 4 m from the axis, the pads' edge 2.9 m: the centre of mass passes it at ~17° of
tilt) with 6 cm static sag. They hold 6° (tests `Rocket/Legs`); sites take 4° at most. The contact
solver eases in a sudden jump of the ground under a resting foot (a terrain LOD swap) at 0.3 m/s
instead of kicking the ship, and limits foot friction by the rotational effective mass so the wide
feet cannot spin the slender ship up in roll. At touchdown the log gives the distance from the deorbit
plan's point and the biome there ("Rocket touchdown ground: ...").

**AV.Rocket.BodyTest [Body]** (default Moon): leaves the nearest rocket (or a new one) here, travels to
Body, checks the first stays hidden and unboardable and that Body gets its own rocket, returns and checks
the first is back where it stood. Logs "Rocket body test: PASS/FAIL ..." and a final PASSED/FAILED.

## 8. Known limits

- **The deorbit plan lands within about 15 km of its predicted point at home.** Kanpeki round 10 came down 15.6 km away, in Savanna where the plan expected Desert. The planner predicts one landing from the current orbit, on a smooth sphere with the exponential air model and no wind. It then moves that touchdown to a later burn with `ShiftTouchdown`, a first-order rotation model that already misses by about 6 km after a 600 s wait in the pure test. Real air, wind and a longer wait add the rest. The plan's checks (dry ground at the centre and on rings at 4 and 10 km, open land near the centre) choose the region; the final pad search within 120 m chooses the spot. In that run it found 13 m of clearance on a 1.1 deg slope. A tighter plan would re-predict from the orbit propagated to the burn time and correct the delay. That is a follow-up, because it changes the flight path and needs another full mission run.
- **The landing-site search takes 0.5 to 0.7 s.** It runs on a worker task (`FAVRocketSiteJob`, `UE::Tasks`). The time it logs is the worker's wall time. The game thread only starts the job and polls it during the landing burn, so the frame never waits on it. The only wait is at EndPlay.
- **Near-radial orbits on the Moon.** Standing near a pole of the tidally locked Moon, or in the vertical end of a landing burn, the inertial velocity is almost radial. The orbit display uses `AV::Orbital::DescribeOrbitForReadout`, so any bound state reads as a closed orbit: ECC just under 1, AP where the ship is (or the top of its hop), PE SUBORBITAL. ECC shows as 1.000 at three decimals, which is correct.
- **Start-up cost of the automatic rocket.** The automatic pad search (60-400 m, up to ~770 candidates and 26 traces each) is spread across frames, at most `AV.Rocket.PadSearchBudgetMs` (1.5 ms) of game-thread time per frame. The log shows its total time and frame count (`Rocket pad search: found ... ms over N frames`) and how long spawning the rocket took (`Rocket placed ... took X ms`). `AV.Rocket.Spawn` still searches all at once. The panels of an empty cockpit refresh once a second instead of 15 times.

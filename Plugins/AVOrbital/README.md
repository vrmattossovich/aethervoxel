# AVOrbital (WS6): seamless interplanetary travel

Planets and moons on Keplerian rails, time warp, patched-conic predictions, a rails autopilot
between a planet and its moon, a cruise drive between planets, atmospheric entry heating and
distant-body impostors. Depends on AVCore only.

## Try it

1. Play `Sandbox`, wait for the aircraft, board it (**E**, or `AV.Flight.Board`).
2. **K** arms the vacuum drive. Full throttle, climb steeply, bend towards the horizon above
   ~60 km, cut the throttle when the apoapsis passes ~180 km and burn again at the apoapsis
   (`AV.Debug.Overlay 1` shows Ap/Pe; the cockpit annunciator too). Or `AV.Orbital.PlaceInOrbit HomePlanet 200`.
3. **.** / **,** step the time warp: 1x, 2x, 4x are real physics; 10x..100000x put the ship on
   rails (only coasting, above the air and the peaks; warp drops before the atmosphere, the ground
   and every autopilot action).
4. **N** picks a navigation target, **U** flies there: Moon/home by rails (Lambert transfer,
   correction burn, capture), any other world by cruise drive. **J** engages the cruise drive by hand.
5. Coming home: aim the periapsis into the air (25 km for a steep entry); plasma, heat flux and
   radio blackout show on the overlay and in `FAVOrbitalStateEvent` (WS7 radio uses it).

| Console | |
| --- | --- |
| `AV.Orbital.Warp <x>`, `AV.Orbital.WarpUp`, `AV.Orbital.WarpDown` | time warp request |
| `AV.Orbital.Target <Body>`, `AV.Orbital.Autopilot <Body> [km]`, `AV.Orbital.Stop` | navigation |
| `AV.Orbital.Cruise` | cruise drive on/off |
| `AV.Orbital.PlaceInOrbit <Body> <km>` | debug placement |
| `AV.Orbital.Status` | readout + star system |
| `AV.Orbital.Coast <minutes>` | skip ahead along the orbit at full rails warp (e.g. `AV.Orbital.Coast 20` for the night side of a 200 km home orbit), then 1x |
| `AV.Orbital.Soak` | automated orbit -> Moon -> home -> DuneWorld -> home, logs `AV.Orbital.Soak PASS/FAIL` |
| `AV.Orbital.Enable`, `AV.Orbital.Impostors`, `AV.Orbital.ImpostorDistance`, `AV.Orbital.SoakTimeout` | cvars |

## Architecture

```
AV::Orbital (pure C++17, Public/Pure)          UAVOrbitalSubsystem (UWorldSubsystem)
  AVKepler         universal variables  ---->   FAVKeplerFrameSource per body -> UAVFrameSubsystem
  AVStarSystem     rails, SOI, frames           OnFixedStep: cruise drive (120 Hz)
  AVPatchedConics  predictor (SOI, air, impact) OnClockAdvanced: rails -> UpdateNow (handoff,
  AVTransfer       Lambert planner                 rebase) -> autopilot -> warp -> readout ->
  AVAutopilot      retroactive burns               impostors -> soak
  AVTravel         cruise, warp policy, entry   IAVOrbitalNavigation (service), FAVOrbitalStateEvent
                                                IAVOrbitalVehicle (AVCore) <- AAVAircraft (AVFlight)
```

* **Frames stay rotating.** Physics always runs in the active body's rotating frame (AVFlight already
  integrates Coriolis and centrifugal terms). Orbits are computed in the body-centred inertial frame
  (`FrameLocalToBci`) and written back; no inertial physics frame exists.
* **Rails.** Above 4x the focus vehicle stops stepping (`EAVExternalControl::Rails`) and AVOrbital
  propagates its conic exactly (universal-variable Kepler) every frame, then lets the frame
  subsystem hand off and rebase for that position. A handoff re-seeds the conic in the new body.
* **Patched conics** use the same 1% SOI hysteresis as `AV.Frames.SoiHysteresis`, so predictions
  and the game agree on when the handoff happens.
* **Autopilot burns are retroactive**: the warp is capped so the clock lands close to the burn
  time, and the burn is applied to the state propagated to the exact burn time. At 100000x
  this is the only way to hit a 2-minute burn window.
* **Cruise drive** (field drive): speed limited to 0.5/s x clearance (any body surface), max
  1e9 m/s, steering around the star; drops into a circular orbit at the target. The vehicle keeps
  flying its own attitude (`EAVExternalControl::Cruise`).
* **Entry**: Sutton-Graves stagnation heating `q = k sqrt(rho/Rn) v^3`; plasma 0..1 from 8 to 60
  kW/m2, radio blackout at 0.6.
* **Distances**: the star is 1.5e11 m away. Nothing ever adds the star position to an engine
  coordinate: the active frame is body-centred, impostors are placed relative to the camera and
  scaled to a fixed 80 km. AVCore re-zeroes UWorld's int32 origin label when needed.
* **Planet descriptions** (IAVPlanetDescription, AVPlanetGen) set each body's radius, gravity and
  air; the star system is rebuilt whenever a description registers, so rails, physics and terrain agree.

## Bodies (MakeDefaultSystem)

| Body | Parent | a | r | g | air | notes |
| --- | --- | --- | --- | --- | --- | --- |
| HomePlanet | star | 1.496e11 m | 500 km | 9.81 | 1.225, H 8.5 km | 12 h day, 18 deg tilt; rails identical to the WS0 stub |
| Moon | HomePlanet | 30,000 km, e 0.02, i 4 deg | 150 km | 1.62 | none | tidally locked |
| DuneWorld | star | 1.85e11 m | 620 km | 7.4 | 0.9, H 9.5 km | |
| CloudGiant | star | 4.2e11 m | 2,400 km | 11 | 1.6, H 27 km | no solid surface |

## Tests

* `Tests/OrbitalMathTests` (CI job `orbital`, g++/clang/MSVC): 101 checks including a full
  ground -> Moon -> landing -> home -> entry -> landing mission and a 387 s cruise to DuneWorld.
* `AetherVoxel.Orbital.Math` automation test: the same cases inside the editor.
* `AV.Orbital.Soak` in game, and the AVFlight `ClimbToOrbitWithDrive` case (runway to a 170 km orbit).

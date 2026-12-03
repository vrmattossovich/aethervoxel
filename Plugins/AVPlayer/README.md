# AVPlayer (WS4): the on-foot player

First-person character for 500 km+ voxel planets: walk, run and jump anywhere on a sphere
(upside down in engine space at the "south pole" included), climb ladders, drift on suit
thrusters in zero g, read suit telemetry, use things, and sit in vehicles. Depends on `AVCore`
and the engine only.

## Architecture

```
                 IAVEnvironmentQuery (registry; WS0 stub today)
                          │ gravity, air, pressure, temperature
                          ▼
 Enhanced Input ──► AAVPlayerCharacter ──────────────► UAVGravityMovementComponent (CMC)
   move/look/jump     │  GravityBasis (parallel transport)   SetGravityDirection + GravityScale
   sprint/use/thrust  │  JumpAssist, SelectMoveState          walking/falling in gravity space
                      │  seat handshake, services             flying = zero-g thrusters
                      │                                       custom mode = ladder
                      ├──► UAVPlayerCameraRig ─► UCameraComponent   up smoothing, head spring,
                      │                                             bob, lean, speed FOV
                      ├──► UAVInteractionComponent ─► IAVInteractable (any plugin / content)
                      ├──► UAVSuitComponent ─► FAVSuitReadout
                      └──► UAVFrameAnchorComponent (focus) ◄─ SOI handoffs / rebasing
 Registered while possessed: IAVStreamingFocus "Player", IAVListenerContextProvider, IAVSuitTelemetry
```

| Piece | What it does |
| --- | --- |
| `Pure/AVPlayerMath.h` | Engine-free math: gravity basis, springs, jump assist, state selection, suit model. Tested in CI without Unreal. |
| `AAVPlayerCharacter` | Owns the body frame and look, routes input, runs the state machine, implements the contracts. |
| `UAVGravityMovementComponent` | Samples the environment every tick and turns it into CMC gravity; acceleration curves, sprint, zero g, ladder. |
| `UAVPlayerCameraRig` | The head: everything that makes the camera feel attached to a body. |
| `UAVInteractionComponent` | Camera sphere sweep for `IAVInteractable`, prompts, hold-to-use. |
| `UAVSuitComponent` | O₂ reserve and readouts (g, kPa, °C, O₂). |
| `UAVLadderComponent` | Box you place on a ladder mesh; works at any orientation. |
| `UAVPlayerTuning` | Data asset holding every feel number and curve. |

## The math, briefly

**Body frame on a sphere.** Up is `-g/|g|`, sampled every tick. A frame built from a fixed world
axis (e.g. `FindBetween(Z, up)`) twists the heading near one pole and is undefined at the other.
Instead the basis is *parallel-transported*: each tick it is rotated by the shortest-arc rotation
taking the old up onto the new one, `q = normalize(1 + a·b, a × b)`. That rotation has no
component about up, so the heading is preserved exactly and nothing is special at either pole.
Yaw input is folded into the basis; only pitch is stored. The capsule always matches the basis
(CMC's floor checks need capsule up == −gravity); the camera's up follows it with a rate limit so
sudden gravity changes (ship interiors, handoffs) swing the view rather than snapping it.
Test: one full great-circle walk around the 500 km planet at 60 Hz (~94k transports) through the
south pole stays orthonormal to 1e-15 and comes back to its starting heading within 1.5e-5.

**Gravity magnitude.** CMC takes direction and magnitude separately: magnitude is
`|world gravity| × GravityScale`, so `GravityScale = |g| / |world gravity|` (keep world gravity
at its default −980). A 500 km world still has 1 g (designed surface gravity, inverse-square
above it); the moon gives 0.16 g and a 1.2 m hop becomes ~7 m.

**Rotating frame.** Frame-local space spins with the planet. The pseudo-forces we drop are
centrifugal ω²R ≈ 0.01 m/s² and Coriolis 2ωv ≈ 0.002 m/s² at a sprint (12 h day, 500 km):
far below perception, so the player feels exactly the designed gravity.

**Springs.** Look-feel uses a critically damped spring solved in closed form
(`x(t) = target + (y₀ + (v₀ + ωy₀)t)e^{−ωt}`, identical at any frame rate) and an under-damped
spring (ζ ≈ 0.55) at a fixed 240 Hz internal step for the landing dip, so a hard landing gives a
small physical bounce and stays stable through 100 ms hitches.

**Jump assist.** Coyote time (120 ms after leaving a ledge) and a jump buffer (150 ms before
landing) are one timer machine; a jump consumes both windows so they can never grant a double.

**States.** `Seated > Ladder > Swimming > ZeroG > Grounded > Airborne`. Zero g uses a hysteresis
band (enter < 0.05 m/s², leave > 0.15 m/s²) and is never entered while standing on a floor.

## Contracts added to AVCore (in this PR, for WS0 review)

- `IAVSeatOccupant` + `FAVSeatRequest`: the foot-to-seat handshake. A seat (AVFlight) is an
  `IAVInteractable`; on use it casts the interactor to `IAVSeatOccupant` and calls
  `EnterSeat`. With `PossessPawn` set, the player hands its controller to the vehicle, clears its
  anchor focus and unregisters its services; `ExitSeat(transform, inheritedVelocity)` reverses
  everything and finds a free spot to stand.
- `IAVSuitTelemetry` + `FAVSuitReadout`: suit readouts for AVUI and AVAudio.

## Interior hooks (no contract needed yet)

- `UAVGravityMovementComponent::PushGravityOverride(Source, gravity, priority)` /
  `PopGravityOverride(Source)`: a ship interior volume or gravity plate overrides the planet's
  field. The player walks on a moving ship floor through CMC's based movement.
- `AAVPlayerCharacter::SetAcousticOverride(active, space, seal)`: tells audio the player is in a
  pressurised interior while on foot.

## Editor setup (first time)

1. Create Input Actions: `IA_Move` (Axis2D), `IA_Look` (Axis2D), `IA_Jump`, `IA_Sprint`,
   `IA_Interact` (Digital), `IA_Thrust` (Axis1D), and `IMC_Player` mapping WASD, mouse, Space (jump),
   Shift (sprint), E (use) and Space/Ctrl as +1/-1 thrust. Add a Negate modifier on the mouse Y if you want
   non-inverted look (the character expects +Y = look up).
2. Create `BP_AVPlayer` from `AAVPlayerCharacter`, assign the actions and mapping context, and
   optionally a `UAVPlayerTuning` asset (defaults are used otherwise).
3. Set `BP_AVPlayer` as the default pawn of the Sandbox game mode. It already carries a
   `UAVFrameAnchorComponent` with Is Focus on, so M0 bring-up step 4 is covered.
4. Tests: `Automation RunTests AetherVoxel.Player`.

## Acceptance checks in PIE (Sandbox, `AV.Debug.Overlay 1`)

- Overlay shows `Player Grounded … g 9.81`, `Suit 1.00 g 101.3 kPa 15.0 C … helmet open`.
- Walk and jump; run off a ledge and jump within ~0.1 s (coyote); press jump just before landing (buffer).
- Start at the south pole: a PlayerStart at engine `(0, 0, -100000000)` cm (frame-local
  `(0, 0, -500 km)`; the engine origin sits on the north pole). The view comes up upright relative
  to the ground, walking works, the overlay's g stays 9.81.
- `AV.Frames.Handoff Moon` while walking: heading and speed carry over, the overlay shows 0.16 g,
  the suit seals the helmet and O₂ starts counting down; audio would hear `Helmet`.

## Not in this deliverable

- Multiplayer: custom gravity direction is not in CMC's saved-move prediction (decision 6 default
  is single-player first).
- Swimming in the spherical ocean: CMC swims in water physics volumes today; the WS3 ocean needs
  an environment-query "submerged" field. Proposed as a follow-up AVCore change.
- Free 6-DOF look (roll) in zero g; crouch; character mesh and animation.

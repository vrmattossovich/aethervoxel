# Vehicle look: generated hard-surface models

The aircraft is modelled in code: a lofted
fuselage, real aerofoils with separate control surfaces, retracting gear with brakes and torque
links, a full cockpit, and one material that knows what every part is made of. No meshes or textures
are stored in the repository.

## 1. Pieces

| File | Role |
| --- | --- |
| `Pure/AVHardSurface.h` | Modelling kit: patches, lathes, rods, bolts, tubes, straps, lettering, and the `Finish` list |
| `Pure/AVAircraftMesh.h` | The aircraft: sections per moving part, hinge lines, gear pose |
| `Private/AVHardSurfaceUpload.h` | Sections to `UProceduralMeshComponent`, plus the plain fallback |
| `AAVAircraft` | Moves the parts from the flight state, feeds the weather to the material |
| `Tools/Editor/av_vehicle_hlsl.py` | The shaders (surface, canopy glass, propeller disc) |
| `Tools/Editor/av_setup_vehicles.py` | Builds the materials in the editor (`/Game/AVFlight/Vehicles`) |
| `Tools/check_vehicle_hlsl.py` | CI: finish table against the C++ enum, wiring, compiles the HLSL |

The pure headers use SI metres, X forward, Y right, Z up, and have no engine dependency, so the unit
tests check the geometry itself: winding, normals, finishes, tyres where the contact solver has them,
and a clear line from the pilot's eye to the displays and levers.

## 2. Vertex contract

| Channel | Meaning |
| --- | --- |
| UV0 | metres along the tangent and along N x T, so panel lines, rivets and brushing have real sizes |
| UV1 | place on the vehicle (livery, panel layout) |
| Colour R | edge exposure (wear) |
| Colour G | cavity (dirt, occlusion) |
| Colour B | `Finish` / 32 |

One material covers paint, bare and heated metal, rubber, leather, webbing, lenses and lettering. That
keeps the aircraft to about one draw per moving part. Micro detail fades by its width in pixels
(`PixelM`), so seams and rivets do not shimmer at a distance.

## 3. Response to the world

`AAVAircraft::UpdateLook` integrates exposure about 20 times a second; the weather is sampled once a second.

- Wetness: rises with rain, dries in about a minute, faster in the slipstream.
- Snow: settles on upward faces (`LocalUp`, because up is radial on a planet) and blows off with speed.
- Frost: grows below -2 C where there is air. Dust: collects in dust storms, rain washes it off.
- Heat tint from `Heating01`, damage after a crash, navigation lights, beacon and landing lamp.

`AV.Flight.Look <wet> <frost> <snow> <dust>` forces the layers for a check.

## 4. Motion, collision and cost

- Control surfaces turn about their real hinge lines (`SurfaceHinge`); rest dihedral is applied after the deflection.
- `PoseGear` gives the fold and the wheel centre from the solver's extension and compression.
- The old basic shapes stay as hidden collision and boarding targets, so handling and boarding do not
  change. The cockpit controls keep their old size for aiming, and show a small lever.
- The mesh is built once on a worker at world start (about 60 ms) and only uploaded at spawn. The log
  line `airframe N triangles, geometry X ms, upload Y ms` gives the real cost.
- Fine parts are culled at 120 m and the cockpit at 250 m. Fine parts cast no shadow, and the cabin only
  while someone sits in it.
- No generated part or hull of any vehicle is in the ray-tracing scene. The engine's procedural mesh proxy does not bring back an
  evicted acceleration structure (an `IsEvicted` ensure), and the airframe would push the terrain's out.
- The saucer's and rocket's detail is built on workers at world start too.

## 5. The saucer

The hull's shape is the flight model's and stays in `Pure/AVSaucerHullMesh.h` with its own material
(`av_setup_saucer.py`; seams and rivets now fade below a pixel's width). `Pure/AVSaucerDetailMesh.h`
adds what sits on and in it, shaded by the vehicle material: access hatches, louvres, thruster pods,
dome clamps, emitter claws in the drive groove, leg bays that close, legs with pistons and torque
links, and a cabin with a console, seat, side consoles and equipment benches. About 360k triangles.
Rebuild `av_setup_saucer.py` as well as `av_setup_vehicles.py` after an update.

## 6. The rocket and the shuttle

As with the saucer, the hull, legs' contact points, engines and flaps come from the flight model
(`Pure/AVRocketMesh.h`, `av_setup_rocket.py`; seams and weld beads now fade below a pixel's width).
`Pure/AVRocketDetailMesh.h` adds, shaded by the vehicle material:

- Shuttle: crew hatch, window frames, thruster pods, raceway covers, flap hinges, fuel ports, lettering.
- Landing legs: struts with pistons, braces, hoses and foot pads. Shown with the legs, after staging.
- Booster: interstage vents and clamps, feed line, fin roots, feet with pistons, service panels.
- Engines: stiffening hoops and coolant lines, which turn with the gimballed bell.
- Cabin: instrument panel, padded seat with harness, armrests with stick and throttle, hull frames,
  lockers, wiring and handrails. Its own material instance keeps soot and frost outside.

A dropped booster keeps its detail. The detail has no collision, stays out of the ray-tracing scene
and is culled at 800 m (cabin 150 m). It is built once and shared by all rockets.

## 7. Checks

- `AV.Vehicle.Shots [aircraft|saucer|rocket|booster] [tag]`: screenshots from fixed places around the
  vehicle (`AVVehicle_<vehicle>_<view>[_tag].png`), so two builds can be compared. A view
  blocked by a tree or the ground moves round the vehicle; undersides get a lamp on the camera.
- `AV.Flight.FlightTest [tag]`: `Pure/AVCheckPilot.h` flies the boarded aircraft through take-off, gear up,
  banks, rudder, gear and flaps down, and lands it on the same strip. It takes screenshots and logs PASS
  or FAIL. The same pilot flies in the pure tests. For the landing the aircraft is put back over its
  start and held there until the terrain under it has its collision again; it stops within the length
  of its take-off run. First it waits for
  the terrain around the aircraft and measures the clear ground. It needs the still-air take-off roll plus
  30 %, more with the wind behind it (`CheckPilot::StripLength`). It uses the heading the spawn planner gave
  the aircraft when that is long enough, and gives the terrain there 40 s to load before it takes the best other one.
  Only the first 100 m must have collision before the roll: around a standing aircraft the two finest terrain
  levels reach about 240 m after a minute, so beyond that the generator's surface is measured, as the spawn planner
  does. During the roll, climb and landing the log has a line a second: place, speed, height, wheels, whether the ground
  below is loaded or the generator's, and how far ahead terrain has collision.
  Plants too far away to have collision are taken from the scatter. With no strip long enough it does not fly
  and the log says so.
- `AV.Flight.Input` also takes pitch and roll.

## 8. Fallback

Without the materials (a fresh clone) each finish gets a plain tinted section, the glass is left out,
and the log asks for `av_setup_vehicles.py`.

## Nanite

The vehicles are generated onto procedural meshes, which Unreal cannot draw with Nanite.
`Tools/Editor/av_setup_nanite_vehicles.py` (run after the three vehicle material scripts) bakes every
section into a static mesh named after a checksum of its geometry; `UAVNaniteTwins` draws those in the
game and leaves the procedural components in charge of pose, visibility and materials. A part without
a matching bake is drawn as before, and so are glass, the propeller disc, plumes and dropped rocket
stages. `AV.Flight.Nanite 0` (set before the vehicle appears) turns it off for comparison.

The small cockpit parts (lever tips, display frames, soft keys, radio knobs) used to be Unreal's plain
cube and cylinder. `Tools/Editor/av_setup_cockpit.py` bakes rounded, fluted Nanite versions from
`Pure/AVCockpitParts.h` into `/Game/AVCore/Cockpit`; `UAVCockpitPartLibrary::Dress` puts them on. Each
mesh is modelled at its true size and stretched to a 1 m block, so the components keep their scale.

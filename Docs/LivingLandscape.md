# Living landscape: ecology, game trails, mountains and water, wildlife

The home planet's ground cover, animal trails, alpine valleys and animals, built in four steps. Each step is its own
pull request, tested on the test PC before the next one starts.

| Step | Adds | Status |
|---|---|---|
| 1 | Continuous grass, undergrowth and forest floor from one set of ecological fields | in progress |
| 2 | Animal trails worn by simulated animals, puddles and mud on them | built, to be tested in Unreal |
| 3 | Alpine valleys with lakes, waterfalls and valley mist | built, to be tested in Unreal |
| 4 | Herds, birds and insects that use the trails and the water | planned |

## 1. Architecture and data contracts

```
AVPGNoise ─► macro fields (continents, ranges, climate)            Pure/PlanetGen, deterministic, no libm
                 │
                 ▼
             SurfaceInfo  ◄── AVPGEcology: soil moisture, glades, light, turf              (step 1)
                 │        ◄── AVPGTrails:  distance to trail, wear, trail kind             (step 2)
                 │        ◄── AVPGValleys: valley walls, peaks, lake, stream bed and falls  (step 3)
      ┌──────────┼─────────────────────┐
      ▼          ▼                     ▼
 voxel height  material + blend     scatter (plants, logs, stones)
      │          │                     │
      ▼          ▼                     ▼
   AVVoxel ─► M_AVTerrain         AVRender clusters ─► Nanite instances
                                       ▲
 IAVPlanetSurface (AVCore) ── Habitat, Trails, Falls, LandLife ──► AVLife animals, AVAudio   (steps 2 to 4)
```

Rules that hold for every step:

* **One field, every reader.** Ground texture, plants, trails and animals read the same `SurfaceInfo` values. Grass
  texture lies where grass grows because both come from the same number, not from two noises that look alike.
* **Pure functions of (seed, archetype, direction, LOD).** Any chunk can be made alone, on any thread, in any order.
* **Placement is decided at LOD 3 ground**, so a plant or a trail does not move when terrain gets finer.
* **Archetype data, not code.** Worlds without an `EcologyDef` are generated exactly as before.
* **No plugin sees another.** AVRender, AVLife and AVAudio read `IAVPlanetSurface` only.

### Fields

| Field | Range | Made from |
|---|---|---|
| Soil moisture | 0..1 | climate moisture, wetter toward lakes, wet and dry pockets of tens of metres, drier on slopes and on slopes that face the equator |
| Canopy | 0..1 | crown area of the biome's trees, opened by a glade noise |
| Light | 0..1 | 1 - canopy |
| Turf | 0..1 | grass that really grows here, as a share of what hides the ground |
| Slope, altitude, temperature | | already in `SurfaceInfo` |

Biome weights are the existing two-biome blend (`Biome`, `Biome2`, `Blend2`); every field is computed for both and mixed
by the blend, so nothing steps at a border.

## 2. Algorithms

### Ground cover (step 1)

Each plant has a niche: a band of light and a band of soil moisture, both with soft edges, a soft slope limit and its
own patch noise. Its density at a point is

    density(p) = DensityPer100m2 * band(light) * band(soil) * soft(slope) * patch(p)

A cell of the scatter grid draws its candidates against the largest possible density and keeps each with probability
`density(p) / max`, so density follows the fields without a threshold. The terrain gets the grass texture by the same
sum over the biome's grasses, as a blend of two materials.

Grass thins out with distance one tuft at a time. Every tuft belongs to one of four bands by its hash; the bands stop
being drawn at 50, 67, 83 and 100 % of the draw distance (`AV.Vegetation.GrassBands`). There is no ring where grass ends. The table
below names the densities at which tufts close the ground; `TurfShare` (AVPGPresets.h) plants half of them, on ground tinted in their own colour and shade.

Tall grass (`TallGrassOf`, one per biome) stands in closed stands 15 to 30 m across and takes the turf's place there: 92 % of the short tufts
make room for it. Two layers of grass on one spot cost twice and show once.
Workers place the plants. A cluster gets its grass two seconds before the camera reaches its draw distance, not when its
terrain arrives twice as far out.

### Game trails (step 2)

`AVPGTrails.h`, built by `PlanetGenerator::BuildTrailCell`. The planet is tiled by cube-sphere cells of about 480 m.

    hub        = the best of 14 places in the middle of a cell: a lake shore, open turf, damp and gentle ground
    routes     = to the hubs of the next two cells, two pastures (turf in the open), one bed (dense shade)
    cost[]     = 1 + shade + thickets + wet ground + side slope, on a 12 m grid; water cannot be crossed
    twice: for each route
        path   = A* over cost / (1 + 2 * wear) + grade cost    free up to 8 degrees, steep past 20
        wear  += traffic along the path                         animals prefer what others have trodden
    line       = smooth, a point every 3 m, about 1 m and 5 m of meander; open country gets a second, braided strand

The second round walks on what the first has worn (halved), so routes that ran side by side become one. Climbing by
grade makes them follow contours and use saddles without being told to.

A cell depends only on its own place and the seed. It is made once, on the worker that first needs it (about 40 ms), and
kept in a cache of 1,024 cells that all threads share. A ground sample looks up the nearest line within 5 m through a
32 x 32 index, about 2 % of the cost of a terrain chunk. Trails stop at the edges of the six cube faces.

40 ms is nothing for the few cells round the player and far too much for every place of the planet. Only the mesher at
LOD 0 to 2 and plants up to LOD 3 (1.4 km) have cells made. `QuerySurface` of the contract takes the cells that are
there and never makes one; far shorelines sample LOD -1, the finest ground without trails. (The first version made them
for every shoreline vertex of the planet, and the ground never came.)

    height   -= wear * depth * bowl(distance)          5 to 15 cm; voxels wider than the tread weaken it in proportion
    material  = tread of the biome, mud on wet soil    turf wears off with it
    density  *= clear of the tread                     no tree within 1.6 m, no shrub or rock within 0.5 m; grass thins

`IAVPlanetSurface::GetTrails` gives the lines, hubs, pastures and beds to gameplay (animals in step 4).
Trails are in the voxels of LOD 0 to 2, so feet, wheels and light all meet the same groove.
`AV.Player.GotoTrail [Biome]` stands you on one; `AV.Player.GotoPlant <species>` finds any plant or rock of the world.

### Wetness and puddles (steps 1 and 2)

The terrain material puts puddles with a dark wet margin on flat mud, rain or not: on bogs, shores and the wet stretches
of trails. They stay in place, a step or two long, and snow covers them.

Rain darkens porous ground to about half and deepens its colours; it doesn't make it shiny. A film of water reflects half
as much as dry ground, and grains and leaves hide most of that from a low eye: with more gloss the forest floor mirrored
the white sky and was paler wet than dry. Only standing water is a mirror. Puddles fill from the lowest spots; slope, turf
and sand raise their shore instead of fading the water, so no straight edge of a triangle shows in it. Sand and gravel
(`DRAINING`) drink the rain.

Where the ground is bare anyway (desert, tundra, scree) a trail is trodden in the same material, and every trail is worn
in patches: an even band of another colour looked painted from the air.

### Mountains and waterfalls (step 3)

A valley is found, not placed (`ValleyDef`, `AVPGValleys.h`). In each 13.6 km cell of the cube-sphere lattice 160 random
places are looked at. The best one has land rising on three sides and an open way down on the fourth; it becomes a valley
if the land there rises 170 m or more, the climate is cool and damp enough and no lake of the map is near. The search
takes about 0.3 ms per cell and its result is remembered. Placed valleys with walls of their own stood on the plain like
castles (test on Kanpeki, 2026-12-29).

* **Mountains** are the land's own, sharpened: crests and spurs grow by about half of what stands there already.
  Spurs move the foot of the walls forward and back, ravines and gullies run down them (not everywhere: even flutes look
  like a curtain), and beds of hard rock, tilted and folded, show as cliffs over ledges here and are buried there.
  Close by, layers a few metres thick break the faces into courses. The outline is uneven.
* **Lake**: up to 170 to 320 m radius, with a shore that wanders between 0.45 and 1 of it.
* **Floor**: a stream leaves a hanging valley, drops 70 to 260 m in three falls of different height (the middle one takes
  more than half) and runs into the lake. Below the lake the floor goes down with the land. Each fall has cut a
  notch into the slope beside it and dug a pool where it lands. Rock within 7 to 22 m of falling water stays wet and is
  dark basalt; stones lie along the stream.
* **Open ground** (`SurfaceInfo::Meadow`): the lower shore and a lane up to the falls carry few trees and no reeds, so
  the falls are seen across the water.

On the home planet's map (`Docs/HomeMap.md`) eight valleys lie within 90 km of the start, the nearest 34 km away. The old
land without the map has no mountains that suit one.

* **Bed and water agree.** `TraceStream` walks the finished ground, so the water lies in the bed that the terrain has.
* **Falls leave the rock** (`Pure/AVFallingWater.h`): from each lip the water keeps 2.4 m/s and falls freely, x = v t,
  y = g t^2 / 2, but never closer than 0.3 m to the rock behind. A fall is up to three sheets, each faster than the
  one behind. They carry the seconds since the lip, and the material lays out plumes and strands in (seconds - clock), so
  they move at the water's own speed and are drawn out as it falls faster. Air holds torn water back: it gains no more
  speed than 22 m/s (own assumption, not measured).
* **From close by a fall is thousands of pieces of torn water** (`Pure/AVFallDrops.h`, `av_drops_hlsl.py`,
  `M_AVFallDrops`). Sheets that cross each other cannot be looked at from 5 m, and neither can a ray-marched body of
  water: it has no motion of its own, so temporal upscaling smears what falls at 20 m/s into vertical streaks (Kanpeki,
  2026-12-29). Within `AV.Valley.FallNear` metres (25) up to 9,000 soft cards take over from the sheets, which fade as
  the cards grow clear. The vertex
  shader moves each along its own path from the clock (free fall against drag, the plume it belongs to, splashes that
  rise and fall back), and works out once per card what is the same all over it, so a pixel costs one texture read
  however many cards lie behind each other. Its picture is
  `T_AVTornWater`, a simulated sheet of water that tears into threads and drops (`Tools/Editor/Sky/gen_torn_water.py`),
  and it wears away as it falls. Torn water
  scatters light on all sides, so it is as white in its hollows as on its edges, and the picture holds strokes as long as a drop
  moves while the eye looks: shaded and frozen like a solid it was falling gravel.
* **The stream is a chain of pools** behind sills of stone on a dark bed, up to 1.5 m deep. An even chute
  held 30 cm of clear water all the way and looked dry, and like sills a flight of stairs: so one in three has no pool, all
  run slanting and bent (`SkewLeft`, `SkewRight`), and stones stand in the bed. It is cut into the ground that is there, so
  its water never stands over the meadow beside it.
* **White water lights its gorge.** The engine gives water none of the light around it, and Lumen sees no water, so a pool's
  froth got an estimate of the sky and the rock beside it nothing. The estimate is now what a valley's floor sees, less under
  a cliff, and one light without shadows below each pool (`UAVValleySubsystem::MakeGlow`, `AV.Valley.FoamGlow`) stands for what
  the froth throws back. It lies below the surface, so only walls and overhangs get it.
* **The ground cuts the waterline.** The water runs a little way into both banks, its edge hangs down there, and the pool
  under a fall runs back into the rock (`Behind`). Ended on the ground it showed straight cut edges.
* **The pattern on the water is carried by its speed**, so that changes by no more than 0.3 m/s per metre (`MostShear`) and
  its direction stays level: over the sills of the first streams it was drawn out into stripes. The material reads how deep the water is over what really lies
  below it (`SceneDepthWithoutWater`), so stones get froth, and its ripples bend the view of the bed (`Bend`, 1 = off).
* **Ledges of thin beds are rock** (`SurfaceInfo::Crag`, the slope without them): as meadow they drew contour lines.
* **Stream and pools** (`Pure/AVRiverMesh.h`) use the river material, with real depth, current and foam that boils up
  under a fall and drifts off.
* **Mist and spray** (`M_AVValleyMist`, `M_AVFallSpray`, `av_vapour_hlsl.py`) are boxes whose material walks the view ray
  through noise, 16 and 14 steps, up to the first solid thing. Local fog volumes did this first and looked like what they
  are: smooth balls, white in the deepest shadow (Kanpeki, 2026-12-29). The light is computed: sun after its way through
  the air, sky, and the share of the sun that clears the mountains. For that a worker asks the ground how high it stands
  against the sky towards the sun, for 12 x 12 places over the lake and two heights at each fall (90 ms, again when the
  sun's azimuth has moved by 1.4 degrees). Mist follows the sun (thickest around dawn, gone by late morning), damp ground
  and rain, and wind clears it. The lake mirrors the mist (a second, mirrored ray): without that the far end of the lake
  met the mist in a straight hard line.
* **The sheets stay out of the temporal history** (responsive AA), because the mesh stands still while its pattern falls.
  That was not what blurred them, FXAA looked the same. Mist and spray must stay in it: it averages their steps.
* **Sound**: AVAudio adds the powers of all falls within 4 km; distance takes the hiss first, then the roar.
* **Lasting snow** (`EcologyDef.SnowFromC` and on) lies on high cold ground that is not too steep; plants stop there.

`IAVPlanetSurface::GetValleys` is the contract for all of them. The first call for a valley takes about 20 ms, so it is
always made from a worker. Look at one with `AV.Player.GotoValley [Number] [falls [metres] | lip]` (numbers count from where it was
first used and keep their valley); `AV.Valley.Mist`, `AV.Valley.ForceMist`,
`AV.Valley.Spray`, `AV.Valley.Falls`, `AV.Valley.MistDensity`, `AV.Valley.MistHeight`, `AV.Valley.SprayDensity`,
`AV.Valley.SprayLight`, `AV.Valley.FallNear`, `AV.Valley.DropCount`, `AV.Valley.DropSize`,
`AV.Valley.DropWear`, `AV.Valley.DropBright` and `AV.Valley.SplashHigh` are live; `AV.Valley.FallLayers` (1 to 3) counts
for valleys shown from then on.

### Wildlife (step 4)

Herds are placed per lattice cell from the biome's fauna table and live in a small state machine: graze, walk a trail,
drink, rest, watch, flee. They choose food and water nodes from the same trail graph, so trails and animals agree. A herd
within 400 m is simulated at up to 10 Hz, farther ones follow their timetable without simulation.

## 3. Biome table

Densities are per 100 m2 at the best spot of the biome. Light and soil are the bands in which a plant grows.

| Biome | Climate (C / moisture) | Grass | Undergrowth and props | Trail | Animals (step 4) |
|---|---|---|---|---|---|
| Temperate forest | 4..18 / 0.4..0.8 | 260 in light, thin under crowns; slope < 39° | ferns and mushrooms in shade, moss, logs, stumps, branches, flowers in glades | 0.5 m, compacted dirt and leaves, 8 cm deep | deer, fox, songbirds |
| Boreal forest | -5..7 / 0.35..0.85 | 150 in glades, moss carpet in shade | blueberry, mushrooms, fallen logs, lichen boulders | 0.5 m, needles and roots, 6 cm | deer, wolf, crows |
| Rainforest | 21..31 / > 0.6 | 220 undergrowth, thinner under giants | giant ferns, vines | 0.8 m, mud, 12 cm, puddles | birds, insects |
| Grassland | 6..20 / 0.3..0.5 | 300, flowers in dry light | hedge shrubs, lone oaks | 0.6 m, dirt, 8 cm, braided | deer herds, birds of prey |
| Savanna | 15..27 / 0.23..0.49 | 240 tall grass | acacia, thorn bush | 0.8 m, dirt, 6 cm, braided | antelope-like herds |
| Wetland, lakeshore | 12..24 / > 0.6 | 260 marsh grass, reeds only in soil > 0.85 | cattails, willows, marsh shrub | 0.7 m, mud, 15 cm, puddles; the wettest hollows, about a tenth of it, are open mud | waterfowl, dragonflies |
| Scrub | 15..25 / 0.17..0.35 | 150 dry grass | maquis, olives, limestone | 0.5 m, dirt and pebbles, 5 cm | goats |
| Desert | > 18 / < 0.25 | none; bunches near water only | saguaro, dry shrub, boulders | 1 m, braided sand, half filled by wind | few |
| Tundra | -12..0 / any | 90 tussock, thins with cold | dwarf birch, lichen boulders | 0.6 m, bare soil, 5 cm | reindeer-like herds |
| Alpine | < 6, above 1,400 m | short turf on gentle, moist ledges | cushion plants, scree | 0.4 m along contours, scree | goats, eagles |

## 4. Budget

Test PC: RTX 2080 Ti, 1920x1080, Epic settings. Before this work: 45 fps standing, 38 walking, 34 sprinting in the
spawn forest. No step may be slower than that.

| Item | Budget |
|---|---|
| Grass and small plants, GPU | the reeds' cost today: 1.5 ms; no shadows, no ray tracing |
| Grass instances | at most 250,000 in reach, 75 to 400 triangles each, Nanite |
| Ecology in terrain generation | at most 15 % of a chunk's sampling time (measured: 12.9 to 14.4 ms per block on one worker of the build machine) |
| Trail hub (step 2) | at most 60 ms once on a worker, cached; none on the game thread |
| Falls and mist (step 3) | at most 1 ms, only in view |
| Animals (step 4) | at most 40 skinned in view, 0.5 ms game thread |
| Frames over 50 ms on a 60 s walk | none |

Safeguards: plants are built under `AV.Vegetation.FrameMs`; a changed chunk only touches its own cluster; draw distance
and density have live switches (`AV.Vegetation.CullScale`, `AV.Vegetation.GrassDensity`).

## 5. Test list

Automatic, without Unreal (`Tools/PlanetGenTests`):

1. No cutoff: along random 200 m lines, ground cover changes by less than 0.35 per metre.
2. Plants follow the fields: grass density in light is at least three times that in full shade; reeds stand only in soaked soil.
3. The grass texture and the grass agree: their correlation over forests and wetlands is above 0.8 (measured 0.97).
4. Same plants at every LOD, no duplicates between chunks, none on cliffs or in deep water, all on the ground.
5. Worlds without ecology are unchanged (golden hashes).
6. Trails: no step steeper than 30 degrees, no dead ends without a reason, every trail reaches water, same result alone
   and in a batch, hub time under budget.
7. Valleys: the lake holds its water, the stream only runs down and into the lake, falls are free of the rock, walls are
   at least 350 m high, snow lies on the peaks, the ground's slope agrees with the reported slope.

On the test PC:

1. Walk 60 s through forest, meadow, shore and forest edge: no ring where grass ends, no bare discs, no grid.
2. Look down from 50, 200 and 700 m: no edge between grass and ground colour.
3. `AV.Vegetation.Sizes`, `AV.Vegetation.Solid`, `AV.Vegetation.KeepCheck`, `AV.Nanite.Audit`: PASS.
4. Standing, walking and sprinting speed against main on the same path; frames over 33 and 50 ms.
5. Trails: follow one from cover to water, side view for floating plants, wheel and foot contact.
6. Valleys: lake shore, foot of the falls, from the air and at dawn; water in its bed at every distance; mist without edges.

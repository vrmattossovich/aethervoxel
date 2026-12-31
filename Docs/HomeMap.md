# The home planet's map (Aster)

The home planet's continents, ranges, sea floor and lakes come from a map of 8192 x 4096 heights, not from noise. The
radius stays 500 km and the heights are the map's own: peaks to 8,343 m, seas to 8,742 m deep. The map was drawn for a
planet of Earth's size, so slopes are about 13 times steeper here: half of the land is steeper than 16 degrees.

## Layers

    map (383 m a texel)     continents, ranges, sea floor, lake floors     AVPGTerrainMap.h, Catmull-Rom
    + bend, 130 m           coastlines and ridges lose the texels' smooth curves
    + spurs, up to 170 m    where the map is rugged (local relief x 0.5)    1600 m and finer
    + hills, 26 m           everywhere, a fifth of it along the coasts      1800 m and finer
    + dry floor             land of the map does not sink under the sea     see "Coasts"
    + detail                8 m on flat land, up to 21 m on rugged land     300 m and finer
    + gullies               steep, rugged land: ribs and gullies            270 m to 25 m, AVPGCrags.h
    + biome relief, mesas, caves, ruins, small lakes                        as before
    lakes of the map        last: water, bed and rim

Everything that asks for the ground gets this one function: mesh, collision, plants, water and ruins.

## Axes

Longitude 0 is +X, 90 degrees east is +Y, and the map's north is **-Z**: Unreal's frame is left-handed and the game's
compass has its north at the -Z pole (`Pure/AVGeographic.h`). With north at +Z the continents would be mirrored.

## Climate

Temperature: latitude and 6.5 C per km, from 28 C at the equator; mild to the 45th parallel, polar past the 65th.
Moisture: read from the greens and tans of the map's picture, so deserts and forests lie where it shows them. Plants,
soils, animals and snow follow from both as before. Low, level land of the middle latitudes that isn't dry is made
wetter (`MarshMoisture`), otherwise the map would leave no place for the wetlands.

Checked on 24,000 points (plants per hectare as before in the same biome, none in water; ruins on 8 degrees of slope in
the mean, none in water):

| Biome | share of land before | on Aster | mean slope |
| --- | --- | --- | --- |
| Desert | 8.3 % | 23.3 % | 18 deg |
| Glacier | 11.1 % | 15.3 % | 27 deg |
| Tundra | 14.2 % | 12.8 % | 19 deg |
| Alpine | 0.5 % | 10.1 % | 35 deg |
| Rainforest | 10.5 % | 9.0 % | 14 deg |
| Savanna | 16.4 % | 9.0 % | 16 deg |
| Boreal forest | 7.8 % | 7.0 % | 13 deg |
| Temperate forest | 8.4 % | 4.5 % | 16 deg |
| Mediterranean scrub | 3.5 % | 3.0 % | 18 deg |
| Beach | 10.1 % | 2.9 % | 4 deg |
| Temperate grassland | 7.4 % | 2.6 % | 18 deg |
| Wetland | 1.6 % | 0.3 % (0.4 % before the marshes were levelled) | 2 deg |

## Marshes

Where a marsh lies its ground is levelled: its hills and spurs are 8 % as high (`MarshLevelling`), and it needs land with
less than 45 m of local relief (`MarshRelief`; with 90 m the median slope of the wetland was 5 %, no place for
standing water). The wetland is 0.3 % of the land since.

On its flattest parts (at most 3.5 m of fall over 150 m, about a third of it) lie pools between hummocks
(`PlanetGenerator::ApplyPools`, `BiomeDef::Pools`). The ground there is one noise field around a level, pressed flat above and
below: beds under 0.95 m of water and tops 0.5 m over it. The level belongs to the cells of a warped Voronoi grid and goes in steps of
0.8 m, with an uneven dam where two levels meet; cells at one level run into each other. Single round ponds and
one level per cell were tried first: the first looked like craters in rows, the second like rice paddies.

The water is drawn as sheets of 300 m (`PoolsNear`), within `AV.Water.PoolSearchM` of the camera. From 8 m voxels on the
marsh is flat ground a little over the water with water's colour blended in. `LakeT` follows the height over the water, so the lakes' reeds and
cattails stand at every pool's edge: the cattails in clumps with wet feet, no tree deeper than 4 cm. Pools have water of their own
(`Water::MarshSurfaceOptics`), dark with peat: in a lake's clear water the mud showed so well from above that full pools looked like bare
ground. A test checks that no sheet hangs over lower ground and no pool is dry.

## Mountains, borders and coasts

**Gullies** (`AVPGCrags.h`, `TerrainMapDef::Gullies`). Below the map's texels a mountain used to be a
smooth dome: relief at 50 m was a third of that at 400 m. Four sizes of gullies now run down the fall line, 270 m from
rib to rib and finer, each following the slope that the larger ones left. They need a slope of 0.08 and
local relief of 55 m on the map, so plains stay as they were. The stored slope leaves out that the fall line itself
turns: it is within a quarter of the true one on 95 % of the mountains.

Two things that went wrong first (seen in the game, 2026-12-30). The fall line came from the ground's own gradient, which
turns about on a sharp crest: through the 4 m lattice that is a saw blade, and the slopes below got rows of equal
ripples. It now comes from the map and the two largest spurs with their crests rounded (`SpurSlope`), worked out on the
coarse lattice and the same at every LOD. Layers of hard rock at one spacing drew even dark bands across every snow
mountain and appeared all at once at one LOD: they are gone.

**Borders** (`BiomeBlendWidth`, `Borders`). Three biomes are blended, not two: with two the ground jumped wherever the
second one changed its name. The weight of the fourth best is taken off all three, so each drops out at nothing.
Altitude limits above 100 m (tree lines) fade eight times as far as on worlds without a map; a shift of 0.6 C and
1.5 % moisture over 420 m keeps borders from running along contour lines.

**Coasts.** Hills and dips together put a fifth of the map's lowest plains under water, as ponds at sea level up to
15 km inland. Such land now keeps its dips above the sea (`KeepDry`). Beach sand went by height alone; it now also asks
for the sea, `SandWidth` (60 m on the slope of the coast, and wider with the wind) from the waterline.

| | before | now |
| --- | --- | --- |
| Relief at 50 m / at 400 m, alpine | 0.29 | 0.55 |
| Inland border on gentle land, median width | 825 m | 2.3 km |
| Inland borders under 200 m wide | 21 % | 1 % |
| Weight changes over 0.1 in 25 m, per 100 km walked | 3.8 | 1.3 |
| Map land 0 to 5 m high under water | 19 % | 2 % |
| Beach, share of land | 2.8 % | 0.7 % |
| One terrain chunk (35^3), LOD 0 / 2 / 4 | 1.66 / 1.58 / 1.50 ms | 1.73 / 1.71 / 1.64 ms |
| The same around the start | 2.41 / 1.62 / 0.90 ms | 2.25 / 1.50 / 0.77 ms |

`MapLandLooksNatural` in the tests holds these.

## Lakes

4,549 inland waters of three texels (about 1 km) or more, each with one level. Smaller ones in the package stay dry
hollows; 1,843 texels of those that lay below the sea are filled to their rim. A lake's rim is at least 2 m above its
water, whatever the added relief does. The water is drawn in square sheets around the camera (6 km a side, 1.5 km
near by), a few per frame (`AV.Water.LakesPerFrame`); from about 40 km on the ground itself is coloured as water.

Not used from the package: its river strengths. Rivers are not in the game yet.

## Limits and switches

- `AV.PlanetGen.TerrainMap 0` before BeginPlay brings the old noise continents back. So does a missing file, with an error in the log.
- The start is chosen by hand (`StartLatitude` 43.07, `StartLongitude` 59.19): forest 28 m above a low plain with lakes, room for a
  take-off run 325 m away (the start meadow) and a cave at 850 m. On this steeper land a quick search finds none of these. If a new map puts the
  place under water or on a slope, the search takes over and a test fails.
- 460 m from the start the forest opens into a long meadow (`MeadowEast` and the values after it): nothing taller than grass
  on 440 m of level ground, so an aircraft can take off. It used to roll along a false beach, which is forest now.
- A new game begins in daylight: with the sun below 20 degrees at the start the clock is set on to `AV.Player.StartHour` (10; -1 = as it falls).
- `AV.Player.GotoMap` over a sea or an open lake stands at the water's surface, not on the bed.
- The map takes about 90 MB of memory and is decoded on all cores when the world starts (1.5 s of work).
- Holes and mounds dug on the old home planet are kept in `Saved/AetherVoxel/Deltas` and turn up at the same coordinates of the new one.
- Impact basins of the archetype are off on a world with a map: they would redraw it.

## Update 2026-12-31: no creases along the lattice of the large shapes

The map, the ridges and the hills are worked out every 16 voxels and joined in between. They were joined in straight
lines, so the ground had a crease every 8 m: too small to see from above, but a low sun drew all of them as a grid over
bare slopes. The height now runs through the 4 x 4 nodes around a place as a curve (Catmull-Rom, `MacroHeights`). Climate
and the other slow fields are still joined in straight lines, because nobody sees their slope. Beyond the edge of a cube
face there are no nodes, so the ground runs on straight there and both faces agree. The nodes are remembered, with room
for 2,048 of them on each thread: a chunk takes as long as before at every LOD measured (0, 1, 2 and 4). All golden hashes
of worlds with ground changed.

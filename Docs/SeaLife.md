# WS9 The living sea (`AVLife`)

Coral reefs, kelp forests and seagrass on the sea bed, and fish, sharks, rays, turtles and jellyfish
around the diver. Every model is generated in code and every material is procedural, so nothing here
is licensed content; a scanned or bought asset can still replace any plant by name.

## Architecture

```
AVPlanetGen archetype (data)                      AVLife
  biome vegetation: corals, kelp, seagrass          Pure/AVSeaMesh, AVAnimalMesh, AVReefMesh
    (temperature band, shared patches, height)        generated models, 3 levels of detail
  Fauna: species, groups per hectare,               Pure/AVSeaSpecies   the species library
    temperature, depth, reef / kelp affinity        Pure/AVSeaLifeSim   who lives where, how they move
        |                                                   ^                      |
        | IAVPlanetSurface: ScatterVegetation,              |                      v
        | QuerySurface (ReefCover, KelpCover), GetSeaLife --+          UAVSeaLifeSubsystem (instances)
        v                                                                          |
AVRender vegetation  <---- IAVVegetationMeshProvider (generated reef plants) ------+
```

`AVLife` depends on `AVCore` only. Planets name their species; `Tools/check_sea_species.py` (CI) checks
that the library knows every name. A world without a `Fauna` list has an empty sea and costs nothing.

## The sea bed

A vegetation entry now has a temperature band, a patch size and cover (fractal noise cut at a level;
entries with the same size and salt share patches, which is how nine species build one reef), an
"aquatic" flag, and a height at scale 1. A plant is scaled down so that its tip stays 0.8 m under the
surface, or left out where that would stunt it. The reef itself is made of reef heads and
coral gardens: single meshes that carry a piece of old limestone and some thirty colonies of every
kind, so a crowded reef needs few instances. A place counts as reef (`ReefCover`) by the share of the
coral density that grows there. On the home world: corals above 19.5 C between 2 and 32 m, giant kelp between 3 and 17.5 C from 4.5 to 28 m, seagrass on sand to 12 m, boulders anywhere.
Reef plants load the scatter no more than the rainforest does. Terrain is unchanged (same golden hashes).

## The animals

**Who is there.** The planet is tiled with fixed 60 m cells. Each hashes its own groups from the fauna
list and is filtered by the water at each group's home, so a reef keeps its residents: leave, come
back, and the same school is home. Groups within 85 m exist; they grow in over about a second and never
appear within 34 m of the camera, except when you arrive. Small reef fish only exist within 40 m, where they
can be seen, and some come to look at a diver who hangs still. Large animals are placed before crowds, so the
animal limit never removes the sharks.

**How they move.** Schools use separation, alignment and cohesion; the neighbour sums are refreshed for
a quarter of a group each step. Barracuda and jacks wheel in rings, reef fish hover over their patch,
small groups browse from spot to spot. All turn at a limited rate, pitch gently, keep off the bed and out
of the waves. A diver who moves fast frightens fish from further away, and alarm spreads through a school
faster than its cause.

**Sharks** patrol, come to look at a diver, circle, sometimes pass close, then lose interest for a minute
or two. Now and then one rushes a school. They never touch the diver: they keep at least 1.1 m plus
0.38 of their length away, a hard rule covered by tests.

**Space.** The simulation runs in a flat frame around the camera (Z is height above the curved sea) that is
re-anchored with every new bed sample, every 24 m. Positions are single precision and never far from zero.

## Drawing

Each species has three instanced meshes, one per level of detail, and an animal moves between them by
its distance in body lengths. Previous transforms are supplied, so motion vectors are right. Swimming is
vertex animation driven by per-instance data (phase, strength, bend, axes): a body wave, wing beats,
flipper strokes or a bell pulse. Jellyfish are dithered rather than translucent because the underwater
fog reads depth. The underwater view runs before temporal upscaling (`M_AVUnderwater`), or edges against
open water would be jagged. `AV.Water.ColourBalance` (1) is the suit visor making up for lost reds and haze. Only animals longer than 0.9 m cast shadows. Nothing here enters the ray tracing scene.

Reef plants go through AVRender's vegetation. Order: the archetype's mesh, a library binding for the exact
name, the generated mesh, a binding for the kind, a placeholder.

The reef is bound by draw calls, so stony corals use `M_AVReefStill` (no vertex motion: no velocity pass, cached
shadows), only reef heads and kelp cast shadows, each plant has two or three colour forms (each form is an
instanced mesh of its own) and nothing is drawn past 24 to 90 m. `AV.Vegetation.SeaPlants 0` hides the reef alone.

Plant components that are wholly past their draw distance are hidden (`AV.Vegetation.HideOutOfRange`), and a plant
listed in several biomes draws through one set of components. `AV.Player.SeaTest bench` dives to the reef and runs
`AV.Perf.Bench` there, to see what each feature costs under water.

## Setup

Run once in the editor: `py "<repo>/Tools/Editor/av_setup_sealife.py"`. Without it sea life draws in plain
grey, does not swim, and the log says so.

## Console

| Command | |
| --- | --- |
| `AV.Player.GotoReef [warm\|kelp]` | float over the nearest coral reef or kelp forest |
| `AV.Player.SeaTest [Shots=1]`, `AV.Player.SeaTest stop` | scripted dive at both, with sharks and giants called in; `AVSea:` log lines and `AVSeaTest_*.png` |
| `AV.Sea.Spawn <Species> [DistanceM] [Count]` | put a group ahead, e.g. `AV.Sea.Spawn ReefShark 14 2` |
| `AV.Sea.Clear`, `AV.Sea.Report` | remove all animals; log who is here and the cost |
| `AV.Sea.Enable`, `AV.Sea.MaxFish` (1400), `AV.Sea.Density`, `AV.Sea.LodScale` | cvars |

## Tests

* `Plugins/AVLife/Tests` (CI, no engine): models closed, facing outward, symmetric and within triangle
  budgets; residents independent of the frame; every species swims a minute inside the water; schools
  hold together, scatter and calm down; sharks circle, leave and never touch the diver.
  `--render <dir>` draws all models, `--bench` times a step (about 0.5 ms for 1,400 animals in the CI-like
  container).
* `Tools/PlanetGenTests`: reefs only in warm water, kelp only in cool, nothing on land or through the surface.
* In the editor: `Automation RunTests AetherVoxel.Life`.

## Not included yet

Corals have no collision. Animals make no sound. Only the home world has a fauna list.

## The look at depth

The camera's automatic exposure would make 35 m as bright as 8 m, so `UAVWaterSubsystem` lowers it with depth:
`AV.Water.DepthDarkening` (0.4) is the share of the daylight lost below 8 m that stays lost. The visor's colour
balance fades from 12 m to 40 m, because no red is left to restore, so the water turns deep blue. Light scattered
toward the eye is integrated along each view ray (`Pure/AVUnderwaterLook.h`, the same formula in the shader).

`AV.Player.SeaTest shadows` holds you still where you float and saves one shot per suspect (shadow cache, page
pool, resolution, plants, clouds, ocean and so on), to find what causes a fault in the shadows. `AV.Player.SeaTest shadows
route` first swims to the stepped shade seen on the warm reef, stops dead there and saves shots over 8 s, which
show whether the shade stays or fades by itself.

That stepped "shade" was no shadow. It was the line where the Beach biome's sand met the Ocean biome's silt: both
had hard altitude limits (-6 m and -8 m), so the ground changed within one voxel. `MinAltitudeFade` and
`MaxAltitudeFade` (5 m on these two) make a biome give way over a depth range instead; the default 0 keeps a hard limit.
The presets give every other limit a fade as well (`SoftenBiomeBorders` in `AVPGPresets.h`); a test walks the borders.

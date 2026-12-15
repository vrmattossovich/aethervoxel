# Ruins and landmarks (`AVPlanetGen`)

Hand-authored SDF blueprints of ruins and constructed landmarks, stamped into the smooth voxel
terrain per planet seed, weathered per site, and exposed as points of interest for maps and the HUD.
Voxels stay the storage: the stones are exact signed-distance primitives smooth-unioned into the
ground, so they mesh as clean, rounded masonry with soil settled against them, never as blocks.

## What a world gets

| World | Layers | Look |
| --- | --- | --- |
| TemperateHome | Overgrown ruins (arch gates, colonnades, halls, watchtowers, aqueducts), standing stones, monoliths | Masonry and granite, moss creeping up from the ground, more in wet biomes; forest and grassland biomes only (never glaciers or beaches) |
| DuneWorld | Buried temples (step temples, colonnades, monoliths), desert arches | Dressed sandstone half-drowned in the erg (6-30% of the height buried), red sand drifting up the walls, wind-scoured |
| AirlessMoon | Enigmatic shards (shard rings, monoliths) | Lifeless: polished black stone, no people's ruins, regolith dust at the foot, almost no erosion |
| CloudGiant | none | Gas worlds stay distinct |

Rough density on the home planet: one site every few kilometres on suitable land. `AV.POI.List`
shows what is around you.

## How it works

`PlanetArchetype::Ruins` holds `RuinLayer`s (`AVPGArchetype.h`, mirrored as `FAVRuinLayer` on the
archetype asset). Per layer:

1. **Placement**: at most one candidate per `CellSize`^3 lattice cell, kept inside its cell, like the
   crater / mesa / spire layers, so a sample needs one cell lookup per layer.
2. **Ground check** on the LOD-3 surface (so a site never depends on the viewing LOD): dry land,
   slope under `MaxSlope`, inside the altitude band and the biome list, away from lake shores.
3. **Per-site hashes**: blueprint, yaw (a hashed tangent, no trigonometry), scale, decay, burial.
4. **Geometry** (`AVPGRuins.h`): boxes (rounded, tapered), columns, tubes and arches in each part's
   own frame. Grounded parts reach down by a foundation depth from the slope, so nothing floats.
   Decay drops optional parts, snaps breakable ones along a tilted, noise-jagged plane, and removes
   lintels and architraves whose supports fell. Erosion noise roughens every surface.
5. **Union**: `smin(ground, ruin, BlendRadius)` after caves; stone and cover materials go to the
   samples where the ruin is the nearer surface.

New terrain materials (`Pure/AVTerrainMaterials.h`, `av_terrain_layers.json`): 26 Masonry,
27 DarkMonolith, 28 SandstoneBlock. Run `av_setup_environment.py` once in the editor to add them to
the terrain material; until scanned textures are bound they use the procedural fallback colours.
Their layers carry a `pattern` key: Masonry and SandstoneBlock draw **ashlar** (running-bond
blocks, 0.55 m courses levelled to the planet's up from `MPC_AVSky.PlanetCentre`, dark recessed
joints, chamfered edges in the normal, per-block tint), DarkMonolith draws **polished** stone
(glossy with pale hairline veins and dull worn patches). A layer with scanned textures skips its
pattern. The pattern fades with chunk LOD; it uses no derivatives, so Lumen/HWRT hit shaders build.

### Contracts kept

* `SampleColumns` stays a pure function of (dir, r, lod); batched and single calls are bit-identical
  over ruins (tested).
* Golden hashes are unchanged: nothing moves outside the ruins, so saved edit logs stay aligned.
* Sites and their attributes are identical at every LOD (tested); parts thinner than 0.6 voxel and
  sites shorter than 1.5 voxels drop out at coarse LODs.
* Distances near surfaces stay within |grad d| ~1.3 (tested). Inside a site's influence the air
  distance is capped at 8.25 voxels plus margins (AVVoxel clamps at 8), which bounds the cost; past
  the footprint the ruin fades out so the field stays continuous where its influence ends.
* Vegetation keeps trunks 1.8 m, shrubs and rocks 0.6 m clear of stone (grass grows up to it).
* Glades: a layer's `GladeClear` keeps trees that many metres beyond the footprint, thinning back
  to full density over `GladeThin` (home: ruins 9 + 14 m, stones 7 + 10 m, monoliths 12 + 16 m), so
  a site reads as a clearing instead of hiding under the canopy. Vegetation only; the field is
  unchanged.
  The spawn search never starts inside a wall.

## Points of interest

AVCore contract `IAVPointsOfInterest` (`Contracts/AVPointsOfInterest.h`), registered per body by
AVPlanetGen: `GetPointsOfInterest(position, radius, includeNatural, out)` returns ruins (and, with
`includeNatural`, craters, mesas and spires of the larger landmark layers), nearest first. Each has a
stable `Id` (key discovery state by `(BodyId, Id)`), a generated name ("Temple of Velmaris"), kind,
layer, ground location, up, radius and height. Pure version: `AVPGPointsOfInterest.h`.

In game:

* `AV.POI.List [Km=15] [natural 0|1]` logs nearby points of interest with distance and bearing.
* `AV.Player.GotoPOI [Index=0]` stands you just south of the Index-th nearest site and turns the view to face it (held until you settle or look around).
* `AV.Debug.Overlay 1` shows the nearest landmark, its distance and bearing (search cached, rerun
  after 300 m of travel).

## Cost

`av_planetgen_tests --bench`, one thread, cloud container, 35^3 column chunks:

| | LOD 0 | LOD 2 |
| --- | --- | --- |
| Over a ruin site (home) | ~6-9 ms | ~1.6-2.7 ms |
| Beside it | ~1 ms | ~1 ms |

Only the handful of chunks that contain stones pay this, on AVVoxel's worker threads.

## Previews without Unreal

```bash
cmake --build Build/PlanetGenTests --target av_planetgen_ruins
./Build/PlanetGenTests/av_planetgen_ruins out 640 6 TemperateHome DuneWorld AirlessMoon
```

Sphere-traces sites straight from the `SampleColumns` field (simple shading: material colours, low
sun, soft shadows, AO). It checks shape, placement and weathering, not the game's PBR look.

## Adding a blueprint

Write a function in `RuinLib` returning a `RuinBlueprint` (parts in metres, Y up, origin on the
ground), add it to `MakeAll()`, and name it in a layer. Keep parents before children, at most 64
parts, and the largest footprint within `CellSize / 4` of its layer (`Validate()` checks).

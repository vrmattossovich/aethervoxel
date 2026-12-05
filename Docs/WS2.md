# WS2 Planet generation (`AVPlanetGen`)

Every planet is its own world: a planet is **archetype + seed + overrides**, and generation code
only interprets archetype data. No biome, vegetation, material or climate is hard-coded.

## What a world is made of (`UAVPlanetArchetype`)

| Block | Drives |
| --- | --- |
| Terrain shape | domain warp, continents (+ sea-level bias, ocean on/off), ridged mountain ranges masked to continental interiors, hills with derivative erosion, metre-scale detail |
| Climate model | temperature from latitude, altitude lapse rate and noise; moisture from noise and continental drying |
| Biomes | climate niche (temperature, moisture, altitude band), surface / subsurface / cliff materials, soil depths, biome relief (dunes, hummocks, badlands), vegetation set |
| Strata, caves | warped rock layers; spaghetti tunnels clustered in cave regions, optional surface entrances |
| Landmarks | crater, mesa and spire layers, one lattice lookup per layer |
| Gas world | crushing core, floating sky islands with their own biomes, cloud bands |
| Atmosphere | density, scale height, pressure, breathable, composition, sky tint (feeds `BodyEnvironmentModel`) |
| Possibilities | resources (host biome, depth), hazards, activities, wind and turbulence, radio reception and interference |

Built-in presets (load one with **Load Preset** on the asset): `TemperateHome` (500 km), `AirlessMoon`
(150 km), `DuneWorld` (620 km), `CloudGiant` (2,400 km gas giant).

## Pipeline

`(seed, frame-local position, lod) -> {distance, material, secondary material, blend}`

1. **Macro lattice** (cube-sphere, gnomonic, 16 voxels per node capped at 1/8 of the shortest
   macro wavelength): warp, continents, mountains, hills, climate noise, cave regions, strata warp.
2. **Ground lattice** (one node per voxel): climate, biome pick and blend, biome relief, detail,
   craters and mesas. Height gradient carried analytically through every layer.
3. **Volume**: bilinear ground, slope-corrected SDF `(r - R - h) / sqrt(1 + |grad h|^2)`, spires
   (smooth union), caves (trilinear tunnel lattice, smooth subtraction), materials by depth and slope.

`Sample()` and `SampleBlock()` read the same lattice nodes, so they are bit-identical; `SampleBlock`
caches nodes per block. Octaves below 2 voxels are culled per LOD.

## Determinism

Only `+ - * / sqrt floor` and integer hashing on the sampling path (no libm transcendentals),
`-ffp-contract=off` / `/fp:precise` in CI, `FPSemantics = Precise` in `AVPlanetGen.Build.cs`.
Golden hashes per preset are pinned in `PlanetGen/Tests/AVPlanetGenTestCases.h` and checked on
g++, clang and MSVC in CI.

## Run it

```bash
cmake -S Tools/PlanetGenTests -B Build/PlanetGenTests -DCMAKE_BUILD_TYPE=Release
cmake --build Build/PlanetGenTests
./Build/PlanetGenTests/av_planetgen_tests            # 72 checks
./Build/PlanetGenTests/av_planetgen_tests --bench    # chunk timings
./Build/PlanetGenTests/av_planetgen_preview out 1024 # height, biome and slice images per preset
```

In game: `AV.PlanetGen.Enable 0|1`, `AV.PlanetGen.Preview <Body> [Width]`, overlay lines with
`AV.Debug.Overlay 1`. In editor: `UAVPlanetPreviewLibrary::RenderPlanetMap / RenderPlanetSlice`.

## Performance (scalar, one thread, cloud container)

| World | 33³ `SampleBlock`, LOD 0 | 35³ `SampleColumns`, LOD 0 |
| --- | --- | --- |
| TemperateHome (in a cave region) | ~7 ms | ~4.8 ms |
| AirlessMoon | ~4.4 ms | ~1.8 ms |
| DuneWorld | ~5 ms | ~3.0 ms |
| CloudGiant | ~0.7 ms | ~0.7 ms |

`SampleColumns` (directions x radii, the layout AVVoxel uses) evaluates the ground once per column.
Its contract: a pure function of (direction, radius, lod), single and batched calls bit-identical,
sub-millimetre from `Sample()`. Chunks fully above or below the radius bounds cost nothing. The
home planet is still over the 2 ms budget inside cave regions (tunnels are per sample). Next:
4-wide SIMD noise, then GPU evaluation if still needed.

## Proposed AVCore follow-ups (separate PRs)

- Shared terrain material table (ids + names) so AVRender reads the same ids without AVPlanetGen.
- A planet-description contract (atmosphere, possibilities, surface query) for AVRender, AVPlayer,
  AVFlight, AVAudio; and frames taking their `BodyEnvironmentModel` from the archetype.

## Update 2026-12-05: lakes, more biomes, LOD-stable scatter

See [WS3.md](WS3.md) for the environment pass that consumes this. Summary of the WS2 side:

* `SampleContext` caches reset in O(1) (epochs) and are leased per thread, so seam and column
  samples no longer build a ~1.7 MB context per call (90 µs → 10 µs per seam sample).
* Node caches are salted per LOD (`LodSalt`), which fixes collisions between LODs that shared one cache.
* `LakeDef` per archetype: lakes are caps of a sphere, levelled below their lowest shore sample,
  with a carved bed, shore material and shore vegetation. They freeze below `FreezeBelowC`.
* New TemperateHome biomes: Boreal Forest, Temperate Grassland, Wetland, Mediterranean Scrub.
  DuneWorld gets oases.
* Scatter is decided on a fixed LOD-3 surface in two passes (4 m and 12 m cells), and each
  instance belongs to exactly one chunk quad. Tests cover tiling without duplicates and stability
  across LODs.
* `FindSpawnDirection` picks a hospitable start site: dry, gentle, mild, near life and water.
* Golden hashes were re-pinned: TemperateHome 0x0d4cf8822ebc53a5, AirlessMoon 0xf219e610870e51c5,
  DuneWorld 0x9fc51f2bd4ed1d0d. CloudGiant is unchanged. Saved deltas from before this change
  will not line up.

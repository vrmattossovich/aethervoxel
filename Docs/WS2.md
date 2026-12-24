# WS2 Planet generation (`AVPlanetGen`)

Every planet is its own world: a planet is **archetype + seed + overrides**, and generation code
only interprets archetype data. No biome, vegetation, material or climate is hard-coded.

## What a world is made of (`UAVPlanetArchetype`)

| Block | Drives |
| --- | --- |
| Terrain shape | domain warp, continents (+ sea-level bias, ocean on/off), ridged mountain ranges masked to continental interiors, hills with derivative erosion, metre-scale detail |
| Climate model | temperature from latitude, altitude lapse rate and noise; moisture from noise and continental drying |
| Biomes | climate niche (temperature, moisture, altitude band), surface / subsurface / cliff materials, soil depths, biome relief (dunes, hummocks, badlands), vegetation set |
| Strata, caves | warped rock layers; spaghetti tunnels clustered in cave regions, optional surface entrances (never through a beach or the sea bed); soil at an entrance's rim, weathered rock for 10 m inside, then clean strata |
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
./Build/PlanetGenTests/av_planetgen_tests            # 101 checks (also av_planetgen_tests_scalar)
./Build/PlanetGenTests/av_planetgen_tests --bench    # chunk timings
./Build/PlanetGenTests/av_planetgen_preview out 1024 # height, biome and slice images per preset
```

In game: `AV.PlanetGen.Enable 0|1`, `AV.PlanetGen.Preview <Body> [Width]`, overlay lines with
`AV.Debug.Overlay 1`. In editor: `UAVPlanetPreviewLibrary::RenderPlanetMap / RenderPlanetSlice`.

## Performance (original numbers, scalar, one thread, cloud container; see the update below)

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

## AVCore follow-ups

- Shared terrain material table: done in PR 4 (`Pure/AVTerrainMaterials.h`).
- Surface query, water, vegetation, sky look: done in PR 4 (`IAVPlanetSurface`).
- Planet description (air physics, wind, radio, hazards, resources): `IAVPlanetDescription`,
  see the performance update below.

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

## Update 2026-12-05: column sampling under 2 ms, `IAVPlanetDescription`

### Performance

`--bench` now also times what AVVoxel pays: a 35x35 direction x 35 radius LOD 0 `SampleColumns`
chunk 40 m down inside a cave region (the worst case), "cold" (a new chunk position every call)
and "stacked" (the next chunk down the same columns). One thread, cloud container, CMake Release:

| World | Before (cold) | After (cold) | After (stacked) |
| --- | --- | --- | --- |
| TemperateHome | 4.5 ms | 1.9 ms | 1.4 ms |
| AirlessMoon | 4.4 ms | 1.9 ms | 0.5 to 1.3 ms |
| DuneWorld | 4.6 ms | 2.1 ms | 1.5 ms |

What changed, in order of effect:

1. **Cave generation v2 (changes output).** Cave-lattice nodes store the tube value
   `sqrt(A^2 + B^2)` and metres per unit `1 / |grad tube|`; samples interpolate those two values
   instead of A, B and both gradients. That is a quarter of the interpolation and no per-sample
   square roots or divisions. Measured against v1 on 3 million cave-region samples: surfaces moved
   5 mm on average, 7 cm at the 99th percentile, 19 cm at worst; air volume differs by 0.05%.
   **Golden hashes re-pinned** (TemperateHome 0x93d3ae4adaec7a79, AirlessMoon 0xa214f43d5da7bca3,
   DuneWorld 0x98205e8d41c0ce9d; CloudGiant has no caves and is unchanged). AVVoxel saves are edit
   *operation logs* replayed on the ground, so old logs still load; their digs land on ground that
   moved by millimetres.
2. **Dense cave block per call** (`CaveGrid`): the call's bounding box of cave-lattice nodes is
   indexed directly and filled lazily, with a last-cell memo, instead of eight hash probes per cell.
3. **SIMD, bit-exact.** One templated `NoiseCore` serves the scalar path and a 2-lane `Pair` type
   (SSE2 on x64, NEON on ARM64, plain scalars otherwise). `EvalLayer` evaluates octaves two at a
   time and combines them in octave order. Cave trilinear is packed 2-wide. Multiply and add stay
   separate instructions, so lanes give the scalar bits; CI runs the suite twice, once with
   `AV_PG_NO_SIMD`, against the same golden hashes.
4. **Column memos persist per thread.** Surface, macro and lake memos survive across calls
   (tagged with the generator's `CacheId()`, pinned for the duration of a call, recycled LRU-ish),
   so vertically stacked chunks and neighbours reuse the ground. Cave memos stay per call (their
   keys carry no LOD).
5. Small exact wins: a corner-gradient memo per octave stream, a libm-free `FastFloor`
   (std::floor bits, signed zero included), exact `x * (1/Sp)` when the cave spacing is a power of
   two, the cave-region fade hoisted per column, and depth fades skipped where they are exactly 1.

The point path (`Sample`, `SampleBlock`) gets the same noise and cave speed-ups but not the
column structure; AVVoxel does not use it.

### `IAVPlanetDescription` (AVCore, `Contracts/AVPlanetDescription.h`)

Body-wide facts as one immutable `FAVPlanetDescriptionInfo`, registered per body by AVPlanetGen next to
`IAVDensitySource` and `IAVPlanetSurface`:

* identity: body id, display name, description, seed, radius, surface gravity, solid / ocean flags
* `FAVAtmospherePhysics`: sea-level density, pressure, temperature, scale height, heat-capacity
  ratio, **speed of sound** (AVAudio's Doppler reference; 0 on airless worlds), breathable, composition
* `FAVWindProfile`: mean surface wind and turbulence (flight gusts, audio wind bed)
* `FAVRadioConditions`: reception and interference (the 432 Hz radio's signal and static)
* biomes, hazards, activities, resources (name, host biome, depth band, abundance)
* `AV::MakeEnvironmentModel(Description)` builds the frame source's `BodyEnvironmentModel`

It does not repeat what other contracts own: ground, water, vegetation and the sky's look stay on
`IAVPlanetSurface`; gravity, air and wind at a point stay on `IAVEnvironmentQuery`; material ids
stay in `AVTerrainMaterials.h`. Automation test: `AetherVoxel.PlanetGen.Description`.

## Update 2026-12-06: distant chunks

Profiling the real chunk set around the spawn (22k leaves, AVVoxel mesher + this generator) showed
the slowest chunks were the distant ones (LOD 11-13, 1-4 km voxels) at 9-14 ms, 85% of it terrain
math: the macro lattice is capped at 1/8 of the shortest macro wavelength (27 m on TemperateHome),
so a kilometre-voxel ground node bilinearly interpolated four freshly evaluated macro nodes.
`MacroAt` now evaluates the macro fields exactly at the ground node once the macro spacing is
below two voxels (`DirectMacro`, LOD 5 and up for every preset). Golden hashes (LOD 0 and 3) are
unchanged; a test keeps direct evaluation out of LODs 0-3.

400 chunks around the spawn, one thread: mean 7.2 -> 4.0 ms, p95 14.2 -> 6.2 ms, worst 26 -> 8 ms;
LOD 11 chunks 13.9 -> 5.2 ms. Seam (single-sample) calls are 6% of density time, not a bottleneck.

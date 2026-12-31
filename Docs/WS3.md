# WS3 — Environment: terrain materials, water, vegetation

Status: first pass (branch `claude/project-thread-hno19p`). It builds on PRs #1–#3. The Unreal code
has not been compiled yet; the pure layers are tested in CI.

## Architecture

```
AVPlanetGen ──implements──► IAVPlanetSurface (AVCore contract) ◄──reads── AVRender, AVPlayer
     │  (climate, biomes, lakes, scatter: pure functions of seed + archetype)
     ▼
IAVDensitySource ──► AVVoxel ──publishes──► FAVTerrainChunksChangedEvent ──► AVRender vegetation
                         │
                         └─ per-chunk material palette (CPD 0-7) + vertex weights ──► M_AVTerrain
```

The plugin rule is unchanged: every feature plugin depends only on AVCore and the engine. AVRender
never includes AVPlanetGen or AVVoxel. It reads the surface contract and the chunk event.

### Terrain materials (AVVoxel → M_AVTerrain)

* Each vertex carries the material ids of the voxel corners nearest the surface. Interpolating ids
  would blend id 3 and id 9 into id 6, so AVVoxel turns them into **weights**: each chunk gets a
  palette of up to 8 material ids (custom primitive data 0–7). Each vertex then stores 8 weights:
  vertex colour RGBA, UV0.xy and UV1.xy.
* **Texture space** is `(pixel − object position) + chunk origin mod 1024 m` (CPD 8–10). Every
  tiling period and noise period divides 1024 m, so textures are seamless across chunks and keep
  float precision anywhere on a 500 km planet. CPD 11 is the chunk LOD, which fades micro detail
  on coarse chunks.
* `M_AVTerrain` is a single Custom HLSL node. It height-blends the three heaviest slots of the
  palette, each drawn from its own generated surface (next section). The layer table is
  `Tools/Editor/av_terrain_layers.json`. Without the baked textures it falls back to periodic 3D noise.
* **Ground surfaces** (`Pure/AVGroundTextures.h`, nothing third-party): 28 surfaces built as real
  relief in metres on tiles that wrap. Stones, grass blades, leaves, needles and twigs are laid into a
  depth buffer one by one; rock is made of overlapping broken slabs with fractures, bubbles, mineral
  grain and lichen. Colour and roughness come from whatever lies on top, normals and occlusion are
  measured from the relief, so all channels agree. `UAVGroundTextureBaker` bakes them at 2048 px
  (2 mm per texel on a 4 m tile) into two BC7 texture arrays, about 320 MB of video memory. The arrays
  are made on each machine (`Content/AVRender/Textures` is not in git) and kept until `Ground::Version`
  changes. `--ground-size=1024` quarters the memory.
* **How they are drawn**: triplanar with sharp weights and explicit gradients, so most pixels sample
  one plane, unused layers are skipped by a branch, and ray tracing hit shaders compile. Two copies of
  each layer, one turned 45 degrees, trade places in patches so the tile never shows. A 7 x larger copy
  adds broad colour past 25 m. Within 11 m the relief has parallax (material parameter `Parallax`).
  Layers with `strata` show level bedding on cliffs.
* **Far field** (kilometres away, flight and orbit): the 1024 m texture space averages to one flat
  colour per layer, vegetation is no longer drawn and a vertex per 0.5-2 km turns layer edges into
  triangles. From 1.5 km to 13.5 km of pixel depth each layer fades to its `far_color_srgb` (canopy
  green over forest floor, olive over scrub dirt), planet-scale value noise on planet-relative
  metres (`MPC_AVSky.PlanetCentre`; 1.7, 6.1 and 23 km) varies brightness and dryness, and layer
  edges blend wider and meander with that noise.
* **Forests past their trees**: trees stop at 1.5 km (local packs) or 5 km (generated); from the air the
  packs reach up to three times farther (`AV.Vegetation.AirReach`). Layers with
  `canopy` in `av_terrain_layers.json` (forest floor, moss, half of mud) take their far colour already
  between 0.45 and 1.2 km, mottled at crown size, so a forest seen from the air has no edge there.
  There the ground also takes the shape of crowns (`AVNoise.Tops`: 47 m groves, each with its own
  kind of crown, 6.5 to 13 m wide): their
  normals give each a sunlit side, their gaps are dark. Each size fades before it is smaller than a
  pixel. It is shading only: a far ridge keeps a smooth outline, without treetops.
* **Ponds from far away**: a lake narrower than two voxels at the LOD being generated is not carved
  (node-sized pits drew black holes from orbit, some deep enough for the ocean cap to show through).
  AVPlanetGen keeps that ground flat 1 m under the lake level and blends material 29 Water (Ice when
  frozen) in by the lake's share of the cell (`SurfaceInfo::LakeCover`). Golden hashes are unchanged
  (they pin LOD 0 and 3, where no preset lake is sub-voxel).

### Water (AVRender `UAVWaterSubsystem`)

* **Ocean**: one sphere cap at sea level, centred under the camera. It is a polar grid whose
  rings grow geometrically from about 1 m under the eye out to past the horizon. Every vertex lies
  exactly on the sphere. The grid is rebuilt when the camera slides or the altitude changes by
  30%. Terrain above sea level hides the cap by depth, so coastlines come from the voxel mesh.
* **Lakes**: AVPlanetGen places lakes per archetype (`LakeDef`). There are candidate cells, and a
  site is accepted from altitude, slope and moisture. The water level is the lowest of 7
  macro-terrain samples minus 0.5 m, so the bank always holds the water. The bed is carved as a
  paraboloid with a smoothstep bank. Shore material and shore vegetation bands are included, and
  a lake freezes below the archetype's temperature. AVRender queries `GetLakes` on a worker and
  draws one cap per lake.
* **Materials**: `M_AVWater` uses Single Layer Water. It has six exactly periodic directional
  waves with deep-water dispersion and fades them out with distance. `M_AVIce` is used for
  frozen lakes.
* **Swimming and buoyancy**: these read `IAVPlanetSurface::QuerySurface` (bUnderwater,
  WaterSurfaceHeight), not collision.

### Vegetation (AVPlanetGen scatter → AVRender `UAVVegetationSubsystem`)

* **Placement** is pure and deterministic. There are two passes: 4 m cells for grass and flowers
  and 12 m cells for trees, shrubs and rocks. Each cell picks a biome entry by density. **Decisions
  are taken on a fixed LOD‑3 surface**, so a tree is in the same place whichever chunk LOD shows
  it. Only the height is taken from the LOD being drawn. Each instance belongs to exactly one
  chunk quad (edge-plane containment), so chunks never duplicate instances.
* **Streaming**: for every added chunk with LOD ≤ the coarsest type's MaxLod (grass 1, shrubs 2,
  rocks and cacti 4, trees 6), a worker scatters the chunk and keeps the instances inside the
  chunk's radial span. The game thread adopts at most `AV.Vegetation.InstancesPerFrame` instances
  per frame.
* **Clusters**: up to 4×4 neighbouring chunks of one LOD share one pooled HISM per mesh variant,
  and a cluster is rebuilt when one of its chunks changes. The first build had one component per
  chunk, which made 3,200 draws at the spawn; clusters cut component count by about 10×.
* **Distance thinning**: past each kind's full-density LOD (trees 3, rocks 2, shrubs 1, grass 0),
  every LOD step keeps `AV.Vegetation.Thinning` (0.35) of the instances. The draw is deterministic
  per instance, and survivors grow by up to 30% so canopy cover holds. The second Kanpeki build
  showed 1.58M placeholder instances at the spawn (26 ms GPU); thinning removes about 85% of the
  distant trees. Vegetation on chunks coarser than `AV.Vegetation.ShadowMaxLod` (4) casts no shadow.
* **Placeholders are Nanite**: `av_setup_environment.py` makes Nanite copies of the engine cone,
  sphere and cylinder in /Game/AVRender/Vegetation.
* **Coarse-chunk speed**: the sample caches never evict, so scatter walks 16×16-cell tiles with
  fresh caches. A 1 km chunk went from 4.2 s to 97 ms.
* **Generated plants and rocks** (`Pure/AVPlantMesh.h`, nothing third-party): 60 species under the
  archetypes' own names, one to four shapes each: trees grown trunk to leaf, conifers, palms, ferns,
  shrubs, grasses, flowers, fungi, a cactus, boulders, crystals. Leaves and needles are geometry, not
  cards. `av_setup_plants.py` bakes them through `UAVPlantBaker` into Nanite meshes under
  /Game/AVRender/Vegetation/Generated (not in git) and builds three materials: wood and leaf sway in
  the wind and bend underfoot, stone has no motion so its shadows stay cached. Bark is baked behind
  the terrain's slices in the ground texture arrays; boulders use the terrain's own surfaces, so they
  match the ground. Trunks collide as capsules, stones as one hull. A bound scan always wins, by name
  or by kind; `AV.Vegetation.Generated 0` goes back to placeholder shapes (read when a body's
  vegetation is resolved). Raise `Plants::Version` when a shape changes.
* **No popping**: a replaced chunk keeps its vegetation until that of every new chunk on the same ground
  (`Pure/AVChunkColumn.h`) is on screen, at most `AV.Vegetation.HoldSeconds`. `AV.Vegetation.Queue`
  logs the backlog and how many chunks within 100 m stand bare.
* **Mesh lookup**: the archetype entry's own mesh first, then `DA_AVVegetationLibrary` by type
  name, then by kind. If none of those exists, a tinted engine shape is used, so worlds are
  readable before any art is imported.
* **Collision**: only trees, rocks, cacti and crystals collide, and only on chunks at LOD ≤ 1.
* **Overlay** (`AV.Debug.Overlay`): the `veg` and `water` lines show instances, chunks, jobs and
  timings.

### Sky on a round planet (AVRender `UAVAtmosphereSubsystem`)

Unreal's sky set-up assumes a flat world with +Z up. Away from the pole, ExponentialHeightFog
turned the view into a blue wall, and the sun sat below the atmosphere's horizon, which made the
sky light and the ocean near-black. The subsystem fixes this as follows:
* It switches SkyAtmosphere to *planet centre at component*, keeps the component at the body
  centre, and sets the bottom radius to sea level. Scattering is scaled from the archetype
  atmosphere (`IAVPlanetSurface::GetAtmosphere`): density, scale height and sky tint. Airless
  bodies hide the atmosphere.
* It hides the height fog on bodies; aerial perspective replaces it.
* It flags the sun and sky light (real-time capture).

### Ray tracing

Hardware ray tracing sees displayed terrain chunks only (`AV.Voxel.RayTracing`). Staged and
pooled chunks, water and ground cover stay out of the ray tracing scene.

### Biomes added

TemperateHome gains Boreal Forest, Temperate Grassland, Wetland and Mediterranean Scrub on top of
its rainforest, temperate forest, savanna, desert, tundra and alpine biomes. It has lakes with
reeds, cattails and willows on the shore. DuneWorld gets oasis lakes with date palms. Every biome,
plant and lake rule stays as archetype data, never as code.

## Asset plan (photoreal vegetation and ground)

**Source: Quixel Megascans on Fab.** Epic announced on 2026‑11‑05 that the whole Megascans
library (23,000+ assets, including Megaplants) is free to download, with every listing free by
2026‑11‑12. Assets come under the Fab/Epic Standard License. Check the license text on the Fab
listings before shipping; we do not restate legal terms here.

1. In the editor, open Fab. Import these:
   * **Megaplants** (Nanite foliage): broadleaf trees (oak, beech), conifers (pine, spruce, fir),
     birch, willow, palms, ferns, grasses, reeds and cattails, shrubs, wildflowers.
   * **3D scans**: boulders (mossy, granite, sandstone, basalt).
2. Run `Tools/Editor/av_setup_environment.py`. It bakes the ground textures (a minute or two the
   first time) and builds the terrain, water, ice and placeholder materials.
   Then run `Tools/Editor/av_setup_plants.py`: it bakes the generated plants and rocks (several
   minutes the first time, one mesh at a time; run it again if it was interrupted).
3. Run `Tools/Editor/av_bind_vegetation.py`. It matches mesh names to the archetypes'
   vegetation names by keyword (`av_vegetation_keywords.json`) and writes `DA_AVVegetationLibrary`. It keeps
   any binding you edited by hand.

Fantasy types (Balloon Tree, Glowcap, Spore Puff, Crystal Cluster, Floating Grass) have no scanned
equivalent. They fall back to their kind's binding until custom meshes exist.

### Licensed packs stay machine-local

Paid or licensed packs (Fab, Marketplace) must never be committed: the repository is public.

* Put them under `Content/ThirdParty/` (gitignored). Import a pack where the launcher puts it, then
  move its folder there inside the editor (`EditorAssetLibrary.rename_directory`) so internal
  references follow.
* Bind them with `av_bind_vegetation.py --local --keywords <pack>.json`. This writes
  `/Game/AVLocal/DA_AVVegetationLibrary_Local` and the looks it needs, and only scans `/Game/ThirdParty`.
  `Content/AVLocal/` is gitignored and belongs to one copy of the game. Copies that share
  `Content/ThirdParty` through a link also share `/Game/ThirdParty/AVLocal`, but may run different code. So the script
  copies the shared library on its first run and never writes to it; a copy without its own uses the shared one.
  Only the types the keyword file lists are replaced, with no kind fallbacks unless it lists
  `"kinds"`. Keep the keyword file next to the pack, not in the repo. A type may set `scale`,
  `cull` (m) and `sink` (m).
* From a large pack whose materials don't fit (flat-world wind, virtual textures), take single meshes
  and textures with `av_extract_pack.py`, run inside the pack's own project. It copies them without
  their materials to one folder under `/Game/ThirdParty`. A `"look"` with a `"plant"` block in the keyword
  file then draws them with our shader: their textures, our wind along the planet's surface, light through the
  leaves, rain and snow. `tall` is the plant's height in metres, `clear` how
  much light its leaves let through (`albedo` and `through` in the look bring pale textures to a real leaf's mean
  colour, measured on the mesh) and `sway` how far the wind bends it (0 to 1, normally 1).
* `UAVRenderSettings::FindLocalVegetationLibrary` picks that asset. AVRender looks a type up
  by name in the local library, then by name in the shared one, then by kind in each. A missing
  asset or mesh falls through to the shared library and the placeholders, so CI and public clones
  behave as before. `AV.Vegetation.UseLocalLibrary 0` turns it off for A/B tests (read when a
  body's vegetation is resolved, so pass it with `-dpcvars`).
* A pack's own wind and snow parameter collections can follow the AetherVoxel weather. The
  keyword file's `"pack"` block fills `FAVPackParameters` (wind direction, strength and speed
  parameter names and scales, plus a snow amount driven by the local ground snow cover). The
  shared library never refers to a licensed collection.
* `av_check_pack_materials.py` lists every bound mesh with its materials and names the ones that will
  draw in the engine's grey checker in game: empty slots, or materials never flagged for instancing or
  Nanite (the editor flags them by itself, `-game` cannot). `--fix` sets the flags and saves.
* **Ground**: `Content/AVLocal/ground.json`, or else `Content/ThirdParty/AVLocal/ground.json`, names the pack textures that replace generated
  ground surfaces. `av_setup_environment.py` reads it and bakes them into the terrain's texture arrays,
  which are gitignored too. Surfaces it does not name, and textures that cannot be read, stay
  generated; `--no-scans` ignores the file. A changed file bakes again. `:R/G/B/A` picks a channel:

      {"layers": {"Sand": {"colour": "/Game/ThirdParty/Pack/T_Sand_BaseColor",
                           "normal": "/Game/ThirdParty/Pack/T_Sand_Normal",
                           "roughness": "/Game/ThirdParty/Pack/T_Sand_ORM:G",
                           "ao": "/Game/ThirdParty/Pack/T_Sand_ORM:R",
                           "size_m": 2.0, "tint": [1, 1, 1], "opengl_normal": false}}}

  `height` is optional: without it the relief is integrated from the normal map (`Pure/AVGroundScan.h`).
  `tone` brings the scan to a mean colour (linear), so that one scan can stand for several rocks. Only textures
  that tile are ground: one unwrapped for a model (black gaps, edges that do not meet) is refused with a warning,
  and the generated surface is used.
* The shared run (no `--local`) skips `/Game/ThirdParty`, so the committed library can never
  point at licensed content.
* Ray tracing: ground cover never enters the ray-tracing scene (hardware Lumen); shadow casters
  do. `AV.Vegetation.RayTracing` 0 / 1 / 2 (default) = none / shadow casters out to
  `AV.Vegetation.ShadowMaxLod` / every shadow caster. On the test PC with a dense licensed forest,
  1 with ShadowMaxLod 2 cut ray tracing instances from 15.9k to 8.7k without changing the frame
  time; the render thread there is bound by InitViews (about 14 ms).

## Rendering config

`r.AllowStaticLighting=False`: lighting is fully dynamic (Lumen, a moving sun, streamed
terrain), so there are no lightmaps and no "lighting needs to be rebuilt" warning. The atmosphere
subsystem also makes the sun and sky light movable.

`Config/DefaultEngine.ini` turns on hardware ray tracing for Lumen. Procedural mesh sections have
no mesh distance field, so software Lumen would only see the terrain in screen space. Ray tracing
needs DX12 with SM6 and an editor restart. GPUs without ray tracing fall back to software Lumen.

## Deferred, with reasons

* **Rivers** need a drainage solve: flow accumulation over a global height field, then carved
  channels that agree across chunks and LODs. That is a planet-scale precompute, not a per-sample
  pure function, so it gets its own work item (a cached flow graph per body, sampled like lakes).
* **Wind and foliage interaction** (pivot painter / Nanite WPO), and **planet-scale distant
  vegetation**: forests seen from orbit should be a terrain-material tint first.
* **Planetgen SIMD** (about 4 ms per 33³ column block on TemperateHome; noise and caves dominate).
  Profiling shows the game-thread upload, not the workers, is the current frame-time limit.

## Console variables

| CVar | Default | Meaning |
|---|---|---|
| `AV.Water.Enable` / `AV.Water.Lakes` | 1 / 1 | ocean and lakes |
| `AV.Water.LakeSearchKm` | 12 | lake search radius on the ground (grows with altitude) |
| `AV.Vegetation.Enable` | 1 | vegetation streaming |
| `AV.Vegetation.MaxJobs` | 8 | scatter jobs in flight when a new place fills; half of them on a walk |
| `AV.Vegetation.SettleMs` | 150 | a cluster is rebuilt once its chunks stopped changing for this long |
| `AV.Vegetation.InstancesPerFrame` | 40000 | adoption budget |
| `AV.Vegetation.CullScale` | 1.0 | scales every cull distance |
| `AV.Vegetation.CollisionMaxLod` | 1 | coarsest chunk LOD with vegetation collision |
| `AV.Vegetation.HoldSeconds` | 30 | longest no-pop handover |
| `AV.Vegetation.Thinning` | 0.35 | share kept per LOD step past full density |
| `AV.Vegetation.ShadowMaxLod` | 4 | coarsest chunk LOD whose vegetation casts shadows |
| `AV.Vegetation.ShadowCache` | 2 | 0 engine default (swaying foliage re-renders its cached shadow pages every frame), 1 rigid everywhere (shadows stop swaying), 2 rigid outside a ring round the camera |
| `AV.Vegetation.ShadowSwayDistance` | 25 | ring radius (m) for ShadowCache 2; components re-test after 2 m of movement, with 10 m of hysteresis |
| `AV.Vegetation.ShadowSwayTreeDistance` | -1 | the same radius for trees alone; 0 = tree shadows stand still, below 0 = as `ShadowSwayDistance` |
| `AV.Vegetation.ClusterChunksLod0` | -1 | chunks per cluster side at LOD 0 only (-1 = ClusterChunks); smaller lets the sway ring freeze more of the near forest |
| `AV.Vegetation.TreeFullDensityLod` | 3 | finest LOD at which trees thin nothing; changing it re-scatters |
| `AV.Vegetation.Report` | command | per mesh slot: kind, Nanite, instances, components, shadow, cull, Auto (swaying-shadow) components and instances; per LOD ("AV veg ring"): Auto share, mean component width, farthest Auto box |
| `AV.Voxel.GameThreadBudgetMs` | 1.0 | upload time slice (the total including the swap stays near 1.5 ms) |
| `AV.Atmosphere.Enable` | 1 | planet-centred SkyAtmosphere, hide flat height fog |
| `AV.Atmosphere.KeepHeightFog` | 0 | keep ExponentialHeightFog on bodies |
| `AV.Voxel.RayTracing` | 1 | displayed terrain visible to hardware ray tracing |
| `AV.Player.SpawnAtRecommended` | 1 | spawn at the body's recommended site, not the pole |

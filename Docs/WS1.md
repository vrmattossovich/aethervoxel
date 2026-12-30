# WS1 Voxel engine (`AVVoxel`)

Streams the active body's terrain as smooth SDF voxels on a cube-sphere octree: 32³ chunks,
≤ 0.5 m voxels at LOD 0, crack-free seams between LODs and across cube faces, an edit log for
digging and building, and a game-thread budget of 1.5 ms per frame.

## Layers

| Layer | Files | Unreal? |
| --- | --- | --- |
| Lattice: cube-sphere geometry, chunk keys, face folds | `Public/Pure/AVVoxelLattice.h` | no |
| Field: quantised samples, RLE grid codec, density callback | `Public/Pure/AVVoxelField.h` | no |
| Octree: LOD selection, 2:1 balance, neighbour rings | `Public/Pure/AVVoxelOctree.h` | no |
| Mesher: Surface Nets with adaptive seams | `Public/Pure/AVSurfaceNets.h` | no |
| Edits: op log, bucket index, persistence | `Public/Pure/AVVoxelEdits.h` | no |
| Clusters and palette groups (draw merging) | `Public/Pure/AVTerrainClusters.h` | no |
| Heightfield shell: patch builder and quadtree | `Public/Pure/AVHeightShell.h` | no |
| Streaming director, mode switch, overlay, save/load | `AVVoxelWorldSubsystem` | yes |
| Commit pipeline: merge, staged upload, collision wait, swap | `Private/AVTerrainLayer.*` | yes |
| Terrain component + scene proxy (draw, ray tracing, collision) | `AVTerrainMeshComponent` | yes |
| Free-flying focus pawn for testing | `AVVoxelDebugPawn` | yes |

The pure layer has no Unreal includes and is tested in CI (`Plugins/AVVoxel/Tests`).

## Lattice

`World(face, a, b, c) = normalize(N + tan θa U + tan θb V) · r(c)`, equal-angle cube map, faces
0 +X, 1 −X, 2 +Y, 3 −Y, 4 +Z, 5 −Z with U × V = N. LOD 0 voxel = the largest size ≤ 0.5 m for which a
face edge is a whole number of root nodes (500 km: 3 × 3 roots of 262 km per face, 0.4993 m voxels;
any radius works, including the 2,400 km gas giant). Radial voxels equal tangential ones at the mean
radius. The mean radius sits two thirds into a root (binary 0.1010…), so at every LOD it lies a third
of the way into a chunk and a thin shell needs one layer of chunks, not two. The streamed shell comes
from `IAVDensitySource::GetRadiusBounds`, widened by edits.

## Seams without cracks or skirts

Transvoxel's transition tables belong to Marching Cubes and don't fit a dual mesher. Seams use the
adaptive dual-contouring rule instead (Ju et al. 2002):

1. A polygon is generated only around a *minimal* edge, an edge of the finest leaf touching it.
2. The polygon joins the cells around that edge: four same-LOD cells, two fine + one or two coarse
   (2:1 seam), or three along a cube-corner edge.
3. *Field matching*: a lattice point touched by a coarser leaf takes its value from the coarser
   lattice, so a fine edge on a coarse face changes sign only where the coarse face does.
4. One owner per boundary edge: the smallest chunk key among same-LOD chunks around it.
5. Values and vertices are computed from true face coordinates in a chart-independent order, so
   two chunks that need the same cell vertex produce the same bits.

The tests mesh whole planets chunk by chunk (uniform LOD, mixed LOD, rough terrain, edits at cube
corners, six randomised configurations), weld by exact position, and require every directed edge
to have exactly one reverse twin: closed, consistently oriented, no degenerate triangles, Euler
characteristic 2 on smooth spheres.

## Streaming

Per frame on the game thread: drain finished jobs, adopt a finished selection, launch mesh jobs
(highest error first), and when the whole target is meshed, commit it through a terrain layer:
changed clusters merge on workers, upload into hidden pooled components (time-sliced), wait for
near-ground collision, then the whole new leaf set swaps in one frame. The visible terrain is always
one complete, watertight leaf set.

Selection runs on a worker every 0.1 s. Screen-space error = voxel size × pixels per radian /
distance from the focus' look-ahead capsule; split above `PixelError × 1.25`, merge below
`PixelError × 0.75`. Each selection may ask for at most `MaxNewChunks` new chunks, so every target is
reached quickly and refinement converges over a few updates. A GPU-budget governor raises the pixel
error when visible meshes exceed `GpuBudgetMB`.

Game-thread work only runs when its inputs changed. Job scheduling walks the whole target only after
a new selection, an edit or a cache eviction, and remembers the unmeshed leaves; a finished mesh or a
freed job slot then only revisits those (Kanpeki: the full walk cost 0.75-0.95 ms near the ground);
the commit check runs after the same events or a finished swap. Clustering, signatures and the chunk
diff for a commit run on a worker (the layer's "planning" phase), and the selection worker shares the
committed tree instead of getting a copy. The overlay's "voxel GT ms" line splits the cost by section
(foci, drain, select, schedule, commit check, layers = upload/swap, evict).

`AV.Voxel.Restream` re-meshes in place: the terrain on screen and its collision stay until the
re-meshed set swaps in. The previous leaf set seeds the first selection at no budget cost, so the
first commit is the same detail, rebuilt with the current settings (renderer, static draw path,
cluster levels, collision LOD). Before, it released every batch at once and the player fell through
the world (Kanpeki, to -1,960 m).

Foci: every `IAVStreamingFocus` in the registry; with none, the player camera. Handoffs drop the old
body. Rebasing needs nothing: chunks are actors' components and move with `ApplyWorldOffset`.

## Rendering: merged batches

PR 4's profile on Kanpeki showed ~1,150 terrain chunks, each its own primitive, drawn in the base
pass and again in every shadow cascade. Draw count, not triangles, was the cost. Chunks are now
merged into batches:

- **Clusters.** A chunk's cluster is its ancestor `AV.Voxel.ClusterLevels` levels up (default 1, so
  up to 2 × 2 × 2 same-LOD chunks), kept separate per LOD. Measured at spawn on Kanpeki (one
  ProfileGPU frame each): levels 1 = 12.2 ms GPU, 2 = 18.7 ms, 3 = 20.2 ms. Bigger batches have
  loose bounds, so shadow depths (2.9 → 3.5 → 7.1 ms) and Lumen pay for more of them. A cluster is
  rebuilt only when one of its own chunks changes (its (chunk, mesh version) signature differs).
- **Palette groups.** The terrain material reads one 8-slot palette per primitive (custom primitive
  data 0–7). A cluster's chunks are packed first-fit into groups whose palette union fits in 8 slots
  and their vertex weights are remapped. Nearly every cluster is one group.
- **Merging runs on workers.** The game thread only hands a shared pointer to a pooled component.
- **`UAVTerrainMeshComponent`** draws one batch with its own scene proxy (`FLocalVertexFactory`,
  32 bytes per vertex, buffers filled in a render command, no game-thread vertex copy). Hardware ray
  tracing gets one BLAS per batch, built once, as a dynamic instance (the route ProcMesh uses),
  only while the batch is displayed (`AV.Voxel.RayTracing`). Collision is complex-as-simple,
  cooked asynchronously from the same batch for LOD ≤ `AV.Voxel.CollisionMaxLod`, and the swap
  waits for it (at most `AV.Voxel.CollisionWaitMs`) so the ground never vanishes under the player.
- **Bounds are symmetric** around the component location. The material's Object Position is the
  bounds centre, so texture coordinates now line up exactly across batch borders. (With ProcMesh
  the bounds centre was the vertex box centre, not the chunk origin; the fallback path adds two
  unreferenced vertices to fix the same thing.)

`AV.Voxel.Renderer 0` switches to clustered ProceduralMeshComponents (same merging, GT copies);
`AV.Voxel.ClusterLevels 0` gives one draw per chunk again. If the proxy ever fails to compile on a
new engine version, set `AV_VOXEL_WITH_PROXY=0` in `AVVoxel.Build.cs` (`AV_VOXEL_PROXY_RAYTRACING=0`
keeps the proxy without ray tracing). `AV.Voxel.StaticDrawPath 1` tries static relevance (cached
mesh draw commands); measure it against the default dynamic path.

## Frustum priority

The camera's view cone (half the frustum diagonal plus `AV.Voxel.ViewConeMarginDeg`, default 20°)
is attached to foci within 200 m of the camera. A node whose bounding sphere lies fully outside the
cone counts with its screen-space error × `AV.Voxel.OffscreenDetail` (default 0.5). Off-screen
terrain refines later and less; mesh jobs run in-view first because they are ordered by error. On
the 500 km planet 2 m above the ground this cuts the leaf set from 2,652 to 1,605 (CI test). The
chunk under the player stays at LOD 0 (the focus is inside its bounds). 1 turns it off.

## Heightfield shell (high altitude and orbit)

Above `AV.Voxel.ShellAltitude` × mean radius (default 0.08, at least `AV.Voxel.ShellMinAltitudeKm`
= 8 km; 40 km on the 500 km planet) the terrain is drawn as a heightfield instead of voxels: no
radial chunk layers, and at orbital speeds a patch quadtree keeps up where the octree couldn't.

- A patch is a voxel `ChunkKey` with Z = 0: it covers the chunk column (face, lod, x, y) with
  32 × 32 cells. All grid points are integer lattice points, so neighbouring patches (across cube
  faces too) share bit-identical vertices; CI welds a whole planet's shell closed.
- Height per grid direction: one batched `SampleColumns` call over `AV.Voxel.ShellRadialSteps`
  radii (40) from the generator's max to min radius, the outermost air→solid crossing interpolated,
  then one Newton step on the SDF. 0.7 ms per patch with the stub density.
- Cracks between LODs are covered by skirts (6 voxels deep). Selection is screen-space error with
  hysteresis, finest LOD `AV.Voxel.ShellMinLod` (6), at most `AV.Voxel.ShellMaxPatches` (1,500).
  60 km above the 500 km planet: ~700 patches, LOD 9 under the camera.
- Handoff: the shell streams in the background from 0.6 × the handoff altitude. Going up, it
  replaces the voxel terrain in one frame at 1.15 ×, once ready. Going down, voxels restream below
  1 × and the shell hides in the frame their first leaf set swaps in. Below 0.4 × its GPU memory
  is released. Shell patches are not published as terrain chunks (no vegetation up there).

## Edit baking

Edits stay a log: the terrain is still a pure function of (seed, op log). But a mesh job used to
replay every op touching its chunk on every re-mesh. Once a job would replay `AV.Voxel.BakeOps`
ops (16) beyond its chunk's last bake, it stores the chunk's own-grid values with those ops applied
(exact float RLE, `AV.Voxel.BakeCacheMB`), and later jobs replay only newer ops. `ApplyEdit` works
on the float field value in sequence order, so stopping after op S, storing the float and
continuing gives the same bits: baked and unbaked chunks still share bit-identical seam vertices
(CI meshes half the chunks from bakes and welds the result closed). Bakes are a cache, dropped when
the log changes other than by appending (out-of-order replication, `AV.Voxel.Load`).

## Edits and persistence

An edit is a sphere or oriented-box brush (dig, build, paint, smooth blend) with a sequence number.
Edits are never baked into generated data: every value is the base field with the ops applied in
order, so every LOD shows a crater, and the terrain is a pure function of (seed, op log), which a
server can replicate. The log is saved to `Saved/AetherVoxel/Deltas/<Body>.avdelta`, grouped by
(face, octree path) of each op's home bucket. 96 bytes per op.

## Settling after arrival, and the shore (Kanpeki PR 28 round 13)

At a beach after a teleport, the sea past the sand looked near-black for ~20 s and a dry sand
strip lay over what were really 1 m shallows. Two causes:

1. **Convergence speed.** Each selection may ask for only `AV.Voxel.MaxNewChunks` (48) new
   chunks, and a selection is adopted once per commit. A split costs up to 8, so each commit
   refined only ~6 nodes; the far field needed ~100 commits (20-70 s). Between two commits the
   upload layer was briefly free, so the overlay said `idle` although the target was not reached.
   - **Settling burst:** when the adopted selection ran out of budget, something is displayed and
     the focus is slower than `AV.Voxel.BurstMaxSpeed` (100 m/s), the budget doubles per commit up
     to `AV.Voxel.MaxNewChunksBurst` (768). The first commit after spawn or a teleport stays at 48,
     so the ground still shows in ~5 s. A teleport (focus moving `AV.Voxel.JumpMetres` (150 m) more than its
     velocity explains in one frame) resets the budget. Fast flight keeps the old small commits.
   - **Stale selections dropped:** a selection started before the last swap is discarded and rerun
     (it only re-asked for the leaves that had just gone on screen: one wasted round per step).
   - **Shore priority:** nodes whose radial range contains sea level are ordered as if their error
     were `AV.Voxel.ShorePriority` (2) times larger. Order only: the settled leaf set is unchanged
     (pure test "Shore priority").
   - **Honest state:** the overlay shows `layer <phase>, settled` or `converging N s (budget B, last
     asked K, limited)`. `IsStreamingSettled()` exposes it. One log line per arrival / teleport /
     restream: `AVVoxel: settled X s after <why> (N commits, M chunks, peak budget B, ...)`.
   - **Round 2 (Kanpeki: 30 commits, ~2.5 s each, 6.9 ms schedule GT mid-burst):** the job
     scheduler stops walking the pending list at the first leaf without a free slot (it walked
     all ~11k every frame); selections started during a commit run against the committing tree,
     so they are valid at the swap instead of being rerun; Balance/BuildRing try the neighbour's
     LOD +-1 first and Bounds needs 10 tan() instead of 100 (pure bench, 107k leaves: select
     1061 -> 416 ms, rings 1095 -> 459 ms, same leaves and rings bit for bit); the overlay's LOD
     histogram is built per swap, not per frame. `AV.Voxel.LogCommits` logs select / meshing /
     layer ms per commit until settled.
   - **Round 3 (Kanpeki: 59 s between the first two commits, 13k leaves pending at the beach):**
     a new selection was adopted whenever the upload layer was free, i.e. also while the target
     was still meshing. Each replacement re-rang its neighbours and moved the goal, so pending
     never reached zero. Now one target at a time: the next selection starts when the target
     is committing (against the committing tree) or shown, after a teleport, or once a target
     has been meshing for `AV.Voxel.RetargetSeconds` (3 s). Teleport detection uses the slower
     of this and last frame's focus speed (a focus that derives velocity from displacement
     reported the 322 m beach move as speed). A settled view that needs new chunks again starts
     a "movement" epoch; its commits and settle line are logged only past 3 s.
2. **Coarse vertices above the sea.** Surface Nets averages a cell's crossings; over a concave
   beach (flat bed, then rising land), and with the generator's smoother coarse field, a coarse
   vertex sits up to a voxel above the true ground. **Shore clamp** (`AV.Voxel.ShoreBandVoxels` 1,
   `AV.Voxel.ShoreMinOffset` 0.3 m): a vertex within one voxel (of its cell's LOD) of sea level is
   checked against the LOD 0 field at sea level straight below/above it and moved to the true side
   of the sea surface, by at most the band. Pure function of the cell, so seams stay bit-identical
   (pure tests: closed uniform and mixed LOD planets, with a pit dug at the waterline). Cells an
   edit can reach and slopes steeper than 60 degrees are left alone. Overlay line `voxel shore:`.

## Budgets (measured)

| Item | Target | Now |
| --- | --- | --- |
| Worker sample + mesh, LOD 0 chunk, WS0 stub density | < 2 ms | 1.1 ms (g++ -O2, cloud container) |
| Mesh only (cached grid) | | 0.6 ms |
| Leaves around a focus 2 m above the 500 km planet, PixelError 4 | | ~2,600 |
| Game thread | < 1.5 ms | 1.31 ms on Kanpeki with per-chunk ProcMesh (PR 4); this PR moves vertex copies off it, to be measured |
| Terrain draws per pass | | ~1,100 per-chunk primitives (PR 4); now one per cluster and palette group, to be measured |
| Shell patch, stub density | < 2 ms | 0.7 ms (g++ -O2, cloud container) |

WS2's generator costs 1.8–4.8 ms per LOD 0 chunk through the agreed `SampleColumns` call, which puts
the real home planet above the 2 ms worker target until its SIMD work lands. Sample grids are cached
(RLE), so re-meshing after an edit or neighbour change doesn't resample.

### Spreading the swap frame (`AV.Voxel.PrebuildGpu`)

The layer stages a target's batches hidden, time-sliced over many frames, then shows the whole
target in one frame (atomic: no cracks, no overlaps). Before, each batch's GPU work (vertex fill,
buffer creation, BLAS build) ran when its proxy was created, which is in that one frame. Kanpeki
spawn: 25 fps (render thread 38 ms) at the last big commit. Now `UAVTerrainMeshComponent::SetBatch`
on a hidden component queues that work at once, as a render command for an `FAVTerrainGpu` that the
component owns, and the proxy adopts it when the swap shows the component. Showing a target still
happens in one frame, so seams are unchanged; only the primitive adds remain in it. An unused
prebuilt (batch replaced, component pooled or destroyed) is released on the render thread, queued
after its build. `AV.Voxel.PrebuildGpu 0` restores the old path for A/B. Each logged commit is
followed by `AVVoxel: commit N swap: worst frame X ms over the next 4`.

## Console

`AV.Voxel.Enable`, `AV.Voxel.PixelError`, `AV.Voxel.Hysteresis`, `AV.Voxel.MaxNewChunks`,
`AV.Voxel.MaxJobs`, `AV.Voxel.CalmJobs`, `AV.Voxel.SkipEmpty`, `AV.Voxel.GameThreadBudgetMs`, `AV.Voxel.CollisionMaxLod`, `AV.Voxel.MeshCacheMB`,
`AV.Voxel.SampleCacheMB`, `AV.Voxel.GpuBudgetMB`, `AV.Voxel.Freeze`, `AV.Voxel.FlipWinding`,
`AV.Voxel.Material`, `AV.Voxel.RayTracing`; rendering `AV.Voxel.Renderer`, `AV.Voxel.ClusterLevels`,
`AV.Voxel.StaticDrawPath`, `AV.Voxel.ShadowMaxLod`, `AV.Voxel.CollisionWaitMs`; frustum
`AV.Voxel.OffscreenDetail`, `AV.Voxel.ViewConeMarginDeg`; baking `AV.Voxel.BakeOps`,
`AV.Voxel.BakeCacheMB`; shell `AV.Voxel.Shell`, `AV.Voxel.ShellAltitude`,
`AV.Voxel.ShellMinAltitudeKm`, `AV.Voxel.ShellMinLod`, `AV.Voxel.ShellMaxPatches`,
`AV.Voxel.ShellRadialSteps`, `AV.Voxel.ShellCacheMB`; commands `AV.Voxel.Dig|Build|Paint [radius] [material]`, `AV.Voxel.Save`,
`AV.Voxel.Load`, `AV.Voxel.Restream`. Overlay lines with `AV.Debug.Overlay 1` (mode, altitude, batches, merged/kept clusters, collision
timeouts, bakes, shell); `stat AetherVoxel` (includes "Terrain batches (draws per pass)").

## Try it (editor)

1. Build, then run `Automation RunTests AetherVoxel.Voxel` (and `AetherVoxel.Core`).
2. In the Sandbox map set the GameMode's Default Pawn to `AVVoxelDebugPawn`, play, `AV.Debug.Overlay 1`.
3. Fly: speed scales with altitude (10 m/s near the ground, up to 20 km/s). Watch chunk counts and
   LOD histogram in the overlay. `AV.Voxel.Dig 5` digs where you look; `AV.Voxel.Save` keeps it.

## Still to do

- Distant bodies as impostors (the moon seen from the home planet), with WS3.
- Per-batch distance fields if Lumen ever runs without hardware ray tracing.
- Geomorphing between shell LODs (skirts hide cracks, but LOD pops are visible up close).

## Smoothness while moving

A commit in flight replaces about 1,000 of 30,000 chunks every 2 to 3 seconds. Each part of it once ran in
a single frame (test PC, climb): packing vertex streams on the render thread 40-85 ms, the swap 8-28 ms, the
commit check 18 ms, the walk over the target 8-23 ms, plants 7-17 ms. Now:

| Part | Where it runs |
|---|---|
| Vertex and index packing | the worker that merges the batch (`FAVTerrainBatch::FillGpu`) |
| Merging clusters | `AV.Voxel.MergeTasks` (4) at a time, on threads of their own |
| Collision of new and replaced terrain | `AV.Voxel.CollisionSwapMs` (2) ms per frame after the swap, nearest first |
| GPU buffers and ray tracing structures | render thread, at most `AV.Voxel.UploadMBPerFrame` (8) MB per frame |
| Clearing replaced batches | within about 40 frames after the collision has changed hands, never more than 2,048 clusters waiting, memory freed on a worker |
| Target walk, commit check | 2,048 and 4,096 leaves per frame; no check when nothing changed during a commit |
| Plants of new terrain | `AV.Vegetation.FrameMs` (2) ms per frame; unchanged components are left alone |
| Bodies of trees and rocks | four at a time, 3 ms per frame within 40 m of the player, 0.5 ms beyond |
| Solid trees and rocks | bodies in separate hidden components within `AV.Vegetation.CollisionDistance` (120) m of the player and of where they will be in 1.5 s; anything within 40 m may take 3 ms of a frame |

The two rows about merging and collision come from a 10-minute walk (Kanpeki, 80 frames over 50 ms). Hundreds of merge
tasks at once kept the workers from the render thread's own tasks for one frame of 45 to 65 ms. Showing a commit took
up to 60 ms, and only where it has solid terrain: under 1 ms high in the air with as many clusters. New ground becomes
solid before old ground stops being so; for up to about a second both are. A craft 50 m or more above the ground used to
skip this pacing (it counted as an arrival) and paid for all pieces in the swap frame, 22 to 57 ms: now only an arrival
with no solid terrain at all does, and otherwise the pieces within 150 m come first and the rest are paced.

Merges run on their own threads. The first version ran them as four tasks on the shared workers and took 2.5 to 3 GB
more memory within two minutes: the allocator most likely keeps freed memory with the thread that asked for it, so every
worker that ever merged held on to a quarter of a commit.

### Chunks without a surface cost nothing

The octree keeps every chunk between the planet's lowest and highest ground. With the home planet's map that is 21 km, so
nine chunks in ten hold no surface: they lie in the rock or in the air above it. Each was sampled in full (35^3 values)
before the mesher saw that, and again whenever a neighbour changed its LOD. A walk kept about 17 cores busy with it, and
the render and game threads ran at two thirds of their speed (Kanpeki, 2026-12-29).

Now a job first asks where the ground of its column lies (`DensityFunction::ColumnBounds`, one ground evaluation per
column, shared by the whole stack in `ColumnBoundsCache`). At depths that tunnels reach it looks at the tunnel lattice
(`NoTunnel`), and what a full pass found is remembered. A chunk is left out only when the full pass would have found
nothing, so every mesh is the same bit for bit; chunks with edits always take the full path. Walk of 60 s near the
start, replayed offline: 2,808 to 497 s of worker time (sampled ground patches, no grid cache). Settling after a start: half the work.
`AV.Voxel.SkipEmpty` 0 = as before.

### Fine terrain behind the player goes again

A selection spends its budget of new chunks on the largest errors first, so splits always came before merges. A player
who kept walking used up the budget with splits, and all the fine terrain behind them stayed: 128,000 chunks after ten
minutes and 200 more with every commit. Merges that found no budget now get up to an eighth of the next one
(`SelectionSettings::MergeReserve`, test "a 1.6 km walk on a tight budget keeps its size"). Every swap line in the log
says how many merges wait, how many replaced clusters the swap found still uncleared, and how many components rest.

A tree whose mesh has no collision shape gets an upright cylinder at its trunk, measured from the mesh
(`Pure/AVTrunk.h`); a rock without one is solid by its triangles. The log names each mesh and which it got.

Terrain of LOD 4 and coarser beyond `AV.Voxel.RayTracingRange` (1,500) m gets no ray tracing geometry: rays end
long before it. The geometry pool levels off near 1,250 MB with old and new terrain side by side during a commit,
and once reached 1,396 of 1,536 MB. `AV.Voxel.CompactRayTracing` (1) builds terrain geometry for
fast tracing, which is what lets the engine compact it afterwards; fast builds are never compacted.

### No false motion vectors

The renderer takes a component that is somewhere else than when it was last drawn for one that moved, and
remembers the old place for a while after it was hidden. Anything that follows the camera or comes out of a pool
then gets motion vectors metres long for a frame, which temporal upsampling and motion blur show as a smear:

- a pooled terrain or near ground component rests 9 s before it is used again;
- the ocean component stays put while its grid follows the camera inside it, and is replaced every 4 km;
- a pooled plant component rests 120 frames before it is used again.

### No ground missing for a frame

A primitive must not opt out of the velocity pass (`bVelocityRelevance = false`) to avoid motion vectors. The depth
pass leaves out what it expects that pass to draw: materials that move vertices, and components that stand somewhere
else than when last drawn. Terrain did opt out for a while (d4eb61a): the near ground never showed, re-used terrain
pieces were missing for their first frame, and the sea below was seen instead.

As a second safeguard nothing is hidden before its replacement has surely been drawn: replaced terrain, near ground
patches and the terrain/shell change stay visible for `AV.Voxel.SwapOverlapFrames` (3) frames together with the new
ones. `Log LogAetherVoxel Verbose` names both frames of every swap.

The renderer also keeps an occlusion result per component for 8 s (`PrimitiveProbablyVisibleTime`), hidden or not, so
pooled terrain, near ground and non-Nanite plant components rest 9 s before they are used again
(`Render/AVRestingPool.h`), and lakes always get a new one.

The near ground also changes in the same frame as the terrain under it: a commit that is ready waits, at most
0.3 s, until the fine patch for its new batches is there.

The log warns "flicker risk" when, within 60 frames, terrain was on screen before its buffers existed or was
left out of the ray tracing scene because its geometry had been evicted. Both last too short for a screenshot.

The commit log line gives the worst frame while staging as well as after the swap. Measure while moving
(`csvprofile start` / `stop`) and count frames over 33 and 50 ms; standing at spawn shows none of this.

New ground must also arrive in time. A target is shown only when all of it is meshed, and it used to be replaced by one
at least as large after 3 seconds; on a busy PC a walker got no new ground for 80 seconds, came to the end of what
carries them and sank in. `AVStreamBudget.h`: a target stays until the player is 48 m from where it was chosen, the one
that replaces an unfinished target asks for half of what this PC meshes in that time, and while the player moves no
target asks for more. The test `WalkOnSlowPc` walks on such a PC: ground every 2.2 s, before 42 s. `AV.Debug.Overlay 1` shows
"targets given up".

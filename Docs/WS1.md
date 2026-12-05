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
| Streaming director, components, collision, overlay, save/load | `AVVoxelWorldSubsystem` | yes |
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
(nearest first), upload changed chunks into hidden pooled components (time-sliced), then swap the
whole new leaf set in one frame. The visible terrain is always one complete, watertight leaf set.

Selection runs on a worker every 0.1 s. Screen-space error = voxel size × pixels per radian /
distance from the focus' look-ahead capsule; split above `PixelError × 1.25`, merge below
`PixelError × 0.75`. Each selection may ask for at most `MaxNewChunks` new chunks, so every target is
reached quickly and refinement converges over a few updates. A GPU-budget governor raises the pixel
error when visible meshes exceed `GpuBudgetMB`.

Foci: every `IAVStreamingFocus` in the registry; with none, the player camera. Handoffs drop the old
body. Rebasing needs nothing: chunks are actors' components and move with `ApplyWorldOffset`.

## Edits and persistence

An edit is a sphere or oriented-box brush (dig, build, paint, smooth blend) with a sequence number.
Edits are never baked into generated data: every value is the base field with the ops applied in
order, so every LOD shows a crater, and the terrain is a pure function of (seed, op log), which a
server can replicate. The log is saved to `Saved/AetherVoxel/Deltas/<Body>.avdelta`, grouped by
(face, octree path) of each op's home bucket. 96 bytes per op.

## Budgets (measured)

| Item | Target | Now |
| --- | --- | --- |
| Worker sample + mesh, LOD 0 chunk, WS0 stub density | < 2 ms | 1.1 ms (g++ -O2, cloud container) |
| Mesh only (cached grid) | | 0.6 ms |
| Leaves around a focus 2 m above the 500 km planet, PixelError 4 | | ~2,600 |
| Game thread | < 1.5 ms | time-sliced to `AV.Voxel.GameThreadBudgetMs` (unmeasured in editor) |

WS2's generator costs 1.8–4.8 ms per LOD 0 chunk through the agreed `SampleColumns` call, which puts
the real home planet above the 2 ms worker target until its SIMD work lands. Sample grids are cached
(RLE), so re-meshing after an edit or neighbour change doesn't resample.

## Console

`AV.Voxel.Enable`, `AV.Voxel.PixelError`, `AV.Voxel.Hysteresis`, `AV.Voxel.MaxNewChunks`,
`AV.Voxel.MaxJobs`, `AV.Voxel.GameThreadBudgetMs`, `AV.Voxel.CollisionMaxLod`, `AV.Voxel.MeshCacheMB`,
`AV.Voxel.SampleCacheMB`, `AV.Voxel.GpuBudgetMB`, `AV.Voxel.Freeze`, `AV.Voxel.FlipWinding`,
`AV.Voxel.Material`; commands `AV.Voxel.Dig|Build|Paint [radius] [material]`, `AV.Voxel.Save`,
`AV.Voxel.Load`, `AV.Voxel.Restream`. Overlay lines with `AV.Debug.Overlay 1`; `stat AetherVoxel`.

## Try it (editor)

1. Build, then run `Automation RunTests AetherVoxel.Voxel` (and `AetherVoxel.Core`).
2. In the Sandbox map set the GameMode's Default Pawn to `AVVoxelDebugPawn`, play, `AV.Debug.Overlay 1`.
3. Fly: speed scales with altitude (10 m/s near the ground, up to 20 km/s). Watch chunk counts and
   LOD histogram in the overlay. `AV.Voxel.Dig 5` digs where you look; `AV.Voxel.Save` keeps it.

## Not in this PR

- Heightfield shell above the handoff altitude, and distant bodies as impostors (the moon from the
  home planet): next WS1 deliverable, with WS3.
- Custom scene proxy to replace `ProceduralMeshComponent` (one draw call per chunk, fat CPU-side
  vertices). Fine for the first deliverable, the first thing to profile in editor.
- Frustum-aware priority (all directions currently stream equally).
- Baking edit-dense chunks once their op count makes sampling slow.

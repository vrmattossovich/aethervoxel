# Near ground

The ground within about 8 m of the player is real geometry, not a texture with painted relief.

## How it works

1. `FAVNearGround` (AVVoxel) takes the LOD 0 terrain batches around the player and refines them on a
   worker thread (`Pure/AVGroundTessellation.h`): edges are split until they are about 4 cm long at the
   feet, growing by 2.2 cm per metre. An edge is split by its own length and position only, so
   neighbouring triangles always agree and no cracks open. Phong smoothing rounds the coarse facets.
2. The result is drawn with `M_AVTerrainNear`: the terrain material plus a vertex offset that sinks the
   surface into the depth stored in the trail cascades (`Docs/Trails.md`), raises the berms around
   prints and lifts baked stones. The offset fades to nothing at 8 m; the patch ends at 10 m.
3. In the frame a patch appears, the coarse batches stop drawing the triangles it replaces
   (`UAVTerrainMeshComponent::SetDrawnTriangles`). A patch is uploaded hidden one frame earlier.
4. It is rebuilt after every metre walked, ahead of the player, and rests above 20 m/s.

Walking: `AV::Player::WalkOn` lowers the eye and slows the stride by the depth of the loose layer. Deep
snow leaves about 60 % of the speed, mud 65 %, sand 85 %; ground already trodden is easier.

Loose stones (`UAVLooseStonesSubsystem`, `Pure/AVLooseStones.h`): pebbles and small stones lie within 9 m
of a walking player, many on gravel, few on grass, none on snow. The place decides them, so they are
there again on the way back. A boot sends them rolling; a light one flies, a heavy one barely moves.
They are the bound rock scans as Nanite instances, scaled down, and have no physics bodies.
`AV.Ground.LooseStones 0` turns them off.

## What it does not touch

- **Collision and ray tracing** keep the coarse terrain. `SkipBackFaceHitDistance=35` in
  `DefaultEngine.ini` lets Lumen rays that start inside a print leave through the coarse surface above.
- **Nanite**: these meshes and the terrain are made while playing, and Unreal builds Nanite data only in
  the editor. They use their own level of detail instead.

- **Shadows**: the patch is redrawn into the shadow map every frame, and a coarse batch leaves the
  shadow cache whenever its drawn triangles change. A stale coarse surface would shade the finer ground
  just below it.

If the material is missing the terrain looks as before.

## Is it drawn?

`AV.Ground.DrawCheck [Seconds]` takes a small depth picture of the terrain straight down from the eye and compares it
with the terrain's collision: PASS, or FAIL when the ground is not drawn (every frame for that many seconds; it is
slow while it runs). Run it on foot on sand and on grass after any change to the terrain's materials or scene proxy:
the unit tests cannot see a picture.

Walk while it runs: a pass standing still proves little. With `bVelocityRelevance = false` put back on the terrain (the
fault that hid the ground, see WS1) it passed standing and failed in 180 of 180 frames walking; without it, it passed both.

## Setup and settings

Run `av_setup_trails.py`, then `av_setup_environment.py`.

| Setting | Default | |
|---|---|---|
| `AV.Ground.Near` | 1 | 0 = painted relief only, for comparison |
| `AV.Ground.NearEdgeCm` | 4 | triangle size at the feet |
| `AV.Ground.NearEdgePerMetre` | 2.2 | growth with distance (cm) |
| `AV.Ground.NearSmooth` | 0.5 | rounding of the coarse facets |
| `AV.Ground.NearStep` | 1 | metres walked between rebuilds |
| `AV.Player.SoftGround` | 1 | sinking and slower walking |

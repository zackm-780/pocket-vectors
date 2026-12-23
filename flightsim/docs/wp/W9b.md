Status: blocked (W9a merged; T5's frame numbers)
# W9b: Draw landmarks: skylines, masts and wind turbines, with lights at night

Phase 1.7 · Effort: high · Depends: W9a, T5 · Branch: `wp/W9b-landmarks`

## Why

Something to steer by, on a VFR flight and at night: Portland's towers, the masts on the west hills,
the wind farms near San Francisco Bay, red lights blinking on ridges in the dark. It also gives
height and speed a scale near the ground.

## Read

- `src/world/ObstacleDb.h` (W9a)
- `src/world/AirportRenderer.{h,cpp}`: the active set by distance, one VBO per item, the light pass
- `src/world/TrafficRenderer.cpp` (A2: the batched point lights) and `src/traffic/Collision.h` (A3:
  the capsules)
- `src/core/TerrainQuery.h` (the ground under an obstacle), `src/world/Atmosphere.h`
  (`LightParams.nightFactor`)
- `src/app/App.cpp`: `grep -n 'airports.render' -B6 -A12 src/app/App.cpp`; `src/app/RenderQuality.h`
  (what LOW / MED / HIGH change)
- `docs/DEVICE.md` §3 (T5's table)

## Owns

New `src/world/Landmarks.{h,cpp}` (renderer), new `src/world/LandmarkMesh.{h,cpp}` (pure), new
`tests/world/landmarkMeshTest.cpp`.

**Also touches:** `src/app/App.cpp`, `src/app/RenderQuality.*`, `src/app/FrameStats.h` only if the
pass needs its own name, `src/app/Simulation.*` (solid obstacles).

## Do

1. **Simple shapes,** flat colors, a few triangles each: a building is a box (20–45 m wide, by
   height; `QUANTITY` > 1 → a small group), a mast a thin 3-sided needle, a turbine a pole with
   three still blades (size from the height), a pylon two crossed frames, a stack or tank a 6-sided
   prism. Size and turn come from a hash of the position, so they never change.
2. **One mesh per cell** (0.25°), built when the cell comes within 25 km, on the CPU, at most one
   cell per frame, freed beyond 35 km. The densest cell in the region has 527 obstacles (the wind
   farm northeast of San Francisco Bay), so split meshes at 6,000 triangles. The base stands on the
   terrain (`elevationM`), sunk by 5 m; rebuild when finer terrain has arrived.
3. **Draw** at most 6 cells, 12,000 triangles; anything under 1.5 px high is left out by a
   per-vertex fade with distance; fog as the airports.
4. **Lights at night,** batched into one draw: red ones steady or blinking (1.5 s, phase by
   position), white ones flash; also at dusk, and by day for white strobes.
5. **Solid:** flying into one is a crash (`hit an obstacle`): A3's capsule test against the nearest
   8 within 500 m. Positions in the FAA file can be off by tens of meters, so what is drawn is what
   is solid. Leave out any within 60 m of a runway or taxiway, and any whose top reaches above a 2°
   slope from the threshold in the last 2 NM within 150 m of the centerline: there, a position error
   would be a trap.
6. LOW: buildings and masts within 10 km. MED and HIGH: as above.

## Acceptance

- [ ] Mesh tests: closed shapes, right heights, the same mesh twice for the same input, the split at
      the limit
- [ ] Flying the ILS to 28L at KPDX and 05 at KOTH headless hits nothing (local, with a pack)
- [ ] Loading a cell costs under 2 ms on a desktop and happens at most once a frame
- [ ] Draws and triangles in the perf log for downtown Portland and the densest cell
- [ ] Three screenshots: Portland from 1,500 ft by day and at night, a wind farm

## Device checks

- [ ] The fps over Portland, day and night, against T5's numbers without landmarks: at most 2 ms a
      frame
- [ ] Can you find KPDX from the south by the skyline?

Status: done (needs device test)
# W9c: City blocks where the map says city

Phase 1.7 · Effort: high · Depends: W9b (done) · Branch: `wp/W9c-city-blocks`

## Why

The obstacle file holds tall things only. Towns between them stay flat color. The land cover in the
pack already marks built-up ground (`Urban`, DATA.md §4.3), and night lighting uses it. Low blocks
there give height and speed a scale on every approach over a town.

## Decided (owner, 2026-12-25: the outline's proposals)

- **Not solid.** The boxes are made up, so flying into one is not a crash (terrain and W9b's
  landmarks are). Nothing in `src/sim/`, `src/traffic/` or `Simulation.*` changes.
- **No OpenStreetMap outlines.** The land cover and a hash of the position are enough. The pack does
  not grow, and there is no new attribution.
- **HIGH and MED only.** LOW draws none.
- **Not blocked on device numbers any more.** The owner checks the handheld later. Here, geometry,
  tests and the frame and triangle budgets are checked on the desktop. If the device check fails,
  the first fix is `cityFullDetailM` (below), the next a richer ground texture for Urban instead.

## Read

- `src/world/Landmarks.{h,cpp}` and `src/world/LandmarkMesh.{h,cpp}` (W9b): the pattern to follow.
  The slots, one build a frame, `checkGround`, the fake-GL test, the shader that sinks a shape into
  the ground instead of popping it
- `src/core/TerrainQuery.h` (`elevationM`, `landClass`, `isDetailReady`)
- `src/world/terrain/TileScheme.h` (`TileId`, `bounds`, `tilesIntersectingCircle`, `distToTileM`)
- `src/world/TerrainRendererLod.h` lines 24–46: `computeNodeBox`, `distanceToBox`, `makeFrustum`,
  `frustumIntersects`. A `NodeId` is a `TileId`, so they work for a city tile as they are
- `src/world/TaxiwayGeometry.h`: `Pt2`, `LocalFrame`, `pointInRing`; `src/core/NavTypes.h` lines
  29–82 (`Runway`, `Taxiway`, `Apron`, `Airport`)
- `src/app/App.cpp`: `grep -n 'andmarks\|cloudsOn\|airports.render' src/app/App.cpp`;
  `src/app/RenderQuality.{h,cpp}`; `src/app/FrameStats.{h,cpp}` (`PerfPass`)
- `tests/world/landmarksTest.cpp` (the fake GL), `tests/world/SyntheticAirport.h`

## Owns

New `src/world/CityMesh.{h,cpp}` (pure: where the boxes stand, and the mesh of one tile), new
`src/world/CityBlocks.{h,cpp}` (renderer), new `src/world/PositionHash.h` (the hash W9b has in
`LandmarkMesh.cpp`, shared), new `tests/world/cityMeshTest.cpp` and `tests/world/cityBlocksTest.cpp`.

**Also touches:** `src/world/LandmarkMesh.cpp` (only to use `PositionHash.h`; its shapes must not
change), `src/app/App.cpp`, `src/app/RenderQuality.*`, `src/app/FrameStats.*` (a `city` pass) and
their tests, `docs/ARCHITECTURE.md` (module map, §3 frame loop, §6), `docs/DEVICE.md` §6,
`ROADMAP.md`.

## Do

1. **A city tile** is a terrain tile of level 13 (`TileScheme.h`: 1.22 km north to south, about
   0.86 km across at 45° N). It lies inside one finest data tile, and is small enough to cull. One
   mesh and one draw each, 16-bit indices.
2. **Lots.** Split the tile into lots of about 76 m: `rows` and `cols` rounded from its size in
   metres at its middle latitude, so they depend on the `TileId` only. A lot gets one box or none.
   Size, place in the lot, storeys, color and light come from a hash of the lot's position: the
   same always, whatever was built before. The box is square to north, 45–72 % of the lot each way,
   and keeps at least 6 m from the lot's edge, so there are streets and boxes never overlap.
   2 storeys (half of them), 3 or 4 (3.3 m each and 0.7 m of parapet): 7.3, 10.6 or 13.9 m.
3. **Only on city ground:** the land class at the box's middle is `Urban`, at none of its corners
   `Water`, and the ground under its corners differs by at most 6 m. The box stands on
   `elevationM` at its middle and reaches 5 m below it, so no corner may be lower than that.
4. **Clear of airports,** measured from the box's outline (a circle around it will do): 150 m from a
   runway's pavement (250 m at an airport without taxiway and apron data, where the game draws a
   made-up apron), 60 m from a taxiway's edge or an apron. In the last 5 NM before a threshold,
   within 150 m of the extended centerline, no box top reaches above a 2° slope from the threshold,
   so every 3° approach path is clear with room to spare. Both ends of every runway. Collect what is
   near the tile once, in local metres, and leave out what cannot reach it: KPDX has hundreds of
   taxiway segments.
5. **Fewer boxes far away, without popping.** Sort the tile's boxes so that larger ones tend to come
   first (0.6 × size + 0.4 × hash). Box `i` (from 1) of a tile with `L` lots is shown out to
   `cityFullDetailM / sqrt(i / L)`, at most the range: all of them within 600 m, one in 44 at 4 km,
   so the density on the screen stays about even. The index buffer keeps that order, so a tile
   draws a **prefix** of it, up to the last box shown at the tile's nearest point. In the shader a
   box sinks into the ground over the last fifth of its distance, moved **as a whole** (its middle is
   in the vertex, so a roof stays flat).
6. **Near the ground only:** between 2,500 and 3,000 ft above the ground all of them sink; above
   that nothing is drawn. Tiles are built below 3,500 ft.
7. **Build** a tile when it comes within range and `isDetailReady` at its middle, nearest first, at
   most one a frame; hold empty ones so that they are not looked at again; free beyond 1.3 × the
   range. Check the ground under a few boxes of each tile in turn, as W9b does, and build again when
   it has moved by more than 1 m.
8. **Draw** nearest tile first, at most 8,000 triangles and 24 draws a frame. The tile that would go
   over draws fewer boxes, the ones behind it none. Cull with the tile's box against the frustum and
   by the fog's visibility. Draw after the terrain and **before** the airports, so that a box behind
   a runway light does not paint over it. Not on the map page or behind the menu.
9. **Night:** the color alpha says how much of a box is lit and whether warm or cool white; a quarter
   of them stay dark. Roofs glow less than walls. No textures, no extra draw.
10. **Quality:** `cityRangeM` in `RenderQuality`: 0 on LOW (nothing is built or drawn), 4,000 on MED
    and HIGH; `cityFullDetailM` 600.
11. **Numbers:** a `city` pass in `FrameStats`, the draws and triangles in the totals, and a
    `city:` line next to the `landmarks:` one (tiles held and drawn, boxes, triangles, draws, the
    longest build, and whether the limit was reached).

## Acceptance

- [x] Mesh tests: the same mesh twice; only on Urban, never over water or on a steep slope; 2–4
      storeys; closed boxes wound outward; no overlap, across tile edges too; the order and the
      prefix rule
- [x] Clearance tests on an all-Urban world with a KPDX-sized synthetic airport and one without
      taxiway data: distances to runways, taxiways and aprons, and the approach slope at both ends,
      each checked independently of the code under test; boxes still stand right outside
- [x] Renderer tests on a fake GL: one build a frame, nearest first; waits for the terrain; freed
      beyond the range, with every buffer; at most 8,000 triangles, 24 draws and one draw per tile
      over an endless city, from any height and heading; nothing above 3,000 ft or on LOW; one
      rebuild when the ground moves; GL state handed back
- [x] W9b's landmark meshes are unchanged (its tests pass as they are)
- [x] With a data pack: over downtown Portland and at KPDX, day and night, the `city` pass costs at
      most 2 ms a frame on the desktop (`perf_gpu_sync`), a tile build under 1 ms, and the
      triangle limit is not what shapes the picture
- [x] No box stands on a runway at KPDX, nor on a runway, taxiway or apron at KOTH, with real data
- [ ] The same for KPDX's own taxiways and aprons, with a pack that has them (none was at hand:
      checked on the synthetic airport of KPDX's size only)
- [x] Three screenshots looked at: Portland from 1,500 ft by day and at night, short final at KPDX

## Device checks (owner, later)

- [ ] The fps over Portland at 1,500 ft, day and night, MED: the `city` pass at most 1.5 ms a frame,
      and no lower fps than at 3,200 ft on the same route
- [ ] Do the blocks help to judge height on final? Does anything flicker or pop?

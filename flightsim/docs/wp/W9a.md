Status: ready
# W9a: Obstacle data: towers, buildings and wind turbines in the pack

Phase 1.7 · Effort: medium · Depends: none · Branch: `wp/W9a-obstacles`

## Why

From 1,500 ft over Portland there is no city: only ground texture. Pilots navigate by things that
stick up. The FAA publishes every known one with position, height, type and lighting (Digital
Obstacle File, public domain, updated daily). Between Seattle and San Francisco: 25,024 obstacles,
3,817 of them 150 ft or taller: 1,530 towers, 823 wind turbines, 396 buildings, 359 power line
towers, 88 stacks (counted on 2026-12-23 from the file of 2026-12-16). Downtown Portland has 29 of
any height; the tallest are 505, 470 and 460 ft.

## Read

- `tools/nav/osm_taxiways.py` (style: standard library, cache, `--offline`, attribution) and
  `tools/nav/tests/test_osm_taxiways.py` lines 1–40
- `tools/datapack/build_datapack.sh`:
  `grep -n 'osm_taxiways\|ATTRIBUTION.txt\|# --- summary' tools/datapack/build_datapack.sh`
- `docs/DATA.md` §2, §3 and §5.8, `tools/nav/README.md` (the Files table)
- `src/nav/NavDb.cpp` `loadFixes` (an optional CSV) and `src/core/Csv.h`
- `../.github/workflows/ci.yml` (the step that runs the tool tests)

## Owns

New `tools/nav/faa_obstacles.py`, new `tools/nav/tests/test_faa_obstacles.py` with a small hand-made
fixture, new `src/world/ObstacleDb.{h,cpp}`, new `tests/world/obstacleDbTest.cpp`, `docs/DATA.md`
(new section), `tools/nav/README.md`.

**Also touches:** `tools/datapack/build_datapack.sh`, `tools/datapack/README.md`,
`../.github/workflows/ci.yml` (one test step, if it lists the tests by name).

## Do

1. **Tool:** download `https://aeronav.faa.gov/Obst_Data/DAILY_DOF_CSV.ZIP` (about 21 MB, one CSV of
   100 MB; read it as a stream), with `--file` for a saved one and a cache. Columns used:
   `LATDEC, LONDEC, TYPE, QUANTITY, AGL, AMSL, LIGHTING, ACTION`. Keep what is inside the pack's box
   and at least 150 ft high, buildings (`BLDG`, `BLDG-TWR`) from 100 ft. Drop dismantled ones
   (`ACTION` = `D`), cranes, balloons, fences, landfills and catenary spans.
2. **Output** `data/nav/obstacles.csv`: `lat_deg,lon_deg,agl_ft,amsl_ft,kind,lighting,quantity`;
   `kind` ∈ `tower, building, turbine, pylon, stack, tank, bridge, other`; `lighting` ∈
   `none, red, white, dual, unknown`. Sorted by cell, so that packs are reproducible. Attribution
   line: FAA, public domain, with the date.
3. **`ObstacleDb`:** optional file, about 3,800 rows for `sea_sfo` (3,758 with these rules on
   2026-12-23); a grid of 0.25° cells; `inBox(...)`. Without the file: empty, one log line.
4. Nothing is drawn yet (W9b).

## Acceptance

- [ ] Tool tests: each kind, the height limits, dropped types, the box, a cut-off line, `--offline`
- [ ] A local run for `sea_sfo`: the number of rows by kind, size under 300 KB, Portland's three
      tallest are there (paste the numbers; don't commit the data)
- [ ] Loader tests with a fixture and without a file; loading 5,000 rows takes under 20 ms on a
      desktop
- [ ] The data pack script includes the file and its attribution

## Device checks

- [ ] None (W9b shows it)

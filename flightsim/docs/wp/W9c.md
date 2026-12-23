Status: outline (planner refines; blocked until W9b is measured on the device)
# W9c: City blocks where the map says city (outline)

Phase 1.7 · Effort: high · Depends: W9b and its frame numbers · Branch: `wp/W9c-city-blocks`

## Why

The obstacle file holds tall things only. Towns between them stay flat color. The land cover in the
pack already marks built-up ground (`Urban`, DATA.md §4.3), and night lighting uses it.

## The idea

- Near the ground only: within about 4 km and below 3,000 ft above it, low boxes (2–4 storeys) on
  Urban cells, placed by a hash of the position, clear of runways, taxiways, aprons and 3° approach
  paths. Merged per terrain tile, one draw each, at most 8,000 triangles.
- Lit windows as a color per box at night, no textures.
- HIGH and MED only, and only if W9b left at least 3 ms of GPU time in the KPDX approach. Otherwise
  try a richer ground texture for Urban first; it costs no triangles.

## To decide when refining

- Solid or not (proposal: not solid; terrain already is).
- Whether OpenStreetMap building outlines are worth their size (ODbL, already accepted for taxiways
  in D23).

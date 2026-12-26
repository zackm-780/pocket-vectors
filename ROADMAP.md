# Roadmap

Pocket Vectors 1.0 runs on the Anbernic RG40XXH with the Pacific Northwest (`pdx_oth`) data pack:
real terrain from Portland (KPDX) to the coast at North Bend (KOTH), worldwide airport data, US
instrument approaches, and night lighting. Hardware measurements are in
[flightsim/docs/DEVICE.md](flightsim/docs/DEVICE.md).

## The plan

Work after 1.2 is on the **work board**: [flightsim/docs/wp/README.md](flightsim/docs/wp/README.md).
Each item is a card that one contributor or one agent can finish in one pull request. Point an
agent at a card (`flightsim/docs/wp/<ID>.md`) and at
[flightsim/docs/wp/BUILDER.md](flightsim/docs/wp/BUILDER.md); it needs nothing else to start.
The board was written before 1.2 took in all of Wave 6, so the cards that 1.2 finished say
`done` in their `Status:` line.

**Next:** every build card of 1.5 to 1.7 is merged. Next are the owner's device sessions
[T4](flightsim/docs/wp/T4.md) and [T5](flightsim/docs/wp/T5.md); the running order is under
[Next up](flightsim/docs/wp/README.md#next-up-one-session-per-card-in-this-order) on the board.

| Release | State | What it brings |
|---|---|---|
| **1.1** | Tagged `v1.1.0`. The release build failed, so there is no GitHub Release yet; the release workflow can be re-run for the tag from the Actions tab | Buttons that match the printed labels, in-game Help, the mini nav inset, world overlays |
| **1.2** | Released as `v1.2.0` (2026-11-08) | The table below |
| **1.2.1** | Released as `v1.2.1` (2026-11-08), device-tested 2026-11-07 (MED 59 fps in the cockpit) | Device tuning (X3c): the HUD about three times faster on the CPU, the GPU clock in the log, MED's terrain detail from a texture and the sky after the terrain (toward 60 fps), and speed, altitude, VS, heading and the FMA in the chase view |
| **1.2.2** | On `main` (#14); not tagged | The launch script `PocketVectors.sh` with box art, so the Ports menu shows the name, and a one-zip install of game and data pack (no release has this one yet; the release workflow builds it from the next tag) |
| **1.3** | On `main` (2026-11-08/09: #15–#29). Not tagged yet: there is no `v1.3.0` tag or GitHub Release (the latest is `v1.2.1`); the owner tags it | Taxiways and aprons from OpenStreetMap, on smooth ground that meets the runways without a step, with yellow centerlines and edge lines (W8a–W8c; data © OpenStreetMap contributors, ODbL); a Seattle to San Francisco pack for the release workflow to attach (R3); fly-by turn arcs between GPS legs, flown and drawn (N10); the flight director follows the GPS track (NAV armed over ROL captures at once); smooth runway intersections and runways graded and flush with the terrain (W1b); a flight log (U2); the flight-plan screens without overlapping text; newer README screenshots |
| **1.4** | On `main` (2026-11-09/10: #30–#42 and the release prep); not tagged. Handheld checks open, with no session card | Stall warnings by flap setting (F5); V-speed and flap bugs on the speed tape (H9); route and path overlays that follow the declutter level (H10); flight-plan edits like a Garmin or an FMS: Direct-To rules, NEW DESTINATION with KEEP / CLEAR ROUTE, delete and activate legs, DIRECT TO NEXT, a 10 s undo (N11a, N11b); arcs at every fly-by turn (N10b); a PA28 that climbs on a balked landing (F8); gentler pitch, a stepped trim, PITCH DAMPER and AUTO TRIM (F9); armed speed brakes (F10); nose-wheel steering for taxiing (F11); the Seattle to San Francisco pack as the release's pack |
| **1.5** | On `main` (2026-12-22/23: #45–#49); not tagged. Device session T4 is open | **Quick wins.** Time of day, weather and wind on NEW FLIGHT, with a sun that moves (U3); time acceleration that hands the aircraft back before anything happens (U4); resume in the air where you stopped (U5); Quick Flight, a landing score and "fly it again" (U1); ten short challenges with medals (U6) |
| **1.6** | On `main` (2026-12-23 to 25: #50–#55, #59, #61, #62, #64); not tagged. Device session T5 is open. Spec [TRAFFIC.md](flightsim/docs/TRAFFIC.md) | **A world with other aircraft.** A small pool of traffic that comes and goes out of sight (A1, A2); hitting one is a crash, with an alert before it (A3); real towers, hours and call signs (A4); arrivals, departures, the pattern and taxiing that make room for the player (A5, A6); radio calls that are always true, as text and as voices (A7, A8); a tower that sees you and answers when you call it (A9) |
| **1.7** | On `main` (2026-12-23 to 25: #56–#58, #60, #63); not tagged. Handheld checks open, with no session card | **Places and sounds.** Skylines, masts and wind turbines from FAA data, lit at night; city blocks over the towns; rolling, braking and rain sounds; rain and a landing light |
| **Later** | Cards on the board | Pedal steering above 35 kt held to the tiller's lateral limit (a light aircraft can still tip on full stick there; F11 follow-up), a larger minimum fly-by arc if the physical turn looks too small on the map (N10b follow-up), a `--bench` run (rest of X3a), probe prompts (P1b), live METAR at launch (X5), airways in plans (N8), map terrain shading and holds (H8), more region packs; after the taxiways: hold-short bars, taxiway lights, taxi routes on the map, signs |

## Before the next release

- **Version:** `flightsim/CMakeLists.txt` still says 1.4.0, and the release workflow fails a new tag
  that differs from it.
- **Data pack:** the `DATA_RUN_ID` in `.github/workflows/release.yml` (42761504332) has no artifact
  left, and that pack is older than `airport_ops.csv` (1.6) and `obstacles.csv` (1.7). Run the
  datapack workflow on `main` (preset `sea_sfo`, coarse_bbox `-129,34,-114,51`) and put the new run
  id and artifact name there. Without an artifact the release still publishes, with a warning, no
  data pack and no one-zip install.
- **Tags:** `main` holds 1.3 to 1.7 together, so how they are tagged is the owner's call.

## Known issues

- Frame rate on the RG40XXH (1.2.1, 2026-11-07, DEVICE.md §3): GRAPHICS QUALITY MED, the default,
  holds 59 fps in the cockpit and 60 inside a cloud, but drops to 30 under an overcast layer and
  while orbiting the chase camera (the GPU, which also stays at its lowest clock).
- X and Y on the RG40XXH match the printed labels in the PortMaster mapping. That still wants a
  confirmation in the game (A and B were checked on the device with the previous, swapped table).
- Another aircraft that breaks off its approach is sometimes not told GO AROUND on the radio (found by
  the 100 flights of A9, also without a call of the player: 4 in 100 unusual flights). Two at once: the
  second call gets too old behind the first. Giving way far to the side: the call is never made. The
  player crossing low beside a runway: the radio is silent as if they were landing. Nothing false is
  said, and nobody flies differently. A7's code, `RadioCalls.cpp` and `RadioQueue.cpp`.

## 1.2

Device-tested on 2026-11-05. The 1.2.0 release pull request added that session's fixes (route
overlay descent, mode buttons turn the FD on, a 1024-sample audio buffer, `._*` files skipped) and
a data pack with SIDs and STARs on the release; the owner tagged `v1.2.0` (2026-11-08).

| ID | What | Notes |
|---|---|---|
| I2 | 1.1 device-test fixes | Gear no longer moves when a menu closes with A; L2 look-around works; R1 + Y and L1 + Select do what CONTROLS.md says; runway outlines clear below 250 ft above the field; L1 + R2 leaves ALT hold toward the altitude bug |
| N7 | Autopilot go-around (TO/GA) and FLC | Missing from the 1.0 autopilot |
| V1 | External chase view | Simple models built in code |
| W7 | Cloud layers | From the scenario, a setting or the METAR |
| N8 | SIDs, STARs and approach transitions | SIDs and STARs need a data pack rebuilt with the new `cifp.py`; older packs still load. The card board calls this N9 |
| S2 | GPWS voice callouts, audio buffer | Synthesized clips (Flite, PLAN D22); the tones stay as the fallback. 1.2.0: a 1024-sample buffer on the handheld (the board's S2 part A) |
| F6 | Fuel load and planning | FUEL row on the new-flight screen, endurance on the HUD, LOW FUEL |
| X3 | Device performance pass | Done in 1.2.1: frame timing and the GPU clock in the log, the on-screen FPS, a LOW / MED / HIGH preset, and the tuning (X3c): MED 59 fps in the cockpit on the device (1.2.0: 30) |

## Later

Live METAR refresh on the device and the rest of the v2 list are in
[flightsim/docs/PLAN.md](flightsim/docs/PLAN.md).
Online ideas (real-world traffic, multiplayer, AI ATC) are explored, not planned, in
[flightsim/docs/ONLINE.md](flightsim/docs/ONLINE.md); the traffic and radio of 1.6 work offline.
Photoreal scenery, 3D cockpits and failures are non-goals.

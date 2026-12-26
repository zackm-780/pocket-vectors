# Pocket Vectors

**Retro flight sim with modern data.**

Pocket Vectors is a first-person flight simulator for the Anbernic RG40XXH. You fly from a HUD,
with a real flight model, real terrain, and real airports. The published data packs cover the
Pacific Northwest, with terrain from Portland (KPDX) to the coast at North Bend (KOTH). You can
build packs for other regions.

![Cruising over the Columbia near Portland](screenshots/cruise-over-kpdx.png)

## Status

The latest release is **v1.2.1** (2026-11-08). Everything newer (the 1.2.2 launch script rename,
1.3, 1.4, 1.5, 1.6 and 1.7) is on `main` only: not tagged, and in no release download. It is built
and tested on desktop; the handheld checks for 1.3 to 1.7 are still open (session T4 covers 1.5,
T5 covers 1.6). The tags named below are planned and may change.

| Version | State | What it brings |
|---|---|---|
| 1.2.1 | Released, newest download | Flight data in the chase view, device tuning |
| 1.2.2, 1.3 | On `main` | `PocketVectors.sh`; taxiways, turns flown as arcs, flight log |
| 1.4 | On `main`; `v1.4.0` after the owner's device check | Plan edits with undo, speed bugs, armed speed brakes, pitch handling, taxi tiller |
| 1.5 | On `main`; `v1.5.0` after T4 | Conditions, time acceleration, resume, Quick Flight, landing score, challenges |
| 1.6 | On `main`; `v1.6.0` after T5, with a new data pack | Other aircraft, radio, a tower |
| 1.7 | On `main`; `v1.7.0` last | Landmarks, city blocks, sounds, rain, landing light |

Changes per version: [CHANGELOG.md](CHANGELOG.md). Open work and known issues:
[ROADMAP.md](ROADMAP.md).

## Features

A version in brackets, such as (1.6), marks something newer than the v1.2.1 release. It is on
`main` only.

### Flying and aircraft

- **JSBSim flight model** with ten stock aircraft: Cessna 172P, 182 and 310, PA-28, Global 5000,
  737, A320, 787-8, MD-11 and 747-400.
- A full HUD with three levels of detail, a chase view with the flight data, and fuel planning.
- Stall warning by flap setting on the jets, and V-speed and flap bugs on the speed tape (1.4).
- Speed brakes you can arm for touchdown, and a nose-wheel tiller for taxiing (1.4).
- Gentler pitch, a stepped trim, optional AUTO TRIM and PITCH DAMPER, and a PA-28 that climbs on a
  balked landing (1.4).

### World and scenery

- **Worldwide airports** and runways, with markings, lights and PAPI, and night lighting.
- **Taxiways and aprons from OpenStreetMap** with yellow centerlines and edge lines (1.3), where the
  [data pack](#data-packs-and-more-regions) has them.
- Runways that follow their grade and meet each other and the terrain without a step (1.3).
- **Terrain** from Copernicus DEM and ESA WorldCover, streamed as you fly.
- **Landmarks** (1.7): masts, buildings, wind turbines, pylons and more where the FAA lists them (US
  only), lit at night. They are solid: flying into one ends the flight. On GRAPHICS QUALITY LOW only
  buildings and masts are drawn and solid, and less far.
- **City blocks** (1.7): low, made-up buildings on ground the land cover calls Urban, with lit
  windows at night, on MED and HIGH. They are drawn to 4 km, below 3,000 ft above the ground, and
  are not solid. Neither these nor the landmarks are on the map page.
- **Landing light** (1.7), automatic from dusk to dawn: with retractable gear when the gear is down,
  with fixed gear below 1,000 ft above the ground.

### Weather, time and sound

- Cloud layers, and weather from METAR files you fetch on a PC.
- **CONDITIONS** on NEW FLIGHT (1.5): time of day, weather and wind, or SURPRISE ME. The sun moves
  as you fly.
- **Time acceleration** up to 8x (1.5). It drops back by itself before you are needed.
- **Rain and snow** you can see (on MED and HIGH), and wet runways in rain (1.7). OVERCAST may bring
  light rain and LOW IFR always drizzles. Snow and heavier rain need a METAR or a scenario file.
- Spoken GPWS callouts. You also hear the wheels rolling, the brakes, reverse thrust, rain and more
  wind with gear, flaps or speed brakes out (1.7).

### Other aircraft, tower and radio (1.6)

- **Traffic** that arrives, departs, flies the pattern and crosses your route. It is made by the
  game, not live traffic. TRAFFIC is LIGHT by default (up to 6 moving aircraft), NORMAL has up to
  12, OFF has none.
- Parked aircraft come on top of those numbers and are solid too. Parked and taxiing aircraft need
  taxiway data.
- 3D models up close (no liveries), dots far away, lights from dusk, and diamonds on the map and the
  mini nav.
- Hitting another aircraft is a crash. In the air a TRAFFIC line warns you, with a spoken "traffic"
  (a tone with GPWS VOICE OFF). Other pilots make room for you.
- **Radio calls** as text and voices (one tower voice, three pilot voices), and a RADIO LOG in the
  pause menu. Each call is checked against what the aircraft is really doing just before it is said.
- **A tower that answers you** on L2 + A: clearances, your number in line, hold short and go around.
  It talks to you only after you call. There is no taxi or approach control.
- Real towers, tower hours and pattern sides in the US, from the data pack. Call signs such as
  SKYHAWK 52B and ALASKA 452; the flight numbers are made up.

### Navigation and autopilot

- **FAA approaches and fixes**, SIDs, STARs and transitions, plus a synthesized ILS for hard runways
  of 3,000 ft or more that have no real one.
- Flight plans built in game or loaded from X-Plane `.fms` files, a moving map and a mini nav.
- Autopilot and flight director: HDG, NAV, APR, ALT, VS, FLC, TO/GA and autothrottle.
- GPS turns flown and drawn as arcs (1.3; every fly-by turn from 1.4), and a flight director that
  follows the GPS track (1.3).
- Flight plan edits in flight: Direct-To, delete or activate a leg, DIRECT TO NEXT and undo (1.4).
- World overlays for route, vertical path, airports and runway outlines. Route and path follow the
  HUD level (1.4).

### Quick flight, challenges and your log

- **QUICK FLIGHT** (1.5): one press for a Cessna 172P on a 6 NM final to KPDX 28L (XTST 27 if your
  data pack has no KPDX).
- A **landing score** from 0 to 100 with a grade, and a debrief. FLY IT AGAIN restarts the same
  flight from its start (1.5).
- **CHALLENGES** (1.5) with bronze, silver and gold: First landing, Coast breeze, River strip, The
  numbers, Crosswind, Night freight, Down to minimums, Dead stick, Jet approach and Last light, plus
  RANDOM LANDING.
- **RESUME** (1.5) puts you back where you stopped, paused. It saves every minute, on pause and on
  quit (only from a settled moment), so Select + Start is safe. With nothing to resume, the row
  reads FLY LAST FLIGHT AGAIN. There is one saved flight; starting another replaces it.
- **FLIGHT LOG** of every flight (1.3), with the landing score in its details (1.5).
- Medals are kept in `conf/challenges.csv` and the log in `conf/flightlog.csv`, so an update keeps
  them.

## Screenshots

All taken in the game at the RG40XXH's 640 × 480 (1.3, desktop build, the `pdx_oth` pack).
Taxiway data © OpenStreetMap contributors.

| | |
|---|---|
| ![ILS 05 at North Bend with the flight director](screenshots/ils-koth.png) | ![Chase view on final to North Bend](screenshots/chase-final-koth.png) |
| ILS 05 at North Bend (KOTH): localizer and glideslope captured, the flight director cue on the flight path marker | The chase view on final to KOTH, with the flight data kept on screen |
| ![The moving map with the KPDX to KOTH plan](screenshots/map-kpdx-koth.png) | ![Night final to Portland](screenshots/night-final-kpdx.png) |
| The moving map at 40 NM with the KPDX to KOTH plan | Night final to runway 28L at Portland, approach and runway lights |
| ![The flight log](screenshots/flight-log.png) | ![On runway 28L at KPDX](screenshots/ground-kpdx.png) |
| The flight log on the main menu (example flights) | The takeoff roll on runway 28L at Portland |
| ![Taxiways around the KPDX terminal](screenshots/taxiways-kpdx.png) | ![Taxiways at North Bend](screenshots/taxiways-koth.png) |
| The taxiways and the terminal ramp at Portland from the chase view (OpenStreetMap data) | Taxiways, aprons and their markings at North Bend (KOTH) |

## Supported device

Tested on the **Anbernic RG40XXH stock OS**: 64-bit userspace and SDL2 (`libSDL2-2.0.so.0`). The
last build measured on the handheld is 1.2.1. PortMaster is optional. Other PortMaster handhelds
are untested. If buttons land on the wrong actions, open Help in the game (button test) or edit
`flightsim/conf/controls.ini`
([install notes](flightsim/INSTALL.md), [controls](flightsim/docs/CONTROLS.md)).

## Install

### New install (v1.2.1)

Download these two files from the
[v1.2.1 release](https://github.com/zackm-780/pocket-vectors/releases/tag/v1.2.1):

- `pocket-vectors-v1.2.1-game.zip`: unzip it into `Roms/PORTS` on the SD card, so that
  `FlightSim.sh` and `flightsim/` sit directly in that folder.
- `pocket-vectors-v1.2.1-data-pdx_oth.zip`: unzip it and copy the `data/` folder inside it into
  `Roms/PORTS/flightsim/`.

If your unzip tool creates a folder named after the zip, move what is inside it to the right place.

For a single zip, take `pocket-vectors-1.0.0-Roms-PORTS.zip` from the
[v1.0.0 release](https://github.com/zackm-780/pocket-vectors/releases/tag/v1.0.0), unzip it into
`Roms/PORTS`, then update the game as below. Its data pack has no SIDs or STARs.

### Updating

Unzip the newer `pocket-vectors-vX.Y.Z-game.zip` into `Roms/PORTS` and merge the folders, so
`flightsim/conf/` and `flightsim/data/` stay (in the macOS Finder, "Replace" deletes them). If you
made `flightsim/conf/controls.ini` for the 1.0 A/B workaround, delete it. The folder and the binary
(`flightsim.aarch64`) keep their names between versions. See
[updating](flightsim/INSTALL.md#2-updating-later).

To make one zip from a game zip, a data pack and any `.fms` plans:

```bash
python3 flightsim/tools/sdcard/make_sdcard_zip.py \
  --game pocket-vectors-v1.2.1-game.zip \
  --data pocket-vectors-v1.2.1-data-pdx_oth.zip \
  --plan trip.fms \
  --out ports.zip
```

Unzip `ports.zip` into `Roms/PORTS`. Python 3.8 or newer, standard library only. Details:
[flightsim/INSTALL.md](flightsim/INSTALL.md) and
[flightsim/tools/sdcard/README.md](flightsim/tools/sdcard/README.md).

### Trying `main`

This is how to get what is marked newer than v1.2.1. It is untested on the handheld.

1. In the Actions tab, open the newest green **device** run on `main` and download the artifact
   `flightsim-sdcard-PORTS` (needs a GitHub sign-in; it also holds the probe).
2. Unzip it, merge `PocketVectors.sh` and `flightsim/` into `Roms/PORTS`, and delete the old
   `FlightSim.sh`, or the game is listed twice.
3. The v1.2.1 data pack still loads, but with it L2 + A answers NO TOWER HERE. For taxiways,
   towers and landmarks, [build a pack](#data-packs-and-more-regions) from `main`.

## Data packs and more regions

Published packs cover the Pacific Northwest (`pdx_oth`). The v1.0.0 release has one, and v1.2.0 and
v1.2.1 have one with SIDs and STARs. For any other region, build a pack.

- **Workflow:** Actions tab, **datapack**. Presets: `pdx_oth`; `sea_sfo` (1.3; Seattle to San
  Francisco, `-124.8,37.0,-120.8,48.2`, about 1.3 GB, with KSEA, KPDX, KEUG, KOTH and KSFO; set
  **coarse_bbox** to `-129,34,-114,51`); `bayarea`; and the small test boxes `mthood` and
  `tam_diablo`. Or set **bbox** to `west,south,east,north`. Download the artifact (kept 30 days),
  unzip it once, and copy its `data/` folder into `flightsim/` or pass it to `--data`. Running the
  workflow needs write access, so use your own fork.
- **Locally** (Python 3.12 or newer):
  `flightsim/tools/datapack/build_datapack.sh --out /path/to/pack --preset bayarea` (or `--bbox`).
  See [flightsim/tools/datapack/README.md](flightsim/tools/datapack/README.md).

`sea_sfo` covers all of `pdx_oth`, so use one or the other. Keep each pack's `ATTRIBUTION.txt`.

A pack may hold these optional files. No published pack has any of them. To get all three rows,
build a pack from `main` after 2026-12-23.

| Files in `data/nav/` | Adds | Source and licence | Without it |
|---|---|---|---|
| `taxiways.csv`, `aprons.csv` (1.3) | Taxiways, aprons, parked and taxiing aircraft | OpenStreetMap, ODbL | Generic aprons, no parked or taxiing aircraft |
| `airport_ops.csv` (1.6) | Towers, hours, pattern altitude and side (US) | FAA NASR, public domain | No tower: L2 + A says NO TOWER HERE, pilots announce themselves |
| `obstacles.csv` (1.7) | Landmarks (US) | FAA Daily Digital Obstacle File, public domain | No landmarks |

Older packs keep loading. City blocks, rain, sounds, the landing light, the voices and the 1.5
features need no new pack (city blocks need the terrain pack's land cover).

## Flight plans

Put X-Plane `.fms` files (version 1100) in `flightsim/data/plans/`. SimBrief and Little Navmap
both export that format. List every waypoint: an airway name in the file is read and dropped,
and the game flies direct between the points that are written down. An approach line uses the ARINC
name without `RW` (for example `I28L`). In the game, New flight then Flight plan loads a file or
builds a quick plan (direct only). Sample plans ship with the
game (`KPDX-KOTH.fms`, `KOTH-KPDX.fms`, `XTST-pattern.fms`). See
[flightsim/src/nav/README_FMS.md](flightsim/src/nav/README_FMS.md).

In flight, pause and choose FLIGHT PLAN to go direct to a waypoint or another airport, or to delete
and activate legs (1.4). The HUD says what changed, and R1 + Start undoes it within 10 s.

## Controls

On the RG40XXH the defaults match the printed labels. The Menu key also acts as Select. R3 is not
used in flight. Full detail: [flightsim/docs/CONTROLS.md](flightsim/docs/CONTROLS.md).

### Base layer

| Input | Action |
|---|---|
| Left stick | Pitch and roll |
| Right stick left / right | Rudder and nose wheel (a tiller below 35 kt on the ground, 1.4) |
| Right stick up / down | Throttle up / down; it stays where you leave it |
| D-pad up / down | Trim nose down / nose up |
| D-pad left / right | Flaps up / down one step |
| A | Gear |
| B (hold) or R2 | Wheel brakes; double-tap B for the parking brake |
| X | Speed brakes: retracted, armed (1.4), 50 %, full |
| Y | HUD level: FULL, STD, MIN |
| Select | Map page |
| Start | Pause menu |
| L3 | World overlays |
| Select + Start | Quit |

While L1, R1 or L2 is held, the right stick does not move the rudder or the throttle.

### L1 held: autopilot

| Input | Action |
|---|---|
| L1 + A | Autopilot on / off |
| L1 + B | Autothrottle on / off |
| L1 + X | HDG (again: ROL) |
| L1 + Y | NAV / APR |
| L1 + D-pad left / right | Heading bug |
| L1 + D-pad up / down | Altitude bug up / down |
| L1 + right stick up / down | VS or speed bug |
| L1 + R2 | ALT hold (again, with the bug moved: climb or descend to it) |
| L1 + Select | DIRECT TO NEXT (1.4) |
| L1 + L3 | TO/GA (go around) |
| L1 + Start | FLC: climb or descend to the altitude bug |

### R1 held: systems

| Input | Action |
|---|---|
| R1 + D-pad left / right | Rudder trim left / right |
| R1 + D-pad up / down | Altimeter setting up / down |
| R1 + A | Thrust reversers (on the ground, throttle idle) |
| R1 + B | Flight director on / off |
| R1 + X | Set the heading and altitude bugs to the current values |
| R1 + Y | Nav source: GPS or LOC (no screen tunes a VOR yet) |
| R1 + Select | Altimeter to standard |
| R1 + Start | Undo the last route change (1.4) |

### L2 held: look, time and tower

| Input | Action |
|---|---|
| L2 + right stick | Look around (in the chase view, orbit the aircraft) |
| L2 + D-pad left / right / down | Snap view left / right / back |
| L2 + D-pad up | Look down over the nose |
| L2 + L3 | Cockpit / chase view |
| L2 + X | Time acceleration: 1x, 2x, 4x, 8x, 1x (1.5) |
| L2 + A, let go at once | Make the tower call that fits now (1.6) |
| L2 + A held, then D-pad | Pick another call from the list (1.6) |

### Map page

| Input | Action |
|---|---|
| D-pad up / down | Zoom in / out (2 to 160 NM) |
| D-pad left / right | Previous / next waypoint |
| A | Direct-to the selected waypoint |
| Y | North-up / track-up |
| B or Select | Close the map |

The sim keeps running. Trim, flaps and gear are ignored while the map is open.

### Desktop keyboard

The handheld ignores these. Gamepads work on desktop with the handheld mapping.

| Keys | Action | Keys | Action |
|---|---|---|---|
| Arrows | Pitch and roll (menus: move) | F1, F2, F3, F4, F5 | Autopilot, autothrottle, HDG, NAV / APR, flight director |
| Q / E | Rudder | F6, F7 | TO/GA, FLC |
| W or PgUp / S or PgDn | Throttle up / down | - / =, 9 / 0 | Heading bug, altitude bug down / up |
| Home / End | Trim nose down / up | 8 / 7 / 6 | Altimeter up / down / standard |
| [ / ] | Flaps up / down | T | Time acceleration |
| G, R, / | Gear, reversers, speed brakes | Y (hold), then 1 2 3 4 | Tower; pick up / right / down / left |
| B, Shift+B | Brakes, parking brake | Esc or P | Pause |
| Tab, M, O | HUD level, map, overlays | Return, Backspace | Menu accept, back |
| C, V (hold) + arrows | Chase view, look around | Ctrl+Z, Ctrl+Q | Undo the route change, quit |

### The tower (L2 + A, 1.6)

Let go at once and you make the call that fits now, such as inbound, ready for departure, going
around or say again. Hold A for 0.4 s and a list of other calls opens: up SAY AGAIN, right FOR THE
OPTION, down LEAVING THE AREA, left INBOUND to the other tower in reach. Only what you can say now
is shown. Pick with the D-pad while you hold; let go without a pick and nothing is said. When
nothing fits, a message says why: NO TOWER HERE, TOWER CLOSED, TOWER TOO FAR (over 10 NM), TRAFFIC
IS OFF, RADIO CHATTER IS OFF or CALL AT THE RUNWAY.

An exchange as the HUD shows it:

```
PORTLAND TOWER, SKYHAWK 52B,
8 MILES SOUTHEAST, INBOUND

TOWER: SKYHAWK 52B, 28R IN USE, WIND 280/8
28R, SKYHAWK 52B
```

The last row is your read back, made for you. The tower drops its airport's name when the row is
full.

- The tower never calls you first. After your first call it may send a clearance that had to wait,
  or GO AROUND. Ignoring it costs nothing.
- There is no taxi clearance, approach control or vectors.
- It needs TRAFFIC on, RADIO CHATTER not OFF and a data pack with `airport_ops.csv`.
- Your call sign is your aircraft and the end of a registration made once (`registration` in
  `flightsim/conf/settings.ini`).
- Help, HOW TO FLY has a page: THE TOWER.

### Time acceleration (L2 + X, 1.5)

It never speeds up by itself. It drops to 1x when you use the brakes, speed brakes, gear, flaps or
throttle (with the autopilot off, also the sticks or trim), when you press L2 + A or pause, on a
GPWS, stall, overspeed, low fuel or traffic warning, or when the autopilot or autothrottle goes off.
It stays at 1x while a route change can still be undone, on the ground, below 1,000 ft above it
(2,500 ft with the autopilot on), on an approach the autopilot is not flying, and within 10 NM of
the destination or the approach. The HUD says why.

The limit is 2x with the autopilot off; 8x needs the autopilot holding a heading or course and an
altitude, climb or descent, clear of terrain; fast jets are held to 4x; and it steps down if the
frame rate drops.

### Overlays and Help

L3 cycles AUTO, ROUTE+PATH, AIRPORTS, ALL and OFF. AUTO, the default (1.4), shows the route and
vertical path at the FULL HUD level only, with airports and runway outlines off. The HUD starts at
STD, so press Y until it is FULL to see them. In v1.2.1 every layer starts off.

Help, on the main menu and the pause menu, lists the live bindings, has a button test (with SWAP A/B
and SWAP X/Y) and holds the how-to pages.

## Settings worth knowing

SETTINGS is on the main menu and the pause menu.

| Setting | Values | Default | What it does |
|---|---|---|---|
| TRAFFIC (1.6) | OFF, LIGHT, NORMAL | LIGHT | Other aircraft |
| RADIO CHATTER (1.6) | FULL, KEY, OFF | KEY | KEY: your runway and aircraft within 5 NM |
| RADIO VOICE (1.6) | ON, OFF | ON | Radio calls spoken; OFF leaves text |
| RADIO: MY VOICE (1.6) | ON, OFF | ON | Your own calls spoken |
| RADIO VOLUME (1.6) | LOW, NORMAL, HIGH | NORMAL | Radio loudness |
| GPWS VOICE | ON, OFF | ON | Spoken callouts and traffic alert, or tones |
| LANDING DEBRIEF (1.5) | ON, OFF | ON | Score screen after a landing or a crash |
| CLOUDS | AUTO, OFF, FEW, SCT, BKN, OVC | AUTO | Cloud layers |
| GRAPHICS QUALITY | LOW, MED, HIGH | MED | Terrain detail; also landmarks, city, rain drops |
| MINI NAV | ON, OFF | OFF | Small route map on the HUD (on in a Quick Flight) |
| AUTO TRIM (1.4) | ON, OFF | OFF | Holds the flight path you leave the stick at |
| PITCH DAMPER (1.4) | ON, OFF | OFF | Damps pitch motion |
| SHOW FPS | ON, OFF | OFF | Frame rate on screen |

## Troubleshooting

If the port does not start, read `flightsim_launch_log.txt` next to the launch script
(`PocketVectors.sh`, or `FlightSim.sh` on v1.2.1). Its `candidate` lines list every folder the
script checked for `flightsim.aarch64`, and `GAMEDIR=` is the folder it used. The game also writes
`flightsim/conf/log.txt`. The script must stay LF (editing it in Notepad can break `#!/bin/bash`).
`libJSBSim.so.1` must stay a normal file, not a shortcut. More:
[flightsim/INSTALL.md](flightsim/INSTALL.md).

## Building from source

Desktop: see [flightsim/docs/BUILD_AND_DEPLOY.md](flightsim/docs/BUILD_AND_DEPLOY.md). The
**device** workflow builds the handheld game (Debian 11, aarch64). The **datapack** workflow
builds `data/`. The on-device probe is only in that device-workflow artifact
(`FlightSimProbe.sh` and `flightsimprobe/`), not in a release zip.

## Roadmap

Open work and known issues: [ROADMAP.md](ROADMAP.md).

## Contributing

Contributions are welcome. Read [CONTRIBUTING.md](CONTRIBUTING.md). Every outside contribution
comes in as a fork and a pull request, CI has to pass (including the device workflow), and the
owner reviews and approves it before merge. Also see [CLAUDE.md](CLAUDE.md),
[flightsim/docs/CONVENTIONS.md](flightsim/docs/CONVENTIONS.md) and
[flightsim/docs/WORK_PACKAGES.md](flightsim/docs/WORK_PACKAGES.md). Contributions are accepted
under Apache-2.0.

Source and the on-device port both live under `flightsim/` so the card layout does not change
between versions.

## Licence

The code is licensed under the [Apache License 2.0](LICENSE). Forks and redistributions keep the
copyright notice and the [NOTICE](NOTICE) file. JSBSim (LGPL-2.1) and SDL2 (zlib) keep their own
licences. The GPWS and radio voice clips were made with CMU Flite (Flite's BSD-style licence, see
NOTICE); Flite itself is not shipped. Data packs carry their sources' terms in `ATTRIBUTION.txt`
(Copernicus DEM, ESA WorldCover, OurAirports, FAA NASR and CIFP, the FAA Daily Digital Obstacle
File, OpenStreetMap taxiways and aprons under ODbL, and WMM).

## Author and support

Made by **Zack Martin** ([@zackm-780](https://github.com/zackm-780)).
If you enjoy it and want to support the work: [buymeacoffee.com/zackm](https://buymeacoffee.com/zackm).

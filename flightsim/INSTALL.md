# Install Pocket Vectors on the Anbernic RG40XXH (stock OS)

Pocket Vectors is a first-person flight sim for the RG40XXH stock OS (64-bit, SDL2). PortMaster
is optional; the launch script works with or without it.

The ports folder on the card is `Roms/PORTS` (the stock OS shows it as `/mnt/sdcard/Roms/PORTS`).

## 1. New install (start here)

Download these two files from the newest release,
[v1.2.1](https://github.com/zackm-780/pocket-vectors/releases/tag/v1.2.1):

- `pocket-vectors-v1.2.1-game.zip`: unzip it **into** `Roms/PORTS`, so that `FlightSim.sh` and
  `flightsim/` sit directly in that folder.
- `pocket-vectors-v1.2.1-data-pdx_oth.zip`: the Pacific Northwest data pack (`pdx_oth`). Unzip it
  and copy the `data/` folder inside it into `Roms/PORTS/flightsim/`.

Some unzip tools (Windows "Extract All", macOS Archive Utility) create a folder named after the
zip. If that happens, open that folder and move what is inside it to the right place. Do not put
the script and `flightsim/` in a folder under `Roms/PORTS`.

For a single zip, take **`pocket-vectors-1.0.0-Roms-PORTS.zip`** (about 125 MB, the game and the
pack together) from the
[1.0 release](https://github.com/zackm-780/pocket-vectors/releases/tag/v1.0.0), unzip it into
`Roms/PORTS`, then update the game as in section 2. Its data pack has no SIDs or STARs.

In Ports, launch `FlightSim` (Pocket Vectors; the launch script is `PocketVectors.sh` from 1.2.2).
Exit with **Select + Start**.

`flightsim/libs.aarch64/libJSBSim.so.1` must stay a normal file (about 4.3 MB), not a shortcut.
The zips are built that way because FAT/exFAT cards cannot store symlinks.

## 2. Updating later

**From 1.0 to 1.1 or later:** download `pocket-vectors-vX.Y.Z-game.zip` from the newest release,
unzip it into `Roms/PORTS` and merge the folders (your `conf/` and `data/` stay). **1.2.2 renames the
launch script** to `PocketVectors.sh`, so the Ports menu shows "PocketVectors" with box art. 1.2.2 is
on `main` only, not in a release. Once `PocketVectors.sh` is in `Roms/PORTS`, delete the old
`FlightSim.sh`, or the game is listed twice. Do not delete it before that: it is then the only
launcher. On the stock OS
the box art goes into `Roms/PORTS/Imgs/PocketVectors.png` the first time the game starts. If you created
`flightsim/conf/controls.ini` for the 1.0 A/B workaround, delete it: from 1.1 the defaults match
the printed labels. Changes per version are in [CHANGELOG.md](../CHANGELOG.md).

The 1.0 release also carries two smaller zips, for when you do not want to copy everything again:

- **Game only** (`pocket-vectors-1.0.0-game.zip`): unzip into `Roms/PORTS`. It is `FlightSim.sh`
  and `flightsim/` without `data/`. On Windows, copying over the existing folder keeps
  `flightsim/data/` and `flightsim/conf/`. macOS Finder "Replace" deletes the old folder first,
  so copy `data/` back afterwards (or use the combined zip).
- **Data only** (`pocket-vectors-1.0.0-data-pdx_oth.zip`): unzip it and copy the `data/` folder
  inside it to `Roms/PORTS/flightsim/`, so you get `Roms/PORTS/flightsim/data/terrain/` and
  `Roms/PORTS/flightsim/data/nav/`.

v1.2.0 and v1.2.1 also attach `pocket-vectors-vX.Y.Z-data-pdx_oth.zip`, a pack built with
SIDs and STARs. To get them on an existing install, copy its `data/nav/` folder over
`flightsim/data/nav/` (the SIDs and STARs are there), or replace the whole `data/` folder.

The next release is planned to attach one pack, **Seattle to San Francisco**:
`pocket-vectors-vX.Y.Z-data-sea_sfo.zip` (about 1.3 GB unpacked), and
`pocket-vectors-vX.Y.Z-Roms-PORTS.zip` (the game with it, for a new install). It covers KSEA, KPDX,
KEUG, KOTH, KSFO and the fields between, including all of the Pacific Northwest pack. A `pdx_oth`
pack keeps working; to move to the bigger pack, copy its whole `data/` folder over
`flightsim/data/`. The pack's `REGION.txt` names its box and main airports.

To keep the pack somewhere else on the card, set `data_dir` in `flightsim/conf/settings.ini`
(created on first launch).

## 3. Assembling a ports zip

v1.2.0 and v1.2.1 attach a **game-only** zip (`FlightSim.sh` and `flightsim/`, no probe and no
terrain) and a `pdx_oth` data zip. v1.1.0 is a tag without a release. From the next tag the release
workflow is set to attach the game zip (with `PocketVectors.sh`), the `sea_sfo` data zip and one zip
of both. `flightsim/tools/sdcard/make_sdcard_zip.py` (Python 3.8 or newer, standard
library only) merges a game zip with one or more data packs and optional `.fms` files:

```bash
python3 flightsim/tools/sdcard/make_sdcard_zip.py \
  --game pocket-vectors-vX.Y.Z-game.zip \
  --data pdx_oth.zip \
  --plan KPDX-KOTH.fms \
  --out ports.zip
```

`--game` and `--data` accept a zip or a folder. A single wrapper folder around the game is
unwrapped. Repeat `--data` to merge packs (later packs replace earlier files) and `--plan` for
each flight plan. The script refuses a symlink `libJSBSim.so.1`, a missing binary, or a pack
without `data/terrain` and `data/nav/nav.ini`, and it writes `.sh` files with LF line endings.
Unzip `ports.zip` into `Roms/PORTS` the same way as the 1.0 zip. The probe is not copied.

## 4. Flight plans

X-Plane `.fms` version 1100 files belong in `flightsim/data/plans/` (the script's `--plan`
flag puts them there). SimBrief and Little Navmap export this format. List every waypoint in
the file: the game reads an airway name but flies direct between the points that are written.
An approach uses the ARINC name without `RW`, for example `I28L` for the ILS to 28L. Sample
plans in the game: `assets/plans/KPDX-KOTH.fms`, `KOTH-KPDX.fms`, and `XTST-pattern.fms`.

In the game, New flight then Flight plan loads a file or builds a quick plan from the departure
airport to a destination runway (direct only) and can attach
an approach. Format notes: `src/nav/README_FMS.md`.

## 5. More regions

A release's game zip has no terrain or nav database, and its data pack covers one region. For
another region, build a pack and keep its
`ATTRIBUTION.txt`. Copernicus DEM is free for worldwide use with the notice in that file. ESA
WorldCover is CC BY 4.0.

- From the Actions tab, run the **datapack** workflow. Presets: `pdx_oth` (Portland to the
  coast), `sea_sfo` (Seattle to San Francisco; set **coarse_bbox** to `-129,34,-114,51`),
  `bayarea`, `mthood`, `tam_diablo`. Set **bbox** to `west,south,east,north` for a
  custom box (that replaces the preset). The artifact is kept 30 days. Unzip it once and pass
  the folder, or a zip of it, to `--data`.
- Locally: `tools/datapack/build_datapack.sh --out /path/to/pack --preset bayarea`, or
  `--bbox -122.5,37.2,-121.5,38.2`. See `tools/datapack/README.md`.

## 6. If something goes wrong

Read `flightsim_launch_log.txt` next to the launch script (`PocketVectors.sh`, or `FlightSim.sh`
on v1.2.1). Its `candidate` lines list every folder
the script checked for `flightsim.aarch64`, and `GAMEDIR=` shows the folder it used. The game
also writes `flightsim/conf/log.txt`.

## Buttons

On the RG40XXH the defaults match the printed labels: A is gear, B is brakes (double-tap for the
parking brake), X cycles the speedbrake, Y cycles the HUD, Select opens the map, Start pauses, and
Select+Start quits. The Menu key also acts as Select. L3 cycles the world overlay presets AUTO,
ROUTE+PATH, AIRPORTS, ALL and OFF. AUTO, the default (1.4, on `main`), shows the route and vertical
path at the FULL HUD level only, with airports and runway outlines off; in v1.2.1 every layer starts
off. The pause menu and Settings turn them on too. R3 is not used in flight (the click jolts
the rudder).

**Other devices:** if A and B (or X and Y) come out swapped, or Select does nothing, create
`flightsim/conf/controls.ini` (plain text; the game reads it and does not overwrite it). A label
may list several SDL buttons, separated by commas. Example for a layout where the face buttons are
swapped and Select is `back`:

```ini
[device_labels]
a = b
b = a
x = y
y = x
select = back, guide
```

You can also rebind one action, for example a `[pad.base]` section with `GearToggle = a`. See the
comments in `flightsim/assets/controls_default.ini` and `docs/CONTROLS.md`.

The frame rate was measured on the handheld: 1.2.1 at MED gave about 59 fps in the cockpit, and
30 to 40 under an overcast layer (docs/DEVICE.md section 3). To see it, turn on Settings → SHOW
FPS (or set `show_fps = true` under `[settings]` in `flightsim/conf/settings.ini`). The frame rate
then shows at the top left, and `flightsim_launch_log.txt` gets a line every second. The log also gets a
timing table per view whether SHOW FPS is on or not (docs/DEVICE.md section 6). If the game feels
slow, try Settings → GRAPHICS QUALITY LOW (coarser terrain, no terrain detail noise).

## Linux / SD-card notes

- The card is usually FAT32 or exFAT. The release zips contain only real files (no symlinks) and
  the launch script uses LF line endings. Do not edit that script in Notepad (CRLF breaks
  `#!/bin/bash`).
- FAT often drops the executable bit. The launcher starts the binary via
  `/lib/ld-linux-aarch64.so.1` when needed.
- Needs a **64-bit** userspace with SDL2 (`libSDL2-2.0.so.0`). Some stock OS releases are 32-bit;
  the launch log checks this (`LONG_BIT`, presence of `/lib/ld-linux-aarch64.so.1`).

## Building it yourself

The git repository holds source only. The **device** workflow builds the handheld game, and the
**datapack** workflow builds a `data/` folder from public sources. Those Actions artifacts expire;
the release zips above do not. Testers who want the on-device probe still use the device
workflow's `flightsim-sdcard-PORTS` artifact (`FlightSimProbe.sh` and `flightsimprobe/`). See
`docs/BUILD_AND_DEPLOY.md`.

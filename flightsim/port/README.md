## Notes

Thanks to the [JSBSim team](https://github.com/JSBSim-Team/jsbsim) for the open-source flight dynamics
model that flies every aircraft here, to the SDL project, and to the OurAirports, Copernicus DEM and FAA
data providers behind the real-world scenery and airports.

Pocket Vectors is an experimental port. It needs a **data pack** (terrain tiles, airports, navigation
data): the GitHub releases up to v1.2.1 carry a Pacific Northwest pack (`pdx_oth`), later ones are
planned to carry a Seattle to San Francisco pack (`sea_sfo`) that covers it, and the project's offline
tools build others (see `flightsim/docs/DATA.md`). Copy the pack to `flightsim/data/`, or set `data_dir` in
`flightsim/conf/settings.ini`. The launch script is `PocketVectors.sh`; if an older `FlightSim.sh` is
still next to it, delete that one.

On a new device, run the **Flight Sim Probe** port first: it measures the device and writes
`probe_report.txt`. Releases do not carry the probe; it is in the artifacts of the `device` workflow.

## Controls

The full mapping is in `flightsim/docs/CONTROLS.md` in the project. Exit the game with **Select + Start**.
Remaps are stored in `flightsim/conf/controls.ini`.

## Compile

The device build runs in a Debian 11 (glibc 2.31) container with an aarch64 cross compiler.

    git clone <this repository>
    cd pocket-vectors/flightsim
    tools/build_device.sh        # writes dist/flightsim-portmaster.zip

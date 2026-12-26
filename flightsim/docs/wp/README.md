# Work board: after 1.0

This folder is the plan for everything after Pocket Vectors 1.0. Each work package is one **card**
(`<ID>.md`) that one agent or one person can finish in one pull request. A card carries everything
its builder needs: why, what to read, which paths it owns, the steps, the acceptance list and the
checks for the handheld. Waves 0–5 stay in [../WORK_PACKAGES.md](../WORK_PACKAGES.md) as history.

**State on 2026-11-06.** The owner put Wave 6 of [../WORK_PACKAGES.md](../WORK_PACKAGES.md)
(I2, N7, V1, W7, N8, S2, F6, plus X3) into 1.2. That finished N7, N9 (Wave 6 calls it N8), W7, X3b,
part B of S2 and most of X3a here; their `Status:` lines say so. The external chase view (V1) is
in 1.2 too. The 2026-11-05 device session (the DEVICE.md §6 timing run) gave T2's frame numbers:
MED holds 30 fps in the cockpit, LOW 60 (DEVICE.md §3). The PR #11 checklist runs alongside the
1.2.0 release PR (#12), which adds the session's fixes and S2 part A (WORK_PACKAGES I3). The owner ships 1.2 now (**v1.2.0**)
and takes **X3c next as 1.2.1** (HUD CPU, the GPU clock in the log, MED toward 60). **2026-11-08:**
v1.2.0 and v1.2.1 are released. X3c (#13, 1.2.1) is device-tested: MED 59 fps in the cockpit,
HUD 3.2 ms. A small packaging PR (#14, 1.2.2) renames the launch script to `PocketVectors.sh` and
adds box art. **1.3** (2026-11-08, on `main`, the owner tags `v1.3.0` once `main` is stable): the
owner's flight director, plan-screen and runway-intersection bugs, W1b (#15, extended to smooth
crossings), U2 (#16, the flight log) and N10 (#19, fly-by arcs); planned as 1.2.3 and 1.2.4.
**Taxiways** (W8a #23, W8b #24, W8c #25; owner, 2026-11-08) are in **1.3.0** too, with a data
pack that carries them on the release; the owner device-checks `main` and tags it. There is no
`v1.3.0` tag or GitHub Release. **1.4** (2026-11-09) is the owner's handling, HUD and
flight-plan list: F5, H9, F8, F9, H10, F10, N11a and N11b, plus F11 (nose-wheel steering, added the
same day) and N10b (arcs at every fly-by turn, from the owner's 2026-11-10 device feedback) (phase
1.4 below). **2026-11-10:** every 1.4 card is merged (#31–#42), and the 1.4.0 release prep makes the
Seattle to San Francisco pack the release's only pack; the owner device-checks `main` and tags
`v1.4.0` (there is no `v1.3.0` tag yet either); N8 and H8 stay in
phase 3 until the owner adds them. The phases below are the original plan; take the open cards in that order.

**2026-12-26:** every build card of 1.5, 1.6 and 1.7 is merged (#45–#64) and on `main`, not
tagged. Open are the device sessions [T4](T4.md) and [T5](T5.md). The newest release is `v1.2.1`.

**2026-12-25:** the owner said yes to OD8, so A9 (a tower that answers the player) is built in 1.6, before
the device session T5.

**2026-12-23:** the owner's next list, planned as phases 1.5 (quick wins), 1.6 (traffic, collisions
and radio) and 1.7 (places and sounds). See **Next up** right below.

- **Builders** read [BUILDER.md](BUILDER.md) and their card. Nothing else up front.
- **The orchestrator** runs `/wp-orchestrate` ([../../../.claude/skills/wp-orchestrate/SKILL.md](../../../.claude/skills/wp-orchestrate/SKILL.md)).
- **The owner** runs the device sessions (T1, T2, T3, T4, T5) on `main`, answers the decisions below, and
  tags releases once `main` is stable. Pull requests merge once their checks are green (owner,
  2026-11-08).

## Next up: one session per card, in this order

Owner, 2026-12-23: quick wins first, then make the world feel alive; one new session for each
feature. Start the next one when the one before is merged. The cards share files, so two at a time
would collide.

2026-12-26: every build card in the table is merged. Only T4 and T5 are open, and A2's frame-rate
check on the handheld.

| # | Card | What the player gets | State |
|---|---|---|---|
| 1 | [U3](U3.md) | Choose the time of day, weather and wind; the sun moves | merged |
| 2 | [U4](U4.md) | Fast-forward with L2 + X, back to normal speed by itself before it matters | merged |
| 3 | [U5](U5.md) | Resume in the air where you stopped, even after Select + Start | merged |
| 4 | [U1](U1.md) | Quick Flight, a landing score, and "fly it again" | merged |
| 5 | [U6](U6.md) | Ten short challenges with medals, and a random landing | merged |
| 6 | [T4](T4.md) | **Owner:** try it on the handheld (the tag is the owner's call) | open |
| 7 | [A1](A1.md) | Traffic exists: a fixed pool that appears and leaves out of sight (not drawn yet) | merged |
| 8 | [A2](A2.md) | See traffic: aircraft, distant dots, lights, map symbols. **Owner:** a short frame-rate check | merged; check open |
| 9 | [A3](A3.md) | Hitting an aircraft is a crash; a traffic alert; traffic that gives way | merged |
| 10 | [A4](A4.md) | Real towers, hours, frequencies and pattern sides; call signs | merged |
| 11 | [A5a](A5a.md), [A5b](A5b.md) | Arrivals, departures and pattern traffic that make room for you | merged |
| 12 | [A6](A6.md) | Taxiing and parked aircraft | merged |
| 13 | [A7](A7.md) | Radio calls as text, each one checked against what is happening | merged |
| 14 | [A8](A8.md) | Radio voices | merged |
| 14b | [A9](A9.md) | A tower that sees you and answers when you call it (L2 + A) | merged |
| 15 | [T5](T5.md) | **Owner:** traffic on the handheld (the tag is the owner's call) | open |
| 16 | [W9a](W9a.md) | Obstacle data in the pack (FAA) | merged |
| 17 | [W9b](W9b.md) | Skylines, masts and wind turbines, lit at night | merged |
| 18 | [S3](S3.md) | Rolling, braking and rain sounds | merged |
| 19 | [W10](W10.md) | Rain you can see, and a landing light | merged |
| 20 | [W9c](W9c.md) | City blocks where the map says city | merged |

**The prompt for a session** (change the card):

```text
Build card flightsim/docs/wp/<ID>.md, following flightsim/docs/wp/BUILDER.md. When its acceptance list
is met, open the pull request, and merge it once every check is green.
```

That sentence replaces BUILDER.md §4 step 4 ("don't wait for CI, and don't merge") for that session.
In a cloud session, use the branch the session gives you instead of the card's `wp/` branch name.
**Who does what** (owner, 2026-12-23): the strongest model, at extra effort, supervises, decides and
audits; a mid-tier model at medium effort, as subagents, does the long tasks that need little
judgement (building, test runs, data checks, repetitive edits).

## Why the work is split this way

An agent pays for its whole context on every turn. The old reading list (CLAUDE.md, PLAN,
ARCHITECTURE, CONVENTIONS, WORK_PACKAGES and the specs) is about 170 KB, roughly 45k tokens,
and every builder carried it through every one of its turns. A card plus the sections it names is
under 10k. The planning (reading code, choosing files and anchors) happens once, when the card is
written, so builders don't have to explore.

| Role | Who | Reads | Never |
|---|---|---|---|
| Planner | The strongest model, high effort, in its own session | Code and specs, to write or refine cards | Builds features |
| Orchestrator | The strongest model, in a short session per round | This board, card `Status:` lines, branch names, PR states, builders' reports | Code, diffs, build logs, specs |
| Builder | A mid-tier coding model, background, own git worktree, no nested agents | BUILDER.md, its card, the sections the card names | Other cards, whole spec docs, Docker/device builds |
| Reviewer (optional, for `Effort: high` cards) | A mid-tier model, read-only | The PR diff and the card's acceptance list | Anything else |
| Owner | You | Reports, `main` on the handheld, releases | |

State lives in the repo (card `Status:` lines, `wp/<ID>-*` branches, PRs), not in a chat. Any
session can be thrown away and a fresh one picks up from the board.

## Phases and gates

| Phase | Cards | Runs in parallel | Gate to leave the phase | Release |
|---|---|---|---|---|
| 1 | T1 (owner), R2, P1b, X3a | P1b and X3a together; T1 any time | T1 done (there is no v1.1.0 release to test; see the card) | `v1.1.0` tagged from R2; no GitHub Release (the build failed) |
| 2 | X3b, N7, S2, X5, F5, W1b, U1 | At most 3 builders; never two cards that share a hot file (below) | Every phase-2 card merged | none |
| 2b | T2 (owner, done 2026-11-05), then X3c (refined 2026-11-07: parts A–E, one pull request) | | v1.2.0 ships first (owner, 2026-11-06); X3c meets the 30 fps floor, moves MED toward 60 and shows the flight data in the chase view | owner tags **v1.2.0**, then **v1.2.1** for X3c |
| 2c | N10 (owner, 2026-11-08: arcs between GPS legs) | alone: it shares `Autopilot.cpp` and the navigator with the 1.3 fixes | N10 merged | in **v1.3.0** |
| 3 | N8, N9, H8, W7, R3, U2, T3 (owner) | Same rule as phase 2. H8 is an outline: a planner session refines it first. (H9 moved to 1.4) | T3 done | after 1.4 (1.3 went onto `main` early, 2026-11-08; 1.4 is the owner's list) |
| 1.4 | F5, then H9; F8, F9, H10, F10, F11, N11a, N11b (owner's list, 2026-11-09), N10b (2026-11-10) | F5 first, H9 after it. N10b after N11b (the navigator). H10 and N11a can run beside F5 or H9. F8 waits for F5 (profiles, fleet tests), F9 for F8 (profiles), F10 for H9 and F9 (`HudLogic.*`, `PilotControls.*`), F11 for F9 (profiles, `FlightModel.cpp` with F5), N11b for N11a and H10 (settings rows in `FlightScreens.cpp`, `App.cpp`). Never N11a or N11b beside N8 or N10 | every 1.4 card merged, then the 1.4.0 release-prep PR (both done) | not tagged; the owner decides the tag |
| 1.5 | U3, U4, U5, U1, U6, then T4 (owner) (quick wins, owner 2026-12-23) | one at a time: they all change `App.cpp` or `SetupScreens.cpp` | T4 done (open; the cards are merged) | not tagged; the owner decides the tag |
| 1.6 | A1 to A9, then T5 (owner) (traffic, collisions, radio; [../TRAFFIC.md](../TRAFFIC.md)) | one at a time, except that A4 can run beside A2. A2's frame-rate check on the device before A5b | T5 done (open; the cards are merged) | not tagged; the owner decides the tag; needs a rebuilt data pack |
| 1.7 | W9a, W9b, S3, W10, W9c (places and sounds) | W9a can run beside anything; S3 after A8, then W10; W9c last (`App.cpp`; owner, 2026-12-25: it no longer waits for W9b's device numbers) | every card merged (done) and device-checked (open) | not tagged; the owner decides the tag |
| 4 | W8a, W8b, W8c (owner, 2026-11-08: taxiways; [../TAXIWAYS.md](../TAXIWAYS.md)) | one at a time: each needs the one before | W8c merged and device-checked | in **v1.3.0** (owner, 2026-11-08) |

## Cards

| ID | Title | Phase | Depends | Effort | Who | Hot files |
|---|---|---|---|---|---|---|
| [T1](T1.md) | Device session 1: confirm the post-1.0 build | 1 | none | | owner, then builder writes up | `docs/DEVICE.md` |
| [R2](R2.md) | Version 1.1.0 and release notes | 1 | none | medium | builder | `release.yml`, `CMakeLists.txt` |
| [P1b](P1b.md) | Probe prompts and tool detection in the launch log | 1 | none | medium | builder | `port/PocketVectors.sh` |
| [X3a](X3a.md) | Frame timing breakdown and a bench run | 1 | none | high | builder | `App.cpp`, `Cli.*` |
| [X3b](X3b.md) | Quality presets (wire `graphics_quality`) | 2 | X3a, T1 | high | builder | `App.cpp`, `Settings.*`, `FlightScreens.cpp` |
| [N7](N7.md) | Go-around (TOGA) and FLC | 2 | none | high | builder | `core/AutopilotState.h`, `core/Actions.h`, `controls_default.ini` |
| [S2](S2.md) | Audio: no crackle, voice callouts | 2 | none (part B: OD1) | medium | builder | `App.cpp`, `Settings.*`, `FlightScreens.cpp` |
| [X5](X5.md) | Live METAR at launch | 2 | P1b + one device launch log, OD4 | medium | builder | `port/PocketVectors.sh`, `Settings.*`, `FlightScreens.cpp` |
| [F5](F5.md) | Stall warning by flap setting | 1.4 | none | medium | builder | `core/AircraftProfile.h`, `assets/aircraft/*.ini`, `tests/fleet/`, `HudLogic.*` |
| [W1b](W1b.md) | Runways flush with the terrain at KPDX | 2 | none | high | builder | `src/world/terrain/` |
| [U1](U1.md) | Quick flight, landing score and debrief | 1.5 | U3 | high | builder | `App.cpp`, `SetupScreens.cpp`, `FlightScreens.cpp`, `FlightLog.*`, `Settings.*` |
| [T2](T2.md) | Device session 2: phase-2 build and frame numbers | 2b | phase 2 merged | | owner, then builder writes up | `docs/DEVICE.md` |
| [X3c](X3c.md) | Device tuning (HUD CPU, GPU clock, MED toward 60) and flight data in the chase view | 2b | T2 | high | builder | `Renderer2D.*`, `Hud.cpp`, `HudLogic.*`, `TerrainRenderer.*`, `App.cpp`, `FrameStats.*`, `CMakeLists.txt` |
| [N8](N8.md) | Airways in `.fms` plans | 3 | none | medium | builder | `src/nav/Fms*`, `src/nav/FlightPlan*` |
| [N9](N9.md) | SIDs and STARs (done in 1.2) | 3 | N8 | high | builder | `tools/nav/`, `src/nav/Procedures*` |
| [N10](N10.md) | Fly-by turn arcs between GPS legs | 2c | the 1.3 fixes (#17) | high | builder | `src/nav/Navigator*`, `core/NavState.h`, `Autopilot.cpp`, `MapPage*`, `MiniNav*`, `WorldOverlayLogic*` |
| [H8](H8.md) | Map page terrain shading and holds (outline) | 3 | X3c | medium | planner refines, then builder | `src/ui/MapPage*` |
| [W7](W7.md) | Cloud layers (done in 1.2) | 3 | X3c, X5 | high | builder | `src/world/Sky*`, `App.cpp` |
| [R3](R3.md) | More region packs on releases (done in 1.3: `sea_sfo`) | 3 | OD2 | medium | builder | `release.yml`, `README.md` |
| [H9](H9.md) | V-speed and flap bugs on the speed tape | 1.4 | X3c, F5 | high | builder | `Hud.cpp`, `HudLogic.*`, `core/AircraftProfile.h`, `core/AircraftState.h`, `assets/aircraft/*.ini` |
| [F8](F8.md) | PA28 balked landing with full flaps | 1.4 | F5 | medium | builder | `assets/aircraft/*.ini`, `tests/fleet/`, `assets/jsbsim-overlay/`, `assets/help/first-flight.txt` |
| [F9](F9.md) | Pitch handling: stick shaping, trim step and rate, optional aids | 1.4 | F5, F8 | high | builder | `PilotControls.*`, `InputCurves.h`, `ControlsConfig.*`, `controls_default.ini`, `core/AircraftProfile.h`, `assets/aircraft/*.ini`, `tests/fleet/`, `Settings.*`, `FlightScreens.cpp` |
| [H10](H10.md) | Route and path overlays follow the declutter level | 1.4 | none | medium | builder | `WorldOverlayLogic.*`, `Settings.*`, `FlightScreens.cpp`, `App.cpp`, `assets/help/flight-plan.txt` |
| [F10](F10.md) | Armed speed brakes (auto deploy on touchdown) | 1.4 | none (board: after H9, F9) | medium | builder | `core/ControlInputs.h`, `PilotControls.*`, `Simulation.*`, `Scenario.*`, `HudLogic.*`, `App.cpp` |
| [F11](F11.md) | Nose-wheel steering for taxiing | 1.4 | none (board: after F5, F8, F9) | high | builder | `FlightModel.cpp`, `assets/aircraft/*.ini` |
| [N11a](N11a.md) | Plan edits: the navigator rules and their tests | 1.4 | none | high | builder | `src/nav/FlightPlan*`, `src/nav/Navigator*`, `src/nav/PlanEdit*`, `docs/NAVIGATION.md` |
| [N11b](N11b.md) | Plan edits on the screens: Direct-To, new destination, prompts, messages and undo | 1.4 | N11a | high | builder | `PlanScreens.cpp`, `FlightScreens.cpp`, `SetupScreens.cpp`, `FlightSetup.*`, `App.cpp`, `core/Actions.h`, `controls_default.ini`, `assets/help/flight-plan.txt` |
| [N10b](N10b.md) | Arcs at every fly-by turn (IF in mid-plan, DF, straight CF) | 1.4 | N10, N11b | high | builder | `src/nav/FlyBy*`, `src/nav/Navigator*` |
| [U2](U2.md) | Flight log | 3 | none | medium | builder | `App.cpp`, `SetupScreens.cpp` |
| [T3](T3.md) | Device session 3: phase-3 build | 3 | phase 3 merged | | owner | `docs/DEVICE.md` |
| [U3](U3.md) | Flight conditions: time, weather and wind on NEW FLIGHT | 1.5 | none | medium | builder | `SetupScreens.cpp`, `FlightSetup.*`, `Scenario.*`, `App.cpp` |
| [U4](U4.md) | Time acceleration | 1.5 | none (board: after U3) | high | builder | `App.cpp`, `Simulation.*`, `core/Actions.h`, `controls_default.ini`, `HudLogic.*` |
| [U5](U5.md) | Resume where you left off | 1.5 | none (board: after U4) | high | builder | `App.cpp`, `Simulation.*`, `Scenario.*`, `SetupScreens.cpp` |
| [U6](U6.md) | Challenges | 1.5 | U1, U3 | medium | builder | `SetupScreens.cpp`, `MenuSystem.*`, `App.cpp` |
| [T4](T4.md) | Device session, quick wins | 1.5 | U1, U3 to U6 merged | | owner, then builder writes up | `docs/DEVICE.md` |
| [A1](A1.md) | Traffic core: aircraft that exist, move, appear and leave | 1.6 | none (board: after 1.5) | high | builder | `src/traffic/`, `Simulation.*`, `Scenario.*`, `Settings.*` |
| [A2](A2.md) | Draw traffic: models, distant dots, lights, map symbols | 1.6 | A1 | high | builder | `App.cpp`, `MapPage.*`, `MiniNav.*` |
| [A3](A3.md) | Collisions, the traffic alert, and traffic that gives way | 1.6 | A2 | high | builder | `src/traffic/`, `FlightModel.*`, `HudLogic.*`, `App.cpp` |
| [A4](A4.md) | Airport operations data and call signs | 1.6 | A1 | medium | builder | `tools/nav/`, `src/nav/NavDb*`, `core/NavTypes.h` |
| [A5a](A5a.md) | What the player is doing, and the runway book | 1.6 | A3, A4 | high | builder | `src/traffic/` |
| [A5b](A5b.md) | Airports in use, and room for the player | 1.6 | A5a, A2's device check | high | builder | `src/traffic/`, `Simulation.*` |
| [A6](A6.md) | Taxiing and parked aircraft | 1.6 | A5b | high | builder | `src/traffic/`, `TrafficRenderer.*` |
| [A7](A7.md) | Radio calls as text | 1.6 | A5b (board: after A6) | high | builder | `src/traffic/`, `App.cpp`, `Settings.*`, `FlightScreens.cpp` |
| [A8](A8.md) | Radio voices | 1.6 | A7 | high | builder | `src/audio/`, `App.cpp`, `Settings.*` |
| [A9](A9.md) | A tower that sees you | 1.6 | A8, OD8 | high | builder | `src/traffic/`, `core/Actions.h`, `controls_default.ini`, `App.cpp`, `Settings.*`, `FlightScreens.cpp`, `src/audio/` |
| [T5](T5.md) | Device session, traffic and radio | 1.6 | A1 to A9 merged | | owner, then builder writes up | `docs/DEVICE.md` |
| [W9a](W9a.md) | Obstacle data: towers, buildings and wind turbines | 1.7 | none | medium | builder | `tools/nav/`, `tools/datapack/` |
| [W9b](W9b.md) | Draw landmarks, with lights at night | 1.7 | W9a, T5 | high | builder | `App.cpp`, `RenderQuality.*` |
| [W9c](W9c.md) | City blocks where the map says city | 1.7 | W9b | high | builder | `App.cpp`, `RenderQuality.*`, `FrameStats.*`, `LandmarkMesh.cpp` |
| [S3](S3.md) | Sounds of the ground and the weather | 1.7 | none (board: after A8) | medium | builder | `src/audio/`, `WeatherMetar.*`, `Scenario.*` |
| [W10](W10.md) | Rain you can see, and a landing light | 1.7 | S3 | medium | builder | `AirportRenderer.cpp`, terrain shader, `Atmosphere.*`, `App.cpp` |
| [W8a](W8a.md) | Taxiways from OpenStreetMap: extraction, pack format, loader | 4 | OD6 | high | builder | `tools/nav/`, `tools/datapack/`, `datapack.yml`, `src/nav/NavDb*`, `core/NavTypes.h` |
| [W8b](W8b.md) | Smooth ground under taxiways and aprons (FlattenSet grid index) | 4 | W8a, W1b | high | builder | `src/world/terrain/`, `src/world/TaxiwayGeometry.*`, `src/world/AirportGeometry.*`, `TerrainRendererLod.cpp` |
| [W8c](W8c.md) | Draw taxiways and aprons | 4 | W8b | high | builder | `src/world/TaxiwayGeometry.*`, `src/world/AirportGeometry.*`, `src/world/AirportRenderer.*`, `src/ui/HelpPages.cpp`, `src/app/Scenario.*` |

**Hot files.** Two cards in flight at the same time must not share an entry in the Hot files
column. Settings rows (`Settings.*`, `assets/settings_default.ini`, `FlightScreens.cpp`) count as
one hot file. Phase 2 can start with X3b, N7 and F5 together, then W1b, then S2, X5 and U1 as
the hot files free up. Added 2026-11-07: H9 shares `core/AircraftProfile.h` with F5 (it waits for
it anyway) and `Hud.cpp` / `HudLogic.*` with X3c; U2 shares `App.cpp` and `SetupScreens.cpp` with
U1, so those two never run together. Added 2026-11-08: N10 shares `MapPage*` with H8, and the navigator and
`core/NavState.h` with any nav card. W8a, W8b and W8c run one at a time; W8b shares
`src/world/terrain/` with W1b (done) and `TerrainRendererLod.cpp` with X3c (done), W8c shares
`AirportGeometry.*` with W8b, and W8a shares `core/NavTypes.h` and `src/nav/NavDb*` with N8 and N9. Added
2026-11-09 (1.4): F5, H9, F8 and F9 share `assets/aircraft/*.ini` (and F5, F8, F9 `tests/fleet/`),
so they run in that order (F11 after them, and it shares `FlightModel.cpp` with F5); F9 and F10 share `PilotControls.*`; H9, F5 and F10 share `HudLogic.*`;
H10, F9 and N11b share the settings rows (`FlightScreens.cpp`) and `App.cpp` with F10; N11a and
N11b share the navigator with N8 and N10 and the plan screens with each other. Added 2026-11-10:
N10b shares `src/nav/FlyBy*` with N10 (done) and the navigator with N11a and N11b, so it runs after
N11b. Added 2026-12-23 (1.5 to 1.7): follow **Next up**; nearly every one of those cards changes `App.cpp`. The exceptions: A4 can run beside A2, and W9a beside
any card but A4 (both change `tools/nav/`).

**Status values** (first line of each card): `ready`, `owner`, `blocked (<on what>)`,
`outline (planner refines)`, `done (<PR>)`. A card is taken when an `origin/wp/<ID>-*` branch
exists. The builder sets `done` in its own pull request, so the merge marks it done.

## Owner decisions

| # | Decision | Blocks | Default if you say nothing |
|---|---|---|---|
| OD1 | Where the voice callout clips come from: your own recordings, a CC0 clip set, or offline text-to-speech whose output licence allows redistribution | S2 part B | Shipped in 1.2 with offline text-to-speech, CMU Flite (PLAN D22, S2); owner to confirm |
| OD2 | Attach more prebuilt region packs (bayarea, mthood, tam_diablo) to releases | R3 | **Answered 2026-11-09:** the release also attaches the `sea_sfo` pack (Seattle to San Francisco, which holds `pdx_oth` and most of `bayarea`) |
| OD3 | Add Quick Flight and landing scores (a suggestion, not in PLAN.md) | U1 | **Answered 2026-12-23: yes** (the owner's quick-wins list) |
| OD4 | Fetch METARs over Wi-Fi at launch | X5 | Off by default, a setting turns it on |
| OD5 | Pin the GPU clock: the 1.2.1 device run read 420 MHz all session (the lowest of 420–648 MHz, `simple_ondemand` governor). The launch script runs as root and could set the devfreq governor to `performance` (or raise `min_freq`) while the game runs, at a battery and heat cost; it would likely lift the 30 fps cases under an overcast layer and in the chase orbit | a launch-script card, not yet written | Leave the governor alone |
| OD6 | Where taxiway geometry comes from: OpenStreetMap (ODbL: attribution, the taxiway layer of the pack shared under ODbL), the X-Plane Scenery Gateway (GPL), or procedural stubs only | W8 | **Answered 2026-11-08: OpenStreetMap** (PLAN.md D23, [../TAXIWAYS.md](../TAXIWAYS.md)) |
| OD7 | Airline call signs: real telephony names ("Alaska 452") with made-up flight numbers, or invented airlines | nothing (A4 ships a file that can be changed any time) | Real names, no liveries or logos |
| OD8 | After hearing A7 and A8 on the device (T5): should the tower talk to you (A9)? | A9 | **Answered 2026-12-25: yes**, with an automatic read back (spoken or silent), no ground calls and no approach controller; built before T5 |
| OD9 | Radio voices: Flite (already cleared, more robotic) or Piper voices listed as CC0 (more natural, licence to be confirmed at the source) | nothing (A8 starts with Flite and asks with samples if it sounds poor) | Flite |

## Not planned

- DHC6 and J3Cub: skipped in F4 (the DHC6 model has no trim; the J3Cub is a tail-dragger
  without flaps).
- External view with simple models: done in 1.2 (Wave 6 V1, PLAN D5a).
- Photoreal scenery, 3D cockpits, multiplayer, failures, and a full ATC with vectors and enroute
  control: PLAN §2 non-goals. (Traffic and its radio calls are in since 2026-12-23, D24, and so is a
  tower that answers the player, A9.)

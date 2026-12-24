# ui/ menus and flight setup (WP H5)

`MenuSystem` is a stack of screens driven by `MenuInput` (the nine menu buttons derived from P2's
`ActionState`: D-pad, A accept, B back, X, Y, Start). `update()` returns a `MenuResult`
(`StartFlight` + a `Scenario`, `ResumeFlight`, `RestartFlight`, `Quit`, a HUD message, a
settings-changed flag); `draw()` paints with `Renderer2D` in its own batch after the HUD. No GL in
the logic: `ListNav`, `OnScreenKeyboard`, `FlightSetup` and the screens are unit tested
(`tests/ui/`). `MapPage*` belongs to H4.

| File | Content |
|---|---|
| `MenuInput.h`, `ListNav.*` | input reduction, list selection with wrap, disabled rows and scrolling |
| `OnScreenKeyboard.*` | character grid (A to Z, 0 to 9): D-pad moves, A types, B deletes (cancels when empty), X space, Y letters/digits, Start done |
| `FlightSetup.*` | selections to `Scenario`; discovery of aircraft profiles (`assets/aircraft/*.ini`) and `.fms` files (`data/plans`, `assets/plans`); airport search ordering; runway and approach lists |
| `FlightConditions.*` | the CONDITIONS choices (time of day, weather, wind) to `Scenario` fields and back (`[conditions]`), SURPRISE ME, and the clock that moves the sun (U3) |
| `MenuSystem.*` | screen stack, deferred navigation, canned screens (`--menu`), start / restart / quit results |
| `SetupScreens.cpp`, `PlanScreens.cpp`, `FlightScreens.cpp` | main menu, new flight hub, aircraft, airport search, runway, start type, plan, plan files, approach; settings, pause menu, in-flight flight plan, radio log |
| `DebriefScreen.cpp` | the debrief after a landing or a crash (U1), with a challenge's medal (U6) |
| `ChallengeScreen.cpp` | the challenges and RANDOM LANDING (U6) |
| `UiPainter.*` | theme (accent follows the HUD color setting), lists, keyboard, dialogs |

## Flow
* No `--scenario` and no `--resume` on an interactive run (the device launch): main menu with
  `RESUME: C172P, 42 NM TO KOTH` when there is a flight to go on with (U5, `MenuEnv::loadResume`),
  else Fly last flight again (when `<conf>/last_flight.ini` exists), then Quick flight, New flight,
  Challenges, Flight log, Settings, Help, Quit (Challenges is under New flight). Without either,
  Quick flight is the first row. Quick flight (U1,
  `MenuSystem::quickFlightScenario`) is the c172p on a 6 NM ILS final to KPDX 28L, or XTST 27. `--scenario`
  runs go straight into the flight; headless runs never see a menu.
* Debrief (U1, `MenuSystem::openDebrief`, over the flight): the score's five parts with a hint, or
  the crash reason, the flight time and the best score at this runway; Fly it again, Continue (not
  after a crash), New flight, Quit to menu.
* Challenges (U6, `challengeList`): one row per file of `assets/challenges/` with its length and
  best medal (`<conf>/challenges.csv`), dimmed when the data pack lacks an airport, runway or
  approach, and RANDOM LANDING last (`MenuSystem::randomLandingScenario`, with the NEW FLIGHT
  aircraft). The selected row's brief, aircraft, weather and medal scores are under the list; A
  starts it. Its debrief has the medal line and Fly it again, Next challenge, Challenges, Quit to
  menu; B goes to the list.
* New flight hub: aircraft, airport (keyboard search, empty text shows the nearest airports),
  runway (both ends), start (runway, 2 / 6 / 10 NM final, in the air at an altitude), flight plan
  (`.fms` file, or a quick direct plan from the start airport to a destination runway), approach
  (real CIFP first with the procedure title, then synthesized ILS / RNAV / visual). Start (the
  button or the last row) builds the `Scenario`. A plan is written to `<conf>/menu_plan.fms` and
  referenced by `Scenario::planPath` (so Fly last flight again keeps it); a plan-less approach goes in
  `Scenario::approachId` (practice approach at the start runway).
* Pause button: Resume, Flight plan (direct-to a leg or an ident, change or remove the approach,
  re-enter the approach), Restart flight, New flight, Settings, Quit to menu, Quit, Help, Mini nav
  (toggles the HUD inset and writes `hud_mini_nav` in `conf/settings.ini`), Overlays (cycles the
  world-overlay preset and writes the four `overlay_*` flags), Radio log (A7: the last 10 radio
  calls with their sim time, newest first; B goes back, Start resumes). Restart and quits ask
  for confirmation. Select+Start still quits from anywhere (P2).
* Help (main menu and pause menu): live control list from the loaded bindings (one page per layer,
  plus the map and the menus), a button test that can swap A/B or X/Y in `conf/controls.ini`,
  how-to pages from `assets/help/`, and About (credits, build version, data attribution).
* Settings: HUD color, declutter default, pressure units, show FPS, FOV, graphics quality (X3),
  volume, throttle mode, assists, stick sensitivity and expo, traffic and radio chatter. Saved with P3's safe write when the screen is left.

## `--menu <screen[:arg]>` (screenshots and tests)
Opens a screen at startup (works with `--frames` / `--screenshot`, and with `--scenario` for the
screens that sit over a flight): `main`, `setup`, `aircraft`, `airport[:TEXT]` (types TEXT),
`runway[:ICAO]`, `start`, `conditions`, `plan[:FILE]` (loads the plan file, default `KPDX-KOTH`),
`approach[:FILE]`, `settings`, `pause`, `radiolog`, `flightplan`, `confirm`,
N11b's plan edits over a flight: `directto:IDENT` (the search screen's Direct-To, then the flight
resumes with its HUD message), `newdest:ICAO` (the KEEP ROUTE / CLEAR ROUTE prompt) and
`flightplan:newdest:ICAO` (the FLIGHT PLAN screen after a CLEAR ROUTE, with its UNDO row),
`help[:controls[:PAGE]|buttons|howto[:ID]|about]`, `challenges[:ID]` (that one selected). Example:
`flightsim --data-dir data --scenario assets/scenarios/c172_cruise_kpdx_koth_plan.ini --menu pause --frames 5 --screenshot /tmp/pause.png`.

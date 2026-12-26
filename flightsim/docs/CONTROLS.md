# Controls

Owners: P2 (input system and defaults), P3 (persisted remaps), H5 (menu navigation). Physical inputs
are bound to **semantic actions** (`core/Actions.h`). Gameplay code never reads buttons directly.

## 1. RG40XXH physical inputs
D-pad, A, B, X, Y, L1, R1, L2, R2, Select, Start, left stick, right stick, and the Menu key. Volume
and power stay with the OS. This document always means the **label printed on the device**. Bindings
use those labels. SDL names live only in `[device_labels]` in `assets/controls_default.ini`.

Measured on the RG40XXH stock OS (PortMaster gamecontroller mapping, 2026-10-20):

- Printed face labels match SDL GameController names: A = `a`, B = `b`, X = `x`, Y = `y`.
- Select is SDL `guide` (button 6). The Menu key is SDL `back` (button 8).
- L2 and R2 are digital triggers (`lefttrigger` / `righttrigger` jump from 0 to full).
- L3 (left-stick click) is clean. R3 (right-stick click) jolts right stick X by about −0.32, so no
  in-flight layer binds R3 (rudder is on that axis).

The default table is `select = back, guide`. Both the stock-OS Select button and the Menu key
produce Select (map, and Select+Start to quit). Firmwares that report Select as `back` work the
same way.

**Other devices.** If A/B or X/Y come out swapped, or Select does nothing, override `[device_labels]`
in `flightsim/conf/controls.ini`. A label may list several SDL buttons, separated by commas. See
INSTALL.md.

## 2. Flight controls (default)

### Base layer
| Input | Action |
|---|---|
| Left stick | Pitch (Y) and roll (X). Deadzone 0.08 radial; roll expo 0.35 (`[axes] left_expo`), pitch expo 0.6 (`left_pitch_expo`, F9), or the aircraft's own `[controls] pitch_expo` (C172 0.83, PA28 0.6, 737 0.68), so small pitch inputs are gentle while full deflection is still full elevator. |
| Right stick X | Rudder / nosewheel steering. Deadzone 0.12. On the ground below 35 kt (F11) it is a tiller: the nose wheel turns up to the aircraft's tiller limit (light aircraft 30°, airliners 60–78°) and never more than gives 0.3 g at the ground speed, on a curve that keeps small moves small and at a hydraulic rate (light 40°/s, airliners 20°/s). At walking pace an A320 turns on about 20 m, a C172 on 7 m. Above 35 kt the pedal steering fades as before. |
| Right stick Y | **Throttle rate:** push up = increase, pull down = decrease, rate ∝ deflection (full deflection: 0→100% in 2.5 s). Released = hold. An axis-dominance filter suppresses rudder while the stick is mostly vertical. |
| D-pad ↑ / ↓ | Elevator trim nose-down / nose-up (↓ = nose up, like pulling a trim wheel back). F9: a press moves the trim one step (a tap ≈ 30–150 fpm of VS); held past 0.3 s it runs at a steady rate (one second ≈ 150–600 fpm). Step and rate shrink with (Vref / IAS)² above Vref (at least a quarter), so a tap does about the same at any speed; per aircraft `[controls] trim_step_norm` / `trim_rate_norm_per_s`. |
| D-pad ← / → | Flaps up / down one detent |
| A | Gear toggle (ignored with weight on wheels; shows `GEAR LOCKED ON GROUND`) |
| B | **Wheel brakes** (hold). Double-tap B = parking brake toggle. |
| X | Speedbrake/spoilers cycle: retracted → **armed** → 50% → 100% → retracted (F10; aircraft without them show `NO SPEEDBRAKE`). Armed, they deploy fully when the main gear touches down with the thrust at idle (`SPEEDBRAKE DEPLOYED`; with thrust above idle, as soon as it comes back to idle), and stow and disarm when any thrust lever goes past half (`SPEEDBRAKE STOWED`: a go-around). They arm in the air or on the ground; on the ground they wait for a takeoff and the next touchdown. A manual position clears the arm, and X while they are out retracts and disarms. |
| Y | HUD declutter cycle FULL → STD → MIN |
| R2 | Brakes (hold), the same as B. Lets you keep a thumb on the right stick for steering. |
| Select | Map page toggle |
| Start | Pause menu |
| L3 | Cycle the world overlay presets AUTO, ROUTE+PATH, AIRPORTS, ALL, OFF. AUTO, the default, shows route and vertical path at the FULL HUD only; airports and runway outlines are off. |
| Select + Start | **Quit** (PortMaster gptokeyb hotkey) |

### Map page (Select opens it; the sim keeps running)
| Input | Action |
|---|---|
| D-pad ↑ / ↓ | Zoom in / out (2, 5, 10, 20, 40, 80, 160 NM) |
| D-pad ← / → | Previous / next route waypoint (info panel) |
| A | Direct-to the selected waypoint |
| Y | North-up ↔ track-up |
| B or Select | Close the map |

While the map is open, trim, flaps and gear inputs are ignored.

### L1 held: autopilot layer
| Input | Action |
|---|---|
| L1 + A | AP engage / disengage |
| L1 + B | Autothrottle on/off (SPD) |
| L1 + X | HDG mode (pressing again with HDG active → ROL) |
| L1 + Y | NAV ↔ APR (arms LOC/GS when an approach is loaded) |
| L1 + D-pad ← / → | Heading bug −/+ 1° (hold: accelerates to 10°/step) |
| L1 + D-pad ↑ / ↓ | Altitude bug +/− 100 ft (hold: accelerates to 1,000 ft/step) |
| L1 + right stick Y | VS bug (in VS mode) or speed bug (A/T on), rate-based |
| L1 + R2 | ALT hold at the current altitude; pressed again in ALT with the altitude bug more than 100 ft away: VS toward the bug at the default rate (ALT armed) |
| L1 + Select | DIRECT TO NEXT (N11b, NAVIGATION 2.4 rule 8): direct to the active waypoint while it is still ahead, else to the first waypoint ahead (no plan, or none left: opens the direct-to list) |
| L1 + L3 | TO/GA (airborne): go-around pitch on speed, A/T to TOGA, HDG on the present heading with NAV armed on the plan; the AP stays engaged below minimums |
| L1 + Start | FLC: climb or descend to the altitude bug at the speed bug (A/T: climb thrust or idle); again → PIT |

With the AP and the FD both off, a mode button (HDG, NAV / APR, ALT, VS, FLC) turns the FD on
first, the way TO/GA does, so the mode is selected on the FD; L1 + A then hands it to the AP.

### R1 held: systems layer
| Input | Action |
|---|---|
| R1 + D-pad ← / → | Rudder trim left / right |
| R1 + A | Thrust reversers toggle (only on ground with throttle at idle) |
| R1 + B | Flight director on/off |
| R1 + X | Sync bugs (heading bug = current heading, altitude bug = current altitude rounded to 100) |
| R1 + Y | Nav source cycle GPS → LOC (ILS or LOC approach loaded) → VOR (when tuned; no screen tunes a VOR yet) → GPS. Leaving LOC stays on GPS until the next press; `NO LOC OR VOR TUNED` when there is nothing to switch to. |
| R1 + D-pad ↑ / ↓ | Altimeter setting +/− 0.01 inHg or 1 hPa (per the pressure-units setting; hold repeats) |
| R1 + Select | Altimeter to standard (STD, 1013.25 hPa) |
| R1 + Start | Undo the last route change (`ROUTE REPLACED`, `PLAN CLEARED`, `SID REMOVED`, a removed STAR or approach) for 10 s of flight (N11b): `ROUTE REPLACED UNDONE`, or `NOTHING TO UNDO` |

### L2 held: look layer
| Input | Action |
|---|---|
| L2 + right stick | Free look (yaw ±150°, pitch −60°..+45°). The stick turns the view (150°/s at full deflection); let go and the view stays there while L2 is held. |
| L2 + D-pad ← / → / ↓ | Snap look left 90° / right 90° / back |
| L2 + D-pad ↑ | Look down 25° over the nose (landing view) |
| Release L2 | The view eases back to straight ahead in about 0.3 s |
| L2 + L3 | Cockpit ↔ external chase view (V1, saved as `external_view`). In the chase view the right stick and the D-pad snaps orbit the camera around the aircraft instead. |
| L2 + X | Time acceleration (U4): 1x → 2x → 4x → 8x → 1x. See below. |
| L2 + A | The tower (A9): let go at once, the call that fits now; held, the list of the other calls. See below. |
| L2 + A held, D-pad | Pick the call shown in that direction. The D-pad does not snap the view meanwhile. |

While L2 is held, the right stick does **not** affect throttle or rudder, and the D-pad does not
trim or move the flaps. The look layer is **L2**. R2 is the brakes, so R2 + D-pad is brakes plus
trim or flaps. The HUD stays on screen; the horizon, ladder and flight path marker stay conformal
to the world, so they slide off when you look away.

**Time acceleration (U4).** L2 + X (T on the keyboard) speeds the flight up one step at a time, and
the HUD shows `4X` in amber next to the flight time. The game goes back to normal speed by itself and
says why (`1X: NEAR KOTH`); it never speeds up by itself.

| What | Limit |
|---|---|
| Sticks, rudder or trim with the AP off; brakes, speed brakes, gear, flaps or throttle; a GPWS warning, stall or overspeed; the AP or A/T going off; LOW FUEL; a crash; a route change that can still be undone; pausing | 1x at once |
| On the ground; below 1,000 ft AGL (2,500 ft with the AP on); on an approach leg unless the AP is in APR; within 10 NM of the destination or of the start of the approach | 1x |
| The AP off | 2x |
| The AP on without both a lateral mode (HDG, NAV, LOC) and a vertical one (ALT, VS, FLC, G/S); or below 5,000 ft AGL and less than 3,000 ft above the highest terrain in the next 10 NM | 4x |
| Ground speed × scale above 2,000 kt, so the terrain keeps up (a 737 at 440 kt gets 4x) | the next step down |
| Frames longer than 28 ms for 2 s | one step down |

A press that may not go higher goes back to 1x and says why (`1X: AP OFF`). The map does not change the
speed. The rules are `src/app/TimeScale.*`.

**The tower (A9).** L2 + A (Y on the keyboard) is the one button to the tower. It never talks to you
before you have called.

- **Let go within 0.4 s:** the call that fits now (ready for departure, inbound, going around, say
  again). When nothing fits, a message says why: `NO TOWER HERE`, `TOWER CLOSED`, `TOWER TOO FAR`,
  `TRAFFIC IS OFF`, `RADIO CHATTER IS OFF` or `CALL AT THE RUNWAY`.
- **Held for 0.4 s:** a list opens in the shape of the D-pad: up SAY AGAIN, right FOR THE OPTION, down
  LEAVING THE AREA, left INBOUND to the other open tower in reach. Only what can be said now is shown.
  Press that direction (keys 1 to 4: up, right, down, left) while you hold; let go without a pick and
  nothing is said.
- **Letting go of L2 first** counts as letting go while the list is not open yet (the call that fits is
  made); once it is open it closes the list and nothing is said. Either way A does not move the gear.
- Either way time acceleration goes back to 1x (`1X: RADIO`). A call that has not had its turn after
  a second is announced once: `CALL WAITS FOR ITS TURN`.
- It works in the cockpit, the chase view and on the map page. While the list is open the D-pad does
  nothing else.

`RADIO: MY VOICE` in the settings (`radio_own_voice`) turns your own voice off; the tower is still
heard. You are called by your aircraft and the end of a registration that is made once and kept as
`registration` in `settings.ini`.

**Resume (U5).** RESUME on the main menu puts you back where you were, paused, with
`RESUMED: PRESS START` on the HUD: look around, then press Start. That Start only ends the pause; the
next one opens the pause menu as usual. `CHECK FLIGHT PLAN` means the plan did not come back as it
was; when the active waypoint is gone, the AP holds the present heading (HDG).

Buttons pressed in a menu stay in the menu: the A that picks RESUME (or starts a flight) does not
also toggle the gear.

## 3. Menus
QUICK FLIGHT (main menu, U1) starts the c172p on a 6 NM final: A, no other choices. It comes after
RESUME when there is a flight to go on with, else it is the first row.
The debrief (U1) opens over the flight 2 s after a landed aircraft stops, or 3 s after a crash: up /
down and A choose FLY IT AGAIN (selected, no question), CONTINUE, NEW FLIGHT or QUIT TO MENU. B and
Start continue. After a crash there is no CONTINUE, and B and Start open the pause menu with RESTART
FLIGHT selected. It takes no input for its first 20 frames, while you may still be on the brakes.
FLIGHT PLAN in flight (N11b): on a leg row A goes direct to it, X activates it and Y deletes it
(the footer says so). The KEEP ROUTE / CLEAR ROUTE prompt opens on CLEAR ROUTE; up / down (or left /
right) and A choose, B cancels without a change.
CONDITIONS (NEW FLIGHT, U3): left / right change the time, weather, wind and where it comes from; Y is
SURPRISE ME, which picks all four.
FLIGHT LOG (main menu, U2) uses the standard list keys: D-pad up and down to move, A for a
flight's details, B back. No new buttons.
CHALLENGES (main menu, U6): D-pad up and down choose, A flies the challenge at once, B back.
RADIO LOG (pause menu, A7) shows the last 10 radio calls on one page: B back, Start resumes the flight.
Help, on the main menu and the pause menu, lists the live bindings, tests a button, and holds the
how-to pages. D-pad navigates, A accepts, B goes back, Start closes the pause menu, X and Y are context actions shown
in the footer. The on-screen keyboard (airport/fix search) uses a character grid (D-pad + A, B =
delete, Start = done, X = space, Y = cycle letters/digits).

## 4. Desktop keyboard (default; ignored on device, see BUILD_AND_DEPLOY §6)
| Key | Action | Key | Action |
|---|---|---|---|
| ↑ ↓ ← → | pitch / roll (keyboard ramp); in menus, move | Q / E | rudder left / right |
| W / S, PgUp / PgDn | throttle up / down | Home / End | trim nose-down / nose-up |
| [ / ] | flaps up / down | G | gear |
| B (hold) | brakes | Shift+B | parking brake |
| / | speedbrake cycle | R | reversers |
| Tab | declutter | M | map |
| Esc / P | pause menu | F12 | bound to screenshot, does nothing yet (use `--screenshot`) |
| F1 | AP | F2 | A/T |
| F3 | HDG | F4 | NAV/APR |
| F5 | FD | - / = | heading bug |
| F6 | TO/GA | F7 | FLC |
| C | cockpit / chase view | T | time acceleration (L2 + X) |
| 9 / 0 | altitude bug −/+ | V + arrows | look |
| Ctrl+Q | quit | Ctrl+Z | undo the last route change (R1 + Start) |
| Y | the tower (L2 + A) | 1 2 3 4 | pick up / right / down / left in its list |
| O | world overlay presets (L3) | 8 / 7 / 6 | altimeter up / down / standard |
| Return / Backspace | menu accept / back | | |

Gamepads work on desktop with the same mapping as the device.

## 5. Assists (settings, off by default unless noted)
- **Auto-rudder:** coordinates turns in flight, steers on the ground with the roll axis.
- **Auto-trim** (`assist_auto_trim`, AUTO TRIM, F9, not realistic): with the stick centred for 1 s the trim holds the flight-path angle you left, with flight-path-rate damping, so it also calms the phugoid. Off on the ground and while the AP is engaged; a trim press or a stick input takes over.
- **Pitch damper** (`assist_pitch_damper`, PITCH DAMPER, F9, not realistic): adds pitch-rate damping to the elevator while the stick is within ±0.3 of the centre (not on the ground).
- **Stick sensitivity / expo** per axis.
- **Throttle mode:** rate (default) or absolute (right stick Y position = throttle, for players who prefer it).

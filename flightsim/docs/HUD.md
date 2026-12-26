# HUD specification

The game has no cockpit, so **the HUD is the cockpit**. Everything a pilot needs (attitude, speeds,
altitudes, flaps, gear, trim, throttle and engines, brakes, nav, autopilot) must be readable on a
4" 640×480 screen. Owners: H1 (renderer and font), H2 (flight HUD), H3 (nav and AP elements), H4 (map).

## 1. Principles
- **Conformal where it matters:** horizon, pitch ladder and flight path vector line up exactly with
  the 3D world (same camera and projection, ARCHITECTURE §6).
- **Green stroke symbology with a dark outline** (1 px virtual, ~60% alpha black) so it reads against
  bright sky and dark terrain. The color setting offers green, white or amber.
- **Caution and warning colors:** amber = caution, red = warning. These are the only non-HUD colors.
  Flashing at 2 Hz for new warnings for 3 s, then steady.
- **Traffic caution (A3):** `TRAFFIC 2 O'CLOCK LOW 0.8 NM` is the clock position from the nose
  (12 = ahead), `HIGH` / `LOW` beyond 300 ft (else `LEVEL`) and the distance. It shows for an
  aircraft that would come within 0.3 NM and 500 ft in the next 30 s; the voice says "traffic" once
  and time acceleration goes back to 1x. It is quiet on the ground and below 400 ft on final.
- **Declutter levels** (Y button / Tab): `FULL` (everything), `STD` (no ladder numbers below ±10°, nav
  box reduced to one line), `MIN` (attitude, speed, altitude, FPV and warnings only).
- **Feedback for every button:** a transient message (2 s, bottom center), e.g. `FLAPS 15`,
  `GEAR DOWN`, `PARK BRK SET`, `AP ON`, `HDG 270`.
- **Landing line (U1):** at touchdown the score, the sink rate and the offset from the centerline,
  e.g. `B 84  -180 FPM  4 M LEFT` (or `BOUNCED`, `OFF RUNWAY`), in the message area for 8 s. A
  second contact of the same landing replaces it; a new flight and a crash remove it.
- **Radio (A7, TRAFFIC.md section 10):** what is said on the radio, two rows of S at the bottom
  left, the station in the accent color, the rest dim white and a read back dimmer. It stays while
  the call lasts plus 3 s. Hidden in MIN declutter and over the map page; the same place in the
  chase view. RADIO CHATTER is FULL, KEY (default: the player's runway and aircraft within 5 NM) or
  OFF; the pause menu's RADIO LOG lists the last 10 calls.

## 2. Rendering basics (H1)
- Virtual canvas 640×480, origin top-left. Scale = drawable height / 480. Wider screens extend the
  width symmetrically, and elements anchored left or right stay at the edges.
- Line width 2 px virtual (1.5 at MIN declutter optional). Everything is drawn as quads in one
  batch, with the outline pass first.
- Stroke font sizes (cap height): **S = 9 px**, **M = 12 px**, **L = 16 px**. Monospaced advance =
  0.75 × height. Digits must be unambiguous (slashed or dotted zero not required, but 0 and O differ).
- Glyphs: A–Z, 0–9, `. , : / - + ° % < > [ ] ( ) * # ' "`, arrows ↑ ↓ ← → (for trend and trim),
  ▲ ▼ (bugs) and ◆ (bearing pointer).

## 3. Layout (virtual px)

```
 0 ┌──────────────────────────────────────────────────────────────────────────────┐
   │ A/THR SPD │ LOC  (G/S) │ ALT   │ AP1 FD          ◆ GPS  CEPIN   12.4 NM 6:12 │ FMA row (y 4–20)
24 │                 ┌──────────── heading tape 300 px ───────────┐               │
   │                 │ 24  25  26 ▼27▲ 28  29  30   [271]          │               │ (y 26–56)
60 │ ┌──────┐                    bank scale arc                         ┌──────┐  │
   │ │speed │        ── 10 ──                     ── 10 ──             │ alt  │  │
   │ │ tape │                                                           │ tape │  │
   │ │      │              ─────── horizon ───────                      │      │  │
   │ │[ 132]│                    ─W─   ⊖ FPV                            │[3200]│  │ center y = 240
   │ │      │        ── -5 ──                       GS scale ◆ (x≈500)  │      │  │
   │ │      │                                                           │      │  │
   │ └──────┘          LOC scale ◆ (y≈392)                               └──────┘  │
   │ GS 128  M.21                                                      VS +700    │
   │ ↑ trend                     [ warnings y≈300 ]                    RA  450    │
   │                                                     ┌ nav box (x 440–636) ┐  │
   │                                                     │ LOC ILS 28R CRS 297 │  │ (y 368–428)
   │ radio: two rows of S (x 16–356, y 403–430)          │ DME 8.4  DA 213     │  │
430├──────────────────────────────────────────────────────────────────────────────┤
   │ THR 72% │ N1 84.2 84.0      │ FLAP 15 ▮▮▯▯ │ GEAR ●●● DN │ TRIM ↑ +0.12        │ status row 1 (y 434–450)
   │ SPDBRK 50% │ REV │ BRK │ PARK │ FUEL 9 840 LB │ WIND 270/15 │ T+00:42:10      │ status row 2 (y 456–472)
480└──────────────────────────────────────────────────────────────────────────────┘
```

| Zone | Box (x, y, w, h) | Contents |
|---|---|---|
| FMA row | 0, 0, 640, 22 | Autothrottle mode · lateral active (armed in parentheses, smaller) · vertical active (armed) · AP/FD status · nav source + active waypoint + distance + ETE (right-aligned) |
| Heading tape | 170, 26, 300, 30 | ±35° visible, ticks every 5°, labels every 10° (`27` style), current heading box (3 digits, **magnetic**), heading bug ▲▼, DTK/CRS mark, bearing-to-waypoint ◆, ground track tick |
| Bank scale | arc radius 150 around (320,240), top | Ticks 10/20/30/45/60, pointer, slip/skid bar under pointer |
| Pitch ladder | 120..520 × 100..400, clipped | Lines every 5°, labels every 10°. Negative pitch lines dashed. Rotates with bank. Horizon line full width. |
| Boresight / waterline | center (320,240) | `─W─` fixed aircraft reference |
| FPV | conformal | Circle + wings + tail at the velocity vector. Clamped (and dimmed) at the clip edge. |
| Speed tape | 16, 70, 80, 300 | IAS kt, ticks every 10, labels every 20, current box at center, speed bug, bands (red below Vs0/Vs1, white flap band Vs0..Vfe, red above Vne/Vmo), 10 s trend arrow |
| Speed bugs (H9, 1.4) | on the tape's inner edge, labels right of the trend arrow | A 10 px line at the bug's speed, the label in S size (`V1`, `VR`, `V2`, `REF`, `APP`, or a flap detent's label at its minimum manoeuvring speed, 1.3 Vs(detent), never above the next detent's Vfe); labels closer than a line height are stacked apart, the lines stay at their speeds. All scale with sqrt(gross weight / the profile's `ref_weight_lbs`). V1 = VR − 5, V2 = max(1.2 Vs(takeoff flaps), VR + 3), jets and turboprops only (pistons: VR). Which show: on the takeoff roll V1 / VR / V2, after liftoff V2 until the flaps are up (or 3,000 ft AGL), plus the next lower detent's bug; on the approach (flaps out, an approach loaded, or slow and descending) REF, APP, the current detent's bug and the next one; in a descent (VS below −300 fpm) the current detent's bug (UP = the minimum clean speed) and the next one; otherwise the current detent's bug while flaps are out. MIN hides them; the AP speed bug draws on top. Logic in `src/hud/SpeedBugs.*`. |
| Below speed tape | 16, 374 | `GS 128` (ground speed); `M.78` when mach > 0.40 |
| Altitude tape | 544, 70, 80, 300 | ft MSL, ticks every 100, labels every 500, current box (thousands larger), altitude bug, minimums bug, ground band (terrain elevation) when in range |
| Below altitude tape | 544, 374 | `VS +700` (fpm, rounded to 50) and `RA 450` (radio altitude when AGL < 2,500 ft). Below 1,000 ft AGL, RA also shows as large text under the FPV. The altimeter setting (X1) is the third line: `STD`, `29.92` (inHg) or `1013` (hPa) per the pressure-units setting. |
| LOC scale | horizontal, centered (320, 392), ±2 dots | Diamond = deviation. Shown when NavState.locValid, or GPS/CDI in approach phase. |
| GS scale | vertical, (500, 240), ±2 dots | Diamond = glidepath. Shown when gsValid. Hollow when only advisory VNAV. |
| Nav box | 440, 368, 196, 60 | GPS: `GPS → CEPIN 12.4NM` / `DTK 281 XTK 0.2R ETE 6:12` / `NEXT ARCHI 3000` (on an approach, its name and minimums; `MISSED APPR` on the missed approach). LOC (also an ILS): `LOC ILS 28R CRS 297` / `DME 8.4  DA 213`. VOR: `VOR UBG TO` / `CRS 297 DME 8.4`. |
| Radio (A7) | 16, 403, 340, 27 | Two rows of S, 50 characters each, left anchored, baselines 414 and 427, under the LOC scale and left of the nav box (`hudzones::kRadioPanel`, §1). Nothing without a call. |
| Tower list (A9) | 116, 72, 408, 108, centred | While L2 + A is held (CONTROLS.md): a dark plate with the airport's name and TOWER (or why nothing can be said) and up to four calls in the shape of the D-pad, labels in M (S when a name is long). In the sky between the heading tape and the flight path marker, as the messages, the LOC scale and the radio's rows leave no room low down; it hides the bank scale meanwhile. In every declutter level, the chase view and over the map page (`hudzones::kRadioList`). |
| Status row 1 | 0, 434, 640, 18 | Throttle and engines, flaps, gear, trim (see §4) |
| Status row 2 | 0, 456, 640, 18 | Speedbrake, reversers, brakes and parking brake, fuel, wind, flight time |
| Time scale (U4) | `rightX() − 105`, 457, 18 × 12 | `2X`, `4X` or `8X` in amber, left of the flight time, while time acceleration is on; nothing at 1x. The same place in every declutter level (alone in STD and MIN), in the chase view and over the map page (`timeScaleRect`). |
| Warnings | centered, y 300 | Highest priority first: `CRASH: <reason>`, `PULL UP`, `STALL`, `TERRAIN`, `SINK RATE`, `OVERSPEED`, `GEAR` (amber), `AP OFF` (amber flash), `PARK BRK` (amber while throttle > 50% and parking brake set), `PAUSED`, `TRAFFIC …` (amber, A3, §1) |
| Messages | centered, baseline y 348 | Transient feedback (§1) |
| FPS readout | 16, 27, 140, 26 | Only with SHOW FPS (X3): `30 FPS 33.3 MS` and `CPU 14.1 MS` over the last second, white. Also over the map page and the chase view (`hudzones::kFpsReadout`). |
| Mini nav | 118, 214, 140, 140 | Track-up route inset (H7), off unless `hud_mini_nav` is on (or in a QUICK FLIGHT). Aircraft symbol, magenta active leg, other legs white, next-waypoint distance, ETE, cross-track and a range ring. Hidden in MIN declutter and while the map page is open. Warnings and messages are drawn over it, warnings on a dark plate. |

## 4. Status rows: required fields

Every field is visible in **FULL** declutter. In STD, row 2 hides FUEL and flight time. MIN hides both rows.

| Field | Source | Format and rules |
|---|---|---|
| Throttle | `ControlInputs.throttleNorm` (commanded) | `THR 72%`. Multiple engines with split levers: `THR 72/70%`. Reverse shows `THR REV 60%`. |
| Engines | `AircraftState.engines[]` | Jets: `N1 84.2 84.0` (one per engine, up to 4). Pistons: `RPM 2350`. Turboprops: `TQ`/`NP` when available, otherwise `N1`. An engine that isn't running shows amber `OFF`. |
| Flaps | `flapDetent`, `flapPosNorm`, profile labels | `FLAP 15` (selected detent label) plus a detent bar `▮▮▯▯`. Label blinks while the surface is moving. Amber if IAS > Vfe for that detent. |
| Gear | `gearPosNorm`, `gearRetractable`, `wowAny` | Fixed gear: `GEAR FIXED` (dim). Retractable: `GEAR DN ●●●` (green, down and locked), `GEAR ↕` (amber, in transit), `GEAR UP` (white). |
| Trim | `elevTrimNorm` (+ rudder/aileron trim if non-zero) | `TRIM ↑ +0.12` (↑ = nose-up trim) plus a 5-tick mini scale with a takeoff band if the profile defines one. Rudder trim `RTRIM L0.05` only when non-zero. |
| Speedbrake / spoilers | `speedbrakePosNorm`, `ControlInputs::speedbrakeArmed` (F10) | `SPDBRK 50%` when > 0. Amber if extended with throttle > 50%. `SPDBRK ARM` (green) when armed and still retracted. Hidden when the aircraft has none. |
| Reversers | `engines[].reverserDeployed` | `REV` (amber in flight, green on ground) |
| Brakes | `brakeLeftNorm/RightNorm`, `parkingBrake` | `BRK` while braking. `PARK` while the parking brake is set. |
| Fuel | `fuelTotalLbs`, `fuelFlowLbsPerHr` | `FUEL 9 840 LB`, plus the endurance at the present flow when under 2 h: `FUEL 9 840 LB 1:42` (h:mm; amber under 30 min, red under 15). LOW FUEL messages at 30 and 15 min (F6). |
| Wind | `windFromTrueDeg`, `windKt` | `WIND 270/15` (direction shown magnetic, as pilots expect) |
| Flight time | sim time since start | `T+00:42:10`; `4X 00:42:10` with time acceleration (U4), the `4X` in amber. A resumed flight (U5) goes on counting. It runs with the simulation, so it runs faster too. |

## 5. FMA (flight mode annunciator), H3
- Columns: A/T (`SPD`, `RETARD`, `THR CLB`, `THR IDLE`, `TOGA`, blank) · lateral (`ROL`, `HDG`, `NAV`, `LOC`, plus armed `(LOC)` in
  white small text) · vertical (`PIT`, `ALT`, `ALT*`, `VS +700`, `G/S`, `FLC`, `GA`, plus armed `(G/S)`,
  `(ALT)`) · `AP` / `FD` / `A/T`.
- A mode change draws a box around the new mode for 5 s.
- AP disconnect: amber flashing `AP OFF` in the warnings area plus a tone (S1) until acknowledged by
  pressing the AP toggle again or after 5 s.

## 6. Nav symbology, H3
- **CDI/LOC:** horizontal deviation scale with dots at ±1 and ±2. Full scale per NavState.cdiDeflection.
  Shows the source label (`GPS`, `LOC`, `VOR`) at the left end.
- **GS / VNAV:** vertical scale on the right of center. ILS GS = filled diamond. Advisory VNAV = hollow.
- **Heading tape marks:** DTK/CRS as a hollow bar, bearing to the active waypoint as ◆, heading bug
  as ▲▼ (AP target). Off-scale marks park at the tape end with the value printed.
- **Flight director:** a guidance cue (small diamond with a centre dot) placed relative to the FPV, so flying the FPV
  onto the cue satisfies both pitch and bank commands. Shown when `fdOn && fdValid`.
- **Minimums:** `DA 213` / `MDA 560` in the nav box, a bug on the altitude tape, and `MINIMUMS` (amber, 3 s)
  plus a tone when crossing.
- **Approach runway outline (optional, nice to have):** conformal dashed outline of the destination
  runway when within 10 NM, which helps in low visibility.

## 7. Map page, H4
Full screen, toggled with Select (or M). Opaque background. Pauses nothing.
- North-up or track-up, range 2/5/10/20/40/80/160 NM (D-pad up/down while the map is open).
- Route legs (magenta active leg, white others, dashed missed approach), waypoint idents and
  constraints, airports (runway lines for big ones), navaids, the aircraft symbol with a 1-minute track
  vector, and range rings.
- Terrain shading from coarse terrain tiles (colors by height relative to the aircraft) is not built
  yet (card H8).
- Info panel: next waypoints with DTK, distance, ETE, and altitude constraint. Direct-to with A on
  a selected waypoint.
- Traffic (A2, TRAFFIC.md section 9): the 8 nearest aircraft within 10 NM as small white diamonds,
  with the height difference in hundreds of feet, above the diamond when the traffic is level or
  higher (`+05`, `00`) and below it when lower (`-12`). An arrow beside the diamond when it climbs or
  descends faster than 300 fpm. A height that would cover another label or diamond is left out. The
  mini nav shows only the diamond and the height, and also leaves out heights that would overlap
  (another diamond or height, or the own aircraft symbol).

## 7a. External chase view (V1)
L2 + L3 switches to a camera behind and above the aircraft (`external_view` in `settings.ini`,
default off). The ladder, horizon, flight path marker, bank scale, tapes, nav box, LOC / GS scales,
large RA and mini nav are tied to the cockpit eye point and stay hidden. World overlays and their
labels still draw. The map page and full-screen menus use the cockpit camera.

**Flight data (X3c, 1.2.1).** So the numbers stay readable while the aircraft stays the focus, the
chase view draws a compact readout at the cockpit HUD's own positions (nothing moves when the view
changes):

| Item | Where | Rules |
|---|---|---|
| IAS | the speed tape's value box (18, 227, 66 × 26) | kt, no tape, bands, bugs, trend or pointer |
| Next speed bug (H9) | under the speed box, (16, 272), M | the next bug ahead in the direction the speed is moving (`VR 145`, `V2 162`, `5 178`, `REF 140`); empty when steady or none |
| Altitude | the altitude tape's value box (right edge at `rightX() − 18`, 70 × 28, around y 240) | indicated (with the altimeter setting), thousands large, 20 ft steps |
| Heading | the heading tape's box (centred, y 24, 40 × 18) | magnetic, no tape; hidden in MIN (like the heading tape) |
| `GS 112` and `M.78` | (16, 388) and (16, 404) | GS always, Mach above M.40; hidden in MIN |
| `VS +500` | (`rightX() − 96`, 388) | fpm, rounded to 50 |
| Altimeter setting | (`rightX() − 96`, 420) | `STD`, `29.92` (inHg) or `1013` (hPa), the pressure-units setting |
| FMA row | 0, 0, 640, 22 | only while the AP or the FD is on; hidden in MIN |

The status rows, warnings, messages, the radio panel and the SHOW FPS readout keep their places; the readout
stays clear of all of them at 640 × 480 and 16:9 (`tests/hud/hudChaseTest.cpp`). The readout adds
about 4k vertices to the HUD batch and the FMA row about 3.5k; with 1.2.1's faster 2D renderer the
chase HUD still costs less CPU than 1.2.0's did without them. The time scale (U4) shows here as in the
cockpit.

## 8. World overlays (W6)
Drawn in the world, after the airports and before the HUD. Labels share the HUD batch.
`overlay_route` and `overlay_vpath` in `settings.ini` are `auto | on | off` (H10, 1.4). **auto**, the
default, draws the route and the vertical path only at **FULL** declutter and hides them at STD and
MIN, so the overlay is what separates FULL from STD (Y switches them with the rest of the HUD); on
and off force them. A 1.3 `settings.ini` with `false` reads as auto, `true` as on.
`overlay_airports` and `overlay_runways` stay off until turned on. L3, or the pause-menu OVERLAYS
row, cycles AUTO (route and path auto) / ROUTE+PATH (both on) / AIRPORTS (route and path auto,
airports and runways on) / ALL (all on) / OFF (all off). A mix that is not one of those presets
shows as CUSTOM and goes to AUTO next.

- **Route.** A pole at each plan waypoint (the active one magenta) and a line along each leg. The
  label reads `NAME  12.3 NM`. Heights follow one profile for the whole plan (1.2.0): the
  departure runway on the ground, the landing runway 50 ft over the threshold (or its constraint),
  AT constraints and the approach's published altitudes as charted, and every other waypoint on a
  3° climb or descent between those, capped at cruise (AT OR ABOVE, AT OR BELOW and BETWEEN
  outside the approach clamp it; free waypoints stay 400 ft above the ground). The landing runway
  has no pole. The missed approach shows once a missed-approach leg is active. On the approach or
  the landing leg the route clears once the eye is less than 250 ft above the runway.
- **Vertical path.** Gates along the active leg on the same profile. On an approach leg the gates
  and the line descend on a glidepath, and clear once the eye is less than 250 ft above the end of
  the leg (the runway).
- **Airports.** The nearest fields inside the radius (default 25 NM, at most 12), hidden inside
  about 1 NM. Marker at field elevation, label `KPDX  8.4 NM`.
- **Runways.** A brighter outline of each runway, widened so it stays readable from altitude. The
  outlines of a runway clear once the eye is less than 250 ft above its elevation (height above
  the field, not distance), so short final and the ground roll show the runway and the sky.

The four layers are separate draw calls (a layer with nothing to draw is skipped). R3 is not used.

## 9. Acceptance screenshots (H2/H3 must provide these)
1. c172p on the XTST runway, parking brake set, engine idle.
2. Climbing through 1,500 ft, 25° right bank, flaps 10.
3. 737 cruise at FL350, A/T SPD, HDG, ALT, M.78 visible.
4. 737 on ILS 27 at XTST, 1,000 ft AGL, gear down, flaps 30, LOC/G/S captured, RA large.
5. Stall warning with high alpha (amber/red check).
6. MIN and STD declutter versions of #4.

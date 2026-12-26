# Changelog

The latest release is v1.2.1 (2026-11-08). Sections marked (unreleased) are on `main` and not
tagged; they were built and tested on desktop. The handheld checks for 1.3 to 1.7 are still open
(session T4 covers 1.5, T5 covers 1.6). Release file names in unreleased sections are planned ones.

## 1.7.0 (unreleased)

Places and sounds: landmarks, city blocks, rain you can see and hear, ground sounds and a landing
light. None of it needs a button.

- **Landmarks** (W9a, W9b): towers, tall buildings, wind turbines, pylons, stacks, tanks and bridges
  where the FAA's Daily Digital Obstacle File lists them (US only), as simple flat-colored shapes.
  - **What is in:** obstacles at least 150 ft above the ground, buildings from 100 ft. A position
    can be off by tens of metres.
  - **Where you see them:** in the cockpit and chase views, not on the map page.
  - **Lights:** red lights at night blink from 200 ft up and are steady below. White strobes also
    flash by day; a dual-lit obstacle flashes white by day and red at night.
  - **Solid:** flying into one ends the flight (`CRASH: hit an obstacle`), and the debrief and
    flight log say so.
  - **Near runways:** obstacles close to runways and under the approaches are left out, from both
    the picture and the crash check.
  - **GRAPHICS QUALITY:** MED (default) and HIGH show all kinds to 25 km; LOW shows only buildings
    and masts, to 10 km, and only those are solid.
  - **Data pack:** needs `nav/obstacles.csv`, in a data pack built with 1.7 or later. Older packs
    load as before, with no landmarks.
- **City blocks** (W9c): low made-up buildings of 2 to 4 storeys where the land cover says Urban,
  with streets between them and lit windows at night.
  - They give you something to judge height by. They are not the real buildings, and they are not
    solid. The same blocks stand in the same places every time.
  - **GRAPHICS QUALITY:** drawn to 4 km on MED and HIGH. None on LOW.
  - **Height:** you see them below 3,000 ft above ground; from 2,500 ft up they sink away.
  - Kept clear of runways, taxiways and final approaches.
  - No new data pack: they use the land cover in the terrain pack. Without terrain there are none.
- **Sounds of the ground and the weather** (S3), automatic and following the VOLUME setting:
  - a rolling rumble that grows with ground speed and stops at lift-off;
  - thumps at the slab joints on pavement, and a louder, rougher sound on grass;
  - a soft brake squeal on pavement, braking hard between about 2 and 30 kt;
  - a deeper roar in reverse thrust;
  - more wind noise with retractable gear down, flaps or speed brakes out;
  - rain on the windshield under or inside the cloud, by its strength and your airspeed (snow is
    silent).
- **Rain and snow you can see** (W10): streaks that move with your speed, the wind and your turns,
  and slower flakes for snow, more of them when it falls harder.
  - Drops are drawn on GRAPHICS QUALITY MED and HIGH, not on LOW or the map page. They stop above
    the cloud top.
  - **Wet look:** in rain, not snow, hard runways, taxiways and aprons look wet.
  - **Where it comes from:** CONDITIONS OVERCAST brings light rain on about 4 flights in 10 (the
    hint says MAYBE RAIN) and LOW IFR always drizzles.
  - A METAR file can also report rain or snow, and so can a scenario (`[weather] precip`). Snow and
    heavier rain come only from those two. Restarting or resuming a flight keeps its rain.
- **Landing light** (W10): automatic from dusk to dawn, on every aircraft. It reaches about 250 m,
  lights the runway, taxiways, apron and ground ahead, and catches the rain.
  - Retractable gear: on with the gear fully down. Fixed gear (C172P, C182, PA28): on below 1,000 ft
    above ground.
  - It does not light other aircraft, landmarks or city blocks.
- **In the log:** with SHOW FPS ON, `conf/log.txt` gets `landmarks:` and `city:` lines, and its
  timing tables have `marks` and `city` columns.
- **Pull requests:** #56 (W9a), #57 (S3), #58 (W9b), #60 (W10), #63 (W9c).

## 1.6.0 (unreleased)

Traffic and radio: other aircraft in the air and on the ground, radio calls as text and voice, and a
tower you can talk to.

- **Other aircraft** (A1). SETTINGS has TRAFFIC: OFF, LIGHT (default) or NORMAL. Changing it in
  flight applies at once.
  - **How many:** up to 6 moving aircraft on LIGHT (at most 2 of them passing through) and 12 on
    NORMAL (at most 4), plus the parked ones.
  - **Passing through:** aircraft cruise past you, mostly between real airports, within 6,000 ft of
    your height. They are the game's own ten types, and need no network.
  - **Coming and going:** once you are flying, new ones appear 8 to 12 NM out and leave beyond
    15 NM, and within 5 NM none appears or vanishes, except out of view at a parking spot or behind
    a runway hold. At the start of a flight some are already closer.
  - It applies to quick flights and challenges too. Traffic is not saved: a resumed or restarted
    flight gets new aircraft around it.
  - With time acceleration at 4x or more, no new traffic starts at airports.
- **What you see** (A2): 3D models when near and dots farther off, in the cockpit and chase views.
  - At most 4 models at once, the rest are dots; fewer when frames are slow.
  - From dusk they show position lights, strobes and, below 10,000 ft and facing you, a landing
    light. Cloud and visibility hide them.
  - The map page and the mini nav mark the 8 nearest within 10 NM with white diamonds and the height
    difference in hundreds of feet (`+05`, `-12`). The map page adds a climb or descend arrow.
  - There are no name tags or liveries.
- **Collisions and the traffic alert** (A3). Hitting another aircraft is a crash.
  - **Crash texts:** `CRASH: midair collision`, `CRASH: hit traffic on the ground` and
    `CRASH: hit a parked aircraft`.
  - **Alert:** `TRAFFIC 2 O'CLOCK LOW 0.8 NM` when one would come within 0.3 NM and 500 ft in the
    next 30 seconds, with a spoken "traffic" (a tone with GPWS VOICE OFF).
  - It drops time acceleration to 1x (`1X: TRAFFIC`). It is quiet on the ground and below 400 ft on
    final.
  - In the air, traffic gives way: it climbs, descends or steps to the side.
  - HUD warnings now draw over the mini nav.
- **Real towers and call signs** (A4): tower names and hours, pattern altitudes and right-hand
  traffic from FAA data.
  - **US airports only.** Elsewhere the defaults apply: no tower and left traffic.
  - Light aircraft go by type and registration (`SKYHAWK 52B`), airlines by name and a made-up
    flight number (`ALASKA 452`). You can edit the names in `assets/traffic/callsigns.ini`.
  - Tower hours are estimated from the airport's position and can be an hour off.
- **Airports in use** (A5a, A5b): arrivals, departures, the pattern, touch-and-goes and go-arounds.
  - **Where:** at the airport nearest you, within 15 NM and below 10,000 ft above it, and at your
    destination once it is within 25 NM. At most two at once.
  - **Runway:** the traffic reads what you are doing from how you fly, and uses your runway.
    Otherwise it takes the runway into the wind.
  - **Room for you:** nobody lines up or lands while you are on the runway; others wait, extend or
    go around for you. Hold short and the traffic leaves you a gap.
  - **How busy:** up to 5 aircraft at a large airport, 3 at a towered one and 1 at a small strip
    with a hard runway, fewer at night and on LIGHT.
  - There is no pattern flying under a 1,000 ft ceiling or below 3 miles visibility.
- **Taxiing and parked aircraft** (A6): departures taxi out and hold short, and arrivals turn off
  and taxi to a free spot.
  - **Parked:** 30 to 60 % of the spots are filled, at most 24 at an airport, with the same aircraft
    on each visit.
  - Traffic on the ground stops short of you and finds another way if you stay there.
  - Needs a data pack with taxiways (`nav/taxiways.csv`, built with 1.3 or later). Without them
    there are no parked aircraft.
- **Radio calls as text** (A7): tower and pilot calls on two rows at the bottom left. For example:
  - Tower: `TOWER: ALASKA 452, 28R CLEARED TO LAND, WIND 280/8`
  - Read back: `CLEARED TO LAND 28R, ALASKA 452`
  - Without an open tower, pilots announce themselves (`NORTH BEND TRAFFIC, SKYHAWK 52B`).
  - **Truthful:** each call is checked against what is happening just before it is made, and dropped
    if it is no longer true or is over 10 s old. Tower and pilot calls can mention you.
  - One frequency is picked for you; there is nothing to tune.
  - **RADIO CHATTER:** FULL, KEY (default: your runway and aircraft within 5 NM) or OFF.
  - **RADIO LOG** in the pause menu lists the last 10 calls.
  - The text is hidden at HUD MIN and on the map page. The radio is quiet during GPWS warnings,
    above 1x and below 200 ft on your own landing; on the landing a tower GO AROUND can still come,
    down to 100 ft.
- **Radio voices** (A8): the calls are spoken, with one tower voice and three pilot voices. The same
  aircraft always has the same voice, and engine and wind turn down a little under it.
  - **RADIO VOICE** ON (default) or OFF; **RADIO VOLUME** LOW, NORMAL (default) or HIGH.
  - The voices carry on at HUD MIN and on the map page. GPWS callouts and alerts cut in over them.
  - A call with a word that has no recorded clip stays text.
  - The word clips were made with CMU Flite (Flite's BSD-style licence). They take about 2.7 MB of
    the game and need no data pack.
- **A tower that sees you** (A9): **L2 + A** (keyboard Y) makes the call that fits now: inbound,
  ready for departure, going around or say again.
  - **More calls:** hold A and pick with the D-pad (keys 1 to 4): up SAY AGAIN, right FOR THE
    OPTION, down LEAVING THE AREA, left INBOUND to another tower. Let go without a pick to say
    nothing.
  - **Example,** you call: `PORTLAND TOWER, SKYHAWK 52B, 8 MILES SOUTHEAST, INBOUND`
  - The tower answers `TOWER: SKYHAWK 52B, 28R IN USE, WIND 280/8`, and you read back
    `28R, SKYHAWK 52B`.
  - **Answers:** runway in use and wind, your number and who to follow, CONTINUE, HOLD SHORT, GO
    AROUND, and clearances to land, take off or fly the option, fitted to the real traffic.
  - A runway too short or unpaved for you gets `UNABLE 28R, TOO SHORT` or `NOT PAVED`. A takeoff
    clearance keeps the runway free for you; the tower never tells you to line up and wait.
  - **Read back:** automatic. With **RADIO: MY VOICE** OFF (default ON) your own calls stay text.
  - **Unasked:** only after your first call: a clearance that had to wait, one for a parallel runway
    you line up with, and GO AROUND.
  - **Call sign:** your aircraft type and the end of a US registration, made once and kept as
    `registration` in `settings.ini` (`SKYHAWK 52B` is N4152B).
  - **Needs:** TRAFFIC LIGHT or NORMAL and RADIO CHATTER FULL or KEY. It works in the cockpit, the
    chase view and on the map page, within 10 NM of the tower.
  - **When it cannot:** `NO TOWER HERE`, `TOWER CLOSED`, `TOWER TOO FAR`, `CALL AT THE RUNWAY` (on
    the ground, go to a runway and slow below 10 kt), `TRAFFIC IS OFF` or `RADIO CHATTER IS OFF`.
  - Every call drops time acceleration to 1x (`1X: RADIO`). On a busy frequency the HUD says
    `CALL WAITS FOR ITS TURN`.
  - Contact ends by itself after you land, once you are airborne on a departure or when you leave
    the area. Calling LEAVING THE AREA ends it too.
  - Ignoring the tower costs nothing. There are no ground or taxi calls, no approach controller and
    no vectors. The in-game Help has a page, THE TOWER.
- **Data pack:** towers need `nav/airport_ops.csv`, in a data pack built with 1.6 or later. Older
  packs load as before, but no airport has a tower: pilots only announce themselves.
- **In the log:** `conf/log.txt` gets a `traffic t=` line each minute and a `radio t=` line for each
  exchange.
- **Known issue:** another aircraft that breaks off its approach is sometimes not told GO AROUND
  (ROADMAP.md, Known issues).
- **Pull requests:** #50 (A1), #51 (A2), #52 (A3), #53 (A4), #54 (A5a), #55 (A5b), #59 (A6),
  #61 (A7), #62 (A8), #64 (A9).

## 1.5.0 (unreleased)

Things for a short session: choose the conditions, speed up the cruise, pick up where you left off,
and fly for a score or a medal. No new data pack is needed.

- **Flight conditions** (U3): CONDITIONS on the new-flight screen.
  - **TIME:** DEFAULT (noon), DAWN, MORNING, NOON, AFTERNOON, DUSK, NIGHT or REAL TIME NOW. The sun
    now moves as you fly.
  - **WEATHER:** AS REPORTED, or one of these, with cloud heights above the field:
    - CLEAR: no cloud, 25 km visibility
    - FEW CLOUDS: 4,500 ft, 25 km
    - BROKEN: 3,000 ft, 16 km
    - OVERCAST: 1,800 ft, 8 km
    - LOW IFR: overcast at 400 ft, 2.4 km
  - **WIND:** AS REPORTED, or one of these:
    - CALM
    - LIGHT: 6 kt
    - BREEZY: 14 kt with light turbulence
    - STRONG: 22 kt gusting 32 with moderate turbulence
  - **WIND FROM:** AHEAD, LEFT 45, RIGHT 45, LEFT CROSS or RIGHT CROSS, relative to the start
    runway.
  - **SURPRISE ME** (Y, keyboard Tab) picks all four. In piston aircraft its crosswind stays at or
    under 15 kt.
  - Restart, resume and the next new flight keep your choices. With CLOUDS OFF in SETTINGS no
    clouds are drawn.
- **Time acceleration** (U4): **L2 + X** (keyboard T) steps through 1x, 2x, 4x and 8x. The rate,
  such as `4X`, shows in amber by the flight time.
  - **1x only:** on the ground, below 1,000 ft above ground (2,500 ft with the AP), on an approach
    the AP is not flying, and within 10 NM of the destination.
  - **At most 2x** without the autopilot. **8x** needs the AP holding both heading or course and
    height, well above the terrain.
  - Fast jets are held to 4x: ground speed times the rate stays within 2,000 kt.
  - It drops by itself and says why (`1X: NEAR KOTH`): for warnings, a change of controls or
    configuration, the approach, low fuel or a slow frame rate.
  - The physics step stays the same, so the flight is the same as at 1x.
- **Resume where you left off** (U5): the top main menu row, such as `RESUME: C172P, 42 NM TO KOTH`,
  puts you back in the air or parked.
  - **What comes back:** position, fuel, flaps, gear, trim and the rest of the configuration, time
    of day, the flight plan and active leg, and the autopilot modes and bugs.
  - The flight is paused until you press Start (`RESUMED: PRESS START`).
  - **When it saves:** every minute, on pause and on quit, only from a stable point: airborne above
    300 ft and not steeply banked or stalling, or stopped on the ground.
  - Kept in `conf/resume.ini`, with the plan in `conf/resume_plan.fms` (or `resume_plan2.fms`).
  - One flight is kept, and starting another replaces it. After a crash, a finished challenge or a
    minute stopped at another airport, the row reads FLY LAST FLIGHT AGAIN and starts it over.
- **Quick flight** (U1): QUICK FLIGHT puts a Cessna 172P on a 6 NM final to KPDX 28L with its ILS,
  few clouds and a light headwind (XTST 27 if the data pack has no KPDX 28L).
- **Landing score and debrief** (U1): every landing is scored 0 to 100 and graded A to F (F is a
  crash). Off the runway scores 59 at most.
  - **The five parts:** sink rate (40 points), centerline (20), touchdown point (20), speed (10),
    bank and crab (10).
  - **At touchdown** a line shows the score, such as `B 81  -248 FPM  5 M LEFT`.
  - **Debrief:** opens when you stop, with a hint and your best on that runway. From it: FLY IT
    AGAIN (the same flight from its start), CONTINUE (not after a crash), NEW FLIGHT or QUIT TO
    MENU.
  - **LANDING DEBRIEF** ON (default) or OFF. FLIGHT LOG details now show the score.
  - **Log file:** six new columns at the end of `conf/flightlog.csv`. Older logs still load; a 1.4
    game does not show rows written by 1.5.
- **Challenges** (U6): CHALLENGES on the main menu has ten short flights with BRONZE, SILVER and
  GOLD medals, easy to hard, and RANDOM LANDING.

  | Challenge | Aircraft | Where | Conditions | Bronze/silver/gold |
  |---|---|---|---|---|
  | FIRST LANDING | Cessna 172P | KPDX 28L, 4 NM | calm, noon | 55/75/90 |
  | COAST BREEZE | Cessna 172P | KOTH 05, 5 NM | 10 kt from the left | 60/75/88 |
  | RIVER STRIP | PA-28 Cherokee | KSPB 15, 3 NM | narrower runway, morning | 60/75/88 |
  | THE NUMBERS | Cessna 172P | 7S3 02, 3 NM | calm, touchdown point only | 60/80/90 |
  | CROSSWIND | Cessna 182S | KTMK 13, 4 NM | 15 kt from the right, dusk | 55/68/80 |
  | NIGHT FREIGHT | Cessna 310 | KSLE 31 ILS, 7 NM | clear night | 60/75/88 |
  | DOWN TO MINIMUMS | Cessna 310 | KEUG 16R ILS, 7 NM | overcast 300 ft, 2.4 km | 60/75/88 |
  | DEAD STICK | Cessna 172P | near KCVO, any runway | out of fuel at 4,500 ft | 45/60/75 |
  | JET APPROACH | Boeing 737 | KPDX 10R ILS, 8 NM | broken cloud, gusts to 20 kt | 60/75/88 |
  | LAST LIGHT | Global 5000 | KOTH 05, 8 NM | 20 kt gusting 28, dusk | 50/65/80 |

  - **RANDOM LANDING:** a 5 NM final to a runway long enough for your aircraft, within 150 NM, in
    surprise conditions. It is scored, with no medal.
  - The selected row shows the brief, the weather, the medal scores and your best. A worse try
    keeps your best. Results are kept in `conf/challenges.csv`.
  - No medal for a crash, a touchdown off the runway or the wrong runway. A challenge opens its
    debrief even with LANDING DEBRIEF OFF.
  - **After a challenge** the debrief offers FLY IT AGAIN, NEXT CHALLENGE (if there is one),
    CHALLENGES and QUIT TO MENU.
  - A challenge whose airport is not in your data pack is dimmed (`NOT IN THIS DATA PACK`).
- **Pull requests:** #39 (handheld review document), #44 (the plan for 1.5 to 1.7), #45 (U3),
  #46 (U4), #47 (U5), #48 (U1), #49 (U6).

## 1.4.0 (unreleased)

The owner's handling, HUD and flight-plan list (2026-11-09), arcs at every fly-by turn
(2026-11-10), and the Seattle to San Francisco pack as the release's data pack.

- **Stall warning by flap setting** (F5). The airliners warned at about 12 degrees of pitch and in
  steeper banks, above their stall speeds. Now each flap detent has its own warning angle of attack,
  set at max(1.05 × Vs, Vs + 6 kt) for that detent (just over FAR 25.207). It interpolates with the
  real flap position, and the HUD and the flight model use the same value. 737, B747, A320, 787-8,
  MD11 and global5000; the light aircraft keep one value. No warning in normal climbs or 30-degree
  turns.
- **V-speed and flap bugs on the speed tape** (H9):
  - on takeoff: V1, VR and V2 (pistons VR only);
  - on approach: REF and APP;
  - at each flap detent: the minimum speed for it (1.3 × its stall speed, never above the next
    detent's Vfe), and in the descent the clean minimum.
  - All of them scale with the square root of the weight. The chase view shows the next bug
    under the speed box.
- **Route and path overlays follow the HUD declutter level** (H10). OVERLAY ROUTE and OVERLAY PATH are
  AUTO (shown at the FULL HUD), ON or OFF; L3 still cycles the presets.
- **Flight-plan edits like a Garmin or an FMS** (N11a, N11b). On the FLIGHT PLAN screen in flight:
  - **Direct-To:** a waypoint in the plan flies on along the plan; a fix off the plan rejoins it at
    the next waypoint ahead (`DIRECT TO X, THEN Y`); the destination keeps its arrival and
    approach; another airport replaces the route and offers its approaches (NOT NOW flies direct).
  - **NEW DESTINATION** asks KEEP ROUTE or CLEAR ROUTE (CLEAR is selected, B cancels).
  - **DEPARTURE RUNWAY** on the ground keeps the SID when it serves the runway, and ACTIVATE
    APPROACH picks the approach back up.
  - **On a leg:** A goes direct to it, X activates it, Y deletes it.
  - **One press:** L1 + Select is DIRECT TO NEXT, after vectors or a heading.
  - **Undo:** R1 + Start (Ctrl+Z) undoes a route change within 10 s. The HUD says what each edit
    did, with R1+START UNDO under a destructive one.
  - The autopilot stays in NAV through every edit. On the setup screens a new start runway
    keeps the plan, and a new destination asks KEEP / CLEAR too.
- **Arcs at every fly-by turn** (N10b, the owner's device feedback). The turn from the route onto an
  approach (an IF in mid-plan), DF legs and straight CF legs now get arcs too. An approach that starts
  on the last enroute fix (the real KOTH I05-Z at OTH) turns on an arc onto its next leg.
- **PA28 balked landing** (F8). The stock model could not climb with full flaps at full power
  (−200 fpm at flaps 40, −320 at 25: the flaps pitched the nose down past the elevator). An overlay
  reduces the flap pitching moment and fixes the 25-degree flap lift. Flaps 40 now climbs about
  +130 fpm, 25 +260 and 10 +410, and the clean airplane is unchanged. The first-flight help gives
  the go-around: full power, flaps 25 at once, then 10.
- **Pitch handling** (F9). Small stick inputs were far too strong: in the C172, 0.2 of stick changed
  the VS by 1,550 fpm in 3 s.
  - **Stick:** the left stick's pitch now has its own expo (`[axes] left_pitch_expo`, and per
    aircraft `[controls] pitch_expo`), so 0.2 is now about 450 fpm. Roll and full deflection are
    unchanged.
  - **Trim:** a trim press is one step (a tap moves the VS by 30–150 fpm); held, it runs at a
    steady rate. Both shrink with speed, so a tap does about the same at any speed.
  - **Aids (settings, off by default):** PITCH DAMPER, and AUTO TRIM (now wired), which holds
    the climb or descent you leave the stick at and calms the phugoid.
- **Armed speed brakes** (F10). X cycles RETRACTED, ARMED, 50 %, FULL. Armed (SPDBRK ARM on the HUD),
  they deploy fully at touchdown with the thrust at idle and stow on a go-around (737 at XTST:
  rollout 2,400 ft against 3,370 ft unarmed).
- **Nose-wheel steering for taxiing** (F11).
  - **The tiller:** below 35 kt the right stick is a tiller up to the aircraft's real limit
    (light aircraft 30 degrees, airliners 60–78). It is held to 0.3 g at the ground speed, on a
    curve that keeps small moves small and at a hydraulic rate. At walking pace a C172 turns on
    about 7 m, an A320 on 20 m and a B747 on 14 m; before, the A320 needed 136 m and the B747
    337 m.
  - **Above 35 kt** the pedal steering is unchanged.
  - **Overlays:** the C310 and the Global 5000 now steer on the ground at all (their JSBSim
    autopilots overwrote the steering), and the C182 and PA28 no longer pivot on castering main
    wheels.
- **The release's data pack is Seattle to San Francisco** (owner, 2026-11-10). From 1.4 the release
  attaches only `pocket-vectors-v1.4.0-data-sea_sfo.zip` (with SIDs, STARs and taxiways at 211
  airports) and the one-zip install `pocket-vectors-v1.4.0-Roms-PORTS.zip`. It covers all of the
  Pacific Northwest pack that 1.2 attached, and that pack keeps working.

## 1.3.0 (unreleased)

Taxiways, fly-by turns flown as arcs, fixes from the owner's 2026-11-08 flights, runways that
meet the terrain and each other smoothly, and a flight log. (Planned as 1.2.3 and 1.2.4; shipped
together as 1.3, owner 2026-11-08.)

- **Taxiways and aprons** (W8a, W8b, W8c), so you can taxi to the runway instead of back-taxiing
  on it.
  - **What you see:** real taxiways from OpenStreetMap, drawn as pavement ribbons with round
    fillets where they meet, and the aprons around the terminals. They carry yellow centerlines,
    and edge lines that break at junctions and on the ramps.
  - **Where:** 47 of the 50 airports with a hard runway in the `pdx_oth` pack (2,930 taxiway
    segments, 116 aprons). KPDX has its whole network (553 segments, 15 aprons), and KOTH has its
    taxiways and ramps.
  - **The ground:** taxiways sit on ground as smooth as the runways and meet them without a step
    (no slope steeper than about 1:110 at KPDX). Their heights come from the runways, so loading
    terrain never moves them.
  - **Drawing:** they are drawn out to 5 NM, in two more draws per airport (one at KPDX, where the
    generic apron goes away). Airports without OpenStreetMap taxiways keep the generic apron and
    stub.
  - **Licence:** taxiway data © OpenStreetMap contributors. The pack's `nav/taxiways.csv` and
    `nav/aprons.csv` are shared under the Open Database License (`nav/TAXIWAYS-ODbL.txt`), and
    the About page carries the credit.
  - **Adding them to an existing install:** copy `data/nav/` from a data pack built with 1.3 or
    later over `flightsim/data/nav/` on the SD card. Older packs still work, with generic aprons.
  - **More regions:** the `datapack` workflow builds taxiways for any region (on by default).
- **Seattle to San Francisco pack** (owner, 2026-11-09; R3). A new `sea_sfo` preset
  covers the coast and the Cascades from Everett to San Jose: KSEA, KPDX, KEUG, KOTH, KSFO and the
  fields between in one pack (about 1.3 GB, taxiways at 211 airports), so you can fly between them
  without swapping packs. No 1.3 release was published, so this pack was never attached to one. It
  holds all of the Pacific Northwest pack, so use one or the other. Each pack now carries a
  `REGION.txt`.

- **GPS turns are arcs** (N10). At each fly-by waypoint the route turns along an arc tangent to
  both legs, flown at a constant bank: 15 degrees in the light aircraft, 20 in the jets (the
  autopilot's bank limit less 5, so it keeps room for wind). The AP and the flight director fly
  it with the bank fed forward and roll out on the next leg without overshoot, instead of
  cutting a sharp corner and intercepting the next leg. The map page, the mini nav and the route
  overlay draw the arcs, and the nav box shows the course you are turning onto. Turns over 135
  degrees, fly-over waypoints and course or hold legs are flown as before.
- **Flight director follows the GPS track.** A mode button pressed with the AP and the FD off
  turns the FD on in ROL with NAV armed, and NAV only captured on a closing intercept. Off course
  and heading away, the FD held the wings level for good, so following it took you away from the
  track (from the KPDX-KOTH cruise start: 26 NM off after 15 minutes). NAV armed over ROL now
  captures at once and flies its own intercept (up to 45 degrees). Over HDG it still waits for
  your intercept heading. NAV no longer captures on the ground, so the FD does not ask for bank
  on the takeoff roll. A pilot following the FD now tracks the plan as closely as the AP does.
- **Smooth runway intersections** (W1b). Each runway was flat at the mean of its two end
  elevations, and where two crossed, one simply ended in a step: 0.6 m where 10R/28L meets 03/21
  at KPDX, enough to wreck a fast roll down 28L. Runways now follow the grade between their ends,
  crossing runways blend into each other with no step (under about 1:130), the runway areas blend
  into the terrain over 150 m instead of 60 m, and the pavement, markings and lights sit exactly
  on the ground the wheels feel. Every airport with crossing runways gets the same treatment.
- **Flight log** (U2): FLIGHT LOG on the main menu lists every flight (when, the aircraft, from
  and to, how long and how it ended: LANDED, CRASHED, IN FLIGHT ...), with the details (distance,
  maximum altitude, landings, the last touchdown in fpm, fuel used) on A. The log is
  `flightsim/conf/flightlog.csv`, so an update keeps it. A flight that ends with Select + Start is
  logged as GAME CLOSED at the next start.
- **Flight plan screens:** the NO FLIGHT PLAN line, the divider and the route summary no longer
  sit behind the APPROACH and CLEAR PLAN rows, and in flight the DIRECT TO hint and the fuel line
  no longer overlap other text.
- README screenshots from the current build.

## 1.2.2 (unreleased)

- **Pocket Vectors in the Ports menu:** the launch script is now `PocketVectors.sh`, with box art
  for the stock OS (copied to `Roms/PORTS/Imgs/` the first time the game starts) and a
  `screenshot.png` for PortMaster. The `flightsim/` folder keeps its name, so `conf/` and `data/`
  stay. **After updating, delete the old `FlightSim.sh`**, or the game is listed twice.
- **One-zip install:** the release also carries `pocket-vectors-vX.Y.Z-Roms-PORTS.zip`, the game
  and the Pacific Northwest pack together, to unzip straight into `Roms/PORTS`.
- **1.2.1 measured on the RG40XXH (2026-11-07):** MED holds 59 fps in the cockpit (1.2.0: 30) and
  60 inside a cloud; the HUD takes 3.2 ms of CPU (8.0). Under an overcast layer and while orbiting
  the chase camera it still drops to 30.

## 1.2.1

Device tuning from the 1.2 timing run on the RG40XXH (X3c), and the flight data in the chase view.

- **Chase view:** speed, altitude, vertical speed and heading now show in the chase view, where
  the cockpit HUD has them (the tapes' value boxes, the heading box, GS / Mach, VS and the
  altimeter setting), plus the autopilot modes while the AP or the FD is on. No tapes or pitch
  ladder, so the aircraft stays the focus.
- **HUD CPU time:** the HUD is built about three times faster (the same picture, bit for bit). It
  took 8 ms of CPU per frame in the cockpit on the handheld.
- **GRAPHICS QUALITY MED** draws the terrain's detail noise from a texture: the same kind of
  noise for much less GPU work. HIGH keeps the 1.2.0 shader, LOW still has none.
- The sky is drawn after the terrain, so the GPU no longer shades it where the terrain covers it.
- **Performance log:** the launch log shows the GPU clock (`gpu clock:` lines, and
  `gpu <cur>/<max> MHz` on the SHOW FPS lines), and the draw count includes the airports.

## 1.2.0

- **1.1 device-test fixes.** The gear no longer moves when a menu closes with A. L2 + D-pad
  snaps the view and L2 + right stick looks around. R1 + Y cycles the nav source and L1 + Select
  goes direct to the active waypoint. Runway outlines clear below 250 ft above the field.
  L1 + R2 in ALT hold climbs or descends toward the altitude bug.
- **Autopilot TO/GA and FLC:** L1 + L3 goes around and flies the missed approach; L1 + Start
  climbs or descends on speed to the altitude bug.
- **Chase view:** L2 + L3 shows the aircraft from behind; L2 + right stick orbits.
- **Cloud layers** from the CLOUDS setting, the scenario or the METAR.
- **SIDs, STARs and approach transitions** on the flight-plan screen. They need a data pack built
  with the new `cifp.py`; older packs still load without them.
- **Spoken GPWS callouts** (MINIMUMS, 500 … 10, SINK RATE, PULL UP and more). GPWS VOICE OFF
  keeps the tones.
- **Fuel:** a FUEL row on the new-flight screen (AS LOADED, FULL, 75 %, 50 %, 25 %, AUTO for the
  plan plus reserves), endurance on the HUD, and LOW FUEL warnings.
- **Performance tools:** SHOW FPS shows the frame rate on screen, and the launch log gets timing
  tables. GRAPHICS QUALITY LOW / MED / HIGH sets the terrain detail (MED is the 1.1 look).
- The About page shows the real version (the 1.1.0 build still said 0.1.0).

Fixes from the 1.2 device test (2026-11-05):

- **Route overlay:** the magenta line climbs out of the departure runway and descends to the
  landing runway at 3°, through the published approach altitudes, instead of dropping straight
  down from cruise onto the runway. It clears below 250 ft above the field on the approach, like
  the path and the runway outlines. The runway waypoint has no pole, and the missed approach shows
  once you fly it.
- **Autopilot:** HDG, NAV, APR, ALT, VS and FLC turn the flight director on when the AP and the
  FD are both off, like TO/GA. L1 + R2 used to work only with the AP on.
- **Audio:** a 1024-sample buffer on the handheld against crackle (ALSA underruns);
  `audio_buffer_samples` in `settings.ini` overrides it, and the log shows the size in use.
- **SD cards written on a Mac:** `._*` files no longer show up (or warn) in the aircraft and
  flight-plan lists.
- **Frame rate on the RG40XXH:** MED (the default) holds 30 fps in the cockpit, LOW 60, HIGH 30.
- **Data pack:** the release carries a Pacific Northwest pack with SIDs and STARs
  (`pocket-vectors-v1.2.0-data-pdx_oth.zip`). To add them to an existing install, copy its
  `data/nav/` over `flightsim/data/nav/`.

## 1.1.0

- **Buttons match the printed labels on the RG40XXH.** A = gear, B = brakes, X = speedbrake,
  Y = HUD declutter. Select works whether the firmware reports it as `guide` or `back`, so the
  Menu key also acts as Select. R3 is not bound in flight. If you created
  `flightsim/conf/controls.ini` for the 1.0 workaround, delete it.
- **Help menu** on the main menu and the pause menu: the live control list, a button test with
  Swap A/B and Swap X/Y, how-to pages, and About with the build and the data attribution.
- **Mini nav:** a small track-up route map in a HUD corner. Off by default; turn it on with
  MINI NAV in the pause menu.
- **World overlays:** route poles, vertical-path gates, nearby airports and brighter runway
  outlines. L3 cycles OFF, ROUTE, ROUTE+PATH, AIRPORTS and ALL. All layers start off.
- **Release tooling:** `flightsim/tools/sdcard/make_sdcard_zip.py` combines a game zip, data
  packs and `.fms` plans into one `Roms/PORTS` zip. Tagged releases publish the game only.
- The About page shows the real version (it said 0.1.0 in 1.0).

## 1.0.0

First release. JSBSim flight model with the stock fleet from the Cessna 172 to the 747, a full
HUD, worldwide airports with markings, lights and PAPI, FAA approaches, fixes and airways, a
synthesized ILS for any runway, flight plans built in game or loaded from `.fms`, a moving map,
autopilot, weather, terrain warnings, night lighting and procedural audio. Terrain for the
Portland (KPDX) to North Bend (KOTH) region in the `pdx_oth` data pack.

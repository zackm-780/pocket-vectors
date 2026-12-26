# Traffic, collisions and radio: the shared rules

Owner, 2026-12-23: make the world feel alive "with realistic traffic activity with radio calls and
call signs"; "if planes collide then it causes a crash"; "too many planes may overload processing so
we have to think about how to despawn them out of your range based on relational positioning"; and
ATC only if it "lines up with the reality of what the plane is doing".

This is the spec the A cards ([wp/A1.md](wp/A1.md) to [wp/A9.md](wp/A9.md)) point at. A card names
the sections it needs. Numbers marked *(start)* are first values to tune on the device; change them
here when they change in the code. PLAN decision D24 puts this in scope.

## 1. What the player gets

Other aircraft fly, land, take off, taxi and park around the player. They have call signs, they talk
on the radio, and they stay out of the player's way. Hitting one is a crash. It all works offline
and without any new button, because the player already has enough to do with two thumbs.

It is not a full ATC. No call in cards A1 to A8 tells the player to do anything. One button more, for
those who want it, calls the tower (A9, section 12); until the player presses it, the tower says
nothing to them.

## 2. Rules that hold everywhere

1. **The player always has priority.** Traffic holds short, extends, slows down or goes around for
   the player. The player never has to give way, so every collision can be avoided.
2. **Observed, not assumed.** Everything about the player comes from the aircraft state, as a radar
   and a controller's eyes would see it: position, height, track, speed, on the ground or not. Never
   from the flight plan alone.
3. **Nothing appears or vanishes in view**, on the player's runway, or on its final approach.
4. **Never talk about an aircraft that isn't there.** A call is built from the live state, is
   checked again at the moment it is spoken, and is dropped if it is no longer true.
5. **Say each thing once.** Calls come from a change of state, never from a timer.
6. **A fixed pool.** Storage is sized at start. No allocation per frame or step.
7. **Deterministic.** The same seed, scenario and inputs give the same traffic. Tests rely on it.
8. **Off means off.** With TRAFFIC OFF, or in a headless run without a `[traffic]` section, nothing
   runs and every existing test and trace stays the same.

## 3. Where it lives

New module `src/traffic/`: logic only, no GL, no SDL, no JSBSim. Drawing is in `src/world/`.

| Part | Card | What it does |
|---|---|---|
| `TrafficTypes.{h,cpp}` | A1 | `TrafficAircraft`, `TrafficPose`, `PlayerView`, `TrafficOptions`, the constants, the type list |
| `TrafficPath.*` | A1 | A path of legs with fly-by arcs; position, track, height, bank and pitch at a distance along it |
| `TrafficSystem.*` | A1 | The pool, the bubble (section 5), the 10 Hz tick, the events |
| `EnrouteTraffic.cpp` | A1 | Enroute traffic: its routes, heights and paths |
| `TrafficRenderer.*` in `src/world/` | A2 | Models, dots and lights (section 4) |
| `Collision.*`, `Conflict.*` | A3 | The hit test, the alert, traffic avoiding the player (sections 8, 9) |
| `Callsigns.*`, `AirportOps.*` | A4 | Call signs (section 11), tower, hours, frequencies, pattern |
| `PlayerIntent.*`, `RunwayBook.*` | A5a | What the player is doing, who uses which runway when (section 7) |
| `FlowPaths.*` | A5b | The air paths around a runway, the motions on it, and where an aircraft will be |
| `AirportFlow.*` | A5b | Arrivals, departures and the pattern (sections 5 to 7) |
| `TaxiGraph.*` | A6 | The taxiways of one airport as a network, where they meet the runways, the shortest ways |
| `Parking.*`, `ParkedAircraft.h` | A6 | The spots on the aprons and who stands on them |
| `GroundFlow.*` (`GroundPath.cpp`, `GroundPlans.cpp`) | A6 | Moving on the taxiways and giving way there (section 6) |
| `AirportGround.*` | A6 | The ground side of `AirportFlow`: which runways the taxiways serve, who taxies where |
| `ParkedMesh.*` in `src/world/` | A6 | The parked aircraft of an airport as one mesh |
| `RadioCalls.*`, `RadioQueue.*` | A7, A8 | What is said and when (section 10), the voice clips |
| `Tower.*`, `TowerWords.*` | A9 | The tower that answers the player (section 12), and its rows |
| `Legs.h` | A7, A9 | Final, base and downwind, as seen from the runway |

`Simulation` owns one `TrafficSystem` and calls it in `stepOnce()` after the flight model, every
12th step (10 Hz of **sim** time). So traffic stops when the game is paused, stops when the player
has crashed (sim time stops there), and keeps up with time acceleration (U4) without special cases.
The renderer interpolates between the last two poses, so 10 Hz looks smooth.

`PlayerView` is the only thing traffic knows about the player: latitude, longitude, height MSL and
AGL, ground speed, vertical speed, true track and heading, pitch, roll, on the ground or not, and
wingspan. Its full shape, for the hit test, is kept by `Simulation` (section 8). The plan's
destination goes to `AirportFlow`, not into `PlayerView` (A5), and `AirportFlow` finds the nearest
airport itself (to decide where to put traffic, never to guess what the player will do).

Traffic aircraft are **kinematic**: they follow a path with sensible speeds, climb rates and bank
angles. They do not run JSBSim. One JSBSim aircraft costs 84–94 µs per step on the device, 120 times
a second, about 1 % of a core each, before its autopilot; its memory was not measured. A path costs
almost nothing, never stalls or drifts off its approach, and gives the same result every time.

## 4. Cost: drawing is what counts

On the RG40XXH (DEVICE.md §3) MED runs at 59 fps in the cockpit with about 10 ms of CPU free, but at
30–40 fps under an overcast layer and in the chase orbit, where the GPU is the limit. Budget for all
traffic: **CPU 0.5 ms** a frame, **at most 8 draw calls**, **at most 6,000 triangles**
for moving aircraft plus 8,000 for parked ones *(start)*.

- Moving the pool is cheap: 12 aircraft × 10 Hz is 120 small path updates a second.
- There is **one** level of simulation and **two** levels of drawing:
  - a **model** (`buildExternalModel`, under 1,500 triangles) when its wingspan covers at least 4
    px. At 480 lines and the default 55° view that is about 0.7 NM for a C172 and 1.8 NM for a 737;
  - otherwise a **dot** of 2–3 px, darker than the sky by day, with its lights at night. All dots
    and lights of all aircraft go out in one batched draw.
- At most **4 models** at once *(start)*: the nearest ones. The rest stay dots.
- One mesh per aircraft kind, shared by every aircraft of that kind, scaled to its span; gear up and
  gear down are two meshes. Nothing is rebuilt in flight.
- Parked aircraft (A6) are one merged mesh per airport, one draw call: up to 24 aircraft, or as many
  as fit in 8,000 triangles. The mesh is made again, in under a millisecond on a desktop, only when
  one of them changes, which nobody sees (section 6).
- Beyond the weather's visibility, inside a cloud, or behind the camera: not drawn.
- When the frame time stays above 28 ms for 3 s, the model limit drops by one (down to 1); it comes
  back up after 10 s under 20 ms. The number of aircraft flying does not change, because that would
  change what the radio and the runway are doing.

## 5. The bubble: who exists, and when they leave

**Pool:** `kMaxTraffic = 12` moving aircraft. TRAFFIC LIGHT uses 6, NORMAL uses 12.

**Rings, horizontal distance from the player:**

| Distance | What happens |
|---|---|
| inside 5 NM | Pinned: never removed, never created (except on a parking spot or behind a runway hold, out of view) |
| 8–12 NM | New flying aircraft appear here, at a place on their path, outside the view or smaller than 1 px |
| beyond 15 NM | Removed, unless pinned. The gap between 12 and 15 stops aircraft flickering in and out |

At cruise the player covers 15 NM in 2 minutes, so an aircraft going the other way is gone quickly:
cruise gets one or two crossing or opposite aircraft at a time, at the right altitude for their
direction, and at least 1,000 ft above or below the player.

**In view** is a cone 100° wide around the player's nose. "Smaller than 1 px" is judged at 480 lines
and a 55° view (`kViewPxPerRad`), from the slant distance and the wingspan, so a light aircraft that
is under a pixel may be created ahead.

**Not back again.** A new enroute aircraft is not created within 3 NM of a place where one was
removed in the last 120 s (a ring of the last 16 removals), nor within 3 NM and 1,000 ft of another
aircraft.

**Enroute routes** join two real airports with a runway the type can use (jets need a paved one),
never a seaplane base. Light aircraft pick airports within 100 NM for a route of at least 25 NM,
jets within 600 NM for at least 150 NM. The route passes within 10 NM of the player, who is between
its ends, and the farther end is at least 15 NM beyond the player. When no pair is found (few
airports, the edge of the pack, the sea) the route runs from or to one airport. With no airport in
reach none are created. `XTST` is used only when it is the only airport. At most 2 (LIGHT) or 4
(NORMAL) fly at once. In flight, 5 to 30 s pass after one appears or leaves before the next.

**Enroute height** is within 6,000 ft of the player's and at least 1,000 ft from it when created,
no more than 4,000 ft above the type's cruise height; light aircraft stay below 10,000 ft, jets fly
above it. An aircraft is only created when, for the next 3 minutes along the player's present track,
speed and climb, it stays 1,000 ft or 2 NM away. It is level for that, so it is also not created
where a terrain climb would fall due in that time, judged from where it will be by then.

**Airports:** arrivals, departures and pattern traffic run only at an *active* airport. Active means
the player is within 15 NM and below 10,000 ft above the field. At most two are active: the nearest
one and, within 25 NM, the plan's destination. An airport that stops being active accepts no new
aircraft; those it has finish or leave the bubble.

**How busy an airport is:** a target of 5 aircraft at a large airport, 3 at one with an open tower,
1 at a strip with a hard runway of 1,800 ft or more, none elsewhere. Half of that at night (the sun
6° below the horizon) and half with TRAFFIC LIGHT; the seed decides what a half aircraft is. Large
airports get mostly jets. Below 3 miles or a 1,000 ft ceiling there is no pattern traffic.

With TRAFFIC LIGHT the scenario's own `acN` aircraft (section 13) can take the pool past 6, never
past 12.

**Pinned** aircraft can't be removed. An aircraft is pinned while any of these is true:

- it is within 5 NM of the player, or drawn as a model;
- the player heard a call about it in the last 60 s;
- it is in the same runway sequence as the player (section 7);
- the player was told about it (A9: "number two, follow the Cessna").

**If the pool is full** and something more important is needed (an arrival at the active airport,
say), the removed one is the first that is not pinned, in this order: enroute farthest away; at an
airport that is no longer active; departures already leaving; the farthest pattern aircraft. If
every aircraft is pinned, the new one waits.

**How removal affects the player's sequence.** The runway book (section 7) is always updated before
an aircraft goes. A removal may only help the player: they move up, or nothing changes. It never
moves the player back or takes back something already said.

**Jumps.** NEW FLIGHT, RESTART and RESUME clear the pool and fill it again before the first frame,
2 to 14 NM from the player, at least 1,000 ft above or below, off the player's runway, and off its
approach. The approach is the last 8 NM, 1 NM either side, up to 1,000 ft above a 3° path, of a
runway the player is on or is lined up with (within 10 NM, track within 30°, 1 NM either side, no
more than 2,000 ft above that path). Aircraft created in flight stay off it too. At 4x time or
faster, no new aircraft appear at airports; those already flying carry on.

## 6. How traffic moves

- **Path:** legs between points with a height and a speed at each point, 32 points and 60 NM at
  most. Corners are fly-by arcs with the turn rule of `src/nav/FlyBy.h`, in a local frame around the
  path, at 22° of design bank: that leaves room under 25° for the airspeed changing on the way
  round. An enroute aircraft that nears the end of its path gets the next stretch of the same line.
  Speed changes at up to 1.5 kt/s in the air; a height change uses the type's
  climb or descent rate. Bank = atan(v² / (g·R)), at most 25°. Pitch = path angle plus the type's
  attitude for its speed. On the ground: 15 kt on taxiways, about 8 kt in turns, 2 m/s² of braking
  on the runway.
- **Wind:** paths are over the ground. Airspeed gives the ground speed with the wind on that leg,
  and the nose points into the wind by the drift angle.
- **Types** come from the game's own aircraft profiles (`assets/aircraft/*.ini`): span, Vr, Vref,
  cruise speed. `assets/traffic/types.ini` adds how often each one appears, its climb and descent
  rate, and which runways it accepts (length, hard surface). A 787 never shows up at a 3,000 ft
  strip.
- **Terrain:** an enroute aircraft is at least 2,000 ft above any terrain on its route by the time it
  is 5 NM from it (`TerrainQuery::elevationM`, which never blocks). Once a second it looks along the
  route, every 0.5 NM to 5 NM and then every 1 NM to 55 NM. It starts to climb when waiting any
  longer would be too late at the type's rate and the speed up there, so a far mountain waits its
  turn, and it climbs in 2,000 ft steps. An aircraft is only created when the first 35 NM of its
  route are 2,000 ft below it and what follows, to 55 NM, can still be climbed over in time.
  Aircraft made with `TrafficSystem::add` (A4 to A6) get neither this climb nor the next stretch:
  their paths are the caller's job. A pattern or approach that would pass less than 500 ft above
  terrain, outside the last 2 NM to the runway, is not used.
- **Cruise altitudes:** VFR and IFR by direction of flight (magnetic track 0–179 odd thousands,
  180–359 even; VFR plus 500 ft).

### On the ground (A6)

**The network** (`TaxiGraph`) is made from the pack's taxiways when an airport becomes active, about
1 ms on a desktop at a large airport and spread over a few ticks in flight. Points within 1 m of
each other are one. What lies inside a runway's strip (its pavement and 15 m on either side) is cut
out, so no route follows a runway. What is left meets each runway at its *entries*. Holding short is
60 m from the runway's edge, or farther back where another runway is closer. A taxiway that leads
across a runway is a link of its own with a hold short point before it.

**Spots** (`Parking`) come from the aprons and from the dead ends of the stands' own taxilanes. There
are three sizes: 15 m apart for light aircraft, 45 m for airliners, 75 m for heavy ones, each kept
clear of taxiways, runways and other spots. The way between a spot and its taxiway must be clear of
the rest, or nobody taxies there. The airport's ident is the seed, so an airport always has the same
spots. Between 30 and 60 % of them have a parked aircraft, 24 at most, of the types that can use the
airport.

**Which airports.** A runway end is *served* when an aircraft can taxi from a spot to its start and
from its exits to a spot, worked out for each type. On an end that is not served, and at an airport
without taxiways in the pack, everything is as it was before A6 (section 7, *After landing*). There
are no parked aircraft at an airport without taxiways.

**A departure** starts from a parked aircraft that the player cannot see, or from a free spot out of
sight. It taxies to the hold short point, waits its turn, asks the runway book and lines up. **An
arrival** turns off at the first exit it can make once it is slower than 40 kt, taxies to a free spot
of its size, and becomes one of the parked aircraft when nobody is looking. One that is watched for 3
minutes on its spot departs again. An arrival that finds no way out for 10 s at the end of its roll
leaves the runway as it does without taxiways.

**Crossing a runway** needs the book's yes for every pavement on the way, as for a takeoff, and a
clear way to the other side. The crossing is in the book until the aircraft is off. One that has
waited 2 minutes for nothing but the book asks before those that came later, and new arrivals leave it
a gap of 3 minutes. At a busy airport it can still wait up to 9 minutes (KSFO, in the pack run).

**Giving way.** All that move at an airport stand in one order, *the line*. An aircraft may only stop
where it is out of the way of those before it, so they never wait for each other in a circle. The
order is first come, first served where two ways meet: two change places when the later one gets there
first and that is still safe. Each stays 30 m behind the one ahead. Behind this is a net: a ring that
stands for 10 s is broken by removing one that nobody sees, or by pushing one on at walking pace.

**The player** is not in the line; everybody gives way to them (section 9).

## 7. The runway book: traffic that fits the player

One `RunwayBook` per active airport. It lists, for each runway, who is on it, who is on final with
the time they cross the threshold, and who is holding short. Crossing runways count as one, and so do
runways whose pavements come within 300 m of each other. Parallel runways (within 15°) are independent
when their centerlines are 2,500 ft or more apart.

**Runway in use**, checked when an airport becomes active, then every 2 minutes, and changed only
when no one is within 5 NM on final:

1. the runway the player is on, is approaching, or took off from in the last 3 minutes;
2. otherwise the most headwind, when the wind is 5 kt or more, among the runways that are at least 60 %
   as long as the longest hard one;
3. otherwise the longest hard runway.

**The player in the book.** Read from `PlayerView` with 3 s of persistence, so that a wobble does
not change it:

| State | Seen as |
|---|---|
| On the runway | On the ground, within the runway's edges plus 10 m |
| Holding or taxiing | On the ground, anywhere else |
| Departing | Left that runway less than 60 s ago, or accelerating on it above 40 kt |
| Arriving | Within 10 NM of the threshold, inside 15° of the extended centerline, track within 30° of the runway, below 3,500 ft above it and not climbing. ETA = distance / ground speed |
| In the pattern | Within 3 NM, below 2,000 ft above the field, and none of the above |
| Passing | Anything else |

The details (`PlayerIntent.cpp`): *not climbing* is up to 200 fpm. A player who holds is *holding short*
of a runway within 90 m of its edge; further away they only taxi. A low pass, under 200 ft over the
pavement, is arriving with the time now, and climbing out of it is departing. A landing that brakes is
not departing, and neither is taxiing off.

**What traffic does about it:**

- Player on the runway: nobody lines up, nobody lands. An arrival goes around by 300 ft above the
  field at the latest. When the runway has been occupied for 60 s, arrivals use another runway or
  leave; there is no string of go-arounds.
- Player arriving: nobody takes the runway unless they will be off it 30 s before the player is
  there. An aircraft ahead on final carries on if it lands at least 75 s ahead; otherwise it breaks
  off. Aircraft behind the player slow down, extend, or leave.
- Player holding short: arrivals inside 2 NM land, the next one is delayed so that the player gets a
  gap of at least 90 s within 3 minutes. The gap starts when those inside 2 NM are down and off, and
  comes again 3 minutes after it ends while the player still waits.
- Player cleared for takeoff (A9): the runway is theirs from that moment until they are airborne or
  have taxied away, however long that takes. Nobody starts, and nobody lands within 75 s, an arrival
  inside 2 NM included.
- Player in the pattern: nobody starts a takeoff that would not be off the runway 30 s before the
  player could reach the nearest threshold.
- A player landing the other way on the same runway: an arrival in front needs 120 s, not 75.
- Between traffic: 90 s between landings, 60 s between takeoffs, 120 s behind a heavy, and a takeoff
  only when the next arrival is at least 2.5 NM out.

**Going around:** climb straight ahead to 500 ft, sidestep 0.3 NM away from the player and from any
parallel runway, climb to pattern height, then fly the pattern again or, the second time, leave.
Above 500 ft an approach is broken off instead: it turns away and leaves. So does one that would
otherwise climb toward a player landing the other way. When neither side can be flown it climbs
straight ahead; it never lands because it found no way out. Each has a reason: the book's, or *gave
way to the player* when avoiding them (section 9) has moved it too far from its path to land.

**Plans are whole.** An arrival appears only when its path, landing and exit fit and the book has
room; a departure lines up only when its climb-out is clear. A plan stays 0.65 NM or 650 ft from
where every other aircraft will be, worked out 5 s at a time (`FlightTrack`), so that 0.5 NM or 500
ft is kept in flight. Enroute traffic gives way to airport traffic as it does to the player, only
wider.

What is behind a plan is looked at again when it is flown: a touch and go stops when a player has
come in from the other end, one held while it lined up asks the book again, and one going round
turns to its own side of a player who takes off below it. A departure looks 4 minutes along the line
of a slower player ahead, everybody else 90 s.

**How well it holds** (A5b, on a desktop): the card's 300 random runs of about 15 minutes keep every
rule. Of 9,000 more that nothing was tuned on, 27 did not (0.3 %). In 12 an aircraft came within
0.25 NM and 300 ft of the player; the nearest passed 0.04 NM away and 242 ft above. In 10 two
aircraft came within 0.5 NM and 500 ft of each other, and in 5 the checker could not confirm the
reason counted. Those traced were mostly a player turning toward an aircraft, or giving way to one
that led toward another.

**After landing** without taxiways (section 6): brake to taxi speed, turn off at a right angle, on
the side away from a player who watches from beside the runway, and stop 60 m from the edge. An
aircraft nobody can see (more than 1.5 NM away or behind the player) is removed. One that has been in
view for 90 s taxis back beside the runway to the hold short point and departs again, when the way is
free.

**The runway a flight starts on** has no traffic within 5 NM on final, and stays closed to traffic
until the player has left it or been still for 60 s.

## 8. Collisions

- Always on, with traffic of any kind, in the air, on the ground, and against parked aircraft. No
  setting turns it off (TRAFFIC OFF means there is nothing to hit).
- **Shape:** two capsules for each aircraft, one along the fuselage and one along the wing, from the
  span and length (`ExternalModelInfo`), at 90 % of the real size, so that what looks like a near
  miss is a near miss. The tail fin has none.
- **Test:** a sphere check first; only for pairs that could touch on the way, the capsules are swept
  from the last pose to this one in steps of at most 0.5 m of relative movement (up to 256). Closing
  at 900 kt is 46 m per traffic tick, so without the sweep two aircraft would pass through each
  other. When both are on the ground, the height difference doesn't count.
- **What was drawn is what is tested.** The picture shows traffic between its last two poses, one
  tick behind sim time. So every sim step, the player's movement in that step is tested against each
  aircraft over the same part of the way between those poses. After a hit the picture stops at the
  contact: the other aircraft where it touched, the player at most one sim step past that point.
- **Result:** the player crashes (`FlightModel::crash(reason)`), with the reason `midair collision`,
  `hit traffic on the ground` (when either is on the ground), or `hit a parked aircraft`. The HUD,
  the audio and the flight log already handle a crash. The other aircraft stops there.
- One second of grace after a start, the same as the flight model's.
- Traffic does not collide with traffic: its separation is the runway book's job, and a test checks
  it.

## 9. Traffic near the player

- **Alert:** when a flying aircraft would come within 0.3 NM and 500 ft in the next 30 s, the HUD
  shows `TRAFFIC` (amber) with where to look: `TRAFFIC 2 O'CLOCK LOW 0.8 NM`. The voice says
  "traffic" once. The alert repeats only for a different aircraft, or after 30 s without a threat.
  Time acceleration drops to 1x. Quiet while the player is on the ground, and below 400 ft on final.
  A threat has to last 1 s, unless it is under 10 s away, so a wobble is not an alert. The line stays
  5 s after the threat is over. The clock position is from the player's **heading**; LOW and HIGH are
  beyond 300 ft, LEVEL inside it. Traffic gives way first, so with a player who holds course the
  alert is rare; one who turns at an aircraft gets it 10 s or more before a hit.
- **Traffic gives way** in the air: 45 s before it would come that close it changes height by
  500–1,000 ft, away from the player, at its type's own climb or descent rate. When height is not
  enough in the time left, it also sidesteps, by up to 0.5 NM. It stays 1,000 ft above the terrain
  ahead. This is an offset from a path that doesn't change (`GiveWay` in `Conflict.h`), and it goes
  back to nothing after 5 s without a conflict, when the way back is clear. Nobody gives way to a
  player who is on the ground: that is the runway book's job (section 7).
- **On the ground** (A6) traffic stops 60 m short of a player who is in its way; one whose way passes
  clear of the player goes on. After 8 s it looks for another way round. When the player has stood
  still for 20 s and it stands in front of them, it may also turn round, to another entry or back to
  a spot, so that it does not hold them up. One that has been stopped like this for 60 s and that
  nobody sees is removed.
- **Where shown:** on the map page and the mini nav, the 8 nearest within 10 NM as small diamonds
  with the height difference in hundreds of feet (`+05`) and an arrow when climbing or descending.
  In the world view, no labels by default: finding it out of the window is the fun.

## 10. The radio

- **One frequency, chosen for the player.** Nothing to tune. Of the active airports it is first the
  one the player lands at, leaves, or stands on or beside a runway of; then the one whose pattern the
  player is in; then the nearest. On the ILS to KPDX 28L the nearest is KTTD, which would be the wrong
  one. Tower open: the tower and the pilots talk. Tower closed, or no tower: pilots announce
  themselves ("North Bend traffic"). No active airport: silence.
- **Calls** (A7) are made when an aircraft changes state: entering the pattern or 8 NM on final,
  base, final, cleared to land, cleared for takeoff, going around, clear of the runway. Tower calls
  are one exchange: the instruction and a short read back.
- **Before a call is spoken** it is checked again: does the aircraft still exist, is it still in
  that state, is the runway still the one in the call, and does the call agree with the runway book?
  If not, it is dropped, not delayed. A call older than 10 s is dropped.
- **Turned away, but it does not look like it yet.** High up, the flow gives an arrival a new way and
  leaves it in Approach, so for some seconds it still flies down the final. The book has the distance
  still to fly: more than 1 NM over what is left of the final means turned away. Such an aircraft is
  not cleared to land, and one behind it only when it has left the final. If it had 5 NM or less still
  to fly, it is told to go around, and its next circuit is called again.
- **Not annoying:** one voice at a time; a queue of 3; at least 4 s between exchanges, and at most 5
  exchanges a minute *(start)*; the same aircraft at most once every 20 s; nothing during a GPWS
  alert, below 200 ft on the player's landing, or at more than 1x. RADIO CHATTER is FULL, KEY (only
  the player's runway and aircraft within 5 NM) or OFF. What KEY leaves out is said when the aircraft
  has come near, if it is still so.
- **Text:** two rows of small type at the bottom left (x 16–356, y 403–430 of 640 × 480), 50
  characters each, shown for as long as the call lasts plus 3 s. Off with the HUD at MIN. When a
  tower's row is too long it does without the airport's name, then the word TOWER, then the runway
  (the read back has it), then the wind. What the tower says to the player (A9) may take both
  rows; its read back is then only heard. Only a landing clearance behind somebody can be too long for
  that: the rows do without the wind, then without where the other one is, and the voice has both. The
  pause menu's RADIO LOG has the last 10 calls.
- **Voice** (A8): recorded words put together, 8 kHz µ-law, made offline with Flite (PLAN D25, format
  in `tools/audio/README.md`). One voice for the tower, three for pilots, picked by the aircraft's
  id. Airline flight numbers are said in groups ("ALASKA FOUR FIFTY-TWO"), other call signs and
  runway numbers one character at a time. The tower leaves out its airport's name (the text has it).
  Its own audio channel: a click, a little hiss, a radio filter; engine, wind and weather go down
  3 dB meanwhile. Any GPWS voice or alert tone cuts the call, which is not repeated; a pause holds
  the place. The queue waits for the real length of the speech. A call with a word that has no clip
  is shown as text and not spoken at all: never half a sentence.

## 11. Call signs

- **Light aircraft:** type and the last three of a US registration: `SKYHAWK 52B`, `CHEROKEE 7MK`.
- **Airlines:** telephony name and number: `ALASKA 452`, `HORIZON 2063`. Names, aircraft types and
  how often each appears are in `assets/traffic/callsigns.ini`, so a name can be changed without
  code. Numbers are made up and don't stand for a real service. Numbers of well-known accidents are
  excluded (the list is in the same file).
- **Business jets:** a registration, or a made-up operator from the same file.
- No liveries, logos or airline colors: aircraft are painted in three or four plain schemes.
- Two aircraft in the pool never have call signs that end in the same two characters.
- The player is the profile's type and the last three of a registration that is picked once and kept as
  `registration` in `settings.ini` (`N4152B`: `SKYHAWK 52B`, `BOEING 737 52B`). Change it there. No
  traffic gets a call sign that ends like it.
- Airline names are the owner's decision OD7. The file starts with real telephony names; made-up
  ones are a change to that file only.

## 12. The tower and the player (A9)

The owner's worry is the right one: a controller that repeats itself or ignores what the aircraft is
doing is worse than none. The owner said yes to building it on 2026-12-25 (OD8), and it has to meet all
of these. Each has a test of that name in `tests/traffic/towerTest.cpp`:

1. Every sentence is true when it is spoken: position, runway, sequence, wind.
2. It follows what the aircraft does. Turn to another runway and the tower works with that runway.
3. Nothing is said about something the player is already doing or has already done.
4. Every instruction can be flown by this aircraft from where it is. Terrain is checked.
5. The reason for a call must have been true for 2 s before the call.
6. Nothing is said twice, unless the player asks ("say again").
7. No clearance is taken back, except by "go around", and that only for a runway that is blocked.
8. If the player says nothing, the tower says nothing. No nagging, no penalty, no "possible pilot
   deviation".
9. One button (L2 + A): a press makes the call that fits now, holding it lists the others.
10. No vectors and no enroute control in the first version.

**How it works.** `Tower` looks at the player, the runway book and the traffic at every traffic tick and
works out what a tower would say now: the *standing decision*. Whether it says it is another question.

- **Contact** begins with a call of the player to an open tower within 10 NM and ends without a word:
  stopped after a landing, airborne after a takeoff, 11 NM away, LEAVING, the tower closes. Meanwhile
  that airport keeps the frequency. A press waits up to 20 s for its turn.
  The others wait for the player's exchange, except a GO AROUND of theirs, which goes first and
  directly after what is being said, without the gap.
- **An answer** is the standing decision, once it has stood for 2 s. If nothing stands that long within
  8 s, it is `ROGER`.
- **Without being asked** the tower gives only the clearance that was not possible yet (to land, for the
  next option, for takeoff), one for another runway when the player lines up with that, and GO AROUND.
- **A clearance to land** needs a player who is lined up, a descent of at most 6.5° (jets 4.5°) to the
  runway with no terrain in the way, a runway long and hard enough for the type (`types.ini`), and a book
  in which everybody ahead is off 10 s before the player is there. It stands until the approach is
  over: landed, 300 ft above its lowest point, GOING AROUND said, or cleared for another runway. An
  orbit doesn't end it. Back on the first runway after a clearance for another, it is given anew.
- **A clearance for takeoff** needs the runway and those that conflict with it free, and nobody on final
  within 2.5 NM or 90 s. From then on the book keeps the runway for the player (section 7).
- **GO AROUND** needs somebody on the pavement who will not be off in time, with 45 s or less to the
  threshold. It is the only sentence said below 200 ft on the landing, and never below 100 ft.
- **The one to follow** uses the same runway, is ahead of the player, and is named with the leg it is on.
- **The player's words** come from the same looking: the runway they are lined up with, the leg they are
  on, or miles and a direction from the airport. The read back is made by itself, in the player's voice or
  silent (RADIO: MY VOICE). There is no approach controller, no ground, and no taxi clearance.

The sentences are in [the card](wp/A9.md), steps 3 and 4. The words are `TowerWords.cpp` (rows) and
`RadioSpeech.cpp` (voices).

## 13. Scenarios, settings and tests

Scenario section (all optional):

```ini
[traffic]
; off | light | normal
density = normal
seed = 7
; type, lat, lon, ft MSL, true track, kt, seconds
ac1 = c172p, 45.60, -122.70, 2500, 90, 100, 270
; this one never gives way (to force a collision in a test)
ac1_hold = 1
; A5: airport, runway, arrivals waiting (0 to 4)
runway_flow = KPDX 28R 4
```

A comment takes a line of its own: a value is read as written, to the end of the line.

`ac1` to `ac12` each place one aircraft on a straight, level line for a test or a screenshot; an
unknown type is an error at load. Gaps are fine, and each keeps its number, also in a saved flight.
`runway_flow` makes that airport active, that runway the one in use for the first 10 minutes, and
puts that many arrivals on final, the first about 4 NM out. Commas may stand between the three
words. A saved flight does not keep it.
Placed aircraft are scripted, like `[inputs]`: a resumed flight leaves them out, and RESTART FLIGHT
has them again.

Without `density` in the section, an interactive flight uses the TRAFFIC setting, and a headless,
`--frames` or bench run is off: only `acN` aircraft fly. `density` in the section wins over the
setting, also when the setting is changed in flight. Without `seed`, an interactive flight picks one
and logs it; a headless run uses 1.

Settings (`settings.ini`): `traffic = off | light | normal` (default `light` until the device
session T5 says otherwise), `radio_chatter = full | key | off` (default `key`),
`radio_voice = true`, `radio_volume = low | normal | high` (default `normal`), `radio_own_voice = true`
(the player's lines to the tower are spoken too, A9), `registration` (section 11).

Every card adds to one soak test, `tests/traffic/trafficSoakTest.cpp`: hours of sim time with
several seeds and a scripted player, checking the rules in section 2 every tick. It must finish in
under 20 s on a desktop.

Taxiing has its own (A6), `tests/traffic/groundAcceptanceTest.cpp`: four made-up airports, two of them
with runways to cross, and a player on the apron, driving about, parked on taxiway junctions or in the
air. Two checkers that share no code with the traffic watch it: `flowChecker.h` for the airport's rules,
`groundChecker.h` for shapes, gaps and deadlocks. CI runs a short part. The whole of it, and an hour
each at six airports of a real pack:

```bash
cd build
FSIM_LONG_TESTS=1 ./flightsim_tests -tc="ground acceptance:*"
FSIM_PACK=<data dir> ./flightsim_tests -tc="ground acceptance: the real pack" -ns
```

So has the radio (A7), `tests/traffic/radioTruthTest.cpp`. A checker that shares no code with the radio
reads the rows as a player would and compares them with the aircraft of that tick; then it watches
whether what was said comes true. A player flies patterns, lands, passes low and parks beside the
runways. CI runs 5 seeds, six hours of sim time in about 3 s. All 45 seeds, one seed with every
exchange printed, and a real pack:

```bash
cd build
FSIM_LONG_TESTS=1 ./flightsim_tests -tc="radio truth: soak"
FSIM_RADIO_SEED=7 FSIM_RADIO_TRACE=1 ./flightsim_tests -tc="radio truth: soak"
FSIM_PACK=<data dir> ./flightsim_tests -tc="radio truth: the real pack" -ns
```

The tower (A9) has both. `tests/traffic/towerTest.cpp` has one test for each of the ten rules, and
`tests/traffic/towerFlightsTest.cpp` flies 100 flights that do the unexpected: the wrong runway,
orbits, two go-arounds, landing and taking off without a word, calling again and again. Its checker
knows the card and not the tower. It reads the rows, watches the promises, and asks for a clearance
that is owed. What A7's checker objects to in the others' calls only counts when the same flight
without a press doesn't have it. All six sets (600 flights), and one flight alone with every exchange
printed:

```bash
cd build
FSIM_LONG_TESTS=1 ./flightsim_tests -tc="tower flights: 100 flights*"
FSIM_TOWER_FLIGHT=40 FSIM_TOWER_TRACE=1 ./flightsim_tests -tc="tower flights: 100 flights*"
```

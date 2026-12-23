Status: done (needs device test)
# A5b: Airports in use: arrivals, departures, the pattern, and room for the player

Phase 1.6 · Effort: high · Depends: A5a · Branch: `wp/A5b-airport-flow`

## Why

This is the heart of the phase, and the hard part the owner pointed at: traffic that lands, takes
off and flies the pattern on the real runway in use, while the player does whatever they like in the
middle of it. The runway book is also what makes a later tower possible (A9): it already knows who
is where, and sees the player as a radar would.

The first part of this work, what the player is doing and the runway book, is card
[A5a](A5a.md).

## Read

- [../TRAFFIC.md](../TRAFFIC.md) sections 2, 5, 6 and 7 (whole)
- `src/traffic/` as merged (`TrafficSystem.h`, `TrafficPath.h`, `AirportOps.h`, and from A5a
  `PlayerIntent.h`, `RunwayBook.h`)
- `src/core/NavTypes.h` `struct Runway`, `src/world/TaxiwayGeometry.h` (`LocalFrame`)
- `src/world/Weather.h` (the wind at a height) and `src/app/Simulation.cpp` (how weather gets there)
- `src/app/SpawnGate.h`, `src/app/Simulation.cpp` `init` (where the player starts, for the reset
  rule)

## Owns

New `src/traffic/AirportFlow.{h,cpp}` and `src/traffic/FlowPaths.{h,cpp}` with their tests, new
`tests/traffic/flowAcceptanceTest.cpp` and `flowChecker.h`, `tests/traffic/trafficSoakTest.cpp`, new
`assets/scenarios/traffic_flow_xtst.ini`.

**Also touches:** `src/traffic/TrafficSystem.*`, `src/app/Simulation.*` (pass the wind),
`src/app/Scenario.*` (`runway_flow`), `assets/traffic/types.ini`.

## Do

(Numbered as in the card before the split; 1 to 3 are A5a.)

4. **Arrivals** appear 8–12 NM out on a path to a straight-in final or a pattern entry (light
   aircraft, untowered), fly a 3° path, flare, land in the touchdown zone, brake to 40 kt and leave
   at the end of the roll. Until A6 they leave the runway at a right angle, stop 60 m from the edge,
   and are removed when nobody can see them (behind the player, or beyond 1.5 NM).
5. **Departures** appear at the hold short point only when unseen, or at a reset. They line up, roll
   (Vr from the profile), climb out, turn on course above 1,000 ft, and become enroute traffic or
   leave.
6. **Pattern** traffic: light aircraft doing touch and goes, 2 to 5 laps, at the pattern height and
   side from A4.
7. **Going around** and **extending** as §7. Slowing down is at most to 1.2 × Vref; if that isn't
   enough, extend or break off.
8. **How busy:** a target number of aircraft per airport from its type, runway length and tower: a
   large airport up to 5, a towered field 3, a strip with hard surface 1, half of that at night,
   multiplied for LIGHT and NORMAL. Types from what the runway accepts. Below 3 miles of visibility
   or a 1,000 ft ceiling: straight-in arrivals and departures only, no pattern.
9. **Reset:** a flight that starts at KPDX sees an airport already at work: one on final to the
   other runway, two on the ground, one climbing out. The player's own runway stays clear as §7
   says.

## Acceptance

- [ ] **The player always has room.** 300 random runs with a scripted player (straight in, pattern,
      stopping on the runway, leaving it, wrong direction, taking off without waiting): traffic
      never comes within 0.25 NM and 300 ft of the player because of its own doing, and is never on
      the runway when the player crosses the threshold with a stable approach
- [ ] Traffic keeps clear of traffic: never two on one runway unless the first is lifting off and
      more than 6,000 ft ahead; never closer than 0.5 NM and 500 ft in the air
- [ ] No go-around without a reason; with the player parked on the runway for 10 minutes, at most
      two go-arounds
- [ ] Soak: 6 simulated hours at XTST with 5 seeds; landings on the centerline within 5 m, nobody
      underground, nobody stuck for more than 10 minutes, the pool never full of parked leftovers
- [ ] With a pack (local): 30 minutes at KPDX and KOTH; list landings, takeoffs, go-arounds, the
      runway in use with three winds
- [ ] Mean tick under 40 µs on a desktop with 12 aircraft

## Device checks

- [ ] Sit at KPDX and watch for five minutes: it looks like an airport
- [ ] Fly an approach to KOTH in LIGHT and NORMAL: nobody gets in the way, and nobody disappears
      while you look
- [ ] Stop on the runway: the next arrival goes around in good time
- [ ] The fps with SHOW FPS, compared with TRAFFIC OFF

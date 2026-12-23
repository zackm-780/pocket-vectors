Status: done
# A5a: What the player is doing, and the runway book

Phase 1.6 · Effort: high · Depends: A1–A4 · Branch: `wp/A5a-runway-book`

## Why

Card A5 had two parts. The first alone came to about 1,450 lines with its tests, over the 1,200 at
which the card said to split. This is that first part: logic and tests that nothing calls yet, so the
game does not change. [A5b](A5b.md) is the traffic that uses it.

## Read

- [../TRAFFIC.md](../TRAFFIC.md) section 7

## Owns

`src/traffic/PlayerIntent.{h,cpp}`, `src/traffic/RunwayBook.{h,cpp}`,
`tests/traffic/playerIntentTest.cpp`, `tests/traffic/runwayBookTest.cpp`.

## Do

1. `FieldRunways`: the runways of one airport in a flat frame, and which of them count as one.
2. `PlayerIntent`: state and runway from `PlayerView` alone, with 3 s of persistence, by the table
   in §7. Pure.
3. `RunwayBook`: entries (aircraft or the player, runway, role, ETA or since when). Questions: may
   this one line up, take off, land, and what is its number? Commands: add, update, remove. After
   every change its own rules hold (`check()` in tests). Crossing and parallel runways as in §7. The
   player's entry comes only from `PlayerIntent`, and always wins.
4. `chooseRunway`: the runway in use, with the three rules; `finalBusy` for the 5 NM guard.

## Acceptance

- [x] `PlayerIntent` tests: every row of the table; flying across the final at 90° is not
      "arriving"; a low pass, a go-around, a landing on the wrong runway, landing opposite to the
      traffic
- [x] Book tests: gaps in time, crossing runways, parallels at 2,400 and 2,600 ft, the player
      jumping in at any moment

## Device checks

None: nothing in the game calls this yet.

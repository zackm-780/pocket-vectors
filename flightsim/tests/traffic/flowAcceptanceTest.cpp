// A5b acceptance, written from the card and TRAFFIC.md apart from the code under test: proof that the
// checker (flowChecker.h) sees what it should, the random runs with a scripted player, and the runs
// against a real data pack.
//
// Replay one player run, with a line per aircraft and second (FSIM_ACC_FROM, FSIM_ACC_TO: only those
// sim seconds):
//   FSIM_ACC_RUN=17 FSIM_ACC_TRACE=1 ./flightsim_tests -tc="traffic acceptance: player runs"
// A soak (FSIM_ACC_TRACE: which half, 0 parked, 1 out and back):
//   FSIM_LONG_TESTS=1 FSIM_ACC_SEED=2 FSIM_ACC_TRACE=0 ./flightsim_tests -tc="traffic acceptance: soak*"
//
// Any range of player runs in one process, fresh seeds included, with a line per failing run:
//   FSIM_ACC_RUNS="300-1299" ./flightsim_tests -tc="traffic acceptance: player runs"
//
// The long set (all 300 player runs, the soak's 5 seeds of 6 hours):
//   FSIM_LONG_TESTS=1 ./flightsim_tests -tc="traffic acceptance:*"
// A real pack, local only (its data directory, with nav/ and terrain/; FSIM_ACC_WIND=0..2 for one
// wind). A pack without nav/airport_ops.csv has no towers: KPDX and KOTH have one in reality, so
// also run a copy of its nav/ with that file added (DATA.md 5.11), outside git.
//   FSIM_PACK=<dir> ./flightsim_tests -tc="traffic acceptance: the real pack" -ns

#include <doctest/doctest.h>

#include <chrono>
#include <set>

#include "nav/NavDb.h"
#include "traffic/flowChecker.h"
#include "world/AirportGeometry.h"
#include "world/terrain/TerrainService.h"

using namespace fsim;
using namespace fsim::traffic;
using namespace fsim::traffic::accept;
using fsim::traffic::test::at;
using fsim::traffic::test::VectorNavDb;

namespace {

constexpr float kElevFt = 500;

// ---- the checker, proven on made-up situations --------------------------------------------------

// 09/27 through the middle, a parallel 3,500 ft south of it, and a crossing 36/18.
Airport sceneAirport() {
    Airport a;
    a.ident = "SCEN";
    a.latDeg = test::kLat0Deg;
    a.lonDeg = test::kLon0Deg;
    a.elevFt = kElevFt;
    a.type = AirportType::Large;
    addRunwayAt(a, 0, 0, 90, 10000, "09", "27");               // runways 0, 1
    addRunwayAt(a, 0, -ftToM(3500), 90, 10000, "09R", "27L");  // 2, 3
    addRunwayAt(a, 500, 0, 0, 6000, "36", "18");               // 4, 5
    return a;
}

struct Scene {
    Airport airport = sceneAirport();
    FlatTerrain terrain{static_cast<float>(ftToM(kElevFt))};
    FlowChecker checker{{&airport}, terrain};
    FieldRunways rw;
    Snapshot s;

    Scene() {
        rw.build(airport);
        player(0, -nmToM(20), 3000, 3000, 0);  // well out of the way
        checker.reset(s);
    }
    static TrafficPose pose(const FieldRunways& rw, int r, double alongM, double rightM,
                            double aboveFt, double gsKt) {
        TrafficPose p;
        const LatLon at = rw.at(r, alongM, rightM);
        p.latDeg = at.latDeg;
        p.lonDeg = at.lonDeg;
        p.altMslFt = kElevFt + aboveFt;
        p.headingTrueRad = p.trackTrueRad = static_cast<float>(rw[r].courseTrueRad);
        p.gsKt = static_cast<float>(gsKt);
        p.onGround = aboveFt <= 0.01;
        return p;
    }
    Craft& put(int slot, int r, double alongM, double rightM, double aboveFt, double gsKt = 0,
               FlowPhase phase = FlowPhase::Approach) {
        Craft& c = s.craft[static_cast<size_t>(slot)];
        c.id = static_cast<std::uint32_t>(slot + 1);
        c.flow = true;
        c.phase = phase;
        c.airport = 0;
        c.runway = r;
        c.pose = pose(rw, r, alongM, rightM, aboveFt, gsKt);
        return c;
    }
    void player(int r, double alongM, double rightM, double aboveFt, double gsKt,
                double trackOffDeg = 0) {
        FieldRunways f;
        f.build(airport);
        const TrafficPose p = pose(f, r, alongM, rightM, aboveFt, gsKt);
        s.player = {};
        s.player.latDeg = p.latDeg;
        s.player.lonDeg = p.lonDeg;
        s.player.altMslFt = p.altMslFt;
        s.player.altAglFt = static_cast<float>(aboveFt);
        s.player.gsKt = p.gsKt;
        s.player.trackTrueRad = s.player.headingTrueRad =
            static_cast<float>(wrap2Pi(f[r].courseTrueRad + degToRad(trackOffDeg)));
        s.player.onGround = p.onGround;
        s.player.wingspanM = 11;
        if (s.simTimeS == 0) checker.reset(s);  // where the flight begins, not a jump
    }
    void step(int times = 1) {
        for (int i = 0; i < times; ++i) {
            s.simTimeS += kTrafficTickS;
            checker.step(s);
        }
    }
    unsigned count(Rule r) const { return checker.finding(r).episodes; }
};

constexpr double kFt = 0.3048;

}  // namespace

TEST_CASE("traffic acceptance: the checker sees traffic too close to the player") {
    struct Case {
        double sideNm, upFt;
        unsigned found;
    };
    for (const Case c : {Case{0.24, 290, 1}, Case{0.26, 0, 0}, Case{0.2, 310, 0}}) {
        CAPTURE(c.sideNm);
        CAPTURE(c.upFt);
        Scene k;
        k.player(0, -5000, 0, 1000, 0);
        k.put(0, 0, -5000, nmToM(c.sideNm), 1000 + c.upFt);
        k.step(3);
        CHECK(k.count(Rule::TooClose) == c.found);
    }
    {  // on the ground off every runway it is not "on a runway or airborne"
        Scene k;
        k.player(0, 1000, 200, 0, 0);
        k.put(0, 0, 1000, 120, 0);
        k.step(3);
        CHECK(k.count(Rule::TooClose) == 0);
    }
    {  // the player turns into one: by where it was going 20 s before, they would not have met
        Scene k;
        for (int i = 0; i <= 250; ++i) {
            k.player(0, -5000, 0, 1000, 100, -90);  // flying off to the left
            k.step();
        }
        k.player(0, -5000, nmToM(1), 1000, 100);
        k.put(0, 0, -5000, nmToM(1.1), 1000);
        k.step(3);
        CHECK(k.count(Rule::TooClose) == 0);
        CHECK(k.checker.stats().passedInto == 1);
    }
    {  // beside the runway, traffic on it: counted apart
        Scene k;
        k.player(0, 1000, 150, 0, 0);
        k.put(0, 0, 1000, 0, 0, 40, FlowPhase::Landing);
        k.step(3);
        CHECK(k.count(Rule::TooClose) == 0);
        CHECK(k.checker.stats().besideRunway.episodes == 1);
        CHECK(k.checker.stats().besideRunway.worstText.find("NM") != std::string::npos);
    }
    {  // on the runway it counts
        Scene k;
        k.player(0, 1000, 0, 0, 0);
        k.put(0, 0, 700, 0, 0, 40, FlowPhase::Landing);
        k.step(3);
        CHECK(k.count(Rule::TooClose) == 1);
    }
}

TEST_CASE("traffic acceptance: the checker sees two on one runway") {
    {
        Scene k;
        k.put(0, 0, 100, 0, 0);
        k.put(1, 0, 2000, 0, 0);
        k.step(3);
        CHECK(k.count(Rule::TwoOnRunway) == 1);
    }
    {  // on independent parallels
        Scene k;
        k.put(0, 0, 1500, 0, 0);
        k.put(1, 2, 1500, 0, 0);
        k.step(3);
        CHECK(k.count(Rule::TwoOnRunway) == 0);
    }
    {  // the crossing one counts as the same
        Scene k;
        k.put(0, 0, 100, 0, 0);
        k.put(1, 4, 300, 0, 0);
        k.step(3);
        CHECK(k.count(Rule::TwoOnRunway) == 1);
    }
    for (const double aheadFt : {6100.0, 5900.0}) {
        CAPTURE(aheadFt);
        Scene k;
        const double x = 100 + aheadFt * kFt;
        k.put(0, 0, x, 0, 0, 70, FlowPhase::Rolling);
        k.step();
        k.put(0, 0, x, 0, 10, 70, FlowPhase::Outbound).pose.vsFpm = 500;  // lifted off
        k.put(1, 0, 100, 0, 0, 0, FlowPhase::LiningUp);
        k.step(3);
        CHECK(k.count(Rule::TwoOnRunway) == (aheadFt > 6000 ? 0u : 1u));
    }
    {  // about to touch down on somebody
        Scene k;
        k.put(0, 0, 100, 0, 40, 60).pose.vsFpm = -300;
        k.put(1, 0, 1500, 0, 0);
        k.step(3);
        CHECK(k.count(Rule::TwoOnRunway) == 1);
    }
    {  // back on final after its takeoff it is not on the runway it left
        Scene k;
        k.put(0, 0, 100, 0, 0, 70, FlowPhase::Rolling);
        k.step();
        k.put(0, 0, 200, 0, 10, 70).pose.vsFpm = 500;
        k.step();
        k.put(0, 0, -2000, 0, 400, 70).pose.vsFpm = -500;
        k.put(1, 0, 1500, 0, 0);
        k.step(3);
        CHECK(k.count(Rule::TwoOnRunway) == 0);
    }
    {  // going around over somebody is not on the runway
        Scene k;
        k.put(0, 0, 100, 0, 200, 60).pose.vsFpm = 600;
        k.put(1, 0, 1500, 0, 0);
        k.step(3);
        CHECK(k.count(Rule::TwoOnRunway) == 0);
    }
}

TEST_CASE("traffic acceptance: the checker sees traffic too close to traffic") {
    struct Case {
        double sideNm, upFt;
        unsigned found;
    };
    for (const Case c : {Case{0.49, 490, 1}, Case{0.51, 0, 0}, Case{0.2, 510, 0}}) {
        Scene k;
        k.put(0, 0, -6000, 0, 1500);
        k.put(1, 0, -6000, nmToM(c.sideNm), 1500 + c.upFt);
        k.step(3);
        CHECK(k.count(Rule::Separation) == c.found);
    }
    {  // one of them on the ground
        Scene k;
        k.put(0, 0, 500, 0, 0);
        k.put(1, 0, 500, 100, 200);
        k.step(3);
        CHECK(k.count(Rule::Separation) == 0);
    }
    {  // neither of them the flow's
        Scene k;
        k.put(0, 0, -6000, 0, 1500).flow = false;
        k.put(1, 0, -6000, 100, 1500).flow = false;
        k.step(3);
        CHECK(k.count(Rule::Separation) == 0);
    }
}

TEST_CASE("traffic acceptance: the checker sees traffic underground") {
    struct Case {
        double aboveFt;
        bool onGround;
        unsigned found;
    };
    for (const Case c :
         {Case{-4, true, 1}, Case{-2, true, 0}, Case{-1, false, 1}, Case{1, false, 0}}) {
        CAPTURE(c.aboveFt);
        Scene k;
        k.put(0, 0, -3000, 0, c.aboveFt).pose.onGround = c.onGround;
        k.step(3);
        CHECK(k.count(Rule::Underground) == c.found);
    }
}

TEST_CASE("traffic acceptance: the checker sees a bad touchdown") {
    struct Case {
        double alongM, rightM;
        unsigned found;
    };
    for (const Case c : {Case{500, 4, 0}, Case{500, 6, 1}, Case{910, 0, 0}, Case{930, 0, 1},
                         Case{-20, 0, 1}, Case{500, -6, 1}}) {
        CAPTURE(c.alongM);
        CAPTURE(c.rightM);
        Scene k;
        k.put(0, 0, c.alongM, c.rightM, 2, 60, FlowPhase::Landing);
        k.step();
        k.put(0, 0, c.alongM, c.rightM, 0, 60, FlowPhase::Landing);
        k.step();
        CHECK(k.count(Rule::Touchdown) == c.found);
        CHECK(k.checker.stats().touchdowns == 1);
    }
}

TEST_CASE("traffic acceptance: the checker sees traffic stuck and leftovers") {
    for (const double seconds : {590.0, 620.0}) {
        CAPTURE(seconds);
        Scene k;
        k.put(0, 0, -3000, 0, 500);
        k.step(static_cast<int>(seconds / kTrafficTickS));
        CHECK(k.count(Rule::Stuck) == (seconds > 600 ? 1u : 0u));
    }
    {  // stopped where the player, looking that way, can see it
        Scene k;
        k.player(0, -500, 0, 0, 0);
        k.put(0, 0, 500, 120, 0, 0, FlowPhase::Stopped);
        k.step(6200);
        CHECK(k.count(Rule::Stuck) == 0);
    }
    {  // stopped out of sight
        Scene k;
        k.put(0, 0, 500, 120, 0, 0, FlowPhase::Stopped);
        k.step(6200);
        CHECK(k.count(Rule::Stuck) == 1);
    }
    {  // holding short with nothing in the way
        Scene k;
        k.put(0, 0, 30, 90, 0, 0, FlowPhase::HoldShort);
        k.step(6200);
        CHECK(k.count(Rule::Stuck) == 1);
    }
    {  // holding short of an occupied runway
        Scene k;
        k.put(0, 0, 30, 90, 0, 0, FlowPhase::HoldShort);
        k.put(1, 0, 1500, 0, 0, 0, FlowPhase::Vacating);
        k.step(6200);
        CHECK(k.checker.stats().longestHoldShortS == 0);
    }
    struct Case {
        int old, fresh;  // stopped for seconds, and only just
        double seconds;
        unsigned found;
    };
    for (const Case c : {Case{4, 0, 10, 0}, Case{5, 0, 10, 1}, Case{3, 0, 170, 0},
                         Case{3, 0, 190, 1}, Case{2, 0, 190, 0}, Case{2, 2, 190, 0}}) {
        CAPTURE(c.old);
        CAPTURE(c.fresh);
        CAPTURE(c.seconds);
        Scene k;
        for (int i = 0; i < c.old; ++i) k.put(i, 0, 500 + 200 * i, 120, 0, 0, FlowPhase::Stopped);
        k.step(static_cast<int>(c.seconds / kTrafficTickS));
        for (int i = c.old; i < c.old + c.fresh; ++i)
            k.put(i, 0, 500 + 200 * i, 120, 0, 0, FlowPhase::Stopped);
        k.step(3);
        CHECK(k.count(Rule::Leftovers) == c.found);
    }
}

TEST_CASE("traffic acceptance: the checker counts apart a runway entered late") {
    struct Case {
        double upFt;  // of the aircraft when the player comes onto the runway, 0: rolling on it
        double closeAfterS;
        bool createdAfter;
        unsigned late, failed;
    };
    for (const Case c :
         {Case{290, 30, false, 1, 0}, Case{310, 30, false, 0, 1}, Case{0, 30, false, 1, 0},
          Case{290, 59, false, 1, 0}, Case{290, 61, false, 0, 1}, Case{290, 30, true, 0, 1},
          Case{310, 10, false, 0, 1}}) {
        CAPTURE(c.upFt);
        CAPTURE(c.closeAfterS);
        CAPTURE(c.createdAfter);
        const bool rolling = c.upFt == 0;
        const FlowPhase phase = rolling ? FlowPhase::Rolling : FlowPhase::Approach;
        Scene k;
        k.player(0, 500, 80, 0, 0);
        if (!c.createdAfter) k.put(0, 0, rolling ? 2500 : -1500, 0, c.upFt, 0, phase);
        k.step(3);
        k.player(0, 500, 0, 0, 0);
        k.step(static_cast<int>(std::lround(c.closeAfterS / kTrafficTickS)));  // the first is t0
        k.put(0, 0, 700, 0, rolling ? 0 : 100, 0, phase);
        k.step();
        CHECK(k.checker.stats().enteredLate.episodes == c.late);
        CHECK(k.count(Rule::TooClose) == c.failed);
    }
}

TEST_CASE("traffic acceptance: the checker sees traffic taxiing back wrongly") {
    struct Pass {
        double fromM, playerRightM, playerKt;
        unsigned found;
    };
    // Along the runway at 80 m from its centerline, past a player further out.
    for (const Pass c : {Pass{-200, 150, 0, 1}, Pass{-200, 190, 0, 0}, Pass{-200, 150, 5, 0},
                         Pass{0, 150, 0, 0}}) {
        CAPTURE(c.fromM);
        CAPTURE(c.playerRightM);
        CAPTURE(c.playerKt);
        Scene k;
        k.player(0, 500, c.playerRightM, 0, c.playerKt);
        for (int i = 0; i <= 400; ++i) {
            k.put(0, 0, 500 + c.fromM + 0.5 * i, 80, 0, 10, FlowPhase::TaxiingBack);
            k.step();
        }
        CHECK(k.count(Rule::TaxiBack) == c.found);
    }
    {  // across its pavement
        Scene k;
        k.put(0, 0, 500, 0, 0, 10, FlowPhase::TaxiingBack);
        k.step(3);
        CHECK(k.count(Rule::TaxiBack) == 1);
    }
    struct End {
        double alongM, offM;
        FlowPhase phase;
        unsigned found;
    };
    for (const End c :
         {End{20, 60, FlowPhase::HoldShort, 0}, End{20, 60, FlowPhase::LiningUp, 0},
          End{1500, 60, FlowPhase::HoldShort, 1}, End{20, 200, FlowPhase::HoldShort, 1},
          End{20, 60, FlowPhase::Stopped, 1}}) {
        CAPTURE(c.alongM);
        CAPTURE(c.offM);
        CAPTURE(static_cast<int>(c.phase));
        Scene k;
        const double rightM = k.rw[0].halfWidthM + c.offM;
        k.put(0, 0, c.alongM, rightM, 0, 0, FlowPhase::TaxiingBack);
        k.step(3);
        k.put(0, 0, c.alongM, rightM, 0, 0, c.phase);
        k.step(3);
        CHECK(k.count(Rule::TaxiBack) == c.found);
    }
}

TEST_CASE("traffic acceptance: the checker sees an approach broken off without a true reason") {
    struct Case {
        BookReason why;
        bool playerThere;
        unsigned found;
    };
    for (const Case c :
         {Case{BookReason::PlayerOnRunway, true, 0}, Case{BookReason::PlayerOnRunway, false, 1},
          Case{BookReason::None, true, 1}}) {
        CAPTURE(static_cast<int>(c.why));
        CAPTURE(c.playerThere);
        Scene k;
        if (c.playerThere) k.player(0, 500, 0, 0, 0);
        k.put(0, 0, -5000, 0, 800, 70);
        k.step(3);
        k.s.craft[0].phase = FlowPhase::Outbound;
        ++k.s.brokenOff[static_cast<size_t>(c.why)];
        k.step();
        CHECK(k.count(Rule::BrokeOffReason) == c.found);
    }
}

TEST_CASE("traffic acceptance: the checker sees whether the player was near (PlayerNear)") {
    // The aircraft at rest 5 NM out at 2,000 ft; the player beside its path, or flying at it.
    struct Case {
        double sideNm, upFt, closingKt;
        bool onGround;
        unsigned found;  // 1: the reason is not true
    };
    for (const Case c :
         {Case{0.9, 900, 0, false, 0}, Case{1.1, 0, 0, false, 1}, Case{0.9, 1100, 0, false, 1},
          Case{3, 600, 160, false, 0}, Case{3, 600, 130, false, 1}, Case{3, 800, 160, false, 1}}) {
        CAPTURE(c.sideNm);
        CAPTURE(c.upFt);
        CAPTURE(c.closingKt);
        Scene k;
        k.put(0, 0, -nmToM(5), 0, 2000);
        // South of it, tracking north.
        k.player(0, -nmToM(5), nmToM(c.sideNm), 2000 + c.upFt, c.closingKt, -90);
        k.step(3);
        k.s.craft[0].phase = FlowPhase::Outbound;
        ++k.s.brokenOff[static_cast<size_t>(BookReason::PlayerNear)];
        k.step();
        CHECK(k.count(Rule::BrokeOffReason) == c.found);
    }
    for (const bool onRunway : {true, false}) {  // a player on the ground counts on a runway only
        CAPTURE(onRunway);
        Scene k;
        k.put(0, 0, -1000, 0, 500);
        k.player(0, 100, onRunway ? 0 : 200, 0, 0);
        k.step(3);
        k.s.craft[0].phase = FlowPhase::Outbound;
        ++k.s.brokenOff[static_cast<size_t>(BookReason::PlayerNear)];
        k.step();
        CHECK(k.count(Rule::BrokeOffReason) == (onRunway ? 0u : 1u));
    }
    for (const double agoS : {179.0, 181.0}) {  // and how long ago
        CAPTURE(agoS);
        Scene k;
        k.put(0, 0, -nmToM(5), 0, 2000);
        k.player(0, -nmToM(5), nmToM(0.9), 2000, 0);
        k.step(3);
        k.player(0, -nmToM(5), nmToM(8), 2000, 0);
        k.step(static_cast<int>(std::lround(agoS / kTrafficTickS)) - 1);
        k.s.craft[0].phase = FlowPhase::Outbound;
        ++k.s.brokenOff[static_cast<size_t>(BookReason::PlayerNear)];
        k.step();
        CHECK(k.count(Rule::BrokeOffReason) == (agoS < 180 ? 0u : 1u));
    }
    struct Final {
        double outM;  // the aircraft, on final at 81 kt
        float finalGsKt;
        unsigned found;
    };
    // The player is 18 km out on the other end's final at 93 kt, 376 s from its threshold.
    for (const Final c : {Final{8000, 42, 0}, Final{8000, 0, 1}, Final{2000, 42, 1}}) {
        CAPTURE(c.outM);
        CAPTURE(c.finalGsKt);
        Scene k;
        k.player(1, -18000, 0, 3000, 93);
        k.put(0, 0, -c.outM, 0, 800, 81).finalGsKt = c.finalGsKt;
        k.step(3);
        k.s.craft[0].phase = FlowPhase::Outbound;
        ++k.s.brokenOff[static_cast<size_t>(BookReason::PlayerArriving)];
        k.step();
        CHECK(k.count(Rule::BrokeOffReason) == c.found);
    }
    {  // one leaves after its go-around, another breaks off a second later: the count is its own
        Scene k;
        k.player(0, 500, 0, 0, 0);
        k.put(0, 0, -5000, 0, 800, 70);
        k.put(1, 0, -9000, 0, 1500, 70);
        k.step(3);
        ++k.s.goArounds[static_cast<size_t>(BookReason::PlayerOnRunway)];
        k.s.craft[0].goArounds = 1;
        k.step();
        k.s.craft[0].phase = FlowPhase::Outbound;
        k.step(10);
        ++k.s.brokenOff[static_cast<size_t>(BookReason::PlayerOnRunway)];
        k.step(3);
        k.s.craft[1].phase = FlowPhase::Outbound;
        k.step(30);
        CHECK(k.count(Rule::BrokeOffReason) == 0);
        CHECK(k.count(Rule::GoAroundReason) == 0);
    }
    {  // leaving an approach with nothing counted
        Scene k;
        k.put(0, 0, -5000, 0, 800);
        k.step(3);
        k.s.craft[0].phase = FlowPhase::Outbound;
        k.step(25);
        CHECK(k.count(Rule::BrokeOffReason) == 1);
    }
    for (const bool there : {true, false}) {  // counted two ticks before it turns away
        CAPTURE(there);
        Scene k;
        if (there) k.player(0, 500, 0, 0, 0);
        k.put(0, 0, -5000, 0, 800, 70);
        k.step(3);
        ++k.s.brokenOff[static_cast<size_t>(BookReason::PlayerOnRunway)];
        k.step(2);
        k.s.craft[0].phase = FlowPhase::Outbound;
        k.step(30);
        CHECK(k.count(Rule::BrokeOffReason) == (there ? 0u : 1u));
    }
}

TEST_CASE("traffic acceptance: the checker sees traffic pop up, vanish and jump") {
    struct Case {
        double aheadNm, aboveFt;
        unsigned found;
    };
    // The player looks along 09 from 3,000 m before its threshold.
    for (const Case c : {Case{1, 1000, 1}, Case{-1, 1000, 0}, Case{14, 1000, 0}, Case{1.4, 0, 1},
                         Case{1.6, 0, 0}}) {
        CAPTURE(c.aheadNm);
        CAPTURE(c.aboveFt);
        Scene k;
        k.player(0, -3000, 0, c.aboveFt, 0);
        k.step();
        k.put(0, 0, -3000 + nmToM(c.aheadNm), 0, c.aboveFt);
        k.step();
        CHECK(k.count(Rule::SeenPopping) == c.found);  // appearing
        k.s.craft[0] = {};
        k.step();
        CHECK(k.count(Rule::SeenPopping) == 2 * c.found);  // and vanishing
    }
    const double tickM = ktToMps(100) * kTrafficTickS;
    for (const double times : {1.4, 1.7}) {
        Scene k;
        k.put(0, 0, -3000, 0, 500, 100);
        k.step();
        k.put(0, 0, -3000 + times * tickM + (times > 1.5 ? 0.6 : 0), 0, 500, 100);
        k.step();
        CHECK(k.count(Rule::Jump) == (times > 1.5 ? 1u : 0u));
    }
    for (const double deg : {9.0, 11.0}) {
        Scene k;
        k.put(0, 0, -3000, 0, 500, 100);
        k.step();
        k.put(0, 0, -3000, 0, 500, 100).pose.headingTrueRad += static_cast<float>(degToRad(deg));
        k.step();
        CHECK(k.count(Rule::Jump) == (deg > 10 ? 1u : 0u));
    }
    for (const double ft : {9.0, 11.0}) {
        Scene k;
        k.put(0, 0, -3000, 0, 500, 100);
        k.step();
        k.put(0, 0, -3000, 0, 500 + ft, 100);
        k.step();
        CHECK(k.count(Rule::Jump) == (ft > 10 ? 1u : 0u));
    }
}

TEST_CASE("traffic acceptance: the checker sees the player's runway taken") {
    struct Case {
        double onItS;
        int runway;
        bool before;  // the aircraft was there first
        unsigned found;
    };
    for (const Case c : {Case{31, 0, false, 1}, Case{20, 0, false, 0}, Case{31, 2, false, 0},
                         Case{31, 0, true, 0}, Case{31, 4, false, 1}}) {
        CAPTURE(c.onItS);
        CAPTURE(c.runway);
        Scene k;
        if (c.before) k.put(0, c.runway, 300, 0, 0);
        k.player(0, 2500, 0, 0, 0);
        k.step(static_cast<int>(c.onItS / kTrafficTickS) + 1);
        k.put(0, c.runway, 300, 0, 0, 0, FlowPhase::LiningUp);
        k.step(3);
        CHECK(k.count(Rule::RunwayTaken) == c.found);
    }
}

TEST_CASE("traffic acceptance: the checker sees a runway not clear at the threshold") {
    struct Case {
        double fromS, rightM;
        bool occupied;
        unsigned crossings, found;
    };
    for (const Case c : {Case{70, 0, true, 1, 1}, Case{70, 0, false, 1, 0}, Case{50, 0, true, 0, 0},
                         Case{70, 80, true, 0, 0}}) {
        CAPTURE(c.fromS);
        CAPTURE(c.rightM);
        Scene k;
        if (c.occupied) k.put(0, 0, 1500, 0, 0);
        const double mps = ktToMps(90);
        for (double t = -c.fromS; t < 2; t += kTrafficTickS) {
            const double x = mps * t;
            k.player(0, x, c.rightM, mToFt(std::max(0.0, kAimM - x) * std::tan(degToRad(3))), 90);
            k.step();
        }
        CHECK(k.checker.stats().stableCrossings == c.crossings);
        CHECK(k.count(Rule::AtThreshold) == c.found);
    }
}

TEST_CASE("traffic acceptance: the checker sees a go-around without a true reason") {
    struct Case {
        BookReason why;
        int playerOn;  // runway, -1: far away
        int otherOn;   // runway of another aircraft on the ground, -1: none
        unsigned found;
    };
    for (const Case c :
         {Case{BookReason::PlayerOnRunway, 0, -1, 0}, Case{BookReason::PlayerOnRunway, -1, -1, 1},
          Case{BookReason::PlayerOnRunway, 2, -1, 1}, Case{BookReason::Occupied, -1, 0, 0},
          Case{BookReason::Occupied, -1, 2, 1}, Case{BookReason::Gap, -1, 0, 1},
          Case{BookReason::None, -1, 0, 1}, Case{BookReason::PlayerWaiting, -1, -1, 1}}) {
        CAPTURE(static_cast<int>(c.why));
        CAPTURE(c.playerOn);
        CAPTURE(c.otherOn);
        Scene k;
        if (c.playerOn >= 0) k.player(c.playerOn, 1000, 0, 0, 0);
        if (c.otherOn >= 0) k.put(1, c.otherOn, 1000, 0, 0, 0, FlowPhase::Vacating);
        k.put(0, 0, -1500, 0, 300, 70);
        k.step(50);
        k.s.craft[0].goArounds = 1;
        ++k.s.goArounds[static_cast<size_t>(c.why)];
        k.step();
        CHECK(k.count(Rule::GoAroundReason) == c.found);
    }
    for (const bool counted : {false, true}) {
        Scene k;
        double up = 300;
        for (int i = 0; i < 450; ++i) {
            up += i < 50 ? -1.0 : 1.0;
            Craft& a = k.put(0, 0, -1500 + 3.0 * i, 0, up, 60);
            a.pose.vsFpm = i < 50 ? -600.0f : 600.0f;
            if (counted && i == 50) {
                a.goArounds = 1;
                ++k.s.goArounds[static_cast<size_t>(BookReason::Occupied)];
            } else if (counted && i > 50) {
                a.goArounds = 1;
            }
            k.step();
        }
        CHECK(k.count(Rule::SilentGoAround) == (counted ? 0u : 1u));
    }
}

// ---- the scripted player ------------------------------------------------------------------------

namespace {

constexpr double kTurnDegPerS = 3;

// A point with a track, a speed and a height, that does one step after another.
class Script {
public:
    enum class Do { Goto, Land, LowPass, GoAroundAt, Roll, Wait, TurnOff, Enter, Takeoff };
    struct Step {
        Do what = Do::Wait;
        int runway = 0;
        LatLon to{};
        double upFt = 0;   // Goto: height; LowPass, GoAroundAt: that height
        double value = 0;  // Wait: seconds; TurnOff: side; Roll: speed
        double offM = 0;   // TurnOff: from the runway's edge
    };

    PlayerView view;
    double speedKt = 90;

    void start(const Airport& airport) {
        rw_.build(airport);
        view.wingspanM = 11;
    }
    const FieldRunways& runways() const { return rw_; }
    void add(const Step& s) { steps_.push_back(s); }
    bool done() const { return at_ >= steps_.size(); }
    Do doing() const { return done() ? Do::Wait : steps_[at_].what; }

    void place(int r, double alongM, double rightM, double upFt, double gsKt, double offDeg = 0) {
        const LatLon p = rw_.at(r, alongM, rightM);
        view.latDeg = p.latDeg;
        view.lonDeg = p.lonDeg;
        view.altMslFt = rw_[r].thrElevFt + upFt;
        view.altAglFt = static_cast<float>(upFt);
        view.gsKt = static_cast<float>(gsKt);
        view.onGround = upFt <= 0;
        view.trackTrueRad = view.headingTrueRad =
            static_cast<float>(wrap2Pi(rw_[r].courseTrueRad + degToRad(offDeg)));
    }

    void step(double dtS = kTrafficTickS) {
        const double upWas = up();
        if (done())
            idle(dtS);
        else
            run(steps_[at_], dtS);
        if (view.gsKt > 0)
            destinationPoint(view.latDeg, view.lonDeg, view.trackTrueRad, ktToMps(view.gsKt) * dtS,
                             view.latDeg, view.lonDeg);
        view.headingTrueRad = view.trackTrueRad;
        view.vsFpm = view.onGround ? 0.0f : static_cast<float>((up() - upWas) / dtS * 60);
        view.altAglFt = static_cast<float>(up());
    }

private:
    double up() const { return view.altMslFt - rw_[0].thrElevFt; }
    void setUp(double ft) { view.altMslFt = rw_[0].thrElevFt + ft; }
    void steer(double trackRad, double dtS) {
        const double most = degToRad(kTurnDegPerS) * dtS;
        view.trackTrueRad = static_cast<float>(wrap2Pi(
            view.trackTrueRad + std::clamp(wrapPi(trackRad - view.trackTrueRad), -most, most)));
    }
    void speed(double kt, double ktPerS, double dtS) {
        const double d = std::clamp(kt - view.gsKt, -ktPerS * dtS, ktPerS * dtS);
        view.gsKt = static_cast<float>(view.gsKt + d);
    }
    void climbTo(double ft, double fpm, double dtS) {
        setUp(up() + std::clamp(ft - up(), -fpm / 60 * dtS, fpm / 60 * dtS));
    }
    // Along the runway's line, from wherever it is.
    void follow(const Step& s, double lookM, double dtS) {
        const RunwayPos p = rw_.position(s.runway, view.latDeg, view.lonDeg);
        steer(rw_[s.runway].courseTrueRad - std::atan2(p.rightM, lookM), dtS);
    }
    void idle(double dtS) {
        if (view.onGround) speed(0, 4, dtS);
    }
    void run(const Step& s, double dtS) {
        const RunwayEnd& e = rw_[s.runway];
        const RunwayPos p = rw_.position(s.runway, view.latDeg, view.lonDeg);
        switch (s.what) {
        case Do::Goto: {
            const double farM =
                greatCircleDistM(view.latDeg, view.lonDeg, s.to.latDeg, s.to.lonDeg);
            const double to =
                initialBearingTrueRad(view.latDeg, view.lonDeg, s.to.latDeg, s.to.lonDeg);
            const double turnM = ktToMps(std::max(30.0f, view.gsKt)) / degToRad(kTurnDegPerS);
            steer(to, dtS);
            speed(speedKt, 2, dtS);
            climbTo(s.upFt, 800, dtS);
            if (farM < std::max(250.0, 0.5 * turnM) ||
                (farM < 2 * turnM + 500 && std::fabs(wrapPi(to - view.trackTrueRad)) > kPi / 2))
                ++at_;
            break;
        }
        case Do::Land:
        case Do::LowPass:
        case Do::GoAroundAt: {
            follow(s, std::max(500.0, ktToMps(view.gsKt) * 9), dtS);
            speed(speedKt, 2, dtS);
            const double pathFt = mToFt(std::max(0.0, kAimM - p.alongM) * std::tan(degToRad(3)));
            if (s.what == Do::LowPass) {
                climbTo(std::min(up(), std::max(pathFt, s.upFt)), 1500, dtS);
                if (p.alongM >= e.endM) ++at_;
            } else if (s.what == Do::GoAroundAt && up() <= s.upFt) {
                ++at_;
            } else if (up() <= 30) {
                setUp(up() - 200.0 / 60 * dtS);  // the flare
                if (up() <= 0) {
                    setUp(0);
                    view.onGround = true;
                    ++at_;
                }
            } else {
                climbTo(std::min(up(), std::max(pathFt, 29.0)), 1800, dtS);
            }
            break;
        }
        case Do::Roll: {
            follow(s, 150, dtS);
            speed(s.value, p.alongM > e.endM - 300 ? 12.0 : 3.5, dtS);
            if (view.gsKt <= s.value + 0.01) ++at_;
            break;
        }
        case Do::Wait:
            idle(dtS);
            waitedS_ += dtS;
            if (waitedS_ >= s.value) {
                waitedS_ = 0;
                ++at_;
            }
            break;
        case Do::TurnOff:
            speed(8, 2, dtS);
            steer(e.courseTrueRad + s.value * kPi / 2, dtS);
            if (std::fabs(p.rightM) >= e.halfWidthM + s.offM) ++at_;
            break;
        case Do::Enter: {
            speed(8, 2, dtS);
            const double side = p.rightM > 0 ? 1 : -1;
            if (std::fabs(p.rightM) > 82)
                steer(e.courseTrueRad - side * kPi / 2, dtS);
            else
                follow(s, 60, dtS);
            if (std::fabs(p.rightM) < 4 &&
                std::fabs(wrapPi(view.trackTrueRad - e.courseTrueRad)) < degToRad(5))
                ++at_;
            break;
        }
        case Do::Takeoff: {
            const double vrKt = std::clamp(0.8 * speedKt, 55.0, 75.0);
            if (view.onGround) {
                follow(s, 150, dtS);
                speed(std::max(speedKt, vrKt), 4, dtS);
                if (view.gsKt >= vrKt - 0.01) {
                    view.onGround = false;
                    setUp(0.5);
                }
            } else {
                follow(s, 500, dtS);
                speed(speedKt, 2, dtS);
                setUp(up() + 700.0 / 60 * dtS);
                if (up() >= 400 && p.alongM > 0.6 * e.endM) ++at_;
            }
            break;
        }
        }
    }

    FieldRunways rw_;
    std::vector<Step> steps_;
    size_t at_ = 0;
    double waitedS_ = 0;
};

// ---- the made-up fields -------------------------------------------------------------------------

enum class FieldKind { Parallels, Crossing, Strip };
constexpr const char* kFieldNames[] = {"parallels", "crossing", "one strip"};

VectorNavDb fieldDb(FieldKind kind, double stripHdgDeg) {
    VectorNavDb db;
    db.add("TEST", at(0, 0));
    Airport& a = db.airports.back();
    a.elevFt = kElevFt;
    switch (kind) {
    case FieldKind::Parallels:
        a.type = AirportType::Large;
        a.ops.towerCall = "TEST";
        a.ops.towerHours = "24";
        // 3,500 ft apart: independent.
        addRunwayAt(a, ftToM(1750) * std::sin(degToRad(10)), ftToM(1750) * std::cos(degToRad(10)),
                    100, 10000, "10L", "28R");
        addRunwayAt(a, -ftToM(1750) * std::sin(degToRad(10)), -ftToM(1750) * std::cos(degToRad(10)),
                    100, 8000, "10R", "28L");
        break;
    case FieldKind::Crossing:
        a.type = AirportType::Medium;
        a.ops.towerCall = "TEST";
        a.ops.towerHours = "24";
        addRunwayAt(a, 0, 0, 40, 7000, "04", "22");
        addRunwayAt(a, 250, -150, 130, 5000, "13", "31");
        break;
    case FieldKind::Strip:
        a.type = AirportType::Small;
        addRunwayAt(a, 0, 0, stripHdgDeg, 3500, "01", "19");
        break;
    }
    // Somewhere for enroute traffic to come from.
    const double out[4][2] = {{55, 12}, {-48, -20}, {8, 62}, {-15, -58}};
    for (int i = 0; i < 4; ++i) {
        db.add("FAR" + std::to_string(i), at(out[i][0], out[i][1]));
        db.airports.back().elevFt = kElevFt;
        test::addRunway(db.airports.back(), 30.0 * i, 7000, true);
    }
    return db;
}

// The landing direction with the most headwind, of the longest when the wind is calm.
int intoWind(const FieldRunways& rw, const TrafficWind& wind) {
    int best = 0;
    double bestKt = -1e9;
    for (int r = 0; r < rw.count(); ++r) {
        const double kt = wind.kt * std::cos(degToRad(wind.fromTrueDeg) - rw[r].courseTrueRad) +
                          rw[r].lengthFt * 1e-6;
        if (kt > bestKt) {
            best = r;
            bestKt = kt;
        }
    }
    return best;
}

// ---- the random runs ----------------------------------------------------------------------------

enum class Kind {
    StraightIn,
    Pattern,
    StopOnRunway,
    StopAndLeave,
    WrongWay,
    TakeoffNow,
    LowPass,
    Cross,
    GoAround,
    Count
};
constexpr const char* kKindNames[] = {"straight in",    "pattern",   "stop on the runway",
                                      "stop and leave", "wrong way", "takeoff at once",
                                      "low pass",       "crossing",  "go around at 200 ft"};

struct Run {
    int number = 0;
    Kind kind = Kind::StraightIn;
    FieldKind field = FieldKind::Parallels;
    TrafficDensity density = TrafficDensity::Normal;
    TrafficWind wind;
    double speedKt = 90, durationS = 900, stripHdgDeg = 0;
    std::uint32_t seed = 1;

    explicit Run(int n) : number(n) {
        TrafficRng rng(1000 + 7919ull * static_cast<unsigned>(n));
        rng.next();
        kind = static_cast<Kind>(n % static_cast<int>(Kind::Count));
        field = static_cast<FieldKind>(n / static_cast<int>(Kind::Count) % 3);
        density = rng.uniform() < 0.75 ? TrafficDensity::Normal : TrafficDensity::Light;
        wind.fromTrueDeg = static_cast<float>(rng.uniform(0, 360));
        wind.kt = static_cast<float>(rng.uniform(0, 25));
        speedKt = rng.uniform(60, field == FieldKind::Strip ? 90 : 140);
        durationS = rng.uniform(600, 1200);
        stripHdgDeg = rng.uniform(0, 180);
        seed = static_cast<std::uint32_t>(n + 1);
    }
    std::string name() const {
        char text[200];
        std::snprintf(text, sizeof text, "run %d (%s, %s, %s, wind %03.0f/%.0f, %.0f kt, seed %u)",
                      number, kKindNames[static_cast<int>(kind)],
                      kFieldNames[static_cast<int>(field)], trafficDensityName(density),
                      static_cast<double>(wind.fromTrueDeg), static_cast<double>(wind.kt), speedKt,
                      seed);
        return text;
    }
};

void script(Script& p, const Run& run, TrafficRng& rng) {
    using Do = Script::Do;
    const FieldRunways& rw = p.runways();
    int r = intoWind(rw, run.wind);
    // Sometimes the parallel, the crossing one or whatever: players choose.
    if (rng.uniform() < 0.2) r = rng.index(rw.count());
    if (run.kind == Kind::WrongWay) r = rw[intoWind(rw, run.wind)].opposite;
    const RunwayEnd& e = rw[r];
    const double v = run.speedKt;
    p.speedKt = v;
    const double turnM = ktToMps(v) / degToRad(kTurnDegPerS);
    const double side = rng.uniform() < 0.5 ? -1 : 1;
    const double wideM = std::max(nmToM(1.0), 2.3 * turnM);
    const double finalM = std::max(nmToM(2), ktToMps(v) * 95);

    const auto go = [&](double alongM, double rightM, double upFt) {
        p.add({Do::Goto, r, rw.at(r, alongM, rightM), upFt, 0, 0});
    };
    const auto land = [&]() { p.add({Do::Land, r, {}, 0, 0, 0}); };
    const auto rollTo = [&](double kt) { p.add({Do::Roll, r, {}, 0, kt, 0}); };
    const auto wait = [&](double s) { p.add({Do::Wait, r, {}, 0, s, 0}); };
    const auto turnOff = [&](double offM) { p.add({Do::TurnOff, r, {}, 0, side, offM}); };
    const auto takeoff = [&]() { p.add({Do::Takeoff, r, {}, 0, 0, 0}); };
    const auto away = [&]() {
        go(e.endM + nmToM(5), 0, 2000);
        go(e.endM + nmToM(14), side * nmToM(rng.uniform(0, 10)), 3000);
    };
    // Downwind, base and final, from anywhere on the upwind side.
    const auto circuit = [&]() {
        go(0.5 * e.endM, side * wideM, 1000);
        go(-finalM, side * wideM, 1000);
        go(-finalM, side * turnM, std::min(1000.0, mToFt(finalM * std::tan(degToRad(3)))));
    };
    const auto straightIn = [&]() {
        const double x = -nmToM(rng.uniform(5, 16));
        const double up = std::min(3000.0, mToFt((kAimM - x) * std::tan(degToRad(3))));
        p.place(r, x, 0, up, v);
    };
    const auto parkAtTheEnd = [&]() {
        rollTo(10);
        turnOff(rng.uniform(60, 200));
    };

    switch (run.kind) {
    case Kind::StraightIn:
    case Kind::WrongWay:
        straightIn();
        land();
        parkAtTheEnd();
        break;
    case Kind::Pattern: {
        p.place(r, 0.5 * e.endM + nmToM(rng.uniform(3, 7)),
                side * (wideM + nmToM(rng.uniform(3, 7))), 1000, v, side > 0 ? -135 : 135);
        circuit();
        const int landings = 1 + rng.index(3);
        for (int i = 1; i < landings; ++i) {
            land();
            rollTo(std::clamp(0.7 * v, 45.0, 65.0));  // a touch and go
            takeoff();
            go(e.endM + nmToM(0.5), 0, 700);
            go(e.endM + nmToM(0.5), side * wideM, 1000);
            circuit();
        }
        land();
        parkAtTheEnd();
        break;
    }
    case Kind::StopOnRunway:
        straightIn();
        land();
        rollTo(0);
        wait(rng.uniform(60, 600));
        takeoff();
        away();
        break;
    case Kind::StopAndLeave:
        straightIn();
        land();
        rollTo(0);
        wait(rng.uniform(5, 120));
        turnOff(rng.uniform(60, 250));
        break;
    case Kind::TakeoffNow:
        p.place(r, 20, side * (e.halfWidthM + 70), 0, 0, side > 0 ? -90 : 90);
        wait(rng.uniform(0, 600));
        p.add({Do::Enter, r, {}, 0, 0, 0});
        takeoff();
        away();
        break;
    case Kind::LowPass:
        straightIn();
        p.add({Do::LowPass, r, {}, rng.uniform(50, 150), 0, 0});
        go(e.endM + nmToM(2), 0, 1000);
        away();
        break;
    case Kind::Cross: {
        const double from = rng.uniform(0, 2 * kPi), farM = nmToM(rng.uniform(6, 14));
        const double midX = 0.5 * e.endM;
        p.place(r, midX + farM * std::cos(from), farM * std::sin(from), 1000, v,
                radToDeg(from) + 180);
        go(midX, 0, 1000);
        go(midX - nmToM(9) * std::cos(from), -nmToM(9) * std::sin(from), 1000);
        break;
    }
    case Kind::GoAround:
        straightIn();
        p.add({Do::GoAroundAt, r, {}, 200, 0, 0});
        go(e.endM + nmToM(0.5), 0, 800);
        go(e.endM + nmToM(0.5), side * wideM, 1000);
        circuit();
        land();
        parkAtTheEnd();
        break;
    case Kind::Count: break;
    }
}

void fly(Harness& h, Script& p, double durationS) {
    const long ticks = std::lround(durationS / kTrafficTickS);
    for (long i = 0; i < ticks; ++i) {
        p.step();
        h.tick(p.view);
    }
}

void playerRun(const Run& run, Tally& tally) {
    const VectorNavDb db = fieldDb(run.field, run.stripHdgDeg);
    const FlatTerrain terrain{static_cast<float>(ftToM(kElevFt))};
    const Airport& field = db.airports.front();
    Harness h(db, terrain, {&field});
    FlowConditions conditions;
    conditions.surface = run.wind;
    h.configure(run.density, conditions);
    TrafficRng rng(31 + 977ull * static_cast<unsigned>(run.number));
    rng.next();
    Script p;
    p.start(field);
    script(p, run, rng);
    h.trace(envInt("FSIM_ACC_TRACE", 0) != 0);
    h.reset(p.view, run.seed);
    fly(h, p, run.durationS);
    tally.take(h.checker(), run.name(), h.flow().totals());
}

double secondsSince(std::chrono::steady_clock::time_point t) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count();
}

void report(const Tally& t) {
    MESSAGE(t.summary());
    for (int i = 0; i < kRules; ++i) {
        const Tally::Row& r = t.rows[static_cast<size_t>(i)];
        const std::string text =
            r.episodes == 0 ? std::string(ruleName(static_cast<Rule>(i))) : Tally::line(i, r);
        CHECK_MESSAGE(r.episodes == 0, text);
    }
}

}  // namespace

TEST_CASE("traffic acceptance: player runs") {
    const auto start = std::chrono::steady_clock::now();
    const int only = envInt("FSIM_ACC_RUN", -1);
    const int runs = longTests() ? 300 : 60;
    int first = only >= 0 ? only : 0, last = only >= 0 ? only : runs - 1;
    const char* range = std::getenv("FSIM_ACC_RUNS");
    if (range != nullptr)
        REQUIRE_MESSAGE((std::sscanf(range, "%d-%d", &first, &last) == 2 && first <= last),
                        "FSIM_ACC_RUNS is first-last, such as 300-1299");
    Tally tally;
    for (int n = first; n <= last; ++n) playerRun(Run(n), tally);
    char took[80];
    std::snprintf(took, sizeof took, "player runs took %.1f s", secondsSince(start));
    MESSAGE(took);
    report(tally);
    if (range != nullptr) {
        for (const std::string& line : tally.failed) std::printf("FAIL %s\n", line.c_str());
        std::printf("%zu failures in %d runs\n", tally.failed.size(), tally.runs);
        return;
    }
    if (only >= 0) return;
    // A flow that does nothing keeps every rule: it has to have worked.
    CHECK(tally.sum.mostFlow >= 3);
    CHECK(tally.sum.touchdowns > static_cast<unsigned>(runs));
    CHECK(tally.sum.liftoffs > static_cast<unsigned>(runs));
    CHECK(tally.sum.stableCrossings > static_cast<unsigned>(runs) / 6);
    if (!longTests()) CHECK(secondsSince(start) < 20);
}

TEST_CASE("traffic acceptance: the player parked on the runway for ten minutes") {
    const int only = envInt("FSIM_ACC_RUN", -1);
    Tally tally;
    std::string counts;
    unsigned worst = 0;
    for (int n = 0; n < 20; ++n) {
        if (only >= 0 && n != only) continue;
        Run run(n);
        run.field = static_cast<FieldKind>(n % 3);
        run.density = TrafficDensity::Normal;
        run.wind.kt = std::min(run.wind.kt, 15.0f);
        const VectorNavDb db = fieldDb(run.field, run.stripHdgDeg);
        const FlatTerrain terrain{static_cast<float>(ftToM(kElevFt))};
        const Airport& field = db.airports.front();
        Harness h(db, terrain, {&field});
        FlowConditions conditions;
        conditions.surface = run.wind;
        h.configure(run.density, conditions);
        TrafficRng rng(5 + static_cast<unsigned>(n));
        rng.next();
        Script p;
        p.start(field);
        const int r = intoWind(p.runways(), run.wind);
        const RunwayEnd& e = p.runways()[r];
        // Even seeds start on the runway; odd ones taxi onto one already at work.
        const double waitS = n % 2 == 0 ? 0 : rng.uniform(60, 180);
        if (n % 2 == 0) {
            p.place(r, rng.uniform(0.05, 0.6) * e.endM, 0, 0, 0);
        } else {
            p.place(r, 20, e.halfWidthM + 70, 0, 0, -90);
            p.add({Script::Do::Wait, r, {}, 0, waitS, 0});
            p.add({Script::Do::Enter, r, {}, 0, 0, 0});
            p.add({Script::Do::Roll, r, {}, 0, 0, 0});
        }
        h.trace(envInt("FSIM_ACC_TRACE", 0) != 0);
        h.reset(p.view, run.seed);
        fly(h, p, waitS);
        const unsigned before = h.flow().totals().goAroundCount();
        fly(h, p, 600 + (n % 2 == 0 ? 0 : 40));
        const unsigned during = h.flow().totals().goAroundCount() - before;
        worst = std::max(worst, during);
        counts += std::to_string(during) + " ";
        char name[120];
        std::snprintf(name, sizeof name, "parked seed %d (%s, wind %03.0f/%.0f)", n,
                      kFieldNames[static_cast<int>(run.field)],
                      static_cast<double>(run.wind.fromTrueDeg), static_cast<double>(run.wind.kt));
        tally.take(h.checker(), name, h.flow().totals());
        CHECK_MESSAGE(during <= 2, std::string(name) << ": " << during << " go-arounds");
    }
    MESSAGE("go-arounds per seed: " << counts);
    report(tally);
    if (only < 0) CHECK(tally.sum.mostFlow >= 3);
}

// ---- a real pack (local) ------------------------------------------------------------------------

TEST_CASE("traffic acceptance: the real pack" * doctest::skip()) {
    const char* dir = std::getenv("FSIM_PACK");
    REQUIRE_MESSAGE(dir != nullptr, "set FSIM_PACK to the pack's data directory");
    CsvNavDatabase nav;
    std::string error;
    REQUIRE_MESSAGE(nav.load(std::string(dir) + "/nav", error), error);
    terrain::TerrainConfig config;
    config.cacheMaxBytes = 768u << 20;
    terrain::TerrainService terrain(std::string(dir) + "/terrain", config);
    REQUIRE_MESSAGE(terrain.isOpen(), terrain.error());
    const int onlyWind = envInt("FSIM_ACC_WIND", -1);

    struct Site {
        const char* ident;
        float windDeg[3];  // the first with no wind
    };
    for (const Site site : {Site{"KPDX", {0, 100, 280}}, Site{"KOTH", {0, 150, 240}}}) {
        const Airport* ap = nav.findAirport(site.ident);
        REQUIRE(ap != nullptr);
        terrain.prefetch(ap->latDeg, ap->lonDeg, 40000);
        terrain.update(ap->latDeg, ap->lonDeg);
        REQUIRE(terrain.waitForIdle(300));
        world::registerAirportFlatten(*ap, terrain);

        // Parked off the runways, looking north.
        FieldRunways rw;
        rw.build(*ap);
        LatLon spot{};
        bool found = false;
        for (double outM = 300; outM < 2500 && !found; outM += 100) {
            for (int b = 0; b < 12 && !found; ++b) {
                destinationPoint(ap->latDeg, ap->lonDeg, degToRad(30.0 * b), outM, spot.latDeg,
                                 spot.lonDeg);
                found = true;
                for (int r = 0; r < rw.count(); ++r)
                    found =
                        found && !onPavement(rw[r], rw.position(r, spot.latDeg, spot.lonDeg), 250);
            }
        }
        REQUIRE(found);
        std::vector<const Airport*> near = nav.airportsInBox(ap->latDeg - 0.4, ap->lonDeg - 0.6,
                                                             ap->latDeg + 0.4, ap->lonDeg + 0.6);

        for (int w = 0; w < 3; ++w) {
            if (onlyWind >= 0 && w != onlyWind) continue;
            TrafficWind wind;
            wind.fromTrueDeg = site.windDeg[w];
            wind.kt = w == 0 ? 0.0f : 15.0f;
            Harness h(nav, terrain, near);
            FlowConditions conditions;
            conditions.surface = wind;
            world::UtcTime noon;
            noon.year = 2026;
            noon.month = 6;
            noon.day = 21;
            noon.hour = 19;  // 12:00 local
            conditions.startUtc = noon;
            h.configure(TrafficDensity::Normal, conditions);
            PlayerView me;
            me.latDeg = spot.latDeg;
            me.lonDeg = spot.lonDeg;
            me.altMslFt = mToFt(terrain.elevationM(spot.latDeg, spot.lonDeg));
            me.onGround = true;
            me.wingspanM = 11;
            h.trace(envInt("FSIM_ACC_TRACE", 0) != 0);
            h.reset(me, 7 + static_cast<std::uint32_t>(w));
            std::set<std::string> inUse, used;
            for (long tick = 0; tick < 18000; ++tick) {
                h.tick(me);
                const int r = h.runwayInUse(*ap);
                if (r >= 0) inUse.insert(ap->runways[static_cast<size_t>(r)].ident);
                const Snapshot s = h.snapshot(me);
                for (const Craft& c : s.craft)
                    if (c.id != 0 && c.flow && c.airport >= 0 && c.runway >= 0 &&
                        (c.phase == FlowPhase::Landing || c.phase == FlowPhase::Rolling))
                        used.insert(near[static_cast<size_t>(c.airport)]->ident + " " +
                                    near[static_cast<size_t>(c.airport)]
                                        ->runways[static_cast<size_t>(c.runway)]
                                        .ident);
            }
            const FlowTotals& t = h.flow().totals();
            const Stats& stats = h.checker().stats();
            std::string line =
                std::string("pack ") + dir +
                (ap->ops.towerCall.empty() ? " (no tower) " : " (tower) ") + site.ident + " wind " +
                std::to_string(static_cast<int>(wind.fromTrueDeg)) + "/" +
                std::to_string(static_cast<int>(wind.kt)) + ": landings " +
                std::to_string(t.landings) + ", takeoffs " + std::to_string(t.takeoffs) +
                ", touch and goes " + std::to_string(t.touchAndGoes) +
                " (seen: " + std::to_string(stats.touchdowns) + " touchdowns, " +
                std::to_string(stats.liftoffs) + " liftoffs), go-arounds " +
                std::to_string(t.goAroundCount());
            for (int why = 0; why < kBookReasons; ++why)
                if (t.goArounds[static_cast<size_t>(why)] != 0)
                    line += std::string(" [") + FlowChecker::reasonName(why) + " " +
                            std::to_string(t.goArounds[static_cast<size_t>(why)]) + "]";
            line += ", broken off " + std::to_string(t.brokenOffCount()) +
                    Tally::byReason(t.brokenOff) + ", in use";
            for (const std::string& r : inUse) line += " " + r;
            line += ", flown";
            for (const std::string& r : used) line += " [" + r + "]";
            char tail[160];
            std::snprintf(tail, sizeof tail,
                          ", most at once %d flow / %d pool, least air separation %.2f NM, "
                          "closest to the player %.2f NM",
                          stats.mostFlow, stats.mostPool, stats.worstAirNm, stats.closestPlayerNm);
            MESSAGE(line << tail);
            Tally tally;
            tally.take(h.checker(), std::string(site.ident) + " wind " + std::to_string(w), t);
            report(tally);
            CHECK(stats.touchdowns + stats.liftoffs > 0);  // it has to have worked
        }
    }
}

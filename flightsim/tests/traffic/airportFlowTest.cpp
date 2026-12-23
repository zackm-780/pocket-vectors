// A5: the airport flow: arrivals, departures and the pattern. One airport at the middle of the
// test country, flat ground at sea level; after every tick the records, the books and what may be
// seen from outside are checked.

#include <doctest/doctest.h>

#include <map>

#include "SimFixture.h"
#include "core/FlatTerrain.h"
#include "traffic/AirportFlow.h"
#include "traffic/FlowPaths.h"
#include "traffic/allocCounter.h"
#include "traffic/trafficFixture.h"

using namespace fsim;
using namespace fsim::traffic;
using namespace fsim::traffic::test;

namespace {

VectorNavDb oneAirport(AirportType type = AirportType::Large, float lengthFt = 10000,
                       bool hard = true, const char* towerHours = nullptr) {
    VectorNavDb db;
    db.add("KAAA", at(0, 0), type);
    addRunway(db.airports.back(), 90, lengthFt, hard);  // "9" and "27"
    if (towerHours) db.airports.back().ops = {"ALPHA", towerHours, "", 0, 0, 0, 0, 0, {}};
    return db;
}

// A player flown along points in the frame of runway 9, at the speed given for each leg.
struct Way {
    double alongM, rightM, aglFt, kt;
    double waitS = 0;  // standing here first
};

struct Script {
    std::vector<Way> ways;
    std::size_t next = 1;
    double legM = 0, waitedS = 0;
    bool done() const { return next >= ways.size(); }

    void step(const FieldRunways& runways, PlayerView& v) {
        const Way a = ways[std::min(next, ways.size() - 1) - (done() ? 0 : 1)];
        Way at = a;
        double trackDeg = radToDeg(v.trackTrueRad), gsKt = 0, vsFpm = 0;
        if (!done()) {
            const Way& b = ways[next];
            const double lenM = std::hypot(b.alongM - a.alongM, b.rightM - a.rightM);
            if (waitedS < a.waitS) {
                waitedS += kTrafficTickS;
            } else {
                const double f = lenM > 0 ? legM / lenM : 1;
                gsKt = std::max(3.0, a.kt + (b.kt - a.kt) * f);
                legM += ktToMps(gsKt) * kTrafficTickS;
                vsFpm = lenM > 0 ? (b.aglFt - a.aglFt) * ktToMps(gsKt) / lenM * 60 : 0;
            }
            const double f = lenM > 0 ? std::min(legM / lenM, 1.0) : 1;
            at = {a.alongM + f * (b.alongM - a.alongM), a.rightM + f * (b.rightM - a.rightM),
                  a.aglFt + f * (b.aglFt - a.aglFt), 0};
            if (lenM > 0)
                trackDeg = 90 + radToDeg(std::atan2(b.rightM - a.rightM, b.alongM - a.alongM));
            if (legM >= lenM && waitedS >= a.waitS) {
                ++next;
                legM = waitedS = 0;
            }
        }
        const LatLon p = runways.at(0, at.alongM, at.rightM);
        v.latDeg = p.latDeg;
        v.lonDeg = p.lonDeg;
        v.altMslFt = at.aglFt;
        v.altAglFt = static_cast<float>(at.aglFt);
        v.gsKt = static_cast<float>(gsKt);
        v.vsFpm = static_cast<float>(vsFpm);
        v.trackTrueRad = v.headingTrueRad = static_cast<float>(wrap2Pi(degToRad(trackDeg)));
        v.onGround = at.aglFt < 1;
        v.wingspanM = 11;
    }
};

constexpr double kAimM = 300, kTan3 = 0.0524077793;

double glideFt(double beforeM) {
    return mToFt((beforeM + kAimM) * kTan3);
}

// A stable 3 degree approach from fromNm, a landing, and off the runway to the right.
std::vector<Way> straightIn(double fromNm, double kt, double stopS = 0, int dir = 1) {
    const auto x = [&](double m) { return dir > 0 ? m : 3048 - m; };
    const double fromM = nmToM(fromNm);
    return {{x(-fromM), 0, glideFt(fromM), kt}, {x(kAimM), 0, 0, kt - 10}, {x(900), 0, 0, 20},
            {x(950), 0, 0, 10, stopS},          {x(1000), 120, 0, 10},     {x(1000), 121, 0, 0}};
}
// From beside the runway: onto it, off and straight out.
std::vector<Way> takeoff(double waitS, double onRunwayS = 0) {
    return {{20, 70, 0, 8, waitS}, {60, 0, 0, 8},        {70, 0, 0, 5, onRunwayS},
            {900, 0, 0, 65},       {2500, 0, 300, 80},   {8000, 0, 1500, 100},
            {25000, 0, 3500, 110}, {25001, 0, 3500, 110}};
}
// Round the pattern once and a landing: downwind 1.2 km left, base 3 NM out at most.
std::vector<Way> pattern(double finalM) {
    return {{500, -1800, 1000, 85}, {-finalM, -1800, 900, 75}, {-finalM, 0, glideFt(finalM), 70},
            {kAimM, 0, 0, 60},      {900, 0, 0, 20},           {950, 0, 0, 10},
            {1000, 120, 0, 10},     {1000, 121, 0, 0}};
}

// Mountains from 300 m either side of runway 9: no go-around or break-off can turn.
struct Valley : FlatTerrain {
    const FieldRunways* runways = nullptr;
    float elevationM(double latDeg, double lonDeg) const override {
        return std::fabs(runways->position(0, latDeg, lonDeg).rightM) > 300 ? 3000.f : 0.f;
    }
};

struct World {
    VectorNavDb db;
    FlatTerrain terrain;
    Valley valley;
    const TerrainQuery* ground = &terrain;
    TrafficSystem system;
    AirportFlow flow;
    FieldRunways runways;
    Player player;
    FlowConditions conditions;
    double t = 0;
    Script script;
    bool checkPlayer = false;  // the player is scripted: keep clear of it
    std::vector<PlayerView> past;
    std::vector<std::uint32_t> poppedBy;  // next to whom the script put the player
    double stableS = 0, lastAlongM = 0, thereS = 0;
    int crossings = 0;

    // What went wrong, the first of each, and how often it was looked for.
    std::string broken;
    std::map<std::uint32_t, std::pair<double, LatLon>> moved;

    explicit World(VectorNavDb airports = oneAirport()) : db(std::move(airports)) {
        runways.build(db.airports[0]);
        conditions.surface = {100, 8};  // runway 9 is in use
        away(10);
    }
    // Standing southNm south of the middle of the airport, looking at it.
    void away(double southNm) {
        player = flying(at(0, -southNm), 0, 0, 0);
        player.view.onGround = true;
        player.view.altAglFt = 0;
    }
    // Standing alongM down runway 9, rightM off it, along it.
    void onGround(double alongM, double rightM) {
        const LatLon p = runways.at(0, alongM, rightM);
        player = flying(p, 0, 0, 90);
        player.view.onGround = true;
        player.view.altAglFt = 0;
    }
    FlowInputs inputs(int timeScale = 1) const { return {player.view, t, timeScale, nullptr}; }
    void start(std::uint32_t seed = 1, TrafficDensity density = TrafficDensity::Normal,
               const FlowRequest* request = nullptr) {
        system.configure({density, {}, {}}, db, *ground, shippedTypes());
        system.reset(player.view, seed, t);
        flow.configure(density, conditions, request, db, *ground);
        flow.reset(system, inputs(), seed);
        look();
    }
    void tick() {
        t += kTrafficTickS;
        if (script.ways.empty())
            player.step();
        else
            script.step(runways, player.view);
        flow.tick(system, inputs());
        system.tick(player.view, t);
        look();
    }
    void run(double seconds) {
        for (long i = std::lround(seconds / kTrafficTickS); i > 0; --i) tick();
    }

    void fail(const std::string& what, std::uint32_t id = 0) {
        if (broken.empty())
            broken = "t " + std::to_string(t) + " aircraft " + std::to_string(id) + ": " + what;
    }
    void look() {
        if (const char* e = flow.check(system)) fail(e);
        for (int f = 0; f < kMaxFlowFields; ++f)
            if (const char* e = flow.book(f).check()) fail(e);
        int onIt = 0;
        for (int i = 0; i < kMaxTraffic; ++i) {
            const TrafficAircraft& a = system.aircraft()[static_cast<size_t>(i)];
            const FlowAircraft& f = flow.aircraft(i);
            if (f.id == 0) continue;
            const RunwayPos p = runways.position(0, a.cur.latDeg, a.cur.lonDeg);
            const RunwayEnd& r = runways[0];
            if (a.cur.altMslFt < -0.1) fail("underground", a.id);
            if (a.cur.onGround && std::fabs(p.rightM) < r.halfWidthM && p.alongM > r.startM &&
                p.alongM < r.endM)
                ++onIt;
            if (f.phase == FlowPhase::Landing && std::fabs(p.rightM) > 5)
                fail("landing off the centerline", a.id);
            for (int j = 0; j < kMaxTraffic; ++j) {
                const TrafficAircraft& o = system.aircraft()[static_cast<size_t>(j)];
                // Of the flow's own; keeping clear of the enroute traffic is A3's.
                if (j == i || flow.aircraft(j).id == 0 || o.cur.onGround || a.cur.onGround)
                    continue;
                if (std::fabs(a.cur.altMslFt - o.cur.altMslFt) < 500 &&
                    nmBetween(a.cur.latDeg, a.cur.lonDeg, o.cur.latDeg, o.cur.lonDeg) < 0.5)
                    fail("two too close in the air", a.id);
            }
            auto& m = moved[a.id];
            const bool waits = f.phase == FlowPhase::Stopped || f.phase == FlowPhase::HoldShort;
            if (waits || m.first == 0 ||
                greatCircleDistM(m.second.latDeg, m.second.lonDeg, a.cur.latDeg, a.cur.lonDeg) > 50)
                m = {t, {a.cur.latDeg, a.cur.lonDeg}};
            if (t - m.first > 600) fail("stuck", a.id);
        }
        if (onIt > 1) fail("two on the runway");
        if (checkPlayer) lookAtPlayer();
    }
    // In the way: airborne, or on the pavement. One who waits beside the runway is clear of it.
    bool inTheWay(double lat, double lon, double altFt) const {
        const RunwayPos p = runways.position(0, lat, lon);
        return altFt > 1 || (std::fabs(p.rightM) < runways[0].halfWidthM + 10 && p.alongM > -10 &&
                             p.alongM < runways[0].endM + 10);
    }
    // Never within 0.25 NM and 300 ft of where the player was going 20 s ago; and the runway empty
    // when the player crosses the threshold after a minute on a stable approach.
    void lookAtPlayer() {
        const PlayerView& v = player.view;
        past.push_back(v);
        const PlayerView& then = past[past.size() > 200 ? past.size() - 201 : 0];
        LatLon going{then.latDeg, then.lonDeg};
        const double agoS = past.size() > 200 ? 20 : 0;
        destinationPoint(then.latDeg, then.lonDeg, then.trackTrueRad, ktToMps(then.gsKt) * agoS,
                         going.latDeg, going.lonDeg);
        const double goingFt = then.altMslFt + then.vsFpm / 60 * agoS;
        const RunwayPos me = runways.position(0, v.latDeg, v.lonDeg);
        // Not counted for 20 s after the player pulls onto the runway in front of the traffic.
        const bool there = inTheWay(v.latDeg, v.lonDeg, v.altMslFt) &&
                           inTheWay(going.latDeg, going.lonDeg, goingFt);
        thereS = there ? thereS + kTrafficTickS : 0;
        const bool stable = !v.onGround && std::fabs(me.rightM) < -me.alongM * 0.05 + 20 &&
                            std::fabs(v.altMslFt - glideFt(-me.alongM)) < 200 && me.alongM < 0 &&
                            std::fabs(wrapPi(v.trackTrueRad - degToRad(90))) < 0.1;
        if (stable) stableS += kTrafficTickS;
        const bool crossed = lastAlongM < 0 && me.alongM >= 0 && std::fabs(me.rightM) < 30;
        if (crossed && stableS > 60) ++crossings;
        for (int i = 0; i < kMaxTraffic; ++i) {
            const TrafficAircraft& a = system.aircraft()[static_cast<size_t>(i)];
            if (flow.aircraft(i).id == 0) continue;
            // Not one the player appeared next to: no flight ends up there.
            if (past.size() == 1 && nmBetween(a.cur.latDeg, a.cur.lonDeg, v.latDeg, v.lonDeg) < 1)
                poppedBy.push_back(a.id);
            if (std::find(poppedBy.begin(), poppedBy.end(), a.id) != poppedBy.end()) continue;
            const RunwayPos p = runways.position(0, a.cur.latDeg, a.cur.lonDeg);
            const bool onRunway = a.cur.onGround && std::fabs(p.rightM) < runways[0].halfWidthM &&
                                  p.alongM > -5 && p.alongM < runways[0].endM;
            if (crossed && stableS > 60 && onRunway)
                fail("on the runway as the player crosses the threshold", a.id);
            if (a.cur.onGround && !onRunway) continue;
            const auto close = [&](double lat, double lon, double ft) {
                return nmBetween(a.cur.latDeg, a.cur.lonDeg, lat, lon) < 0.25 &&
                       std::fabs(a.cur.altMslFt - ft) < 300;
            };
            const bool pulledOut = v.onGround && thereS < 20;
            if (there && !pulledOut && close(v.latDeg, v.lonDeg, v.altMslFt) &&
                close(going.latDeg, going.lonDeg, goingFt))
                fail(std::string("too close to the player, ") +
                         flowPhaseName(flow.aircraft(i).phase),
                     a.id);
        }
        if (me.alongM > 0) stableS = 0;
        lastAlongM = me.alongM;
    }
    int count(FlowPhase phase) const {
        int n = 0;
        for (int i = 0; i < kMaxTraffic; ++i)
            n += flow.aircraft(i).id != 0 && flow.aircraft(i).phase == phase;
        return n;
    }
    int flowCount() const {
        int n = 0;
        for (int i = 0; i < kMaxTraffic; ++i) n += flow.aircraft(i).id != 0;
        return n;
    }
    const FlowField* field() const {
        for (int i = 0; i < kMaxFlowFields; ++i)
            if (flow.field(i).airport) return &flow.field(i);
        return nullptr;
    }
};

}  // namespace

// ---- with nobody in the way ----------------------------------------------------------------------

TEST_CASE("airport flow: a large airport nobody is near lands, takes off and flies the pattern") {
    for (std::uint32_t seed = 1; seed <= 3; ++seed) {
        World w;
        w.start(seed);
        REQUIRE(w.field());
        CHECK(w.field()->active);
        CHECK(w.field()->runway == 0);
        CHECK(w.field()->target == 5);
        w.run(1800);
        CHECK_MESSAGE(w.broken.empty(), "seed ", seed, ": ", w.broken);
        const FlowTotals& s = w.flow.totals();
        CHECK(s.landings >= 6);
        CHECK(s.takeoffs >= 3);
        CHECK(s.goAroundCount() == 0);
        CHECK(s.rejected == 0);
        MESSAGE("seed ", seed, ": ", s.landings, " landings, ", s.takeoffs, " takeoffs, ",
                s.touchAndGoes, " touch and goes, ", s.brokenOffCount(), " broken off");
    }
}

TEST_CASE("airport flow: light aircraft fly the pattern at a small field") {
    FlowTotals sum;
    for (std::uint32_t seed = 1; seed <= 3; ++seed) {
        World w(oneAirport(AirportType::Medium, 3500, true, "24"));
        w.start(seed);
        w.run(1800);
        CHECK_MESSAGE(w.broken.empty(), "seed ", seed, ": ", w.broken);
        const FlowTotals& s = w.flow.totals();
        CHECK(s.goAroundCount() == 0);
        sum.landings += s.landings;
        sum.takeoffs += s.takeoffs;
        sum.touchAndGoes += s.touchAndGoes;
        MESSAGE("seed ", seed, ": ", s.landings, " landings, ", s.takeoffs, " takeoffs, ",
                s.touchAndGoes, " touch and goes");
    }
    CHECK(sum.landings >= 6);
    CHECK(sum.takeoffs >= 6);
    CHECK(sum.touchAndGoes >= 6);
}

TEST_CASE("airport flow: departures become enroute traffic or leave the bubble") {
    World w;
    w.start(2);
    std::map<std::uint32_t, bool> departed, joined;
    for (int i = 0; i < 12000; ++i) {
        w.tick();
        for (int slot = 0; slot < kMaxTraffic; ++slot) {
            const TrafficAircraft& a = w.system.aircraft()[static_cast<size_t>(slot)];
            if (w.flow.aircraft(slot).phase == FlowPhase::LiningUp && a.id) departed[a.id] = true;
            if (a.state == TrafficState::Enroute && departed.count(a.id)) joined[a.id] = true;
        }
    }
    CHECK_MESSAGE(w.broken.empty(), w.broken);
    CHECK(departed.size() >= 3);
    CHECK(joined.size() >= 1);
    // None of the early ones is still on its way out after a quarter of an hour.
    int old = 0;
    for (int slot = 0; slot < kMaxTraffic; ++slot)
        old += w.flow.aircraft(slot).id != 0 && w.flow.aircraft(slot).id <= 3 &&
               w.flow.aircraft(slot).phase == FlowPhase::Outbound;
    CHECK(old == 0);
}

TEST_CASE("airport flow: how busy an airport is") {
    struct Case {
        const char* what;
        VectorNavDb db;
        TrafficDensity density;
        const char* utc;
        int least, most;
    };
    const Case cases[] = {
        {"large", oneAirport(), TrafficDensity::Normal, nullptr, 5, 5},
        {"large, LIGHT", oneAirport(), TrafficDensity::Light, nullptr, 2, 3},
        {"towered, by day", oneAirport(AirportType::Medium, 7000, true, "0700-2100"),
         TrafficDensity::Normal, "2026-06-21T20:00", 3, 3},
        {"towered, at night", oneAirport(AirportType::Medium, 7000, true, "0700-2100"),
         TrafficDensity::Normal, "2026-06-21T08:00", 0, 1},
        {"strip", oneAirport(AirportType::Small, 3000), TrafficDensity::Normal, nullptr, 1, 1},
        {"grass", oneAirport(AirportType::Small, 3000, false), TrafficDensity::Normal, nullptr, 0,
         0},
    };
    for (const Case& c : cases) {
        CAPTURE(c.what);
        World w(c.db);
        if (c.utc) {
            w.conditions.startUtc.emplace();
            REQUIRE(world::parseUtc(c.utc, *w.conditions.startUtc));
        }
        w.start(3, c.density);
        const FlowField* f = w.field();
        const int target = f ? f->target : 0;
        CHECK(target >= c.least);
        CHECK(target <= c.most);
        w.run(600);
        CHECK_MESSAGE(w.broken.empty(), w.broken);
        CHECK(w.flowCount() <= target + 8);  // those on their way out don't count
        if (target == 0) CHECK(w.flowCount() == 0);
    }
}

TEST_CASE("airport flow: off is off, and airports out of reach stay quiet") {
    World off;
    off.start(1, TrafficDensity::Off);
    off.run(120);
    CHECK(off.flowCount() == 0);
    CHECK(off.field() == nullptr);

    World far;
    far.away(30);
    far.start();
    far.run(120);
    CHECK(far.flowCount() == 0);
    CHECK(far.field() == nullptr);
}

TEST_CASE("airport flow: no pattern below three miles or under a low ceiling") {
    for (const bool mist : {false, true}) {
        World w;
        if (mist)
            w.conditions.visibilityM = 3000;
        else
            w.conditions.ceilingFt = 800;
        w.start(2);
        for (int i = 0; i < 12000; ++i) {
            w.tick();
            for (int slot = 0; slot < kMaxTraffic; ++slot) {
                CHECK(w.flow.aircraft(slot).laps == 0);
                CHECK(w.system.aircraft()[static_cast<size_t>(slot)].state !=
                      TrafficState::Pattern);
            }
        }
        CHECK_MESSAGE(w.broken.empty(), w.broken);
        CHECK(w.flow.totals().landings >= 2);
        CHECK(w.flow.totals().touchAndGoes == 0);
    }
}

TEST_CASE("airport flow: the same seed gives the same traffic") {
    World a, b;
    a.start(7);
    b.start(7);
    a.run(900);
    b.run(900);
    for (int i = 0; i < kMaxTraffic; ++i) {
        const TrafficAircraft &p = a.system.aircraft()[static_cast<size_t>(i)],
                              &q = b.system.aircraft()[static_cast<size_t>(i)];
        CHECK(p.id == q.id);
        CHECK(p.cur.latDeg == q.cur.latDeg);
        CHECK(p.cur.altMslFt == q.cur.altMslFt);
        CHECK(a.flow.aircraft(i).phase == b.flow.aircraft(i).phase);
    }
    CHECK(a.flow.totals().landings == b.flow.totals().landings);
}

TEST_CASE("airport flow: nothing is allocated once it flies") {
    World w;
    w.start(4);
    w.run(60);
    w.moved.clear();
    const std::size_t before = fsim::test::allocationCount();
    for (int i = 0; i < 6000; ++i) {
        w.t += kTrafficTickS;
        w.flow.tick(w.system, w.inputs());
        w.system.tick(w.player.view, w.t);
    }
    CHECK(fsim::test::allocationCount() == before);
}

// ---- with the player in the way -----------------------------------------------------------------

TEST_CASE("airport flow: with the player parked on the runway, no string of go-arounds") {
    for (std::uint32_t seed = 1; seed <= 4; ++seed) {
        World w;
        w.start(seed);
        w.run(100 + 60 * seed);
        w.onGround(1500, 0);
        w.run(20);
        const unsigned landed = w.flow.totals().landings;
        const unsigned before = w.flow.totals().goAroundCount();
        w.run(580);
        CAPTURE(seed);
        CHECK_MESSAGE(w.broken.empty(), w.broken);
        CHECK(w.flow.totals().goAroundCount() - before <= 2);
        CHECK(w.flow.totals().landings == landed);
        CHECK(w.count(FlowPhase::LiningUp) == 0);
        CHECK(w.count(FlowPhase::Rolling) == 0);
        MESSAGE("seed ", seed, ": ", w.flow.totals().goAroundCount(), " go-arounds, ",
                w.flow.totals().brokenOffCount(), " broken off");
    }
}

TEST_CASE("airport flow: told no, it climbs straight ahead when no way can be turned") {
    int wentRound = 0;
    for (std::uint32_t seed = 1; seed <= 4; ++seed) {
        World w;
        w.valley.runways = &w.runways;
        w.ground = &w.valley;
        w.start(seed);
        w.run(60);
        w.onGround(1500, 0);
        const unsigned landed = w.flow.totals().landings;
        std::map<std::uint32_t, unsigned> counted;
        for (int i = 0; i < 4000; ++i) {
            w.tick();
            for (int slot = 0; slot < kMaxTraffic; ++slot) {
                const FlowAircraft& a = w.flow.aircraft(slot);
                if (a.id) counted[a.id] = static_cast<unsigned>(a.goArounds);
            }
        }
        CAPTURE(seed);
        CHECK_MESSAGE(w.broken.empty(), w.broken);
        CHECK(w.flow.totals().landings == landed);
        CHECK(w.count(FlowPhase::Landing) == 0);
        for (const auto& [id, n] : counted) CHECK(n <= 1);
        wentRound += static_cast<int>(w.flow.totals().goAroundCount());
    }
    CHECK(wentRound >= 1);
}

TEST_CASE("airport flow: the player always has room") {
    TrafficRng rng(5);
    int runs = 0, crossings = 0;
    unsigned goArounds = 0, brokenOff = 0, rejected = 0, landings = 0;
    for (std::uint32_t seed = 1; seed <= 48; ++seed) {
        const bool small = seed % 3 == 0;
        World w(small ? oneAirport(AirportType::Medium, 10000, true, "24") : oneAirport());
        const int kind = static_cast<int>(seed % 6);
        const double delayS = rng.uniform(60, 500);
        std::vector<Way> ways;
        switch (kind) {
        case 0: ways = straightIn(rng.uniform(4, 9), rng.uniform(70, 110)); break;
        case 1: ways = straightIn(rng.uniform(4, 8), 90, rng.uniform(30, 200)); break;
        case 2: ways = takeoff(rng.uniform(0, 100), rng.uniform(0, 30)); break;
        case 3: ways = takeoff(0); break;  // straight on, without waiting
        case 4: ways = pattern(rng.uniform(1200, 4000)); break;
        default: ways = straightIn(rng.uniform(5, 8), 90, 0, -1); break;  // the wrong way
        }
        // Waiting out of the way at first: far off, on the ground.
        w.away(10);
        w.start(seed);
        w.run(delayS);
        w.script = {ways};
        w.checkPlayer = true;
        w.script.step(w.runways, w.player.view);
        w.run(kind == 1 ? 600 : 420);
        CAPTURE(seed);
        CAPTURE(kind);
        CHECK_MESSAGE(w.broken.empty(), w.broken);
        ++runs;
        crossings += w.crossings;
        goArounds += w.flow.totals().goAroundCount();
        brokenOff += w.flow.totals().brokenOffCount();
        rejected += w.flow.totals().rejected;
        landings += w.flow.totals().landings;
    }
    MESSAGE(runs, " runs, ", crossings, " stable crossings, ", landings, " landings, ", goArounds,
            " go-arounds, ", brokenOff, " broken off, ", rejected, " rejected");
    CHECK(crossings >= 12);
}

// It goes round over a player who holds on the runway, who then starts to roll under it.
TEST_CASE("airport flow: one going round turns away from the takeoff roll below it") {
    World w;
    w.conditions.surface = {90, 22};
    w.start(2);
    std::uint32_t id = 0;
    const auto where = [&] {
        const int i = w.system.slotOf(id);
        const TrafficPose& at = w.system.aircraft()[static_cast<size_t>(i)].cur;
        return w.runways.position(0, at.latDeg, at.lonDeg);
    };
    for (int i = 0; i < 4000 && !id; ++i) {
        w.tick();
        for (int k = 0; k < kMaxTraffic; ++k) {
            const FlowAircraft& f = w.flow.aircraft(k);
            id = f.id;
            if (id && f.phase == FlowPhase::Approach && where().alongM > -3000 &&
                where().alongM < -2500)
                break;
            id = 0;
        }
    }
    REQUIRE(id);
    w.onGround(200, 0);
    for (int i = 0; i < 2000; ++i) {
        w.tick();
        REQUIRE(w.flow.find(id));
        if (w.flow.find(id)->goArounds == 1 && where().alongM > -400) break;
    }
    REQUIRE(w.flow.find(id)->goArounds == 1);
    w.script = {{{200, 0, 0, 30},
                 {700, 0, 0, 65},
                 {2000, 0, 300, 70},
                 {8000, 0, 1500, 70},
                 {20000, 0, 3000, 70}}};
    const auto nearOnes = [&] {
        return w.flow.totals().brokenOff[static_cast<size_t>(BookReason::PlayerNear)];
    };
    for (int i = 0; i < 300 && nearOnes() == 0; ++i) w.tick();
    CHECK(nearOnes() == 1);
    CHECK(w.player.view.onGround);  // seen before the player is in the air
    w.run(60);
    REQUIRE(w.flow.find(id));
    CHECK(where().rightM > 200);  // to the right, where giving way takes it too: no crossing
}

// The next circuit was planned on the downwind, long before the player appeared.
TEST_CASE("airport flow: a touch and go stops when the player comes in from the other end") {
    int seen = 0;
    for (std::uint32_t seed = 1; seed <= 6; ++seed) {
        World w(oneAirport(AirportType::Medium, 3500, true, "24"));
        w.start(seed);
        std::uint32_t id = 0;
        for (int i = 0; i < 18000 && !id; ++i) {
            w.tick();
            for (int k = 0; k < kMaxTraffic; ++k) {
                const FlowAircraft& f = w.flow.aircraft(k);
                if (f.id && f.phase == FlowPhase::Landing && f.laps > 0) id = f.id;
            }
        }
        if (!id) continue;
        // On final to runway 27, the other end, 3 NM out and too slow to arrive meanwhile.
        const double outM = nmToM(3);
        w.player = flying(w.runways.at(1, -outM, 0), glideFt(outM), 70, 270, -370);
        const FlowTotals before = w.flow.totals();
        const auto phase = [&] { return w.flow.find(id)->phase; };
        for (int i = 0; i < 1200 && phase() == FlowPhase::Landing; ++i) w.tick();
        CAPTURE(seed);
        CHECK(phase() == FlowPhase::Vacating);  // off the runway the usual way
        CHECK(w.flow.find(id)->laps == 0);
        CHECK(w.flow.totals().touchAndGoes == before.touchAndGoes);
        CHECK(w.flow.totals().landings == before.landings + 1);
        CHECK_MESSAGE(w.broken.empty(), w.broken);
        ++seen;
    }
    CHECK(seen >= 3);
}

// A jet that goes 90 s from now catches such a player only after that, and would have to get by.
TEST_CASE("airport flow: no departure up behind a slower player who climbs out ahead") {
    for (const bool levels : {false, true}) {  // or climbs now, and levels off at 2500 ft
        int waiting = 0, gaveWay = 0, rolled = 0;
        for (std::uint32_t seed = 1; seed <= 8; ++seed) {
            World w;
            w.start(seed);
            int slot = -1;
            for (int i = 0; i < 6000 && slot < 0; ++i) {
                w.tick();
                for (int k = 0; k < kMaxTraffic; ++k)
                    if (w.flow.aircraft(k).id && w.flow.aircraft(k).phase == FlowPhase::HoldShort)
                        slot = k;
            }
            if (slot < 0) continue;
            ++waiting;
            const std::uint32_t id = w.flow.aircraft(slot).id;
            w.player = flying(w.runways.at(0, 4000, 0), 2000, 70, 90, levels ? 700 : 0);
            if (levels) w.player.ceilingFt = 2500;
            bool went = false, aside = false;
            for (int i = 0; i < 1500 && w.system.slotOf(id) >= 0; ++i) {
                w.tick();
                const int at = w.system.slotOf(id);
                if (at < 0) break;
                const FlowPhase phase = w.flow.aircraft(at).phase;
                went = went || phase == FlowPhase::Rolling;
                aside = aside || (phase == FlowPhase::Outbound && w.system.givingWay(at));
            }
            rolled += went;
            gaveWay += aside;
        }
        CAPTURE(levels);
        CHECK(waiting >= 6);
        CHECK(gaveWay == 0);
        CHECK(rolled >= 2);  // it does not hold everybody
    }
}

TEST_CASE("airport flow: held while lining up, it asks again before it goes") {
    int tried = 0;
    for (std::uint32_t seed = 1; seed <= 200 && tried < 5; ++seed) {
        World w;
        w.start(seed);
        // Until one lines up with an arrival due soon after it is off.
        int lining = -1;
        for (int i = 0; i < 12000 && lining < 0; ++i) {
            w.tick();
            for (int d = 0; d < kMaxTraffic && lining < 0; ++d) {
                const FlowAircraft& f = w.flow.aircraft(d);
                if (f.id == 0 || f.phase != FlowPhase::LiningUp) continue;
                const BookEntry* dep = w.flow.book(f.field).find(f.bookId);
                for (int a = 0; a < kMaxTraffic; ++a) {
                    const FlowAircraft& g = w.flow.aircraft(a);
                    const BookEntry* arr = g.id && g.phase == FlowPhase::Approach
                                               ? w.flow.book(g.field).find(g.bookId)
                                               : nullptr;
                    if (dep && arr && arr->etaS > dep->clearS && arr->etaS < dep->clearS + 30)
                        lining = d;
                }
            }
        }
        if (lining < 0) continue;
        const std::uint32_t id = w.flow.aircraft(lining).id;
        const TrafficPose at = w.system.aircraft()[static_cast<size_t>(lining)].cur;
        const RunwayPos pos = w.runways.position(0, at.latDeg, at.lonDeg);
        if (std::fabs(pos.rightM) < w.runways[0].halfWidthM + 20) continue;  // on it already
        // Not for the player, who waits there and gets a gap; for the one that was held.
        const auto gaveUp = [&] {
            const size_t why = static_cast<size_t>(BookReason::Occupied);
            return w.flow.totals().goArounds[why] + w.flow.totals().brokenOff[why];
        };
        const unsigned before = gaveUp();
        w.onGround(pos.alongM + 35, pos.rightM);  // in its way, off the pavement
        w.run(40);
        const FlowAircraft* held = w.flow.find(id);
        REQUIRE(held);
        CHECK(held->phase == FlowPhase::LiningUp);
        // The book no longer has it on the runway: it will ask again, as one that holds short.
        const BookEntry* e = w.flow.book(held->field).find(held->bookId);
        REQUIRE(e);
        CHECK(e->role == RunwayRole::HoldShort);
        w.away(10);
        w.run(200);
        ++tried;
        CAPTURE(seed);
        CHECK_MESSAGE(w.broken.empty(), w.broken);
        CHECK(gaveUp() == before);  // the arrival, which was there first, lands
    }
    CHECK(tried >= 3);
}

TEST_CASE("airport flow: a player holding short gets a gap") {
    for (std::uint32_t seed = 1; seed <= 4; ++seed) {
        World w;
        w.onGround(20, 60);
        w.player.view.trackTrueRad = static_cast<float>(degToRad(230));  // back to the field
        w.start(seed);
        double freeS = 0, sinceGapS = 0, longestWaitS = 0;
        for (int i = 0; i < 12000; ++i) {
            w.tick();
            bool used = false;
            for (int slot = 0; slot < kMaxTraffic; ++slot) {
                const TrafficAircraft& a = w.system.aircraft()[static_cast<size_t>(slot)];
                if (w.flow.aircraft(slot).id == 0) continue;
                const RunwayPos p = w.runways.position(0, a.cur.latDeg, a.cur.lonDeg);
                const bool on = a.cur.onGround && std::fabs(p.rightM) < 30 && p.alongM > -5;
                const bool low = !a.cur.onGround && a.cur.altMslFt < 300 && p.alongM < 0 &&
                                 p.alongM > -nmToM(1) && std::fabs(p.rightM) < 100;
                used = used || on || low;
            }
            freeS = used ? 0 : freeS + kTrafficTickS;
            sinceGapS = freeS >= 90 ? 0 : sinceGapS + kTrafficTickS;
            longestWaitS = std::max(longestWaitS, sinceGapS);
        }
        CAPTURE(seed);
        CHECK_MESSAGE(w.broken.empty(), w.broken);
        CHECK(longestWaitS < 360);
        CHECK(w.flow.totals().landings >= 2);  // about one between two gaps
        MESSAGE("seed ", seed, ": ", w.flow.totals().landings, " landings, ",
                w.flow.totals().takeoffs, " takeoffs, longest wait for a gap ", longestWaitS, " s");
    }
}

TEST_CASE("airport flow: one that is watched off the runway taxis back and takes off again") {
    int back = 0, offAgain = 0, onThatSide = 0;
    for (std::uint32_t seed = 1; seed <= 3; ++seed) {
        World w;
        w.onGround(1500, 200);  // beside the middle, looking across
        w.player.view.trackTrueRad = w.player.view.headingTrueRad = 0;
        w.start(seed);
        std::map<std::uint32_t, FlowPhase> was;
        std::map<std::uint32_t, bool> taxied;
        for (int i = 0; i < 12000; ++i) {
            w.tick();
            for (int slot = 0; slot < kMaxTraffic; ++slot) {
                const FlowAircraft& a = w.flow.aircraft(slot);
                if (!a.id) continue;
                if (a.phase == FlowPhase::TaxiingBack) taxied[a.id] = true;
                const LatLon at{w.system.aircraft()[static_cast<size_t>(slot)].cur.latDeg,
                                w.system.aircraft()[static_cast<size_t>(slot)].cur.lonDeg};
                if (a.phase == FlowPhase::Stopped &&
                    w.runways.position(0, at.latDeg, at.lonDeg).rightM > 0)
                    ++onThatSide;
                if (a.phase == FlowPhase::Rolling && was[a.id] == FlowPhase::LiningUp &&
                    taxied.count(a.id))
                    ++offAgain;
                was[a.id] = a.phase;
            }
        }
        CAPTURE(seed);
        CHECK_MESSAGE(w.broken.empty(), w.broken);
        back += static_cast<int>(taxied.size());
    }
    CHECK(onThatSide == 0);  // they leave the runway on the other side
    CHECK(back >= 3);
    CHECK(offAgain >= 2);
}

// An entry at 45 degrees turns onto the downwind, and somebody crosses there, level with it.
TEST_CASE("airport flow: an entry gives way in time to one who crosses the downwind") {
    int inside = 0;
    double closestNm = 1e9;
    for (int n = 0; n < 2 * 2 * 3 * 13; ++n) {
        const double sideDeg = n % 2 ? 90 : -90, kt = n / 2 % 2 ? 107 : 67;
        const double pastM = std::array<double, 3>{300, 800, 1500}[n / 4 % 3];
        const double lateS = -30 + 5 * (n / 12);
        World w;
        const Player nobody = flying(at(0, -30), 0, 0, 0);
        w.system.configure({TrafficDensity::Light, {}, {}}, w.db, w.terrain, shippedTypes());
        w.system.reset(nobody.view, 1, 0);
        const int type = static_cast<int>(typeIndex("c182"));
        const FlowSite site{&w.runways, 0, &w.system.type(type), &w.terrain, {}};
        AirPath path;
        REQUIRE(entryPath(site, 10, path));
        // Where it is 800 m down the downwind, and when.
        double downM = 0;
        while (std::fabs(wrapPi(path.path.sample(downM).trackTrueRad - degToRad(270))) > 0.02)
            downM += 50;
        TrafficPose pose = path.path.sample(0), cross;
        double distM = 0, crossS = 0;
        for (; distM < downM + pastM; crossS += kTrafficTickS)
            pose = flyPath(site, path.path, distM, pose);
        cross = pose;
        crossS += lateS;

        pose = path.path.sample(0);
        distM = 0;
        const std::uint32_t id = w.system.addDriven(TrafficState::Pattern, type, pose, 0);
        REQUIRE(id != 0);
        const double trackRad = cross.trackTrueRad + degToRad(sideDeg);
        for (double t = kTrafficTickS; t < crossS + 60; t += kTrafficTickS) {
            Player them = flying(at(0, 0), cross.altMslFt, kt, radToDeg(wrap2Pi(trackRad)));
            destinationPoint(cross.latDeg, cross.lonDeg, trackRad, ktToMps(kt) * (t - crossS),
                             them.view.latDeg, them.view.lonDeg);
            pose = flyPath(site, path.path, distM, pose);
            const double mps = ktToMps(pose.gsKt);
            const TrafficPose ahead = path.path.sample(distM + mps * 30);
            w.system.drive(id, pose, true, &ahead, 30);
            w.system.tick(them.view, t);
            const TrafficPose& cur =
                w.system.aircraft()[static_cast<std::size_t>(w.system.slotOf(id))].cur;
            const double nm =
                mToNm(greatCircleDistM(cur.latDeg, cur.lonDeg, them.view.latDeg, them.view.lonDeg));
            if (std::fabs(cur.altMslFt - them.view.altMslFt) < 300) {
                closestNm = std::min(closestNm, nm);
                inside += nm < 0.25 ? 1 : 0;
            }
        }
    }
    INFO("closest within 300 ft: ", closestNm, " NM");
    CHECK(inside == 0);
}

TEST_CASE("airport flow: a takeoff is rejected when the player pulls onto the runway") {
    int seen = 0;
    for (std::uint32_t seed = 1; seed <= 4; ++seed) {
        World w;
        w.start(seed);
        std::uint32_t rolling = 0;
        for (int i = 0; i < 9000 && !rolling; ++i) {
            w.tick();
            for (int slot = 0; slot < kMaxTraffic; ++slot) {
                const TrafficAircraft& a = w.system.aircraft()[static_cast<size_t>(slot)];
                if (w.flow.aircraft(slot).phase == FlowPhase::Rolling && a.cur.gsKt < 30 &&
                    a.cur.gsKt > 5 &&
                    w.runways.position(0, a.cur.latDeg, a.cur.lonDeg).alongM < 300)
                    rolling = w.flow.aircraft(slot).id;
            }
        }
        if (!rolling) continue;
        const unsigned before = w.flow.totals().rejected;
        w.onGround(2500, 0);
        w.run(10);
        CAPTURE(seed);
        CHECK(w.flow.totals().rejected == before + 1);
        w.run(200);
        const FlowAircraft* a = w.flow.find(rolling);
        CHECK((!a || a->phase == FlowPhase::Stopped || a->phase == FlowPhase::Vacating));
        CHECK_MESSAGE(w.broken.empty(), w.broken);
        ++seen;
    }
    CHECK(seen >= 2);
}

// ---- a reset, the scenario and the simulation ---------------------------------------------------

TEST_CASE("airport flow: a flight starts at an airport already at work") {
    for (std::uint32_t seed = 1; seed <= 4; ++seed) {
        World w;
        w.onGround(5, 0);  // on the runway, at its threshold
        w.start(seed);
        CAPTURE(seed);
        CHECK(w.flowCount() >= 2);
        CHECK(w.count(FlowPhase::HoldShort) + w.count(FlowPhase::Stopped) >= 1);
        CHECK(w.count(FlowPhase::LiningUp) + w.count(FlowPhase::Rolling) == 0);
        for (int i = 0; i < kMaxTraffic; ++i) {
            const TrafficAircraft& a = w.system.aircraft()[static_cast<size_t>(i)];
            if (w.flow.aircraft(i).phase != FlowPhase::Approach || !w.flow.aircraft(i).id) continue;
            const RunwayPos p = w.runways.position(0, a.cur.latDeg, a.cur.lonDeg);
            CHECK((-p.alongM > nmToM(5) || std::fabs(p.rightM) > 200));
        }
    }
}

TEST_CASE("airport flow: runway_flow puts arrivals on final to the runway asked for") {
    const FlowRequest request{"KAAA", "27", 3};
    World w;
    w.start(5, TrafficDensity::Normal, &request);
    REQUIRE(w.field());
    CHECK(w.field()->runway == 1);
    std::vector<double> outM;
    for (int i = 0; i < kMaxTraffic; ++i) {
        if (!w.flow.aircraft(i).id || w.flow.aircraft(i).phase != FlowPhase::Approach) continue;
        const TrafficAircraft& a = w.system.aircraft()[static_cast<size_t>(i)];
        outM.push_back(-w.runways.position(1, a.cur.latDeg, a.cur.lonDeg).alongM);
    }
    std::sort(outM.begin(), outM.end());
    REQUIRE(outM.size() == 3);
    CHECK(mToNm(outM[0]) == doctest::Approx(4).epsilon(0.3));
    w.run(590);
    CHECK(w.field()->runway == 1);
    CHECK_MESSAGE(w.broken.empty(), w.broken);
    CHECK(w.flow.totals().landings >= 3);
}

TEST_CASE("airport flow: the runway_flow scenario key") {
    Scenario s;
    std::string error;
    for (const char* text : {"KPDX 28L 3", "\"KPDX 28L 3\"", "KPDX, 28L, 3"}) {
        CAPTURE(text);
        REQUIRE(parseScenario(std::string("[traffic]\nrunway_flow = ") + text + "\n", s, error));
        REQUIRE(s.runwayFlow);
        CHECK(s.runwayFlow->airportIdent == "KPDX");
        CHECK(s.runwayFlow->runwayIdent == "28L");
        CHECK(s.runwayFlow->arrivals == 3);
    }
    for (const char* text : {"KPDX 28L", "KPDX 28L 5", "KPDX 28L two", "KPDX 28L 3 4"}) {
        CAPTURE(text);
        CHECK_FALSE(
            parseScenario(std::string("[traffic]\nrunway_flow = ") + text + "\n", s, error));
        CHECK(error.find("runway_flow") != std::string::npos);
    }
    REQUIRE(parseScenario("[traffic]\ndensity = off\n", s, error));
    CHECK_FALSE(s.runwayFlow);
}

TEST_CASE("sim: airport flow runs in the simulation, and not with traffic off") {
    fsim::test::SimFixture fx;
    REQUIRE_MESSAGE(fx.initFile("traffic_flow_xtst.ini"), fx.error);
    const AirportFlow& flow = fx.sim.airportFlow();
    REQUIRE(flow.field(0).airport);
    CHECK(flow.field(0).active);
    CHECK(flow.field(0).airport->runways[static_cast<size_t>(flow.field(0).runway)].ident == "27");
    fx.run(600);
    CHECK_FALSE(fx.sim.flightModel().state().crashed);
    CHECK(flow.check(fx.sim.traffic()) == nullptr);
    CHECK(flow.book(0).check() == nullptr);
    CHECK(flow.totals().landings >= 3);

    fsim::test::SimFixture off;
    REQUIRE_MESSAGE(off.initText("[traffic]\ndensity = off\nrunway_flow = XTST 27 3\n"), off.error);
    off.run(30);
    CHECK(off.sim.airportFlow().field(0).airport == nullptr);
    CHECK(off.sim.traffic().count() == 0);
}

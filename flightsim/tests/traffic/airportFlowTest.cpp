// A5: the airport flow: arrivals, departures and the pattern. One airport at the middle of the
// test country, flat ground at sea level; after every tick the records, the books and what may be
// seen from outside are checked.

#include <doctest/doctest.h>

#include <map>

#include "core/FlatTerrain.h"
#include "traffic/AirportFlow.h"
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

struct World {
    VectorNavDb db;
    FlatTerrain terrain;
    TrafficSystem system;
    AirportFlow flow;
    FieldRunways runways;
    Player player;
    FlowConditions conditions;
    double t = 0;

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
        system.configure({density, {}, {}}, db, terrain, shippedTypes());
        system.reset(player.view, seed, t);
        flow.configure(density, conditions, request, db, terrain);
        flow.reset(system, inputs(), seed);
        look();
    }
    void tick() {
        t += kTrafficTickS;
        player.step();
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
                if (j == i || !o.active() || o.cur.onGround || a.cur.onGround) continue;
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
                s.touchAndGoes, " touch and goes, ", s.brokenOff, " broken off");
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

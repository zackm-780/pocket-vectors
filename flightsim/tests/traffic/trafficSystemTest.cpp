#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "core/SyntheticNavDb.h"
#include "traffic/allocCounter.h"
#include "traffic/trafficFixture.h"

using namespace fsim;
using namespace fsim::traffic;
using namespace fsim::traffic::test;

namespace {

// A system over the grid with flat ground at sea level.
struct World {
    VectorNavDb db = gridNavDb();
    FlatTerrain terrain;
    // On the heap: the paths of the pool make it large.
    std::unique_ptr<TrafficSystem> system = std::make_unique<TrafficSystem>();

    explicit World(const TrafficOptions& options = normalOptions()) {
        system->configure(options, db, terrain, shippedTypes());
    }
};

// A straight 5 NM path at 100 kt, starting at a place.
TrafficPath shortPath(const LatLon& from, double altFt = 3000) {
    std::array<TrafficPathPoint, 2> pts{};
    pts[0] = {from.latDeg, from.lonDeg, altFt, 100};
    LatLon to;
    destinationPoint(from.latDeg, from.lonDeg, degToRad(90), nmToM(5), to.latDeg, to.lonDeg);
    pts[1] = {to.latDeg, to.lonDeg, altFt, 100};
    TrafficPath path;
    REQUIRE(path.build(pts.data(), 2, shippedTypes()[static_cast<size_t>(typeIndex("c172p"))], {}));
    return path;
}

// Strong enough to matter to a light aircraft.
TrafficOptions windy() {
    TrafficOptions o = normalOptions();
    o.wind.fromTrueDeg = 250;
    o.wind.kt = 45;
    return o;
}

// Some airport of the grid near the middle with the kind of runway asked for.
const Airport& fieldNear(const VectorNavDb& db, float lengthFt) {
    const Airport* best = nullptr;
    double bestNm = 1e9;
    for (const Airport& a : db.airports) {
        const double d = nmBetween(a.latDeg, a.lonDeg, kLat0Deg, kLon0Deg);
        if (a.runways.front().lengthFt == lengthFt && d < bestNm) {
            best = &a;
            bestNm = d;
        }
    }
    REQUIRE(best != nullptr);
    return *best;
}

const TrafficAircraft* find(const TrafficSystem& s, std::uint32_t id) {
    for (const TrafficAircraft& a : s.aircraft())
        if (a.id == id) return &a;
    return nullptr;
}

// A player that stays 6 NM beside an aircraft, 1,500 ft above it.
PlayerView beside(const TrafficAircraft& a) {
    Player p = flying({a.cur.latDeg, a.cur.lonDeg}, a.cur.altMslFt + 1500, a.cur.gsKt,
                      radToDeg(a.cur.trackTrueRad));
    destinationPoint(a.cur.latDeg, a.cur.lonDeg, a.cur.trackTrueRad + degToRad(90), nmToM(6),
                     p.view.latDeg, p.view.lonDeg);
    return p.view;
}

// Flat at sea level but for a block of high ground across one direction.
class RidgeTerrain : public FlatTerrain {
public:
    double latDeg = 0, lonDeg = 0, bearingTrueRad = 0;
    double fromM = 0, toM = 0;
    float ridgeM = 0;

    double alongM(double pLatDeg, double pLonDeg) const {
        const double d = greatCircleDistM(latDeg, lonDeg, pLatDeg, pLonDeg);
        const double b = initialBearingTrueRad(latDeg, lonDeg, pLatDeg, pLonDeg);
        return d * std::cos(b - bearingTrueRad);
    }
    float elevationM(double pLatDeg, double pLonDeg) const override {
        const double s = alongM(pLatDeg, pLonDeg);
        return s >= fromM && s <= toM ? ridgeM : 0.0f;
    }
};

// Ground at 2,000 ft with 11,000 ft mountains of 6 NM half-width, raised during a test: a cone, or a
// ridge of the same profile right across the way.
class MountainTerrain : public FlatTerrain {
public:
    static constexpr double kGroundFt = 2000, kPeakFt = 11000, kHalfNm = 6;
    struct Mountain {
        LatLon centre;
        double peakFt = kPeakFt;
    };
    bool ridge = false;
    double bearingTrueRad = 0;  // across which a ridge lies
    std::vector<Mountain> mountains;

    float elevationM(double latDeg, double lonDeg) const override {
        double ft = kGroundFt;
        for (const Mountain& m : mountains) {
            double nm = nmBetween(latDeg, lonDeg, m.centre.latDeg, m.centre.lonDeg);
            if (ridge)
                nm *= std::fabs(std::cos(
                    initialBearingTrueRad(m.centre.latDeg, m.centre.lonDeg, latDeg, lonDeg) -
                    bearingTrueRad));
            if (nm < kHalfNm)
                ft = std::max(ft, kGroundFt + (m.peakFt - kGroundFt) * (1 - nm / kHalfNm));
        }
        return static_cast<float>(ftToM(ft));
    }
};

struct MountainRun {
    bool jet = false;
    double tailKt = 0;
    double lowestFt = 1e9;       // over the surface below
    double lowestAheadFt = 1e9;  // over anything within 4.5 NM ahead
    int jumps = 0;               // ticks that moved or climbed more than the type can
    int levelParts = 0;          // times the climb stopped and went on
    double earlyNm = 0;          // the climb began this far before the last place it could
    double topFt = 0;
};

// Follows one aircraft of a fresh fill over a mountain peakNm ahead of it. `tail`: with a 45 kt wind
// behind it. `second`: once it is climbing, a higher one appears, just near enough to be due at once
// (the player then flies low enough for light aircraft only).
MountainRun flyAtMountain(std::uint32_t seed, double peakNm, bool ridge, bool tail, bool second) {
    VectorNavDb db = gridNavDb();
    MountainTerrain terrain;
    terrain.ridge = ridge;
    auto system = std::make_unique<TrafficSystem>();
    const Player player = flying(at(-10, -25), second ? 5000 : 7500, 100, 20);
    const auto pick = [&]() -> const TrafficAircraft& {
        system->reset(player.view, seed);
        REQUIRE(system->count() > 0);
        return system->aircraft()[static_cast<size_t>(seed) % static_cast<size_t>(system->count())];
    };
    TrafficOptions options = normalOptions();
    system->configure(options, db, terrain, shippedTypes());
    if (tail) {
        options.wind.fromTrueDeg =
            static_cast<float>(wrap360(radToDeg(pick().cur.trackTrueRad) + 180.0));
        options.wind.kt = 45;
        system->configure(options, db, terrain, shippedTypes());
    }
    const TrafficAircraft was = pick();
    const TrafficType type = system->type(was.typeIndex);
    MountainRun out;
    out.jet = type.jet();
    out.tailKt =
        -options.wind.kt * std::cos(degToRad(options.wind.fromTrueDeg) - was.cur.trackTrueRad);

    const LatLon start{was.cur.latDeg, was.cur.lonDeg};
    const auto ahead = [&](const LatLon& from, double trackRad, double nm) {
        LatLon p;
        destinationPoint(from.latDeg, from.lonDeg, trackRad, nmToM(nm), p.latDeg, p.lonDeg);
        return p;
    };
    const auto elevationFt = [&](const LatLon& p) {
        return mToFt(terrain.elevationM(p.latDeg, p.lonDeg));
    };
    terrain.bearingTrueRad = was.cur.trackTrueRad;
    terrain.mountains.push_back({ahead(start, was.cur.trackTrueRad, peakNm)});

    TrafficPose last = was.cur;
    double flownNm = 0, beganNm = -1;
    bool level = false;
    double endNm = peakNm + 8;
    for (long tick = 1; tick <= 40000 && flownNm < endNm; ++tick) {
        const TrafficAircraft* a = find(*system, was.id);
        REQUIRE(a != nullptr);
        system->tick(beside(*a), static_cast<double>(tick) * kTrafficTickS);
        a = find(*system, was.id);
        REQUIRE(a != nullptr);
        const LatLon here{a->cur.latDeg, a->cur.lonDeg};
        const double movedM = greatCircleDistM(last.latDeg, last.lonDeg, here.latDeg, here.lonDeg);
        const double riseFt = a->cur.altMslFt - last.altMslFt;
        if (movedM > ktToMps(a->cur.gsKt) * kTrafficTickS + 1.0 || riseFt < -0.01 ||
            riseFt > type.climbFpm / 600.0 + 0.01)
            ++out.jumps;
        flownNm += mToNm(movedM);
        last = a->cur;
        if (riseFt > 0.01) {
            if (beganNm < 0) beganNm = flownNm;
            if (level) ++out.levelParts;
            level = false;
        } else if (beganNm >= 0) {
            level = true;
        }
        out.lowestFt = std::min(out.lowestFt, a->cur.altMslFt - elevationFt(here));
        if (tick % 10 == 0)
            for (double nm = 0; nm <= 4.5; nm += 0.25)
                out.lowestAheadFt =
                    std::min(out.lowestAheadFt,
                             a->cur.altMslFt - elevationFt(ahead(here, a->cur.trackTrueRad, nm)));
        if (second && beganNm >= 0 && terrain.mountains.size() == 1 &&
            a->cur.altMslFt > was.cur.altMslFt + 2000) {
            // As near as a climb that goes on at the speed of 17,000 ft can still manage.
            const double peakFt = MountainTerrain::kPeakFt + 2000;
            const double gsKt = tasKtFromIas(type.cruiseKt, 17000) + out.tailKt;
            const double atNm =
                5.2 + (peakFt + 2000 - a->cur.altMslFt) / (type.climbFpm * 60.0 / (gsKt * 1.1));
            terrain.mountains.push_back({ahead(here, a->cur.trackTrueRad, atNm), peakFt});
            endNm = std::max(endNm, flownNm + atNm + 8);
        }
    }
    out.topFt = last.altMslFt;
    // The last place a climb could begin and still be 2,000 ft over everything 5 NM before it, at
    // the gradient up there.
    const double ftPerNm = type.climbFpm * 60.0 / (last.gsKt * 1.1);
    double latestNm = 1e9;
    for (double nm = 0; nm <= endNm; nm += 0.25) {
        const double needFt =
            elevationFt(ahead(start, was.cur.trackTrueRad, nm)) + 2000 - was.cur.altMslFt;
        if (needFt > 0) latestNm = std::min(latestNm, nm - 5.0 - needFt / ftPerNm);
    }
    if (beganNm >= 0) out.earlyNm = latestNm - beganNm;
    return out;
}

bool samePose(const TrafficPose& a, const TrafficPose& b) {
    return a.latDeg == b.latDeg && a.lonDeg == b.lonDeg && a.altMslFt == b.altMslFt &&
           a.headingTrueRad == b.headingTrueRad && a.pitchRad == b.pitchRad &&
           a.rollRad == b.rollRad && a.trackTrueRad == b.trackTrueRad && a.gsKt == b.gsKt &&
           a.vsFpm == b.vsFpm && a.gearDown == b.gearDown && a.onGround == b.onGround;
}

bool sameAircraft(const TrafficAircraft& a, const TrafficAircraft& b) {
    return a.id == b.id && a.typeIndex == b.typeIndex && std::strcmp(a.callSign, b.callSign) == 0 &&
           a.state == b.state && a.placed == b.placed && a.airportInactive == b.airportInactive &&
           samePose(a.prev, b.prev) && samePose(a.cur, b.cur) && a.pinnedUntilS == b.pinnedUntilS;
}

// A player standing on the field's first runway, then one on a 4 NM final of it: many jumps, and
// nothing may be put where they are about to be.
void checkRunwayStaysClear(World& w, const Airport& field) {
    const Runway& runway = field.runways.front();
    const Player onRunway = parkedAt(field);
    LatLon fix;
    destinationPoint(runway.thrLatDeg, runway.thrLonDeg, degToRad(runway.headingTrueDeg + 180.0),
                     nmToM(4), fix.latDeg, fix.lonDeg);
    const Player onFinal = flying(fix, runway.thrElevFt + mToFt(nmToM(4) * std::tan(degToRad(3))),
                                  70, runway.headingTrueDeg, -370);

    for (const Player& player : {onRunway, onFinal}) {
        CAPTURE(player.view.onGround);
        Rules rules(*w.system, w.db, w.terrain);
        for (std::uint32_t seed = 0; seed < 200; ++seed) {
            w.system->reset(player.view, seed);
            rules.afterReset(player.view);
        }
        CHECK_MESSAGE(rules.broken == 0, rules.first);
        CHECK(rules.created > 400);
    }
}

}  // namespace

TEST_CASE("traffic: the eviction order") {
    auto plane = [](TrafficState state, bool inactive = false, bool placed = false) {
        TrafficAircraft a;
        a.id = 1;
        a.state = state;
        a.airportInactive = inactive;
        a.placed = placed;
        return a;
    };
    const TrafficAircraft enroute = plane(TrafficState::Enroute);
    const TrafficAircraft inactive = plane(TrafficState::Arrival, true);
    const TrafficAircraft departure = plane(TrafficState::Departure);
    const TrafficAircraft pattern = plane(TrafficState::Pattern);
    const std::vector<TrafficAircraft> order{enroute, inactive, departure, pattern};
    for (size_t i = 0; i < order.size(); ++i) {
        CHECK(evictable(order[i]));
        for (size_t j = 0; j < order.size(); ++j) {
            CAPTURE(i);
            CAPTURE(j);
            if (i != j) CHECK(evictBefore(order[i], 6, order[j], 14) == (i < j));
        }
        CHECK(evictBefore(order[i], 14, order[i], 6));  // the farther first
        CHECK(!evictBefore(order[i], 6, order[i], 14));
        CHECK(!evictBefore(order[i], 6, order[i], 6));
    }
    for (const TrafficAircraft& never :
         {plane(TrafficState::Arrival), plane(TrafficState::Taxi), plane(TrafficState::Parked),
          plane(TrafficState::Enroute, false, true), TrafficAircraft{}}) {
        CHECK(!evictable(never));
        CHECK(!evictBefore(never, 14, pattern, 6));
        CHECK(evictBefore(pattern, 6, never, 14));
    }
}

TEST_CASE("traffic: a full pool makes room in the documented order") {
    TrafficOptions options = normalOptions();
    options.placed.push_back({"c172p", at(0, 13).latDeg, at(0, 13).lonDeg, 3000, 90, 0, 1e9});
    World w(options);
    TrafficSystem& s = *w.system;
    Player player = flying(at(0, 0), 3000, 0, 0);
    // Enroute traffic of its own would get in the way: only the placed one comes from the reset.
    PlayerView farAway = player.view;
    farAway.latDeg = 10;
    s.reset(farAway, 1);
    REQUIRE(s.count() == 1);

    const int c172 = typeIndex("c172p");
    auto put = [&](TrafficState state, double northNm, double eastNm = 0) {
        return s.add(state, c172, shortPath(at(eastNm, northNm)), 0, 0);
    };
    const std::uint32_t enroute7 = put(TrafficState::Enroute, 7);
    const std::uint32_t enroute14 = put(TrafficState::Enroute, 14);
    const std::uint32_t enrouteNear = put(TrafficState::Enroute, 3);
    const std::uint32_t inactive = put(TrafficState::Arrival, 8);
    const std::uint32_t departure9 = put(TrafficState::Departure, 9);
    const std::uint32_t departure6 = put(TrafficState::Departure, 6);
    const std::uint32_t pattern11 = put(TrafficState::Pattern, 11);
    const std::uint32_t patternPinned = put(TrafficState::Pattern, 12);
    put(TrafficState::Arrival, 10);
    put(TrafficState::Taxi, 10, 2);
    put(TrafficState::Parked, 10, -2);
    REQUIRE(s.count() == kMaxTraffic);
    CHECK(put(TrafficState::Pattern, 6) == 0);  // full
    s.setAirportInactive(inactive, true);
    s.pinUntil(patternPinned, 100);
    s.pinUntil(patternPinned, 50);  // never shortens

    const unsigned removedBefore = s.counters().removed;
    for (const std::uint32_t id :
         {enroute14, enroute7, inactive, departure9, departure6, pattern11}) {
        CAPTURE(id);
        REQUIRE(find(s, id) != nullptr);
        CHECK(s.makeRoom(player.view, 1));
        CHECK(find(s, id) == nullptr);
        CHECK(s.count() == kMaxTraffic - 1);
        CHECK(s.makeRoom(player.view, 1));  // a slot is free: nothing goes
        CHECK(s.count() == kMaxTraffic - 1);
        CHECK(put(TrafficState::Arrival, 10) != 0);
    }
    CHECK(s.counters().evicted == 6);
    CHECK(s.counters().removed == removedBefore + 6);
    CHECK(!s.makeRoom(player.view, 1));  // near, pinned, arriving, taxiing, parked or placed
    CHECK(find(s, enrouteNear) != nullptr);
    CHECK(find(s, patternPinned) != nullptr);
    // The pin runs out, and it can go.
    CHECK(s.makeRoom(player.view, 100));
    CHECK(find(s, patternPinned) == nullptr);
}

TEST_CASE("traffic: clear of the player and seen by the player") {
    const Player me = flying(at(0, 0), 5000, 100, 0);
    auto plane = [](const LatLon& p, double altFt, double gsKt, double trackDeg) {
        TrafficPose pose;
        pose.latDeg = p.latDeg;
        pose.lonDeg = p.lonDeg;
        pose.altMslFt = altFt;
        pose.gsKt = static_cast<float>(gsKt);
        pose.trackTrueRad = static_cast<float>(degToRad(trackDeg));
        return pose;
    };
    // Head on from 8 NM at 200 kt of closure: there within 3 minutes.
    CHECK(!clearOfPlayer(plane(at(0, 8), 5000, 100, 180), me.view, 180));
    CHECK(clearOfPlayer(plane(at(0, 8), 6000, 100, 180), me.view, 180));  // 1,000 ft is clear
    CHECK(!clearOfPlayer(plane(at(0, 8), 5990, 100, 180), me.view, 180));
    CHECK(clearOfPlayer(plane(at(0, 8), 5000, 100, 180), me.view, 60));   // not that soon
    CHECK(clearOfPlayer(plane(at(3, 8), 5000, 100, 180), me.view, 180));  // passing 3 NM off
    CHECK(clearOfPlayer(plane(at(0, 8), 5000, 100, 0), me.view, 180));    // same way, same speed
    CHECK(!clearOfPlayer(plane(at(1, 0), 5000, 100, 0), me.view, 180));   // alongside now
    CHECK(clearOfPlayer(plane(at(2.5, 0), 5000, 100, 0), me.view, 180));
    // A climbing player meets the aircraft above.
    Player climber = me;
    climber.view.vsFpm = 700;
    CHECK(clearOfPlayer(plane(at(0, 8), 7500, 100, 180), me.view, 180));
    CHECK(!clearOfPlayer(plane(at(0, 8), 7500, 100, 180), climber.view, 180));

    const float c172M = 10.9f, b747M = 64.5f;
    CHECK(wouldBeSeen(plane(at(0, 2), 5000, 0, 0), c172M, me.view));
    CHECK(!wouldBeSeen(plane(at(0, 4), 5000, 0, 0), c172M, me.view));  // under a pixel
    CHECK(wouldBeSeen(plane(at(0, 11), 5000, 0, 0), b747M, me.view));
    CHECK(!wouldBeSeen(plane(at(0, -2), 5000, 0, 0), c172M, me.view));    // behind
    CHECK(wouldBeSeen(plane(at(1.0, 1.0), 5000, 0, 0), c172M, me.view));  // 45 degrees off
    CHECK(!wouldBeSeen(plane(at(1.4, 1.0), 5000, 0, 0), c172M, me.view));
}

TEST_CASE("traffic: the bubble keeps its rules for every scripted player") {
    World w;
    struct Script {
        const char* name;
        Player player;
    };
    const std::vector<Script> scripts{{"parked", parkedAt(fieldNear(w.db, 3500))},
                                      {"circling", circling()},
                                      {"737 at FL330", crossing737()},
                                      {"straight C172", straightC172()},
                                      {"climbing C172", climbingC172()}};
    constexpr int kSeeds = 4;
    constexpr double kRunS = 1800;
    for (const Script& script : scripts) {
        CAPTURE(std::string(script.name));
        int created = 0, passed = 0;
        long ticks = 0, near = 0, any = 0;
        for (int seed = 1; seed <= kSeeds; ++seed) {
            CAPTURE(seed);
            Player player = script.player;
            Rules rules(*w.system, w.db, w.terrain);
            Flight flight{*w.system, rules, player};
            flight.reset(static_cast<std::uint32_t>(seed));
            flight.run(kRunS);
            CHECK_MESSAGE(rules.broken == 0, rules.first);
            CHECK(rules.created > 0);
            created += rules.created;
            passed += static_cast<int>(rules.passedWithin5.size());
            ticks += rules.ticks;
            near += rules.ticksWithin12;
            any += rules.ticksAny;
        }
        const double hours = kSeeds * kRunS / 3600.0;
        char line[200];
        std::snprintf(line, sizeof line,
                      "%s: %.0f aircraft an hour, one within 12 NM %.0f %% of the time, "
                      "%.0f an hour pass within 5 NM",
                      script.name, created / hours, 100.0 * near / ticks, passed / hours);
        MESSAGE(line);
        CHECK(any > ticks / 2);  // an aircraft present most of the time
        if (std::strcmp(script.name, "parked") == 0) CHECK(passed > 0);
    }
}

TEST_CASE("traffic: a light density keeps to its smaller limits") {
    World w(normalOptions(TrafficDensity::Light));
    CHECK(w.system->poolLimit() == 6);
    CHECK(w.system->enrouteLimit() == 2);
    Player player = circling();
    Rules rules(*w.system, w.db, w.terrain);
    Flight flight{*w.system, rules, player};
    flight.reset(5);
    CHECK(w.system->count() == 2);
    flight.run(1800);
    CHECK_MESSAGE(rules.broken == 0, rules.first);
    CHECK(rules.created > 2);
}

TEST_CASE("traffic: the bubble keeps its rules in a strong wind") {
    World w(windy());
    for (const Player& script : {circling(), crossing737(), straightC172()}) {
        Player player = script;
        Rules rules(*w.system, w.db, w.terrain);
        Flight flight{*w.system, rules, player};
        flight.reset(8);
        flight.run(3600);
        CHECK_MESSAGE(rules.broken == 0, rules.first);
        CHECK(rules.created > 15);
        CHECK(rules.ticksAny > rules.ticks / 2);
    }
}

TEST_CASE("traffic: filling after a jump") {
    World w;
    Rules rules(*w.system, w.db, w.terrain);
    Player player = flying(at(4, 7), 4000, 110, 60);
    for (std::uint32_t seed = 0; seed < 200; ++seed) {
        CAPTURE(seed);
        w.system->reset(player.view, seed);
        rules.afterReset(player.view);
        CHECK(w.system->count() == kMaxEnroute);
        CHECK(w.system->counters().created == kMaxEnroute);
        CHECK(w.system->counters().removed == 0);
    }
    CHECK_MESSAGE(rules.broken == 0, rules.first);
}

TEST_CASE("traffic: nobody on the player's runway or final after a jump") {
    World w;
    checkRunwayStaysClear(w, fieldNear(w.db, 3500));
}

TEST_CASE("traffic: nobody on the runway or final of a strip too short for traffic") {
    World w;
    w.db.add("S15", at(14, 14));
    addRunway(w.db.airports.back(), 240, 1500, false);
    w.system->configure(normalOptions(), w.db, w.terrain, shippedTypes());
    checkRunwayStaysClear(w, w.db.airports.back());
}

TEST_CASE("traffic: nothing appears in flight on the player's runway or final") {
    World w;
    // A long runway well above the ground around it: enroute heights reach down to its final.
    w.db.add("H01", at(14, 14));
    w.db.airports.back().elevFt = 3000;
    addRunway(w.db.airports.back(), 240, 13000, true);
    w.system->configure(normalOptions(), w.db, w.terrain, shippedTypes());
    const Runway& runway = w.db.airports.back().runways.front();

    // At one end of it, and far out on a long final: from both, the ring new aircraft appear in
    // takes in part of what has to stay free.
    Player atEnd = parkedAt(w.db.airports.back());
    atEnd.view.latDeg = runway.thrLatDeg;
    atEnd.view.lonDeg = runway.thrLonDeg;
    LatLon fix;
    destinationPoint(runway.thrLatDeg, runway.thrLonDeg, degToRad(runway.headingTrueDeg + 180.0),
                     nmToM(9.5), fix.latDeg, fix.lonDeg);
    const Player onFinal = flying(fix, runway.thrElevFt + mToFt(nmToM(9.5) * std::tan(degToRad(3))),
                                  70, runway.headingTrueDeg, -370);

    for (const Player& start : {atEnd, onFinal}) {
        CAPTURE(start.view.onGround);
        Rules rules(*w.system, w.db, w.terrain);
        Player player = start;
        Flight flight{*w.system, rules, player};
        for (std::uint32_t seed = 0; seed < 100; ++seed) {
            player = start;
            flight.reset(seed);
            for (int minute = 0; minute < 15; ++minute) {
                player = start;  // back to where it was: it never gets to the runway
                flight.run(60);
            }
        }
        CHECK_MESSAGE(rules.broken == 0, rules.first);
        CHECK(rules.created > 700);  // 400 of them from the resets
    }
}

TEST_CASE("traffic: a pinned aircraft stays past 15 NM until the pin runs out") {
    World w;
    TrafficSystem& s = *w.system;
    Player player = flying(at(0, 0), 3000, 0, 0);
    s.reset(player.view, 1);
    REQUIRE(s.count() > 0);
    std::uint32_t id = 0;
    for (const TrafficAircraft& a : s.aircraft())
        if (a.active()) id = a.id;
    s.pinUntil(id, 60.05);
    const Player away = flying(at(0, -60), 3000, 0, 0);
    for (int tick = 1; tick <= 600; ++tick) s.tick(away.view, tick * kTrafficTickS);
    const TrafficAircraft* a = find(s, id);
    REQUIRE(a != nullptr);
    CHECK(nmBetween(a->cur.latDeg, a->cur.lonDeg, away.view.latDeg, away.view.lonDeg) > 15);
    s.tick(away.view, 601 * kTrafficTickS);
    CHECK(find(s, id) == nullptr);
}

TEST_CASE("traffic: a smaller database leaves no airport of the old one in use") {
    const VectorNavDb big = gridNavDb();
    VectorNavDb small;
    for (const LatLon& p : {at(-33, 4), at(71, -12), at(-9, -93)}) {
        small.add("S" + std::to_string(small.airports.size()), p);
        addRunway(small.airports.back(), 35, 10000, true);
    }
    const FlatTerrain terrain;
    auto system = std::make_unique<TrafficSystem>();
    // Whether the line of its track goes through an airport of the small database.
    const auto fromSmall = [&small](const TrafficAircraft& a) {
        for (const Airport& f : small.airports) {
            const double brgRad =
                initialBearingTrueRad(a.cur.latDeg, a.cur.lonDeg, f.latDeg, f.lonDeg);
            const double offRad = std::fabs(wrapPi(brgRad - a.cur.trackTrueRad));
            if (std::min(offRad, kPi - offRad) < degToRad(0.5) ||
                nmBetween(a.cur.latDeg, a.cur.lonDeg, f.latDeg, f.lonDeg) < 1)
                return true;
        }
        return false;
    };
    int jets = 0, strangers = 0;
    for (std::uint32_t seed = 1; seed <= 10; ++seed) {
        // At 8,000 ft both lists of airports are made.
        Player player = flying(at(0, 0), 8000, 0, 0);
        system->configure(normalOptions(), big, terrain, shippedTypes());
        system->reset(player.view, seed);
        // Low down the reset makes only the one for light aircraft; the other one comes later.
        player.view.altMslFt = 3000;
        system->configure(normalOptions(), small, terrain, shippedTypes());
        system->reset(player.view, seed);
        player.view.altMslFt = 8000;
        for (int tick = 1; tick <= 18000; ++tick) {
            system->tick(player.view, tick * kTrafficTickS);
            if (tick % 100 != 0) continue;
            for (const TrafficAircraft& a : system->aircraft()) {
                if (!a.active()) continue;
                jets += system->type(a.typeIndex).jet() ? 1 : 0;
                strangers += fromSmall(a) ? 0 : 1;
            }
        }
    }
    CHECK(jets > 100);
    CHECK(strangers == 0);
}

TEST_CASE("traffic: a short route with the player halfway is not taken") {
    // Two airports 27 NM apart and nothing else: neither end is 15 NM from a player between them,
    // so the lines go through one airport, and through the other only by chance.
    VectorNavDb db;
    for (const double eastNm : {-13.5, 13.5}) {
        db.add("R" + std::to_string(db.airports.size()), at(0, eastNm));
        addRunway(db.airports.back(), 90, 3500, true);
    }
    const FlatTerrain terrain;
    auto system = std::make_unique<TrafficSystem>();
    system->configure(normalOptions(), db, terrain, shippedTypes());
    const Player player = flying(at(0, 0), 3000, 100, 0);
    int made = 0, throughBoth = 0;
    for (std::uint32_t seed = 0; seed < 100; ++seed) {
        system->reset(player.view, seed);
        for (const TrafficAircraft& a : system->aircraft()) {
            if (!a.active()) continue;
            ++made;
            bool both = true;
            for (const Airport& f : db.airports) {
                const double brgRad =
                    initialBearingTrueRad(a.cur.latDeg, a.cur.lonDeg, f.latDeg, f.lonDeg);
                const double offRad = std::fabs(wrapPi(brgRad - a.cur.trackTrueRad));
                both = both && (std::min(offRad, kPi - offRad) < degToRad(0.5) ||
                                nmBetween(a.cur.latDeg, a.cur.lonDeg, f.latDeg, f.lonDeg) < 1);
            }
            throughBoth += both ? 1 : 0;
        }
    }
    CHECK(made > 300);
    CHECK(throughBoth * 10 < made);
}

TEST_CASE("traffic: the same seed gives the same traffic") {
    World a, b, c;
    Player pa = circling(), pb = circling(), pc = circling();
    a.system->reset(pa.view, 42);
    b.system->reset(pb.view, 42);
    c.system->reset(pc.view, 43);
    long differsFromB = 0, differsFromC = 0;
    for (long tick = 1; tick <= 18000; ++tick) {
        const double t = static_cast<double>(tick) * kTrafficTickS;
        pa.step();
        pb.step();
        pc.step();
        a.system->tick(pa.view, t);
        b.system->tick(pb.view, t);
        c.system->tick(pc.view, t);
        for (size_t i = 0; i < kMaxTraffic; ++i) {
            differsFromB += sameAircraft(a.system->aircraft()[i], b.system->aircraft()[i]) ? 0 : 1;
            differsFromC += sameAircraft(a.system->aircraft()[i], c.system->aircraft()[i]) ? 0 : 1;
        }
    }
    CHECK(differsFromB == 0);
    CHECK(differsFromC > 0);
    CHECK(a.system->counters().created > 4);
}

TEST_CASE("traffic: enroute traffic stays clear of the player's path") {
    for (const int variant : {0, 1, 2}) {
        const bool climbing = variant == 1;
        CAPTURE(variant);
        World w(variant == 2 ? windy() : normalOptions());
        int broken = 0, seen = 0;
        for (std::uint32_t seed = 0; seed < 100; ++seed) {
            Player player =
                climbing ? flying(at(-8, 3), 1500, 90, 75, 700) : flying(at(-8, 3), 5500, 110, 75);
            w.system->reset(player.view, seed);
            std::array<std::uint32_t, kMaxTraffic> ids{};
            std::array<double, kMaxTraffic> born{};
            for (long tick = 0; tick <= 3600; ++tick) {
                const double t = static_cast<double>(tick) * kTrafficTickS;
                if (tick > 0) {
                    player.step();
                    w.system->tick(player.view, t);
                }
                for (size_t i = 0; i < kMaxTraffic; ++i) {
                    const TrafficAircraft& a = w.system->aircraft()[i];
                    if (!a.active()) continue;
                    if (ids[i] != a.id) {
                        ids[i] = a.id;
                        born[i] = t;
                        ++seen;
                    }
                    if (t - born[i] > kSeparationS) continue;
                    const double d = nmBetween(a.cur.latDeg, a.cur.lonDeg, player.view.latDeg,
                                               player.view.lonDeg);
                    const double dzFt = std::fabs(a.cur.altMslFt - player.view.altMslFt);
                    if (d < kSeparationNm - 0.01 && dzFt < kSeparationFt - 1) ++broken;
                }
            }
        }
        CHECK(broken == 0);
        CHECK(seen > 300);
    }
}

TEST_CASE("traffic: high ground all round, and no climb while a new one must stay clear") {
    // A rim of 14,000 ft round the player, its foot far enough out for climbs to fall due after the
    // 3 minutes for many, and at once for others.
    class Rim : public FlatTerrain {
    public:
        double footNm = 0;
        float elevationM(double latDeg, double lonDeg) const override {
            const double outNm = nmBetween(latDeg, lonDeg, kLat0Deg, kLon0Deg) - footNm;
            return static_cast<float>(ftToM(2000 + 12000 * std::clamp(outNm / 4, 0.0, 1.0)));
        }
    };
    const VectorNavDb db = gridNavDb();
    Rim rim;
    auto system = std::make_unique<TrafficSystem>();
    int seen = 0, early = 0, later = 0, broken = 0;
    for (const double footNm : {28.0, 34.0, 40.0}) {
        rim.footNm = footNm;
        system->configure(normalOptions(), db, rim, shippedTypes());
        for (std::uint32_t seed = 0; seed < 40; ++seed) {
            Player player = flying(at(0, 0), 3000 + (seed * 613) % 6000, 110, (seed * 37) % 360);
            system->reset(player.view, seed);
            std::array<TrafficAircraft, kMaxTraffic> born = system->aircraft();
            for (const TrafficAircraft& a : born) seen += a.active() ? 1 : 0;
            std::array<bool, kMaxTraffic> climbed{};
            for (long tick = 1; tick <= 3600; ++tick) {
                player.step();
                system->tick(player.view, static_cast<double>(tick) * kTrafficTickS);
                const bool first = static_cast<double>(tick) * kTrafficTickS <= kSeparationS;
                for (size_t i = 0; i < kMaxTraffic; ++i) {
                    const TrafficAircraft& a = system->aircraft()[i];
                    if (!born[i].active() || a.id != born[i].id) continue;
                    if (!climbed[i] && a.cur.altMslFt > born[i].cur.altMslFt + 1) {
                        climbed[i] = true;
                        ++(first ? early : later);
                    }
                    if (first &&
                        nmBetween(a.cur.latDeg, a.cur.lonDeg, player.view.latDeg,
                                  player.view.lonDeg) < kSeparationNm - 0.01 &&
                        std::fabs(a.cur.altMslFt - player.view.altMslFt) < kSeparationFt - 1)
                        ++broken;
                }
            }
        }
    }
    CHECK(seen > 300);
    CHECK(later > 30);
    CHECK(early == 0);
    CHECK(broken == 0);
}

TEST_CASE("traffic: high ground") {
    SUBCASE("there from the start: aircraft are created above it") {
        VectorNavDb db = gridNavDb();
        RidgeTerrain ridge;
        ridge.latDeg = kLat0Deg;
        ridge.lonDeg = kLon0Deg;
        ridge.fromM = nmToM(6);
        ridge.toM = nmToM(14);
        ridge.ridgeM = static_cast<float>(ftToM(3000));
        auto system = std::make_unique<TrafficSystem>();
        system->configure(normalOptions(), db, ridge, shippedTypes());
        Player player = circling();
        Rules rules(*system, db, ridge);
        Flight flight{*system, rules, player};
        int low = 0;
        for (std::uint32_t seed = 1; seed <= 4; ++seed) {
            flight.reset(seed);
            for (int s = 0; s < 900; ++s) {
                flight.run(1);
                for (const TrafficAircraft& a : system->aircraft())
                    if (a.active() &&
                        a.cur.altMslFt < mToFt(ridge.elevationM(a.cur.latDeg, a.cur.lonDeg)) + 500)
                        ++low;
            }
        }
        CHECK_MESSAGE(rules.broken == 0, rules.first);
        CHECK(rules.created > 10);
        CHECK(low == 0);
    }
    SUBCASE("found ahead: an aircraft climbs before it, without a step") {
        int climbs = 0;
        for (std::uint32_t seed = 1; seed <= 20; ++seed) {
            CAPTURE(seed);
            VectorNavDb db = gridNavDb();
            RidgeTerrain ridge;
            auto system = std::make_unique<TrafficSystem>();
            system->configure(seed % 2 == 0 ? windy() : normalOptions(), db, ridge, shippedTypes());
            system->reset(straightC172().view, seed);
            REQUIRE(system->count() > 0);
            const TrafficAircraft* first = nullptr;
            for (const TrafficAircraft& a : system->aircraft())
                if (a.active()) {
                    first = &a;
                    break;
                }
            const TrafficAircraft was = *first;
            const TrafficType type = system->type(was.typeIndex);
            const double startFt = was.cur.altMslFt;
            // 20 NM ahead of it, a little above its height.
            ridge.latDeg = was.cur.latDeg;
            ridge.lonDeg = was.cur.lonDeg;
            ridge.bearingTrueRad = was.cur.trackTrueRad;
            ridge.fromM = nmToM(20);
            ridge.toM = nmToM(45);
            const double ridgeFt = startFt + 500;
            ridge.ridgeM = static_cast<float>(ftToM(ridgeFt));

            double lowestOverFt = 1e9, topFt = startFt;
            bool climbed = false;
            int broken = 0;
            TrafficPose last = was.cur;
            for (long tick = 1; tick <= 24000; ++tick) {
                const TrafficAircraft* a = find(*system, was.id);
                REQUIRE(a != nullptr);
                system->tick(beside(*a), static_cast<double>(tick) * kTrafficTickS);
                a = find(*system, was.id);
                REQUIRE(a != nullptr);
                const double movedM =
                    greatCircleDistM(last.latDeg, last.lonDeg, a->cur.latDeg, a->cur.lonDeg);
                const double riseFt = a->cur.altMslFt - last.altMslFt;
                if (movedM > ktToMps(a->cur.gsKt) * kTrafficTickS + 1.0) ++broken;
                if (riseFt > type.climbFpm / 600.0 + 0.01 || riseFt < -0.01) ++broken;
                last = a->cur;
                topFt = std::max(topFt, a->cur.altMslFt);
                const double s = ridge.alongM(a->cur.latDeg, a->cur.lonDeg);
                if (s >= ridge.fromM && s <= ridge.toM)
                    lowestOverFt = std::min(lowestOverFt, a->cur.altMslFt - ridgeFt);
                climbed = climbed || a->cur.altMslFt >= ridgeFt + 1999.9;
                if (climbed && s >= ridge.fromM - nmToM(5) && s <= ridge.toM &&
                    a->cur.altMslFt < ridgeFt + 1999.9)
                    ++broken;
            }
            CHECK(broken == 0);
            CHECK(climbed);
            CHECK(lowestOverFt >= 500);
            CHECK(topFt <= ridgeFt + 4000);  // no higher than it has to
            ++climbs;
        }
        CHECK(climbs == 20);
    }
    SUBCASE("an 11,000 ft mountain several climb steps up") {
        for (const bool ridge : {false, true})
            for (const bool tail : {false, true})
                for (const double peakNm : {45.0, 65.0}) {
                    CAPTURE(ridge);
                    CAPTURE(tail);
                    CAPTURE(peakNm);
                    int light = 0, jets = 0;
                    for (std::uint32_t seed = 1; seed <= 24; ++seed) {
                        CAPTURE(seed);
                        const MountainRun r = flyAtMountain(seed, peakNm, ridge, tail, false);
                        (r.jet ? jets : light)++;
                        if (tail) CHECK(r.tailKt > 35);
                        CHECK(r.jumps == 0);
                        CHECK(r.levelParts == 0);
                        CHECK(r.lowestFt >= 1900);
                        CHECK(r.topFt >= MountainTerrain::kPeakFt + 1999.9);
                        CHECK(r.topFt <= MountainTerrain::kPeakFt + 4000);
                        // First seen at the far end of the look: in time by the rule, not early.
                        if (peakNm > 55) {
                            CHECK(r.lowestAheadFt >= 1900);
                            CHECK(r.earlyNm <= 10);
                        }
                    }
                    CHECK(light >= 8);
                    CHECK(jets >= 8);
                }
    }
    SUBCASE("a higher one found while climbing: the climb just goes on") {
        for (std::uint32_t seed = 1; seed <= 20; ++seed) {
            CAPTURE(seed);
            const MountainRun r = flyAtMountain(seed, 45, true, seed % 2 == 0, true);
            CHECK(r.jumps == 0);
            CHECK(r.levelParts == 0);
            CHECK(r.lowestFt >= 1900);
            CHECK(r.topFt >= MountainTerrain::kPeakFt + 2000 + 1999.9);
        }
    }
    SUBCASE("too high to climb over further on: not created") {
        // A wall all round, further off than the 35 NM that must be below a new aircraft.
        class Wall : public FlatTerrain {
        public:
            float elevationM(double latDeg, double lonDeg) const override {
                return nmBetween(latDeg, lonDeg, kLat0Deg, kLon0Deg) > 48
                           ? static_cast<float>(ftToM(60000))  // no type climbs that
                           : 0.0f;
            }
        };
        const VectorNavDb db = gridNavDb();
        const Wall wall;
        auto system = std::make_unique<TrafficSystem>();
        system->configure(normalOptions(), db, wall, shippedTypes());
        const Player player = flying(at(0, 0), 3000, 100, 0);
        int made = 0, towardWall = 0;
        for (std::uint32_t seed = 0; seed < 200; ++seed) {
            system->reset(player.view, seed);
            for (const TrafficAircraft& a : system->aircraft()) {
                if (!a.active()) continue;
                ++made;
                LatLon p;
                destinationPoint(a.cur.latDeg, a.cur.lonDeg, a.cur.trackTrueRad, nmToM(54),
                                 p.latDeg, p.lonDeg);
                if (wall.elevationM(p.latDeg, p.lonDeg) > 0) ++towardWall;
            }
        }
        CHECK(made > 100);
        CHECK(towardWall == 0);
    }
}

TEST_CASE("traffic: the sea, far from anywhere, and no airports at all") {
    FlatTerrain sea;
    auto system = std::make_unique<TrafficSystem>();
    auto run = [&](Player player, int seconds) {
        system->reset(player.view, 3);
        int most = system->count();
        for (int tick = 1; tick <= seconds * 10; ++tick) {
            player.step();
            system->tick(player.view, tick * kTrafficTickS);
            most = std::max(most, system->count());
        }
        return most;
    };
    SUBCASE("400 NM from the nearest airport") {
        VectorNavDb db = gridNavDb();
        system->configure(normalOptions(), db, sea, shippedTypes());
        CHECK(run(flying(at(-520, 0), 3500, 100, 270), 600) == 0);  // no light traffic out here
        // Jets still fly along lines from the far airports.
        CHECK(run(flying(at(-520, 0), 33000, 440, 270), 600) > 0);
    }
    SUBCASE("an empty database") {
        VectorNavDb db;
        system->configure(normalOptions(), db, sea, shippedTypes());
        CHECK(system->enabled());
        CHECK(run(circling(), 600) == 0);
        CHECK(run(crossing737(), 600) == 0);
    }
    SUBCASE("a single airport, the synthetic one") {
        SyntheticNavDb db;
        system->configure(normalOptions(), db, sea, shippedTypes());
        Player player = flying({SyntheticNavDb::kLatDeg, SyntheticNavDb::kLonDeg}, 2000, 0, 90);
        player.view.onGround = true;
        CHECK(run(player, 1800) > 0);
        CHECK(system->counters().created > 4);
    }
    SUBCASE("XTST is left out of a pack with other airports") {
        VectorNavDb db;
        db.add(SyntheticNavDb::kIdent, at(0, 0));
        addRunway(db.airports.back(), 90, 10000, true);
        db.add("KFAR", at(600, 600));
        addRunway(db.airports.back(), 90, 10000, true);
        system->configure(normalOptions(), db, sea, shippedTypes());
        CHECK(run(circling(), 120) == 0);
    }
}

TEST_CASE("traffic: scenario aircraft fly their line and go when their time is up") {
    TrafficOptions options;  // Off: only the placed ones
    options.wind.fromTrueDeg = 0;
    options.wind.kt = 30;
    const LatLon start = at(30, 30);  // outside every ring
    options.placed.push_back({"C172P", start.latDeg, start.lonDeg, 4500, 90, 100, 60});
    options.placed.push_back({"nothing", start.latDeg, start.lonDeg, 4500, 90, 100, 60});
    options.placed.push_back({"737", at(1, 0).latDeg, at(1, 0).lonDeg, 0, 270, 0, 30});
    World w(options);
    TrafficSystem& s = *w.system;
    CHECK(s.enabled());
    const Player player = flying(at(0, 0), 3000, 0, 0);
    s.reset(player.view, 1);
    REQUIRE(s.count() == 2);  // the unknown type is skipped
    const TrafficAircraft& flyer = s.aircraft()[0];
    const TrafficAircraft& parked = s.aircraft()[1];
    CHECK(flyer.placed);
    CHECK(flyer.cur.gearDown);  // fixed gear
    CHECK(parked.cur.onGround);
    CHECK(parked.cur.gearDown);
    const std::uint32_t id = flyer.id;
    s.pinUntil(id, 1000);

    for (int tick = 1; tick <= 700; ++tick) {
        const double t = tick * kTrafficTickS;
        s.tick(player.view, t);
        CHECK(s.count() == (tick < 300 ? 2 : tick < 600 ? 1 : 0));
        if (tick >= 600) continue;
        const TrafficPose& p = flyer.cur;
        CHECK(p.altMslFt == 4500);
        CHECK(p.rollRad == 0);
        CHECK(p.vsFpm == 0);
        CHECK(p.gsKt == 100);
        CHECK(nmBetween(start.latDeg, start.lonDeg, p.latDeg, p.lonDeg) ==
              doctest::Approx(100.0 * t / 3600.0).epsilon(1e-6));
        CHECK(radToDeg(p.trackTrueRad) == doctest::Approx(90).epsilon(0.001));
        // Wind from the north: the nose points north of the track.
        CHECK(radToDeg(p.headingTrueRad) == doctest::Approx(90 - 16.7).epsilon(0.01));
        if (tick < 300) {
            CHECK(parked.cur.latDeg == at(1, 0).latDeg);
            CHECK(radToDeg(parked.cur.headingTrueRad) == doctest::Approx(270));
        }
    }

    SUBCASE("twelve at once, over the light limit") {
        TrafficOptions many = normalOptions(TrafficDensity::Light);
        for (int i = 0; i < 14; ++i)
            many.placed.push_back({"c172p", at(i, 20).latDeg, at(i, 20).lonDeg, 4500, 0, 0, 60});
        s.configure(many, w.db, w.terrain, shippedTypes());
        s.reset(player.view, 1);
        CHECK(s.count() == kMaxTraffic);
        s.tick(player.view, 0.1);
        CHECK(s.count() == kMaxTraffic);
        CHECK(!s.makeRoom(player.view, 0.1));
    }
}

TEST_CASE("traffic: events") {
    World w;
    TrafficSystem& s = *w.system;
    PlayerView nowhere = flying(at(0, 0), 3000, 0, 0).view;
    nowhere.latDeg = 10;  // no traffic of its own from the reset
    s.reset(nowhere, 1);
    std::uint32_t one = 0, two = 0;
    TrafficEvent e;
    CHECK(!s.nextEvent(one, e));

    const std::uint32_t id =
        s.add(TrafficState::Arrival, typeIndex("c172p"), shortPath(at(0, 8)), 0, 1.0);
    REQUIRE(id != 0);
    s.setState(id, TrafficState::Pattern, 2.0);
    s.setState(id, TrafficState::Pattern, 2.5);  // no change, no event
    REQUIRE(s.nextEvent(one, e));
    CHECK(e.kind == TrafficEventKind::Created);
    CHECK(e.id == id);
    CHECK(e.state == TrafficState::Arrival);
    CHECK(e.simTimeS == 1.0);
    CHECK(e.pose.latDeg == doctest::Approx(at(0, 8).latDeg));
    REQUIRE(s.nextEvent(one, e));
    CHECK(e.kind == TrafficEventKind::StateChanged);
    CHECK(e.state == TrafficState::Pattern);
    CHECK(e.fromState == TrafficState::Arrival);
    CHECK(!s.nextEvent(one, e));
    REQUIRE(s.nextEvent(two, e));  // a second reader, from the start
    CHECK(e.kind == TrafficEventKind::Created);

    // Overrun: only the last kEventRing are left.
    for (int i = 0; i < 40; ++i)
        s.setState(id, i % 2 == 0 ? TrafficState::Taxi : TrafficState::Parked, 3.0 + i);
    int read = 0;
    double firstS = 0;
    while (s.nextEvent(one, e)) {
        if (read++ == 0) firstS = e.simTimeS;
    }
    CHECK(read == TrafficSystem::kEventRing);
    CHECK(firstS == 3.0 + 40 - TrafficSystem::kEventRing);

    s.add(TrafficState::Taxi, typeIndex("c172p"), shortPath(at(0, 9)), 0, 50);
    while (s.nextEvent(one, e)) {
    }
    s.reset(nowhere, 2, 60);
    int removed = 0;
    while (s.nextEvent(one, e)) {
        CHECK(e.kind == TrafficEventKind::Removed);
        CHECK(e.simTimeS == 60);
        ++removed;
    }
    CHECK(removed == 2);
    CHECK(s.count() == 0);
    CHECK(s.counters().removed == 0);
    // Ids are never used again.
    CHECK(s.add(TrafficState::Taxi, typeIndex("c172p"), shortPath(at(0, 9)), 0, 61) == id + 2);
}

TEST_CASE("traffic: off means off") {
    World w(normalOptions(TrafficDensity::Off));
    CHECK(!w.system->enabled());
    Player player = circling();
    w.system->reset(player.view, 1);
    for (int tick = 1; tick <= 600; ++tick) {
        player.step();
        w.system->tick(player.view, tick * kTrafficTickS);
    }
    CHECK(w.system->count() == 0);
    CHECK(w.system->counters().created == 0);
}

TEST_CASE("traffic: a flight longer than a path goes on without a jump") {
    bool wind = false;
    SUBCASE("calm") {}
    SUBCASE("in a strong wind") {
        wind = true;
    }
    World w(wind ? windy() : normalOptions());
    TrafficSystem& s = *w.system;
    s.reset(straightC172().view, 11);
    REQUIRE(s.count() > 0);
    TrafficAircraft was;
    for (const TrafficAircraft& a : s.aircraft())
        if (a.active()) {
            was = a;
            break;
        }
    const std::uint32_t id = was.id;
    double flownM = 0;
    int jumps = 0, turns = 0;
    for (long tick = 1; tick <= 108000; ++tick) {  // 3 hours
        const TrafficAircraft* a = find(s, id);
        REQUIRE(a != nullptr);
        was = *a;
        s.tick(beside(*a), static_cast<double>(tick) * kTrafficTickS);
        a = find(s, id);
        REQUIRE(a != nullptr);
        const double movedM =
            greatCircleDistM(was.cur.latDeg, was.cur.lonDeg, a->cur.latDeg, a->cur.lonDeg);
        flownM += movedM;
        if (movedM > ktToMps(a->cur.gsKt) * kTrafficTickS + 1.0 ||
            movedM < ktToMps(a->cur.gsKt) * kTrafficTickS - 1.0 ||
            a->cur.altMslFt != was.cur.altMslFt)
            ++jumps;
        if (std::fabs(wrapPi(a->cur.trackTrueRad - was.cur.trackTrueRad)) > degToRad(1)) ++turns;
    }
    CHECK(mToNm(flownM) > 150);  // several paths' worth, into the wind too
    CHECK(jumps == 0);
    CHECK(turns == 0);
}

TEST_CASE("traffic: nothing is allocated after configure") {
    World w;
    Player player = circling();
    Player fast = crossing737();
    const std::size_t before = fsim::test::allocationCount();
    w.system->reset(player.view, 9);
    for (long tick = 1; tick <= 18000; ++tick) {
        player.step();
        w.system->tick(player.view, static_cast<double>(tick) * kTrafficTickS);
    }
    w.system->reset(fast.view, 10);
    for (long tick = 1; tick <= 6000; ++tick) {
        fast.step();
        w.system->tick(fast.view, static_cast<double>(tick) * kTrafficTickS);
    }
    const std::size_t after = fsim::test::allocationCount();
    CHECK(after == before);
    CHECK(w.system->counters().created > 0);
    // The counter does count.
    std::vector<int>* v = new std::vector<int>(100);
    CHECK(fsim::test::allocationCount() > after);
    delete v;
}

// ---- A5: driven aircraft ------------------------------------------------------------------------

namespace {

TrafficPose flyingPose(const LatLon& at, double altFt, double trackDeg, double gsKt) {
    TrafficPose p;
    p.latDeg = at.latDeg;
    p.lonDeg = at.lonDeg;
    p.altMslFt = altFt;
    p.trackTrueRad = p.headingTrueRad = static_cast<float>(degToRad(trackDeg));
    p.gsKt = static_cast<float>(gsKt);
    p.gearDown = true;
    return p;
}

// One tick further along its track.
TrafficPose onward(TrafficPose p) {
    destinationPoint(p.latDeg, p.lonDeg, p.trackTrueRad, ktToMps(p.gsKt) * kTrafficTickS, p.latDeg,
                     p.lonDeg);
    p.altMslFt += p.vsFpm / 60.0 * kTrafficTickS;
    return p;
}

bool exactly(const TrafficPose& a, const TrafficPose& b) {
    return a.latDeg == b.latDeg && a.lonDeg == b.lonDeg && a.altMslFt == b.altMslFt &&
           a.trackTrueRad == b.trackTrueRad && a.headingTrueRad == b.headingTrueRad &&
           a.gsKt == b.gsKt && a.vsFpm == b.vsFpm && a.gearDown == b.gearDown &&
           a.onGround == b.onGround;
}

// No airports, so no traffic of its own.
struct Empty {
    VectorNavDb db;
    FlatTerrain terrain;
    std::unique_ptr<TrafficSystem> system = std::make_unique<TrafficSystem>();
    Player player = flying(at(0, 0), 3000, 100, 90);
    double tS = 0;
    long ticks = 0;

    explicit Empty(TrafficDensity density = TrafficDensity::Normal) {
        system->configure(normalOptions(density), db, terrain, shippedTypes());
        system->reset(player.view, 1);
    }
    void step() {
        player.step();
        tS = static_cast<double>(++ticks) * kTrafficTickS;
        system->tick(player.view, tS);
    }
    const TrafficAircraft& ac(int i = 0) const {
        return system->aircraft()[static_cast<size_t>(i)];
    }
};

}  // namespace

TEST_CASE("traffic: a driven aircraft goes where it is driven, however far, until removed") {
    Empty w;
    TrafficPose p = flyingPose(at(0, 14), 6000, 0, 200);
    const std::uint32_t id =
        w.system->addDriven(TrafficState::Departure, typeIndex("737"), p, w.tS);
    REQUIRE(id != 0);
    CHECK(w.system->slotOf(id) == 0);
    std::size_t allocations = 0;
    for (int i = 0; i < 600; ++i) {  // past 17 NM
        const TrafficPose last = p;
        p = onward(p);
        const std::size_t before = fsim::test::allocationCount();
        w.system->drive(id, p, true);
        w.step();
        allocations += fsim::test::allocationCount() - before;
        REQUIRE(exactly(w.ac().cur, p));
        REQUIRE(exactly(w.ac().prev, last));
    }
    CHECK(allocations == 0);
    CHECK(nmBetween(p.latDeg, p.lonDeg, w.player.view.latDeg, w.player.view.lonDeg) > 16);
    CHECK(w.system->removeDriven(id, w.tS));
    CHECK(w.system->slotOf(id) == -1);
    CHECK(w.system->count() == 0);
    CHECK_FALSE(w.system->removeDriven(id, w.tS));

    std::uint32_t cursor = 0;
    TrafficEvent e, lastEvent;
    int events = 0;
    for (; w.system->nextEvent(cursor, e); ++events) lastEvent = e;
    CHECK(events == 2);
    CHECK(lastEvent.kind == TrafficEventKind::Removed);
    CHECK(lastEvent.id == id);
}

TEST_CASE("traffic: driven aircraft fill the pool, and make room like any other") {
    Empty w(TrafficDensity::Light);
    const int type = typeIndex("c172p");
    CHECK(w.system->addDriven(TrafficState::None, type, {}, 0) == 0);
    CHECK(w.system->addDriven(TrafficState::Pattern, 99, {}, 0) == 0);
    std::array<std::uint32_t, kMaxTrafficLight> ids{};
    for (int i = 0; i < kMaxTrafficLight; ++i)
        ids[static_cast<size_t>(i)] = w.system->addDriven(
            TrafficState::Departure, type, flyingPose(at(0, 6 + i), 3000, 0, 100), 0);
    CHECK(ids.back() != 0);
    CHECK(w.system->addDriven(TrafficState::Departure, type, {}, 0) == 0);
    CHECK(w.system->makeRoom(w.player.view, 0));
    CHECK(w.system->slotOf(ids.back()) == -1);  // the farthest
    CHECK(w.system->count() == kMaxTrafficLight - 1);
}

TEST_CASE("traffic: a driven aircraft gives way only when it may, and its offset can be taken") {
    Empty w;
    // Head on, level with the player, 5 NM ahead.
    TrafficPose p = flyingPose(at(5, 0), 3000, 270, 100);
    const std::uint32_t id = w.system->addDriven(TrafficState::Arrival, typeIndex("c172p"), p, 0);
    for (int i = 0; i < 300; ++i) {
        p = onward(p);
        w.system->drive(id, p, false);
        w.step();
        REQUIRE(exactly(w.ac().cur, p));
    }
    TrafficPose actual = p;
    CHECK_FALSE(w.system->takeOffset(id, actual));
    for (int i = 0; i < 200; ++i) {
        p = onward(p);
        w.system->drive(id, p, true);
        w.step();
    }
    REQUIRE(w.system->givingWay(0));
    CHECK_FALSE(exactly(w.ac().cur, p));
    REQUIRE(w.system->takeOffset(id, actual));
    CHECK(exactly(actual, w.ac().cur));
    CHECK_FALSE(w.system->givingWay(0));
    // From where it really is, without a jump.
    p = onward(actual);
    w.system->drive(id, p, false);
    w.step();
    CHECK(exactly(w.ac().cur, p));
    CHECK(exactly(w.ac().prev, actual));
}

TEST_CASE("traffic: a driven aircraft joins the enroute traffic without a jump") {
    Empty w;
    const TrafficType& t = shippedTypes()[static_cast<size_t>(typeIndex("c172p"))];
    TrafficPose p = flyingPose(at(0, 6), 2500, 30, tasKtFromIas(t.cruiseKt, 2500));
    const std::uint32_t id = w.system->addDriven(TrafficState::Departure, typeIndex("c172p"), p, 0);
    w.system->drive(id, p, true);
    w.step();
    CHECK_FALSE(w.system->joinEnroute(id + 1, 5500, w.tS));
    REQUIRE(w.system->joinEnroute(id, 5500, w.tS));
    CHECK(w.ac().state == TrafficState::Enroute);
    CHECK_FALSE(w.system->removeDriven(id, w.tS));
    CHECK_FALSE(w.system->joinEnroute(id, 5500, w.tS));
    double topFt = 0;
    TrafficPose last = w.ac().cur;
    while (w.system->slotOf(id) == 0 && w.tS < 900) {
        w.step();
        if (w.system->slotOf(id) != 0) break;
        const TrafficPose now = w.ac().cur;
        const double movedM = greatCircleDistM(last.latDeg, last.lonDeg, now.latDeg, now.lonDeg);
        REQUIRE(movedM <= ktToMps(std::max(last.gsKt, now.gsKt)) * kTrafficTickS + 1.0);
        REQUIRE(movedM >= ktToMps(std::min(last.gsKt, now.gsKt)) * kTrafficTickS - 1.0);
        REQUIRE(std::fabs(now.altMslFt - last.altMslFt) <= t.climbFpm / 600.0 + 0.01);
        topFt = std::max(topFt, now.altMslFt);
        last = now;
    }
    CHECK(topFt == doctest::Approx(5500));
    CHECK(w.system->slotOf(id) == -1);  // the 15 NM rule holds again

    // No room among the enroute aircraft: it stays driven.
    Empty full(TrafficDensity::Light);
    for (int i = 0; i < kMaxEnrouteLight; ++i)
        REQUIRE(full.system->add(TrafficState::Enroute, typeIndex("c172p"),
                                 shortPath(at(0, 3 + 2 * i)), 0, 0) != 0);
    const std::uint32_t other =
        full.system->addDriven(TrafficState::Departure, typeIndex("c172p"), p, 0);
    CHECK_FALSE(full.system->joinEnroute(other, 5500, 0));
    CHECK(full.system->removeDriven(other, 0));
}

TEST_CASE("traffic: the airports near a place, nearest first") {
    World world;
    const LatLon here = at(3, -4);
    std::vector<std::pair<double, const Airport*>> all;
    for (const Airport& a : world.db.airports) {
        const double d = nmBetween(here.latDeg, here.lonDeg, a.latDeg, a.lonDeg);
        if (d <= 50) all.push_back({d, &a});
    }
    std::sort(all.begin(), all.end());
    REQUIRE(all.size() > 5);
    std::array<const Airport*, TrafficSystem::kMaxNearFields> out{};
    const std::size_t before = fsim::test::allocationCount();
    const int n = world.system->fieldsNear(here.latDeg, here.lonDeg, 50, out.data(), 32);
    const std::size_t allocations = fsim::test::allocationCount() - before;
    CHECK(allocations == 0);
    REQUIRE(n == static_cast<int>(all.size()));
    for (int i = 0; i < n; ++i)
        CHECK(out[static_cast<size_t>(i)]->ident == all[static_cast<size_t>(i)].second->ident);
    CHECK(world.system->fieldsNear(here.latDeg, here.lonDeg, 50, out.data(), 3) == 3);
    for (int i = 0; i < 3; ++i)
        CHECK(out[static_cast<size_t>(i)]->ident == all[static_cast<size_t>(i)].second->ident);
    CHECK(world.system->fieldsNear(here.latDeg, here.lonDeg, 50, out.data(), 0) == 0);
}

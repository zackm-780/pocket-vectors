// The soak every traffic card adds to (TRAFFIC.md section 13): hours of sim time, several seeds, a
// player who does a bit of everything, and the rules of the bubble checked every tick. And the cost
// of a tick.

#include <doctest/doctest.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <memory>
#include <vector>

#include "traffic/Collision.h"
#include "traffic/trafficFixture.h"

using namespace fsim;
using namespace fsim::traffic;
using namespace fsim::traffic::test;

namespace {

double secondsSince(std::chrono::steady_clock::time_point t) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count();
}

// A3: points the player at where the nearest aircraft will be, a minute or more from now, at its
// height then, and holds that course: traffic that has to give way.
void aimAtTraffic(Player& player, const TrafficSystem& system) {
    const PlayerView& v = player.view;
    const TrafficPose* best = nullptr;
    double bestS = 180;
    for (const TrafficAircraft& a : system.aircraft()) {
        if (!a.active()) continue;
        const RelativeMotion m = relativeMotion(a.cur, v);
        const double ve = ktToMps(a.cur.gsKt) * std::sin(a.cur.trackTrueRad);
        const double vn = ktToMps(a.cur.gsKt) * std::cos(a.cur.trackTrueRad);
        double tS = 0;
        for (int k = 0; k < 8; ++k)
            tS = std::hypot(m.eastM + ve * tS, m.northM + vn * tS) / ktToMps(v.gsKt);
        if (tS >= 60 && tS < bestS) {
            best = &a.cur;
            bestS = tS;
        }
    }
    if (!best) return;
    const RelativeMotion m = relativeMotion(*best, v);
    const double east = m.eastM + ktToMps(best->gsKt) * std::sin(best->trackTrueRad) * bestS;
    const double north = m.northM + ktToMps(best->gsKt) * std::cos(best->trackTrueRad) * bestS;
    player.turnDegPerS = 0;
    player.view.trackTrueRad = static_cast<float>(wrap2Pi(std::atan2(east, north)));
    player.view.headingTrueRad = player.view.trackTrueRad;
    player.view.vsFpm =
        static_cast<float>(std::clamp(m.upFt / bestS * 60 + best->vsFpm, -2000.0, 2000.0));
    player.ceilingFt = 1e9;
}

// A circle of 24 short legs around the middle of the country.
TrafficPath ringPath(double radiusNm, double altFt, const TrafficType& type) {
    std::array<TrafficPathPoint, 25> pts{};
    for (size_t i = 0; i < pts.size(); ++i) {
        const double a = degToRad(15.0 * static_cast<double>(i));
        const LatLon p = at(radiusNm * std::sin(a), radiusNm * std::cos(a));
        pts[i] = {p.latDeg, p.lonDeg, altFt, type.cruiseKt};
    }
    TrafficPath path;
    REQUIRE(path.build(pts.data(), static_cast<int>(pts.size()), type, {}));
    return path;
}

}  // namespace

TEST_CASE("traffic: soak, four hours and five seeds") {
    const VectorNavDb db = gridNavDb();
    const FlatTerrain terrain;
    auto system = std::make_unique<TrafficSystem>();
    system->configure(normalOptions(), db, terrain, shippedTypes());

    const Airport* field = nullptr;
    for (const Airport& a : db.airports)
        if (nmBetween(a.latDeg, a.lonDeg, kLat0Deg, kLon0Deg) < 30) field = &a;
    REQUIRE(field != nullptr);

    // A3: with the alert running, and the player in the biggest aircraft there is.
    const AircraftShape shape = shippedTypes()[static_cast<size_t>(typeIndex("B747"))].shape;
    TrafficAlert alert;
    int hits = 0, gaveWay = 0;
    std::array<std::uint32_t, kMaxTraffic> gaveWayId{};

    const auto start = std::chrono::steady_clock::now();
    for (std::uint32_t seed = 1; seed <= 5; ++seed) {
        CAPTURE(seed);
        Rules rules(*system, db, terrain);
        Player player;
        Flight flight{*system, rules, player};
        // Twelve stretches of 20 minutes, each begun with a jump.
        for (std::uint32_t part = 0; part < 12; ++part) {
            switch (part % 4) {
            case 0: player = parkedAt(*field); break;
            case 1: player = circling(); break;
            case 2: player = flying(at(-80, -60), 12000 + 3000.0 * seed, 440, 55); break;
            default: player = flying(at(-520, 0), 1500, 90, 270);  // nothing out there
            }
            flight.reset(seed * 100 + part);
            alert.reset();
            for (int tick = 0; tick < 12000; ++tick) {
                if (part % 4 != 0 && part % 4 != 3 && tick % 1500 == 750)
                    aimAtTraffic(player, *system);
                const PlayerView last = player.view;
                flight.run(kTrafficTickS);
                alert.update(system->aircraft(), player.view,
                             player.view.altAglFt < 400 && system->playerOnFinal(player.view),
                             flight.simTimeS);
                hits += playerHit(*system, shape, last, player.view).kind != HitKind::None;
                for (int i = 0; i < kMaxTraffic; ++i) {
                    const size_t k = static_cast<size_t>(i);
                    if (!system->givingWay(i) || gaveWayId[k] == system->aircraft()[k].id) continue;
                    gaveWayId[k] = system->aircraft()[k].id;
                    ++gaveWay;
                }
            }
        }
        CHECK_MESSAGE(rules.broken == 0, rules.first);
        CHECK(rules.created > 20);
        CHECK(rules.removed > 10);
        CHECK(rules.ticks == 144000);
    }
    const double tookS = secondsSince(start);
    char line[120];
    std::snprintf(line, sizeof line,
                  "soak: 20 h of sim time in %.2f s; %d gave way, %u alerts, %d hits", tookS,
                  gaveWay, alert.count(), hits);
    MESSAGE(line);
    CHECK(hits == 0);
    CHECK(gaveWay > 10);  // the aimed legs do meet traffic
    CHECK(tookS < 20);
}

TEST_CASE("traffic: the cost of a tick with twelve aircraft") {
    const VectorNavDb db = gridNavDb();
    const FlatTerrain terrain;
    auto system = std::make_unique<TrafficSystem>();
    system->configure(normalOptions(), db, terrain, shippedTypes());
    const Player player = flying(at(0, 0), 3000, 0, 0);
    system->reset(player.view, 1);
    const int c172 = typeIndex("c172p");
    // The enroute aircraft of the reset, and more on circles around the player.
    for (int i = 0; system->count() < kMaxTraffic; ++i)
        REQUIRE(system->add(TrafficState::Pattern, c172,
                            ringPath(6 + 0.4 * i, 2000 + 500 * i, shippedTypes()[c172]), 0,
                            0) != 0);
    constexpr long kTicks = 6000;
    long aircraft = 0;
    const auto start = std::chrono::steady_clock::now();
    for (long tick = 1; tick <= kTicks; ++tick) {
        system->tick(player.view, static_cast<double>(tick) * kTrafficTickS);
        aircraft += system->count();
    }
    const double meanUs = secondsSince(start) * 1e6 / kTicks;
    char line[100];
    std::snprintf(line, sizeof line, "mean tick: %.2f us with %.1f aircraft", meanUs,
                  static_cast<double>(aircraft) / kTicks);
    MESSAGE(line);
    CHECK(aircraft > 10 * kTicks);
    CHECK(meanUs < 100);
}

TEST_CASE("traffic: the cost of a tick with aircraft giving way") {
    const VectorNavDb db;
    const FlatTerrain terrain;
    // Twelve from all round, one every few seconds, at a player who hangs where their lines cross.
    const Player player = flying(at(0, 0), 3000, 0, 0);
    TrafficOptions options = normalOptions();
    for (int i = 0; i < kMaxTraffic; ++i) {
        const double bearingDeg = 30.0 * i, atS = 60 + 3.0 * i;
        TrafficPlacement p;
        p.typeId = "c172p";
        destinationPoint(player.view.latDeg, player.view.lonDeg, degToRad(bearingDeg),
                         ktToMps(100) * atS, p.latDeg, p.lonDeg);
        p.altMslFt = 3000;
        p.trackTrueDeg = wrap360(bearingDeg + 180);
        p.gsKt = 100;
        p.durationS = 3600;
        options.placed.push_back(p);
    }
    auto system = std::make_unique<TrafficSystem>();
    system->configure(options, db, terrain, shippedTypes());
    system->reset(player.view, 1);
    constexpr long kTicks = 1200;
    long giving = 0;
    double totalUs = 0;
    for (long tick = 1; tick <= kTicks; ++tick) {
        const auto start = std::chrono::steady_clock::now();
        system->tick(player.view, static_cast<double>(tick) * kTrafficTickS);
        totalUs += secondsSince(start) * 1e6;
        for (int i = 0; i < kMaxTraffic; ++i) giving += system->givingWay(i) ? 1 : 0;
    }
    char line[100];
    std::snprintf(line, sizeof line, "mean tick: %.2f us with %d aircraft, %.1f of them giving way",
                  totalUs / kTicks, system->count(), static_cast<double>(giving) / kTicks);
    MESSAGE(line);
    CHECK(giving > 5 * kTicks);
    CHECK(totalUs / kTicks < 100);
}

TEST_CASE("traffic: the longest tick with 15,000 airports") {
    VectorNavDb db;
    TrafficRng rng(5);
    db.airports.reserve(15000);
    for (int i = 0; i < 15000; ++i) {
        char ident[32];
        std::snprintf(ident, sizeof ident, "Z%05d", i);
        // Every third one elsewhere round the world in the same latitudes, as a real database has.
        const bool elsewhere = i % 3 == 0;
        db.add(ident,
               {rng.uniform(35, 55), elsewhere ? rng.uniform(-180, 180) : rng.uniform(-137, -107)});
        addRunway(db.airports.back(), rng.uniform(0, 180), i % 4 == 0 ? 9000.0f : 3000.0f, true);
    }
    const FlatTerrain terrain;
    auto system = std::make_unique<TrafficSystem>();
    system->configure(normalOptions(), db, terrain, shippedTypes());

    // Fast enough and at a height where both airport lists are made again and again.
    Player player = flying(at(0, 0), 10000, 440, 90);
    system->reset(player.view, 2);
    double longestUs = 0, totalUs = 0;
    constexpr long kTicks = 18000;
    for (long tick = 1; tick <= kTicks; ++tick) {
        player.step();
        const auto start = std::chrono::steady_clock::now();
        system->tick(player.view, static_cast<double>(tick) * kTrafficTickS);
        const double us = secondsSince(start) * 1e6;
        longestUs = std::max(longestUs, us);
        totalUs += us;
    }
    char line[120];
    std::snprintf(line, sizeof line, "15,000 airports: longest tick %.0f us, mean %.2f us",
                  longestUs, totalUs / kTicks);
    MESSAGE(line);
    CHECK(system->counters().created > 10);
    CHECK(longestUs < 20000);  // a loose bound: a shared machine may stall any one tick
}

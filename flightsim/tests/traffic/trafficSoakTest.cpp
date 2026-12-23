// The soak every traffic card adds to (TRAFFIC.md section 13): hours of sim time, several seeds, a
// player who does a bit of everything, and the rules of the bubble checked every tick. And the cost
// of a tick.

#include <doctest/doctest.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <memory>
#include <vector>

#include "traffic/trafficFixture.h"

using namespace fsim;
using namespace fsim::traffic;
using namespace fsim::traffic::test;

namespace {

double secondsSince(std::chrono::steady_clock::time_point t) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count();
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
            flight.run(1200);
        }
        CHECK_MESSAGE(rules.broken == 0, rules.first);
        CHECK(rules.created > 20);
        CHECK(rules.removed > 10);
        CHECK(rules.ticks == 144000);
    }
    const double tookS = secondsSince(start);
    char line[80];
    std::snprintf(line, sizeof line, "soak: 20 h of sim time in %.2f s", tookS);
    MESSAGE(line);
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

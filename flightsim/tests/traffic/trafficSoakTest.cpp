// The soak every traffic card adds to (TRAFFIC.md section 13): hours of sim time, several seeds, a
// player who does a bit of everything, and the rules of the bubble checked every tick. And the cost
// of a tick. A5b: an airport at work for hours at XTST, checked by flowChecker.h (short in CI; all
// of it with FSIM_LONG_TESTS=1).

#include <doctest/doctest.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <memory>
#include <vector>

#include "core/SyntheticNavDb.h"
#include "traffic/Collision.h"
#include "traffic/flowChecker.h"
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

// ---- A5b: the airport flow ----------------------------------------------------------------------

namespace {

using namespace fsim::traffic::accept;

// What one half of a soak saw while the player was within 10 NM of the field.
struct Rate {
    double hours = 0;
    unsigned landings = 0, takeoffs = 0;
};

void count(Harness& h, const PlayerView& player, const Airport& field, Rate& rate) {
    const unsigned down = h.checker().stats().touchdowns, up = h.checker().stats().liftoffs;
    h.tick(player);
    if (nmBetween(player.latDeg, player.lonDeg, field.latDeg, field.lonDeg) > 10) return;
    rate.hours += kTrafficTickS / 3600;
    rate.landings += h.checker().stats().touchdowns - down;
    rate.takeoffs += h.checker().stats().liftoffs - up;
}

}  // namespace

TEST_CASE("traffic acceptance: soak at XTST") {
    const SyntheticNavDb db;
    const Airport& field = db.airport();
    const FlatTerrain terrain{static_cast<float>(ftToM(field.elevFt))};
    const int seeds = longTests() ? 5 : 1;
    const double halfS = longTests() ? 3 * 3600 : 1800;
    Tally tally;
    const auto start = std::chrono::steady_clock::now();
    const int only = envInt("FSIM_ACC_SEED", 0);
    for (int seed = 1; seed <= seeds; ++seed) {
        if (only != 0 && seed != only) continue;
        TrafficRng rng(400 + static_cast<unsigned>(seed));
        rng.next();
        FlowConditions conditions;
        conditions.surface.fromTrueDeg = static_cast<float>(rng.uniform(0, 360));
        conditions.surface.kt = static_cast<float>(rng.uniform(0, 15));
        Rate parked, away;
        for (int half = 0; half < 2; ++half) {
            Harness h(db, terrain, {&field});
            h.configure(TrafficDensity::Normal, conditions);
            Player player;
            if (half == 0) {  // beside the runway, halfway along, 150 m off the centerline
                LatLon at;
                destinationPoint(field.latDeg, field.lonDeg, kPi, 150, at.latDeg, at.lonDeg);
                player = flying(at, field.elevFt, 0, 90);
                player.view.onGround = true;
            } else {
                player = flying({field.latDeg, field.lonDeg}, field.elevFt + 3000, 120,
                                rng.uniform(0, 360));
            }
            h.trace(envInt("FSIM_ACC_TRACE", -1) == half);
            h.reset(player.view, static_cast<std::uint32_t>(seed * 10 + half));
            bool homeward = false;
            for (long tick = 0; tick < std::lround(halfS / kTrafficTickS); ++tick) {
                if (half == 1) {  // 20 NM out and back, over and over
                    PlayerView& v = player.view;
                    const double farNm = nmBetween(v.latDeg, v.lonDeg, field.latDeg, field.lonDeg);
                    if (farNm > 20) homeward = true;
                    if (homeward && farNm < 1) homeward = false;
                    player.turnDegPerS = 0;
                    if (homeward) {
                        const double off = wrapPi(
                            initialBearingTrueRad(v.latDeg, v.lonDeg, field.latDeg, field.lonDeg) -
                            v.trackTrueRad);
                        player.turnDegPerS = std::clamp(radToDeg(off), -3.0, 3.0);
                    }
                    player.step();
                    v.altAglFt = static_cast<float>(v.altMslFt - field.elevFt);
                }
                count(h, player.view, field, half == 0 ? parked : away);
            }
            tally.take(h.checker(),
                       "seed " + std::to_string(seed) + (half == 0 ? " parked" : " out and back"),
                       h.flow().totals());
        }
        // Each half by itself: the player is within 10 NM all through it, or comes and goes.
        const double landings = parked.landings / parked.hours,
                     takeoffs = parked.takeoffs / parked.hours;
        const double awayLandings = away.landings / away.hours;
        const double awayTakeoffs = away.takeoffs / away.hours;
        char line[240];
        std::snprintf(line, sizeof line,
                      "soak seed %d, landings/takeoffs an hour within 10 NM: parked %.1f/%.1f in "
                      "%.2f h, out and back %.1f/%.1f in %.2f h",
                      seed, landings, takeoffs, parked.hours, awayLandings, awayTakeoffs,
                      away.hours);
        MESSAGE(line);
        CHECK(landings >= 6);
        CHECK(takeoffs >= 6);
        CHECK(awayLandings >= 6);
        CHECK(awayTakeoffs >= 6);
    }
    MESSAGE("soak took " << secondsSince(start) << " s; " << tally.summary());
    for (int i = 0; i < kRules; ++i) {
        const Tally::Row& r = tally.rows[static_cast<size_t>(i)];
        const std::string text =
            r.episodes == 0 ? std::string(ruleName(static_cast<Rule>(i))) : Tally::line(i, r);
        CHECK_MESSAGE(r.episodes == 0, text);
    }
}

TEST_CASE("traffic acceptance: the cost of a tick with the flow and twelve aircraft") {
    // A large airport and, 9 NM on, the towered one the player is bound for.
    VectorNavDb db;
    db.add("BIG", at(0, 0), AirportType::Large);
    db.add("DEST", at(9, 0), AirportType::Medium);
    db.airports[1].ops.towerCall = "DEST";
    db.airports[1].ops.towerHours = "24";
    for (Airport& a : db.airports) a.elevFt = 500;
    addRunwayAt(db.airports[0], 0, 533, 100, 10000, "10L", "28R");
    addRunwayAt(db.airports[0], 0, -533, 100, 8000, "10R", "28L");
    addRunwayAt(db.airports[1], 0, 0, 40, 7000, "04", "22");
    addRunwayAt(db.airports[1], 250, -150, 130, 5000, "13", "31");
    const FlatTerrain terrain{static_cast<float>(ftToM(500))};
    const int c172 = typeIndex("c172p");

    double bestMeanUs = 1e9, bestMaxUs = 0, meanPool = 0, meanFlow = 0;
    constexpr long kTicks = 6000;
    for (int attempt = 0; attempt < 3; ++attempt) {
        auto system = std::make_unique<TrafficSystem>();
        auto flow = std::make_unique<AirportFlow>();
        system->configure(normalOptions(), db, terrain, shippedTypes());
        flow->configure(TrafficDensity::Normal, {}, nullptr, db, terrain);
        Player player = circling();
        system->reset(player.view, 1);
        flow->reset(*system, {player.view, 0.0, 1, &db.airports[1]}, 1);
        double totalUs = 0, maxUs = 0;
        long pool = 0, ofFlow = 0;
        for (long tick = 1; tick <= kTicks; ++tick) {
            // Made up to twelve with aircraft high above, going round.
            while (system->count() < kMaxTraffic) {
                const int i = system->count();
                if (system->add(TrafficState::Pattern, c172,
                                ringPath(5 + 0.3 * i, 9000 + 500 * i, shippedTypes()[c172]), 0,
                                static_cast<double>(tick) * kTrafficTickS) == 0)
                    break;
            }
            player.step();
            const double t = static_cast<double>(tick) * kTrafficTickS;
            const auto start = std::chrono::steady_clock::now();
            flow->tick(*system, {player.view, t, 1, &db.airports[1]});
            system->tick(player.view, t);
            const double us = secondsSince(start) * 1e6;
            totalUs += us;
            maxUs = std::max(maxUs, us);
            pool += system->count();
            for (int i = 0; i < kMaxTraffic; ++i) ofFlow += flow->aircraft(i).id != 0 ? 1 : 0;
        }
        if (totalUs / kTicks < bestMeanUs) {
            bestMeanUs = totalUs / kTicks;
            bestMaxUs = maxUs;
        }
        meanPool = static_cast<double>(pool) / kTicks;
        meanFlow = static_cast<double>(ofFlow) / kTicks;
    }
    char line[200];
    std::snprintf(line, sizeof line,
                  "flow and system tick, best of 3: mean %.2f us, max %.0f us, %.1f aircraft of "
                  "which %.1f the flow's",
                  bestMeanUs, bestMaxUs, meanPool, meanFlow);
    MESSAGE(line);
    CHECK(meanPool > 11);
    CHECK(meanFlow > 2);
#ifdef __OPTIMIZE__
    CHECK(bestMeanUs < 40);
#endif
}

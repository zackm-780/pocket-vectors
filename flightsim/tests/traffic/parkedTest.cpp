// A6: the parked set of TrafficSystem and the player running into it.
#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <string>

#include "core/FlatTerrain.h"
#include "traffic/Collision.h"
#include "traffic/allocCounter.h"
#include "traffic/trafficFixture.h"

using namespace fsim;
using namespace fsim::traffic;
using namespace fsim::traffic::test;
using fsim::test::allocationCount;

namespace {

constexpr double kFieldFt = 100;
constexpr double kMPerDeg = kEarthRadiusM * kRadPerDeg;

const TrafficType& c172() {
    return shippedTypes()[static_cast<size_t>(typeIndex("c172p"))];
}

// Standing on the field, metres east and north of a base point.
ParkedAircraft standing(double eastM, double northM, double headingDeg = 0,
                        const char* id = "c172p", double baseLatDeg = 45,
                        double baseLonDeg = -122) {
    ParkedAircraft a;
    a.typeIndex = typeIndex(id);
    a.pose.latDeg = baseLatDeg + northM / kMPerDeg;
    a.pose.lonDeg = wrap180(baseLonDeg + eastM / (kMPerDeg * std::cos(degToRad(baseLatDeg))));
    a.pose.altMslFt = kFieldFt;
    a.pose.headingTrueRad = static_cast<float>(degToRad(headingDeg));
    a.pose.onGround = a.pose.gearDown = true;
    return a;
}

// The player in a c172p: on the ground its reference point is 4 ft up, else heightM above.
PlayerView playerAt(double eastM, double northM, double headingDeg, double heightM = -1) {
    const ParkedAircraft where = standing(eastM, northM, headingDeg);
    PlayerView p;
    p.latDeg = where.pose.latDeg;
    p.lonDeg = where.pose.lonDeg;
    p.onGround = heightM < 0;
    p.altMslFt = kFieldFt + (p.onGround ? 4.0 : mToFt(heightM));
    p.headingTrueRad = p.trackTrueRad = where.pose.headingTrueRad;
    return p;
}

struct Field {
    VectorNavDb db;
    FlatTerrain terrain{0};
    TrafficSystem system;

    Field() { system.configure(normalOptions(TrafficDensity::Off), db, terrain, shippedTypes()); }
    void park(int group, std::initializer_list<ParkedAircraft> list) {
        system.setParked(group, list.begin(), static_cast<int>(list.size()));
    }
    // The player taxies or flies straight from one place to another in steps of half a metre;
    // the first hit, and how far it had come.
    Hit drive(double eastM, double northM, double toEastM, double toNorthM, double headingDeg,
              double* cameM = nullptr, double heightM = -1) const {
        const double lenM = std::hypot(toEastM - eastM, toNorthM - northM);
        const int steps = static_cast<int>(std::ceil(lenM / 0.5));
        PlayerView prev = playerAt(eastM, northM, headingDeg, heightM);
        for (int k = 1; k <= steps; ++k) {
            const double t = static_cast<double>(k) / steps;
            const PlayerView cur = playerAt(eastM + t * (toEastM - eastM),
                                            northM + t * (toNorthM - northM), headingDeg, heightM);
            const Hit h = playerHit(system, c172().shape, prev, cur);
            if (h.kind != HitKind::None) {
                if (cameM) *cameM = t * lenM;
                return h;
            }
            prev = cur;
        }
        return {};
    }
};

}  // namespace

TEST_CASE("traffic: parked aircraft have a middle, a radius and a revision") {
    Field f;
    for (int g = 0; g < kMaxParkedGroups; ++g) {
        CHECK(f.system.parked(g).count == 0);
        CHECK(f.system.parked(g).revision == 0);
    }
    f.park(1, {standing(-100, 0), standing(100, 60, 90, "737")});
    const ParkedGroup& g = f.system.parked(1);
    REQUIRE(g.count == 2);
    CHECK(g.aircraft[1].typeIndex == typeIndex("737"));
    const ParkedAircraft middle = standing(0, 30);
    CHECK(g.latDeg == doctest::Approx(middle.pose.latDeg).epsilon(1e-9));
    CHECK(g.lonDeg == doctest::Approx(middle.pose.lonDeg).epsilon(1e-9));
    CHECK(g.altMslFt == doctest::Approx(kFieldFt));
    // The 737 is the larger of the two: 104 m out and half its length.
    const double halfM = 0.5 * shippedTypes()[static_cast<size_t>(typeIndex("737"))].shape.lengthM;
    CHECK(g.radiusM > std::hypot(100, 30) + halfM - 0.5);
    CHECK(g.radiusM < std::hypot(100, 30) + halfM + 3);
    CHECK(f.system.parked(0).count == 0);
    CHECK(f.system.count() == 0);
    std::uint32_t cursor = 0;
    TrafficEvent event;
    CHECK_FALSE(f.system.nextEvent(cursor, event));

    const std::uint32_t first = g.revision;
    CHECK(first != 0);
    f.park(1, {standing(-100, 0)});
    CHECK(g.count == 1);
    CHECK(g.revision > first);
    const std::uint32_t second = g.revision;
    f.park(1, {});
    CHECK(g.count == 0);
    CHECK(g.revision > second);
    const std::uint32_t empty = g.revision;
    f.park(1, {});  // nothing to nothing
    CHECK(g.revision == empty);
}

TEST_CASE("traffic: parked aircraft are cut to 24 of known types") {
    Field f;
    std::array<ParkedAircraft, kMaxParked + 3> many;
    for (size_t i = 0; i < many.size(); ++i) many[i] = standing(20.0 * static_cast<double>(i), 0);
    many[0].typeIndex = -1;
    many[1].typeIndex = f.system.typeCount();
    f.system.setParked(0, many.data(), static_cast<int>(many.size()));
    CHECK(f.system.parked(0).count == kMaxParked - 2);  // of the first 24
    CHECK(f.system.parked(0).aircraft[0].pose.lonDeg == many[2].pose.lonDeg);
    // No such group: nothing happens.
    f.system.setParked(-1, many.data(), 3);
    f.system.setParked(kMaxParkedGroups, many.data(), 3);
}

TEST_CASE("traffic: parked aircraft across the antimeridian") {
    Field f;
    f.park(0, {standing(-50, 0, 0, "c172p", 10, 180), standing(50, 0, 0, "c172p", 10, 180)});
    const ParkedGroup& g = f.system.parked(0);
    CHECK(std::fabs(g.lonDeg) == doctest::Approx(180).epsilon(1e-9));
    CHECK(g.radiusM < 60);
}

TEST_CASE("traffic: parked aircraft go with a reset, and revisions never repeat") {
    Field f;
    f.park(0, {standing(0, 0)});
    f.park(3, {standing(0, 0)});
    const std::uint32_t last = f.system.parked(3).revision;
    f.system.reset(playerAt(500, 0, 0), 1);
    CHECK(f.system.parked(0).count == 0);
    CHECK(f.system.parked(3).count == 0);
    CHECK(f.system.parked(3).revision > last);
    f.park(3, {standing(0, 0)});
    const std::uint32_t after = f.system.parked(3).revision;
    CHECK(after > last);
    f.system.configure(normalOptions(TrafficDensity::Off), f.db, f.terrain, shippedTypes());
    CHECK(f.system.parked(3).count == 0);
    CHECK(f.system.parked(3).revision > after);
}

TEST_CASE("traffic: parked aircraft are hit by a player who taxies into a wing") {
    Field f;
    f.park(0, {standing(200, 200), standing(0, 0)});
    // Heading east at the left wingtip of the second.
    double cameM = 0;
    const Hit h = f.drive(-30, 0, 0, 0, 90, &cameM);
    REQUIRE(h.kind == HitKind::Parked);
    CHECK(h.slot == -1);
    CHECK(h.parkedGroup == 0);
    CHECK(h.parkedIndex == 1);
    CHECK(std::string(hitReason(h.kind)) == "hit a parked aircraft");
    // Its nose (0.45 lengths ahead of the middle) meets the tip (0.45 spans out).
    const AircraftShape& s = c172().shape;
    const double apartM = 0.45 * s.spanM + s.midXM + 0.45 * s.lengthM;
    CHECK(30 - cameM == doctest::Approx(apartM).epsilon(0.15));
}

TEST_CASE("traffic: parked aircraft are passed with room to spare, and flown over") {
    Field f;
    f.park(0, {standing(0, 0)});
    const double wingtipsM = 0.9 * c172().shape.spanM;  // both wings, as the capsules have them
    CHECK(f.drive(wingtipsM + 2, -30, wingtipsM + 2, 30, 0).kind == HitKind::None);
    CHECK(f.drive(wingtipsM - 1, -30, wingtipsM - 1, 30, 0).kind == HitKind::Parked);
    CHECK(f.drive(0, -60, 0, 60, 0, nullptr, 8).kind == HitKind::None);
    CHECK(f.drive(0, -60, 0, 60, 0, nullptr, 0).kind == HitKind::Parked);
}

TEST_CASE("traffic: parked aircraft are hit in the tail from behind") {
    Field f;
    f.park(0, {standing(0, 0)});
    double cameM = 0;
    REQUIRE(f.drive(0, -30, 0, 0, 0, &cameM).kind == HitKind::Parked);
    CHECK(30 - cameM == doctest::Approx(0.9 * c172().shape.lengthM).epsilon(0.1));
}

TEST_CASE("traffic: parked aircraft of two airports, and of a large one") {
    Field f;
    f.park(0, {standing(0, 0)});
    // 6 km apart: each is 3 km from the group's middle.
    f.park(2, {standing(20000, 0), standing(26000, 0)});
    const Hit a = f.drive(0, -30, 0, 0, 0);
    CHECK(a.parkedGroup == 0);
    CHECK(a.parkedIndex == 0);
    const Hit b = f.drive(26000, -30, 26000, 0, 0);
    CHECK(b.kind == HitKind::Parked);
    CHECK(b.parkedGroup == 2);
    CHECK(b.parkedIndex == 1);
    // The share of the tick, as for the pool.
    const PlayerView on = playerAt(0, 0, 0);
    CHECK(playerHit(f.system, c172().shape, on, on, 0.25, 0.5).atShare == 0.25);
}

TEST_CASE("traffic: parked aircraft cost no allocation") {
    Field f;
    std::array<ParkedAircraft, kMaxParked> many;
    for (size_t i = 0; i < many.size(); ++i) many[i] = standing(20.0 * static_cast<double>(i), 0);
    const PlayerView on = playerAt(0, 0, 0), clear = playerAt(0, 500, 0);
    int hits = 0;
    const std::size_t before = allocationCount();
    for (int i = 0; i < 100; ++i) {
        f.system.setParked(i % kMaxParkedGroups, many.data(), kMaxParked);
        for (const PlayerView& p : {on, clear})
            hits += playerHit(f.system, c172().shape, p, p).kind != HitKind::None ? 1 : 0;
    }
    CHECK(allocationCount() == before);
    CHECK(hits == 100);
}

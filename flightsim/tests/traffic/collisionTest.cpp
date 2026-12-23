// A3: the hit test (two capsules for each aircraft, swept) and the crash it gives, and the
// TRAFFIC alert as the simulation raises it.
#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

#include "SimFixture.h"
#include "app/FlightLog.h"
#include "app/ResumeState.h"
#include "core/FlatTerrain.h"
#include "hud/HudLogic.h"
#include "sim/ProfileLoader.h"
#include "traffic/Collision.h"
#include "traffic/allocCounter.h"
#include "traffic/trafficFixture.h"

using namespace fsim;
using namespace fsim::traffic;
using namespace fsim::traffic::test;
using fsim::test::allocationCount;
using fsim::test::SimFixture;

namespace {

constexpr double kBaseAltFt = 5000;
constexpr double kMPerDeg = kEarthRadiusM * kRadPerDeg;

const AircraftShape& shapeOf(const char* id) {
    return shippedTypes()[static_cast<size_t>(typeIndex(id))].shape;
}

// The capsules as the design has them (90 % of the real size).
double fuselageR(const AircraftShape& s) {
    return 0.9 * 0.05 * s.lengthM;
}
double wingR(const AircraftShape& s) {
    return 0.015 * s.spanM;
}
double wingReach(const AircraftShape& s) {
    return 0.45 * s.spanM;  // from the middle to a wingtip, its round end included
}

// An airborne aircraft at metres east, north and up of a base point, level.
TrafficPose poseAt(double eastM, double northM, double upM, double headingDeg = 0,
                   double baseLatDeg = 45, double baseLonDeg = -122) {
    TrafficPose p;
    p.latDeg = baseLatDeg + northM / kMPerDeg;
    p.lonDeg = wrap180(baseLonDeg + eastM / (kMPerDeg * std::cos(degToRad(baseLatDeg))));
    p.altMslFt = kBaseAltFt + mToFt(upM);
    p.headingTrueRad = static_cast<float>(degToRad(headingDeg));
    return p;
}

// Neither aircraft moves.
bool touching(const TrafficPose& a, const AircraftShape& sa, const TrafficPose& b,
              const AircraftShape& sb) {
    return sweptHit(a, a, b, b, sa, sb);
}

struct Motion {
    Vec3d velAMps, velBMps;  // east, north, up
    double headingADeg = 0, headingBDeg = 0;
};

// A passes the origin and B `missM` at the same moment. True when any tick of the encounter hits;
// `phase` (0..1) shifts where in a tick that moment falls.
bool encounter(const AircraftShape& sa, const AircraftShape& sb, const Motion& m,
               const Vec3d& missM, double phase, double baseLatDeg = 45, double baseLonDeg = -122) {
    const double relMps =
        std::hypot(m.velBMps.x - m.velAMps.x, m.velBMps.y - m.velAMps.y);  // level
    const int half = static_cast<int>(150.0 / (relMps * kTrafficTickS)) + 1;
    auto a = [&](double t) {
        return poseAt(m.velAMps.x * t, m.velAMps.y * t, 0, m.headingADeg, baseLatDeg, baseLonDeg);
    };
    auto b = [&](double t) {
        return poseAt(missM.x + m.velBMps.x * t, missM.y + m.velBMps.y * t, missM.z, m.headingBDeg,
                      baseLatDeg, baseLonDeg);
    };
    for (int k = -half; k <= half; ++k) {
        const double t0 = (k + phase - 0.5) * kTrafficTickS, t1 = t0 + kTrafficTickS;
        if (sweptHit(a(t0), a(t1), b(t0), b(t1), sa, sb)) return true;
    }
    return false;
}

Motion headOn(double closingKt) {
    const double v = ktToMps(closingKt / 2);
    return {{0, v, 0}, {0, -v, 0}, 0, 180};
}

// A 1 NM level path east from a point, for TrafficSystem::add.
TrafficPath pathFrom(const LatLon& from, double altFt, const TrafficType& type) {
    TrafficPathPoint points[2];
    points[0] = {from.latDeg, from.lonDeg, altFt, type.vrefKt};
    points[1] = points[0];
    points[1].lonDeg += nmToM(1) / (kMPerDeg * std::cos(degToRad(from.latDeg)));
    TrafficPath path;
    REQUIRE(path.build(points, 2, type, TrafficWind{}));
    return path;
}

PlayerView playerOn(const TrafficPose& pose, bool onGround) {
    PlayerView p;
    p.latDeg = pose.latDeg;
    p.lonDeg = pose.lonDeg;
    p.altMslFt = pose.altMslFt;
    p.headingTrueRad = pose.headingTrueRad;
    p.onGround = onGround;
    return p;
}

// A parked, a taxiing and a flying c172p, 2 NM apart, on flat ground at sea level.
struct Standing {
    VectorNavDb db;
    FlatTerrain terrain{0};
    TrafficSystem system;
    std::uint32_t parked = 0, taxiing = 0, flying = 0;

    Standing() {
        system.configure(normalOptions(TrafficDensity::Off), db, terrain, shippedTypes());
        const int c172 = typeIndex("c172p");
        const TrafficType& t = shippedTypes()[static_cast<size_t>(c172)];
        parked = system.add(TrafficState::Parked, c172, pathFrom(at(0, 0), 0, t), 0, 0);
        taxiing = system.add(TrafficState::Taxi, c172, pathFrom(at(0, 2), 0, t), 0, 0);
        // 1 m above the ground, and in the air as far as it says itself.
        flying = system.add(TrafficState::Enroute, c172, pathFrom(at(0, 4), mToFt(1.0), t), 0, 0);
        REQUIRE((parked && taxiing && flying));
    }
    const TrafficPose& pose(int slot) const {
        return system.aircraft()[static_cast<size_t>(slot)].cur;
    }
    Hit hit(const PlayerView& p) const { return playerHit(system, shapeOf("c172p"), p, p); }
};

const traffic::TrafficAircraft* placedOne(const Simulation& sim) {
    for (const traffic::TrafficAircraft& a : sim.traffic().aircraft())
        if (a.active()) return &a;
    return nullptr;
}

// From the player to the first aircraft as drawn, metres.
double drawnDistanceM(const Simulation& sim) {
    const TrafficPose p = sim.traffic().pose(0, sim.trafficAlpha());
    const AircraftState& s = sim.aircraft();
    return std::hypot(greatCircleDistM(s.latDeg, s.lonDeg, p.latDeg, p.lonDeg),
                      ftToM(p.altMslFt - s.altMslFt));
}

// The alerts of a run, counted as the app counts them: how many, and the first one.
struct Alerts {
    unsigned seen;
    int n = 0;
    double atS = 0;
    std::string text;
    explicit Alerts(const Simulation& sim) : seen(sim.trafficAlert().count()) {}
    void update(const Simulation& sim) {
        if (sim.trafficAlert().count() == seen) return;
        seen = sim.trafficAlert().count();
        if (++n > 1) return;
        atS = sim.aircraft().simTimeS;
        text = sim.trafficAlert().text();
    }
};

// Whether the first aircraft and the player are on a course that an alert is for.
bool onCourse(const Simulation& sim) {
    const AircraftState& s = sim.aircraft();
    PlayerView p;
    p.latDeg = s.latDeg;
    p.lonDeg = s.lonDeg;
    p.altMslFt = s.altMslFt;
    p.gsKt = s.gsKt;
    p.vsFpm = s.vsFpm;
    p.trackTrueRad = s.trackTrueRad;
    const traffic::TrafficAircraft* a = placedOne(sim);
    return a && predict(relativeMotion(a->cur, p), kNearNm, kNearFt, kAlertS).conflict;
}

// A [traffic] section: one c172p `aheadM` west of the player, flying east (at them) at 100 kt.
std::string oncomingFromWest(const Simulation& sim, double aheadM, double altFt) {
    double latDeg = 0, lonDeg = 0;
    destinationPoint(sim.aircraft().latDeg, sim.aircraft().lonDeg, degToRad(270), aheadM, latDeg,
                     lonDeg);
    char line[160];
    std::snprintf(line, sizeof line,
                  "[traffic]\nac1 = c172p, %.7f, %.7f, %.0f, 90, 100, 120\nac1_hold = 1\n", latDeg,
                  lonDeg, altFt);
    return line;
}

// How far ahead of the player (heading west) the first aircraft is drawn, along the track.
double drawnAheadM(const Simulation& sim) {
    const TrafficPose p = sim.traffic().pose(0, sim.trafficAlpha());
    const AircraftState& s = sim.aircraft();
    return wrap180(s.lonDeg - p.lonDeg) * kMPerDeg * std::cos(degToRad(s.latDeg));
}

}  // namespace

TEST_CASE("traffic: collision capsules touch up to the sum of their radii") {
    const double r = 1.0;  // 0.4 + 0.6
    struct Case {
        const char* name;
        Vec3d a0, a1, b0, b1, apart;  // b is moved d * apart away
    };
    const Case cases[] = {
        {"parallel", {0, 0, 0}, {10, 0, 0}, {0, 0, 0}, {10, 0, 0}, {0, 1, 0}},
        {"crossed", {-5, 0, 0}, {5, 0, 0}, {0, -5, 0}, {0, 5, 0}, {0, 0, 1}},
        {"end to end", {0, 0, 0}, {10, 0, 0}, {10, 0, 0}, {20, 0, 0}, {1, 0, 0}},
        {"end to side", {0, -5, 0}, {0, 5, 0}, {0, 0, 0}, {10, 0, 0}, {1, 0, 0}},
        {"collinear overlapping", {0, 0, 0}, {10, 0, 0}, {5, 0, 0}, {15, 0, 0}, {0, 0, 1}},
        {"a point and a segment", {3, 0, 0}, {3, 0, 0}, {0, 0, 0}, {10, 0, 0}, {0, 1, 0}},
        {"two points", {1, 2, 3}, {1, 2, 3}, {1, 2, 3}, {1, 2, 3}, {0, 0, 1}},
    };
    for (const Case& c : cases) {
        for (const double d : {r - 1e-3, r + 1e-3}) {
            auto moved = [&](const Vec3d& v) {
                return Vec3d{v.x + d * c.apart.x, v.y + d * c.apart.y, v.z + d * c.apart.z};
            };
            const Capsule a{c.a0, c.a1, 0.4}, b{moved(c.b0), moved(c.b1), 0.6};
            CHECK_MESSAGE(capsulesTouch(a, b) == (d < r), c.name, " ", d);
            CHECK_MESSAGE(capsulesTouch(b, a) == (d < r), c.name, " swapped ", d);
        }
    }
}

TEST_CASE("traffic: collision shapes are the external models of the profiles") {
    const Paths paths = Paths::resolve({});
    REQUIRE(shippedTypes().size() == 10u);
    for (const TrafficType& t : shippedTypes()) {
        AircraftProfile profile;
        std::string error;
        REQUIRE(
            loadAircraftProfile(paths.asset("assets/aircraft/" + t.id + ".ini"), profile, error));
        const AircraftShape s = aircraftShape(profile);
        CHECK(t.shape.lengthM == s.lengthM);
        CHECK(t.shape.spanM == s.spanM);
        CHECK(t.shape.midXM == s.midXM);
        CHECK(s.spanM == doctest::Approx(profile.wingspanM));
        CHECK(s.lengthM > 0.5f * s.spanM);
        CHECK(s.lengthM < 1.6f * s.spanM);
        CHECK(std::fabs(s.midXM) < 0.25f * s.lengthM);
    }
}

TEST_CASE("traffic: collision follows bank, pitch and heading") {
    const AircraftShape& s = shapeOf("c172p");
    const AircraftShape probe{0.2f, 0.2f, 0};  // as good as a point
    const double halfWingM = wingReach(s) - wingR(s);
    const double tailM = s.midXM - (0.45 * s.lengthM - fuselageR(s));  // behind: negative
    const TrafficPose level = poseAt(0, 0, 0);
    auto banked = [&](double rollDeg, double pitchDeg = 0) {
        TrafficPose p = level;
        p.rollRad = static_cast<float>(degToRad(rollDeg));
        p.pitchRad = static_cast<float>(degToRad(pitchDeg));
        return p;
    };

    // Positive roll: right wing down, left wing up.
    const double c30 = std::cos(degToRad(30)), s30 = 0.5;
    const TrafficPose rightLow = poseAt(halfWingM * c30, 0, -halfWingM * s30);
    CHECK(touching(banked(30), s, rightLow, probe));
    CHECK_FALSE(touching(banked(0), s, rightLow, probe));
    CHECK_FALSE(touching(banked(-30), s, rightLow, probe));
    const TrafficPose leftHigh = poseAt(-halfWingM * c30, 0, halfWingM * s30);
    CHECK(touching(banked(30), s, leftHigh, probe));
    CHECK_FALSE(touching(banked(-30), s, leftHigh, probe));

    // Nose up: the tail goes down.
    const double p20 = degToRad(20);
    const TrafficPose tailLow = poseAt(0, tailM * std::cos(p20), tailM * std::sin(p20));
    CHECK(touching(banked(0, 20), s, tailLow, probe));
    CHECK_FALSE(touching(banked(0, 0), s, tailLow, probe));
    CHECK_FALSE(touching(banked(0, -20), s, tailLow, probe));

    // Just past a wingtip's reach and short of the tail's: only an aircraft heading east has
    // anything that far west.
    const double tailReachM = -s.midXM + 0.45 * s.lengthM;
    REQUIRE(tailReachM > wingReach(s) + 0.15);
    const TrafficPose west = poseAt(-(wingReach(s) + 0.1), 0, 0);
    CHECK(touching(poseAt(0, 0, 0, 90), s, west, probe));
    CHECK_FALSE(touching(poseAt(0, 0, 0, 0), s, west, probe));
    CHECK_FALSE(touching(poseAt(0, 0, 0, 270), s, west, probe));
}

TEST_CASE("traffic: collision wing through wing, over a fuselage and side by side") {
    const AircraftShape& s = shapeOf("c172p");
    // Wing through wing, head-on.
    CHECK(encounter(s, s, headOn(200), {2 * wingReach(s) - 0.5, 0, 0}, 0.3));
    CHECK_FALSE(encounter(s, s, headOn(200), {2 * wingReach(s) + 0.5, 0, 0}, 0.3));

    // B's wing over (or under) A's fuselage; its own body is 3 m to the side.
    const TrafficPose a = poseAt(0, 0, 0);
    for (const double side : {1.0, -1.0}) {
        for (const double gapM : {1.0, 0.1, -0.1}) {
            const double up = side * (fuselageR(s) + wingR(s) + gapM);
            CHECK_MESSAGE(touching(a, s, poseAt(3, -3, up), s) == (gapM < 0), side, " ", gapM);
            const bool passing = sweptHit(a, a, poseAt(3, -20, up), poseAt(3, 20, up), s, s);
            CHECK_MESSAGE(passing == (gapM < 0), "passing ", side, " ", gapM);
        }
    }

    // Side by side: 1 m between the real wingtips is clear; the capsules stop at 90 %.
    for (const TrafficType& t : shippedTypes()) {
        const AircraftShape& sh = t.shape;
        auto beside = [&](double apartM) {
            return sweptHit(poseAt(0, 0, 0), poseAt(0, 8, 0), poseAt(apartM, 0, 0),
                            poseAt(apartM, 8, 0), sh, sh);
        };
        CHECK_MESSAGE(!beside(sh.spanM + 1.0), t.id);
        CHECK_MESSAGE(!beside(0.9 * sh.spanM + 0.1), t.id);
        CHECK_MESSAGE(beside(0.9 * sh.spanM - 0.1), t.id);
        CHECK_MESSAGE(beside(0.9 * sh.spanM - 1.0), t.id);
    }
}

TEST_CASE("traffic: collision no tunnelling for any pair of types") {
    constexpr int kPhases = 20;
    const Motion fast = headOn(900);
    const Motion overtaking{{0, ktToMps(100), 0}, {0, ktToMps(120), 0}, 0, 0};
    const Motion crossing{{0, ktToMps(450), 0}, {ktToMps(450), 0, 0}, 0, 90};
    int runs = 0, missed = 0, falseHits = 0;
    std::string first;
    for (const TrafficType& ta : shippedTypes()) {
        for (const TrafficType& tb : shippedTypes()) {
            const AircraftShape &a = ta.shape, &b = tb.shape;
            // 10 m of clear air between the two, above and beside.
            const double up =
                std::max(fuselageR(a), wingR(a)) + std::max(fuselageR(b), wingR(b)) + 10;
            const double side = wingReach(a) + wingReach(b);
            auto expect = [&](const Motion& m, const Vec3d& miss, double phase, bool hit,
                              const char* what) {
                ++runs;
                if (encounter(a, b, m, miss, phase) == hit) return;
                ++(hit ? missed : falseHits);
                if (first.empty()) first = ta.id + " / " + tb.id + ": " + what;
            };
            for (int i = 0; i < kPhases; ++i) {
                const double phase = static_cast<double>(i) / kPhases;
                expect(fast, {0, 0, 0}, phase, true, "head-on");
                // Only the wingtips, by half a metre: the thinnest thing there is to catch.
                expect(fast, {side - 0.5, 0, 0}, phase, true, "head-on, wingtips");
                expect(fast, {0, 0, up}, phase, false, "head-on, above");
                expect(fast, {side + 10, 0, 0}, phase, false, "head-on, beside");
                expect(crossing, {0, 0, 0}, phase, true, "crossing");
                expect(crossing, {0, 0, up}, phase, false, "crossing, above");
                if (i % 4 != 0) continue;  // slow, so many ticks: fewer phases are enough
                expect(overtaking, {0, 0, 0}, phase, true, "overtaking");
                expect(overtaking, {0, 0, up}, phase, false, "overtaking, above");
                expect(overtaking, {side + 10, 0, 0}, phase, false, "overtaking, beside");
            }
        }
    }
    CHECK_MESSAGE(missed == 0, first);
    CHECK_MESSAGE(falseHits == 0, first);
    CHECK(runs == 100 * (6 * kPhases + 3 * 5));
}

TEST_CASE("traffic: collision says how far along the way the two first touch") {
    const AircraftShape& s = shapeOf("c172p");
    // Head-on, nose to nose: the capsules end 0.45 lengths ahead of the fuselage's middle.
    const double contactM = 2 * (s.midXM + 0.45 * s.lengthM);
    const double moveM = ktToMps(900) * kTrafficTickS;    // of closing in the tick
    const double substep = 1.0 / std::ceil(moveM / 0.5);  // at most 0.5 m each
    const TrafficPose a = poseAt(0, 0, 0);
    auto ahead = [](double m) { return poseAt(0, m, 0, 180); };
    for (const double share : {0.02, 0.25, 0.5, 0.77, 0.98}) {
        const double fromM = contactM + share * moveM;
        double at = -1;
        REQUIRE(sweptHit(a, a, ahead(fromM), ahead(fromM - moveM), s, s, &at));
        CHECK_MESSAGE(at >= share - 1e-6, share);
        CHECK_MESSAGE(at <= share + substep + 1e-6, share);
    }
    double at = -1;
    REQUIRE(sweptHit(a, a, ahead(contactM - 0.1), ahead(contactM - 0.1 - moveM), s, s, &at));
    CHECK(at == 0);  // touching from the start
    at = -1;
    CHECK_FALSE(sweptHit(a, a, ahead(contactM + moveM + 1), ahead(contactM + 1), s, s, &at));
    CHECK(at == -1);  // no hit: left alone
}

TEST_CASE("traffic: collision across the antimeridian and at 60 north") {
    const AircraftShape& s = shapeOf("c172p");
    const double reach = 2 * wingReach(s);
    const Motion eastWest{{ktToMps(450), 0, 0}, {-ktToMps(450), 0, 0}, 90, 270};
    for (const LatLon base : {LatLon{0, 180}, LatLon{60, 180}, LatLon{60, 10}}) {
        // Wingtip to wingtip east-west, one aircraft on each side of the base meridian.
        for (const double d : {reach - 0.5, reach + 0.5}) {
            const TrafficPose a = poseAt(-d / 2, 0, 0, 0, base.latDeg, base.lonDeg);
            const TrafficPose b = poseAt(d / 2, 0, 0, 0, base.latDeg, base.lonDeg);
            CHECK_MESSAGE(touching(a, s, b, s) == (d < reach), base.latDeg, " ", base.lonDeg);
            CHECK_MESSAGE(touching(b, s, a, s) == (d < reach), base.latDeg, " ", base.lonDeg);
        }
        // Head-on along a parallel, meeting on the meridian.
        CHECK(encounter(s, s, eastWest, {0, 0, 0}, 0.3, base.latDeg, base.lonDeg));
        CHECK_FALSE(encounter(s, s, eastWest, {0, reach + 10, 0}, 0.3, base.latDeg, base.lonDeg));
    }
}

TEST_CASE("traffic: collision ignores the height between two aircraft on the ground") {
    const AircraftShape& s = shapeOf("c172p");
    TrafficPose player = poseAt(0, 0, 0), other = poseAt(0, 0, 30);
    player.onGround = true;
    CHECK_FALSE(touching(player, s, other, s));  // airborne, 30 m above
    CHECK_FALSE(touching(other, s, player, s));
    other.onGround = true;
    CHECK(touching(player, s, other, s));
    player.onGround = false;
    CHECK_FALSE(touching(player, s, other, s));
    // ... but only the height.
    player.onGround = true;
    TrafficPose away = poseAt(2 * wingReach(s) + 0.5, 0, 30);
    away.onGround = true;
    CHECK_FALSE(touching(player, s, away, s));
}

TEST_CASE("traffic: collision tells parked, on the ground and midair apart") {
    const Standing f;
    const int parked = 0, taxiing = 1, flying = 2;

    for (const bool onGround : {true, false}) {
        const Hit h = f.hit(playerOn(f.pose(parked), onGround));
        CHECK(h.kind == HitKind::Parked);
        CHECK(h.slot == parked);
    }
    CHECK(f.hit(playerOn(f.pose(taxiing), true)).kind == HitKind::OnGround);
    CHECK(f.hit(playerOn(f.pose(taxiing), false)).kind == HitKind::OnGround);
    CHECK(f.hit(playerOn(f.pose(taxiing), true)).slot == taxiing);

    REQUIRE_FALSE(f.pose(flying).onGround);
    PlayerView p = playerOn(f.pose(flying), false);
    CHECK(f.hit(p).kind == HitKind::Midair);
    CHECK(f.hit(p).slot == flying);
    // The player on the runway, the other still 1 m above: an accident on the ground too.
    p = playerOn(f.pose(flying), true);
    p.altMslFt -= mToFt(1.0);
    CHECK(f.hit(p).kind == HitKind::OnGround);

    PlayerView clear = playerOn(f.pose(parked), true);
    clear.latDeg += 50 / kMPerDeg;
    CHECK(f.hit(clear).kind == HitKind::None);
    CHECK(f.hit(clear).slot == -1);
    // atShare counts in the traffic tick: here the player touches from the start of its part.
    const PlayerView on = playerOn(f.pose(parked), true);
    CHECK(f.hit(on).atShare == 0);
    CHECK(playerHit(f.system, shapeOf("c172p"), on, on, 0.25, 0.5).atShare == 0.25);

    CHECK(std::string(hitReason(HitKind::Midair)) == "midair collision");
    CHECK(std::string(hitReason(HitKind::OnGround)) == "hit traffic on the ground");
    CHECK(std::string(hitReason(HitKind::Parked)) == "hit a parked aircraft");
}

TEST_CASE("traffic: collision skipping the far ones changes no result") {
    VectorNavDb db;
    FlatTerrain terrain{0};
    TrafficSystem system;
    system.configure(normalOptions(TrafficDensity::Off), db, terrain, shippedTypes());
    const TrafficType& big = shippedTypes()[static_cast<size_t>(typeIndex("B747"))];
    const AircraftShape& shape = big.shape;
    auto put = [&](TrafficState state, const LatLon& where, double altFt) {
        REQUIRE(system.add(state, typeIndex("B747"), pathFrom(where, altFt, big), 0, 0));
    };
    // Parked and flying, on the antimeridian and far north.
    put(TrafficState::Parked, at(0, 0), 0);
    put(TrafficState::Enroute, at(20, 0), 5000);
    put(TrafficState::Enroute, {0, -179.9999}, 5000);
    put(TrafficState::Parked, {0, 100}, 0);
    put(TrafficState::Enroute, {78, 15}, 5000);

    // What playerHit does, without leaving anything out.
    auto plain = [&](const PlayerView& prev, const PlayerView& cur) {
        for (int i = 0; i < kMaxTraffic; ++i) {
            const TrafficAircraft& a = system.aircraft()[static_cast<size_t>(i)];
            if (a.active() && sweptHit(poseOf(prev), poseOf(cur), a.prev, a.cur, shape, big.shape))
                return i;
        }
        return -1;
    };
    int compared = 0, different = 0, hits = 0, sweptPast = 0, groundFarBelow = 0;
    for (int slot = 0; slot < 5; ++slot) {
        const TrafficPose there = system.aircraft()[static_cast<size_t>(slot)].cur;
        for (const double offM : {0.0, 20.0, 45.0, 80.0, 300.0, 990.0, 1010.0, 5000.0}) {
            for (int bearing = 0; bearing < 360; bearing += 45) {
                for (const double upM : {0.0, 8.0, 40.0, 1500.0, -1500.0}) {
                    for (const bool onGround : {false, true}) {
                        const TrafficPose off = poseAt(offM * std::sin(degToRad(bearing)),
                                                       offM * std::cos(degToRad(bearing)), 0, 0,
                                                       there.latDeg, there.lonDeg);
                        PlayerView cur = playerOn(off, onGround);
                        cur.altMslFt = there.altMslFt + mToFt(upM);
                        // Standing still, or having come from on top of the aircraft (far faster
                        // than anything flies, so that the bound has to be a wide one).
                        PlayerView prev = cur;
                        const bool moved = offM > 0 && offM <= 300;
                        if (moved) {
                            prev.latDeg = there.latDeg;
                            prev.lonDeg = there.lonDeg;
                        }
                        const int expected = plain(prev, cur);
                        const Hit h = playerHit(system, shape, prev, cur);
                        ++compared;
                        different += h.slot != expected ? 1 : 0;
                        if (expected < 0) continue;
                        ++hits;
                        sweptPast += moved && offM >= 300 ? 1 : 0;
                        groundFarBelow += onGround && upM == 1500.0 ? 1 : 0;
                    }
                }
            }
        }
    }
    CHECK(compared == 5 * 8 * 8 * 5 * 2);
    CHECK(different == 0);
    CHECK(hits > 100);
    CHECK(sweptPast > 0);       // hits with the player 300 m past by the end of the tick
    CHECK(groundFarBelow > 0);  // on the ground the height does not count, however large
}

TEST_CASE("traffic: collision test allocates nothing") {
    const Standing f;
    const PlayerView on = playerOn(f.pose(0), true), off = playerOn(f.pose(2), false);
    PlayerView clear = on;
    clear.latDeg += 1;
    int hits = 0;
    const std::size_t before = allocationCount();
    for (int i = 0; i < 100; ++i)
        for (const PlayerView& p : {on, off, clear}) hits += f.hit(p).kind != HitKind::None ? 1 : 0;
    CHECK(allocationCount() == before);
    CHECK(hits == 200);
}

TEST_CASE("sim: collision crash from outside the flight model") {
    SimFixture f;
    FlightModel& model = f.sim.flightModel();
    model.crash("midair collision");  // not started
    CHECK_FALSE(model.state().crashed);
    REQUIRE_MESSAGE(f.initText("[scenario]\nstart = cruise\naltitude_ft = 5000\n"), f.error);
    model.crash("midair collision");
    CHECK_FALSE(model.state().crashed);
    f.run(0.9);
    model.crash("midair collision");  // still within the grace
    CHECK_FALSE(model.state().crashed);
    f.run(0.2);
    model.crash("midair collision");
    REQUIRE(model.state().crashed);
    CHECK(std::string(model.state().crashReason) == "midair collision");

    const AircraftState at = model.state();
    model.crash("hit a parked aircraft");  // the first reason stays
    f.run(2);
    CHECK(model.state().crashed);
    CHECK(std::string(model.state().crashReason) == "midair collision");
    CHECK(model.state().simTimeS == at.simTimeS);
    CHECK(model.state().latDeg == at.latDeg);
    CHECK(model.state().lonDeg == at.lonDeg);
    CHECK(model.state().altMslFt == at.altMslFt);

    REQUIRE(model.restart());
    CHECK_FALSE(model.state().crashed);
    CHECK(model.state().crashReason[0] == 0);
    f.run(1.5);
    model.crash("hit a parked aircraft");
    CHECK(model.state().crashed);
    CHECK(std::string(model.state().crashReason) == "hit a parked aircraft");

    // A resumed flight has the same grace.
    REQUIRE_MESSAGE(f.sim.init(f.sim.scenario(), "", f.error), f.error);
    f.run(20);
    Scenario resumed = f.sim.scenario();
    std::string plan;
    resumed.resume = captureResume(f.sim, "", plan);
    REQUIRE_MESSAGE(f.sim.init(resumed, "", f.error), f.error);
    REQUIRE(f.sim.resumedFrom() != nullptr);
    f.run(0.5);
    model.crash("midair collision");
    CHECK_FALSE(model.state().crashed);
    f.run(1);
    model.crash("midair collision");
    CHECK(model.state().crashed);
}

TEST_CASE("sim: collision head-on ends the flight and the picture stands still") {
    SimFixture f;
    REQUIRE_MESSAGE(f.initFile("traffic_midair_xtst.ini"), f.error);
    FlightRecorder recorder;
    recorder.begin(f.sim.scenario(), "c172p", "2026-12-23T12:00:00Z", f.sim.aircraft());
    for (int i = 0; i < 90 * kSimHz && !f.sim.aircraft().crashed; ++i) f.sim.stepOnce();
    REQUIRE(f.sim.aircraft().crashed);
    CHECK(std::string(f.sim.aircraft().crashReason) == "midair collision");
    const double atS = f.sim.aircraft().simTimeS;
    CHECK(std::fabs(atS - 60.0) <= 0.5);

    const traffic::TrafficAircraft* a = placedOne(f.sim);
    REQUIRE(a != nullptr);
    const traffic::TrafficAircraft then = *a;
    // Within the step of the contact: the flight started on a traffic tick.
    const double alpha = f.sim.trafficAlpha();
    const long stepInTick = (std::lround(atS * kSimHz) - 1) % 12 + 1;
    CHECK(alpha >= (stepInTick - 1) / 12.0 - 1e-9);
    CHECK(alpha <= stepInTick / 12.0 + 1e-9);
    const double drawnM = drawnDistanceM(f.sim);
    std::printf("midair: crash at %.3f s, alpha %.3f, %.2f m between the reference points\n", atS,
                alpha, drawnM);
    CHECK(drawnM < 8);  // nose to nose
    f.run(5);
    f.sim.advance(1.0 / 60);
    CHECK(f.sim.trafficAlpha() == alpha);
    CHECK(a->id == then.id);
    CHECK(a->prev.lonDeg == then.prev.lonDeg);
    CHECK(a->cur.lonDeg == then.cur.lonDeg);
    CHECK(f.sim.aircraft().simTimeS == atS);

    // What the flight log and the HUD say.
    recorder.update(f.sim.aircraft(), atS, false);
    const std::string outcome = recorder.end(FlightEnd::Crash).outcome;
    CHECK(outcome == "CRASHED: MIDAIR COLLISION");
    char text[64];
    formatWarning(text, sizeof text, WarningId::Crash, f.sim.aircraft());
    CHECK(std::string(text) == "CRASH: midair collision");
    std::printf("midair: log outcome '%s', HUD '%s'\n", outcome.c_str(), text);
}

TEST_CASE("sim: collision the other aircraft is still ahead in the crash picture") {
    SimFixture f;
    Scenario scenario;
    REQUIRE_MESSAGE(
        loadScenario(f.paths.asset("assets/scenarios/traffic_midair_xtst.ini"), scenario, f.error),
        f.error);
    const double startLonDeg = scenario.traffic.placed.at(0).lonDeg;
    const double mPerDegLon = kMPerDeg * std::cos(degToRad(scenario.traffic.placed.at(0).latDeg));
    // ac1 starts 0 to 10 m further along its track: the contact falls elsewhere in the tick.
    for (int shiftM = 0; shiftM <= 10; ++shiftM) {
        scenario.traffic.placed.at(0).lonDeg = startLonDeg + shiftM / mPerDegLon;
        REQUIRE_MESSAGE(f.sim.init(scenario, "", f.error), f.error);
        for (int i = 0; i < 90 * kSimHz && !f.sim.aircraft().crashed; ++i) f.sim.stepOnce();
        REQUIRE(f.sim.aircraft().crashed);
        const double aheadM = drawnAheadM(f.sim);
        std::printf("phase +%2d m: crash at %.3f s, alpha %.3f, drawn %.2f m ahead\n", shiftM,
                    f.sim.aircraft().simTimeS, f.sim.trafficAlpha(), aheadM);
        // In front of the eye, or nothing of it is drawn (TrafficDrawList).
        CHECK_MESSAGE(aheadM > f.sim.aircraft().eyeBodyM[0], shiftM);
        CHECK_MESSAGE(aheadM <= 2 * shapeOf("c172p").lengthM, shiftM);
    }
}

TEST_CASE("sim: collision a near miss is one") {
    SimFixture f;
    REQUIRE_MESSAGE(f.initFile("traffic_nearmiss_xtst.ini"), f.error);
    const traffic::TrafficAircraft* a = placedOne(f.sim);
    REQUIRE(a != nullptr);
    REQUIRE(a->cur.lonDeg < f.sim.aircraft().lonDeg);  // ahead of a player heading west
    double closestM = 1e9, closestAtS = 0, perTickM = 0;
    for (int i = 0; i < 70 * kSimHz; ++i) {
        f.sim.stepOnce();
        const double d = drawnDistanceM(f.sim);
        if (d < closestM) {
            closestM = d;
            closestAtS = f.sim.aircraft().simTimeS;
        }
    }
    CHECK_FALSE(f.sim.aircraft().crashed);
    CHECK(a->cur.lonDeg > f.sim.aircraft().lonDeg);  // and now behind it
    CHECK(closestM == doctest::Approx(ftToM(100)).epsilon(0.05));
    CHECK(std::fabs(closestAtS - 60.0) <= 0.5);
    perTickM = ktToMps(f.sim.aircraft().gsKt + a->cur.gsKt) * kTrafficTickS;
    std::printf("near miss: closest %.2f m at %.2f s, %.2f m of closing per tick\n", closestM,
                closestAtS, perTickM);
}

TEST_CASE("sim: collision waits for the grace after a start") {
    // On top of the player from the start and flying with it.
    SimFixture f;
    REQUIRE_MESSAGE(f.initText("[scenario]\nstart = cruise\naltitude_ft = 5000\n"
                               "[traffic]\nac1 = c172p, 40, -100, 5000, 270, 113, 60\n"
                               "ac1_hold = 1\n"),
                    f.error);
    const traffic::TrafficAircraft* a = placedOne(f.sim);
    REQUIRE(a != nullptr);
    REQUIRE(drawnDistanceM(f.sim) < 1);
    const double startLonDeg = a->cur.lonDeg;
    f.run(0.5);
    CHECK_FALSE(f.sim.aircraft().crashed);
    CHECK(a->cur.lonDeg != startLonDeg);  // refused hits do not stop the traffic
    f.run(0.45);
    CHECK_FALSE(f.sim.aircraft().crashed);
    f.run(0.35);
    REQUIRE(f.sim.aircraft().crashed);
    CHECK(f.sim.aircraft().simTimeS <= 1.2);
    CHECK(std::string(f.sim.aircraft().crashReason) == "midair collision");
}

TEST_CASE("sim: collision on the takeoff roll into an aircraft on the runway") {
    const std::string runway = "[scenario]\nstart = runway\n[inputs]\n0.5 = brakes 0\n"
                               "0.6 = parkingbrake 0\n0.7 = throttle 1\n";
    SimFixture f;
    REQUIRE_MESSAGE(f.initText(runway), f.error);
    // 80 m down runway 27.
    double latDeg = 0, lonDeg = 0;
    destinationPoint(f.sim.aircraft().latDeg, f.sim.aircraft().lonDeg, degToRad(270), 80, latDeg,
                     lonDeg);
    char line[160];
    std::snprintf(line, sizeof line, "[traffic]\nac1 = c172p, %.7f, %.7f, %.0f, 0, 0, 600\n",
                  latDeg, lonDeg, static_cast<double>(SyntheticNavDb::kElevFt));
    REQUIRE_MESSAGE(f.initText(runway + line), f.error);
    const traffic::TrafficAircraft* a = placedOne(f.sim);
    REQUIRE(a != nullptr);
    REQUIRE(a->cur.onGround);
    f.run(3);
    CHECK_FALSE(f.sim.aircraft().crashed);  // still short of it
    for (int i = 0; i < 40 * kSimHz && !f.sim.aircraft().crashed; ++i) f.sim.stepOnce();
    REQUIRE(f.sim.aircraft().crashed);
    CHECK(std::string(f.sim.aircraft().crashReason) == "hit traffic on the ground");
    CHECK(f.sim.aircraft().wowAny);
    CHECK(f.sim.aircraft().gsKt > 10);
    CHECK(drawnDistanceM(f.sim) < 12);
    std::printf("takeoff roll: hit at %.2f s, %.0f kt, %.1f m between the reference points\n",
                f.sim.aircraft().simTimeS, static_cast<double>(f.sim.aircraft().gsKt),
                drawnDistanceM(f.sim));
}

TEST_CASE("sim: traffic alert once, well before a midair collision") {
    SimFixture f;
    REQUIRE_MESSAGE(f.initFile("traffic_midair_xtst.ini"), f.error);
    Alerts alerts(f.sim);
    for (int i = 0; i < 90 * kSimHz && !f.sim.aircraft().crashed; ++i) {
        f.sim.stepOnce();
        alerts.update(f.sim);
    }
    REQUIRE(f.sim.aircraft().crashed);
    REQUIRE(alerts.n == 1);
    const double aheadS = f.sim.aircraft().simTimeS - alerts.atS;
    CHECK(aheadS >= 20);
    CHECK(aheadS <= 40);
    double distNm = 0;
    CHECK(std::sscanf(alerts.text.c_str(), "TRAFFIC 12 O'CLOCK LEVEL %lf NM", &distNm) == 1);
    CHECK(alerts.text.find(" NM") != std::string::npos);
    CHECK(distNm > 1);
    CHECK(distNm < 3);
    std::printf("midair: alert at %.2f s, %.2f s before the crash: '%s'\n", alerts.atS, aheadS,
                alerts.text.c_str());
}

TEST_CASE("sim: traffic alert once in a near miss, and gone after it") {
    SimFixture f;
    REQUIRE_MESSAGE(f.initFile("traffic_nearmiss_xtst.ini"), f.error);
    Alerts alerts(f.sim);
    bool atThePass = false;
    int activeAfter = 0;
    for (int i = 0; i < 110 * kSimHz; ++i) {
        f.sim.stepOnce();
        alerts.update(f.sim);
        const double simTimeS = f.sim.aircraft().simTimeS;
        if (std::fabs(simTimeS - 60) < 0.5) atThePass = f.sim.trafficAlert().active();
        if (simTimeS >= 75 && f.sim.trafficAlert().active()) ++activeAfter;
    }
    CHECK_FALSE(f.sim.aircraft().crashed);
    CHECK(alerts.n == 1);
    CHECK(atThePass);
    CHECK(activeAfter == 0);
    std::printf("near miss: alert at %.2f s: '%s'\n", alerts.atS, alerts.text.c_str());
}

TEST_CASE("sim: traffic alert quiet while the player stands on the runway") {
    const std::string runway = "[scenario]\nstart = runway\n";
    SimFixture f;
    REQUIRE_MESSAGE(f.initText(runway), f.error);
    const std::string traffic =
        oncomingFromWest(f.sim, nmToM(1.5), SyntheticNavDb::kElevFt + 200.0);
    REQUIRE_MESSAGE(f.initText(runway + traffic), f.error);
    Alerts alerts(f.sim);
    int threatSteps = 0, shownSteps = 0;
    for (int i = 0; i < 70 * kSimHz; ++i) {
        f.sim.stepOnce();
        alerts.update(f.sim);
        threatSteps += onCourse(f.sim) ? 1 : 0;
        shownSteps += f.sim.trafficAlert().active() ? 1 : 0;
    }
    CHECK_FALSE(f.sim.aircraft().crashed);  // it passes over
    CHECK(f.sim.aircraft().wowAny);
    CHECK(threatSteps > 20 * kSimHz);  // it would be one in the air
    CHECK(alerts.n == 0);
    CHECK(shownSteps == 0);
}

TEST_CASE("sim: traffic alert quiet low on final, not higher up") {
    for (const bool low : {true, false}) {
        const std::string approach =
            std::string("[scenario]\nstart = final\ndistance_nm = ") + (low ? "1.0" : "1.8") + "\n";
        SimFixture f;
        REQUIRE_MESSAGE(f.initText(approach), f.error);
        const std::string traffic = oncomingFromWest(f.sim, nmToM(1.0), f.sim.aircraft().altMslFt);
        REQUIRE_MESSAGE(f.initText(approach + traffic), f.error);
        Alerts alerts(f.sim);
        int threatSteps = 0;
        for (int i = 0; i < 8 * kSimHz; ++i) {
            f.sim.stepOnce();
            alerts.update(f.sim);
            threatSteps += onCourse(f.sim) ? 1 : 0;
        }
        CHECK((f.sim.aircraft().altAglFt < 400) == low);
        CHECK(threatSteps > 4 * kSimHz);
        CHECK(alerts.n == (low ? 0 : 1));
    }
}

TEST_CASE("sim: traffic alert goes with the flight") {
    SimFixture f;
    Scenario scenario;
    REQUIRE_MESSAGE(
        loadScenario(f.paths.asset("assets/scenarios/traffic_midair_xtst.ini"), scenario, f.error),
        f.error);
    scenario.traffic.density.reset();  // so that the setting can be changed in flight
    REQUIRE_MESSAGE(f.sim.init(scenario, "", f.error), f.error);
    f.run(40);
    REQUIRE(f.sim.trafficAlert().active());
    const unsigned n = f.sim.trafficAlert().count();

    // A new density fills the pool again: nothing is left of the alert, and it is said again.
    REQUIRE(f.sim.setTrafficDensity(TrafficDensity::Light));
    CHECK_FALSE(f.sim.trafficAlert().active());
    CHECK(std::string(f.sim.trafficAlert().text()).empty());
    CHECK(f.sim.trafficAlert().count() == n);
    f.run(2);
    REQUIRE(f.sim.trafficAlert().active());
    CHECK(f.sim.trafficAlert().count() == n + 1);

    // A new flight without traffic has no tick to take it down.
    REQUIRE_MESSAGE(f.initText("[scenario]\nstart = cruise\naltitude_ft = 5000\n"), f.error);
    CHECK_FALSE(f.sim.trafficAlert().active());
    CHECK(std::string(f.sim.trafficAlert().text()).empty());
    CHECK(f.sim.trafficAlert().count() == n + 1);
}

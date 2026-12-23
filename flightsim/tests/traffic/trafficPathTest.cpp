#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

#include "core/Paths.h"
#include "core/Units.h"
#include "nav/FlyBy.h"
#include "traffic/TrafficPath.h"

using namespace fsim;
using namespace fsim::traffic;

namespace {

TrafficType shippedType(const char* id) {
    static const std::vector<TrafficType> types = [] {
        const Paths paths = Paths::resolve({});
        std::vector<TrafficType> t;
        std::string error;
        loadTrafficTypes(paths.asset("assets/traffic/types.ini"), paths.asset("assets/aircraft"), t,
                         error);
        return t;
    }();
    const int i = findTrafficType(types, id);
    REQUIRE(i >= 0);
    return types[static_cast<size_t>(i)];
}

constexpr double kMPerDeg = kEarthRadiusM * kRadPerDeg;

// Points as east / north NM from an origin.
struct Field {
    double latDeg = 45, lonDeg = -122;
    TrafficPathPoint at(double eastNm, double northNm, double altFt, double iasKt,
                        HeightRule rule = HeightRule::TypeRate) const {
        TrafficPathPoint p;
        p.latDeg = latDeg + nmToM(northNm) / kMPerDeg;
        p.lonDeg = wrap180(lonDeg + nmToM(eastNm) / (kMPerDeg * std::cos(degToRad(latDeg))));
        p.altMslFt = altFt;
        p.iasKt = static_cast<float>(iasKt);
        p.heightRule = rule;
        return p;
    }
};

struct Hop {
    double courseDeg, distNm, altFt, iasKt;
    HeightRule rule = HeightRule::TypeRate;
};
// A path of legs flown one after the other from the field's origin.
std::vector<TrafficPathPoint> route(const Field& f, double altFt, double iasKt,
                                    const std::vector<Hop>& legs) {
    std::vector<TrafficPathPoint> out{f.at(0, 0, altFt, iasKt)};
    double e = 0, n = 0;
    for (const Hop& l : legs) {
        e += l.distNm * std::sin(degToRad(l.courseDeg));
        n += l.distNm * std::cos(degToRad(l.courseDeg));
        out.push_back(f.at(e, n, l.altFt, l.iasKt, l.rule));
    }
    return out;
}

bool build(TrafficPath& path, const std::vector<TrafficPathPoint>& pts, const TrafficType& type,
           const TrafficWind& wind = {}) {
    return path.build(pts.data(), static_cast<int>(pts.size()), type, wind);
}

// The worst of everything seen along one or more paths.
struct Worst {
    double moveM = 0;  // position step beyond the distance flown and 1.5 % frame distortion
    double trackDeg = 0, headingDeg = 0, rollStepDeg = 0, pitchStepDeg = 0;
    double heightM = 0;                 // height step beyond the type's slope
    double rollDeg = 0, needDeg = 0;    // the pose's bank, and the bank the track change needs
    double vsFrac = 0, trueVsFrac = 0;  // of the type's rate: the pose's, and dh/ds * gs
    double iasOutKt = 0, accelKtps = 0;
    double pointFt = 0, pointKt = 0;

    static void take(double& worst, double v) { worst = std::max(worst, v); }
};

// A corner under 1 degree has no arc: the track steps, so there is no bank to judge it by.
bool acrossKink(const TrafficPath& path, const std::vector<TrafficPathPoint>& pts, double s0M,
                double s1M) {
    auto course = [&](int i) {
        return initialBearingTrueRad(pts[i].latDeg, pts[i].lonDeg, pts[i + 1].latDeg,
                                     pts[i + 1].lonDeg);
    };
    for (int i = 1; i + 1 < path.pointCount(); ++i) {
        if (path.pointDistM(i) < s0M || path.pointDistM(i) > s1M) continue;
        if (std::fabs(wrapPi(course(i) - course(i - 1))) < degToRad(1.5)) return true;
    }
    return false;
}

void walk(const TrafficPath& path, const std::vector<TrafficPathPoint>& pts,
          const TrafficType& type, Worst& w) {
    for (int i = 0; i < path.pointCount(); ++i) {
        const double s = path.pointDistM(i);
        Worst::take(w.pointFt, std::fabs(path.sample(s).altMslFt - pts[i].altMslFt));
        Worst::take(w.pointKt, std::fabs(path.iasKtAt(s) - pts[i].iasKt));
    }
    double s = 0;
    TrafficPose a = path.sample(0);
    double iasA = path.iasKtAt(0);
    while (s < path.lengthM()) {
        // One 10 Hz tick of flight, at most 5 m.
        const double next =
            std::min(path.lengthM(), s + std::clamp(ktToMps(a.gsKt) * kTrafficTickS, 1.0, 5.0));
        const double ds = next - s;
        const TrafficPose b = path.sample(next);
        const double iasB = path.iasKtAt(next);
        const double distM = greatCircleDistM(a.latDeg, a.lonDeg, b.latDeg, b.lonDeg);
        const double dTrack = wrapPi(double(b.trackTrueRad) - a.trackTrueRad);
        const double dh = ftToM(b.altMslFt - a.altMslFt);
        const double gsMps = ktToMps(0.5 * (a.gsKt + b.gsKt));
        const double rateMps = fpmToMps(dh > 0 ? type.climbFpm : type.descentFpm);

        Worst::take(w.moveM, std::fabs(distM - ds) - 0.015 * ds);
        Worst::take(w.trackDeg, std::fabs(radToDeg(dTrack)));
        Worst::take(w.headingDeg,
                    std::fabs(radToDeg(wrapPi(double(b.headingTrueRad) - a.headingTrueRad))));
        Worst::take(w.rollStepDeg, std::fabs(radToDeg(b.rollRad - a.rollRad)));
        Worst::take(w.pitchStepDeg, std::fabs(radToDeg(b.pitchRad - a.pitchRad)));
        Worst::take(w.heightM, std::fabs(dh) - rateMps / gsMps * ds);
        Worst::take(w.rollDeg, std::fabs(radToDeg(b.rollRad)));
        Worst::take(w.vsFrac, b.vsFpm > 0 ? b.vsFpm / type.climbFpm : -b.vsFpm / type.descentFpm);
        if (ds > 0.5) {
            if (!acrossKink(path, pts, s, next))
                Worst::take(w.needDeg, radToDeg(std::atan(gsMps * gsMps * std::fabs(dTrack) /
                                                          distM / kStdGravityMps2)));
            Worst::take(w.trueVsFrac, std::fabs(dh) / ds * gsMps / rateMps);
            Worst::take(w.accelKtps, std::fabs(iasB - iasA) / (ds / gsMps));
        }
        Worst::take(w.iasOutKt, std::max(type.minKt - iasB, iasB - type.maxKt));
        s = next;
        a = b;
        iasA = iasB;
    }
}

void checkWorst(const Worst& w) {
    CHECK(w.moveM < 0.05);
    CHECK(w.trackDeg < 1.0);
    CHECK(w.headingDeg < 1.0);
    CHECK(w.rollStepDeg < 1.0);
    CHECK(w.pitchStepDeg < 1.0);
    CHECK(w.heightM < 1.0);
    CHECK(w.rollDeg <= kMaxPathBankDeg);
    CHECK(w.needDeg <= kMaxPathBankDeg + 0.1);
    CHECK(w.vsFrac <= 1.01);
    CHECK(w.trueVsFrac <= 1.01);
    CHECK(w.iasOutKt <= 0);
    CHECK(w.accelKtps <= kMaxSpeedChangeKtps * 1.01);
    CHECK(w.pointFt < 1.0);
    CHECK(w.pointKt < 0.01);
}

struct Case {
    const char* name;
    const char* type;
    std::vector<TrafficPathPoint> pts;
};

std::vector<Case> handMade() {
    const Field f;
    const Field dateLine{10, 179.95}, north{65, 20};
    const double b737 = 250;
    std::vector<Case> out;
    out.push_back({"right", "c172p", route(f, 3000, 100, {{0, 2, 3000, 100}, {90, 2, 3000, 100}})});
    out.push_back({"left", "c310", route(f, 3000, 130, {{0, 3, 3000, 130}, {270, 3, 3000, 130}})});
    out.push_back({"135", "c172p", route(f, 3000, 90, {{20, 3, 3000, 90}, {154.9, 3, 3000, 90}})});
    out.push_back(
        {"30", "737", route(f, 12000, b737, {{300, 6, 12000, b737}, {330, 6, 12000, b737}})});
    out.push_back(
        {"kink", "737", route(f, 12000, b737, {{80, 6, 12000, b737}, {80.9, 6, 12000, b737}})});
    out.push_back({"box", "c172p",
                   route(f, 1000, 75,
                         {{0, 2.0, 1500, 80},
                          {270, 1.5, 1800, 90},
                          {180, 3.8, 1800, 90},
                          {90, 1.5, 1500, 75},
                          {0, 3.2, 800, 65, HeightRule::Straight}})});
    out.push_back({"60 NM", "737",
                   route(f, 5000, 180,
                         {{90, 12, 9000, 250},
                          {120, 12, 12000, 300},
                          {90, 12, 12000, 300},
                          {60, 12, 9000, 250},
                          {90, 11, 6000, 160}})});
    out.push_back({"glide", "737",
                   route(f, 3000, 180,
                         {{270, 3, 3000, 140},
                          {270, 9.42, 3000 - std::tan(degToRad(3.0)) * nmToFt(9.42), 140,
                           HeightRule::Straight}})});
    out.push_back(
        {"180 E/W", "c310", route(dateLine, 4000, 150, {{90, 6, 4000, 150}, {45, 6, 5000, 150}})});
    out.push_back({"65 N", "737",
                   route(north, 9000, b737,
                         {{90, 15, 9000, b737}, {0, 15, 9000, b737}, {270, 15, 9000, b737}})});
    return out;
}

// Deterministic on every platform (std distributions are not).
struct Rng {
    std::mt19937 gen{12345u};
    double uniform(double lo, double hi) { return lo + (hi - lo) * (gen() / 4294967296.0); }
};

}  // namespace

TEST_CASE("traffic: hand-made paths are smooth, reach their heights and keep the limits") {
    const TrafficWind winds[] = {{0, 0}, {40, 30}, {220, 30}};
    for (const Case& c : handMade()) {
        const TrafficType type = shippedType(c.type);
        for (const TrafficWind& wind : winds) {
            CAPTURE(std::string(c.name));
            CAPTURE(wind.fromTrueDeg);
            CAPTURE(wind.kt);
            TrafficPath path;
            REQUIRE(build(path, c.pts, type, wind));
            CHECK(path.pointCount() == static_cast<int>(c.pts.size()));
            Worst w;
            walk(path, c.pts, type, w);
            checkWorst(w);
        }
    }
}

TEST_CASE("traffic: 200 random paths are smooth and keep the limits") {
    const char* const ids[] = {"c172p", "c310", "737"};
    const double legNm[][2] = {{0.8, 2.5}, {1.0, 3.0}, {3.0, 8.0}};
    const TrafficType types[] = {shippedType(ids[0]), shippedType(ids[1]), shippedType(ids[2])};
    Rng rng;
    Worst worst[3];
    int built = 0, tried = 0;
    while (built < 200 && tried < 20000) {
        const int k = tried++ % 3;
        const TrafficType& t = types[k];
        const double top = std::min<double>(t.maxKt, t.cruiseKt + 20);
        double course = rng.uniform(0, 360), alt = rng.uniform(3000, 9000);
        double ias = rng.uniform(t.minKt, top);
        std::vector<Hop> legs(static_cast<size_t>(rng.uniform(1, 6)));
        const double startAlt = alt, startIas = ias;
        for (Hop& l : legs) {
            course += rng.uniform(-130, 130);
            const double dist = rng.uniform(legNm[k][0], legNm[k][1]);
            if (rng.uniform(0, 1) < 0.5) alt += rng.uniform(-150, 150) * dist;
            if (rng.uniform(0, 1) < 0.5)
                ias = std::clamp(ias + rng.uniform(-10, 10) * dist, double(t.minKt), top);
            l = {course, dist, alt, ias,
                 rng.uniform(0, 1) < 0.25 ? HeightRule::Straight : HeightRule::TypeRate};
        }
        const Field f{rng.uniform(-60, 60), rng.uniform(-180, 180)};
        const TrafficWind wind{static_cast<float>(rng.uniform(0, 360)),
                               rng.uniform(0, 1) < 0.5 ? 0.0f : 30.0f};
        const auto pts = route(f, startAlt, startIas, legs);
        TrafficPath path;
        if (!build(path, pts, t, wind)) continue;
        ++built;
        walk(path, pts, t, worst[k]);
    }
    REQUIRE(built == 200);
    for (int k = 0; k < 3; ++k) {
        CAPTURE(std::string(ids[k]));
        checkWorst(worst[k]);
    }
}

TEST_CASE("traffic: the arc agrees with the navigator's fly-by turn") {
    const Field f;
    const TrafficType c172 = shippedType("c172p");
    for (const double turnDeg : {-100.0, 30.0, 90.0}) {
        CAPTURE(turnDeg);
        const auto pts = route(f, 3000, 100, {{40, 3, 3000, 100}, {40 + turnDeg, 3, 3000, 100}});
        TrafficPath path;
        REQUIRE(build(path, pts, c172));
        const double radiusNm = flyByRadiusNm(tasKtFromIas(100, 3000), 22);
        const FlyByTurn t =
            flyByTurn({pts[0].latDeg, pts[0].lonDeg}, {pts[1].latDeg, pts[1].lonDeg},
                      {pts[2].latDeg, pts[2].lonDeg}, radiusNm);
        REQUIRE(t.valid);
        const double halfArcM = 0.5 * nmToM(radiusNm) * degToRad(std::fabs(t.turnDeg));
        const TrafficPose in = path.sample(path.pointDistM(1) - halfArcM);
        const TrafficPose out = path.sample(path.pointDistM(1) + halfArcM);
        const double tolM = 0.01 * nmToM(radiusNm);
        CHECK(greatCircleDistM(in.latDeg, in.lonDeg, t.start.latDeg, t.start.lonDeg) < tolM);
        CHECK(greatCircleDistM(out.latDeg, out.lonDeg, t.end.latDeg, t.end.lonDeg) < tolM);
        // The bank in the middle of the arc is the design bank, to the side of the turn.
        const double rollDeg = radToDeg(path.sample(path.pointDistM(1)).rollRad);
        if (std::fabs(turnDeg) > 60)
            CHECK(rollDeg == doctest::Approx(turnDeg > 0 ? 22 : -22).epsilon(0.02));
        else
            CHECK(rollDeg * turnDeg > 0);
    }
}

TEST_CASE("traffic: the wind triangle points the nose into the wind") {
    const Field f;
    const TrafficType c172 = shippedType("c172p");
    const auto pts = route(f, 3000, 100, {{0, 3, 3000, 100}});
    const double tas = tasKtFromIas(100, 3000), windKt = 30;
    const double across = std::sqrt(tas * tas - windKt * windKt);
    const double driftDeg = radToDeg(std::asin(windKt / tas));
    struct Row {
        float fromDeg;
        double gsKt, headingDeg;
    };
    const Row rows[] = {{0, tas - windKt, 0},
                        {180, tas + windKt, 0},
                        {270, across, 360 - driftDeg},  // from the left: nose left of the track
                        {90, across, driftDeg}};
    for (const Row& r : rows) {
        CAPTURE(r.fromDeg);
        TrafficPath path;
        REQUIRE(build(path, pts, c172, {r.fromDeg, static_cast<float>(windKt)}));
        const TrafficPose p = path.sample(path.lengthM() / 2);
        CHECK(p.gsKt == doctest::Approx(r.gsKt).epsilon(1e-4));
        CHECK(std::fabs(wrapPi(p.headingTrueRad - degToRad(r.headingDeg))) < degToRad(0.01));
        CHECK(std::fabs(wrapPi(p.trackTrueRad)) < degToRad(0.01));
    }
}

TEST_CASE("traffic: pitch follows the path and the speed") {
    const Field f;
    const TrafficType c172 = shippedType("c172p");
    TrafficPath path;
    REQUIRE(build(path, route(f, 3000, c172.minKt, {{0, 3, 3000, c172.minKt}}), c172));
    CHECK(radToDeg(path.sample(1000).pitchRad) == doctest::Approx(4.0));
    REQUIRE(build(path, route(f, 3000, 120, {{0, 3, 3000, 120}}), c172));
    CHECK(radToDeg(path.sample(1000).pitchRad) == doctest::Approx(1.0));
    REQUIRE(build(path, route(f, 3000, 120, {{0, 4, 4000, 120}}), c172));
    const TrafficPose climbing = path.sample(500);
    // The slope is set by the fastest ground speed of the leg, at its top.
    CHECK(climbing.vsFpm <= c172.climbFpm);
    CHECK(climbing.vsFpm >= c172.climbFpm * 0.97f);
    CHECK(climbing.pitchRad > degToRad(3.0));
    CHECK_FALSE(climbing.gearDown);
    CHECK_FALSE(climbing.onGround);
    CHECK(path.sample(-10).latDeg == path.sample(0).latDeg);
    CHECK(path.sample(1e9).latDeg == path.sample(path.lengthM()).latDeg);
}

TEST_CASE("traffic: build refuses what cannot be flown and leaves the path empty") {
    const Field f;
    const TrafficType c172 = shippedType("c172p"), b737 = shippedType("737");
    const auto good = route(f, 3000, 100, {{0, 3, 3000, 100}});
    TrafficPath path;
    CHECK(path.empty());
    CHECK(path.sample(10).gsKt == 0);

    auto refused = [&](const std::vector<TrafficPathPoint>& pts, const TrafficType& type,
                       const TrafficWind& wind = {}) {
        REQUIRE(build(path, good, c172));
        return !build(path, pts, type, wind) && path.empty() && path.lengthM() == 0;
    };

    // Point count.
    CHECK(refused({good[0]}, c172));
    CHECK(refused(std::vector<TrafficPathPoint>(kMaxPathPoints + 1, good[0]), c172));
    std::vector<Hop> many(kMaxPathPoints - 1, Hop{0, 1, 3000, 100});
    CHECK(build(path, route(f, 3000, 100, many), c172));
    // Too long, no length, too far north.
    CHECK(refused(route(f, 9000, 250, {{0, 61, 9000, 250}}), b737));
    CHECK(refused({good[0], good[0]}, c172));
    CHECK(refused(route(Field{86, 0}, 3000, 100, {{90, 3, 3000, 100}}), c172));
    // Corners: too sharp, and an arc that does not fit into its legs.
    CHECK(refused(route(f, 3000, 100, {{0, 3, 3000, 100}, {150, 3, 3000, 100}}), c172));
    CHECK(refused(route(f, 3000, 100, {{0, 0.1, 3000, 100}, {90, 3, 3000, 100}}), c172));
    // Speed outside the type's limits.
    CHECK(refused(route(f, 3000, 100, {{0, 3, 3000, c172.minKt - 1}}), c172));
    CHECK(refused(route(f, 3000, 100, {{0, 3, 3000, c172.maxKt + 1}}), c172));
    // Height changes that do not fit: climb, descent, and a straight line too steep.
    CHECK(refused(route(f, 3000, 100, {{0, 2, 6000, 100}}), c172));
    CHECK(refused(route(f, 6000, 100, {{0, 2, 3000, 100}}), c172));
    CHECK(refused(route(f, 4000, 100, {{0, 2, 3000, 100, HeightRule::Straight}}), c172));
    // A speed change that does not fit.
    CHECK(refused(route(f, 3000, 300, {{0, 1, 3000, 150}}), b737));
    CHECK(refused(route(f, 3000, 150, {{0, 1, 3000, 300}}), b737));
    // Wind: too much across, too little over the ground.
    CHECK(refused(route(f, 1000, 70, {{0, 3, 1000, 70}}), c172, {90, 70}));
    CHECK(refused(route(f, 0, 65, {{0, 3, 0, 65}}), c172, {0, 50}));
    // Bank: the height, and with it the true airspeed, rises too far along the arc.
    TrafficType rocket = c172;
    rocket.climbFpm = 30000;
    const auto turnUp = route(f, 1000, 120, {{0, 5, 1000, 120}, {130, 5, 21000, 120}});
    CHECK(build(path, route(f, 1000, 120, {{0, 5, 1000, 120}, {130, 5, 2000, 120}}), rocket));
    CHECK(refused(turnUp, rocket));
}

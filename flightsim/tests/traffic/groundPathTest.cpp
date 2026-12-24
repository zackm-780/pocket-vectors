// A6: the way of one aircraft on the ground: lines, arcs and the speed on them.

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

#include "core/Geo.h"
#include "core/Units.h"
#include "traffic/GroundFlow.h"

using namespace fsim;
using namespace fsim::traffic;
using world::Pt2;

namespace {

std::unique_ptr<GroundPath> pathAlong(const std::vector<Pt2>& points, double radiusM = 10,
                                      const double* headingRad = nullptr) {
    auto path = std::make_unique<GroundPath>();
    const std::vector<double> radius(points.size(), radiusM);
    REQUIRE(
        path->append(points.data(), radius.data(), static_cast<int>(points.size()), headingRad));
    path->finish(false, 0);
    return path;
}
bool refused(const std::vector<Pt2>& points) {
    auto path = std::make_unique<GroundPath>();
    const std::vector<double> radius(points.size(), 10.0);
    const bool made =
        path->append(points.data(), radius.data(), static_cast<int>(points.size()), nullptr);
    return !made && path->count == 0 && path->lengthM == 0;
}
double distM(const Pt2& a, const Pt2& b) {
    return std::hypot(a.eM - b.eM, a.nM - b.nM);
}
// Positions and headings have no steps anywhere along it.
bool continuous(const GroundPath& path) {
    constexpr double kStepM = 0.05;
    GroundPath::At was = path.at(0);
    for (double s = kStepM; s < path.lengthM; s += kStepM) {
        const GroundPath::At now = path.at(s);
        // On an arc of 1.5 m, the smallest, the heading turns 2 degrees in such a step.
        if (distM(was.at, now.at) > kStepM + 1e-6 ||
            std::fabs(wrapPi(now.headingRad - was.headingRad)) > degToRad(2))
            return false;
        was = now;
    }
    return true;
}

// Drives it as the movers do, braking for stopM; the seconds taken to come to toM or to stand.
struct Run {
    double seconds = 0, alongM = 0, mps = 0, mostMps = 0, mostBrakeMps2 = 0;
};
Run drive(const GroundPath& path, double toM, double stopM) {
    constexpr double kDtS = 0.01;
    Run r;
    while (r.alongM < toM && r.seconds < 1000) {
        const double wanted = path.speedMps(r.alongM, stopM);
        const double mps = std::min(wanted, r.mps + 1.0 * kDtS);
        r.mostBrakeMps2 = std::max(r.mostBrakeMps2, (r.mps - mps) / kDtS);
        r.mps = mps;
        r.mostMps = std::max(r.mostMps, mps);
        if (mps < 0.05 && r.seconds > 1) break;
        r.alongM += mps * kDtS;
        r.seconds += kDtS;
    }
    return r;
}

}  // namespace

TEST_CASE("ground path: a corner is rounded") {
    const auto path = pathAlong({{0, 0}, {0, 100}, {100, 100}});
    CHECK(path->count == 3);
    CHECK(path->lengthM == doctest::Approx(200 - 20 + 10 * kPi / 2));
    CHECK(path->pieces[1].curve == doctest::Approx(0.1));  // north, then east: to the right
    const GroundPath::At end = path->at(path->lengthM);
    CHECK(distM(end.at, {100, 100}) < 1e-6);
    CHECK(end.headingRad == doctest::Approx(kPi / 2));
    CHECK(continuous(*path));
    CHECK(path->nearestM({50, 110}, 0, path->lengthM) ==
          doctest::Approx(path->lengthM - 50).epsilon(0.01));
}

TEST_CASE("ground path: less radius where there is no room, and never under 1.5 m") {
    const auto path = pathAlong({{0, 0}, {0, 100}, {3, 100}});
    CHECK(1 / path->pieces[1].curve == doctest::Approx(3));
    CHECK(continuous(*path));
    CHECK(refused({{0, 0}, {0, 100}, {2.5, 100}, {2.5, 0}}));  // a U turn 2.5 m wide
    CHECK(refused({{0, 0}, {0, 100}, {2, 0}}));                // nearly back the way it came
    CHECK(refused({{0, 0}, {0, 0}}));
}

TEST_CASE("ground path: a point too many is thinned out, too many corners are refused") {
    std::vector<Pt2> wiggle, zigzag, endless;
    for (int i = 0; i < 1000; ++i) wiggle.push_back({i % 2 * 0.02, i * 1.0});
    for (int i = 0; i < 500; ++i) zigzag.push_back({i % 2 * 30.0, i * 20.0});
    for (int i = 0; i <= GroundPath::kMaxPoints; ++i) endless.push_back({0, i * 1.0});
    const auto path = pathAlong(wiggle);
    CHECK(path->count == 1);
    CHECK(refused(zigzag));
    CHECK(refused(endless));
}

TEST_CASE("ground path: heading elsewhere it turns round first") {
    for (const double headingRad : {kPi, kPi / 2, -kPi / 2}) {
        const auto path = pathAlong({{0, 0}, {0, 100}}, 10, &headingRad);
        CHECK(path->at(0).headingRad == doctest::Approx(headingRad));
        CHECK(distM(path->at(0).at, {0, 0}) < 1e-6);
        CHECK(std::fabs(path->at(0).curve) == doctest::Approx(0.5));  // a 2 m arc
        const GroundPath::At end = path->at(path->lengthM);
        CHECK(distM(end.at, {0, 100}) < 0.01);
        CHECK(std::fabs(wrapPi(end.headingRad)) < 0.01);
        CHECK(continuous(*path));
        for (double s = 30; s < path->lengthM; s += 5) CHECK(std::fabs(path->at(s).at.eM) < 0.5);
    }
}

TEST_CASE("ground path: what is kept of it") {
    const auto path = pathAlong({{0, 0}, {0, 100}, {100, 100}});
    const Pt2 at150 = path->at(150).at;
    const double offM = path->trim(120, 160);
    CHECK(offM == doctest::Approx(90 + 10 * kPi / 2));  // the piece that holds 120 m is the third
    CHECK(path->lengthM == doctest::Approx(160 - offM));
    CHECK(distM(path->at(150 - offM).at, at150) < 1e-6);
}

TEST_CASE("ground path: 15 kt, less in turns, and a stop is met without overshoot") {
    const auto path = pathAlong({{0, 0}, {0, 200}, {100, 200}}, 8);
    const Run all = drive(*path, path->lengthM - 0.1, path->lengthM);
    CHECK(all.mostMps == doctest::Approx(ktToMps(15)).epsilon(0.001));
    CHECK(all.mostBrakeMps2 < 1.2);
    CHECK(all.alongM <= path->lengthM);
    // Round the 8 m corner: what 0.6 m/s2 sideways gives.
    const double cornerM = path->pieces[1].startM + 0.5 * path->pieces[1].lenM;
    CHECK(path->speedMps(cornerM, 1e9) == doctest::Approx(std::sqrt(0.6 * 8)));
    const Run stopped = drive(*path, path->lengthM, 120);
    CHECK(stopped.alongM <= 120 + 1e-3);
    CHECK(stopped.alongM > 119.5);
    CHECK(stopped.mostBrakeMps2 < 1.2);
    CHECK(path->speedMps(120, 120) == 0);
}

TEST_CASE("ground path: a tight corner is slow") {
    const auto path = pathAlong({{0, 0}, {0, 100}, {2, 100}});
    const double cornerM = path->pieces[1].startM + 0.1;
    CHECK(path->speedMps(cornerM, 1e9) == doctest::Approx(0.35 * 2));  // the turn rate
}

TEST_CASE("ground path: 40 kt on the runway, braking harder there") {
    const std::vector<Pt2> points{{0, 0}, {600, 0}, {640, 40}, {640, 200}};
    const std::vector<double> radius(points.size(), 15.0);
    auto path = std::make_unique<GroundPath>();
    REQUIRE(path->append(points.data(), radius.data(), 4, nullptr));
    path->finish(true, 0);
    CHECK(path->speedMps(10, 1e9) == doctest::Approx(ktToMps(40)));
    const double offM = path->pieces[1].startM;  // the first turn off
    CHECK(path->speedMps(offM - 20, 1e9) ==
          doctest::Approx(std::sqrt(path->pieces[1].fromMps * path->pieces[1].fromMps + 80))
              .epsilon(0.01));
    CHECK(path->speedMps(offM + 40, 1e9) <= ktToMps(15) + 1e-9);
}

TEST_CASE("ground path: says how long it takes") {
    const auto path = pathAlong({{0, 0}, {0, 300}, {60, 340}, {60, 500}, {80, 500}});
    for (const double toM : {50.0, 200.0, 310.0, path->lengthM - 40}) {
        const Run r = drive(*path, toM, 1e9);
        CHECK(path->secondsTo(toM, 0, 0) == doctest::Approx(r.seconds).epsilon(0.03));
    }
    CHECK(path->secondsTo(100, 100, 5) == 0);
}

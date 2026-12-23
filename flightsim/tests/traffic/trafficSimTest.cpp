// Traffic inside the simulation: the 10 Hz tick in stepOnce(), the scenario and the setting.
#include <doctest/doctest.h>

#include <cmath>
#include <string>

#include "SimFixture.h"
#include "app/ResumeState.h"

using namespace fsim;
using namespace fsim::test;
using traffic::TrafficDensity;

namespace {

// Level over XTST, 3,000 ft above it.
const char* kCruise = "[scenario]\nstart = cruise\naltitude_ft = 5000\n";

std::string cruiseWith(const std::string& section) {
    return kCruise + section;
}

// The same aircraft, in the same slots, in exactly the same places.
void checkSameTraffic(const Simulation& a, const Simulation& b) {
    const traffic::TrafficSystem &x = a.traffic(), &y = b.traffic();
    REQUIRE(x.count() == y.count());
    CHECK(x.counters().created == y.counters().created);
    CHECK(x.counters().removed == y.counters().removed);
    for (size_t i = 0; i < x.aircraft().size(); ++i) {
        const traffic::TrafficAircraft &p = x.aircraft()[i], &q = y.aircraft()[i];
        REQUIRE(p.active() == q.active());
        if (!p.active()) continue;
        CHECK(p.id == q.id);
        CHECK(p.typeIndex == q.typeIndex);
        CHECK(std::string(p.callSign) == q.callSign);
        CHECK(p.cur.latDeg == q.cur.latDeg);
        CHECK(p.cur.lonDeg == q.cur.lonDeg);
        CHECK(p.cur.altMslFt == q.cur.altMslFt);
        CHECK(p.cur.trackTrueRad == q.cur.trackTrueRad);
    }
}

// The first aircraft of the pool.
const traffic::TrafficAircraft* first(const Simulation& sim) {
    for (const traffic::TrafficAircraft& a : sim.traffic().aircraft())
        if (a.active()) return &a;
    return nullptr;
}

}  // namespace

TEST_CASE("sim: traffic is off without a [traffic] section and never changes the flight") {
    SimFixture off, on;
    REQUIRE_MESSAGE(off.initText(kCruise), off.error);
    REQUIRE_MESSAGE(on.initText(cruiseWith("[traffic]\ndensity = normal\n")), on.error);
    CHECK_FALSE(off.sim.traffic().enabled());
    REQUIRE(on.sim.traffic().enabled());
    off.run(60);
    on.run(60);
    CHECK(off.sim.traffic().count() == 0);
    CHECK(off.sim.traffic().counters().created == 0u);
    CHECK(off.sim.takeTrafficTickMaxUs() == 0);
    CHECK(on.sim.traffic().count() > 0);

    const AircraftState &a = off.sim.aircraft(), &b = on.sim.aircraft();
    CHECK(a.simTimeS == b.simTimeS);
    CHECK(a.latDeg == b.latDeg);
    CHECK(a.lonDeg == b.lonDeg);
    CHECK(a.altMslFt == b.altMslFt);
    CHECK(a.rollRad == b.rollRad);
    CHECK(a.pitchRad == b.pitchRad);
    CHECK(a.headingTrueRad == b.headingTrueRad);
    CHECK(a.iasKt == b.iasKt);
    CHECK(a.gsKt == b.gsKt);
    CHECK(a.vsFpm == b.vsFpm);
    CHECK(a.trackTrueRad == b.trackTrueRad);
}

TEST_CASE("sim: traffic ticks every 12th step, 10 Hz of sim time") {
    SimFixture f;
    REQUIRE_MESSAGE(f.initText(cruiseWith("[traffic]\ndensity = normal\n")), f.error);
    const traffic::TrafficAircraft* a = first(f.sim);
    REQUIRE(a != nullptr);
    CHECK(f.sim.trafficAlpha() == 0);

    int ticks = 0;
    for (int step = 1; step <= 10 * kSimHz; ++step) {
        const double latDeg = a->cur.latDeg, lonDeg = a->cur.lonDeg;
        f.sim.stepOnce();
        const bool moved = a->cur.latDeg != latDeg || a->cur.lonDeg != lonDeg;
        REQUIRE(moved == (step % 12 == 0));
        ticks += moved ? 1 : 0;
        CHECK(f.sim.trafficAlpha() == doctest::Approx((step % 12) / 12.0));
    }
    CHECK(ticks == 100);
    CHECK(f.sim.takeTrafficTickMaxUs() > 0);
    CHECK(f.sim.takeTrafficTickMaxUs() == 0);  // until the next tick
}

TEST_CASE("sim: traffic is the same at 8x time and stands still while paused") {
    // Above the height at which XTST is in use: at 4x and faster no new aircraft appear at airports
    // (A5), so near one the two would differ.
    const std::string text =
        "[scenario]\nstart = cruise\naltitude_ft = 13000\n[traffic]\ndensity = normal\nseed = 3\n";
    SimFixture slow, fast;
    REQUIRE_MESSAGE(slow.initText(text), slow.error);
    REQUIRE_MESSAGE(fast.initText(text), fast.error);
    fast.sim.setTimeScale(8);
    slow.run(60);
    int steps = 0;
    for (int i = 0; i < 75; ++i) steps += fast.sim.advance(kMaxFrameDtS);  // 0.8 s of sim time each
    REQUIRE(steps == 60 * kSimHz);
    CHECK(slow.sim.aircraft().simTimeS == fast.sim.aircraft().simTimeS);
    checkSameTraffic(slow.sim, fast.sim);

    fast.sim.setPaused(true);
    for (int i = 0; i < 100; ++i) CHECK(fast.sim.advance(kMaxFrameDtS) == 0);
    checkSameTraffic(slow.sim, fast.sim);
}

TEST_CASE("sim: traffic stops when the player has crashed") {
    SimFixture f;
    REQUIRE_MESSAGE(f.initText("[scenario]\nstart = cruise\naltitude_ft = 2600\n"
                               "[inputs]\n1.0 = elevator -1.0\n"
                               "[traffic]\ndensity = normal\n"),
                    f.error);
    for (int i = 0; i < 60 * kSimHz && !f.sim.aircraft().crashed; ++i) f.sim.stepOnce();
    REQUIRE(f.sim.aircraft().crashed);
    REQUIRE(first(f.sim) != nullptr);
    const traffic::TrafficAircraft before = *first(f.sim);
    const unsigned created = f.sim.traffic().counters().created;
    const double alpha = f.sim.trafficAlpha();
    f.run(60);
    f.sim.advance(1.0 / 60);  // a frame that leaves part of a step over
    REQUIRE(first(f.sim) != nullptr);
    CHECK(first(f.sim)->id == before.id);
    CHECK(first(f.sim)->cur.latDeg == before.cur.latDeg);
    CHECK(first(f.sim)->cur.lonDeg == before.cur.lonDeg);
    CHECK(f.sim.traffic().counters().created == created);
    CHECK(f.sim.trafficAlpha() == alpha);
}

TEST_CASE("sim: traffic placed by the scenario flies its line until its time is up") {
    SimFixture f;
    REQUIRE_MESSAGE(
        f.initText(cruiseWith("[traffic]\nac1 = C172P, 40.02, -100.05, 4000, 90, 100, 30\n")),
        f.error);
    REQUIRE(f.sim.traffic().enabled());
    REQUIRE(f.sim.traffic().count() == 1);  // the density is off: nothing else
    const traffic::TrafficAircraft* a = first(f.sim);
    CHECK(f.sim.traffic().type(a->typeIndex).id == "c172p");
    CHECK(a->cur.latDeg == doctest::Approx(40.02));
    CHECK(a->cur.lonDeg == doctest::Approx(-100.05));
    CHECK(a->cur.altMslFt == doctest::Approx(4000));
    CHECK(radToDeg(a->cur.trackTrueRad) == doctest::Approx(90));

    f.run(10);
    REQUIRE(f.sim.traffic().count() == 1);
    const double flownM = greatCircleDistM(40.02, -100.05, a->cur.latDeg, a->cur.lonDeg);
    CHECK(std::abs(flownM - ktToMps(100.0) * 10) < 6);  // a tick's worth
    CHECK(a->cur.lonDeg > -100.05);
    f.run(19);
    CHECK(f.sim.traffic().count() == 1);
    f.run(2);
    CHECK(f.sim.traffic().count() == 0);
}

TEST_CASE("sim: traffic with an unknown type in the scenario fails the flight") {
    SimFixture f;
    CHECK_FALSE(f.initText(cruiseWith("[traffic]\nac1 = xyz, 40, -100, 4000, 90, 100, 30\n")));
    CHECK(f.error == "[traffic] ac1: unknown aircraft type 'xyz'");
    // A lone ac3 is called ac3.
    CHECK_FALSE(f.initText(cruiseWith("[traffic]\nac3 = xyz, 40, -100, 4000, 90, 100, 30\n")));
    CHECK(f.error == "[traffic] ac3: unknown aircraft type 'xyz'");
}

TEST_CASE("sim: traffic defaults fill in what the scenario does not say") {
    SimFixture f;
    f.sim.setTrafficDefaults(TrafficDensity::Normal, 5);
    REQUIRE_MESSAGE(f.initText(kCruise), f.error);
    CHECK(f.sim.traffic().enabled());
    CHECK(f.sim.traffic().poolLimit() == traffic::kMaxTraffic);
    CHECK(f.sim.traffic().count() > 0);

    REQUIRE_MESSAGE(f.initText(cruiseWith("[traffic]\ndensity = off\n")), f.error);
    CHECK_FALSE(f.sim.traffic().enabled());
    CHECK(f.sim.traffic().count() == 0);

    f.sim.setTrafficDefaults(TrafficDensity::Off, 5);
    REQUIRE_MESSAGE(f.initText(cruiseWith("[traffic]\ndensity = light\n")), f.error);
    CHECK(f.sim.traffic().enabled());
    CHECK(f.sim.traffic().poolLimit() == traffic::kMaxTrafficLight);

    // The scenario's seed wins over the default one.
    const std::string seeded = cruiseWith("[traffic]\ndensity = normal\nseed = 7\n");
    SimFixture a, b;
    a.sim.setTrafficDefaults(TrafficDensity::Light, 11);
    b.sim.setTrafficDefaults(TrafficDensity::Light, 12);
    REQUIRE_MESSAGE(a.initText(seeded), a.error);
    REQUIRE_MESSAGE(b.initText(seeded), b.error);
    checkSameTraffic(a.sim, b.sim);

    // Without one, the default seed decides.
    REQUIRE_MESSAGE(a.initText(kCruise), a.error);
    REQUIRE_MESSAGE(b.initText(kCruise), b.error);
    REQUIRE(first(a.sim) != nullptr);
    REQUIRE(first(b.sim) != nullptr);
    CHECK((first(a.sim)->cur.latDeg != first(b.sim)->cur.latDeg ||
           first(a.sim)->cur.lonDeg != first(b.sim)->cur.lonDeg));
}

TEST_CASE("sim: traffic setting changed in flight applies at once") {
    SimFixture f;
    CHECK_FALSE(f.sim.setTrafficDensity(TrafficDensity::Light));  // no flight yet: remembered
    REQUIRE_MESSAGE(f.initText(kCruise), f.error);
    CHECK(f.sim.traffic().poolLimit() == traffic::kMaxTrafficLight);
    CHECK(f.sim.traffic().count() > 0);
    f.run(5);

    unsigned resets = f.sim.trafficResets();
    CHECK_FALSE(f.sim.setTrafficDensity(TrafficDensity::Light));  // unchanged
    CHECK(f.sim.trafficResets() == resets);
    CHECK(f.sim.setTrafficDensity(TrafficDensity::Off));
    CHECK_FALSE(f.sim.traffic().enabled());
    CHECK(f.sim.traffic().count() == 0);
    f.run(1);
    CHECK(f.sim.traffic().count() == 0);
    CHECK(f.sim.setTrafficDensity(TrafficDensity::Normal));
    CHECK(f.sim.trafficResets() == resets + 2);
    CHECK(f.sim.traffic().poolLimit() == traffic::kMaxTraffic);
    CHECK(f.sim.traffic().count() > 0);
    f.run(1);

    // The next flight starts with it too.
    REQUIRE_MESSAGE(f.initText(kCruise), f.error);
    CHECK(f.sim.traffic().poolLimit() == traffic::kMaxTraffic);

    // A scenario with a density of its own keeps it.
    REQUIRE_MESSAGE(f.initText(cruiseWith("[traffic]\ndensity = light\n")), f.error);
    resets = f.sim.trafficResets();
    CHECK_FALSE(f.sim.setTrafficDensity(TrafficDensity::Off));
    CHECK(f.sim.trafficResets() == resets);
    CHECK(f.sim.traffic().enabled());
    CHECK(f.sim.traffic().poolLimit() == traffic::kMaxTrafficLight);
}

TEST_CASE("sim: traffic placed aircraft stay when the setting goes off") {
    SimFixture f;
    f.sim.setTrafficDefaults(TrafficDensity::Normal, 2);
    REQUIRE_MESSAGE(
        f.initText(cruiseWith("[traffic]\nac1 = 737, 40.3, -100.3, 12000, 180, 250, 600\n")),
        f.error);
    CHECK(f.sim.traffic().count() > 1);
    f.run(10);
    CHECK(f.sim.setTrafficDensity(TrafficDensity::Off));
    REQUIRE(f.sim.traffic().enabled());
    REQUIRE(f.sim.traffic().count() == 1);
    CHECK(f.sim.traffic().type(first(f.sim)->typeIndex).id == "737");
    CHECK(first(f.sim)->cur.latDeg < 40.3);  // where its line has taken it, not back at the start
}

TEST_CASE("sim: traffic placed by the scenario stays out of a resumed flight, not of a restart") {
    const std::string text =
        cruiseWith("[traffic]\nac1 = c172p, 40.02, -100.05, 4000, 90, 100, 30\n");
    SimFixture f;
    REQUIRE_MESSAGE(f.initText(text), f.error);
    REQUIRE(f.sim.traffic().count() == 1);
    f.run(40);
    CHECK(f.sim.traffic().count() == 0);  // its time is up

    Scenario resumed = f.sim.scenario();
    std::string plan;
    resumed.resume = captureResume(f.sim, "", plan);
    REQUIRE_MESSAGE(f.sim.init(resumed, "", f.error), f.error);
    REQUIRE(f.sim.resumedFrom() != nullptr);
    CHECK_FALSE(f.sim.traffic().enabled());
    CHECK(f.sim.traffic().count() == 0);
    // Nor does the setting bring it back; only the traffic around it.
    CHECK(f.sim.setTrafficDensity(TrafficDensity::Light));
    REQUIRE(f.sim.traffic().count() > 0);
    for (const traffic::TrafficAircraft& a : f.sim.traffic().aircraft()) CHECK_FALSE(a.placed);

    // RESTART FLIGHT: the original start again.
    REQUIRE_MESSAGE(f.sim.init(f.sim.scenario(), "", f.error), f.error);
    CHECK(f.sim.resumedFrom() == nullptr);
    int placed = 0;
    for (const traffic::TrafficAircraft& a : f.sim.traffic().aircraft())
        placed += a.active() && a.placed ? 1 : 0;
    CHECK(placed == 1);

    // A resume still refuses a scenario with an unknown type.
    resumed.traffic.placed.front().typeId = "xyz";
    CHECK_FALSE(f.sim.init(resumed, "", f.error));
    CHECK(f.error == "[traffic] ac1: unknown aircraft type 'xyz'");
}

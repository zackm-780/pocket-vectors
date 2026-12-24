// W10: the rain and snow you see (when, how many, which way) and when the landing light is on and
// where it points. Logic only, no GL.
#include <doctest/doctest.h>

#include <cmath>
#include <limits>

#include "app/RenderQuality.h"
#include "core/Units.h"
#include "world/Atmosphere.h"
#include "world/Precipitation.h"

using namespace fsim;
using namespace fsim::world;

namespace {

constexpr Precip kDry{};
constexpr Precip kLightRain{PrecipStrength::Light, PrecipKind::Rain};
constexpr Precip kRain{PrecipStrength::Moderate, PrecipKind::Rain};
constexpr Precip kHeavyRain{PrecipStrength::Heavy, PrecipKind::Rain};
constexpr Precip kSnow{PrecipStrength::Moderate, PrecipKind::Snow};
constexpr Precip kHeavySnow{PrecipStrength::Heavy, PrecipKind::Snow};

constexpr float kTopFtMsl = 3500.0f;  // an overcast from 1,500 to 3,500 ft

PrecipInputs at(const Precip& p, float eyeAltMslFt = 500.0f) {
    PrecipInputs in;
    in.precip = p;
    in.topFtMsl = kTopFtMsl;
    in.eyeAltMslFt = eyeAltMslFt;
    return in;
}

// Ground speed along a true heading, and a wind.
PrecipPlan planMoving(float headingTrueDeg, float gsKt, float windFromTrueDeg, float windKt,
                      const Precip& p = kRain) {
    PrecipInputs in = at(p);
    const float mps = static_cast<float>(ktToMps(gsKt));
    const float hdgRad = static_cast<float>(degToRad(headingTrueDeg));
    in.eyeVelNedMps[0] = mps * std::cos(hdgRad);
    in.eyeVelNedMps[1] = mps * std::sin(hdgRad);
    in.windFromTrueDeg = windFromTrueDeg;
    in.windKt = windKt;
    return planPrecip(in);
}

void checkStreak(const PrecipPlan& plan, double north, double east, double down, double lengthM) {
    const float* s = plan.streakNedM;
    const double len = std::sqrt(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]);
    CHECK(len == doctest::Approx(lengthM).epsilon(0.001));
    CHECK(s[0] / len == doctest::Approx(north).epsilon(0.001));
    CHECK(s[1] / len == doctest::Approx(east).epsilon(0.001));
    CHECK(s[2] / len == doctest::Approx(down).epsilon(0.001));
}

// The shader's drop position (Precipitation.cpp) for one axis.
double dropM(float seed01, float scroll01, float centreM) {
    const double f = static_cast<double>(seed01) + scroll01;
    return centreM + kPrecipBoxM * (f - std::floor(f) - 0.5);
}

}  // namespace

TEST_CASE("precipitation: when it is drawn and how many drops") {
    CHECK(planPrecip(at(kDry)).drops == 0);
    CHECK(planPrecip(at(kLightRain)).drops == 150);
    CHECK(planPrecip(at(kRain)).drops == 260);
    CHECK(planPrecip(at(kHeavyRain)).drops == 400);
    CHECK(planPrecip(at(kHeavySnow)).drops == 400);

    // The graphics presets: LOW draws none, MED and HIGH all.
    PrecipInputs in = at(kHeavyRain);
    in.maxDrops = renderQualityFor(GraphicsQuality::Low).precipDrops;
    CHECK(planPrecip(in).drops == 0);
    for (GraphicsQuality q : {GraphicsQuality::Med, GraphicsQuality::High}) {
        in.maxDrops = renderQualityFor(q).precipDrops;
        CHECK(planPrecip(in).drops == 400);
    }
    in = at(kLightRain);  // a smaller limit never thins the rain below 150, unless it is smaller
    in.maxDrops = 200;
    CHECK(planPrecip(in).drops == 150);
    in.maxDrops = 100;
    CHECK(planPrecip(in).drops == 100);

    in = at(kRain);  // the map page and a full-screen menu
    in.viewShown = false;
    CHECK(planPrecip(in).drops == 0);

    CHECK(planPrecip(at(kRain, kTopFtMsl)).drops == 0);
    CHECK(planPrecip(at(kRain, 9000.0f)).drops == 0);

    const PrecipPlan below = planPrecip(at(kRain, 500.0f));
    const PrecipPlan inCloud = planPrecip(at(kRain, 2000.0f));
    CHECK(inCloud.drops == 260);
    CHECK(inCloud.opacity01 == doctest::Approx(below.opacity01));
    // Halfway through the 300 ft fade under the top: all the drops, half as strong.
    const PrecipPlan fading = planPrecip(at(kRain, kTopFtMsl - 150.0f));
    CHECK(fading.drops == 260);
    CHECK(fading.opacity01 == doctest::Approx(0.5f * below.opacity01));

    CHECK(planPrecip(at(kLightRain)).opacity01 == doctest::Approx(0.45f));
    CHECK(planPrecip(at(kRain)).opacity01 == doctest::Approx(0.58f));
    CHECK(planPrecip(at(kHeavyRain)).opacity01 == doctest::Approx(0.70f));

    for (float eyeFt = 0; eyeFt <= 4000.0f; eyeFt += 25.0f) {
        const int n = planPrecip(at(kLightRain, eyeFt)).drops;
        CHECK((n == 0 || (n >= kPrecipMinDrops && n <= kPrecipMaxDrops)));
    }
}

TEST_CASE("precipitation: rain lines lie along the motion past the eye") {
    // Heading north, 10 kt (5.1444 m/s) crosswind from the east: the air moves west. Rain falls
    // at 8 m/s. Standing still the motion is (0, -5.1444, 8), 9.5111 m/s.
    checkStreak(planMoving(0, 0, 90, 10), 0.0, -0.54089, 0.84110, 9.5111 / 25.0);
    // 100 kt = 51.444 m/s north: (-51.444, -5.1444, 8), 52.316 m/s.
    checkStreak(planMoving(0, 100, 90, 10), -0.98333, -0.09833, 0.15292, 52.316 / 25.0);
    // 250 kt = 128.611 m/s: (-128.611, -5.1444, 8), 128.96 m/s; 5.2 m of line, cut to 2.5 m.
    checkStreak(planMoving(0, 250, 90, 10), -0.99728, -0.03989, 0.06203, 2.5);
    // Heading east at 100 kt, 20 kt (10.289 m/s) from the south: (10.289, -51.444, 8), 53.070.
    checkStreak(planMoving(90, 100, 180, 20), 0.19388, -0.96938, 0.15075, 53.070 / 25.0);

    const PrecipPlan p = planMoving(0, 100, 90, 10);
    CHECK(p.relVelNedMps[0] == doctest::Approx(-51.444).epsilon(0.001));
    CHECK(p.relVelNedMps[1] == doctest::Approx(-5.1444).epsilon(0.001));
    CHECK(p.relVelNedMps[2] == doctest::Approx(8.0));
}

TEST_CASE("precipitation: snow is slower and has no lines") {
    const PrecipPlan p = planMoving(0, 0, 90, 10, kSnow);
    CHECK(p.snow);
    CHECK(p.drops == 260);
    CHECK(p.relVelNedMps[1] == doctest::Approx(-5.1444).epsilon(0.001));
    CHECK(p.relVelNedMps[2] == doctest::Approx(1.5));
    for (float s : p.streakNedM) CHECK(s == 0.0f);
    CHECK_FALSE(planPrecip(at(kRain)).snow);
}

TEST_CASE("precipitation: drops move with the air, not with the view") {
    const float relVel[3] = {-30.0f, -5.0f, 8.0f};
    const float seed[3] = {0.31f, 0.62f, 0.47f};
    const float centre[3] = {9.0f, 0.0f, 0.0f};
    double travel[3] = {1.0, 2.0, 3.0};
    float scroll[3], scroll2[3];

    precipScroll01(travel, centre, scroll);
    advancePrecipTravel(relVel, 0.05, travel);
    precipScroll01(travel, centre, scroll2);
    for (int i = 0; i < 3; ++i) {
        CHECK(scroll[i] >= 0.0f);
        CHECK(scroll[i] <= 1.0f);
        // Moved by relVel * dt (a drop may have left through one side and come in at the other).
        const double moved =
            dropM(seed[i], scroll2[i], centre[i]) - dropM(seed[i], scroll[i], centre[i]);
        CHECK(std::remainder(moved - relVel[i] * 0.05, kPrecipBoxM) ==
              doctest::Approx(0.0).epsilon(1e-4));
    }

    // Looking elsewhere moves the box, not a drop that is still inside it.
    const float turned[3] = {8.0f, 3.5f, -1.0f};
    precipScroll01(travel, turned, scroll);
    int same = 0;
    for (int d = 0; d < 50; ++d) {
        for (int i = 0; i < 3; ++i) {
            const float a = std::fmod(0.137f * static_cast<float>(d * 3 + i + 1), 1.0f);
            const double before = dropM(a, scroll2[i], centre[i]);
            if (std::fabs(before - turned[i]) > 0.5 * kPrecipBoxM - 0.01) continue;
            CHECK(dropM(a, scroll[i], turned[i]) == doctest::Approx(before).epsilon(1e-4));
            ++same;
        }
    }
    CHECK(same > 50);
}

TEST_CASE("precipitation: pause, a new flight and long frames") {
    const float relVel[3] = {-3.0f, 0.0f, 8.0f};
    double travel[3] = {0, 0, 0};
    advancePrecipTravel(relVel, 0.0, travel);  // paused
    CHECK(travel[2] == 0.0);
    advancePrecipTravel(relVel, -50.0, travel);  // the clock starts again
    CHECK(travel[2] == 0.0);
    advancePrecipTravel(relVel, 30.0, travel);  // counted as 1 s
    CHECK(travel[2] == doctest::Approx(8.0));
    advancePrecipTravel(relVel, std::numeric_limits<double>::quiet_NaN(), travel);
    CHECK(travel[2] == doctest::Approx(8.0));
}

TEST_CASE("precipitation: how wet the pavement looks") {
    CHECK(wetSurface01(kDry) == 0.0f);
    CHECK(wetSurface01(kLightRain) == doctest::Approx(0.6f));
    CHECK(wetSurface01(kRain) == doctest::Approx(0.8f));
    CHECK(wetSurface01(kHeavyRain) == doctest::Approx(1.0f));
    CHECK(wetSurface01(kSnow) == 0.0f);
}

TEST_CASE("lamp: on from dusk to dawn with the gear down or low") {
    // Never by day, whatever the aircraft does.
    CHECK(landingLampStrength01(30.0f, true, 1.0f, 50.0f) == 0.0f);
    CHECK(landingLampStrength01(0.0f, false, 1.0f, 50.0f) == 0.0f);
    CHECK(landingLampStrength01(-2.0f, false, 1.0f, 50.0f) == 0.0f);
    // Dusk and dawn: coming on. Night: full.
    CHECK(landingLampStrength01(-4.0f, false, 1.0f, 50.0f) == doctest::Approx(0.5f));
    CHECK(landingLampStrength01(-3.0f, true, 1.0f, 50.0f) > 0.0f);
    CHECK(landingLampStrength01(-3.0f, true, 1.0f, 50.0f) < 0.5f);
    CHECK(landingLampStrength01(-20.0f, false, 1.0f, 50.0f) == 1.0f);
    // Retractable gear: up, in transit, down, at any height.
    CHECK(landingLampStrength01(-20.0f, true, 0.0f, 50.0f) == 0.0f);
    CHECK(landingLampStrength01(-20.0f, true, 0.5f, 50.0f) == 0.0f);
    CHECK(landingLampStrength01(-20.0f, true, 1.0f, 5000.0f) == 1.0f);
    // Fixed gear: below 1,000 ft above the ground.
    CHECK(landingLampStrength01(-20.0f, false, 1.0f, 999.0f) == 1.0f);
    CHECK(landingLampStrength01(-20.0f, false, 1.0f, 1001.0f) == 0.0f);
}

TEST_CASE("lamp: sits at the aircraft and looks a little below the nose") {
    // At 0 N 0 E the ECEF axes are x = up, y = east, z = north.
    AircraftState s;
    s.valid = true;
    s.altMslFt = 100;
    s.altAglFt = 100;
    const GeoPos pos{0.0, 0.0, ftToM(100.0)};
    const Ecef p = geodeticToEcef(pos);

    const Ecef cockpit{p.x + 1.0, p.y, p.z + 0.5};  // eye 1 m above and 0.5 m ahead
    const LandingLamp level = landingLampFor(s, -20.0f, cockpit);
    CHECK(level.strength01 == 1.0f);
    CHECK(level.posFromEyeEcefM[0] == doctest::Approx(-1.0f));
    CHECK(level.posFromEyeEcefM[1] == doctest::Approx(0.0f));
    CHECK(level.posFromEyeEcefM[2] == doctest::Approx(-0.5f));
    // North, 4 deg down.
    CHECK(level.dirEcef[0] == doctest::Approx(-0.069756f));
    CHECK(level.dirEcef[1] == doctest::Approx(0.0f));
    CHECK(level.dirEcef[2] == doctest::Approx(0.997564f));

    const Ecef chase{p.x + 8.0, p.y, p.z - 30.0};  // 8 m above and 30 m behind
    const LandingLamp seen = landingLampFor(s, -20.0f, chase);
    CHECK(seen.posFromEyeEcefM[0] == doctest::Approx(-8.0f));
    CHECK(seen.posFromEyeEcefM[2] == doctest::Approx(30.0f));
    CHECK(seen.dirEcef[2] == doctest::Approx(level.dirEcef[2]));

    // Heading east, 10 deg nose up, 30 deg right bank.
    s.headingTrueRad = static_cast<float>(degToRad(90.0));
    s.pitchRad = static_cast<float>(degToRad(10.0));
    s.rollRad = static_cast<float>(degToRad(30.0));
    const LandingLamp banked = landingLampFor(s, -20.0f, cockpit);
    CHECK(banked.dirEcef[0] == doctest::Approx(0.113732f).epsilon(0.001));
    CHECK(banked.dirEcef[1] == doctest::Approx(0.992899f).epsilon(0.001));
    CHECK(banked.dirEcef[2] == doctest::Approx(0.034878f).epsilon(0.001));

    CHECK(landingLampFor(s, 30.0f, cockpit).strength01 == 0.0f);
    s.valid = false;
    CHECK(landingLampFor(s, -20.0f, cockpit).strength01 == 0.0f);
}

TEST_CASE("lamp: it reaches the ground only within its range") {
    AircraftState s;
    s.valid = true;
    s.gearRetractable = true;
    s.gearPosNorm = 1.0f;
    const Ecef eye = geodeticToEcef({0.0, 0.0, 0.0});

    s.altAglFt = 3000.0f;  // gear down, high up: on, but nothing below is within 250 m (820 ft)
    const LandingLamp high = landingLampFor(s, -20.0f, eye);
    CHECK(high.strength01 == 1.0f);
    CHECK_FALSE(high.reachesGround);
    s.altAglFt = 800.0f;
    CHECK(landingLampFor(s, -20.0f, eye).reachesGround);

    s.gearPosNorm = 0.0f;  // a lamp that is off reaches nothing
    CHECK_FALSE(landingLampFor(s, -20.0f, eye).reachesGround);
    CHECK_FALSE(landingLampFor(s, 30.0f, eye).reachesGround);
}

TEST_CASE("lamp: the atmosphere keeps it") {
    Atmosphere atmosphere;
    CHECK(atmosphere.light().lamp.strength01 == 0.0f);
    LandingLamp lamp;
    lamp.strength01 = 0.75f;
    lamp.posFromEyeEcefM[1] = 3.0f;
    atmosphere.setLamp(lamp);
    atmosphere.setObserver(45.0, -122.0, 300.0);
    atmosphere.setVisibilityM(5000.0f);
    CHECK(atmosphere.light().lamp.strength01 == 0.75f);
    CHECK(atmosphere.light().lamp.posFromEyeEcefM[1] == 3.0f);
}

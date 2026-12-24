// U3: the CONDITIONS choices and the scenario fields they fill, the round trip through the last
// flight file, SURPRISE ME's limits, the screen and the clock that moves the sun.
#include <doctest/doctest.h>

#include <cmath>
#include <filesystem>
#include <set>
#include <string>

#include "SimFixture.h"
#include "app/Settings.h"
#include "ui/FakeNavDb.h"
#include "ui/FlightConditions.h"
#include "ui/FlightSetup.h"
#include "ui/MenuSystem.h"

using namespace fsim;
using fsim::test::FakeNavDb;

namespace {

const world::UtcTime kNow = [] {
    world::UtcTime t;
    t.year = 2026;
    t.month = 12;
    t.day = 23;
    t.hour = 4;
    t.minute = 5;
    t.second = 6;
    return t;
}();

Scenario applied(const FlightConditions& c, float headingTrueDeg = 270, double latDeg = 45,
                 double lonDeg = -122) {
    Scenario s;
    applyConditions(c, {latDeg, lonDeg, headingTrueDeg}, kNow, s);
    return s;
}

FlightConditions withTime(TimeChoice t) {
    FlightConditions c;
    c.time = t;
    return c;
}
FlightConditions withWeather(WeatherChoice w) {
    FlightConditions c;
    c.weather = w;
    return c;
}
FlightConditions withWind(WindChoice w, WindFrom from) {
    FlightConditions c;
    c.wind = w;
    c.windFrom = from;
    return c;
}

world::SunAngles sunAt(const std::string& timeUtc, double latDeg, double lonDeg) {
    world::UtcTime t;
    REQUIRE_MESSAGE(world::parseUtc(timeUtc, t), timeUtc);
    return world::sunAngles(world::solarPosition(t), latDeg, lonDeg);
}
double sunHeightDeg(TimeChoice choice, double latDeg, double lonDeg) {
    const Scenario s = applied(withTime(choice), 270, latDeg, lonDeg);
    return radToDeg(sunAt(s.timeUtc, latDeg, lonDeg).elevationRad);
}
bool sunInTheEast(TimeChoice choice, double latDeg, double lonDeg) {
    const Scenario s = applied(withTime(choice), 270, latDeg, lonDeg);
    return sunAt(s.timeUtc, latDeg, lonDeg).azimuthTrueRad < kPi;
}

// + = the wind blows from the right of the runway.
double crosswindKt(const Scenario& s, float headingTrueDeg) {
    return *s.weather.windKt * std::sin(degToRad(*s.weather.windFromTrueDeg - headingTrueDeg));
}
double headwindKt(const Scenario& s, float headingTrueDeg) {
    return *s.weather.windKt * std::cos(degToRad(*s.weather.windFromTrueDeg - headingTrueDeg));
}

MenuResult tap(MenuSystem& m, bool MenuInput::*button, int times = 1) {
    MenuResult last;
    for (int i = 0; i < times; ++i) {
        MenuInput in;
        in.*button = true;
        last = m.update(in);
    }
    return last;
}

}  // namespace

TEST_CASE("conditions: the default choices leave the scenario as it was before U3") {
    FakeNavDb db;
    FlightSetup s;
    CHECK(s.conditions.isDefault());
    const Scenario sc = s.buildScenario("", db, kNow);
    CHECK(scenarioToIni(sc) ==
          "; flightsim last flight (written on exit; loaded by --resume)\n[scenario]\n"
          "aircraft = c172p\nairport = XTST\nrunway = 27\nstart = runway\ndistance_nm = 6\n"
          "altitude_ft = 0\n\n[wind]\nfrom_true_deg = 0\nspeed_kt = 0\n");
    CHECK(sc.timeUtc.empty());
    CHECK_FALSE(sc.clouds.set);
    CHECK_FALSE(sc.weather.windKt.has_value());
    CHECK_FALSE(sc.weather.visibilityM.has_value());
}

TEST_CASE("conditions: dawn and dusk stand the sun 2 degrees above the horizon") {
    for (double lonDeg : {-122.6, 0.0, 151.2, 179.9, -179.9}) {
        for (double latDeg : {45.0, 0.0, -34.0}) {
            CAPTURE(latDeg);
            CAPTURE(lonDeg);
            CHECK(std::fabs(sunHeightDeg(TimeChoice::Dawn, latDeg, lonDeg) - 2.0) < 0.5);
            CHECK(std::fabs(sunHeightDeg(TimeChoice::Dusk, latDeg, lonDeg) - 2.0) < 0.5);
            CHECK(sunInTheEast(TimeChoice::Dawn, latDeg, lonDeg));
            CHECK_FALSE(sunInTheEast(TimeChoice::Dusk, latDeg, lonDeg));
        }
    }
    // The midnight sun and the polar night: the closest the sun comes, and no NaN.
    CHECK(sunHeightDeg(TimeChoice::Dusk, 75, 20) == doctest::Approx(8.4).epsilon(0.05));
    CHECK(sunHeightDeg(TimeChoice::Dawn, -75, 20) == doctest::Approx(-8.4).epsilon(0.05));
    CHECK(std::isfinite(sunHeightDeg(TimeChoice::Dawn, 90, 0)));
}

TEST_CASE("conditions: the other times of day") {
    const double lat = 45, lon = -122;
    const double noon = sunHeightDeg(TimeChoice::Noon, lat, lon);
    CHECK(noon == doctest::Approx(90 - 45 + 23.44).epsilon(0.002));
    CHECK(sunHeightDeg(TimeChoice::Night, lat, lon) ==
          doctest::Approx(-(90 - 45 - 23.44)).epsilon(0.005));
    const double morning = sunHeightDeg(TimeChoice::Morning, lat, lon);
    CHECK(morning > 25);
    CHECK(morning < 50);
    CHECK(sunHeightDeg(TimeChoice::Afternoon, lat, lon) == doctest::Approx(morning).epsilon(0.01));
    CHECK(sunInTheEast(TimeChoice::Morning, lat, lon));
    CHECK_FALSE(sunInTheEast(TimeChoice::Afternoon, lat, lon));
    // The time is local: the same choice is 8 hours earlier in UTC at 120 degrees east.
    CHECK(sunHeightDeg(TimeChoice::Noon, lat, 120) == doctest::Approx(noon).epsilon(0.002));

    CHECK(applied(withTime(TimeChoice::Noon)).timeUtc.rfind("2026-06-21T20:", 0) == 0);
    CHECK(applied(withTime(TimeChoice::RealTime)).timeUtc == "2026-12-23T04:05:06");
    CHECK(applied(withTime(TimeChoice::Default)).timeUtc.empty());
    // A time alone touches neither the weather nor the wind.
    const Scenario s = applied(withTime(TimeChoice::Dusk));
    CHECK_FALSE(s.clouds.set);
    CHECK_FALSE(s.weather.visibilityM.has_value());
    CHECK_FALSE(s.weather.windKt.has_value());
}

TEST_CASE("conditions: weather fills the clouds and the visibility") {
    struct Expected {
        WeatherChoice choice;
        bool layer;
        world::CloudCover cover;
        float baseFt, visM;
    };
    for (const Expected& e :
         {Expected{WeatherChoice::Clear, false, {}, 0, 25000},
          Expected{WeatherChoice::Few, true, world::CloudCover::Few, 4500, 25000},
          {WeatherChoice::Broken, true, world::CloudCover::Broken, 3000, 16000},
          {WeatherChoice::Overcast, true, world::CloudCover::Overcast, 1800, 8000},
          {WeatherChoice::LowIfr, true, world::CloudCover::Overcast, 400, 2400}}) {
        CAPTURE(weatherLabel(e.choice));
        const Scenario s = applied(withWeather(e.choice));
        CHECK(s.clouds.set);
        REQUIRE(s.clouds.layers.size() == (e.layer ? 1u : 0u));
        if (e.layer) {
            CHECK(s.clouds.layers[0].cover == e.cover);
            CHECK(s.clouds.layers[0].baseAglFt == doctest::Approx(e.baseFt));
        }
        REQUIRE(s.weather.visibilityM.has_value());
        CHECK(*s.weather.visibilityM == doctest::Approx(e.visM));
        CHECK_FALSE(s.weather.windKt.has_value());  // the METAR's wind stays
        CHECK(s.timeUtc.empty());
    }

    // CLEAR beats a METAR's clouds and haze; its wind still counts.
    world::Metar metar;
    REQUIRE(world::parseMetar("KPDX 231753Z 28012KT 2SM BR OVC008 08/07 A2992", metar));
    const Scenario clear = applied(withWeather(WeatherChoice::Clear));
    CHECK(world::resolveClouds(clear.clouds, &metar, world::CloudMode::Auto, 2500, 0).count == 0);
    const world::WeatherConditions wc = world::resolveWeather(clear.weather, {}, &metar, 0);
    CHECK(world::fogVisibilityM(wc) == doctest::Approx(25000));
    CHECK(wc.windKt == doctest::Approx(12));
    const Scenario reported = applied({});
    CHECK(world::resolveClouds(reported.clouds, &metar, world::CloudMode::Auto, 2500, 0).count ==
          1);
}

TEST_CASE("conditions: the rain of each weather choice (S3)") {
    const world::Precip lightRain{world::PrecipStrength::Light, world::PrecipKind::Rain};
    CHECK_FALSE(applied({}).weather.precip.has_value());  // AS REPORTED: the METAR's
    CHECK_FALSE(applied(withTime(TimeChoice::Dusk)).weather.precip.has_value());
    for (WeatherChoice w : {WeatherChoice::Clear, WeatherChoice::Few, WeatherChoice::Broken}) {
        CAPTURE(weatherLabel(w));
        const Scenario s = applied(withWeather(w));
        REQUIRE(s.weather.precip.has_value());
        CHECK_FALSE(s.weather.precip->any());
    }
    CHECK(applied(withWeather(WeatherChoice::LowIfr)).weather.precip == lightRain);  // drizzle

    // CLEAR beats a METAR's rain.
    world::Metar metar;
    REQUIRE(world::parseMetar("KPDX 231753Z 28012KT 2SM +RA OVC008 08/07 A2992", metar));
    const Scenario clear = applied(withWeather(WeatherChoice::Clear));
    CHECK_FALSE(world::resolveWeather(clear.weather, {}, &metar, 0).precip.any());
    CHECK(world::resolveWeather(applied({}).weather, {}, &metar, 0).precip.any());

    // OVERCAST: light rain in 40 % of the flights, decided by when and where it is set up.
    int rainy = 0, differ = 0;
    for (int i = 0; i < 2000; ++i) {
        const world::UtcTime now = utcPlusSeconds(kNow, i);
        Scenario a, again;
        applyConditions(withWeather(WeatherChoice::Overcast), {45, -122, 270}, now, a);
        applyConditions(withWeather(WeatherChoice::Overcast), {45, -122, 270}, now, again);
        REQUIRE(a.weather.precip.has_value());
        CHECK(a.weather.precip == again.weather.precip);
        if (a.weather.precip->any()) {
            ++rainy;
            CHECK(*a.weather.precip == lightRain);
        }
        Scenario elsewhere;
        applyConditions(withWeather(WeatherChoice::Overcast), {47, 8, 270}, now, elsewhere);
        if (elsewhere.weather.precip != a.weather.precip) ++differ;
    }
    CHECK(rainy >= 720);
    CHECK(rainy <= 880);
    CHECK(differ > 500);  // the place counts too

    // The hints say so.
    auto endsWith = [](const std::string& text, const std::string& end) {
        return text.size() >= end.size() &&
               text.compare(text.size() - end.size(), end.size(), end) == 0;
    };
    CHECK(endsWith(weatherHint(WeatherChoice::Overcast), ", MAYBE RAIN"));
    CHECK(endsWith(weatherHint(WeatherChoice::LowIfr), ", DRIZZLE"));
    CHECK(endsWith(weatherHint(WeatherChoice::Broken), "KM"));
}

TEST_CASE("conditions: a chosen weather beats the CLOUDS setting, except OFF") {
    using world::CloudMode;
    const Scenario chosen = applied(withWeather(WeatherChoice::Broken));
    const Scenario reported = applied(withTime(TimeChoice::Dusk));
    CHECK(cloudModeForFlight(CloudMode::Auto, chosen) == CloudMode::Auto);
    CHECK(cloudModeForFlight(CloudMode::Overcast, chosen) == CloudMode::Auto);
    CHECK(cloudModeForFlight(CloudMode::Off, chosen) == CloudMode::Off);
    CHECK(cloudModeForFlight(CloudMode::Overcast, reported) == CloudMode::Overcast);
    Scenario challenge = reported;  // U6: its clouds are its own
    challenge.challengeId = "first_landing";
    CHECK(cloudModeForFlight(CloudMode::Overcast, challenge) == CloudMode::Auto);
    CHECK(cloudModeForFlight(CloudMode::Off, challenge) == CloudMode::Off);
}

TEST_CASE("conditions: wind speeds, and the side it comes from on runways 01, 18 and 36") {
    for (float hdg : {10.0f, 180.0f, 360.0f}) {
        CAPTURE(hdg);
        const Scenario ahead = applied(withWind(WindChoice::Breezy, WindFrom::Ahead), hdg);
        CHECK(headwindKt(ahead, hdg) == doctest::Approx(14));
        CHECK(crosswindKt(ahead, hdg) == doctest::Approx(0).epsilon(0.001));
        const Scenario left = applied(withWind(WindChoice::Breezy, WindFrom::LeftCross), hdg);
        CHECK(crosswindKt(left, hdg) == doctest::Approx(-14));
        const Scenario right = applied(withWind(WindChoice::Breezy, WindFrom::RightCross), hdg);
        CHECK(crosswindKt(right, hdg) == doctest::Approx(14));
        const Scenario left45 = applied(withWind(WindChoice::Breezy, WindFrom::Left45), hdg);
        CHECK(crosswindKt(left45, hdg) == doctest::Approx(-9.9).epsilon(0.01));
        CHECK(headwindKt(left45, hdg) == doctest::Approx(9.9).epsilon(0.01));
        const Scenario right45 = applied(withWind(WindChoice::Breezy, WindFrom::Right45), hdg);
        CHECK(crosswindKt(right45, hdg) == doctest::Approx(9.9).epsilon(0.01));
        for (const Scenario* s : {&ahead, &left, &right, &left45, &right45}) {
            CHECK(*s->weather.windFromTrueDeg >= 0);
            CHECK(*s->weather.windFromTrueDeg < 360);
        }
    }
    CHECK(*applied(withWind(WindChoice::Light, WindFrom::LeftCross), 10).weather.windFromTrueDeg ==
          doctest::Approx(280));

    const Scenario calm = applied(withWind(WindChoice::Calm, WindFrom::LeftCross));
    CHECK(*calm.weather.windKt == doctest::Approx(0));  // set: a METAR's wind stays out
    CHECK_FALSE(calm.weather.gustKt.has_value());
    const Scenario light = applied(withWind(WindChoice::Light, WindFrom::Ahead));
    CHECK(*light.weather.windKt == doctest::Approx(6));
    CHECK_FALSE(light.weather.turbulence.has_value());
    const Scenario breezy = applied(withWind(WindChoice::Breezy, WindFrom::Ahead));
    CHECK_FALSE(breezy.weather.gustKt.has_value());
    const Scenario strong = applied(withWind(WindChoice::Strong, WindFrom::Ahead));
    CHECK(*strong.weather.windKt == doctest::Approx(22));
    CHECK(*strong.weather.gustKt == doctest::Approx(32));
    CHECK(*strong.weather.turbulence > *breezy.weather.turbulence);
    CHECK(strong.windSpeedKt == doctest::Approx(22));  // the legacy pair agrees
    CHECK_FALSE(applied({}).weather.windKt.has_value());
}

TEST_CASE("conditions: every combination round trips through the last flight file") {
    int bad = 0;
    for (int t = 0; t < kTimeChoiceCount; ++t)
        for (int w = 0; w < kWeatherChoiceCount; ++w)
            for (int k = 0; k < kWindChoiceCount; ++k)
                for (int f = 0; f < kWindFromCount; ++f) {
                    const FlightConditions c{static_cast<TimeChoice>(t),
                                             static_cast<WeatherChoice>(w),
                                             static_cast<WindChoice>(k), static_cast<WindFrom>(f)};
                    const Scenario s = applied(c);
                    Scenario back;
                    std::string err;
                    const std::string ini = scenarioToIni(s);
                    if (!parseScenario(ini, back, err) || !(conditionsFromScenario(back) == c) ||
                        scenarioToIni(back) != ini || back.timeUtc != s.timeUtc ||
                        back.weather.visibilityM != s.weather.visibilityM ||
                        back.weather.gustKt != s.weather.gustKt ||
                        back.weather.precip != s.weather.precip ||
                        back.clouds.layers.size() != s.clouds.layers.size())
                        ++bad;
                }
    CHECK(bad == 0);

    // Through the file, as RESUME and the next NEW FLIGHT read it.
    const FlightConditions c{TimeChoice::Dusk, WeatherChoice::Broken, WindChoice::Strong,
                             WindFrom::LeftCross};
    const auto dir = std::filesystem::temp_directory_path() / "fsim_u3_tests";
    std::filesystem::create_directories(dir);
    const std::string path = (dir / "last_flight.ini").string();
    REQUIRE(writeLastFlight(path, applied(c)));
    Scenario back;
    std::string err;
    REQUIRE_MESSAGE(loadScenario(path, back, err), err);
    CHECK(conditionsFromScenario(back) == c);

    // Values and choices in one file: the values fly. Unknown words read as not chosen.
    REQUIRE(parseScenario("[scenario]\nairport = XTST\ntime_utc = 2026-01-01T10:00:00\n"
                          "[weather]\nwind_kt = 3\nwind_from_true_deg = 100\n"
                          "[conditions]\ntime = dusk\nwind = strong\nweather = hail\n",
                          back, err));
    CHECK(back.timeUtc == "2026-01-01T10:00:00");
    CHECK(*back.weather.windKt == doctest::Approx(3));
    CHECK(conditionsFromScenario(back).time == TimeChoice::Dusk);
    CHECK(conditionsFromScenario(back).weather == WeatherChoice::AsReported);
}

TEST_CASE("conditions: SURPRISE ME keeps its limits over 1,000 seeds") {
    int crossTooStrong = 0, lowIfrWithoutApproach = 0, vague = 0, lowIfr = 0, strongJetCross = 0;
    std::set<std::string> seen;
    for (std::uint32_t seed = 0; seed < 1000; ++seed) {
        const FlightConditions c = surpriseConditions(seed, AircraftCategory::Piston, false);
        CHECK(c == surpriseConditions(seed, AircraftCategory::Piston, false));
        // Measured on the scenario, gusts included.
        const Scenario s = applied(c, 360);
        const double peakKt = std::max(*s.weather.windKt, s.weather.gustKt.value_or(0.0f));
        const double cross = peakKt * std::sin(degToRad(*s.weather.windFromTrueDeg - 360.0));
        if (std::fabs(cross) > 15.0) ++crossTooStrong;
        if (c.weather == WeatherChoice::LowIfr) ++lowIfrWithoutApproach;
        if (c.time == TimeChoice::Default || c.time == TimeChoice::RealTime ||
            c.weather == WeatherChoice::AsReported || c.wind == WindChoice::AsReported)
            ++vague;
        seen.insert(conditionsSummary(c));

        const FlightConditions jet = surpriseConditions(seed, AircraftCategory::Jet, true);
        if (jet.weather == WeatherChoice::LowIfr) ++lowIfr;
        if (std::fabs(peakCrosswindKt(jet)) > 15.0f) ++strongJetCross;
    }
    CHECK(crossTooStrong == 0);
    CHECK(lowIfrWithoutApproach == 0);
    CHECK(vague == 0);
    CHECK(seen.size() > 100);
    CHECK(lowIfr > 0);          // with an approach it comes up
    CHECK(strongJetCross > 0);  // and a jet may get a strong crosswind
}

TEST_CASE("conditions: the summary of the NEW FLIGHT row") {
    CHECK(conditionsSummary({}) == "AS REPORTED, NOON");
    CHECK(conditionsSummary({TimeChoice::Dusk, WeatherChoice::Broken, WindChoice::Light,
                             WindFrom::LeftCross}) == "DUSK  BROKEN  LIGHT XWIND L");
    CHECK(conditionsSummary(withWind(WindChoice::Calm, WindFrom::LeftCross)) == "CALM");
    CHECK(conditionsSummary(withWeather(WeatherChoice::LowIfr)) == "LOW IFR");
    // The row holds 60 characters (560 px, M font) with its label and a gap.
    size_t longest = 0;
    for (int t = 0; t < kTimeChoiceCount; ++t)
        for (int w = 0; w < kWeatherChoiceCount; ++w)
            for (int k = 0; k < kWindChoiceCount; ++k)
                for (int f = 0; f < kWindFromCount; ++f)
                    longest = std::max(longest, conditionsSummary({static_cast<TimeChoice>(t),
                                                                   static_cast<WeatherChoice>(w),
                                                                   static_cast<WindChoice>(k),
                                                                   static_cast<WindFrom>(f)})
                                                    .size());
    CHECK(longest + std::string("CONDITIONS").size() + 2 <= 60);
}

TEST_CASE("conditions: the screen, and the choices in the flight it starts") {
    FakeNavDb db;
    test::SimFixture f;
    Settings settings;
    const auto dir = std::filesystem::temp_directory_path() / "fsim_u3_tests" / "menu";
    std::filesystem::remove_all(dir);
    std::filesystem::create_directories(dir);
    MenuEnv env;
    env.nav = &db;
    env.settings = &settings;
    env.aircraftDir = f.paths.asset("assets/aircraft");
    env.lastFlightPath = (dir / "last_flight.ini").string();
    env.menuPlanPath = (dir / "menu_plan.fms").string();
    MenuSystem m(env);
    REQUIRE(m.setup().setAirport(db, "KBBB"));
    m.setup().setRunway("16");  // 160 true
    m.openMain();
    tap(m, &MenuInput::down);  // U1: past QUICK FLIGHT
    tap(m, &MenuInput::accept);
    REQUIRE(m.top() == ScreenId::Setup);
    tap(m, &MenuInput::up, 2);  // wraps to START FLIGHT, then CONDITIONS above it
    tap(m, &MenuInput::accept);
    REQUIRE(m.top() == ScreenId::Conditions);

    const FlightConditions& c = m.setup().conditions;
    tap(m, &MenuInput::left);  // wraps
    CHECK(c.time == TimeChoice::RealTime);
    tap(m, &MenuInput::right, 6);
    CHECK(c.time == TimeChoice::Dusk);
    tap(m, &MenuInput::down);
    tap(m, &MenuInput::right, 3);
    CHECK(c.weather == WeatherChoice::Broken);
    tap(m, &MenuInput::down);
    tap(m, &MenuInput::down);  // WIND FROM is dimmed without a wind: back to TIME
    tap(m, &MenuInput::right);
    CHECK(c.time == TimeChoice::Night);
    tap(m, &MenuInput::left);
    tap(m, &MenuInput::down, 2);
    tap(m, &MenuInput::right, 2);
    CHECK(c.wind == WindChoice::Light);
    tap(m, &MenuInput::down);
    tap(m, &MenuInput::right, 3);
    CHECK(c.windFrom == WindFrom::LeftCross);
    tap(m, &MenuInput::back);
    REQUIRE(m.top() == ScreenId::Setup);

    const MenuResult r = tap(m, &MenuInput::start);
    REQUIRE(r.action == MenuAction::StartFlight);
    CHECK(conditionsFromScenario(r.scenario) == c);
    CHECK(*r.scenario.weather.windFromTrueDeg == doctest::Approx(70));  // left of 160
    CHECK(r.scenario.clouds.layers.size() == 1);
    CHECK(radToDeg(sunAt(r.scenario.timeUtc, 45.3, -122.9).elevationRad) ==
          doctest::Approx(2).epsilon(0.2));

    // The next NEW FLIGHT shows them, from the file and from the running flight.
    REQUIRE(writeLastFlight(env.lastFlightPath, r.scenario));
    MenuSystem next(env);
    CHECK(next.setup().conditions == c);
    next.seedSetupFrom(Scenario{});
    CHECK(next.setup().conditions.isDefault());

    // SURPRISE ME: a c172p without an approach.
    std::string err;
    REQUIRE(m.openCanned("conditions", err));
    REQUIRE(m.top() == ScreenId::Conditions);
    for (int i = 0; i < 50; ++i) {
        tap(m, &MenuInput::y);
        CHECK(std::fabs(peakCrosswindKt(c)) <= kSurpriseMaxPistonCrosswindKt);
        CHECK(c.weather != WeatherChoice::LowIfr);
        CHECK(c.wind != WindChoice::AsReported);
    }
}

TEST_CASE("sky: an hour of simulation time moves the sun by 15 degrees") {
    SkyClock clock;
    world::Atmosphere atm;
    world::UtcTime start;
    REQUIRE(world::parseUtc("2026-06-21T23:30:00", start));  // over midnight UTC
    clock.start(start);
    atm.setUtc(start);
    const double lon0 = world::solarPosition(atm.utc()).subsolarLonDeg;
    int updates = 0;
    for (int i = 1; i <= 36000; ++i) {  // 0.1 s frames
        world::UtcTime t;
        if (!clock.advance(i * 0.1, t)) continue;
        atm.setUtc(t);
        ++updates;
    }
    const double movedDeg = wrap180(lon0 - world::solarPosition(atm.utc()).subsolarLonDeg);
    CHECK(movedDeg == doctest::Approx(15).epsilon(0.01));
    CHECK(updates <= 360);  // at most every 10 s
    CHECK(updates >= 355);
    CHECK(atm.utc().day == 22);
    CHECK(atm.utc().hour == 0);

    // Paused: the simulation time and the sun stand still. A new flight starts over.
    world::UtcTime t;
    CHECK_FALSE(clock.advance(3600.0, t));
    clock.start(start);
    CHECK_FALSE(clock.advance(5.0, t));
    REQUIRE(clock.advance(10.0, t));
    CHECK(utcText(t) == "2026-06-21T23:30:10");
}

TEST_CASE("sky: a flight without a time starts at noon on 21 June, as before") {
    for (double lonDeg : {-122.5975, -100.0, 0.0, 100.0, 179.0, -179.0}) {
        CAPTURE(lonDeg);
        const world::UtcTime t = defaultStartUtc(lonDeg);
        // The code U3 replaced in App.cpp.
        const double utcH = 12.0 - lonDeg / 15.0;
        CHECK(t.hour == static_cast<int>(std::floor(std::fmod(utcH + 24.0, 24.0))));
        CHECK(t.minute == static_cast<int>((std::fmod(utcH + 24.0, 24.0) - t.hour) * 60.0));
        CHECK(t.month == 6);
        CHECK(t.day == 21);
        CHECK(t.second == 0);
    }
}

TEST_CASE("sky: adding seconds crosses days, months and years") {
    world::UtcTime t;
    REQUIRE(world::parseUtc("2026-12-31T23:59:30", t));
    CHECK(utcText(utcPlusSeconds(t, 45)) == "2027-01-01T00:00:15");
    CHECK(utcText(utcPlusSeconds(utcPlusSeconds(t, 45), -45)) == "2026-12-31T23:59:30");
    REQUIRE(world::parseUtc("2028-02-28T12:00:00", t));
    CHECK(utcText(utcPlusSeconds(t, 86400)) == "2028-02-29T12:00:00");
    CHECK(utcText(utcPlusSeconds(t, 2 * 86400)) == "2028-03-01T12:00:00");
}

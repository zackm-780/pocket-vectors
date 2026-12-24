// S3: what falls at the field: the METAR's present weather, the scenario's [weather] precip, how
// the sources combine, and where and how hard it falls.
#include <doctest/doctest.h>

#include <cmath>
#include <limits>
#include <string>

#include "app/Scenario.h"
#include "app/Settings.h"
#include "world/CloudsLogic.h"
#include "world/Weather.h"

using namespace fsim;
using namespace fsim::world;

namespace {

constexpr Precip kDry{};
constexpr Precip kLightRain{PrecipStrength::Light, PrecipKind::Rain};
constexpr Precip kRain{PrecipStrength::Moderate, PrecipKind::Rain};
constexpr Precip kHeavyRain{PrecipStrength::Heavy, PrecipKind::Rain};
constexpr Precip kLightSnow{PrecipStrength::Light, PrecipKind::Snow};
constexpr Precip kSnow{PrecipStrength::Moderate, PrecipKind::Snow};
constexpr Precip kHeavySnow{PrecipStrength::Heavy, PrecipKind::Snow};

struct Report {
    const char* text;
    Precip precip;
};

Metar parse(const std::string& text) {
    Metar m;
    REQUIRE_MESSAGE(parseMetar(text, m), text);
    return m;
}

void checkReport(const Report& r) {
    CAPTURE(r.text);
    CHECK(std::string(precipName(parse(r.text).precip)) == precipName(r.precip));
}

}  // namespace

TEST_CASE("weather: METAR reports with precipitation") {
    for (const Report& r : {
             Report{"KPDX 231753Z 18008KT 6SM -RA BR BKN025 OVC050 08/07 A2982", kLightRain},
             Report{"KSEA 231753Z 20010KT 5SM RA OVC018 09/08 A2975", kRain},
             Report{"KMIA 231753Z 09015G25KT 2SM +SHRA BKN015CB 26/24 A2990", kHeavyRain},
             Report{"KBOS 231754Z 36012KT 3SM -SN OVC020 M02/M05 A3001", kLightSnow},
             Report{"ENGM 231750Z 02006KT 2000 SN VV008 M04/M05 Q0998", kSnow},
             Report{"CYUL 231800Z 05020KT 1/4SM +SN FZFG VV003 M06/M07 A2950", kHeavySnow},
             Report{"EGLL 231750Z 24010KT 4000 DZ BKN006 10/10 Q1008", kLightRain},
             Report{"KORD 231751Z 09011KT 2SM -FZRA BR OVC008 M01/M02 A2970", kLightRain},
             Report{"KDFW 231753Z 17018G28KT 4SM TSRA BKN030CB 22/19 A2968", kRain},
             Report{"KOKC 231752Z 19025G40KT 1SM +TSRAGR OVC025CB 21/18 A2955", kHeavyRain},
             Report{"BIKF 231800Z 12022KT 3000 RASN SCT008 BKN015 01/M00 Q0985", kRain},
             Report{"KBUF 231754Z 27015G24KT 1SM SHSN BKN019 M03/M06 A2993", kSnow},
             Report{"EHAM 231755Z AUTO 26008KT 5000 -DZ BR VCFG BKN005 07/07 Q1016", kLightRain},
             Report{"LFPG 231800Z 22009KT 8000 RA BKN025 11/09 Q1005 TEMPO 3000 +TSRA", kRain},
         })
        checkReport(r);
}

TEST_CASE("weather: METAR precipitation: drizzle, ice, mixed and several groups") {
    for (const Report& r : {
             Report{"XXXX 010000Z 00000KT -DZ", kLightRain},
             Report{"XXXX 010000Z 00000KT +DZ", kRain},
             Report{"XXXX 010000Z 00000KT +DZRA", kHeavyRain},  // not drizzle alone
             Report{"XXXX 010000Z 00000KT SNRA", kSnow},        // the first code names it
             Report{"XXXX 010000Z 00000KT -SG", kLightSnow},
             Report{"XXXX 010000Z 00000KT IC", kLightSnow},
             Report{"XXXX 010000Z 00000KT PL", kRain},
             Report{"XXXX 010000Z 00000KT -SN +RA", kHeavyRain},  // the strongest wins
             Report{"XXXX 010000Z 00000KT -RA -SN", kLightRain},  // a tie: the first
             Report{"XXXX 010000Z 00000KT +SN VCSH BR", kHeavySnow},
             Report{"XXXX 010000Z 00000KT -RA BLSN", kLightRain},
             Report{"XXXX 010000Z 00000KT +FC", kDry},
             Report{"XXXX 010000Z 00000KT RAXX", kDry},  // nothing may be left over
         })
        checkReport(r);
}

TEST_CASE("weather: METAR reports without precipitation at the field") {
    for (const char* text : {
             "KPHX 231751Z 00000KT 10SM CLR 18/M04 A3012",
             "KSFO 231756Z 28004KT 3SM BR HZ FEW004 12/11 A3018",
             "KDEN 231753Z 35012KT 10SM VCSH SCT060 05/M02 A3002",
             "KFAR 231753Z 33028G36KT 1/2SM BLSN VV004 M15/M17 A2981",
             "CYWG 231800Z 32018KT 5SM DRSN SCT030 M18/M22 A3005",
             "KMCO 231753Z 24006KT 10SM VCTS SCT040CB 28/22 A3000",
             "KELP 231751Z 27015KT 10SM TS FEW080CB 30/05 A2992",
             "KAUS 231753Z 18007KT 10SM BKN040 19/14 A3001 RMK AO2 RAB05E20 P0001",
             "LIRF 231750Z 21008KT 9999 RERA SCT030 14/10 Q1012",
             "EDDF 231750Z 24007KT 9999 BKN030 08/05 Q1019 TEMPO -RA",
         }) {
        CAPTURE(text);
        CHECK_FALSE(parse(text).precip.any());
    }
}

TEST_CASE("weather: the present weather leaves the other METAR groups alone") {
    const Metar rain = parse("KPDX 231753Z 18008KT 6SM -RA BR BKN025 OVC050 08/07 A2982");
    CHECK(rain.windFromTrueDeg == doctest::Approx(180));
    CHECK(rain.windKt == doctest::Approx(8));
    CHECK(rain.visibilityM == doctest::Approx(6 * 1609.344f));
    CHECK(rain.ceilingFt == doctest::Approx(2500));
    CHECK(rain.clouds.size() == 2);
    CHECK(rain.tempC == doctest::Approx(8));
    const Metar snow = parse("CYUL 231800Z 05020KT 1/4SM +SN FZFG VV003 M06/M07 A2950");
    CHECK(snow.windKt == doctest::Approx(20));
    CHECK(snow.visibilityM == doctest::Approx(0.25f * 1609.344f));
    CHECK(snow.ceilingFt == doctest::Approx(300));
    CHECK(snow.tempC == doctest::Approx(-6));
    CHECK(snow.hasAltimeter);
}

TEST_CASE("weather: the words of [weather] precip") {
    for (const Precip& p : {kDry, kLightRain, kRain, kHeavyRain, kLightSnow, kSnow, kHeavySnow}) {
        CAPTURE(precipName(p));
        Precip back = kHeavySnow;
        REQUIRE(parsePrecip(precipName(p), back));
        CHECK(back == p);
    }
    CHECK(std::string(precipName(kDry)) == "none");
    CHECK(std::string(precipName(kRain)) == "moderate rain");
    CHECK(std::string(precipName(kHeavySnow)) == "heavy snow");
    Precip p;
    REQUIRE(parsePrecip("Heavy SNOW", p));
    CHECK(p == kHeavySnow);
    REQUIRE(parsePrecip("light", p));  // a strength alone means rain
    CHECK(p == kLightRain);
    CHECK(Precip{PrecipStrength::None, PrecipKind::Snow} == kDry);  // nothing falls either way
    CHECK(kRain != kSnow);

    p = kHeavySnow;
    for (const char* bad : {"", "rain", "snow", "drizzle", "hard rain", "light hail", "none rain",
                            "light rain snow"}) {
        CAPTURE(bad);
        CHECK_FALSE(parsePrecip(bad, p));
        CHECK(p == kHeavySnow);
    }
}

TEST_CASE("weather: scenario [weather] precip and the last flight file") {
    Scenario s;
    std::string err;
    REQUIRE(parseScenario("[weather]\nprecip = Heavy Snow\n", s, err));
    REQUIRE(s.weather.precip.has_value());
    CHECK(*s.weather.precip == kHeavySnow);
    CHECK_FALSE(s.weather.uniformWind);

    CHECK_FALSE(parseScenario("[weather]\nprecip = hail\n", s, err));
    CHECK(err == "[weather] precip: expected none, or light, moderate or heavy with rain or snow "
                 "(got 'hail')");

    for (const Precip& p : {kDry, kLightRain, kHeavySnow}) {
        CAPTURE(precipName(p));
        Scenario a;
        a.weather.precip = p;
        const std::string ini = scenarioToIni(a);
        CHECK(ini.find(std::string("[weather]\nprecip = ") + precipName(p) + "\n") !=
              std::string::npos);
        Scenario b;
        REQUIRE_MESSAGE(parseScenario(ini, b, err), err);
        REQUIRE(b.weather.precip.has_value());
        CHECK(*b.weather.precip == p);
        CHECK(scenarioToIni(b) == ini);
    }
    // Without it nothing is written.
    const std::string ini = scenarioToIni(Scenario{});
    CHECK(ini.find("precip") == std::string::npos);
    CHECK(ini.find("[weather]") == std::string::npos);
    Scenario b;
    REQUIRE_MESSAGE(parseScenario(ini, b, err), err);
    CHECK_FALSE(b.weather.precip.has_value());
}

TEST_CASE("weather: precipitation from the scenario, else the METAR, else none") {
    const Metar metar = parse("KPDX 231753Z 18008KT 6SM +RA OVC018 08/07 A2982");
    WeatherSetup setup;
    CHECK(resolveWeather(setup, {}, &metar, 0).precip == kHeavyRain);
    CHECK(resolveWeather(setup, {}, nullptr, 0).precip == kDry);

    setup.precip = kLightSnow;
    const WeatherConditions c = resolveWeather(setup, {}, &metar, 0);
    CHECK(c.precip == kLightSnow);
    CHECK(c.source == "scenario+metar KPDX");
    CHECK(resolveWeather(setup, {}, nullptr, 0).source == "scenario");
    setup.precip = kDry;  // "none" beats a METAR's rain
    CHECK(resolveWeather(setup, {}, &metar, 0).precip == kDry);

    setup.precip.reset();
    WeatherOptions options;
    options.useMetar = false;
    CHECK(resolveWeather(setup, options, &metar, 0).precip == kDry);
    setup.metar = false;
    CHECK(resolveWeather(setup, {}, &metar, 0).precip == kDry);
}

TEST_CASE("weather: the height precipitation falls from") {
    auto deck = [](std::initializer_list<CloudLayer> layers) {
        CloudDeck d;
        for (const CloudLayer& l : layers) d.layers[d.count++] = l;
        return d;
    };
    const float field = 1000;
    const CloudLayer sct{CloudCover::Scattered, 2500, 3500};
    const CloudLayer ovc{CloudCover::Overcast, 4000, 6000};
    const CloudLayer high{CloudCover::Overcast, 26000, 27000};
    const CloudLayer few{CloudCover::Few, 5000, 5800};
    CHECK(precipTopFtMsl(deck({ovc}), field) == doctest::Approx(6000));
    CHECK(precipTopFtMsl(deck({sct, ovc}), field) == doctest::Approx(6000));
    CHECK(precipTopFtMsl(deck({sct, ovc, high}), field) == doctest::Approx(6000));  // not the high
    CHECK(precipTopFtMsl(deck({{CloudCover::Broken, 2000, 3000}, sct}), field) ==
          doctest::Approx(3000));  // broken beats a higher scattered top
    CHECK(precipTopFtMsl(deck({few, high}), field) == doctest::Approx(27000));  // any top
    CHECK(precipTopFtMsl(deck({few}), field) == doctest::Approx(5800));
    CHECK(precipTopFtMsl(deck({}), field) == doctest::Approx(field + kPrecipNoCloudTopAglFt));
    // The limit is above the field, not above the sea.
    const CloudLayer mid{CloudCover::Overcast, 12500, 13000};
    CHECK(precipTopFtMsl(deck({few, mid}), 1000) == doctest::Approx(13000));
    CHECK(precipTopFtMsl(deck({mid, high}), 0) == doctest::Approx(27000));
    CHECK(precipTopFtMsl(deck({ovc}), std::numeric_limits<float>::quiet_NaN()) == 0);
}

TEST_CASE("weather: how hard it falls at the eye") {
    const float top = 6000;
    CHECK(precipAmount01(kLightRain, top, 0) == doctest::Approx(0.35f));
    CHECK(precipAmount01(kRain, top, 0) == doctest::Approx(0.65f));
    CHECK(precipAmount01(kHeavyRain, top, 0) == doctest::Approx(1.0f));
    CHECK(precipAmount01(kHeavySnow, top, 0) == doctest::Approx(1.0f));
    CHECK(precipAmount01(kDry, top, 0) == 0);
    // Below the cloud and inside it, up to the fade.
    CHECK(precipAmount01(kHeavyRain, top, top - kPrecipFadeFt) == doctest::Approx(1.0f));
    CHECK(precipAmount01(kHeavyRain, top, top - kPrecipFadeFt / 2) == doctest::Approx(0.5f));
    CHECK(precipAmount01(kHeavyRain, top, top) == 0);
    CHECK(precipAmount01(kHeavyRain, top, top + 5000) == 0);
    float last01 = 1.0f;
    for (float eye = top - kPrecipFadeFt; eye <= top + 10; eye += 10) {
        const float a01 = precipAmount01(kHeavyRain, top, eye);
        CHECK(a01 <= last01);
        CHECK(a01 >= 0);
        last01 = a01;
    }
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    CHECK(precipAmount01(kRain, nan, 0) == 0);
    CHECK(precipAmount01(kRain, top, nan) == 0);
    CHECK(precipAmount01(kRain, inf, 0) == 0);
    CHECK(precipAmount01(kRain, top, -inf) == 0);
}

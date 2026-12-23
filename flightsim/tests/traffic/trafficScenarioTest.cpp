#include <doctest/doctest.h>

#include <string>

#include "app/Scenario.h"
#include "app/Settings.h"

using namespace fsim;
using traffic::TrafficDensity;

namespace {

const char* kBase = "[scenario]\naircraft = c172p\nairport = XTST\nrunway = 27\nstart = final\n";

Scenario parsed(const std::string& section) {
    Scenario s;
    std::string error;
    REQUIRE_MESSAGE(parseScenario(kBase + section, s, error), error);
    return s;
}

// The error of a scenario that must not parse.
std::string refused(const std::string& section) {
    Scenario s;
    std::string error;
    CHECK_FALSE(parseScenario(kBase + section, s, error));
    return error;
}

bool has(const std::string& text, const std::string& part) {
    return text.find(part) != std::string::npos;
}

}  // namespace

TEST_CASE("traffic: a scenario without [traffic] has nothing set") {
    const Scenario s = parsed("");
    CHECK_FALSE(s.traffic.set);
    CHECK_FALSE(s.traffic.density.has_value());
    CHECK_FALSE(s.traffic.seed.has_value());
    CHECK(s.traffic.placed.empty());
    CHECK_FALSE(has(scenarioToIni(s), "[traffic]"));
}

TEST_CASE("traffic: the [traffic] section reads density, seed and placed aircraft") {
    const Scenario s = parsed("[traffic]\n"
                              "density = Normal\n"
                              "seed = 7\n"
                              "ac1 = c172p, 45.60, -122.70, 2500, 90, 100, 270\n"
                              "ac3 = 737,-33.5,151.25,35000,360,450,12.5\n"
                              "ac1_hold = 1\n"
                              "ac2_hold = 1\n"                  // there is no ac2
                              "runway_flow = KPDX, 28R, 4\n");  // a later card's key
    CHECK(s.traffic.set);
    CHECK(s.traffic.density == TrafficDensity::Normal);
    CHECK(s.traffic.seed == 7u);
    REQUIRE(s.traffic.placed.size() == 2u);  // the gap at ac2 is fine
    const traffic::TrafficPlacement& a = s.traffic.placed[0];
    CHECK(a.typeId == "c172p");
    CHECK(a.latDeg == doctest::Approx(45.60));
    CHECK(a.lonDeg == doctest::Approx(-122.70));
    CHECK(a.altMslFt == doctest::Approx(2500));
    CHECK(a.trackTrueDeg == doctest::Approx(90));
    CHECK(a.gsKt == doctest::Approx(100));
    CHECK(a.durationS == doctest::Approx(270));
    CHECK(a.number == 1);
    CHECK(a.hold);
    CHECK_FALSE(s.traffic.placed[1].hold);
    CHECK(s.traffic.placed[1].number == 3);
    CHECK(s.traffic.placed[1].typeId == "737");
    CHECK(s.traffic.placed[1].durationS == doctest::Approx(12.5));
}

TEST_CASE("traffic: an empty [traffic] section counts as set") {
    const Scenario s = parsed("[traffic]\n");
    CHECK(s.traffic.set);
    CHECK_FALSE(s.traffic.density.has_value());
    CHECK_FALSE(s.traffic.seed.has_value());
    CHECK(parsed("[traffic]\ndensity = off\n").traffic.density == TrafficDensity::Off);
    CHECK(parsed("[traffic]\ndensity = LIGHT\n").traffic.density == TrafficDensity::Light);
    CHECK(parsed("[traffic]\nseed = 4294967295\n").traffic.seed == 4294967295u);
}

TEST_CASE("traffic: bad [traffic] values are refused, naming the key and the text") {
    std::string e = refused("[traffic]\ndensity = heavy\n");
    CHECK(has(e, "[traffic] density"));
    CHECK(has(e, "'heavy'"));

    for (const char* seed : {"-1", "1.5", "seven", "", "4294967296"}) {
        e = refused(std::string("[traffic]\nseed = ") + seed + "\n");
        CHECK(has(e, "[traffic] seed"));
        CHECK(has(e, std::string("'") + seed + "'"));
    }

    const char* const bad[] = {
        "c172p, 45, -122, 2500, 90, 100",          // six fields
        "c172p, 45, -122, 2500, 90, 100, 270, 1",  // eight
        ", 45, -122, 2500, 90, 100, 270",          // no type
        "c172p, north, -122, 2500, 90, 100, 270",  // not a number
        "c172p, 45, -122, 2500 ft, 90, 100, 270", "c172p, 45, -122, nan, 90, 100, 270",
        "c172p, 90.5, -122, 2500, 90, 100, 270",  // latitude
        "c172p, 45, -180.5, 2500, 90, 100, 270",  // longitude
        "c172p, 45, -122, 2500, -1, 100, 270",    // track
        "c172p, 45, -122, 2500, 361, 100, 270",
        "c172p, 45, -122, 2500, 90, -5, 270",  // speed
        "c172p, 45, -122, 2500, 90, 100, 0",   // time
        "c172p, 45, -122, 2500, 90, 100, -3",
    };
    for (const char* value : bad) {
        e = refused(std::string("[traffic]\nac2 = ") + value + "\n");
        CHECK_MESSAGE(has(e, "[traffic] ac2"), value);
        CHECK_MESSAGE(has(e, std::string("'") + value + "'"), e);
    }
}

TEST_CASE("traffic: [traffic] round trips through scenarioToIni") {
    const Scenario a = parsed("[traffic]\n"
                              "density = light\n"
                              "seed = 123456789\n"
                              "ac2 = c172p, 45.5887123, -122.5968765, 2500, 281.5, 100, 270\n"
                              "ac2_hold = 1\n"
                              "ac12 = 737, -0.000123, 179.999999, 35000, 0, 0, 3600\n");
    const std::string ini = scenarioToIni(a);
    CHECK(has(ini, "[traffic]"));
    Scenario b;
    std::string error;
    REQUIRE_MESSAGE(parseScenario(ini, b, error), error);
    CHECK(b.traffic.set);
    CHECK(b.traffic.density == a.traffic.density);
    CHECK(b.traffic.seed == a.traffic.seed);
    REQUIRE(b.traffic.placed.size() == 2u);
    for (size_t i = 0; i < 2; ++i) {
        const traffic::TrafficPlacement &p = a.traffic.placed[i], &q = b.traffic.placed[i];
        CHECK(q.typeId == p.typeId);
        CHECK(q.latDeg == doctest::Approx(p.latDeg).epsilon(1e-9));
        CHECK(q.lonDeg == doctest::Approx(p.lonDeg).epsilon(1e-9));
        CHECK(q.altMslFt == p.altMslFt);
        CHECK(q.trackTrueDeg == p.trackTrueDeg);
        CHECK(q.gsKt == p.gsKt);
        CHECK(q.durationS == p.durationS);
        CHECK(q.hold == p.hold);
    }
    CHECK(b.traffic.placed[0].hold);
    CHECK_FALSE(b.traffic.placed[1].hold);
    CHECK(has(ini, "\nac2_hold = 1\n"));
    CHECK_FALSE(has(ini, "ac12_hold"));
    CHECK(scenarioToIni(b) == ini);

    // Only what was chosen is written: an empty section stays empty.
    const std::string bare = scenarioToIni(parsed("[traffic]\n"));
    CHECK(has(bare, "[traffic]"));
    CHECK_FALSE(has(bare, "density"));
    REQUIRE_MESSAGE(parseScenario(bare, b, error), error);
    CHECK(b.traffic.set);
    CHECK_FALSE(b.traffic.density.has_value());
}

TEST_CASE("traffic: a placed aircraft keeps its number through a saved scenario") {
    const Scenario a = parsed("[traffic]\nac3 = c172p, 45, -122, 2500, 90, 100, 270\n");
    REQUIRE(a.traffic.placed.size() == 1u);
    CHECK(a.traffic.placed[0].number == 3);
    const std::string ini = scenarioToIni(a);
    CHECK(has(ini, "\nac3 = c172p, "));
    CHECK_FALSE(has(ini, "\nac1 = "));
    Scenario b;
    std::string error;
    REQUIRE_MESSAGE(parseScenario(ini, b, error), error);
    REQUIRE(b.traffic.placed.size() == 1u);
    CHECK(b.traffic.placed[0].number == 3);

    // One made without a number gets the next free one, around those that have theirs.
    Scenario made = a;
    traffic::TrafficPlacement extra = a.traffic.placed[0];
    extra.number = 0;
    extra.typeId = "pa28";
    made.traffic.placed.insert(made.traffic.placed.begin(), extra);
    extra.number = 1;
    extra.typeId = "737";
    made.traffic.placed.push_back(extra);
    const std::string mixed = scenarioToIni(made);
    CHECK(has(mixed, "\nac2 = pa28, "));
    CHECK(has(mixed, "\nac3 = c172p, "));
    CHECK(has(mixed, "\nac1 = 737, "));
}

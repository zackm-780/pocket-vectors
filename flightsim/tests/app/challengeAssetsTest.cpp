// U6: the shipped challenge files (assets/challenges). No data pack: what needs the airports is
// checked by challengeFlightTest.cpp.
#include <doctest/doctest.h>

#include <algorithm>
#include <filesystem>
#include <string>
#include <vector>

#include "app/Challenge.h"
#include "core/Paths.h"

using namespace fsim;

namespace {

bool printableAscii(const std::string& text) {
    return std::all_of(text.begin(), text.end(), [](char c) { return c >= 32 && c <= 126; });
}

}  // namespace

TEST_CASE("app: the shipped challenges are complete and fit the screen") {
    const Paths paths = Paths::resolve({});
    const std::string dir = paths.asset("assets/challenges");
    std::vector<std::string> files;
    for (const auto& entry : std::filesystem::directory_iterator(dir))
        if (entry.path().extension() == ".ini") files.push_back(entry.path().string());
    CHECK(files.size() == 10);
    CHECK(loadChallenges(dir).size() == files.size());  // none left out

    std::vector<int> orders;
    for (const std::string& file : files) {
        CAPTURE(file);
        Challenge c;
        std::string error;
        REQUIRE_MESSAGE(loadChallenge(file, c, error), error);
        const Scenario& sc = c.scenario;
        CHECK(fileExists(paths.asset("assets/aircraft/" + sc.aircraftId + ".ini")));

        CHECK(!c.title.empty());
        CHECK(c.title.size() <= kChallengeTitleChars);
        CHECK(printableAscii(c.title));
        for (const std::string& line : c.brief) {
            CHECK(!line.empty());
            CHECK(line.size() <= kChallengeBriefChars);
            CHECK(printableAscii(line));
        }
        CHECK(c.bronze > 0);
        CHECK(c.bronze < c.silver);
        CHECK(c.silver < c.gold);
        CHECK(c.gold <= 100);
        CHECK(c.lengthMin >= 1);
        CHECK(c.lengthMin <= 10);
        orders.push_back(c.order);

        CHECK(c.landAirport == sc.airportIdent);
        // In the air: a final, or a cruise start (over the field unless the file gives a point).
        CHECK((sc.startKind == "final" || sc.startKind == "cruise"));
        if (sc.startKind == "final") CHECK(sc.distanceNm <= 10);
        if (sc.hasStartPosition) {  // inside the pdx_oth pack's box
            CHECK(sc.startLatDeg > 43.0);
            CHECK(sc.startLatDeg < 46.3);
            CHECK(sc.startLonDeg > -124.7);
            CHECK(sc.startLonDeg < -121.4);
        }
        // Its own time and weather, so no METAR on the card or the web can change it.
        CHECK(!sc.timeUtc.empty());
        CHECK(sc.weather.metar == false);
        CHECK(sc.weather.windKt.has_value());
        CHECK(sc.weather.visibilityM.has_value());
        CHECK(sc.clouds.set);
    }
    std::sort(orders.begin(), orders.end());
    CHECK(orders == std::vector<int>{1, 2, 3, 4, 5, 6, 7, 8, 9, 10});
}

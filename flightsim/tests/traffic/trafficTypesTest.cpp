#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "core/Geo.h"
#include "core/Paths.h"
#include "core/Units.h"
#include "traffic/TrafficTypes.h"

using namespace fsim;
using namespace fsim::traffic;

namespace {

std::string tempDir(const char* leaf) {
    const std::filesystem::path p =
        std::filesystem::temp_directory_path() / "fsim_traffic_tests" / leaf;
    std::filesystem::remove_all(p);
    std::filesystem::create_directories(p);
    return p.string();
}

void writeText(const std::string& path, const std::string& text) {
    std::ofstream(path, std::ios::binary) << text;
}

std::string profileText(const std::string& id, const std::string& speeds) {
    return "[aircraft]\nid = " + id + "\njsbsim_model = " + id + "\n[speeds_kt]\n" + speeds +
           "[cruise]\nias_kt = 100\n[view]\nwingspan_m = 10\n";
}

const char* const kSpeeds = "vr = 55\nvref = 65\nvno = 129\n";
const char* const kRates = "climb_fpm = 600\ndescent_fpm = 500\n";

}  // namespace

TEST_CASE("traffic: the shipped types load for every aircraft") {
    const Paths paths = Paths::resolve({});
    std::vector<TrafficType> types;
    std::string error;
    REQUIRE_MESSAGE(loadTrafficTypes(paths.asset("assets/traffic/types.ini"),
                                     paths.asset("assets/aircraft"), types, error),
                    error);
    REQUIRE(types.size() == 10);
    CHECK(std::is_sorted(types.begin(), types.end(),
                         [](const TrafficType& a, const TrafficType& b) { return a.id < b.id; }));
    for (const TrafficType& t : types) {
        CAPTURE(t.id);
        CHECK(t.wingspanM > 8);
        CHECK(t.wingspanM < 70);
        CHECK(t.vrKt > 40);
        CHECK(t.minKt == t.vrefKt);
        CHECK(t.cruiseKt >= t.minKt);
        CHECK(t.cruiseKt <= t.maxKt);
        CHECK(t.cruiseAltFt >= 3000);
        CHECK(t.weight > 0);
        CHECK(t.climbFpm >= 500);
        CHECK(t.descentFpm >= 500);
        CHECK(t.minRunwayFt >= 1800);
        CHECK(t.hardRunwayOnly == t.jet());
    }
    const int c172 = findTrafficType(types, "C172P"), b737 = findTrafficType(types, "737");
    REQUIRE(c172 >= 0);
    REQUIRE(b737 >= 0);
    CHECK(types[c172].maxKt == 129);  // vno
    CHECK(types[b737].maxKt == 340);  // vmo
    CHECK(types[b737].retractableGear);
    CHECK(types[b737].minRunwayFt == 6000);
    CHECK(findTrafficType(types, "concorde") == -1);
}

TEST_CASE("traffic: a broken type is skipped and no type at all is an error") {
    const std::string dir = tempDir("types");
    for (const char* id : {"good", "slowclimb", "steep", "light", "nosection"})
        writeText(dir + "/" + id + ".ini", profileText(id, kSpeeds));
    writeText(dir + "/novref.ini", profileText("novref", "vr = 55\nvno = 129\n"));
    writeText(dir + "/._good.ini", profileText("hidden", kSpeeds));
    const std::string ini = dir + "/list.txt";
    writeText(ini, std::string("[good]\n") + kRates + "[slowclimb]\nclimb_fpm = 50\n" +
                       "descent_fpm = 500\n[steep]\nclimb_fpm = 600\ndescent_fpm = 9000\n" +
                       "[light]\nweight = -1\n" + kRates + "[novref]\n" + kRates + "[hidden]\n" +
                       kRates + "[noprofile]\n" + kRates);
    std::vector<TrafficType> types;
    std::string error;
    REQUIRE_MESSAGE(loadTrafficTypes(ini, dir, types, error), error);
    REQUIRE(types.size() == 1);
    CHECK(types[0].id == "good");
    CHECK(types[0].weight == 1);
    CHECK_FALSE(types[0].hardRunwayOnly);

    writeText(ini, "[slowclimb]\nclimb_fpm = 50\n");
    CHECK_FALSE(loadTrafficTypes(ini, dir, types, error));
    CHECK(types.empty());
    CHECK_FALSE(error.empty());
    error.clear();
    CHECK_FALSE(loadTrafficTypes(dir + "/absent.txt", dir, types, error));
    CHECK_FALSE(error.empty());
}

TEST_CASE("traffic: true airspeed, state names") {
    CHECK(tasKtFromIas(100, 0) == doctest::Approx(100));
    CHECK(tasKtFromIas(100, 10000) == doctest::Approx(120));
    CHECK(tasKtFromIas(100, -500) == doctest::Approx(100));  // never less than IAS
    CHECK(std::string(trafficStateName(TrafficState::None)) == "none");
    CHECK(std::string(trafficStateName(TrafficState::Parked)) == "parked");
}

TEST_CASE("traffic: poses interpolate across north and the antimeridian") {
    TrafficPose a, b;
    a.latDeg = 10;
    b.latDeg = 11;
    a.lonDeg = 179.9;
    b.lonDeg = -179.7;
    a.headingTrueRad = static_cast<float>(degToRad(350));
    b.headingTrueRad = static_cast<float>(degToRad(20));
    a.trackTrueRad = static_cast<float>(degToRad(10));
    b.trackTrueRad = static_cast<float>(degToRad(340));
    a.rollRad = 0.2f;
    b.rollRad = -0.2f;
    a.gsKt = 100;
    b.gsKt = 120;
    a.gearDown = true;

    const TrafficPose q = interpolatePose(a, b, 0.25);
    CHECK(q.latDeg == doctest::Approx(10.25));
    CHECK(std::fabs(wrap180(q.lonDeg - 180)) < 1e-9);
    CHECK(radToDeg(q.headingTrueRad) == doctest::Approx(357.5));
    CHECK(radToDeg(q.trackTrueRad) == doctest::Approx(2.5));
    CHECK(q.rollRad == doctest::Approx(0.1));
    CHECK(q.gsKt == doctest::Approx(105));
    CHECK(q.gearDown);
    CHECK_FALSE(interpolatePose(a, b, 0.5).gearDown);

    // Westwards across the antimeridian.
    a.lonDeg = -179.9;
    b.lonDeg = 179.5;
    CHECK(interpolatePose(a, b, 0.5).lonDeg == doctest::Approx(179.8));
}

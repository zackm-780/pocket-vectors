// A4: airport_ops.csv (DATA.md 5.11) loads into Airport::ops. The rows in
// tests/fixtures/nav/airport_ops.csv are hand-made.
#include <doctest/doctest.h>

#include <filesystem>
#include <fstream>
#include <string>
#include <unistd.h>
#include <vector>

#include "nav/NavDb.h"

using namespace fsim;
namespace fs = std::filesystem;

namespace {

std::string fixtureDir() {
    std::string f = __FILE__;  // .../tests/nav/navdb_ops_test.cpp
    f = f.substr(0, f.find_last_of('/'));
    f = f.substr(0, f.find_last_of('/'));
    return f + "/fixtures/nav";
}

// A pack of its own: the fixture's airports and runways, plus the given airport_ops.csv.
struct TempPack {
    fs::path dir;
    explicit TempPack(const std::string& opsCsv = "")
        : dir(fs::temp_directory_path() / ("fsim_navdb_ops_" + std::to_string(::getpid()))) {
        fs::remove_all(dir);
        fs::create_directories(dir);
        for (const char* f : {"airports.csv", "runways.csv"})
            fs::copy_file(fs::path(fixtureDir()) / f, dir / f);
        if (!opsCsv.empty()) std::ofstream(dir / "airport_ops.csv", std::ios::binary) << opsCsv;
    }
    ~TempPack() { fs::remove_all(dir); }
};

void load(CsvNavDatabase& db, const std::string& dir) {
    std::string err;
    REQUIRE_MESSAGE(db.load(dir, err), err);
}

const AirportOps& opsOf(const CsvNavDatabase& db, const char* ident) {
    const Airport* a = db.findAirport(ident);
    REQUIRE(a != nullptr);
    return a->ops;
}

void checkDefaults(const AirportOps& ops) {
    CHECK(ops.towerCall.empty());
    CHECK(ops.towerHours.empty());
    CHECK(ops.approachCall.empty());
    CHECK(ops.towerMhz == 0);
    CHECK(ops.groundMhz == 0);
    CHECK(ops.ctafMhz == 0);
    CHECK(ops.atisMhz == 0);
    CHECK(ops.patternAltMslFt == 0);
    CHECK(ops.rightTraffic.empty());
}

}  // namespace

TEST_CASE("nav: airport_ops.csv loads into Airport::ops") {
    CsvNavDatabase db;
    load(db, fixtureDir());
    CHECK(db.stats().airportOps == 10);

    const AirportOps& koth = opsOf(db, "KOTH");
    CHECK(koth.towerCall == "NORTH BEND");
    CHECK(koth.towerHours == "0700-2100");
    CHECK(koth.approachCall == "SEATTLE ARTCC");
    CHECK(koth.towerMhz == doctest::Approx(118.45f));
    CHECK(koth.groundMhz == doctest::Approx(127.1f));
    CHECK(koth.ctafMhz == doctest::Approx(118.45f));
    CHECK(koth.atisMhz == 0);
    CHECK(koth.patternAltMslFt == 0);
    CHECK(koth.rightTraffic == std::vector<std::string>{"31"});

    const AirportOps& kpdx = opsOf(db, "KPDX");
    CHECK(kpdx.towerCall == "PORTLAND");
    CHECK(kpdx.towerHours == "24");
    CHECK(kpdx.approachCall == "PORTLAND");
    CHECK(kpdx.towerMhz == doctest::Approx(118.7f));
    CHECK(kpdx.groundMhz == doctest::Approx(121.9f));
    CHECK(kpdx.ctafMhz == 0);
    CHECK(kpdx.atisMhz == doctest::Approx(128.35f));
    CHECK(kpdx.rightTraffic == std::vector<std::string>{"28R", "10R"});

    const AirportOps& kvuo = opsOf(db, "KVUO");
    CHECK(kvuo.towerCall.empty());
    CHECK(kvuo.towerHours.empty());
    CHECK(kvuo.ctafMhz == doctest::Approx(119.0f));
    CHECK(kvuo.patternAltMslFt == doctest::Approx(1029));
    CHECK(kvuo.rightTraffic == std::vector<std::string>{"26"});

    // Untowered, with a common frequency and a center.
    const AirportOps& strip = opsOf(db, "04W");
    CHECK(strip.towerCall.empty());
    CHECK(strip.approachCall == "MINNEAPOLIS ARTCC");
    CHECK(strip.ctafMhz == doctest::Approx(122.9f));
    CHECK(strip.patternAltMslFt == 0);
    CHECK(strip.rightTraffic.empty());

    checkDefaults(opsOf(db, "XTST"));
}

TEST_CASE("nav: a pack without airport_ops.csv keeps the defaults") {
    const TempPack pack;
    CsvNavDatabase db;
    load(db, pack.dir.string());
    CHECK(db.stats().airportOps == 0);
    CHECK(db.airportCount() > 1);
    for (const char* ident : {"KOTH", "KPDX", "KVUO", "XTST"}) checkDefaults(opsOf(db, ident));
}

TEST_CASE("nav: bad rows and columns of airport_ops.csv") {
    // Reordered, and without the columns approach_call, atis_mhz and pattern_alt_msl_ft.
    const TempPack pack("right_traffic,tower_mhz,airport_ident,tower_call,tower_hours,"
                        "ground_mhz,ctaf_mhz\n"
                        "  31  13l ,257.8,koth, NORTH BEND ,\"0700-2100, SEASONAL\",junk,136.975\n"
                        "28R,118.7,ZZZZ,NOWHERE,24,121.9,\n"
                        ",117.95,KPDX,PORTLAND,24,121.9abc,137.025\n"
                        ",,KVUO\n");
    CsvNavDatabase db;
    load(db, pack.dir.string());
    CHECK(db.stats().airportOps == 3);
    CHECK(db.stats().skippedRows == 1);  // ZZZZ

    const AirportOps& koth = opsOf(db, "KOTH");
    CHECK(koth.towerCall == "NORTH BEND");
    CHECK(koth.towerHours == "0700-2100, SEASONAL");
    CHECK(koth.approachCall.empty());
    CHECK(koth.towerMhz == 0);  // UHF
    CHECK(koth.groundMhz == 0);
    CHECK(koth.ctafMhz == doctest::Approx(136.975f));
    CHECK(koth.atisMhz == 0);
    CHECK(koth.patternAltMslFt == 0);
    CHECK(koth.rightTraffic == std::vector<std::string>{"31", "13L"});

    const AirportOps& kpdx = opsOf(db, "KPDX");
    CHECK(kpdx.towerMhz == 0);
    CHECK(kpdx.groundMhz == 0);
    CHECK(kpdx.ctafMhz == 0);
    CHECK(kpdx.rightTraffic.empty());
    checkDefaults(opsOf(db, "KVUO"));
}

TEST_CASE("nav: airport_ops.csv without airport_ident is ignored") {
    const TempPack pack("ident,tower_call\nKOTH,NORTH BEND\n");
    CsvNavDatabase db;
    load(db, pack.dir.string());
    CHECK(db.stats().airportOps == 0);
    checkDefaults(opsOf(db, "KOTH"));
}

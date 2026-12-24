// W9a: ObstacleDb over tests/fixtures/nav/obstacles.csv (synthetic) and files written here.
#include <doctest/doctest.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "core/Log.h"
#include "traffic/allocCounter.h"
#include "world/ObstacleDb.h"

using namespace fsim;
using namespace fsim::world;
namespace fs = std::filesystem;

namespace {

const char* const kHeader = "lat_deg,lon_deg,agl_ft,amsl_ft,kind,lighting,quantity\n";
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

std::string fixturePath() {
    std::string f = __FILE__;  // .../tests/world/obstacleDbTest.cpp
    f = f.substr(0, f.find_last_of('/'));
    f = f.substr(0, f.find_last_of('/'));
    return f + "/fixtures/nav/obstacles.csv";
}

struct TempDir {
    fs::path dir = fs::temp_directory_path() / ("fsim_obstacles_" + std::to_string(::getpid()));
    TempDir() { fs::create_directories(dir); }
    ~TempDir() { fs::remove_all(dir); }
    std::string write(const std::string& text, const char* name = "obstacles.csv") const {
        const std::string path = (dir / name).string();
        std::ofstream(path, std::ios::binary) << text;
        return path;
    }
};

std::vector<const Obstacle*> query(const ObstacleDb& db, double south, double west, double north,
                                   double east) {
    std::vector<const Obstacle*> out;
    db.inBox(south, west, north, east, out);
    return out;
}

std::vector<const Obstacle*> all(const ObstacleDb& db) {
    return query(db, -kInf, -kInf, kInf, kInf);
}

std::string row(double lat, double lon, int heightFt) {
    char buf[128];
    std::snprintf(buf, sizeof buf, "%.17g,%.17g,%d,%d,tower,red,1\n", lat, lon, heightFt, heightFt);
    return buf;
}

struct Point {
    double latDeg, lonDeg;
};

// Deterministic points on both sides of the equator and the prime meridian: most clustered, some
// snapped to cell edges. A point's height is its index + 1, which names it in the results.
std::vector<Point> randomPoints(int count) {
    std::mt19937 rng(9);
    const auto uniform = [&](double lo, double hi) {
        return lo + (hi - lo) * (rng() / 4294967296.0);
    };
    std::vector<Point> out;
    for (int i = 0; i < count; ++i) {
        const double spanDeg = i % 10 == 0 ? 80.0 : 2.0;
        Point p{uniform(-spanDeg, spanDeg), uniform(-spanDeg, spanDeg)};
        if (i % 7 == 0) p.latDeg = std::round(p.latDeg * 4) / 4;
        if (i % 5 == 0) p.lonDeg = std::round(p.lonDeg * 4) / 4;
        out.push_back(p);
    }
    return out;
}

std::string csvOf(const std::vector<Point>& pts, const std::vector<int>& order) {
    std::string text = kHeader;
    for (const int i : order)
        text += row(pts[static_cast<size_t>(i)].latDeg, pts[static_cast<size_t>(i)].lonDeg, i + 1);
    return text;
}

std::vector<int> ids(const std::vector<const Obstacle*>& found) {
    std::vector<int> out;
    for (const Obstacle* o : found) out.push_back(static_cast<int>(o->heightAglFt));
    return out;
}

}  // namespace

TEST_CASE("obstacles: the fixture loads with every kind and lighting") {
    ObstacleDb db;
    REQUIRE(db.load(fixturePath()));
    CHECK(db.size() == 8);
    CHECK_FALSE(db.empty());
    CHECK(db.stats().skippedRows == 0);
    CHECK(db.stats().cells >= 2);

    std::vector<const Obstacle*> found = all(db);
    REQUIRE(found.size() == 8);
    std::sort(found.begin(), found.end(),
              [](const Obstacle* a, const Obstacle* b) { return a->latDeg < b->latDeg; });
    using K = ObstacleKind;
    using L = ObstacleLighting;
    const K kinds[] = {K::Tower, K::Building, K::Turbine, K::Pylon,
                       K::Stack, K::Tank,     K::Bridge,  K::Other};
    const L lights[] = {L::Red, L::White, L::Dual, L::None, L::Unknown, L::Red, L::White, L::None};
    const int quantities[] = {1, 1, 12, 2, 1, 1, 1, 1};
    for (int i = 0; i < 8; ++i) {
        CAPTURE(i);
        CHECK(found[static_cast<size_t>(i)]->kind == kinds[i]);
        CHECK(found[static_cast<size_t>(i)]->lighting == lights[i]);
        CHECK(found[static_cast<size_t>(i)]->quantity == quantities[i]);
    }
    CHECK(found[1]->latDeg == 45.5202);
    CHECK(found[1]->lonDeg == -122.6703);
    CHECK(found[1]->heightAglFt == 470.0f);
    CHECK(found[1]->topMslFt == 520.5f);
}

TEST_CASE("obstacles: unknown words and odd quantities still load") {
    const TempDir tmp;
    // Columns are found by name, in any order; lighting and quantity may be absent.
    ObstacleDb db;
    REQUIRE(db.load(tmp.write("kind,amsl_ft,agl_ft,lon_deg,lat_deg\nsilo,900,200,-122,45\n")));
    REQUIRE(db.size() == 1);
    CHECK(all(db)[0]->kind == ObstacleKind::Other);
    CHECK(all(db)[0]->lighting == ObstacleLighting::Unknown);
    CHECK(all(db)[0]->quantity == 1);
    CHECK(all(db)[0]->latDeg == 45);
    CHECK(all(db)[0]->topMslFt == 900.0f);

    const std::pair<const char*, int> quantities[] = {
        {"0", 1}, {"-3", 1}, {"2.5", 1}, {"x", 1}, {"", 1}, {"4x", 1}, {"17", 17}, {"1e9", 999}};
    for (const auto& q : quantities) {
        const char* text = q.first;
        const int expected = q.second;
        CAPTURE(text);
        REQUIRE(
            db.load(tmp.write(std::string(kHeader) + "45,-122,200,-5,mast,blue," + text + "\n")));
        REQUIRE(db.size() == 1);
        CHECK(all(db)[0]->quantity == expected);
        CHECK(all(db)[0]->kind == ObstacleKind::Other);
        CHECK(all(db)[0]->lighting == ObstacleLighting::Unknown);
        CHECK(all(db)[0]->topMslFt == -5.0f);  // ground below sea level
    }
}

TEST_CASE("obstacles: bad rows are skipped and counted") {
    const TempDir tmp;
    const char* bad[] = {"45.5abc,-122,200,300,tower,red,1",
                         ",-122,200,300,tower,red,1",
                         "91,-122,200,300,tower,red,1",
                         "45,-181,200,300,tower,red,1",
                         "45,nan,200,300,tower,red,1",
                         "45,-122,0,300,tower,red,1",
                         "45,-122,-5,300,tower,red,1",
                         "45,-122,inf,300,tower,red,1",
                         "45,-122,1e300,300,tower,red,1",
                         "45,-122,200,,tower,red,1",
                         "45,-122,200,3x,tower,red,1",
                         "45,-122,200,300,,red,1",
                         "45,-122,200,30"};  // the last line, cut off
    std::string text = std::string(kHeader) + "45,-122,200,300,tower,red,1\n";
    for (const char* line : bad) text += std::string(line) + "\n";
    text.pop_back();
    ObstacleDb db;
    REQUIRE(db.load(tmp.write(text)));
    CHECK(db.size() == 1);
    CHECK(db.stats().skippedRows == std::size(bad));
}

TEST_CASE("obstacles: a last line cut anywhere before its kind adds nothing") {
    const TempDir tmp;
    const std::string good = std::string(kHeader) + "45,-122,200,300,tower,red,1\n";
    const std::string last = "46.25,-121.5,400,1400,tower,red,3";
    const size_t kindAt = last.find("tower");
    for (size_t len = 1; len <= last.size(); ++len) {
        CAPTURE(len);
        ObstacleDb db;
        REQUIRE(db.load(tmp.write(good + last.substr(0, len))));
        CHECK(db.size() == (len > kindAt ? 2u : 1u));
    }
}

TEST_CASE("obstacles: no file or a missing column leaves the db empty; reload replaces") {
    const TempDir tmp;
    const std::string logPath = (tmp.dir / "log.txt").string();
    const auto loggedLines = [&] {
        std::ifstream in(logPath);
        std::string line;
        int n = 0;
        while (std::getline(in, line)) ++n;
        return n;
    };
    ObstacleDb db;
    REQUIRE(db.load(fixturePath()));
    REQUIRE(log::openFile(logPath));
    CHECK_FALSE(db.load((tmp.dir / "none.csv").string()));
    log::closeFile();
    CHECK(loggedLines() == 1);
    CHECK(db.empty());
    CHECK(db.size() == 0);
    CHECK(db.stats().cells == 0);
    CHECK(all(db).empty());

    const std::string columns[] = {"lat_deg", "lon_deg", "agl_ft", "amsl_ft", "kind"};
    for (const std::string& missing : columns) {
        CAPTURE(missing);
        std::string header;
        for (const std::string& c : columns)
            if (c != missing) header += c + ",";
        REQUIRE(db.load(fixturePath()));
        CHECK_FALSE(db.load(tmp.write(header + "lighting\n45,-122,200,300,tower\n")));
        CHECK(db.empty());
        CHECK(all(db).empty());
    }

    REQUIRE(db.load(fixturePath()));
    REQUIRE(log::openFile(logPath));
    CHECK(db.load(tmp.write(std::string(kHeader) + row(10, 20, 250))));
    log::closeFile();
    CHECK(loggedLines() == 1);
    REQUIRE(db.size() == 1);
    CHECK(all(db)[0]->latDeg == 10);
    CHECK(db.stats().cells == 1);
}

TEST_CASE("obstacles: inBox matches a brute-force scan, whatever the file's order") {
    const TempDir tmp;
    const std::vector<Point> pts = randomPoints(4000);
    std::vector<int> order(pts.size());
    for (size_t i = 0; i < order.size(); ++i) order[i] = static_cast<int>(i);
    ObstacleDb db, shuffled;
    REQUIRE(db.load(tmp.write(csvOf(pts, order))));
    std::shuffle(order.begin(), order.end(), std::mt19937(3));
    REQUIRE(shuffled.load(tmp.write(csvOf(pts, order), "shuffled.csv")));
    REQUIRE(db.size() == pts.size());

    std::mt19937 rng(17);
    const auto uniform = [&](double lo, double hi) {
        return lo + (hi - lo) * (rng() / 4294967296.0);
    };
    std::vector<const Obstacle*> found, other;
    size_t hits = 0;
    const auto check = [&](double south, double west, double north, double east) {
        CAPTURE(south);
        CAPTURE(west);
        CAPTURE(north);
        CAPTURE(east);
        db.inBox(south, west, north, east, found);
        shuffled.inBox(south, west, north, east, other);
        std::vector<int> expected;
        for (size_t i = 0; i < pts.size(); ++i)
            if (pts[i].latDeg >= south && pts[i].latDeg < north && pts[i].lonDeg >= west &&
                pts[i].lonDeg < east)
                expected.push_back(static_cast<int>(i) + 1);
        std::vector<int> got = ids(found);
        CHECK(ids(other) == got);
        std::sort(got.begin(), got.end());
        CHECK(got == expected);
        hits += expected.size();
    };
    for (int i = 0; i < 100; ++i) {
        const double s = uniform(-3, 3), w = uniform(-3, 3);
        check(s, w, s + uniform(0, 2), w + uniform(0, 2));
        // Edges exactly on cell edges.
        const double se = std::floor(s * 4) / 4, we = std::floor(w * 4) / 4;
        check(se, we, se + 0.25 * (1 + i % 4), we + 0.25 * (1 + i % 3));
        // Tiny, around one obstacle: its own edge inside and outside.
        const Point& p = pts[static_cast<size_t>(rng() % pts.size())];
        check(p.latDeg, p.lonDeg, std::nextafter(p.latDeg, 90.0), std::nextafter(p.lonDeg, 180.0));
        check(p.latDeg - 1e-9, p.lonDeg - 1e-9, p.latDeg, p.lonDeg);
    }
    check(-90, -180, 90, 180);
    check(-kInf, -kInf, kInf, kInf);
    check(-1e300, -1e300, 1e300, 1e300);
    CHECK(hits > 10000);  // the boxes above are not all empty
}

TEST_CASE("obstacles: a point on a cell corner is in exactly one of the four boxes around it") {
    const TempDir tmp;
    for (const Point p : {Point{45.25, -122.5}, Point{-33.75, 151.25}, Point{0, 0}}) {
        CAPTURE(p.latDeg);
        ObstacleDb db;
        REQUIRE(db.load(tmp.write(std::string(kHeader) + row(p.latDeg, p.lonDeg, 200))));
        const double d = ObstacleDb::kCellDeg;
        size_t found = 0;
        for (const double south : {p.latDeg - d, p.latDeg})
            for (const double west : {p.lonDeg - d, p.lonDeg})
                found += query(db, south, west, south + d, west + d).size();
        CHECK(found == 1);
        CHECK(query(db, p.latDeg, p.lonDeg, p.latDeg + d, p.lonDeg + d).size() == 1);
    }
}

TEST_CASE("obstacles: NaN, inverted and far-off boxes give nothing") {
    ObstacleDb db;
    REQUIRE(db.load(fixturePath()));
    std::vector<const Obstacle*> out = all(db);
    REQUIRE(out.size() == 8);
    const double boxes[][4] = {{kNan, -123, 46, -121}, {45, kNan, 46, -121},
                               {45, -123, kNan, -121}, {45, -123, 46, kNan},
                               {46, -123, 45, -121},   {45, -121, 46, -123},
                               {45, -123, 45, -121},   {kInf, -123, kInf, -121},
                               {45, kInf, 46, -kInf},  {1e300, 1e300, 2e300, 2e300}};
    for (const auto& b : boxes) {
        out = all(db);
        db.inBox(b[0], b[1], b[2], b[3], out);
        CHECK(out.empty());
    }
}

TEST_CASE("obstacles: inBox does not allocate with a warm vector") {
    const TempDir tmp;
    const std::vector<Point> pts = randomPoints(2000);
    std::vector<int> order(pts.size());
    for (size_t i = 0; i < order.size(); ++i) order[i] = static_cast<int>(i);
    ObstacleDb db;
    REQUIRE(db.load(tmp.write(csvOf(pts, order))));
    std::vector<const Obstacle*> out;
    db.inBox(-90, -180, 90, 180, out);
    REQUIRE(out.size() == pts.size());

    size_t hits = 0;
    const std::size_t allocations = fsim::test::allocationCount();
    for (int i = 0; i < 100; ++i) {
        const double s = -2 + 0.04 * i;
        db.inBox(s, s, s + 0.25, s + 0.25, out);
        hits += out.size();
        db.inBox(-90, -180, 90, 180, out);
        hits += out.size();
    }
    CHECK(fsim::test::allocationCount() == allocations);
    CHECK(hits > 100 * pts.size());
}

TEST_CASE("obstacles: 5,000 rows load in under 20 ms") {
    const TempDir tmp;
    const std::vector<Point> pts = randomPoints(5000);
    std::vector<int> order(pts.size());
    for (size_t i = 0; i < order.size(); ++i) order[i] = static_cast<int>(i);
    const std::string path = tmp.write(csvOf(pts, order));
    double bestMs = 1e9;
    for (int run = 0; run < 5; ++run) {  // the best run: a busy CI machine does not count
        ObstacleDb db;
        REQUIRE(db.load(path));
        REQUIRE(db.size() == 5000);
        bestMs = std::min(bestMs, db.stats().loadMs);
    }
    MESSAGE("5,000 obstacles load in " << bestMs << " ms");
    CHECK(bestMs < 20.0);
}

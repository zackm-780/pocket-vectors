// W9b: landmark shapes, meshes, lights, the runway filter and collisions (world/LandmarkMesh.h),
// on synthetic obstacles.
#include <doctest/doctest.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "SimFixture.h"
#include "core/FlatTerrain.h"
#include "core/SyntheticNavDb.h"
#include "nav/NavDb.h"
#include "traffic/allocCounter.h"
#include "world/AirportGeometry.h"
#include "world/LandmarkMesh.h"
#include "world/terrain/TerrainService.h"

using namespace fsim;
using namespace fsim::world;
namespace fs = std::filesystem;

namespace {

using Kind = ObstacleKind;
using Light = ObstacleLighting;

constexpr Kind kKinds[] = {Kind::Tower, Kind::Building, Kind::Turbine, Kind::Pylon,
                           Kind::Stack, Kind::Tank,     Kind::Bridge,  Kind::Other};
constexpr double kLat = 45.6, kLon = -122.6;
constexpr double kMPerDegLat = kEarthRadiusM * kRadPerDeg;

double mPerDegLon(double latDeg) {
    return kMPerDegLat * std::cos(degToRad(latDeg));
}
double eastOf(double lonDeg, double eastM) {
    return lonDeg + eastM / mPerDegLon(kLat);
}
double northOf(double latDeg, double northM) {
    return latDeg + northM / kMPerDegLat;
}

Obstacle make(Kind kind, double heightM, double latDeg = kLat, double lonDeg = kLon,
              int quantity = 1, Light lighting = Light::Red) {
    Obstacle o;
    o.latDeg = latDeg;
    o.lonDeg = lonDeg;
    o.heightAglFt = static_cast<float>(mToFt(heightM));
    o.topMslFt = o.heightAglFt;
    o.kind = kind;
    o.quantity = quantity;
    o.lighting = lighting;
    return o;
}

std::vector<const Obstacle*> pointers(const std::vector<Obstacle>& v) {
    std::vector<const Obstacle*> out;
    for (const Obstacle& o : v) out.push_back(&o);
    return out;
}

// Elevation rising to the north, to see that each landmark stands on its own ground.
class SlopeTerrain : public TerrainQuery {
public:
    float elevationM(double latDeg, double) const override {
        return static_cast<float>(100 + (latDeg - 45.5) * 1000);
    }
    LandClass landClass(double, double) const override { return LandClass::Grass; }
    void addFlattenArea(const FlattenArea&) override {}
    void clearFlattenAreas() override {}
    void prefetch(double, double, float) override {}
    bool isDetailReady(double, double) const override { return true; }
};

struct TempDir {
    fs::path dir = fs::temp_directory_path() / ("fsim_landmarks_" + std::to_string(::getpid()));
    TempDir() { fs::create_directories(dir); }
    ~TempDir() { fs::remove_all(dir); }
    // A db holding these, through a CSV file as the game loads it.
    void load(ObstacleDb& db, const std::vector<Obstacle>& list) const {
        static const char* const kindName[] = {"tower", "building", "turbine", "pylon",
                                               "stack", "tank",     "bridge",  "other"};
        static const char* const lightName[] = {"none", "red", "white", "dual", "unknown"};
        const std::string path = (dir / "obstacles.csv").string();
        {
            std::ofstream out(path, std::ios::binary);
            out << "lat_deg,lon_deg,agl_ft,amsl_ft,kind,lighting,quantity\n";
            char row[200];
            for (const Obstacle& o : list) {
                std::snprintf(row, sizeof row, "%.17g,%.17g,%.9g,%.9g,%s,%s,%d\n", o.latDeg,
                              o.lonDeg, static_cast<double>(o.heightAglFt),
                              static_cast<double>(o.topMslFt), kindName[static_cast<int>(o.kind)],
                              lightName[static_cast<int>(o.lighting)], o.quantity);
                out << row;
            }
        }
        REQUIRE(db.load(path));
        REQUIRE(db.size() == list.size());
    }
};

int partTriangles(const LandmarkPart& p) {
    if (p.kind == LandmarkPart::Kind::Prism) return 3 * p.sides - 2;
    // Three sides, the end at b unless it is a point, the end at a unless it is in the ground.
    const bool grounded = p.aM[2] <= 1e-3f && p.bM[2] > p.aM[2];
    return (p.bRadiusM > 0 ? 7 : 3) + (grounded ? 0 : 1);
}

int shapeTriangles(const LandmarkShape& s) {
    int n = 0;
    for (int i = 0; i < s.partCount; ++i) n += partTriangles(s.parts[static_cast<size_t>(i)]);
    return n;
}

// A vertex in metres east, north and up from the obstacle's place on the ground.
Vec3d local(const LandmarkCell& cell, const LandmarkVertex& v, double latDeg, double lonDeg,
            double groundM) {
    const Ecef o = geodeticToEcef({latDeg, lonDeg, groundM});
    const Vec3d d{cell.anchor.x + v.posM[0] - o.x, cell.anchor.y + v.posM[1] - o.y,
                  cell.anchor.z + v.posM[2] - o.z};
    const Vec3d ned = transpose(nedToEcef(latDeg, lonDeg)) * d;
    return {ned.y, ned.x, -ned.z};
}

Vec3d minus(const Vec3d& a, const Vec3d& b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
double dotOf(const Vec3d& a, const Vec3d& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
Vec3d crossOf(const Vec3d& a, const Vec3d& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

// The parts of one landmark's mesh: each a closed solid (but for its buried bottom), wound
// counterclockwise from outside, its normals pointing out.
void checkSolids(const LandmarkCell& cell, const LandmarkShape& shape) {
    REQUIRE(cell.meshes.size() == 1);
    const LandmarkMesh& m = cell.meshes[0];
    REQUIRE(m.triangles() == shapeTriangles(shape));
    constexpr int kRim = -160;  // -5 m in offset units
    size_t first = 0;
    for (int part = 0; part < shape.partCount; ++part) {
        CAPTURE(part);
        const size_t count =
            static_cast<size_t>(partTriangles(shape.parts[static_cast<size_t>(part)])) * 3;
        std::map<std::array<float, 3>, int> ids;  // welded by position
        std::vector<bool> rim;
        std::map<std::pair<int, int>, int> edges;
        Vec3d centre{};
        double n = 0;
        for (size_t i = first; i < first + count; ++i) {
            const LandmarkVertex& v = m.verts[m.indices[i]];
            const std::array<float, 3> key{v.posM[0], v.posM[1], v.posM[2]};
            if (ids.emplace(key, static_cast<int>(ids.size())).second) {
                rim.push_back(v.offset[3] == kRim);
                centre = {centre.x + v.posM[0], centre.y + v.posM[1], centre.z + v.posM[2]};
                ++n;
            }
        }
        centre = {centre.x / n, centre.y / n, centre.z / n};
        for (size_t i = first; i < first + count; i += 3) {
            int id[3];
            Vec3d p[3];
            for (size_t k = 0; k < 3; ++k) {
                const LandmarkVertex& v = m.verts[m.indices[i + k]];
                id[k] = ids.at({v.posM[0], v.posM[1], v.posM[2]});
                p[k] = {v.posM[0], v.posM[1], v.posM[2]};
            }
            for (size_t k = 0; k < 3; ++k) ++edges[{id[k], id[(k + 1) % 3]}];
            const bool buried = rim[static_cast<size_t>(id[0])] &&
                                rim[static_cast<size_t>(id[1])] && rim[static_cast<size_t>(id[2])];
            CHECK_FALSE(buried);
            const Vec3d geo = crossOf(minus(p[1], p[0]), minus(p[2], p[0]));
            const double len = std::sqrt(dotOf(geo, geo));
            REQUIRE(len > 0);
            const Vec3d mid{(p[0].x + p[1].x + p[2].x) / 3, (p[0].y + p[1].y + p[2].y) / 3,
                            (p[0].z + p[1].z + p[2].z) / 3};
            CHECK(dotOf(geo, minus(mid, centre)) > 0);  // wound outward
            const std::int8_t* nb = m.verts[m.indices[i]].normal;
            const Vec3d normal{nb[0] / 127.0, nb[1] / 127.0, nb[2] / 127.0};
            CHECK(dotOf(geo, normal) / len > 0.98);  // and the normal agrees
        }
        for (const auto& e : edges) {
            const int a = e.first.first, b = e.first.second;
            CHECK(e.second == 1);
            const auto back = edges.find({b, a});
            if (rim[static_cast<size_t>(a)] && rim[static_cast<size_t>(b)])
                CHECK(back == edges.end());
            else
                CHECK(back != edges.end());
        }
        first += count;
    }
    CHECK(first == m.indices.size());
}

bool sameBytes(const LandmarkCell& a, const LandmarkCell& b) {
    if (a.meshes.size() != b.meshes.size() || a.lights.size() != b.lights.size()) return false;
    for (size_t i = 0; i < a.meshes.size(); ++i) {
        const LandmarkMesh &x = a.meshes[i], &y = b.meshes[i];
        if (x.verts.size() != y.verts.size() || x.indices != y.indices) return false;
        if (std::memcmp(x.verts.data(), y.verts.data(), x.verts.size() * sizeof(LandmarkVertex)))
            return false;
    }
    for (size_t i = 0; i < a.lights.size(); ++i)
        if (a.lights[i].posM != b.lights[i].posM || a.lights[i].phase != b.lights[i].phase)
            return false;
    return std::memcmp(&a.anchor, &b.anchor, sizeof a.anchor) == 0;
}

// A wind farm: a grid inside one cell.
std::vector<Obstacle> turbines(int count) {
    std::vector<Obstacle> out;
    for (int i = 0; i < count; ++i)
        out.push_back(
            make(Kind::Turbine, 120, 45.51 + 0.004 * (i / 30), -122.74 + 0.007 * (i % 30)));
    return out;
}

double edgeM(const LandmarkPart& p, int i) {
    const auto a = static_cast<size_t>(i), b = static_cast<size_t>((i + 1) % p.sides);
    return std::hypot(p.eastM[b] - p.eastM[a], p.northM[b] - p.northM[a]);
}

traffic::TrafficPose poseAt(double eastM, double northM, double altM, double headingDeg = 0) {
    traffic::TrafficPose p;
    p.latDeg = northOf(kLat, northM);
    p.lonDeg = eastOf(kLon, eastM);
    p.altMslFt = mToFt(altM);
    p.headingTrueRad = static_cast<float>(degToRad(headingDeg));
    return p;
}

// About a Cessna 172: fuselage ends 3.36 m fore and aft, wing tips 4.95 m out.
constexpr traffic::AircraftShape kSmallPlane{8.3f, 11.0f, 0.0f};

bool hitAlong(const Obstacle& o, const traffic::TrafficPose& a, const traffic::TrafficPose& b) {
    return landmarkHit(o, landmarkShape(o), 0, a, b, kSmallPlane);
}

}  // namespace

TEST_CASE("landmarks: every kind is closed, wound outward and stands on the ground") {
    FlatTerrain sea(0), hill(500);
    for (const Kind kind : kKinds) {
        for (const double heightM : {61.0, 150.0, 320.0}) {
            for (const TerrainQuery* terrain : {static_cast<const TerrainQuery*>(&sea),
                                                static_cast<const TerrainQuery*>(&hill)}) {
                CAPTURE(static_cast<int>(kind));
                CAPTURE(heightM);
                const Obstacle o = make(kind, heightM, 45.62, -122.71);
                const LandmarkShape shape = landmarkShape(o);
                LandmarkCell cell;
                buildLandmarkCell({&o}, kAllLandmarks, *terrain, cell);
                checkSolids(cell, shape);
                REQUIRE(cell.grounds.size() == 1);
                const float groundM = cell.grounds[0].elevM;
                CHECK(groundM == terrain->elevationM(o.latDeg, o.lonDeg));
                const double h = ftToM(o.heightAglFt);
                double top = -1e9, bottom = 1e9;
                for (const LandmarkVertex& v : cell.meshes[0].verts) {
                    const double up = local(cell, v, o.latDeg, o.lonDeg, groundM).z;
                    top = std::max(top, up);
                    bottom = std::min(bottom, up);
                    CHECK(v.offset[3] == doctest::Approx(up * kLandmarkOffsetPerM).epsilon(0.001));
                    CHECK(v.heightM == shape.heightM);
                }
                CHECK(bottom == doctest::Approx(-kLandmarkSinkM).epsilon(0.002));
                if (kind == Kind::Turbine) {
                    CHECK(top <= h + 0.01);
                    CHECK(top >= 0.8 * h);
                } else {
                    CHECK(top == doctest::Approx(h).epsilon(0.0002));
                }
                CHECK(shape.topLightM <= h + 2.001);
                CHECK(cell.meshes[0].maxHeightM == shape.heightM);
            }
        }
    }
}

TEST_CASE("landmarks: each landmark stands on the ground under it") {
    const std::vector<Obstacle> list{make(Kind::Stack, 80, 45.52, -122.7),
                                     make(Kind::Stack, 80, 45.7, -122.7)};
    const SlopeTerrain slope;
    LandmarkCell cell;
    buildLandmarkCell(pointers(list), kAllLandmarks, slope, cell);
    REQUIRE(cell.grounds.size() == 2);
    CHECK(cell.grounds[0].elevM == doctest::Approx(120).epsilon(0.001));
    CHECK(cell.grounds[1].elevM == doctest::Approx(300).epsilon(0.001));
}

TEST_CASE("landmarks: a turbine's blades end in a point on the rotor circle") {
    const Obstacle o = make(Kind::Turbine, 120);
    const LandmarkShape s = landmarkShape(o);
    REQUIRE(s.partCount == 4);
    const double h = ftToM(o.heightAglFt);
    for (int i = 1; i < 4; ++i) {
        const LandmarkPart& blade = s.parts[static_cast<size_t>(i)];
        CHECK(blade.bRadiusM == 0);
        CHECK(partTriangles(blade) == 4);
        CHECK(std::hypot(blade.bM[0] - blade.aM[0], blade.bM[1] - blade.aM[1],
                         blade.bM[2] - blade.aM[2]) == doctest::Approx(0.38 * h));
        CHECK(blade.bM[2] <= s.heightM);
    }
    CHECK(shapeTriangles(s) == 19);

    // Only the blades' vertices are marked as ending in a point.
    const FlatTerrain ground(0);
    LandmarkCell cell;
    buildLandmarkCell({&o}, kAllLandmarks, ground, cell);
    int marked = 0;
    for (const LandmarkVertex& v : cell.meshes[0].verts) {
        CHECK((v.normal[3] == 0 || v.normal[3] == 127));
        marked += v.normal[3] == 127 ? 1 : 0;
    }
    CHECK(marked == 3 * 12);
}

TEST_CASE("landmarks: buildings are 20 to 45 m wide and quantity makes small groups") {
    for (int i = 0; i < 200; ++i) {
        const LandmarkShape s =
            landmarkShape(make(Kind::Building, 20 + 2.0 * i, northOf(kLat, 17.0 * i), kLon));
        REQUIRE(s.partCount == 1);
        REQUIRE(s.parts[0].sides == 4);
        for (int k = 0; k < 4; ++k) {
            CHECK(edgeM(s.parts[0], k) >= 20 - 0.01);
            CHECK(edgeM(s.parts[0], k) <= 45 + 0.01);
        }
        CHECK(s.parts[0].nightGlow >= 0.35f);
        CHECK(s.parts[0].nightGlow <= 1.0f);
    }
    const auto parts = [](Kind k, int quantity) {
        return landmarkShape(make(k, 150, kLat, kLon, quantity)).partCount;
    };
    for (const Kind k : {Kind::Building, Kind::Tower, Kind::Stack, Kind::Tank}) {
        CHECK(parts(k, 1) == 1);
        CHECK(parts(k, 2) == 2);
        CHECK(parts(k, 3) == 3);
        CHECK(parts(k, 9) == 4);
    }
    CHECK(parts(Kind::Pylon, 1) == 5);
    CHECK(parts(Kind::Pylon, 9) == 10);
    CHECK(parts(Kind::Turbine, 9) == 4);
    CHECK(parts(Kind::Bridge, 9) == 3);
    CHECK(parts(Kind::Other, 9) == 1);

    // The members of a group don't overlap, and the first has the full height, at the place.
    for (int i = 0; i < 100; ++i) {
        const LandmarkShape s =
            landmarkShape(make(Kind::Building, 120, northOf(kLat, 31.0 * i), kLon, 9));
        std::array<std::array<double, 3>, 4> disc{};  // centre and outer radius
        for (size_t p = 0; p < 4; ++p) {
            const LandmarkPart& q = s.parts[p];
            for (size_t k = 0; k < 4; ++k) {
                disc[p][0] += q.eastM[k] / 4.0;
                disc[p][1] += q.northM[k] / 4.0;
            }
            disc[p][2] = std::hypot(q.eastM[0] - disc[p][0], q.northM[0] - disc[p][1]);
            for (size_t k = 0; k < 4; ++k)
                CHECK(std::hypot(q.eastM[k], q.northM[k]) <= s.reachM + 0.01);
            if (p == 0) continue;
            CHECK(q.topM >= 0.7f * s.heightM - 0.01f);
            CHECK(q.topM <= 0.95f * s.heightM + 0.01f);
            for (size_t r = 0; r < p; ++r)
                CHECK(std::hypot(disc[p][0] - disc[r][0], disc[p][1] - disc[r][1]) >
                      disc[p][2] + disc[r][2]);
        }
        CHECK(s.parts[0].topM == s.heightM);
        CHECK(std::hypot(disc[0][0], disc[0][1]) < 0.01);
    }
}

TEST_CASE("landmarks: the same obstacle gives the same mesh, another position another") {
    std::vector<Obstacle> list;
    for (int i = 0; i < 8; ++i)
        list.push_back(make(kKinds[i], 130, northOf(kLat, 200.0 * i), kLon, 3, Light::Dual));
    const FlatTerrain ground(30);
    LandmarkCell a, b;
    buildLandmarkCell(pointers(list), kAllLandmarks, ground, a);
    // Into a used cell, after something else.
    const std::vector<Obstacle> other = turbines(20);
    buildLandmarkCell(pointers(other), kAllLandmarks, ground, b);
    buildLandmarkCell(pointers(list), kAllLandmarks, ground, b);
    CHECK(sameBytes(a, b));

    for (const Kind kind : {Kind::Building, Kind::Turbine, Kind::Pylon}) {
        const LandmarkShape x = landmarkShape(make(kind, 130, kLat, kLon));
        const LandmarkShape y = landmarkShape(make(kind, 130, kLat + 2e-6, kLon));
        const bool prism = x.parts[0].kind == LandmarkPart::Kind::Prism;
        if (prism)
            CHECK(x.parts[0].eastM != y.parts[0].eastM);
        else
            CHECK((x.parts[1].bM != y.parts[1].bM || x.parts[0].aM != y.parts[0].aM));
        // Closer than the 1e-6 degrees of the hash: the same.
        const LandmarkShape z = landmarkShape(make(kind, 130, kLat + 2e-7, kLon));
        CHECK(x.parts[0].eastM == z.parts[0].eastM);
        CHECK(x.parts[1].bM == z.parts[1].bM);
    }
}

TEST_CASE("landmarks: meshes split at 6,000 triangles and hold every landmark") {
    const std::vector<Obstacle> list = turbines(450);
    const FlatTerrain ground(0);
    LandmarkCell cell;
    buildLandmarkCell(pointers(list), kAllLandmarks, ground, cell);
    int expected = 0;
    for (const Obstacle& o : list) expected += shapeTriangles(landmarkShape(o));
    CHECK(cell.meshes.size() > 1);
    CHECK(cell.triangles() == expected);
    CHECK(cell.grounds.size() == list.size());
    for (const LandmarkMesh& m : cell.meshes) {
        CHECK(m.triangles() <= kMaxLandmarkTriangles);
        CHECK(m.verts.size() <= 65536);
        for (const std::uint16_t i : m.indices) REQUIRE(i < m.verts.size());
    }
    // Only the last one has room to spare for another turbine.
    for (size_t i = 0; i + 1 < cell.meshes.size(); ++i)
        CHECK(cell.meshes[i].triangles() > kMaxLandmarkTriangles - 40);

    LandmarkCell none;
    buildLandmarkCell({}, kAllLandmarks, ground, cell);
    CHECK(sameBytes(cell, none));
    CHECK(cell.grounds.empty());
}

TEST_CASE("landmarks: every vertex is inside its mesh's sphere and the shape's reach") {
    std::vector<Obstacle> list;
    for (int i = 0; i < 40; ++i)
        list.push_back(make(kKinds[i % 8], 70 + 9.0 * i, northOf(45.55, 250.0 * i),
                            eastOf(-122.7, 60.0 * (i % 5)), 1 + i % 6));
    const FlatTerrain ground(120);
    LandmarkCell cell;
    buildLandmarkCell(pointers(list), kAllLandmarks, ground, cell);
    for (const LandmarkMesh& m : cell.meshes) {
        CHECK(m.radiusM > 0);
        for (const LandmarkVertex& v : m.verts)
            CHECK(std::hypot(v.posM[0] - m.centerM[0], v.posM[1] - m.centerM[1],
                             v.posM[2] - m.centerM[2]) <= m.radiusM);
    }
    for (const Obstacle& o : list) {
        LandmarkCell one;
        buildLandmarkCell({&o}, kAllLandmarks, ground, one);
        const LandmarkShape shape = landmarkShape(o);
        double farM = 0;
        for (const LandmarkVertex& v : one.meshes[0].verts) {
            const Vec3d p = local(one, v, o.latDeg, o.lonDeg, 120);
            farM = std::max(farM, std::hypot(p.x, p.y));
        }
        CHECK(farM <= shape.reachM + 0.01);
        CHECK(farM >= shape.reachM - 0.05);
    }
}

TEST_CASE("landmarks: graphics LOW shows only buildings and masts") {
    std::vector<Obstacle> list;
    for (int i = 0; i < 16; ++i)
        list.push_back(make(kKinds[i % 8], 100, northOf(kLat, 300.0 * i), kLon));
    const FlatTerrain ground(0);
    LandmarkCell cell;
    buildLandmarkCell(pointers(list), kBasicLandmarks, ground, cell);
    CHECK(cell.grounds.size() == 4);
    CHECK(cell.lights.size() == 4);
    int expected = 0;
    for (const Obstacle& o : list)
        if (o.kind == Kind::Building || o.kind == Kind::Tower)
            expected += shapeTriangles(landmarkShape(o));
    CHECK(cell.triangles() == expected);
}

TEST_CASE("landmarks: lights follow the lighting and the height") {
    const auto lights = [](Kind kind, double heightFt, Light lighting) {
        const Obstacle o = make(kind, ftToM(heightFt), kLat, kLon, 1, lighting);
        return landmarkLighting(o, landmarkShape(o));
    };
    const auto is = [](const LandmarkLight& l, LandmarkLightMode mode, bool byDay, bool byNight) {
        CHECK(l.mode == mode);
        CHECK(l.byDay == byDay);
        CHECK(l.byNight == byNight);
        CHECK(l.phase >= 0);
        CHECK(l.phase < 1);
    };
    using M = LandmarkLightMode;
    LandmarkLighting l = lights(Kind::Building, 199, Light::Red);
    REQUIRE(l.count == 1);
    is(l.lights[0], M::RedSteady, false, true);
    CHECK(l.upM[0] == doctest::Approx(ftToM(199) + 2).epsilon(0.001));
    l = lights(Kind::Building, 201, Light::Red);
    REQUIRE(l.count == 1);
    is(l.lights[0], M::RedBlink, false, true);
    l = lights(Kind::Building, 100, Light::White);
    REQUIRE(l.count == 1);
    is(l.lights[0], M::WhiteFlash, true, true);
    l = lights(Kind::Building, 500, Light::Dual);
    REQUIRE(l.count == 2);
    is(l.lights[0], M::WhiteFlash, true, false);
    is(l.lights[1], M::RedBlink, false, true);
    CHECK(l.upM[0] == l.upM[1]);
    l = lights(Kind::Building, 250, Light::Unknown);
    REQUIRE(l.count == 1);
    is(l.lights[0], M::RedBlink, false, true);
    CHECK(lights(Kind::Building, 150, Light::Unknown).count == 0);
    CHECK(lights(Kind::Tower, 900, Light::None).count == 0);

    for (const Kind kind : {Kind::Tower, Kind::Stack}) {
        CHECK(lights(kind, 340, Light::Red).count == 1);
        l = lights(kind, 400, Light::Red);
        REQUIRE(l.count == 2);
        is(l.lights[1], M::RedSteady, false, true);
        CHECK(l.upM[1] == doctest::Approx(ftToM(200)).epsilon(0.001));
        CHECK(lights(kind, 400, Light::Dual).count == 3);
        CHECK(lights(kind, 400, Light::Unknown).count == 2);
        CHECK(lights(kind, 400, Light::White).count == 1);
    }
    CHECK(lights(Kind::Turbine, 400, Light::Red).count == 1);
    l = lights(Kind::Turbine, 400, Light::Red);
    CHECK(l.upM[0] == doctest::Approx(0.65 * ftToM(400) + 2).epsilon(0.001));

    // In a cell: at the landmark's place, above the ground.
    const Obstacle o = make(Kind::Tower, 150, 45.62, -122.71);
    const FlatTerrain ground(200);
    LandmarkCell cell;
    buildLandmarkCell({&o}, kAllLandmarks, ground, cell);
    REQUIRE(cell.lights.size() == 2);
    LandmarkVertex at{};
    std::copy(cell.lights[0].posM.begin(), cell.lights[0].posM.end(), at.posM);
    const Vec3d p = local(cell, at, o.latDeg, o.lonDeg, 200);
    CHECK(std::hypot(p.x, p.y) < 0.01);
    CHECK(p.z == doctest::Approx(152).epsilon(0.001));
}

TEST_CASE("landmarks: none within 60 m of a runway or taxiway, or high on an approach") {
    constexpr double kThrElevFt = 100;
    const auto runway = [&](double fromEastM, double toEastM) {
        Runway r;
        r.thrLatDeg = r.startLatDeg = r.endLatDeg = kLat;
        r.thrLonDeg = r.startLonDeg = eastOf(kLon, fromEastM);
        r.endLonDeg = eastOf(kLon, toEastM);
        r.thrElevFt = r.endElevFt = static_cast<float>(kThrElevFt);
        r.widthFt = 150;
        return r;
    };
    Airport airport;
    airport.runways.push_back(runway(0, 2000));  // lands to the east
    Taxiway t;
    t.widthM = 23;
    t.points = {{northOf(kLat, -500), kLon},
                {northOf(kLat, -500), eastOf(kLon, 600)},
                {northOf(kLat, -700), eastOf(kLon, 900)}};
    airport.taxiways.push_back(t);

    const auto clear = [&](double eastM, double northM, double topFt) {
        Obstacle o = make(Kind::Tower, 100, northOf(kLat, northM), eastOf(kLon, eastM));
        o.topMslFt = static_cast<float>(topFt);
        return clearOfRunways(o, landmarkShape(o), airport);
    };
    const double reach = landmarkShape(make(Kind::Tower, 100)).reachM;
    const double half = 0.5 * ftToM(150);
    // Beside the runway, either side.
    for (const double side : {1.0, -1.0}) {
        CHECK_FALSE(clear(1000, side * (half + 60 + reach - 0.5), 400));
        CHECK(clear(1000, side * (half + 60 + reach + 0.5), 400));
    }
    CHECK_FALSE(clear(1000, 0, 100));
    CHECK_FALSE(clear(2000 + half + 60 + reach - 0.5, 0, 101));  // past the far end
    // Beside the taxiway, both legs of it.
    CHECK_FALSE(clear(300, -500 - (11.5 + 60 + reach - 0.5), 400));
    CHECK(clear(300, -500 - (11.5 + 60 + reach + 0.5), 400));
    CHECK_FALSE(clear(750, -600, 400));
    // Before the threshold: under or over the 2 degree slope.
    const double limitFt = kThrElevFt + mToFt((1000 - reach) * std::tan(degToRad(2.0)));
    CHECK(clear(-1000, 0, limitFt - 1));
    CHECK_FALSE(clear(-1000, 0, limitFt + 1));
    CHECK_FALSE(clear(-1000, 150 + reach - 0.5, limitFt + 1));
    CHECK(clear(-1000, 150 + reach + 0.5, limitFt + 1));
    CHECK_FALSE(clear(-1000, -(150 + reach - 0.5), limitFt + 1));
    // Only the last two miles.
    CHECK_FALSE(clear(-(nmToM(2) + reach - 1), 0, 900));
    CHECK(clear(-(nmToM(2) + reach + 1), 0, 900));
    CHECK(clear(-20000, 0, 9000));
    // The other landing direction, once it is there.
    CHECK(clear(3000, 0, 900));
    airport.runways.push_back(runway(2000, 0));
    CHECK_FALSE(clear(3000, 0, 900));
    CHECK(clear(3000, 0, limitFt - 1));
    CHECK_FALSE(clear(-1000, 0, limitFt + 1));

    // With an ILS glideslope (3 degrees): also above 2.3 degrees in the last 10 NM.
    airport.runways = {runway(0, 2000)};
    Ils ils;
    airport.runways[0].ils = ils;
    const auto lineFt = [&](double alongM, double deg) {
        return kThrElevFt + mToFt((alongM - reach) * std::tan(degToRad(deg)));
    };
    for (const double alongM : {nmToM(4), nmToM(9.9)}) {
        CAPTURE(alongM);
        CHECK(clear(-alongM, 0, lineFt(alongM, 2.3) - 1));
        CHECK_FALSE(clear(-alongM, 0, lineFt(alongM, 2.3) + 1));
    }
    const double highFt = lineFt(nmToM(4), 2.3) + 1;
    CHECK_FALSE(clear(-nmToM(4), 150 + reach - 0.5, highFt));
    CHECK(clear(-nmToM(4), 150 + reach + 0.5, highFt));
    CHECK_FALSE(clear(-(nmToM(10) + reach - 1), 0, 9000));
    CHECK(clear(-(nmToM(10) + reach + 1), 0, 9000));
    // Close in, the 2 degree rule is the stricter one.
    CHECK_FALSE(clear(-1000, 0, limitFt + 1));
    CHECK(clear(-1000, 0, limitFt - 1));
    // Under a shallow glideslope it is not.
    airport.runways[0].ils->gsAngleDeg = 2.5f;
    CHECK_FALSE(clear(-1000, 0, lineFt(1000, 1.8) + 1));
    CHECK(clear(-1000, 0, lineFt(1000, 1.8) - 1));
    // No angle given: 3 degrees.
    airport.runways[0].ils->gsAngleDeg = 0;
    CHECK(clear(-nmToM(4), 0, lineFt(nmToM(4), 2.3) - 1));
    CHECK_FALSE(clear(-nmToM(4), 0, highFt));
    // A localizer alone keeps the 2 NM rule.
    airport.runways[0].ils->hasGs = false;
    CHECK(clear(-nmToM(4), 0, 9000));
    CHECK_FALSE(clear(-1000, 0, limitFt + 1));
}

TEST_CASE("landmarks: removeNearRunways takes out those near XTST's runway, keeps the rest") {
    const SyntheticNavDb nav;
    const Runway& r27 = *findRunway(*nav.findAirport("XTST"), "27");
    const auto eastOfThr = [&](double eastM, double northM, double topAboveFieldFt) {
        Obstacle o = make(Kind::Tower, 100, r27.thrLatDeg + northM / kMPerDegLat,
                          r27.thrLonDeg + eastM / mPerDegLon(r27.thrLatDeg));
        o.topMslFt = static_cast<float>(SyntheticNavDb::kElevFt + topAboveFieldFt);
        return o;
    };
    REQUIRE(r27.ils);  // XTST's made-up ILS: the last 10 NM count
    REQUIRE(r27.ils->hasGs);
    const std::vector<Obstacle> list{
        eastOfThr(-500, 0, 400),     // on the runway
        eastOfThr(1852, 30, 400),    // high on the 27 final
        eastOfThr(1852, -30, 100),   // low on it
        eastOfThr(-500, 1000, 400),  // a kilometre to the side
        eastOfThr(11112, 0, 2000),   // 6 NM out, above 2.3 degrees
        eastOfThr(11112, 0, 1200),   // and under it
        eastOfThr(18300, 0, 3000),   // 9.9 NM out, 20 km from the airport
        eastOfThr(19500, 0, 5000),   // 10.5 NM out
    };
    const TempDir tmp;
    ObstacleDb db;
    tmp.load(db, list);
    CHECK(removeNearRunways(db, nav) == 4);
    CHECK(db.size() == 4);
    std::vector<const Obstacle*> found;
    db.inBox(-90, -180, 90, 180, found);
    REQUIRE(found.size() == 4);
    for (const size_t keep : {2u, 3u, 5u, 7u}) {
        const Obstacle& o = list[keep];
        db.inBox(o.latDeg - 1e-6, o.lonDeg - 1e-6, o.latDeg + 1e-6, o.lonDeg + 1e-6, found);
        CHECK(found.size() == 1);
    }
    CHECK(removeNearRunways(db, nav) == 0);
    ObstacleDb empty;
    CHECK(removeNearRunways(empty, nav) == 0);
}

TEST_CASE("landmarks: ObstacleDb remove takes out what it is given and reindexes") {
    std::vector<Obstacle> list;
    for (int i = 0; i < 40; ++i)
        list.push_back(make(Kind::Tower, 70 + i, 45 + 0.1 * i, -122 - 0.1 * (i % 3)));
    const TempDir tmp;
    ObstacleDb db;
    tmp.load(db, list);
    const std::size_t cells = db.stats().cells;
    std::vector<const Obstacle*> found, gone;
    db.inBox(45.95, -180, 90, 180, found);
    gone = found;
    gone.push_back(found.front());  // named twice, gone once
    gone.push_back(&list[0]);       // not the db's
    CHECK(db.remove(gone) == found.size());
    CHECK(db.size() == 40 - found.size());
    CHECK(db.stats().cells < cells);
    db.inBox(-90, -180, 90, 180, found);
    CHECK(found.size() == db.size());
    for (const Obstacle* o : found) CHECK(o->latDeg < 45.95);
    db.inBox(45.95, -180, 90, 180, found);
    CHECK(found.empty());
    CHECK(db.remove({}) == 0);
    db.inBox(-90, -180, 90, 180, found);
    CHECK(db.remove(found) == found.size());
    CHECK(db.empty());
    CHECK(db.stats().cells == 0);
    db.inBox(-90, -180, 90, 180, found);
    CHECK(found.empty());
}

TEST_CASE("landmarks: the aircraft's capsules lie along the fuselage and the wing") {
    const auto c = traffic::aircraftCapsules(poseAt(0, 0, 0, 0), kSmallPlane);
    CHECK(c[0].bM.y == doctest::Approx(3.735 - c[0].radiusM));
    CHECK(c[0].aM.y == doctest::Approx(-(3.735 - c[0].radiusM)));
    CHECK(std::fabs(c[0].aM.x) < 1e-6);
    CHECK(c[1].bM.x == doctest::Approx(4.95 - c[1].radiusM));
    CHECK(c[1].aM.x == doctest::Approx(-(4.95 - c[1].radiusM)));
    CHECK(c[0].radiusM == doctest::Approx(0.9 * 0.05 * 8.3));
    CHECK(c[1].radiusM == doctest::Approx(0.015 * 11.0));
}

TEST_CASE("landmarks: a mast is hit by the nose or a wing tip and missed beside or above") {
    const Obstacle mast = make(Kind::Tower, 61);
    const auto at = [&](double eastM, double northM, double altM) {
        const traffic::TrafficPose p = poseAt(eastM, northM, altM);
        return hitAlong(mast, p, p);
    };
    // Nose 3.36 m ahead, 0.37 m round; the mast about 0.43 m.
    CHECK(at(0, -4.0, 30));
    CHECK_FALSE(at(0, -4.4, 30));
    // Past it on one side, the wing through it.
    CHECK(hitAlong(mast, poseAt(4.5, -20, 30), poseAt(4.5, 20, 30)));
    CHECK(hitAlong(mast, poseAt(-4.5, -20, 30), poseAt(-4.5, 20, 30)));
    // A metre clear of the wing tip.
    CHECK_FALSE(hitAlong(mast, poseAt(6.4, -20, 30), poseAt(6.4, 20, 30)));
    CHECK_FALSE(hitAlong(mast, poseAt(-6.4, -20, 30), poseAt(-6.4, 20, 30)));
    CHECK_FALSE(hitAlong(mast, poseAt(0, -20, 63), poseAt(0, 20, 63)));
    CHECK(hitAlong(mast, poseAt(0, -20, 61), poseAt(0, 20, 61)));
    // The ground the mast stands on counts.
    CHECK(landmarkHit(mast, landmarkShape(mast), 500, poseAt(0, -20, 530), poseAt(0, 20, 530),
                      kSmallPlane));
    CHECK_FALSE(landmarkHit(mast, landmarkShape(mast), 500, poseAt(0, -20, 563), poseAt(0, 20, 563),
                            kSmallPlane));
}

TEST_CASE("landmarks: nothing tunnels through a mast") {
    const Obstacle mast = make(Kind::Tower, 61);
    // One long step over it.
    CHECK(hitAlong(mast, poseAt(0, -50, 30), poseAt(0, 50, 30)));
    // Sideways on, 0.75 m thick, in steps of 250 m/s at 120 Hz.
    const double stepM = 250.0 / 120;
    for (int phase = 0; phase < 10; ++phase) {
        CAPTURE(phase);
        bool hit = false;
        for (double n = -20 + phase * stepM / 10; n < 20; n += stepM)
            hit = hit || hitAlong(mast, poseAt(0, n, 30, 90), poseAt(0, n + stepM, 30, 90));
        CHECK(hit);
    }
}

TEST_CASE("landmarks: a building's roof and corners are solid") {
    const Obstacle tall = make(Kind::Building, 120);
    const LandmarkShape s = landmarkShape(tall);
    const double h = s.parts[0].topM;
    CHECK(hitAlong(tall, poseAt(0, -60, h + 0.3), poseAt(0, 60, h + 0.3)));
    CHECK_FALSE(hitAlong(tall, poseAt(0, -60, h + 0.6), poseAt(0, 60, h + 0.6)));
    CHECK(hitAlong(tall, poseAt(0, 0, 10), poseAt(0, 0, 10)));  // wholly inside
    double cornerE = 0;
    for (size_t k = 0; k < 4; ++k) cornerE = std::max<double>(cornerE, s.parts[0].eastM[k]);
    CHECK(hitAlong(tall, poseAt(cornerE + 4.6, -60, 50), poseAt(cornerE + 4.6, 60, 50)));
    CHECK_FALSE(hitAlong(tall, poseAt(cornerE + 5.4, -60, 50), poseAt(cornerE + 5.4, 60, 50)));
}

TEST_CASE("landmarks: an aircraft that fits goes between a pylon's legs") {
    const Obstacle pylon = make(Kind::Pylon, 150);
    const LandmarkShape s = landmarkShape(pylon);
    // From the middle of one side of the frame to the middle of the other; the arm is across.
    const auto foot = [&](size_t i) {
        const LandmarkPart& leg = s.parts[i];  // where it meets the ground
        const float t = -leg.aM[2] / (leg.bM[2] - leg.aM[2]);
        return Vec3d{leg.aM[0] + t * (leg.bM[0] - leg.aM[0]),
                     leg.aM[1] + t * (leg.bM[1] - leg.aM[1]), 0};
    };
    Vec3d way{foot(2).x + foot(3).x - foot(0).x - foot(1).x,
              foot(2).y + foot(3).y - foot(0).y - foot(1).y, 0};
    const double len = std::hypot(way.x, way.y);
    way = {way.x / len, way.y / len, 0};
    const double headingDeg = radToDeg(std::atan2(way.x, way.y));
    const auto fly = [&](double asideM, double altM) {
        const double ax = way.y * asideM, ay = -way.x * asideM;
        return hitAlong(pylon, poseAt(ax - 60 * way.x, ay - 60 * way.y, altM, headingDeg),
                        poseAt(ax + 60 * way.x, ay + 60 * way.y, altM, headingDeg));
    };
    const double halfAt40 = 0.11 * 150 - (0.11 - 0.008) * 40;
    CHECK_FALSE(fly(0, 40));
    CHECK_FALSE(fly(halfAt40 - 6, 40));
    CHECK(fly(halfAt40 - 3, 40));
    CHECK(fly(-halfAt40, 40));
    CHECK(fly(0, 0.82 * 150));  // the cross arm
    CHECK_FALSE(fly(60, 40));
}

TEST_CASE("landmarks: SolidLandmarks finds what is near and flown into") {
    std::vector<Obstacle> list{make(Kind::Tower, 100)};
    for (int i = 0; i < 20; ++i)
        list.push_back(make(Kind::Tower, 100, northOf(kLat, 40.0 * (i + 1)), eastOf(kLon, 200)));
    const TempDir tmp;
    ObstacleDb db, empty;
    tmp.load(db, list);
    const FlatTerrain ground(0);
    SolidLandmarks solid;
    CHECK_FALSE(solid.active());
    CHECK(solid.update(poseAt(0, 0, 50), kSmallPlane, ground) == nullptr);
    solid.configure(&empty, kAllLandmarks);
    CHECK_FALSE(solid.active());
    CHECK(solid.update(poseAt(0, 0, 50), kSmallPlane, ground) == nullptr);

    solid.configure(&db, kAllLandmarks);
    CHECK(solid.active());
    // The first pose is only taken, even inside the mast.
    CHECK(solid.update(poseAt(0, 0, 50), kSmallPlane, ground) == nullptr);
    CHECK(solid.nearCount() == SolidLandmarks::kMaxNear);
    const Obstacle* hit = solid.update(poseAt(0, 0, 50), kSmallPlane, ground);
    REQUIRE(hit != nullptr);
    CHECK(hit->latDeg == kLat);
    solid.reset();
    CHECK(solid.nearCount() == 0);
    CHECK(solid.update(poseAt(0, 0, 50), kSmallPlane, ground) == nullptr);

    // From 400 m out, flying in: the list is made again on the way.
    const auto flyIn = [&](double altM) {
        solid.reset();
        for (double n = -400; n < 50; n += 0.5)
            if (const Obstacle* o = solid.update(poseAt(0, n, altM), kSmallPlane, ground)) return o;
        return static_cast<const Obstacle*>(nullptr);
    };
    REQUIRE(flyIn(50) != nullptr);
    CHECK(flyIn(50)->latDeg == kLat);
    CHECK(flyIn(103) == nullptr);
    CHECK(flyIn(500) == nullptr);

    // Among more than the list holds, the twelfth along the row is still hit.
    solid.reset();
    const Obstacle* last = nullptr;
    for (double n = -100; n < 500 && !last; n += 0.5)
        last = solid.update(poseAt(204.5, n, 50), kSmallPlane, ground);
    REQUIRE(last != nullptr);
    CHECK(last->latDeg == doctest::Approx(northOf(kLat, 40)));
    for (const int which : {5, 12, 20}) {
        solid.reset();
        const double north = 40.0 * which;
        CHECK(solid.update(poseAt(170, north, 50, 90), kSmallPlane, ground) == nullptr);
        const Obstacle* side = nullptr;
        for (double e = 170; e < 230 && !side; e += 0.5)
            side = solid.update(poseAt(e, north, 50, 90), kSmallPlane, ground);
        REQUIRE(side != nullptr);
        CHECK(side->latDeg == doctest::Approx(northOf(kLat, north)));
    }

    // Once warm, no allocation, through a refresh and a hit.
    solid.reset();
    CHECK(solid.update(poseAt(0, -900, 50), kSmallPlane, ground) == nullptr);
    const std::size_t before = fsim::test::allocationCount();
    bool any = false;
    for (double n = -900; n < 50; n += 2)
        any = solid.update(poseAt(0, n, 50), kSmallPlane, ground) != nullptr || any;
    CHECK(fsim::test::allocationCount() == before);
    CHECK(any);

    solid.configure(&db, landmarkBit(Kind::Building));
    CHECK(flyIn(50) == nullptr);
    CHECK(solid.nearCount() == 0);
    solid.configure(nullptr, kAllLandmarks);
    CHECK(flyIn(50) == nullptr);
}

TEST_CASE("sim: landmarks: flying into a mast ends the flight") {
    fsim::test::SimFixture f;
    REQUIRE_MESSAGE(f.initFile("c172_final_xtst.ini"), f.error);
    f.run(30);
    REQUIRE_FALSE(f.sim.aircraft().crashed);
    const AircraftState there = f.sim.aircraft();
    const double groundFt = SyntheticNavDb::kElevFt;
    Obstacle mast =
        make(Kind::Tower, ftToM(there.altMslFt - groundFt) + 30, there.latDeg, there.lonDeg);
    mast.topMslFt = static_cast<float>(groundFt + mast.heightAglFt);
    const TempDir tmp;
    ObstacleDb db;
    tmp.load(db, {mast});
    // On XTST's ILS final the runway filter would take it, so it is put in unfiltered.
    REQUIRE(removeNearRunways(db, f.nav) == 1);
    tmp.load(db, {mast});

    const auto fly = [&](const ObstacleDb* obstacles, LandmarkKinds kinds) {
        f.sim.setObstacles(obstacles, kinds);
        REQUIRE_MESSAGE(f.initFile("c172_final_xtst.ini"), f.error);
        f.run(40);
        return f.sim.aircraft();
    };
    const AircraftState hit = fly(&db, kAllLandmarks);
    CHECK(hit.crashed);
    CHECK(std::string(hit.crashReason) == "hit an obstacle");
    CHECK(hit.simTimeS > 28);
    CHECK(hit.simTimeS < 30.1);
    CHECK(greatCircleDistM(hit.latDeg, hit.lonDeg, mast.latDeg, mast.lonDeg) < 10);

    CHECK_FALSE(fly(nullptr, kAllLandmarks).crashed);
    CHECK_FALSE(fly(&db, landmarkBit(Kind::Building)).crashed);
    CHECK(fly(&db, kBasicLandmarks).crashed);
}

TEST_CASE("landmarks: a cell of 527 turbines builds quickly") {
    const std::vector<Obstacle> list = turbines(527);
    const std::vector<const Obstacle*> ptrs = pointers(list);
    const FlatTerrain ground(0);
    LandmarkCell cell;
    double bestMs = 1e9;
    for (int run = 0; run < 7; ++run) {  // the best run: a busy CI machine does not count
        const auto start = std::chrono::steady_clock::now();
        buildLandmarkCell(ptrs, kAllLandmarks, ground, cell);
        const std::chrono::duration<double, std::milli> took =
            std::chrono::steady_clock::now() - start;
        bestMs = std::min(bestMs, took.count());
    }
    MESSAGE("527 turbines: " << cell.triangles() << " triangles in " << cell.meshes.size()
                             << " meshes, " << bestMs << " ms");
    CHECK(bestMs < 20.0);
}

TEST_CASE("landmarks: real data: the fullest cell and downtown Portland are within limits") {
    const char* env = std::getenv("FSIM_REAL_DATA_DIR");
    if (!env || !*env) return;
    std::string error;
    CsvNavDatabase nav;
    REQUIRE_MESSAGE(nav.load(Paths::join(env, "nav"), error), error);
    ObstacleDb db;
    REQUIRE(db.load(Paths::join(Paths::join(env, "nav"), "obstacles.csv")));
    terrain::TerrainService svc(Paths::join(env, "terrain"));
    REQUIRE(svc.isOpen());

    const std::size_t all = db.size();
    const auto start = std::chrono::steady_clock::now();
    const std::size_t gone = removeNearRunways(db, nav);
    const std::chrono::duration<double, std::milli> filtered =
        std::chrono::steady_clock::now() - start;
    std::printf("[landmarks real] %zu obstacles, %zu near runways left out in %.1f ms\n", all, gone,
                filtered.count());

    std::vector<const Obstacle*> found;
    db.inBox(-90, -180, 90, 180, found);
    std::map<std::pair<int, int>, int> counts;
    for (const Obstacle* o : found)
        ++counts[{static_cast<int>(std::floor(o->latDeg / 0.25)),
                  static_cast<int>(std::floor(o->lonDeg / 0.25))}];
    std::pair<int, int> fullest{};
    int most = 0, allTriangles = 0;
    std::size_t allMeshes = 0;
    LandmarkCell cell;
    const auto build = [&](std::pair<int, int> key) {
        db.inBox(0.25 * key.first, 0.25 * key.second, 0.25 * (key.first + 1),
                 0.25 * (key.second + 1), found);
        double bestMs = 1e9;
        for (int run = 0; run < 7; ++run) {
            const auto t = std::chrono::steady_clock::now();
            buildLandmarkCell(found, kAllLandmarks, svc, cell);
            const std::chrono::duration<double, std::milli> took =
                std::chrono::steady_clock::now() - t;
            bestMs = std::min(bestMs, took.count());
        }
        for (const LandmarkMesh& m : cell.meshes) {
            CHECK(m.triangles() <= kMaxLandmarkTriangles);
            CHECK(m.verts.size() <= 65536);
            for (const std::uint16_t i : m.indices) REQUIRE(i < m.verts.size());
        }
        return bestMs;
    };
    for (const auto& c : counts) {
        build(c.first);
        allTriangles += cell.triangles();
        allMeshes += cell.meshes.size();
        if (c.second > most) {
            most = c.second;
            fullest = c.first;
        }
    }
    std::printf("[landmarks real] %zu cells, %zu meshes, %d triangles in all\n", counts.size(),
                allMeshes, allTriangles);

    const std::pair<int, int> portland{static_cast<int>(std::floor(45.5 / 0.25)),
                                       static_cast<int>(std::floor(-122.75 / 0.25))};
    for (const auto& [name, key] : {std::pair<const char*, std::pair<int, int>>{"fullest", fullest},
                                    {"downtown Portland", portland}}) {
        const double lat = 0.25 * (key.first + 0.5), lon = 0.25 * (key.second + 0.5);
        waitForSpawnDetail(svc, {{lat, lon}}, 15000.0f, 20.0,
                           [&](double la, double lo) { svc.update(la, lo); });
        const double ms = build(key);
        std::printf("[landmarks real] %s cell (%.3f, %.3f): %zu obstacles, %d triangles in %zu "
                    "meshes, %zu lights, %.3f ms\n",
                    name, lat, lon, found.size(), cell.triangles(), cell.meshes.size(),
                    cell.lights.size(), ms);
        CHECK(cell.triangles() > 0);
    }
}

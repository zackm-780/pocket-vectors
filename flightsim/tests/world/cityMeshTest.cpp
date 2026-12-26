// W9c: where the city blocks stand, how far they are shown, their clearance of airports and their
// mesh (world/CityMesh.h), on synthetic terrain and airports.
#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <functional>
#include <map>
#include <set>
#include <utility>
#include <vector>

#include "core/Units.h"
#include "world/CityMesh.h"
#include "world/SyntheticAirport.h"

using namespace fsim;
using namespace fsim::world;
using fsim::terrain::TileId;

namespace {

constexpr double kMPerDeg = kEarthRadiusM * kRadPerDeg;
constexpr double kLat = 45.59, kLon = -122.60;

class CityTerrain : public TerrainQuery {
public:
    std::function<LandClass(double, double)> cls = [](double, double) { return LandClass::Urban; };
    std::function<float(double, double)> elev = [](double, double) { return 0.0f; };
    float elevationM(double latDeg, double lonDeg) const override { return elev(latDeg, lonDeg); }
    LandClass landClass(double latDeg, double lonDeg) const override { return cls(latDeg, lonDeg); }
    void addFlattenArea(const FlattenArea&) override {}
    void clearFlattenAreas() override {}
    void prefetch(double, double, float) override {}
    bool isDetailReady(double, double) const override { return true; }
};

class CityNav : public NavDatabase {
public:
    std::vector<Airport> airports;
    mutable int queries = 0;
    const Airport* findAirport(std::string_view) const override { return nullptr; }
    std::vector<const Airport*> nearestAirports(double, double, int, float) const override {
        return {};
    }
    std::vector<const Airport*> searchAirports(std::string_view, int) const override { return {}; }
    std::vector<const Navaid*> findNavaids(std::string_view) const override { return {}; }
    std::vector<Waypoint> findFixes(std::string_view) const override { return {}; }
    std::vector<const Airport*> airportsInBox(double south, double west, double north,
                                              double east) const override {
        ++queries;
        std::vector<const Airport*> out;
        for (const Airport& a : airports) {
            const bool inLon = west > east ? a.lonDeg >= west || a.lonDeg <= east
                                           : a.lonDeg >= west && a.lonDeg <= east;
            if (a.latDeg >= south && a.latDeg <= north && inLon) out.push_back(&a);
        }
        return out;
    }
    float magVarDeg(double, double) const override { return 0; }
};

TileId cityTile(double latDeg = kLat, double lonDeg = kLon) {
    return terrain::tileAt(kCityTileLevel, latDeg, lonDeg);
}

std::vector<CityBox> place(const TileId& tile, const TerrainQuery& terrain,
                           const NavDatabase* nav = nullptr) {
    std::vector<CityBox> boxes;
    placeCityBoxes(tile, terrain, nav, CityDetail{}, boxes);
    return boxes;
}

bool sameBox(const CityBox& a, const CityBox& b) {
    return a.latDeg == b.latDeg && a.lonDeg == b.lonDeg && a.groundM == b.groundM &&
           a.halfEastM == b.halfEastM && a.halfNorthM == b.halfNorthM && a.heightM == b.heightM &&
           a.rgb == b.rgb && a.light == b.light && a.fadeOutM == b.fadeOutM;
}
bool sameBoxes(const std::vector<CityBox>& a, const std::vector<CityBox>& b) {
    return a.size() == b.size() && std::equal(a.begin(), a.end(), b.begin(), sameBox);
}

// Metres east and north, flat, around a point.
struct Around {
    double latDeg, lonDeg;
    Pt2 at(double lat, double lon) const {
        return {wrap180(lon - lonDeg) * kMPerDeg * std::cos(degToRad(latDeg)),
                (lat - latDeg) * kMPerDeg};
    }
};

// ---- convex shapes, for the checks that do not use CityClearance --------------------------------

using Poly = std::vector<Pt2>;

double pointToSegment(const Pt2& p, const Pt2& a, const Pt2& b) {
    const double de = b.eM - a.eM, dn = b.nM - a.nM, sq = de * de + dn * dn;
    const double t =
        sq > 0 ? std::clamp(((p.eM - a.eM) * de + (p.nM - a.nM) * dn) / sq, 0.0, 1.0) : 0.0;
    return std::hypot(p.eM - a.eM - t * de, p.nM - a.nM - t * dn);
}

double turn(const Pt2& a, const Pt2& b, const Pt2& c) {
    return (b.eM - a.eM) * (c.nM - a.nM) - (b.nM - a.nM) * (c.eM - a.eM);
}

// Between an outline or segment (2 points) and another; 0 when they meet or one holds the other.
double polyDistance(const Poly& a, const Poly& b) {
    double best = 1e30;
    for (int swap = 0; swap < 2; ++swap) {
        const Poly& p = swap ? b : a;
        const Poly& q = swap ? a : b;
        for (const Pt2& v : p) {
            if (q.size() > 2 && pointInRing(q, v)) return 0;
            for (size_t i = 0; i < q.size(); ++i)
                best = std::min(best, pointToSegment(v, q[i], q[(i + 1) % q.size()]));
        }
    }
    for (size_t i = 0; i < a.size(); ++i) {
        for (size_t j = 0; j < b.size(); ++j) {
            const Pt2 &p = a[i], &q = a[(i + 1) % a.size()], &r = b[j], &s = b[(j + 1) % b.size()];
            if (turn(p, q, r) * turn(p, q, s) < 0 && turn(r, s, p) * turn(r, s, q) < 0) return 0;
        }
    }
    return best;
}

// The part of a polygon where f <= 0, for f linear.
Poly clip(const Poly& in, const std::function<double(const Pt2&)>& f) {
    Poly out;
    for (size_t i = 0; i < in.size(); ++i) {
        const Pt2 p = in[i], q = in[(i + 1) % in.size()];
        const double fp = f(p), fq = f(q);
        if (fp <= 0) out.push_back(p);
        if ((fp < 0 && fq > 0) || (fp > 0 && fq < 0)) {
            const double t = fp / (fp - fq);
            out.push_back({p.eM + (q.eM - p.eM) * t, p.nM + (q.nM - p.nM) * t});
        }
    }
    return out;
}

Poly outline(const CityBox& box) {  // around its own middle
    const double e = box.halfEastM, n = box.halfNorthM;
    return {{e, n}, {-e, n}, {-e, -n}, {e, -n}};
}

// What one box keeps from one airport, measured from its four corners.
struct Room {
    double runwayM = 1e30;   // to the pavement
    double taxiwayM = 1e30;  // to a taxiway's or apron's edge
    double over2M = -1e30;   // the roof above the 2 degree slope, where it is in an approach
    double over3M = -1e30;   // a roof corner above the 3 degree slope
};

Room roomAt(const CityBox& box, const Airport& airport, bool pavement) {
    const Around around{box.latDeg, box.lonDeg};
    const Poly shape = outline(box);
    const double topMslM = box.groundM + box.heightM;
    Room room;
    for (const Runway& r : airport.runways) {
        const Pt2 start = around.at(r.startLatDeg, r.startLonDeg);
        const Pt2 end = around.at(r.endLatDeg, r.endLonDeg);
        const double len = std::hypot(end.eM - start.eM, end.nM - start.nM);
        const double ue = (end.eM - start.eM) / len, un = (end.nM - start.nM) / len;
        const double half = 0.5 * std::max(ftToM(r.widthFt), 20.0);
        const Poly quad = {{start.eM + un * half, start.nM - ue * half},
                           {end.eM + un * half, end.nM - ue * half},
                           {end.eM - un * half, end.nM + ue * half},
                           {start.eM - un * half, start.nM + ue * half}};
        room.runwayM = std::min(room.runwayM, polyDistance(shape, quad));

        // Before the threshold, against the landing direction.
        const Pt2 thr = around.at(r.thrLatDeg, r.thrLonDeg);
        const auto along = [&](const Pt2& p) {
            return -((p.eM - thr.eM) * ue + (p.nM - thr.nM) * un);
        };
        const auto aside = [&](const Pt2& p) {
            return (p.eM - thr.eM) * un - (p.nM - thr.nM) * ue;
        };
        const double farM = nmToM(5.0), thrM = ftToM(r.thrElevFt);
        Poly in = clip(shape, [&](const Pt2& p) { return -along(p); });
        in = clip(in, [&](const Pt2& p) { return along(p) - farM; });
        in = clip(in, [&](const Pt2& p) { return aside(p) - 148.0; });
        in = clip(in, [&](const Pt2& p) { return -aside(p) - 148.0; });
        for (const Pt2& p : in)
            room.over2M =
                std::max(room.over2M, topMslM - (thrM + along(p) * std::tan(degToRad(2.0))));
        for (const Pt2& p : shape)
            if (along(p) >= 0 && along(p) <= farM && std::fabs(aside(p)) <= 150)
                room.over3M =
                    std::max(room.over3M, topMslM - (thrM + along(p) * std::tan(degToRad(3.0))));
    }
    if (!pavement) return room;
    for (const Taxiway& t : airport.taxiways) {
        for (size_t i = 1; i < t.points.size(); ++i) {
            const Pt2 a = around.at(t.points[i - 1].latDeg, t.points[i - 1].lonDeg);
            const Pt2 b = around.at(t.points[i].latDeg, t.points[i].lonDeg);
            const double gapM = 200;
            if (std::min(a.eM, b.eM) > gapM || std::max(a.eM, b.eM) < -gapM ||
                std::min(a.nM, b.nM) > gapM || std::max(a.nM, b.nM) < -gapM)
                continue;
            room.taxiwayM = std::min(room.taxiwayM, polyDistance(shape, {a, b}) - 0.5 * t.widthM);
        }
    }
    for (const Apron& a : airport.aprons) {
        Poly ring;
        for (const LatLon& p : a.points) ring.push_back(around.at(p.latDeg, p.lonDeg));
        room.taxiwayM = std::min(room.taxiwayM, polyDistance(shape, ring));
    }
    return room;
}

std::vector<TileId> tilesAround(double latDeg, double lonDeg, double radiusM) {
    std::vector<TileId> out;
    terrain::tilesIntersectingCircle(kCityTileLevel, latDeg, lonDeg, radiusM, out);
    return out;
}

// Places every tile around the airport and checks each box against it.
struct FieldCount {
    int boxes = 0, nearRunway = 0, without = 0;
};
FieldCount checkField(const CityTerrain& terrain, const CityNav& nav, double runwayClearM,
                      double radiusM) {
    const Airport& airport = nav.airports[0];
    const Around field{airport.latDeg, airport.lonDeg};
    FieldCount count;
    double runwayM = 1e30, taxiwayM = 1e30, over2M = -1e30, over3M = -1e30;
    std::vector<CityBox> boxes, open;
    for (const TileId& tile : tilesAround(airport.latDeg, airport.lonDeg, radiusM)) {
        placeCityBoxes(tile, terrain, &nav, CityDetail{}, boxes);
        placeCityBoxes(tile, terrain, nullptr, CityDetail{}, open);
        count.boxes += static_cast<int>(boxes.size());
        count.without += static_cast<int>(open.size());
        for (const CityBox& box : boxes) {
            const Pt2 p = field.at(box.latDeg, box.lonDeg);
            const Room room = roomAt(box, airport, std::hypot(p.eM, p.nM) < 3500);
            runwayM = std::min(runwayM, room.runwayM);
            taxiwayM = std::min(taxiwayM, room.taxiwayM);
            over2M = std::max(over2M, room.over2M);
            over3M = std::max(over3M, room.over3M);
            if (room.runwayM < 400) ++count.nearRunway;
        }
    }
    CHECK(runwayM >= runwayClearM - 0.5);
    CHECK(taxiwayM >= 60.0 - 0.5);
    CHECK(over2M <= 0.1);
    CHECK(over3M <= 0.0);
    return count;
}

Airport plainAirport(double latDeg, double lonDeg, float elevM) {
    testing::AirportBuilder b("XPLN", latDeg, lonDeg, static_cast<float>(mToFt(elevM)),
                              AirportType::Small);
    b.runway("09", "27", {-600, -100}, {600, 100}, elevM, elevM, 60.0);
    return b.airport;
}

}  // namespace

TEST_CASE("city: a tile gives the same boxes and the same mesh every time") {
    static_assert(sizeof(CityVertex) == 28);
    CityTerrain terrain;
    const TileId a = cityTile();
    const TileId b{a.k, a.x + 1, a.y}, c{a.k, a.x, a.y + 1};

    const auto first = place(a, terrain);
    const auto east = place(b, terrain);
    std::vector<CityBox> again = place(c, terrain);
    const auto north = again;
    placeCityBoxes(a, terrain, nullptr, CityDetail{}, again);  // into a used vector
    CHECK(sameBoxes(first, again));
    CHECK(sameBoxes(east, place(b, terrain)));

    CityMesh m1, m2;
    buildCityMesh(a, first, m1);
    buildCityMesh(b, east, m2);  // then over the other's
    buildCityMesh(a, again, m2);
    REQUIRE(m1.verts.size() == m2.verts.size());
    REQUIRE(m1.indices.size() == m2.indices.size());
    CHECK(std::memcmp(m1.verts.data(), m2.verts.data(), m1.verts.size() * sizeof(CityVertex)) == 0);
    CHECK(m1.indices == m2.indices);

    // Neighbours differ: not the same sizes in the same order.
    const auto differ = [](const std::vector<CityBox>& x, const std::vector<CityBox>& y) {
        int n = 0;
        for (size_t i = 0; i < std::min(x.size(), y.size()); ++i)
            n += x[i].halfEastM != y[i].halfEastM;
        return n > static_cast<int>(x.size()) / 2;
    };
    CHECK(differ(first, east));
    CHECK(differ(first, north));
}

TEST_CASE("city: every lot gets one box, inside its lot, never over another") {
    CityTerrain terrain;
    const std::pair<double, double> places[] = {
        {0.001, 10.0}, {45.5, -122.6}, {61.0, -149.9}, {45.5, 179.999}, {-16.8, -179.999}};
    std::array<int, 3> storeys{};
    for (const auto& [lat, lon] : places) {
        CAPTURE(lat);
        CAPTURE(lon);
        const TileId middle = cityTile(lat, lon);
        const double midLon = terrain::bounds(middle).centerLonDeg();
        struct Placed {
            Pt2 at;
            double he, hn;
        };
        std::vector<Placed> all;
        const Around around{lat, midLon};
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
                const auto wide = static_cast<int64_t>(terrain::tilesWide(kCityTileLevel));
                const TileId tile{kCityTileLevel,
                                  static_cast<uint32_t>((middle.x + dx + wide) % wide),
                                  static_cast<uint32_t>(static_cast<int64_t>(middle.y) + dy)};
                const terrain::TileBounds b = terrain::bounds(tile);
                const CityLots lots = cityLots(tile);
                const double mPerDegEast = kMPerDeg * std::cos(degToRad(b.centerLatDeg()));
                const double lotE = (b.eastDeg - b.westDeg) * mPerDegEast / lots.cols;
                const double lotN = (b.northDeg - b.southDeg) * kMPerDeg / lots.rows;
                CHECK(lots.rows == 16);
                CHECK(std::fabs(lotE - kCityLotM) < 8);
                const auto boxes = place(tile, terrain);
                REQUIRE(boxes.size() == static_cast<size_t>(lots.count()));
                std::set<std::pair<int, int>> used;
                double worstStreetM = 1e30, lowShare = 1, highShare = 0;
                for (const CityBox& box : boxes) {
                    const double e = (box.lonDeg - b.westDeg) * mPerDegEast;
                    const double n = (box.latDeg - b.southDeg) * kMPerDeg;
                    const int col = static_cast<int>(e / lotE), row = static_cast<int>(n / lotN);
                    used.insert({row, col});
                    worstStreetM = std::min({worstStreetM, e - box.halfEastM - col * lotE,
                                             (col + 1) * lotE - e - box.halfEastM,
                                             n - box.halfNorthM - row * lotN,
                                             (row + 1) * lotN - n - box.halfNorthM});
                    for (const double share :
                         {2 * box.halfEastM / lotE, 2 * box.halfNorthM / lotN}) {
                        lowShare = std::min(lowShare, share);
                        highShare = std::max(highShare, share);
                    }
                    int s = 0;
                    for (int k = 2; k <= 4; ++k)
                        if (std::fabs(box.heightM - (k * 3.3 + 0.7)) < 1e-4) s = k;
                    REQUIRE(s != 0);
                    ++storeys[static_cast<size_t>(s - 2)];
                    all.push_back(
                        {around.at(box.latDeg, box.lonDeg), box.halfEastM, box.halfNorthM});
                }
                CHECK(used.size() == boxes.size());
                CHECK(worstStreetM >= kCityStreetM - 0.01);
                CHECK(lowShare >= 0.45 - 1e-4);
                CHECK(highShare <= 0.72 + 1e-4);
            }
        }
        double leastGapM = 1e30;
        for (size_t i = 0; i < all.size(); ++i) {
            for (size_t j = i + 1; j < all.size(); ++j) {
                const double gapE = std::fabs(all[i].at.eM - all[j].at.eM) - all[i].he - all[j].he;
                const double gapN = std::fabs(all[i].at.nM - all[j].at.nM) - all[i].hn - all[j].hn;
                leastGapM = std::min(leastGapM, std::max(gapE, gapN));
            }
        }
        CHECK(leastGapM >= 2 * kCityStreetM - 0.5);
    }
    const double total = storeys[0] + storeys[1] + storeys[2];
    CHECK(storeys[0] / total == doctest::Approx(0.5).epsilon(0.1));
    CHECK(storeys[1] / total == doctest::Approx(0.3).epsilon(0.1));
    CHECK(storeys[2] / total == doctest::Approx(0.2).epsilon(0.1));
}

TEST_CASE("city: boxes only on city ground, off water and steep slopes") {
    const TileId tile = cityTile();
    const terrain::TileBounds b = terrain::bounds(tile);
    const Around around{b.centerLatDeg(), b.centerLonDeg()};
    CityTerrain terrain;
    // A lake north-east, grass south of the middle, a slope that steepens to the west.
    terrain.cls = [&](double lat, double lon) {
        const Pt2 p = around.at(lat, lon);
        if (p.eM > 100 && p.nM > 200) return LandClass::Water;
        return p.nM > -100 ? LandClass::Urban : LandClass::Grass;
    };
    terrain.elev = [&](double lat, double lon) {
        const double w = std::max(0.0, -around.at(lat, lon).eM);
        return static_cast<float>(20 + 0.0006 * w * w);
    };
    const auto boxes = place(tile, terrain);
    REQUIRE(!boxes.empty());
    CHECK(boxes.size() < static_cast<size_t>(cityLots(tile).count()) / 2);
    int flatWest = 0;
    for (const CityBox& box : boxes) {
        CHECK(terrain.landClass(box.latDeg, box.lonDeg) == LandClass::Urban);
        CHECK(box.groundM == terrain.elevationM(box.latDeg, box.lonDeg));
        const Pt2 p = around.at(box.latDeg, box.lonDeg);
        float lo = box.groundM, hi = box.groundM;
        for (const Pt2& c : outline(box)) {
            const double lat = box.latDeg + c.nM / kMPerDeg;
            const double lon = box.lonDeg + c.eM / (kMPerDeg * std::cos(degToRad(box.latDeg)));
            CHECK(terrain.landClass(lat, lon) != LandClass::Water);
            lo = std::min(lo, terrain.elevationM(lat, lon));
            hi = std::max(hi, terrain.elevationM(lat, lon));
        }
        CHECK(hi - lo <= kCityMaxGroundStepM + 0.05);
        CHECK(p.eM > -250);  // beyond, the ground steps by more than 6 m under any box
        flatWest += p.eM < 0;
    }
    CHECK(flatWest > 0);

    // A hump under a box's middle: its corners would hang above the ground.
    CityTerrain hump;
    hump.elev = [&](double lat, double lon) {
        const CityBox& box = boxes[0];
        return std::fabs(lat - box.latDeg) < 1e-7 && std::fabs(lon - box.lonDeg) < 1e-7 ? 5.5f
                                                                                        : 0.0f;
    };
    for (const CityBox& box : place(tile, hump)) CHECK(box.groundM == 0.0f);

    CityNav nav;
    nav.airports.push_back(plainAirport(kLat, kLon, 0));
    terrain.cls = [](double, double) { return LandClass::Grass; };
    const auto none = place(tile, terrain, &nav);
    CHECK(none.empty());
    CHECK(nav.queries == 0);  // the airports are not looked up without a candidate
    CityMesh mesh;
    buildCityMesh(tile, boxes, mesh);
    buildCityMesh(tile, none, mesh);
    CHECK(mesh.verts.empty());
    CHECK(mesh.indices.empty());
}

TEST_CASE("city: the mesh is closed boxes wound outward") {
    CityTerrain terrain;
    terrain.elev = [](double lat, double lon) {
        return static_cast<float>(100 + 2000 * (lat - kLat) + 1000 * (lon - kLon));
    };
    const TileId tile = cityTile();
    const auto boxes = place(tile, terrain);
    REQUIRE(boxes.size() > 100);
    CityMesh mesh;
    buildCityMesh(tile, boxes, mesh);
    REQUIRE(mesh.verts.size() == boxes.size() * kCityBoxVertices);
    REQUIRE(mesh.indices.size() == boxes.size() * 3 * kCityBoxTriangles);
    REQUIRE(mesh.verts.size() < 65536);
    const Vec3d up{mesh.upEcef[0], mesh.upEcef[1], mesh.upEcef[2]};
    const auto pos = [&](const CityVertex& v) {
        const auto at = [&](int k) {
            return static_cast<double>(v.midM[k]) + v.offset[k] / kCityOffsetPerM;
        };
        return Vec3d{at(0), at(1), at(2)};
    };
    const auto sub = [](const Vec3d& a, const Vec3d& b) {
        return Vec3d{a.x - b.x, a.y - b.y, a.z - b.z};
    };
    const auto dot = [](const Vec3d& a, const Vec3d& b) {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    };
    double worstAltM = 0, worstNormal = 1, leastOut = 1e30;
    float minM = 1e9f, maxM = -1e9f;
    for (size_t i = 0; i < boxes.size(); ++i) {
        const CityBox& box = boxes[i];
        minM = std::min(minM, box.groundM - 5);
        maxM = std::max(maxM, box.groundM + box.heightM);
        const CityVertex* v = mesh.verts.data() + i * kCityBoxVertices;
        const double halfUpM = 0.5 * (box.heightM - 5.0);
        const Vec3d mid{v->midM[0] + up.x * halfUpM, v->midM[1] + up.y * halfUpM,
                        v->midM[2] + up.z * halfUpM};
        int roofs = 0;
        for (int k = 0; k < kCityBoxVertices; ++k) {
            const Vec3d p = pos(v[k]);
            const GeoPos g =
                ecefToGeodetic({mesh.anchor.x + p.x, mesh.anchor.y + p.y, mesh.anchor.z + p.z});
            const bool top = dot(sub(p, mid), up) > 0;
            roofs += top;
            const double wantM = top ? box.groundM + box.heightM : box.groundM - 5.0;
            worstAltM = std::max(worstAltM, std::fabs(g.altMslM - wantM));
            CHECK(v[k].offset[3] == static_cast<std::int16_t>(std::ceil(box.fadeOutM)));
            CHECK(v[k].normal[3] ==
                  static_cast<std::int8_t>(std::lround(box.heightM * kCityHeightPerM)));
            CHECK(v[k].rgba[0] == box.rgb[0]);
            CHECK(v[k].rgba[3] == box.light);
        }
        CHECK(roofs == 12);  // the four of the roof and two of each wall

        // Every edge is shared with a face that runs it the other way, except the four in the
        // ground.
        using Key = std::array<std::int16_t, 3>;
        std::map<std::pair<Key, Key>, int> edges;
        for (int t = 0; t < kCityBoxTriangles; ++t) {
            std::array<std::uint16_t, 3> id{};
            for (size_t k = 0; k < 3; ++k) {
                id[k] = mesh.indices[(i * kCityBoxTriangles + static_cast<size_t>(t)) * 3 + k];
                REQUIRE(id[k] >= i * kCityBoxVertices);
                REQUIRE(id[k] < (i + 1) * kCityBoxVertices);
            }
            const Vec3d a = pos(mesh.verts[id[0]]), b = pos(mesh.verts[id[1]]),
                        c = pos(mesh.verts[id[2]]);
            const Vec3d ab = sub(b, a), ac = sub(c, a);
            const Vec3d n{ab.y * ac.z - ab.z * ac.y, ab.z * ac.x - ab.x * ac.z,
                          ab.x * ac.y - ab.y * ac.x};
            const std::int8_t* s = mesh.verts[id[0]].normal;
            const Vec3d stored{s[0] / 127.0, s[1] / 127.0, s[2] / 127.0};
            worstNormal = std::min(worstNormal, dot(n, stored) / std::sqrt(dot(n, n)));
            leastOut = std::min(leastOut, dot(stored, sub(a, mid)));
            for (size_t k = 0; k < 3; ++k) {
                const CityVertex& from = mesh.verts[id[k]];
                const CityVertex& to = mesh.verts[id[(k + 1) % 3]];
                ++edges[{{from.offset[0], from.offset[1], from.offset[2]},
                         {to.offset[0], to.offset[1], to.offset[2]}}];
            }
        }
        int open = 0;
        for (const auto& [edge, times] : edges) {
            CHECK(times == 1);
            open += edges.count({edge.second, edge.first}) == 0;
        }
        CHECK(open == 4);
    }
    CHECK(worstAltM < 0.05);
    CHECK(worstNormal > 0.99);
    CHECK(leastOut > 1.0);
    CHECK(mesh.minM == doctest::Approx(minM));
    CHECK(mesh.maxM == doctest::Approx(maxM));
}

TEST_CASE("city: larger boxes come first and are shown farther") {
    CityTerrain terrain;
    const TileId tile = cityTile();
    const CityDetail detail;
    const int lots = cityLots(tile).count();
    double firstM3 = 0, lastM3 = 0;
    for (uint32_t dx = 0; dx < 4; ++dx) {
        const auto boxes = place({tile.k, tile.x + dx, tile.y}, terrain);
        const size_t quarter = boxes.size() / 4;
        for (size_t i = 0; i < boxes.size(); ++i) {
            CHECK(boxes[i].fadeOutM ==
                  static_cast<float>(cityFadeOutM(static_cast<int>(i), lots, detail)));
            if (i > 0) CHECK(boxes[i].fadeOutM <= boxes[i - 1].fadeOutM);
            const double m3 = 4.0 * boxes[i].halfEastM * boxes[i].halfNorthM * boxes[i].heightM;
            if (i < quarter) firstM3 += m3;
            if (i >= boxes.size() - quarter) lastM3 += m3;
        }
        CHECK(boxes.front().fadeOutM == static_cast<float>(detail.rangeM));
        CHECK(boxes.back().fadeOutM == doctest::Approx(detail.fullDetailM));
    }
    CHECK(firstM3 > 1.3 * lastM3);

    for (const int n : {1, 5, 100, 176, 256}) {
        for (const int boxes : {0, 1, n / 2, n}) {
            std::vector<double> distances = {-1.0, 0.0, 1e-9, 4000.0, 4000.1, 1e7};
            for (double d = 1; d < 4500; d += 3.7) distances.push_back(d);
            for (int i = 0; i < n; ++i) distances.push_back(cityFadeOutM(i, n, detail));
            for (const double d : distances) {
                int want = 0;
                for (int i = 0; i < boxes; ++i) want += cityFadeOutM(i, n, detail) > d;
                const int got = cityBoxesShown(boxes, n, detail, d);
                CHECK(got >= want);
                CHECK(got <= std::min(boxes, want + 1));
                if (d >= detail.rangeM) CHECK(got == 0);
            }
        }
    }
    CHECK(cityBoxesShown(176, 176, {0, 600}, 0) == 0);  // LOW: no range
}

TEST_CASE("city: the lights are warm, cool or dark") {
    CityTerrain terrain;
    int dark = 0, warm = 0, cool = 0;
    const TileId tile = cityTile();
    for (uint32_t dx = 0; dx < 20; ++dx) {
        for (const CityBox& box : place({tile.k, tile.x + dx, tile.y}, terrain)) {
            const int strength = box.light % 128;
            if (box.light == 0) {
                ++dark;
                continue;
            }
            CHECK(strength >= 44);
            (box.light < 128 ? warm : cool) += 1;
        }
    }
    const double total = dark + warm + cool;
    CHECK(dark / total == doctest::Approx(0.25).epsilon(0.12));
    CHECK(cool / static_cast<double>(warm + cool) == doctest::Approx(0.3).epsilon(0.12));
}

TEST_CASE("city: clear of a large airport's runways, taxiways, aprons and approaches") {
    CityTerrain terrain;
    terrain.elev = [](double, double) { return 8.0f; };
    CityNav nav;
    nav.airports.push_back(testing::kpdxSizedAirport());
    const FieldCount count = checkField(terrain, nav, kCityRunwayClearM, 11500);
    CHECK(count.boxes > 40000);
    CHECK(count.without - count.boxes > 500);
    CHECK(count.nearRunway > 20);
}

TEST_CASE("city: farther from the runway of an airport without taxiway data") {
    CityTerrain terrain;
    terrain.elev = [](double, double) { return 30.0f; };
    CityNav nav;
    nav.airports.push_back(plainAirport(kLat, kLon, 30));
    const FieldCount count = checkField(terrain, nav, kCityPlainRunwayClearM, 11000);
    CHECK(count.boxes > 40000);
    CHECK(count.without - count.boxes > 100);
    CHECK(count.nearRunway > 20);

    // The same across the antimeridian: the field on one side, tiles on both.
    nav.airports[0] = plainAirport(kLat, 179.999, 30);
    CHECK(checkField(terrain, nav, kCityPlainRunwayClearM, 2500).nearRunway > 20);
}

TEST_CASE("city: rising ground before a threshold is left free by the approach rule") {
    CityNav nav;
    nav.airports.push_back(testing::kpdxSizedAirport());
    const Airport& airport = nav.airports[0];
    const Around field{airport.latDeg, airport.lonDeg};
    CityTerrain terrain;  // east of the field, before 28R, a hill of 6 %
    terrain.elev = [&](double lat, double lon) {
        const double e = field.at(lat, lon).eM;
        return static_cast<float>(8 + std::clamp(0.06 * (e - 2000), 0.0, 150.0));
    };
    int removed = 0, kept = 0;
    for (const TileId& tile : tilesAround(airport.latDeg, airport.lonDeg + 0.045, 2500)) {
        const auto with = place(tile, terrain, &nav);
        std::set<std::pair<double, double>> stands;
        for (const CityBox& box : with) stands.insert({box.latDeg, box.lonDeg});
        for (const CityBox& box : place(tile, terrain)) {
            const Pt2 p = field.at(box.latDeg, box.lonDeg);
            const Room room = roomAt(box, airport, p.eM < 3500);
            // Only what the distances to the pavement would keep.
            if (room.runwayM < 250 || room.taxiwayM < 150) continue;
            if (stands.count({box.latDeg, box.lonDeg})) {
                CHECK(room.over2M <= 0.1);
                ++kept;
            } else {
                // Left out by the circle around it, so look at the square around that circle.
                CityBox round = box;
                // 3 m more: the check looks 2 m less far to each side than the rule.
                round.halfEastM = round.halfNorthM = std::hypot(box.halfEastM, box.halfNorthM) + 3;
                CHECK(roomAt(round, airport, false).over2M > -0.5);  // over an approach's slope
                ++removed;
            }
        }
    }
    CHECK(removed > 20);
    CHECK(kept > 500);
}

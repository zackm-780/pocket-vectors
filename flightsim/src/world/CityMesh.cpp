#include "world/CityMesh.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>

#include "core/Units.h"
#include "world/PositionHash.h"

namespace fsim::world {
namespace {

constexpr double kMPerDeg = kEarthRadiusM * kRadPerDeg;  // flat east / north around a point
constexpr int kMaxLots = 65536 / kCityBoxVertices;       // a tile's indices are 16 bits
constexpr std::uint64_t kLotSalt = 0x57C9C17B10C5ULL;
constexpr double kMinShare = 0.45, kMaxShare = 0.72;  // of the lot, a box's size each way
constexpr double kBiggestM3 = kMaxShare * kMaxShare * kCityLotM * kCityLotM *
                              (4 * kCityStoreyM + kCityParapetM);  // for the priority
constexpr double kReachSlackM = 100.0;   // past a tile's half diagonal: no box reaches farther
constexpr double kLongRunwayM = 6000.0;  // from an airport's place to its farthest threshold

// Light concrete, tan, brick, mid grey, dark roof grey, off-white.
constexpr float kRgb[6][3] = {{0.70f, 0.69f, 0.64f}, {0.68f, 0.56f, 0.39f}, {0.56f, 0.31f, 0.24f},
                              {0.59f, 0.61f, 0.64f}, {0.29f, 0.30f, 0.33f}, {0.84f, 0.82f, 0.76f}};

// A tile in metres east and north of its middle.
struct TileFrame {
    terrain::TileBounds b;
    LocalFrame frame;
    double eastM = 0, northM = 0;  // its size
    explicit TileFrame(const terrain::TileId& tile)
        : b(terrain::bounds(tile)), frame(b.centerLatDeg(), b.centerLonDeg()),
          eastM((b.eastDeg - b.westDeg) * kMPerDeg * std::cos(degToRad(b.centerLatDeg()))),
          northM((b.northDeg - b.southDeg) * kMPerDeg) {}
};

double distSqToSegment(const Pt2& p, const Pt2& a, const Pt2& b) {
    const double de = b.eM - a.eM, dn = b.nM - a.nM;
    const double sq = de * de + dn * dn;
    const double t =
        sq > 0 ? std::clamp(((p.eM - a.eM) * de + (p.nM - a.nM) * dn) / sq, 0.0, 1.0) : 0.0;
    const double e = p.eM - a.eM - t * de, n = p.nM - a.nM - t * dn;
    return e * e + n * n;
}

std::uint8_t byteUnits(double v) {  // 0..1 to 0..255
    return static_cast<std::uint8_t>(std::clamp(v, 0.0, 1.0) * 255 + 0.5);
}

std::int16_t shortUnits(double v) {
    const double s = std::clamp(v, -32767.0, 32767.0);
    return static_cast<std::int16_t>(s + std::copysign(0.5, s));
}

}  // namespace

CityLots cityLots(const terrain::TileId& tile) {
    const TileFrame t(tile);
    const auto whole = [](double m, int most) {
        return static_cast<int>(
            std::clamp(std::round(m / kCityLotM), 1.0, static_cast<double>(most)));
    };
    CityLots lots;
    lots.rows = whole(t.northM, kMaxLots);
    lots.cols = whole(t.eastM, kMaxLots / lots.rows);
    return lots;
}

double cityFadeOutM(int index, int lots, const CityDetail& detail) {
    const double share = static_cast<double>(index + 1) / std::max(lots, 1);
    return std::min(detail.rangeM, detail.fullDetailM / std::sqrt(share));
}

int cityBoxesShown(int boxes, int lots, const CityDetail& detail, double nearestM) {
    if (boxes <= 0 || nearestM >= detail.rangeM) return 0;
    if (nearestM <= 0) return boxes;
    // cityFadeOutM(i) > nearestM  <=>  i + 1 < lots (fullDetailM / nearestM)^2. The factor keeps
    // rounding from leaving a box out.
    const double ratio = detail.fullDetailM / nearestM;
    const double shown = std::floor(std::max(lots, 1) * ratio * ratio * (1 + 1e-9));
    return static_cast<int>(std::min(shown, static_cast<double>(boxes)));
}

void placeCityBoxes(const terrain::TileId& tile, const TerrainQuery& terrain,
                    const NavDatabase* nav, const CityDetail& detail, std::vector<CityBox>& out) {
    out.clear();
    const CityLots lots = cityLots(tile);
    out.reserve(static_cast<std::size_t>(lots.count()));
    const TileFrame t(tile);
    const double lotEastM = t.eastM / lots.cols, lotNorthM = t.northM / lots.rows;
    std::optional<CityClearance> clearance;  // only once a box gets that far

    for (int row = 0; row < lots.rows; ++row) {
        for (int col = 0; col < lots.cols; ++col) {
            PositionHash hash(terrain::key(tile),
                              (static_cast<std::uint64_t>(row) << 32) |
                                  static_cast<std::uint32_t>(col),
                              kLotSalt);
            // All of a lot's values, in this order, whether or not it gets a box.
            const double eastShare = kMinShare + (kMaxShare - kMinShare) * hash.next();
            const double northShare = kMinShare + (kMaxShare - kMinShare) * hash.next();
            const double eastJitter = 2 * hash.next() - 1, northJitter = 2 * hash.next() - 1;
            const double storeyPick = hash.next(), rgbPick = hash.next();
            const double shade = 0.92 + 0.16 * hash.next();
            const double darkPick = hash.next(), strength = 0.35 + 0.65 * hash.next();
            const bool cool = hash.next() < 0.3;
            const double chance = hash.next();

            const double halfEastM =
                std::min(0.5 * eastShare * lotEastM, 0.5 * lotEastM - kCityStreetM);
            const double halfNorthM =
                std::min(0.5 * northShare * lotNorthM, 0.5 * lotNorthM - kCityStreetM);
            if (halfEastM <= 0 || halfNorthM <= 0) continue;
            const double roomEastM = 0.5 * lotEastM - kCityStreetM - halfEastM;
            const double roomNorthM = 0.5 * lotNorthM - kCityStreetM - halfNorthM;
            const Pt2 at{-0.5 * t.eastM + (col + 0.5) * lotEastM + eastJitter * roomEastM,
                         -0.5 * t.northM + (row + 0.5) * lotNorthM + northJitter * roomNorthM};

            const LatLon mid = t.frame.toLatLon(at);
            if (terrain.landClass(mid.latDeg, mid.lonDeg) != LandClass::Urban) continue;
            const LatLon corners[4] = {t.frame.toLatLon({at.eM + halfEastM, at.nM + halfNorthM}),
                                       t.frame.toLatLon({at.eM - halfEastM, at.nM + halfNorthM}),
                                       t.frame.toLatLon({at.eM - halfEastM, at.nM - halfNorthM}),
                                       t.frame.toLatLon({at.eM + halfEastM, at.nM - halfNorthM})};
            if (std::any_of(std::begin(corners), std::end(corners), [&](const LatLon& c) {
                    return terrain.landClass(c.latDeg, c.lonDeg) == LandClass::Water;
                }))
                continue;
            const float groundM = terrain.elevationM(mid.latDeg, mid.lonDeg);
            float lowM = groundM, highM = groundM;
            for (const LatLon& c : corners) {
                const float m = terrain.elevationM(c.latDeg, c.lonDeg);
                lowM = std::min(lowM, m);
                highM = std::max(highM, m);
            }
            // The second: no corner may hang above ground that is lower than the box reaches.
            if (highM - lowM > kCityMaxGroundStepM || groundM - lowM > kCitySinkM) continue;

            const int storeys = storeyPick < 0.5 ? 2 : storeyPick < 0.8 ? 3 : 4;
            const double heightM = storeys * kCityStoreyM + kCityParapetM;
            if (nav) {
                if (!clearance) clearance.emplace(tile, nav);
                if (!clearance->clear(at, std::hypot(halfEastM, halfNorthM), groundM + heightM))
                    continue;
            }

            CityBox box;
            box.latDeg = mid.latDeg;
            box.lonDeg = mid.lonDeg;
            box.groundM = groundM;
            box.halfEastM = static_cast<float>(halfEastM);
            box.halfNorthM = static_cast<float>(halfNorthM);
            box.heightM = static_cast<float>(heightM);
            const auto& rgb = kRgb[static_cast<int>(6 * rgbPick)];
            for (std::size_t i = 0; i < 3; ++i) box.rgb[i] = byteUnits(rgb[i] * shade);
            if (darkPick >= 0.25)
                box.light = static_cast<std::uint8_t>((cool ? 128 : 0) +
                                                      static_cast<int>(127 * strength + 0.5));
            // Until the sort is done, the priority stands where the distance will.
            const double size01 = std::min(1.0, 4 * halfEastM * halfNorthM * heightM / kBiggestM3);
            box.fadeOutM = static_cast<float>(0.6 * size01 + 0.4 * chance);
            out.push_back(box);
        }
    }

    // Highest priority first; ties (no two boxes share a place) from south to north.
    std::sort(out.begin(), out.end(), [](const CityBox& a, const CityBox& b) {
        if (a.fadeOutM != b.fadeOutM) return a.fadeOutM > b.fadeOutM;
        if (a.latDeg != b.latDeg) return a.latDeg < b.latDeg;
        return a.lonDeg < b.lonDeg;
    });
    for (std::size_t i = 0; i < out.size(); ++i)
        out[i].fadeOutM =
            static_cast<float>(cityFadeOutM(static_cast<int>(i), lots.count(), detail));
}

CityClearance::CityClearance(const terrain::TileId& tile, const NavDatabase* nav) {
    if (!nav) return;
    const TileFrame t(tile);
    const double latDeg = t.b.centerLatDeg(), lonDeg = t.b.centerLonDeg();
    // What is farther from the tile's middle than this, and its clearance, reaches no box.
    const double nearM = 0.5 * std::hypot(t.eastM, t.northM) + kReachSlackM;
    const double approachM = nmToM(kCityApproachNm);

    const double dLatDeg = (approachM + kLongRunwayM + nearM) / kMPerDeg;
    const double south = std::max(latDeg - dLatDeg, -90.0);
    const double north = std::min(latDeg + dLatDeg, 90.0);
    const double edgeDeg = std::min(std::max(std::fabs(south), std::fabs(north)), 89.0);
    const double dLonDeg = dLatDeg / std::cos(degToRad(edgeDeg));
    double west = -180, east = 180;
    if (dLonDeg < 180) {  // west > east: across the antimeridian
        west = terrain::normalizeLonDeg(lonDeg - dLonDeg);
        east = terrain::normalizeLonDeg(lonDeg + dLonDeg);
    }

    const Pt2 middle{};
    const auto addStrip = [&](const Pt2& a, const Pt2& b, double clearM) {
        const double farM = nearM + clearM;
        if (distSqToSegment(middle, a, b) <= farM * farM) strips_.push_back({a, b, clearM});
    };
    std::vector<Pt2> ring;
    for (const Airport* airport : nav->airportsInBox(south, west, north, east)) {
        const bool plain = airport->taxiways.empty() && airport->aprons.empty();
        const double runwayClearM = plain ? kCityPlainRunwayClearM : kCityRunwayClearM;
        for (const Runway& r : airport->runways) {
            const Pt2 start = t.frame.toLocal({r.startLatDeg, r.startLonDeg});
            const Pt2 end = t.frame.toLocal({r.endLatDeg, r.endLonDeg});
            const double halfM = std::max(0.5 * ftToM(r.widthFt), 10.0);
            addStrip(start, end, halfM + runwayClearM);

            const double lengthM = std::hypot(end.eM - start.eM, end.nM - start.nM);
            if (lengthM <= 0) continue;
            Approach a;
            a.threshold = t.frame.toLocal({r.thrLatDeg, r.thrLonDeg});
            a.ux = (start.eM - end.eM) / lengthM;
            a.uy = (start.nM - end.nM) / lengthM;
            a.thresholdMslM = ftToM(r.thrElevFt);
            const Pt2 far{a.threshold.eM + a.ux * approachM, a.threshold.nM + a.uy * approachM};
            const double farM = nearM + kCityApproachHalfWidthM;
            if (distSqToSegment(middle, a.threshold, far) <= farM * farM) approaches_.push_back(a);
        }
        for (const Taxiway& w : airport->taxiways) {
            const double clearM = 0.5 * w.widthM + kCityTaxiwayClearM;
            Pt2 from{};
            for (std::size_t i = 0; i < w.points.size(); ++i) {
                const Pt2 to = t.frame.toLocal(w.points[i]);
                if (i > 0) addStrip(from, to, clearM);
                from = to;
            }
        }
        for (const Apron& apron : airport->aprons) {
            ring.clear();
            for (const LatLon& p : apron.points) ring.push_back(t.frame.toLocal(p));
            if (ring.empty()) continue;
            Pt2 lo = ring[0], hi = ring[0];
            for (std::size_t i = 0; i < ring.size(); ++i) {
                addStrip(ring[i], ring[(i + 1) % ring.size()], kCityTaxiwayClearM);
                lo = {std::min(lo.eM, ring[i].eM), std::min(lo.nM, ring[i].nM)};
                hi = {std::max(hi.eM, ring[i].eM), std::max(hi.nM, ring[i].nM)};
            }
            // Kept for what stands inside it, away from every edge.
            if (ring.size() >= 3 && lo.eM <= nearM && hi.eM >= -nearM && lo.nM <= nearM &&
                hi.nM >= -nearM)
                aprons_.push_back(ring);
        }
    }
}

bool CityClearance::clear(const Pt2& at, double reachM, double topMslM) const {
    for (const Strip& s : strips_) {
        const double r = s.clearM + reachM;
        // Most strips are nowhere near.
        if (std::min(s.a.eM, s.b.eM) - at.eM > r || at.eM - std::max(s.a.eM, s.b.eM) > r ||
            std::min(s.a.nM, s.b.nM) - at.nM > r || at.nM - std::max(s.a.nM, s.b.nM) > r)
            continue;
        if (distSqToSegment(at, s.a, s.b) < r * r) return false;
    }
    for (const std::vector<Pt2>& ring : aprons_)
        if (pointInRing(ring, at)) return false;
    const double approachM = nmToM(kCityApproachNm);
    const double slope = std::tan(degToRad(kCityApproachSlopeDeg));
    for (const Approach& a : approaches_) {
        const double e = at.eM - a.threshold.eM, n = at.nM - a.threshold.nM;
        const double alongM = e * a.ux + n * a.uy;
        const double asideM = std::fabs(e * a.uy - n * a.ux);
        if (asideM - reachM > kCityApproachHalfWidthM || alongM + reachM < 0 ||
            alongM - reachM > approachM)
            continue;
        if (topMslM > a.thresholdMslM + std::max(alongM - reachM, 0.0) * slope) return false;
    }
    return true;
}

void buildCityMesh(const terrain::TileId& tile, const std::vector<CityBox>& boxes, CityMesh& out) {
    const terrain::TileBounds b = terrain::bounds(tile);
    out.anchor = geodeticToEcef({b.centerLatDeg(), b.centerLonDeg(), 0});
    // One frame for the tile: across it, up turns by less than 0.01 degrees.
    const Mat3d ned = nedToEcef(b.centerLatDeg(), b.centerLonDeg());
    const Vec3d east{ned.m[0][1], ned.m[1][1], ned.m[2][1]};
    const Vec3d north{ned.m[0][0], ned.m[1][0], ned.m[2][0]};
    const Vec3d up{-ned.m[0][2], -ned.m[1][2], -ned.m[2][2]};
    out.upEcef[0] = static_cast<float>(up.x);
    out.upEcef[1] = static_cast<float>(up.y);
    out.upEcef[2] = static_cast<float>(up.z);

    const std::size_t count = std::min(boxes.size(), static_cast<std::size_t>(kMaxLots));
    out.verts.resize(count * kCityBoxVertices);
    out.indices.resize(count * 3 * kCityBoxTriangles);
    out.minM = out.maxM = 0;

    // Corners 0..3 at the bottom, counterclockwise from above, 4..7 above them.
    constexpr double kSigns[4][2] = {{1, 1}, {-1, 1}, {-1, -1}, {1, -1}};
    constexpr int kFaces[5][4] = {
        {0, 1, 5, 4}, {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}, {4, 5, 6, 7}};
    const Vec3d faceNormals[5] = {
        north, {-east.x, -east.y, -east.z}, {-north.x, -north.y, -north.z}, east, up};
    std::int8_t normals[5][3];
    for (int f = 0; f < 5; ++f) {
        const double n[3] = {faceNormals[f].x, faceNormals[f].y, faceNormals[f].z};
        for (int k = 0; k < 3; ++k)
            normals[f][k] =
                static_cast<std::int8_t>(std::lround(std::clamp(n[k], -1.0, 1.0) * 127));
    }

    CityVertex* v = out.verts.data();
    std::uint16_t* index = out.indices.data();
    for (std::size_t i = 0; i < count; ++i) {
        const CityBox& box = boxes[i];
        const Ecef mid = geodeticToEcef({box.latDeg, box.lonDeg, box.groundM});
        CityVertex same{};  // what the box's vertices share
        same.midM[0] = static_cast<float>(mid.x - out.anchor.x);
        same.midM[1] = static_cast<float>(mid.y - out.anchor.y);
        same.midM[2] = static_cast<float>(mid.z - out.anchor.z);
        same.offset[3] = shortUnits(std::ceil(box.fadeOutM));
        same.normal[3] =
            static_cast<std::int8_t>(std::min(std::lround(box.heightM * kCityHeightPerM), 127L));
        for (std::size_t k = 0; k < 3; ++k) same.rgba[k] = box.rgb[k];
        same.rgba[3] = box.light;

        std::int16_t corners[8][3];
        for (int c = 0; c < 8; ++c) {
            const double e = kSigns[c % 4][0] * box.halfEastM;
            const double n = kSigns[c % 4][1] * box.halfNorthM;
            const double z = c < 4 ? -kCitySinkM : box.heightM;
            const double off[3] = {east.x * e + north.x * n + up.x * z,
                                   east.y * e + north.y * n + up.y * z,
                                   east.z * e + north.z * n + up.z * z};
            for (int k = 0; k < 3; ++k) corners[c][k] = shortUnits(off[k] * kCityOffsetPerM);
        }

        for (int f = 0; f < 5; ++f) {
            const auto first = static_cast<std::uint16_t>(v - out.verts.data());
            for (int k = 0; k < 4; ++k, ++v) {
                *v = same;
                std::copy(corners[kFaces[f][k]], corners[kFaces[f][k]] + 3, v->offset);
                std::copy(normals[f], normals[f] + 3, v->normal);
            }
            for (const int k : {0, 1, 2, 0, 2, 3}) *index++ = static_cast<std::uint16_t>(first + k);
        }

        const auto lowM = static_cast<float>(box.groundM - kCitySinkM);
        const float highM = box.groundM + box.heightM;
        out.minM = i == 0 ? lowM : std::min(out.minM, lowM);
        out.maxM = i == 0 ? highM : std::max(out.maxM, highM);
    }
}

}  // namespace fsim::world

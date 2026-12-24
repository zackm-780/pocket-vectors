#include "world/LandmarkMesh.h"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "core/Log.h"
#include "core/Units.h"

namespace fsim::world {
namespace {

using Rgb = std::array<float, 3>;

constexpr double kMinHeightM = 1.0;
constexpr double kMPerDeg = kEarthRadiusM * kRadPerDeg;          // flat east / north around a point
constexpr double kBarCos = -0.5, kBarSin = 0.86602540378443865;  // 120 degrees

constexpr Rgb kBuildingRgb[4] = {
    {0.55f, 0.56f, 0.58f}, {0.66f, 0.60f, 0.50f}, {0.46f, 0.52f, 0.60f}, {0.70f, 0.69f, 0.66f}};
constexpr Rgb kMastGrey{0.72f, 0.73f, 0.74f};
constexpr Rgb kMastRed{0.66f, 0.31f, 0.24f};
constexpr Rgb kTurbineRgb{0.90f, 0.91f, 0.92f};
constexpr Rgb kPylonRgb{0.52f, 0.54f, 0.56f};
constexpr Rgb kStackRgb{0.70f, 0.68f, 0.64f};
constexpr Rgb kTankRgb{0.84f, 0.83f, 0.78f};
constexpr Rgb kBridgeRgb{0.42f, 0.52f, 0.46f};
constexpr Rgb kOtherRgb{0.55f, 0.55f, 0.55f};

// ---- hash --------------------------------------------------------------------------------------

std::uint64_t mix64(std::uint64_t z) {  // splitmix64's finalizer
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

// Values 0..1 from the position, to 1e-6 degrees. Integers only, so every platform agrees.
class PositionHash {
public:
    PositionHash(const Obstacle& o, std::uint64_t salt) {
        const auto lat = static_cast<std::uint64_t>(std::llround(o.latDeg * 1e6));
        const auto lon = static_cast<std::uint64_t>(std::llround(o.lonDeg * 1e6));
        state_ = mix64(mix64(lat + salt) + lon);
    }
    double next() {
        state_ += 0x9E3779B97F4A7C15ULL;
        return static_cast<double>(mix64(state_) >> 11) * 0x1p-53;
    }

private:
    std::uint64_t state_ = 0;
};

// ---- vectors: x east, y north, z up ------------------------------------------------------------

Vec3d add(const Vec3d& a, const Vec3d& b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
Vec3d sub(const Vec3d& a, const Vec3d& b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
Vec3d scaled(const Vec3d& a, double k) {
    return {a.x * k, a.y * k, a.z * k};
}
double dot(const Vec3d& a, const Vec3d& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
Vec3d cross(const Vec3d& a, const Vec3d& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
Vec3d unit(const Vec3d& a) {
    const double len = std::sqrt(dot(a, a));
    return len > 0 ? scaled(a, 1 / len) : Vec3d{0, 0, 1};
}
Vec3d toVec(const std::array<float, 3>& a) {
    return {a[0], a[1], a[2]};
}
std::array<float, 3> toArray(const Vec3d& a) {
    return {static_cast<float>(a.x), static_cast<float>(a.y), static_cast<float>(a.z)};
}

// ---- bars --------------------------------------------------------------------------------------

bool standsOnGround(const LandmarkPart& p) {
    return p.aM[2] <= 1e-3f && p.bM[2] > p.aM[2];
}

struct BarRings {
    std::array<Vec3d, 3> a, b;  // counterclockwise seen from the b end
    Vec3d axis;                 // unit, a -> b
    bool grounded = false;      // stands on the ground: sunk, and no face at the a end
};

// The corners of a bar as drawn. A grounded one is cut level at both ends: kLandmarkSinkM below
// the ground, and at b's height, so a leaning leg neither floats nor sticks out above its height.
BarRings barRings(const LandmarkPart& p) {
    BarRings r;
    const Vec3d a = toVec(p.aM), b = toVec(p.bM);
    r.axis = unit(sub(b, a));
    Vec3d e1 = cross(r.axis, {0, 0, 1});
    e1 = dot(e1, e1) > 1e-12 ? unit(e1) : Vec3d{1, 0, 0};
    const Vec3d e2 = cross(r.axis, e1);
    const Vec3d way[3] = {e1, add(scaled(e1, kBarCos), scaled(e2, kBarSin)),
                          add(scaled(e1, kBarCos), scaled(e2, -kBarSin))};
    for (int k = 0; k < 3; ++k) {
        r.a[static_cast<size_t>(k)] = add(a, scaled(way[k], p.aRadiusM));
        r.b[static_cast<size_t>(k)] = add(b, scaled(way[k], p.bRadiusM));
    }
    r.grounded = standsOnGround(p);
    if (r.grounded) {
        for (size_t k = 0; k < 3; ++k) {
            const Vec3d from = r.a[k], along = sub(r.b[k], from);
            r.a[k] = add(from, scaled(along, (-kLandmarkSinkM - from.z) / along.z));
            r.b[k] = add(from, scaled(along, (b.z - from.z) / along.z));
        }
    }
    return r;
}

bool endsInPoint(const LandmarkPart& p) {
    return p.bRadiusM <= 0;
}

// How many vertices and triangles a part takes.
struct PartSize {
    int verts, triangles;
};
PartSize partSize(const LandmarkPart& p) {
    if (p.kind == LandmarkPart::Kind::Prism) return {5 * p.sides, 3 * p.sides - 2};  // walls, roof
    // Three sides (quads, or triangles to a point), the end at b if it has one, the end at a
    // unless it is in the ground.
    PartSize s = endsInPoint(p) ? PartSize{9, 3} : PartSize{15, 7};
    if (!standsOnGround(p)) s = {s.verts + 3, s.triangles + 1};
    return s;
}

// ---- shapes ------------------------------------------------------------------------------------

LandmarkPart& newPart(LandmarkShape& s, LandmarkPart::Kind kind, const Rgb& rgb) {
    LandmarkPart& p = s.parts[static_cast<size_t>(s.partCount++)];
    p.kind = kind;
    p.rgb = rgb;
    return p;
}

// An upright prism around (e, n) whose corners, counterclockwise, are at local (x, y) turned by
// yawRad.
void addPrism(LandmarkShape& s, const Vec3d& at, const double (*corners)[2], int sides,
              double yawRad, double topM, const Rgb& rgb, float glow = 0) {
    LandmarkPart& p = newPart(s, LandmarkPart::Kind::Prism, rgb);
    p.sides = sides;
    const double c = std::cos(yawRad), sn = std::sin(yawRad);
    for (int i = 0; i < sides; ++i) {
        const auto k = static_cast<size_t>(i);
        p.eastM[k] = static_cast<float>(at.x + corners[i][0] * c - corners[i][1] * sn);
        p.northM[k] = static_cast<float>(at.y + corners[i][0] * sn + corners[i][1] * c);
    }
    p.topM = static_cast<float>(topM);
    p.nightGlow = glow;
}

void addBox(LandmarkShape& s, const Vec3d& at, double widthM, double depthM, double yawRad,
            double topM, const Rgb& rgb, float glow = 0) {
    const double x = 0.5 * widthM, y = 0.5 * depthM;
    const double corners[4][2] = {{x, y}, {-x, y}, {-x, -y}, {x, -y}};
    addPrism(s, at, corners, 4, yawRad, topM, rgb, glow);
}

void addRound(LandmarkShape& s, const Vec3d& at, double radiusM, double yawRad, double topM,
              const Rgb& rgb) {
    const double h = 0.5 * radiusM, w = kBarSin * radiusM;
    const double corners[6][2] = {{radiusM, 0}, {h, w}, {-h, w}, {-radiusM, 0}, {-h, -w}, {h, -w}};
    addPrism(s, at, corners, 6, yawRad, topM, rgb);
}

void addBar(LandmarkShape& s, const Vec3d& a, const Vec3d& b, double aRadiusM, double bRadiusM,
            const Rgb& rgb) {
    LandmarkPart& p = newPart(s, LandmarkPart::Kind::Bar, rgb);
    p.aM = toArray(a);
    p.bM = toArray(b);
    p.aRadiusM = static_cast<float>(aRadiusM);
    p.bRadiusM = static_cast<float>(bRadiusM);
}

void addTurbine(LandmarkShape& s, double h, PositionHash& hash) {
    const double yawRad = degToRad(250 + 40 * hash.next());  // facing the west wind
    const double firstRad = kTwoPi * hash.next();
    const double rotorM = 0.38 * h, hubM = h - rotorM;
    const double rootM = 0.012 * h;
    addBar(s, {0, 0, 0}, {0, 0, hubM}, 0.018 * h, 0.011 * h, kTurbineRgb);
    const Vec3d face{std::sin(yawRad), std::cos(yawRad), 0};
    const Vec3d side{std::cos(yawRad), -std::sin(yawRad), 0};
    const Vec3d hub = add(scaled(face, 0.03 * h), {0, 0, hubM});
    double c = std::cos(firstRad), sn = std::sin(firstRad);
    for (int i = 0; i < 3; ++i) {
        // Pointed, so the rotor circle goes through the tips: the height is the highest tip's.
        const Vec3d tip = add(hub, add(scaled(side, rotorM * c), {0, 0, rotorM * sn}));
        addBar(s, hub, tip, rootM, 0, kTurbineRgb);
        const double next = c * kBarCos - sn * kBarSin;
        sn = sn * kBarCos + c * kBarSin;
        c = next;
    }
}

void addPylon(LandmarkShape& s, const Vec3d& at, double h, double yawRad) {
    const double radiusM = std::clamp(0.008 * h, 0.3, 0.8);
    const double c = std::cos(yawRad), sn = std::sin(yawRad);
    const double base = 0.11 * h, top = 0.008 * h;  // half widths; top: 0.0113 h off the axis
    const double signs[4][2] = {{1, 1}, {-1, 1}, {-1, -1}, {1, -1}};
    for (const auto& k : signs) {
        const Vec3d way{k[0] * c - k[1] * sn, k[0] * sn + k[1] * c, 0};
        addBar(s, add(at, scaled(way, base)), add(at, add(scaled(way, top), {0, 0, h})), radiusM,
               radiusM, kPylonRgb);
    }
    const double armM = std::min(0.82 * h, h - radiusM);
    const Vec3d half{0.17 * h * c, 0.17 * h * sn, 0};
    addBar(s, add(sub(at, half), {0, 0, armM}), add(add(at, half), {0, 0, armM}), radiusM, radiusM,
           kPylonRgb);
}

void addBridge(LandmarkShape& s, double h, double yawRad) {
    const double radiusM = std::clamp(0.02 * h, 1.2, 2.5);
    const Vec3d half{12 * std::cos(yawRad), 12 * std::sin(yawRad), 0};
    addBar(s, scaled(half, -1), sub({0, 0, h}, half), radiusM, radiusM, kBridgeRgb);
    addBar(s, half, add(half, {0, 0, h}), radiusM, radiusM, kBridgeRgb);
    const double deckM = std::min(0.9 * h, h - radiusM);
    addBar(s, sub({0, 0, deckM}, half), add(half, {0, 0, deckM}), radiusM, radiusM, kBridgeRgb);
}

// Buildings, masts, stacks, tanks and pylons with QUANTITY > 1: the first stands at the place at
// full height, the others, lower, around it.
void addGroup(LandmarkShape& s, const Obstacle& o, double h, PositionHash& hash) {
    const int limit = o.kind == ObstacleKind::Pylon ? 2 : 4;
    const int count = std::clamp(o.quantity, 1, limit);
    const double aroundRad = kTwoPi * hash.next();
    double firstOuterM = 0;
    for (int i = 0; i < count; ++i) {
        const double memberM = i == 0 ? h : h * (0.7 + 0.25 * hash.next());
        const double yawRad = kTwoPi * hash.next();
        double widthM = 0, depthM = 0, radiusM = 0, outerM = 0;
        if (o.kind == ObstacleKind::Building) {
            const double base = 20 + 25 * std::clamp((memberM - 30) / 120, 0.0, 1.0);
            widthM = std::clamp(base * (0.8 + 0.4 * hash.next()), 20.0, 45.0);
            depthM = std::clamp(base * (0.8 + 0.4 * hash.next()), 20.0, 45.0);
            outerM = 0.5 * std::hypot(widthM, depthM);
        } else if (o.kind == ObstacleKind::Stack) {
            radiusM = outerM = std::clamp(0.045 * memberM, 2.5, 6.0);
        } else if (o.kind == ObstacleKind::Tank) {
            radiusM = outerM = std::clamp(0.25 * memberM, 8.0, 20.0);
        }
        if (i == 0) firstOuterM = outerM;

        Vec3d at{};
        if (i > 0) {
            double awayM = 1.3 * (firstOuterM + outerM);
            if (o.kind == ObstacleKind::Tower) awayM = 25;
            if (o.kind == ObstacleKind::Pylon) awayM = 0.5 * h;
            const double a = aroundRad + kTwoPi * (i - 1) / (count - 1);
            at = {awayM * std::sin(a), awayM * std::cos(a), 0};
        }

        switch (o.kind) {
        case ObstacleKind::Building: {
            const Rgb& rgb = kBuildingRgb[static_cast<int>(4 * hash.next())];
            const auto glow = static_cast<float>(0.35 + 0.65 * hash.next());
            addBox(s, at, widthM, depthM, yawRad, memberM, rgb, glow);
            break;
        }
        case ObstacleKind::Tower: {
            // Strobe-lit masts are not painted.
            const bool strobes =
                o.lighting == ObstacleLighting::White || o.lighting == ObstacleLighting::Dual;
            const double baseM = std::clamp(0.012 * memberM, 0.6, 2.0);
            addBar(s, at, add(at, {0, 0, memberM}), baseM, 0.45 * baseM,
                   strobes ? kMastGrey : kMastRed);
            break;
        }
        case ObstacleKind::Stack: addRound(s, at, radiusM, yawRad, memberM, kStackRgb); break;
        case ObstacleKind::Tank: addRound(s, at, radiusM, yawRad, memberM, kTankRgb); break;
        case ObstacleKind::Pylon: addPylon(s, at, memberM, yawRad); break;
        case ObstacleKind::Turbine:
        case ObstacleKind::Bridge:
        case ObstacleKind::Other: break;  // never grouped
        }
    }
}

float reachOf(const LandmarkShape& s) {
    double sq = 0;
    const auto take = [&sq](double e, double n) { sq = std::max(sq, e * e + n * n); };
    for (int i = 0; i < s.partCount; ++i) {
        const LandmarkPart& p = s.parts[static_cast<size_t>(i)];
        if (p.kind == LandmarkPart::Kind::Prism) {
            for (int k = 0; k < p.sides; ++k)
                take(p.eastM[static_cast<size_t>(k)], p.northM[static_cast<size_t>(k)]);
        } else {
            const BarRings r = barRings(p);
            for (size_t k = 0; k < 3; ++k) {
                take(r.a[k].x, r.a[k].y);
                take(r.b[k].x, r.b[k].y);
            }
        }
    }
    return static_cast<float>(std::sqrt(sq) + 0.01);  // past float rounding
}

// ---- meshes ------------------------------------------------------------------------------------

std::int16_t offsetUnits(double m) {
    const double v = std::clamp(m * kLandmarkOffsetPerM, -32767.0, 32767.0);
    return static_cast<std::int16_t>(v + std::copysign(0.5, v));
}

std::int8_t normalUnits(double v) {
    const double s = std::clamp(v * 127, -127.0, 127.0);
    return static_cast<std::int8_t>(s + std::copysign(0.5, s));
}

// Where one landmark stands: east, north and up in ECEF axes, from the cell's anchor.
struct Frame {
    Vec3d origin, east, north, up;
    Vec3d axes(const Vec3d& v) const {
        return {east.x * v.x + north.x * v.y + up.x * v.z,
                east.y * v.x + north.y * v.y + up.y * v.z,
                east.z * v.x + north.z * v.y + up.z * v.z};
    }
    std::array<float, 3> point(const Vec3d& v) const { return toArray(add(origin, axes(v))); }
};

// The corners of one part, each converted once and shared by its faces.
struct Corner {
    Vec3d enu;
    LandmarkVertex v;
};

// Writes the faces of one landmark into room already made in its mesh.
struct Writer {
    const Frame& frame;
    LandmarkVertex* verts;
    std::uint16_t* indices;
    std::uint16_t next;     // index of the next vertex
    LandmarkVertex same{};  // what the part's vertices share: height and colour

    void part(const LandmarkPart& p) {
        for (size_t i = 0; i < 3; ++i)
            same.rgba[i] = static_cast<std::uint8_t>(std::clamp(p.rgb[i], 0.0f, 1.0f) * 255 + 0.5f);
        same.rgba[3] = static_cast<std::uint8_t>(std::clamp(p.nightGlow, 0.0f, 1.0f) * 255 + 0.5f);
        same.normal[3] = p.kind == LandmarkPart::Kind::Bar && endsInPoint(p) ? 127 : 0;
    }

    void corner(Corner& c, const Vec3d& enu, const Vec3d& fromAxis) const {
        c.enu = enu;
        c.v = same;
        const std::array<float, 3> pos = frame.point(enu);
        const Vec3d off = frame.axes(fromAxis);
        std::copy(pos.begin(), pos.end(), c.v.posM);
        c.v.offset[0] = offsetUnits(off.x);
        c.v.offset[1] = offsetUnits(off.y);
        c.v.offset[2] = offsetUnits(off.z);
        c.v.offset[3] = offsetUnits(enu.z);
    }

    // A flat convex face, its corners counterclockwise from outside.
    void face(const Corner* const* c, int count) {
        const Vec3d& p0 = c[0]->enu;
        const Vec3d& p1 = c[1]->enu;
        const Vec3d& p2 = c[2]->enu;
        // The diagonals of a quad: sound even where one of its edges is very short.
        const Vec3d n =
            count == 4 ? cross(sub(p2, p0), sub(c[3]->enu, p1)) : cross(sub(p1, p0), sub(p2, p0));
        const Vec3d normal = frame.axes(unit(n));
        const std::int8_t packed[3] = {normalUnits(normal.x), normalUnits(normal.y),
                                       normalUnits(normal.z)};
        for (int i = 0; i < count; ++i, ++verts) {
            *verts = c[i]->v;
            std::copy(packed, packed + 3, verts->normal);
        }
        for (int i = 1; i + 1 < count; ++i) {
            *indices++ = next;
            *indices++ = static_cast<std::uint16_t>(next + i);
            *indices++ = static_cast<std::uint16_t>(next + i + 1);
        }
        next = static_cast<std::uint16_t>(next + count);
    }
};

void addPrismFaces(Writer& w, const LandmarkPart& p) {
    const int sides = p.sides;
    double ce = 0, cn = 0;
    for (int i = 0; i < sides; ++i) {
        ce += p.eastM[static_cast<size_t>(i)] / static_cast<double>(sides);
        cn += p.northM[static_cast<size_t>(i)] / static_cast<double>(sides);
    }
    Corner low[LandmarkPart::kMaxSides], high[LandmarkPart::kMaxSides];
    for (int i = 0; i < sides; ++i) {
        const auto k = static_cast<size_t>(i);
        const Vec3d out{p.eastM[k] - ce, p.northM[k] - cn, 0};
        w.corner(low[i], {p.eastM[k], p.northM[k], -kLandmarkSinkM}, out);
        w.corner(high[i], {p.eastM[k], p.northM[k], p.topM}, out);
    }
    const Corner* roof[LandmarkPart::kMaxSides];
    for (int i = 0; i < sides; ++i) {
        const int j = (i + 1) % sides;
        const Corner* side[4] = {&low[i], &low[j], &high[j], &high[i]};
        w.face(side, 4);
        roof[i] = &high[i];
    }
    w.face(roof, sides);
}

void addBarFaces(Writer& w, const LandmarkPart& p) {
    const BarRings r = barRings(p);
    const Vec3d a = toVec(p.aM);
    const auto fromAxis = [&](const Vec3d& v) {
        const Vec3d d = sub(v, a);
        return sub(d, scaled(r.axis, dot(d, r.axis)));
    };
    Corner low[3], high[3];
    for (int i = 0; i < 3; ++i) {
        const auto k = static_cast<size_t>(i);
        w.corner(low[i], r.a[k], fromAxis(r.a[k]));
        w.corner(high[i], r.b[k], fromAxis(r.b[k]));
    }
    const bool point = endsInPoint(p);  // the three corners at b are one place
    for (int i = 0; i < 3; ++i) {
        const int j = (i + 1) % 3;
        const Corner* side[4] = {&low[i], &low[j], &high[j], &high[i]};
        w.face(side, point ? 3 : 4);
    }
    if (!point) {
        const Corner* end[3] = {&high[0], &high[1], &high[2]};
        w.face(end, 3);
    }
    if (!r.grounded) {
        const Corner* start[3] = {&low[0], &low[2], &low[1]};
        w.face(start, 3);
    }
}

// The sphere around the finished mesh's vertices.
void boundMesh(LandmarkMesh& mesh) {
    if (mesh.verts.empty()) return;
    float lo[3], hi[3];
    std::copy(mesh.verts[0].posM, mesh.verts[0].posM + 3, lo);
    std::copy(mesh.verts[0].posM, mesh.verts[0].posM + 3, hi);
    for (const LandmarkVertex& v : mesh.verts) {
        for (int i = 0; i < 3; ++i) {
            lo[i] = std::min(lo[i], v.posM[i]);
            hi[i] = std::max(hi[i], v.posM[i]);
        }
    }
    for (size_t i = 0; i < 3; ++i) mesh.centerM[i] = 0.5f * (lo[i] + hi[i]);
    float sq = 0;
    for (const LandmarkVertex& v : mesh.verts) {
        const float x = v.posM[0] - mesh.centerM[0], y = v.posM[1] - mesh.centerM[1],
                    z = v.posM[2] - mesh.centerM[2];
        sq = std::max(sq, x * x + y * y + z * z);
    }
    mesh.radiusM = std::sqrt(sq) + 0.01f;  // past float rounding
}

// ---- runways -----------------------------------------------------------------------------------

// Flat metres east and north of the obstacle.
struct Around {
    double latDeg, lonDeg, mPerDegEast;
    explicit Around(const Obstacle& o)
        : latDeg(o.latDeg), lonDeg(o.lonDeg), mPerDegEast(kMPerDeg * std::cos(degToRad(o.latDeg))) {
    }
    Vec3d at(double lat, double lon) const {
        return {wrap180(lon - lonDeg) * mPerDegEast, (lat - latDeg) * kMPerDeg, 0};
    }
};

// From the origin to the segment a -> b, seen from above.
double distToSegmentM(const Vec3d& a, const Vec3d& b) {
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double sq = dx * dx + dy * dy;
    const double t = sq > 0 ? std::clamp(-(a.x * dx + a.y * dy) / sq, 0.0, 1.0) : 0.0;
    return std::hypot(a.x + t * dx, a.y + t * dy);
}

// ---- collisions --------------------------------------------------------------------------------

// No part of the aircraft is farther than this from its reference point, however it is turned.
double aircraftReachM(const traffic::AircraftShape& s) {
    return std::fabs(static_cast<double>(s.midXM)) + 0.5 * s.lengthM + 0.5 * s.spanM;
}

// Cyrus-Beck: is part of the capsule's segment inside the prism, its walls and roof pushed out by
// the capsule's radius? No floor: the ground is the flight model's.
bool prismTouched(const LandmarkPart& p, const traffic::Capsule& c) {
    double t0 = 0, t1 = 1;
    // Keeps where f(t) = fa + t (fb - fa) <= 0; false when nothing is left.
    const auto clip = [&](double fa, double fb) {
        if (fa > 0 && fb > 0) return false;
        if (fa > 0)
            t0 = std::max(t0, fa / (fa - fb));
        else if (fb > 0)
            t1 = std::min(t1, fa / (fa - fb));
        return t0 <= t1;
    };
    if (!clip(c.aM.z - p.topM - c.radiusM, c.bM.z - p.topM - c.radiusM)) return false;
    for (int i = 0; i < p.sides; ++i) {
        const auto k = static_cast<size_t>(i), j = static_cast<size_t>((i + 1) % p.sides);
        const double dx = p.eastM[j] - p.eastM[k], dy = p.northM[j] - p.northM[k];
        const double len = std::hypot(dx, dy);
        if (len <= 0) continue;
        const double nx = dy / len, ny = -dx / len;  // outward
        const auto f = [&](const Vec3d& v) {
            return nx * (v.x - p.eastM[k]) + ny * (v.y - p.northM[k]) - c.radiusM;
        };
        if (!clip(f(c.aM), f(c.bM))) return false;
    }
    return true;
}

bool partTouched(const LandmarkPart& p, const traffic::Capsule& c) {
    if (p.kind == LandmarkPart::Kind::Prism) return prismTouched(p, c);
    // 0.8 of the mean radius: between the three flat sides and the corners.
    return traffic::capsulesTouch(
        c, {toVec(p.aM), toVec(p.bM), 0.4 * (static_cast<double>(p.aRadiusM) + p.bRadiusM)});
}

}  // namespace

LandmarkShape landmarkShape(const Obstacle& o) {
    PositionHash hash(o, 0);
    const double h = std::max(ftToM(o.heightAglFt), kMinHeightM);
    LandmarkShape s;
    s.heightM = static_cast<float>(h);
    s.topLightM = static_cast<float>(h + 2);
    switch (o.kind) {
    case ObstacleKind::Turbine:
        addTurbine(s, h, hash);
        s.topLightM = static_cast<float>(h - 0.38 * h + 0.03 * h + 2);
        break;
    case ObstacleKind::Bridge: addBridge(s, h, kTwoPi * hash.next()); break;
    case ObstacleKind::Other: {
        const double yawRad = kTwoPi * hash.next();
        const double widthM = 10 + 4 * hash.next();
        addBox(s, {}, widthM, widthM, yawRad, h, kOtherRgb);
        break;
    }
    case ObstacleKind::Building:
    case ObstacleKind::Tower:
    case ObstacleKind::Pylon:
    case ObstacleKind::Stack:
    case ObstacleKind::Tank: addGroup(s, o, h, hash); break;
    }
    s.reachM = reachOf(s);
    return s;
}

int LandmarkCell::triangles() const {
    int n = 0;
    for (const LandmarkMesh& m : meshes) n += m.triangles();
    return n;
}

void buildLandmarkCell(const std::vector<const Obstacle*>& obstacles, LandmarkKinds kinds,
                       const TerrainQuery& terrain, LandmarkCell& out) {
    out.anchor = {};
    out.lights.clear();
    out.grounds.clear();
    size_t used = 0;  // meshes filled; the vectors of the ones from last time are used again
    if (!obstacles.empty()) {
        // The middle of the 0.25 degree cell, counted as ObstacleDb counts its cells.
        const auto middle = [](double deg, double minDeg) {
            const double index = std::floor((deg - minDeg) / ObstacleDb::kCellDeg);
            return minDeg + (index + 0.5) * ObstacleDb::kCellDeg;
        };
        out.anchor = geodeticToEcef(
            {middle(obstacles[0]->latDeg, -90), middle(obstacles[0]->lonDeg, -180), 0});
    }
    for (const Obstacle* o : obstacles) {
        if (!(kinds & landmarkBit(o->kind))) continue;
        const LandmarkShape shape = landmarkShape(*o);
        int verts = 0, triangles = 0;
        for (int i = 0; i < shape.partCount; ++i) {
            const PartSize size = partSize(shape.parts[static_cast<size_t>(i)]);
            verts += size.verts;
            triangles += size.triangles;
        }
        if (used == 0 || out.meshes[used - 1].triangles() + triangles > kMaxLandmarkTriangles) {
            if (used == out.meshes.size()) out.meshes.emplace_back();
            LandmarkMesh& fresh = out.meshes[used++];
            fresh.verts.clear();
            fresh.indices.clear();
            fresh.centerM = {};
            fresh.radiusM = fresh.maxHeightM = 0;
        }
        LandmarkMesh& mesh = out.meshes[used - 1];
        mesh.maxHeightM = std::max(mesh.maxHeightM, shape.heightM);

        const float groundM = terrain.elevationM(o->latDeg, o->lonDeg);
        out.grounds.push_back({o->latDeg, o->lonDeg, groundM});
        const Ecef at = geodeticToEcef({o->latDeg, o->lonDeg, groundM});
        const Mat3d ned = nedToEcef(o->latDeg, o->lonDeg);
        const Frame frame{{at.x - out.anchor.x, at.y - out.anchor.y, at.z - out.anchor.z},
                          {ned.m[0][1], ned.m[1][1], ned.m[2][1]},
                          {ned.m[0][0], ned.m[1][0], ned.m[2][0]},
                          {-ned.m[0][2], -ned.m[1][2], -ned.m[2][2]}};
        const size_t oldVerts = mesh.verts.size(), oldIndices = mesh.indices.size();
        mesh.verts.resize(oldVerts + static_cast<size_t>(verts));
        mesh.indices.resize(oldIndices + static_cast<size_t>(3 * triangles));
        Writer writer{frame, mesh.verts.data() + oldVerts, mesh.indices.data() + oldIndices,
                      static_cast<std::uint16_t>(oldVerts)};
        writer.same.heightM = shape.heightM;
        for (int i = 0; i < shape.partCount; ++i) {
            const LandmarkPart& part = shape.parts[static_cast<size_t>(i)];
            writer.part(part);
            if (part.kind == LandmarkPart::Kind::Prism)
                addPrismFaces(writer, part);
            else
                addBarFaces(writer, part);
        }

        const LandmarkLighting lighting = landmarkLighting(*o, shape);
        for (int i = 0; i < lighting.count; ++i) {
            LandmarkLight light = lighting.lights[static_cast<size_t>(i)];
            light.posM = frame.point({0, 0, lighting.upM[static_cast<size_t>(i)]});
            out.lights.push_back(light);
        }
    }
    out.meshes.resize(used);
    for (LandmarkMesh& mesh : out.meshes) boundMesh(mesh);
}

LandmarkLighting landmarkLighting(const Obstacle& o, const LandmarkShape& shape) {
    // FAA practice: a structure over 200 ft is lit; over 350 ft, a mast or stack halfway up too.
    constexpr float kLitHeightM = 61, kMidLightHeightM = 107;
    LandmarkLighting out;
    PositionHash hash(o, 1);
    const auto phase = static_cast<float>(hash.next());
    const bool tall = shape.heightM >= kLitHeightM;
    const LandmarkLightMode red = tall ? LandmarkLightMode::RedBlink : LandmarkLightMode::RedSteady;
    const auto put = [&](LandmarkLightMode mode, float upM, bool byDay, bool byNight) {
        const auto i = static_cast<size_t>(out.count++);
        out.lights[i] = {{}, mode, phase, byDay, byNight};
        out.upM[i] = upM;
    };
    bool redAtNight = false;
    switch (o.lighting) {
    case ObstacleLighting::None: break;
    case ObstacleLighting::Red:
        put(red, shape.topLightM, false, true);
        redAtNight = true;
        break;
    case ObstacleLighting::White:
        put(LandmarkLightMode::WhiteFlash, shape.topLightM, true, true);
        break;
    case ObstacleLighting::Dual:
        put(LandmarkLightMode::WhiteFlash, shape.topLightM, true, false);
        put(LandmarkLightMode::RedBlink, shape.topLightM, false, true);
        redAtNight = true;
        break;
    case ObstacleLighting::Unknown:
        if (tall) {
            put(red, shape.topLightM, false, true);
            redAtNight = true;
        }
        break;
    }
    const bool needle = o.kind == ObstacleKind::Tower || o.kind == ObstacleKind::Stack;
    if (redAtNight && needle && shape.heightM >= kMidLightHeightM)
        put(LandmarkLightMode::RedSteady, 0.5f * shape.heightM, false, true);
    return out;
}

namespace {

bool hasGlideslope(const Runway& r) {
    return r.ils && r.ils->hasGs;
}

}  // namespace

bool clearOfRunways(const Obstacle& o, const LandmarkShape& shape, const Airport& airport) {
    const Around around(o);
    const double reach = shape.reachM;
    const double approachM = nmToM(kLandmarkApproachNm);
    const double slope = std::tan(degToRad(kLandmarkApproachSlopeDeg));
    for (const Runway& r : airport.runways) {
        const bool glideslope = hasGlideslope(r);
        const double farM = glideslope ? nmToM(kLandmarkIlsNm) : approachM;
        const Vec3d thr = around.at(r.thrLatDeg, r.thrLonDeg);
        const Vec3d start = around.at(r.startLatDeg, r.startLonDeg);
        const Vec3d end = around.at(r.endLatDeg, r.endLonDeg);
        const double lengthM = std::hypot(end.x - start.x, end.y - start.y);
        if (std::hypot(thr.x, thr.y) - reach > farM + lengthM + 1000) continue;

        const double halfM = std::max(0.5 * ftToM(r.widthFt), 10.0);
        if (distToSegmentM(start, end) - halfM - reach < kLandmarkRunwayClearM) return false;

        if (lengthM <= 0) continue;
        const double ux = (end.x - start.x) / lengthM, uy = (end.y - start.y) / lengthM;
        // The obstacle from the threshold: before it (against the landing direction) and aside.
        const double alongM = thr.x * ux + thr.y * uy;
        const double asideM = std::fabs(thr.x * uy - thr.y * ux);
        if (asideM - reach > kLandmarkApproachHalfWidthM || alongM + reach < 0 ||
            alongM - reach > farM)
            continue;
        const double nearestM = std::max(alongM - reach, 0.0);
        const auto above = [&](double rise) {
            return o.topMslFt > r.thrElevFt + mToFt(nearestM * rise);
        };
        if (nearestM <= approachM && above(slope)) return false;
        if (glideslope) {
            const double gsDeg = r.ils->gsAngleDeg > 0 ? r.ils->gsAngleDeg : 3.0;
            if (above(std::tan(degToRad(gsDeg - kLandmarkIlsBelowDeg)))) return false;
        }
    }
    for (const Taxiway& t : airport.taxiways) {
        for (size_t i = 1; i < t.points.size(); ++i) {
            const Vec3d a = around.at(t.points[i - 1].latDeg, t.points[i - 1].lonDeg);
            const Vec3d b = around.at(t.points[i].latDeg, t.points[i].lonDeg);
            if (distToSegmentM(a, b) - 0.5 * t.widthM - reach < kLandmarkRunwayClearM) return false;
        }
    }
    return true;
}

std::size_t removeNearRunways(ObstacleDb& db, const NavDatabase& nav) {
    if (db.empty()) return 0;
    const auto start = std::chrono::steady_clock::now();
    // Obstacles are looked for within kAroundM of an airport, farther where a glideslope reaches
    // farther from one of its thresholds. No airport farther than kSearchM from all can matter.
    constexpr double kAroundM = 12000, kSearchM = 28000;
    std::vector<const Obstacle*> near, gone;
    db.inBox(-91, -181, 91, 181, near);
    double south = 90, west = 180, north = -90, east = -180;
    for (const Obstacle* o : near) {
        south = std::min(south, o->latDeg);
        north = std::max(north, o->latDeg);
        west = std::min(west, o->lonDeg);
        east = std::max(east, o->lonDeg);
    }
    const double marginDeg = kSearchM / kMPerDeg;
    const double highestDeg = std::min(std::max(std::fabs(south), std::fabs(north)), 89.0);
    const double marginLonDeg = marginDeg / std::max(std::cos(degToRad(highestDeg)), 0.1);
    for (const Airport* airport : nav.airportsInBox(south - marginDeg, west - marginLonDeg,
                                                    north + marginDeg, east + marginLonDeg)) {
        double aroundM = kAroundM;
        for (const Runway& r : airport->runways) {
            if (!hasGlideslope(r)) continue;
            const double thrM =
                greatCircleDistM(airport->latDeg, airport->lonDeg, r.thrLatDeg, r.thrLonDeg);
            aroundM = std::max(aroundM, thrM + nmToM(kLandmarkIlsNm) + 1000);
        }
        const double latDeg = aroundM / kMPerDeg;
        const double lonDeg = latDeg / std::max(std::cos(degToRad(airport->latDeg)), 0.1);
        db.inBox(airport->latDeg - latDeg, airport->lonDeg - lonDeg, airport->latDeg + latDeg,
                 airport->lonDeg + lonDeg, near);
        for (const Obstacle* o : near)
            if (!clearOfRunways(*o, landmarkShape(*o), *airport)) gone.push_back(o);
    }
    const std::size_t removed = db.remove(gone);  // counts one listed twice once
    const std::chrono::duration<double, std::milli> took = std::chrono::steady_clock::now() - start;
    LOG_INFO("obstacles: %zu near runways left out, %.1f ms", removed, took.count());
    return removed;
}

bool landmarkHit(const Obstacle& o, const LandmarkShape& shape, double groundMslM,
                 const traffic::TrafficPose& prev, const traffic::TrafficPose& cur,
                 const traffic::AircraftShape& aircraft) {
    const Around around(o);
    const auto place = [&](const traffic::TrafficPose& p) {
        Vec3d v = around.at(p.latDeg, p.lonDeg);
        v.z = ftToM(p.altMslFt) - groundMslM;
        return v;
    };
    const Vec3d from = place(prev), to = place(cur);
    const double reach = aircraftReachM(aircraft);
    if (std::min(from.z, to.z) - reach > shape.heightM) return false;
    if (distToSegmentM(from, to) > shape.reachM + reach) return false;

    auto a = traffic::aircraftCapsules(prev, aircraft);
    auto b = traffic::aircraftCapsules(cur, aircraft);
    double movedSq = 0;
    for (size_t i = 0; i < a.size(); ++i) {
        a[i].aM = add(a[i].aM, from);
        a[i].bM = add(a[i].bM, from);
        b[i].aM = add(b[i].aM, to);
        b[i].bM = add(b[i].bM, to);
        const Vec3d da = sub(b[i].aM, a[i].aM), db = sub(b[i].bM, a[i].bM);
        movedSq = std::max({movedSq, dot(da, da), dot(db, db)});
    }
    constexpr double kStepM = 0.5;
    constexpr double kMaxSteps = 256;
    const int steps =
        static_cast<int>(std::clamp(std::ceil(std::sqrt(movedSq) / kStepM), 1.0, kMaxSteps));
    for (int k = 0; k <= steps; ++k) {
        const double t = static_cast<double>(k) / steps;
        for (size_t i = 0; i < a.size(); ++i) {
            const traffic::Capsule c{add(a[i].aM, scaled(sub(b[i].aM, a[i].aM), t)),
                                     add(a[i].bM, scaled(sub(b[i].bM, a[i].bM), t)), a[i].radiusM};
            for (int j = 0; j < shape.partCount; ++j)
                if (partTouched(shape.parts[static_cast<size_t>(j)], c)) return true;
        }
    }
    return false;
}

void SolidLandmarks::configure(const ObstacleDb* db, LandmarkKinds kinds) {
    db_ = db;
    kinds_ = kinds;
    // More than any box of a refresh holds, so update() does not allocate.
    constexpr std::size_t kScratch = 4096;
    if (db_) scratch_.reserve(std::min(db_->size(), kScratch));
    reset();
}

void SolidLandmarks::reset() {
    nearCount_ = 0;
    haveNear_ = havePrev_ = false;
}

void SolidLandmarks::refresh(const traffic::TrafficPose& now) {
    // No landmark's shape reaches this far from its place; an aircraft, not this far from its own.
    constexpr double kMaxReachM = 300, kAircraftReachM = 40, kMinRefreshM = 5;
    const double boxM = kNearM + kRefreshM + kMaxReachM;
    const double latDeg = boxM / kMPerDeg;
    const double mPerDegEast = kMPerDeg * std::max(std::cos(degToRad(now.latDeg)), 0.1);
    const double lonDeg = boxM / mPerDegEast;
    db_->inBox(now.latDeg - latDeg, now.lonDeg - lonDeg, now.latDeg + latDeg, now.lonDeg + lonDeg,
               scratch_);

    std::array<double, kMaxNear> edgeM{};  // of near_, nearest first
    nearCount_ = 0;
    for (const Obstacle* o : scratch_) {
        if (!(kinds_ & landmarkBit(o->kind))) continue;
        const double distM = std::hypot((o->latDeg - now.latDeg) * kMPerDeg,
                                        wrap180(o->lonDeg - now.lonDeg) * mPerDegEast);
        const double worstM = nearCount_ == kMaxNear ? edgeM[kMaxNear - 1] : kNearM + kRefreshM;
        if (distM - kMaxReachM > worstM) continue;
        const LandmarkShape shape = landmarkShape(*o);
        const double edge = distM - shape.reachM;
        if (edge > worstM) continue;
        int i = std::min(nearCount_, kMaxNear - 1);
        for (; i > 0 && edgeM[static_cast<size_t>(i - 1)] > edge; --i) {
            edgeM[static_cast<size_t>(i)] = edgeM[static_cast<size_t>(i - 1)];
            near_[static_cast<size_t>(i)] = near_[static_cast<size_t>(i - 1)];
        }
        edgeM[static_cast<size_t>(i)] = edge;
        near_[static_cast<size_t>(i)] = {o, shape};
        nearCount_ = std::min(nearCount_ + 1, kMaxNear);
    }
    haveNear_ = true;
    nearLatDeg_ = now.latDeg;
    nearLonDeg_ = now.lonDeg;
    // A full list leaves some out: among many (a downtown) look again before one can be reached.
    refreshAtM_ = nearCount_ < kMaxNear
                      ? kRefreshM
                      : std::clamp(edgeM[kMaxNear - 1] - kAircraftReachM, kMinRefreshM, kRefreshM);
}

const Obstacle* SolidLandmarks::update(const traffic::TrafficPose& now,
                                       const traffic::AircraftShape& aircraft,
                                       const TerrainQuery& terrain) {
    if (!active()) return nullptr;
    const double mPerDegEast = kMPerDeg * std::cos(degToRad(now.latDeg));
    const auto distM = [&](double lat, double lon) {
        return std::hypot((lat - now.latDeg) * kMPerDeg, wrap180(lon - now.lonDeg) * mPerDegEast);
    };
    if (!haveNear_ || distM(nearLatDeg_, nearLonDeg_) > refreshAtM_) refresh(now);
    if (!havePrev_) {
        prev_ = now;
        havePrev_ = true;
        return nullptr;
    }
    const traffic::TrafficPose prev = prev_;
    prev_ = now;

    const double movedM = distM(prev.latDeg, prev.lonDeg);
    const double reach = aircraftReachM(aircraft);
    const double lowM = ftToM(std::min(prev.altMslFt, now.altMslFt)) - reach;
    for (int i = 0; i < nearCount_; ++i) {
        const Near& n = near_[static_cast<size_t>(i)];
        const Obstacle& o = *n.obstacle;
        if (distM(o.latDeg, o.lonDeg) > n.shape.reachM + reach + movedM) continue;
        // High above the file's top needs no look at the ground; the margin covers terrain that
        // differs from the file's ground.
        constexpr double kGroundSlackM = 300;
        if (lowM > ftToM(o.topMslFt) + kGroundSlackM) continue;
        const double groundM = terrain.elevationM(o.latDeg, o.lonDeg);
        if (landmarkHit(o, n.shape, groundM, prev, now, aircraft)) return &o;
    }
    return nullptr;
}

}  // namespace fsim::world

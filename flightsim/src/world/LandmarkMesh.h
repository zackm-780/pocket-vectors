#pragma once
// W9b: landmarks, the shapes that stand for the pack's obstacles (world/ObstacleDb.h): skylines,
// masts, wind turbines. landmarkShape() makes one from an obstacle; the mesh that is drawn
// (buildLandmarkCell) and the parts that are hit (SolidLandmarks) both come from it, so what is
// drawn is what is solid. Pure logic, no GL. world/Landmarks.h draws it.

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "core/Geo.h"
#include "core/NavDatabase.h"
#include "core/TerrainQuery.h"
#include "traffic/Collision.h"
#include "world/ObstacleDb.h"

namespace fsim::world {

// ---- kinds -------------------------------------------------------------------------------------

using LandmarkKinds = unsigned;  // a set of landmarkBit()s
constexpr LandmarkKinds landmarkBit(ObstacleKind k) {
    return 1u << static_cast<unsigned>(k);
}
constexpr LandmarkKinds kAllLandmarks = 0xffu;
constexpr LandmarkKinds kBasicLandmarks =  // graphics LOW
    landmarkBit(ObstacleKind::Building) | landmarkBit(ObstacleKind::Tower);

// ---- shapes ------------------------------------------------------------------------------------

// One closed convex piece, in metres east, north and up from the obstacle's place on the ground.
struct LandmarkPart {
    enum class Kind : std::uint8_t {
        Prism,  // upright, flat roof: `sides` corners, from the ground up to topM
        Bar     // three-sided, from a to b, tapered; to a point at b when bRadiusM is 0
    };
    static constexpr int kMaxSides = 6;
    Kind kind = Kind::Prism;
    int sides = 0;                                   // Prism: 4 or 6
    std::array<float, kMaxSides> eastM{}, northM{};  // Prism: counterclockwise from above
    float topM = 0;                                  // Prism
    std::array<float, 3> aM{}, bM{};                 // Bar
    float aRadiusM = 0, bRadiusM = 0;                // Bar: axis to edge, at each end
    std::array<float, 3> rgb{};
    float nightGlow = 0;  // 0..1: how much its own light shows at night (windows)
};

struct LandmarkShape {
    static constexpr int kMaxParts = 12;
    std::array<LandmarkPart, kMaxParts> parts{};
    int partCount = 0;
    float heightM = 0;    // the obstacle's height; no part is higher
    float reachM = 0;     // no part is farther than this from the obstacle's place, seen from above
    float topLightM = 0;  // height of the light at the top, clear of the parts under it
};

// Sizes, turn and colours come from the kind, the height and a hash of the position: the same for
// the same obstacle, always.
LandmarkShape landmarkShape(const Obstacle& obstacle);

// ---- meshes ------------------------------------------------------------------------------------

constexpr double kLandmarkSinkM = 5.0;       // the parts reach this far below the ground
constexpr int kMaxLandmarkTriangles = 6000;  // in one mesh

struct LandmarkVertex {  // 32 bytes
    float posM[3];       // from the mesh anchor, ECEF axes
    float heightM;       // of the whole landmark: far away, small ones are left out by it
    // In kLandmarkOffsetPerM ths of a metre. xyz: from the axis of its part, ECEF axes, so that a
    // thin part can be drawn wider far away. w: above the landmark's ground.
    std::int16_t offset[4];
    // ECEF axes, times 127. w: 127 on a part that ends in a point, so that far away its thick end
    // can be drawn wider than other parts, or most of it would fall between the pixels.
    std::int8_t normal[4];
    std::uint8_t rgba[4];  // a: nightGlow
};
constexpr float kLandmarkOffsetPerM = 32.0f;

struct LandmarkMesh {
    std::vector<LandmarkVertex> verts;
    std::vector<std::uint16_t> indices;  // triangles, counterclockwise from outside
    // For culling: a sphere around the vertices (centre from the anchor, ECEF axes) and the highest
    // landmark in it.
    std::array<float, 3> centerM{};
    float radiusM = 0;
    float maxHeightM = 0;
    int triangles() const { return static_cast<int>(indices.size() / 3); }
};

enum class LandmarkLightMode : std::uint8_t { RedSteady, RedBlink, WhiteFlash };
struct LandmarkLight {
    std::array<float, 3> posM{};  // from the cell's anchor, ECEF axes
    LandmarkLightMode mode = LandmarkLightMode::RedSteady;
    float phase = 0;  // 0..1 of its period, by position
    bool byDay = false, byNight = true;
};

// What one 0.25 degree cell shows.
struct LandmarkCell {
    Ecef anchor;
    std::vector<LandmarkMesh> meshes;  // each up to kMaxLandmarkTriangles; no landmark is split
    std::vector<LandmarkLight> lights;
    struct Ground {  // one per landmark drawn: the ground it was put on
        double latDeg = 0, lonDeg = 0;
        float elevM = 0;
    };
    std::vector<Ground> grounds;
    int triangles() const;
};

// Builds the meshes and lights of `obstacles` that are of `kinds`, on the terrain as it is loaded
// now. Replaces `out` and keeps its capacity.
void buildLandmarkCell(const std::vector<const Obstacle*>& obstacles, LandmarkKinds kinds,
                       const TerrainQuery& terrain, LandmarkCell& out);

// The lights of one landmark, without positions: how many, and what each does. The first is at
// topLightM; a second one, on tall masts and stacks, at half the height.
struct LandmarkLighting {
    std::array<LandmarkLight, 3> lights{};
    std::array<float, 3> upM{};
    int count = 0;
};
LandmarkLighting landmarkLighting(const Obstacle& obstacle, const LandmarkShape& shape);

// ---- clear of runways --------------------------------------------------------------------------

constexpr double kLandmarkRunwayClearM = 60.0;         // from a runway's or taxiway's edge
constexpr double kLandmarkApproachSlopeDeg = 2.0;      // from the threshold up ...
constexpr double kLandmarkApproachNm = 2.0;            // ... over the last miles ...
constexpr double kLandmarkApproachHalfWidthM = 150.0;  // ... beside the extended centerline
constexpr double kLandmarkIlsNm = 10.0;                // with a glideslope, that far out ...
constexpr double kLandmarkIlsBelowDeg = 0.7;           // ... up to full scale below it

// False when the obstacle, as drawn, is within kLandmarkRunwayClearM of a runway or taxiway, or
// reaches above the approach slope of a landing direction. The FAA's positions can be off by tens
// of metres, so one there would be a trap. Where an ILS has a glideslope, also when it reaches
// above the line kLandmarkIlsBelowDeg under it in the last kLandmarkIlsNm: the game makes up ILS
// approaches where there is none, and a coupled approach must not end on a landmark.
bool clearOfRunways(const Obstacle& obstacle, const LandmarkShape& shape, const Airport& airport);

// Takes every obstacle that isn't clear out of the db, so that drawing and collisions agree about
// it. Once, after loading. Returns how many went.
std::size_t removeNearRunways(ObstacleDb& db, const NavDatabase& nav);

// ---- collisions --------------------------------------------------------------------------------

// Whether the aircraft touches the landmark (standing on groundMslM) on its way from prev to cur.
// No allocation.
bool landmarkHit(const Obstacle& obstacle, const LandmarkShape& shape, double groundMslM,
                 const traffic::TrafficPose& prev, const traffic::TrafficPose& cur,
                 const traffic::AircraftShape& aircraft);

// The landmarks an aircraft can fly into: the nearest kMaxNear within kNearM, looked up again
// after every kRefreshM flown, sooner where more than kMaxNear stand close by.
class SolidLandmarks {
public:
    static constexpr int kMaxNear = 8;
    static constexpr double kNearM = 500.0;
    static constexpr double kRefreshM = 100.0;

    // db may be nullptr (nothing is solid). It must outlive this or be replaced. `kinds`: those
    // that are drawn.
    void configure(const ObstacleDb* db, LandmarkKinds kinds);
    // A new flight: the next update() only takes the pose.
    void reset();
    // Once per sim step, with where the aircraft is now: the obstacle it touched since the last
    // step, or nullptr. No allocation once warm.
    const Obstacle* update(const traffic::TrafficPose& now, const traffic::AircraftShape& aircraft,
                           const TerrainQuery& terrain);
    int nearCount() const { return nearCount_; }
    bool active() const { return db_ && !db_->empty(); }  // anything to hit at all

private:
    void refresh(const traffic::TrafficPose& now);

    struct Near {
        const Obstacle* obstacle = nullptr;
        LandmarkShape shape;
    };
    const ObstacleDb* db_ = nullptr;
    LandmarkKinds kinds_ = kAllLandmarks;
    std::array<Near, kMaxNear> near_{};
    int nearCount_ = 0;
    bool haveNear_ = false, havePrev_ = false;
    double nearLatDeg_ = 0, nearLonDeg_ = 0;  // where the list was made
    double refreshAtM_ = kRefreshM;           // flown from there before the next look
    traffic::TrafficPose prev_;
    std::vector<const Obstacle*> scratch_;
};

}  // namespace fsim::world

#pragma once
// A3: what the player can hit (TRAFFIC.md section 8): two capsules for each aircraft, one along the
// fuselage and one along the wing, swept from the last pose to this one. Logic only.

#include <cstdint>

#include "core/AircraftProfile.h"
#include "core/Geo.h"
#include "traffic/TrafficTypes.h"

namespace fsim::traffic {

class TrafficSystem;

// The capsules' share of the real size, so that what looks like a near miss is one.
constexpr double kShapeScale = 0.9;

// The size of an aircraft as its external model is drawn. Builds that model: allocates, so only at
// a flight's start.
AircraftShape aircraftShape(const AircraftProfile& profile);

struct Capsule {
    Vec3d aM, bM;  // the ends of the segment: x east, y north, z up
    double radiusM = 0;
};
bool capsulesTouch(const Capsule& a, const Capsule& b);

// Whether aircraft A and B touch while each goes from its prev pose to its cur pose. Both on the
// ground (cur): their height difference is ignored. No allocation.
bool sweptHit(const TrafficPose& prevA, const TrafficPose& curA, const TrafficPose& prevB,
              const TrafficPose& curB, const AircraftShape& shapeA, const AircraftShape& shapeB);

enum class HitKind : std::uint8_t { None, Midair, OnGround, Parked };
const char* hitReason(HitKind k);  // the crash reason

struct Hit {
    HitKind kind = HitKind::None;
    int slot = -1;  // in TrafficSystem::aircraft()
};

TrafficPose poseOf(const PlayerView& p);

// The first aircraft of the pool the player touches between prev and cur, against that aircraft
// from its prev to its cur pose.
Hit playerHit(const TrafficSystem& traffic, const AircraftShape& playerShape,
              const PlayerView& prev, const PlayerView& cur);

}  // namespace fsim::traffic

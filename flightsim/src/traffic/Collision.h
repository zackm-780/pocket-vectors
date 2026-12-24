#pragma once
// A3: what the player can hit (TRAFFIC.md section 8): two capsules for each aircraft, one along the
// fuselage and one along the wing, swept from the last pose to this one. Logic only.

#include <array>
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

// W9b: the fuselage and the wing of an aircraft in this pose, from its reference point.
std::array<Capsule, 2> aircraftCapsules(const TrafficPose& pose, const AircraftShape& shape);

// Whether aircraft A and B touch while each goes from its prev pose to its cur pose. Both on the
// ground (cur): their height difference is ignored. On a hit, atShare gets how far along that way
// (0..1, to a substep) they first touch. No allocation.
bool sweptHit(const TrafficPose& prevA, const TrafficPose& curA, const TrafficPose& prevB,
              const TrafficPose& curB, const AircraftShape& shapeA, const AircraftShape& shapeB,
              double* atShare = nullptr);

enum class HitKind : std::uint8_t { None, Midair, OnGround, Parked };
const char* hitReason(HitKind k);  // the crash reason

struct Hit {
    HitKind kind = HitKind::None;
    int slot = -1;       // in TrafficSystem::aircraft(); -1 for a parked one too
    double atShare = 0;  // of the traffic tick: TrafficSystem::pose(slot, atShare) is the contact
    // A6: the parked one, traffic.parked(parkedGroup).aircraft[parkedIndex]: its pose is where.
    int parkedGroup = -1, parkedIndex = -1;
};

TrafficPose poseOf(const PlayerView& p);

// The first aircraft of the pool the player touches going from prev to cur, while that aircraft
// goes from pose(slot, fromAlpha) to pose(slot, toAlpha): the same part of the tick. Then the
// first of the parked, which stand still.
Hit playerHit(const TrafficSystem& traffic, const AircraftShape& playerShape,
              const PlayerView& prev, const PlayerView& cur, double fromAlpha = 0,
              double toAlpha = 1);

}  // namespace fsim::traffic

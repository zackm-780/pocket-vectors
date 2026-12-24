#pragma once
// A6: the aircraft that stand at the airports (TRAFFIC.md section 4). They are not in the pool:
// they never move, make no events and are drawn as one mesh for each airport. Logic only.

#include <array>
#include <cstdint>

#include "traffic/TrafficTypes.h"

namespace fsim::traffic {

constexpr int kMaxParked = 24;             // standing aircraft at an airport
constexpr int kMaxParkedTriangles = 8000;  // of all of them together
constexpr int kMaxParkedGroups = 4;        // airports

struct ParkedAircraft {  // one that stands on its spot: for the renderer and the hit test
    int typeIndex = -1;
    TrafficPose pose;  // gear down, on the ground, standing still
    int paint = 0;     // which of the paint schemes, any number >= 0
};

struct ParkedGroup {                              // one airport's
    double latDeg = 0, lonDeg = 0, altMslFt = 0;  // its middle: the anchor of the merged mesh
    float radiusM = 0;                            // around it: all of them
    std::uint32_t revision = 0;                   // another number after every change
    int count = 0;
    std::array<ParkedAircraft, kMaxParked> aircraft{};
};

}  // namespace fsim::traffic

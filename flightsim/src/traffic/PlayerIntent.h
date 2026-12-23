#pragma once
// A5: the runways of one airport in a flat frame, and what the player is seen doing on and around
// them (TRAFFIC.md section 7). Pure arithmetic: no allocation, no file IO.

#include <array>
#include <cstdint>

#include "core/NavTypes.h"
#include "world/TaxiwayGeometry.h"

namespace fsim::traffic {

constexpr int kMaxRunwayEnds = 16;  // landing directions per airport; the rest are ignored

// One landing direction. The index is the one in Airport::runways.
struct RunwayEnd {
    world::Pt2 thr;             // the landing threshold
    double dirE = 0, dirN = 1;  // unit vector of the landing direction
    double startM = 0;          // physical start of the pavement from thr (<= 0: displaced)
    double endM = 0;            // far end, from thr
    double halfWidthM = 0;
    double thrElevFt = 0, endElevFt = 0;
    double courseTrueRad = 0;
    float lengthFt = 0;
    bool hard = true;
    int opposite = -1;            // the same pavement the other way, -1 when there is none
    std::uint16_t conflicts = 0;  // bit j: not at the same time as runway j (itself included)
};

struct RunwayPos {
    double alongM = 0,
           rightM = 0;  // from the threshold along the landing direction, and right of it
};

class FieldRunways {
public:
    void build(const Airport& airport);  // keeps a pointer to the airport
    int count() const { return count_; }
    const RunwayEnd& operator[](int runway) const {
        return ends_[static_cast<std::size_t>(runway)];
    }
    const Airport* airport() const { return airport_; }
    RunwayPos position(int runway, double latDeg, double lonDeg) const;
    LatLon at(int runway, double alongM, double rightM) const;
    // The pavement's height: a straight line from the threshold to the far end, level outside.
    double surfaceFt(int runway, double alongM) const;
    bool conflict(int a, int b) const { return ((*this)[a].conflicts >> b & 1u) != 0; }

private:
    const Airport* airport_ = nullptr;
    world::LocalFrame frame_;
    std::array<RunwayEnd, kMaxRunwayEnds> ends_{};
    int count_ = 0;
};

}  // namespace fsim::traffic

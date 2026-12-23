#pragma once
// A5: the runways of one airport in a flat frame, and what the player is seen doing on and around
// them (TRAFFIC.md section 7). Pure arithmetic: no allocation, no file IO.

#include <array>
#include <cstdint>

#include "core/NavTypes.h"
#include "traffic/TrafficTypes.h"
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
    double alongM = 0;  // from the threshold along the landing direction
    double rightM = 0;  // right of that line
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

enum class PlayerDoing : std::uint8_t {
    Passing,
    OnRunway,
    Holding,
    Departing,
    Arriving,
    InPattern
};

struct PlayerSeen {
    PlayerDoing doing = PlayerDoing::Passing;
    int runway = -1;    // OnRunway, Departing, Arriving: always; Holding: beside which, else -1
    double etaS = 0;    // Arriving: sim time over the threshold
    double sinceS = 0;  // sim time this doing on this runway began
};

// What the player is seen doing, from the radar's point of view, with 3 s of persistence.
class PlayerIntent {
public:
    void reset() { *this = PlayerIntent(); }
    void update(const FieldRunways& runways, const PlayerView& player, double simTimeS);
    const PlayerSeen& seen() const { return seen_; }
    int lastRunway() const { return lastRunway_; }  // last left into the air, -1: none
    double leftRunwayS() const { return lastLeftS_; }

private:
    PlayerSeen read(const FieldRunways& runways, const PlayerView& player, double simTimeS);

    PlayerSeen seen_, raw_;  // accepted, and the reading of the last update
    bool started_ = false;
    bool rolled_ = false;  // the last the ground saw of it was a takeoff roll
    int touch_ = -1, left_ = -1, lastRunway_ = -1;  // on or low along: now, and for 1 s or more
    double touchFromS_ = 0, leftS_ = 0, lastLeftS_ = 0;
    struct Speed {
        double timeS = -1e9;
        float gsKt = 0;
    };
    std::array<Speed, 16> speeds_{};  // ground speeds of the last updates, a ring
    unsigned next_ = 0;
};

}  // namespace fsim::traffic

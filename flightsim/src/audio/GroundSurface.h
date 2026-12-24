#pragma once
// S3: what the wheels roll on, for the rolling sound. Game thread; reads the navigation data.
#include <cstdint>

#include "core/AircraftState.h"
#include "core/NavDatabase.h"

namespace fsim::audio {

enum class GroundKind : std::uint8_t { Grass, Pavement };

// One airport: its runways (hard or not), then taxiways and aprons. False when the point is on
// none of them, and `out` is then left alone.
bool pavedAreaAt(const Airport& a, double latDeg, double lonDeg, GroundKind& out);

class GroundSurface {
public:
    // Once per frame. Works only with a wheel on the ground: the airports near it are looked up
    // at the touchdown, after a restart (simTimeS went back) and every kAirportsS; the point every
    // kPointS. Off every runway, taxiway and apron it is grass.
    GroundKind update(const AircraftState& s, const NavDatabase* nav, float dtS);

    static constexpr float kAirportsS = 2.0f, kPointS = 0.1f;

private:
    static constexpr int kAirports = 4;
    const Airport* airports_[kAirports] = {};
    const NavDatabase* nav_ = nullptr;
    int count_ = 0;
    GroundKind kind_ = GroundKind::Pavement;  // until the first look-up
    bool onGround_ = false;
    double prevSimTimeS_ = 0;
    float airportsAgeS_ = 0, pointAgeS_ = 0;
};

}  // namespace fsim::audio

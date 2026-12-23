#pragma once
// A1: the types of the traffic module (docs/TRAFFIC.md). Logic only: no GL, no SDL, no JSBSim.
// Traffic aircraft are kinematic: they follow a TrafficPath, ten times a second of sim time.

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "core/AircraftProfile.h"
#include "core/Geo.h"

namespace fsim::traffic {

// ---- limits and rules (TRAFFIC.md sections 3 and 5) ---------------------------------------------

constexpr int kMaxTraffic = 12;           // moving aircraft in the pool (NORMAL)
constexpr int kMaxTrafficLight = 6;       // ... with TRAFFIC LIGHT
constexpr int kMaxEnroute = 4;            // enroute aircraft at once (NORMAL)
constexpr int kMaxEnrouteLight = 2;       // ... with TRAFFIC LIGHT
constexpr double kTrafficTickS = 0.1;     // one tick, sim time
constexpr double kPinnedNm = 5.0;         // inside: never removed, never created
constexpr double kCreateMinNm = 8.0;      // new flying aircraft appear in this ring ...
constexpr double kCreateMaxNm = 12.0;     // ...
constexpr double kRemoveNm = 15.0;        // beyond: removed, unless pinned
constexpr double kResetMinNm = 2.0;       // filling after a jump: at least this far away and ...
constexpr double kResetMinVertFt = 1000;  // ... this far above or below the player
constexpr double kViewConeDeg = 100.0;    // whole width, around the player's heading
// Pixels per radian of the default view (480 lines, 55 degrees): 240 / tan(27.5 deg). An aircraft
// whose wingspan is smaller than 1 px may appear inside the view cone.
constexpr double kViewPxPerRad = 461.0;
constexpr double kSeparationS = 180.0;  // enroute: clear of the player's path for this long, by ...
constexpr double kSeparationNm = 2.0;   // ... this far sideways, or ...
constexpr double kSeparationFt = 1000;  // ... this far above or below

// ---- options ------------------------------------------------------------------------------------

enum class TrafficDensity { Off, Light, Normal };
inline const char* trafficDensityName(TrafficDensity d) {
    return d == TrafficDensity::Off ? "off" : d == TrafficDensity::Light ? "light" : "normal";
}
// One of the names above, lower case. False (out unchanged) for anything else.
inline bool parseTrafficDensity(std::string_view text, TrafficDensity& out) {
    for (TrafficDensity d : {TrafficDensity::Off, TrafficDensity::Light, TrafficDensity::Normal}) {
        if (text == trafficDensityName(d)) {
            out = d;
            return true;
        }
    }
    return false;
}

// The mean wind the paths are flown in, above the surface layer.
struct TrafficWind {
    float fromTrueDeg = 0, kt = 0;
};

// Scenario [traffic] acN: one aircraft on a straight, level line from sim time 0. It ignores the
// rings and is removed when its time is up.
struct TrafficPlacement {
    std::string typeId;  // aircraft profile id
    double latDeg = 0, lonDeg = 0, altMslFt = 0;
    double trackTrueDeg = 0, gsKt = 0, durationS = 0;
    int number = 0;     // the N of acN (0 = not given)
    bool hold = false;  // A3: acN_hold = 1: never gives way to the player
};

// Scenario [traffic]. Without the section (set = false) a headless run has no traffic.
struct TrafficSetup {
    bool set = false;
    std::optional<TrafficDensity> density;  // unset: the TRAFFIC setting, off in a headless run
    std::optional<std::uint32_t> seed;
    std::vector<TrafficPlacement> placed;  // ac1..ac12, in order
};

struct TrafficOptions {
    TrafficDensity density = TrafficDensity::Off;
    TrafficWind wind;
    std::vector<TrafficPlacement> placed;
};

// ---- aircraft types -----------------------------------------------------------------------------

// A3: the size of an aircraft for the hit test (Collision.h), as its external model is drawn.
struct AircraftShape {
    float lengthM = 0, spanM = 0;
    float midXM = 0;    // the middle of the fuselage, + = ahead of the reference point
    int triangles = 0;  // of its external model, gear down
};

// One kind of traffic aircraft: speeds and size from the game's own profile, the rest from
// assets/traffic/types.ini (section = profile id).
struct TrafficType {
    std::string id;
    AircraftCategory category = AircraftCategory::Piston;
    bool retractableGear = false;
    float wingspanM = 0;
    AircraftShape shape;  // A3
    // kt IAS
    float vrKt = 0, vrefKt = 0, cruiseKt = 0;
    float minKt = 0, maxKt = 0;  // the limits a path may use: vref, and the lower of vno / vmo
    float cruiseAltFt = 0;
    // types.ini
    float weight = 1;  // how often it appears, relative to the others
    float climbFpm = 0, descentFpm = 0;
    float minRunwayFt = 0;
    bool hardRunwayOnly = false;

    bool jet() const { return category == AircraftCategory::Jet; }
};

// Every profile in aircraftDir that has a section in typesIniPath, sorted by id. A profile with a
// value out of range is logged and skipped. False when no type is left.
bool loadTrafficTypes(const std::string& typesIniPath, const std::string& aircraftDir,
                      std::vector<TrafficType>& out, std::string& error);

// Index of a type by profile id (any letter case), -1 if there is none.
int findTrafficType(const std::vector<TrafficType>& types, std::string_view id);

// True airspeed for an indicated one: 2 % per 1,000 ft (the rule of Simulation's fuel planning).
double tasKtFromIas(double iasKt, double altMslFt);

// ---- aircraft -----------------------------------------------------------------------------------

struct TrafficPose {
    double latDeg = 0, lonDeg = 0, altMslFt = 0;
    float headingTrueRad = 0, pitchRad = 0, rollRad = 0;  // signs as in AircraftState
    float trackTrueRad = 0, gsKt = 0, vsFpm = 0;
    bool gearDown = false, onGround = false;
};
// Between two poses, alpha 0..1 (angles the short way round, longitude across the antimeridian).
TrafficPose interpolatePose(const TrafficPose& a, const TrafficPose& b, double alpha);

// What an aircraft is doing. A1 only creates Enroute; the others are for the airport cards, and the
// eviction order below already knows them.
enum class TrafficState : std::uint8_t {
    None,  // an empty slot
    Enroute,
    Arrival,
    Pattern,
    Departure,
    Taxi,
    Parked
};
constexpr int kTrafficStateCount = 7;
const char* trafficStateName(TrafficState s);

constexpr int kCallSignLen = 24;  // with the NUL; "FRONTIER FLIGHT 4999" (Callsigns.h)

struct TrafficAircraft {
    std::uint32_t id = 0;  // 0 = empty slot; never reused, not even after a reset
    int typeIndex = 0;     // TrafficSystem::type
    char callSign[kCallSignLen] = {0};
    TrafficState state = TrafficState::None;
    bool placed = false;           // from the scenario: ignores the rings, never evicted
    bool airportInactive = false;  // its airport is no longer active (A5)
    TrafficPose prev, cur;         // the last two ticks
    double pinnedUntilS = 0;       // sim time; see TrafficSystem::pinned

    bool active() const { return id != 0; }
};

// All that traffic knows about the player: what a radar and a controller's eyes would see. (Its
// airports come with A5, the card that uses them.)
struct PlayerView {
    double latDeg = 0, lonDeg = 0, altMslFt = 0;
    float altAglFt = 0;
    float gsKt = 0, vsFpm = 0;
    float trackTrueRad = 0, headingTrueRad = 0, pitchRad = 0, rollRad = 0;
    bool onGround = false;
    float wingspanM = 0;
};

enum class TrafficEventKind : std::uint8_t { Created, Removed, StateChanged };

struct TrafficEvent {
    TrafficEventKind kind = TrafficEventKind::Created;
    std::uint32_t id = 0;
    TrafficState state = TrafficState::None;      // now (Removed: the last one)
    TrafficState fromState = TrafficState::None;  // StateChanged: the one before
    double simTimeS = 0;
    TrafficPose pose;  // where it was at that moment
};

}  // namespace fsim::traffic

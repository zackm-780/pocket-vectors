#pragma once
// A5: airport traffic (TRAFFIC.md sections 5 to 7): arrivals, departures and the pattern on the
// runway in use, and room for the player. Its aircraft are TrafficSystem's driven ones: each traffic
// tick call AirportFlow::tick() first, then TrafficSystem::tick(). Deterministic: the seed, sim time
// and the inputs decide everything. Nothing is allocated after the constructor.
// A6: on a runway end that the airport's taxiways serve, its aircraft start on a parking spot, taxi
// (GroundFlow) and end on one again; on any other they wait and stop beside the runway.

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "core/NavDatabase.h"
#include "core/TerrainQuery.h"
#include "traffic/RunwayBook.h"
#include "traffic/TrafficSystem.h"
#include "world/Atmosphere.h"

namespace fsim::traffic {

struct GroundMover;  // GroundFlow.h

constexpr int kMaxFlowFields = 4;  // airports remembered; at most 2 of them are active
constexpr int kBookReasons = static_cast<int>(BookReason::PlayerNear) + 1;
// A book entry's id is the aircraft's, with or without this bit: a pattern aircraft has one entry
// for the landing it is on and one for the next.
constexpr std::uint32_t kLapBit = 0x80000000u;

struct FlowConditions {
    TrafficWind surface;  // at the airports: every motion there is flown in it
    float visibilityM = 25000;
    float ceilingFt = -1;                    // above the field, < 0: none
    std::optional<world::UtcTime> startUtc;  // at sim time 0; unset: always day
};

struct FlowRequest {  // scenario [traffic] runway_flow
    std::string airportIdent, runwayIdent;
    int arrivals = 0;  // waiting on final at a reset, 0..4
};

struct FlowInputs {
    const PlayerView& player;
    double simTimeS = 0;
    int timeScale = 1;                     // no new aircraft at 4x or faster
    const Airport* destination = nullptr;  // of the flight plan, nullptr: none
    TakeoffPromise promise{};              // A9: of Radio::tower
};

enum class FlowPhase : std::uint8_t {
    Approach,  // any air path that ends at a flare: straight in, entry, pattern lap, go-around
    Landing,   // flare and roll-out
    Vacating,
    Stopped,  // off the runway, waiting to be unseen
    HoldShort,
    LiningUp,
    Rolling,      // takeoff, touch and go, or a takeoff given up
    Outbound,     // departing or breaking off
    TaxiingBack,  // beside the runway, back to the hold short point
    TaxiingOut,   // from its spot to a stop at the hold short point
    TaxiingIn,    // off the runway, on its way to a spot
    AtSpot        // standing there, still one of the pool
};
const char* flowPhaseName(FlowPhase phase);

struct FlowAircraft {
    std::uint32_t id = 0;      // 0: none
    std::uint32_t bookId = 0;  // of its entry for what it is doing now, 0: none
    int field = -1;            // AirportFlow::field
    int runway = -1;           // in that airport's Airport::runways
    FlowPhase phase = FlowPhase::Approach;
    int laps = 0;  // touch and goes still to come before the full stop
    int goArounds = 0;
};

struct FlowField {
    const Airport* airport = nullptr;  // nullptr: a free record
    bool active = false;               // accepts new aircraft
    int runway = -1;                   // in use
    int target = 0;                    // aircraft wanted here
};

struct FlowTotals {         // since reset()
    unsigned landings = 0;  // to a full stop
    unsigned takeoffs = 0;  // from a standstill
    unsigned touchAndGoes = 0;
    std::array<unsigned, kBookReasons> goArounds{};  // by BookReason
    std::array<unsigned, kBookReasons> brokenOff{};  // approaches given up early, not counted above
    unsigned rejected = 0;                           // takeoffs given up
    unsigned noExit = 0;                             // landed and found no way to a spot
    unsigned goAroundCount() const;
    unsigned brokenOffCount() const;
};

class AirportFlow {
public:
    AirportFlow();
    ~AirportFlow();
    AirportFlow(const AirportFlow&) = delete;
    AirportFlow& operator=(const AirportFlow&) = delete;

    // nav and terrain must outlive this object. request may be null. Density Off: tick() and reset()
    // do nothing.
    void configure(TrafficDensity density, const FlowConditions& conditions,
                   const FlowRequest* request, const NavDatabase& nav, const TerrainQuery& terrain);
    // After TrafficSystem::reset: forgets everything and fills the airports in reach.
    void reset(TrafficSystem& traffic, const FlowInputs& in, std::uint32_t seed);
    // Once a traffic tick, before TrafficSystem::tick.
    void tick(TrafficSystem& traffic, const FlowInputs& in);

    // ---- the read-only view -------------------------------------------------------------------

    // Slot i of TrafficSystem::aircraft(); id 0: not one of the flow's.
    const FlowAircraft& aircraft(int slot) const;
    const FlowAircraft* find(std::uint32_t id) const;  // nullptr: not one of the flow's
    const FlowField& field(int i) const;               // 0..kMaxFlowFields - 1
    const RunwayBook& book(int field) const;           // empty for a free record
    const FlowTotals& totals() const;
    // nullptr, or what is broken between the records, the pool and the books. After tick() and
    // TrafficSystem::tick().
    const char* check(const TrafficSystem& traffic) const;
    // Whether the airport's taxiways serve a runway end of a field: its traffic taxis there.
    bool served(int field, int runway) const;
    // Slot i's way on the ground as GroundFlow has it; id 0: it isn't driven by taxiway.
    const GroundMover& mover(int slot) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace fsim::traffic

#pragma once
// A6: how airport traffic moves on taxiways and aprons (TRAFFIC.md section 6): the way each one
// follows, who goes first, and how it keeps off the others and the player. AirportFlow decides who
// goes where and when a runway may be entered; this module does the driving. Pure logic in the
// airport's local frame. Nothing is allocated after the constructor: keep an instance on the heap.
//
// Who goes first. The moving aircraft of an airport stand in one line (first come, first served).
// For every two of them this holds at all times: the later one's circle, from where it is to where
// it can stop, does not touch the way the earlier one still has to go. So the earlier one never
// waits for the later one, whoever waits waits for somebody nearer the front, and no ring of
// waiting aircraft can close. Places change only when that stays true.

#include <array>
#include <cstdint>
#include <memory>

#include "core/TerrainQuery.h"
#include "traffic/Parking.h"
#include "traffic/TaxiGraph.h"
#include "traffic/TrafficTypes.h"

namespace fsim::traffic {

constexpr int kMaxGroundFields = 4;  // as many as AirportFlow remembers
constexpr double kGroundGapM = 30;   // behind the one ahead, nose to tail
constexpr double kPlayerGapM = 60;   // from the player

// ---- the way ------------------------------------------------------------------------------------

// Lines and arcs, with the speed that everything ahead allows at each place: 15 kt, 8 kt in turns
// and less in tight ones, 1 m/s2. Everything is a function of the distance along it.
struct GroundPath {
    static constexpr int kMaxPieces = 400;
    struct Piece {
        world::Pt2 at;          // where it begins
        double headingRad = 0;  // there, clockwise from north
        double lenM = 0;
        double curve = 0;     // 1 / radius, + right, 0 straight
        double startM = 0;    // along the path
        double limitMps = 0;  // on it
        double fromMps = 0;   // at its start: the fastest from which all that follows can be kept
        double brakeMps2 = 1;
    };
    struct At {
        world::Pt2 at;
        double headingRad = 0;
        double curve = 0;
    };
    // Where it stops for a runway in its way: at holdM until told, off the runway again at clearM.
    struct Crossing {
        double holdM = 0, clearM = 0;
        std::uint16_t runways = 0;  // bits
    };
    static constexpr int kMaxCrossings = 4;

    std::array<Piece, kMaxPieces> pieces{};
    int count = 0;
    double lengthM = 0;
    std::array<Crossing, kMaxCrossings> crossings{};
    int crossingCount = 0;

    // ---- making one -----------------------------------------------------------------------------

    static constexpr int kMaxPoints = 2048;  // of a polyline it is made from

    void clear();
    // Puts a polyline after what is there, its corners rounded with the radius given for each
    // point, less where there is no room, never under 1.5 m. headingRad: where it points now, null:
    // along the line; when that is elsewhere it first turns round, on an arc of the first point's
    // radius (2 m at most), onto the line within 20 m. False, and nothing added: a corner of more
    // than 170 degrees or with no room even for the smallest arc, or too many pieces.
    bool append(const world::Pt2* points, const double* radiusM, int pointCount,
                const double* headingRad);
    // Keeps only from the piece that holds fromM up to toM; returns what was taken off the front.
    double trim(double fromM, double toM);
    // Works out the speeds. runwayStart: the first straight is a runway (40 kt, 2 m/s2). The speed
    // at the end is at most endCapMps, and at most what the last turn allows.
    void finish(bool runwayStart, double endCapMps);
    // Where in [fromM, toM] it comes nearest to p.
    double nearestM(const world::Pt2& p, double fromM, double toM) const;

    At at(double alongM) const;
    // The fastest at a place, with a stop at stopM (>= lengthM + 1: no stop but for endMps).
    double speedMps(double alongM, double stopM) const;
    double endMps = 0;  // at the end: 0 on a spot, rolling on a runway
    // Seconds from alongM at nowMps to toM when nothing is in the way.
    double secondsTo(double toM, double alongM, double nowMps) const;
};

// ---- the movers ---------------------------------------------------------------------------------

enum class GroundWait : std::uint8_t {
    None,      // moving, or at the end of its way
    Released,  // at the point it may not pass before it is told: hold short, a crossing
    Traffic,
    Player,
    Obstacle  // something that stands there and is not one of the line
};

struct GroundMover {       // read-only for others; index = the pool's slot
    std::uint32_t id = 0;  // 0: none
    int field = -1, typeIndex = -1;
    double radiusM = 0;  // half of the longer of span and length: its circle
    double alongM = 0, mps = 0;
    double holdM = 1e9;  // may not go past this before release(): the hold short point, a crossing
    double committedM = 0;  // it will go on at least to here whatever happens: off a runway
    GroundWait wait = GroundWait::None;
    std::uint32_t waitsFor = 0;     // Traffic: whom
    double standsS = 0;             // since it last moved, waiting or not
    int spot = -1;                  // where it comes from or goes to
    std::uint16_t holdRunways = 0;  // GroundPlan::runways
};

// Something that stands in the way and does not move for now (not a parked one on its spot).
struct GroundObstacle {
    world::Pt2 at;
    double radiusM = 0;
};

struct GroundView {  // what a tick needs to know, besides the movers themselves
    const PlayerView* player = nullptr;
    double nowS = 0;
    const GroundObstacle* obstacles = nullptr;  // of the field asked about
    int obstacleCount = 0;
};

enum class GroundKind : std::uint8_t { Departure, Arrival };

// A way worked out but not yet taken, and what its caller has to know about it.
struct GroundPlan {
    GroundPath path;
    int field = -1, typeIndex = -1;
    GroundKind kind = GroundKind::Departure;
    int runway = -1, gate = -1, spot = -1;
    double holdM = 0;         // Departure: the hold short point, along the path
    double clearM = 0;        // Arrival: from here on all of it is off the runway
    double runwayAlongM = 0;  // Departure: where it is, on the centerline, at the end of the path
    double startM = 0;        // where on the path it is put: 0, or further on at a reset
    double startMps = 0;      // how fast it is there: an arrival's on the runway
    // The pavements the hold short point (Departure) or clearM (Arrival) keeps off: the runway's
    // own and those its gate leads over, bits of both ends.
    std::uint16_t runways = 0;
    // The stretches of the path that follow a link of the network, for reroute().
    struct Leg {
        std::int16_t link = -1;
        std::int16_t toward = 1;   // +1 toward the link's node b, -1 toward a
        float fromM = 0, toM = 0;  // along the path
    };
    std::array<Leg, TaxiRoute::kMaxSteps> legs{};
    int legCount = 0;
};

class GroundFlow {
public:
    GroundFlow();
    ~GroundFlow();
    GroundFlow(const GroundFlow&) = delete;
    GroundFlow& operator=(const GroundFlow&) = delete;

    // ---- airports -------------------------------------------------------------------------------

    // Builds the network and the spots, and fills them. types and terrain must outlive the field.
    // keepFree: the player's start in runways.frame(), null when it is not on the ground here.
    void open(int field, const Airport& airport, const FieldRunways& runways,
              const TrafficType* types, int typeCount, const TerrainQuery& terrain,
              const world::Pt2* keepFree);
    // The same in steps, for an airport that comes into use in flight: beginOpen() and then
    // openStep() until it says true, at most a third or so of the work each. Until then the field
    // has no gates, no spots and no movers. airport must outlive the steps.
    void beginOpen(int field, const Airport& airport, const FieldRunways& runways,
                   const TrafficType* types, int typeCount, const TerrainQuery& terrain,
                   const world::Pt2* keepFree);
    bool openStep(int field);
    void close(int field);  // forgets the airport and its movers
    void clear();           // all of them
    const TaxiGraph& graph(int field) const;
    const Parking& parking(int field) const;
    Parking& parking(int field);

    // The gates of a runway end, sorted by alongM: indexes for TaxiGraph::gate().
    struct Gates {
        int first = 0, count = 0;
    };
    Gates gates(int field, int runway) const;
    // Whether an aircraft of this type can taxi between the gate and some reachable spot of its
    // size, and turn there from its line onto the runway (departing) or off it. Cheap: a look-up.
    bool gateFits(int field, int gate, int typeIndex, GroundKind kind) const;
    // Where on the centerline, from the threshold, a departure's way by this gate ends
    // (GroundPlan::runwayAlongM): known without planning it.
    double lineUpM(int field, int gate, int typeIndex) const;

    // ---- plans ----------------------------------------------------------------------------------
    // All avoid the player and the obstacles where there is another way; false when there is none
    // at all.

    // From a spot by one gate to the centerline, where it rolls at turning speed.
    bool planDeparture(int spot, int gate, int typeIndex, const GroundView& view, int field,
                       GroundPlan& out);
    // From alongM on the centerline of a runway end at mps (40 kt or less): off by the first gate
    // it can still make, to the free spot of its size nearest from there; the next gates and spots
    // when fits() says no. Leaves a plan that fits.
    bool findArrival(int field, int runway, int typeIndex, double alongM, double mps,
                     const GroundView& view, GroundPlan& out);
    // Whether it can be put at startM now: its circle, and the part of its way it is committed to,
    // clear of everybody's way, the player and the obstacles, or it can go before those it would
    // cross.
    bool fits(const GroundPlan& plan, const GroundView& view) const;

    // ---- movers ---------------------------------------------------------------------------------

    // Only right after fits(). It holds its spot from now on.
    void start(int slot, std::uint32_t id, const GroundPlan& plan, double mps,
               const GroundView& view);
    // Its way is over (on its spot, on the runway) or it is gone. Lets go of its spot; who parks it
    // there says so to parking() first.
    void stop(int slot);
    // Moves them all by one tick of kTrafficTickS.
    void tick(int field, const GroundView& view);

    const GroundMover& mover(int slot) const;  // id 0: none
    const GroundPath& path(int slot) const;
    TrafficPose pose(int slot) const;
    bool arrived(int slot) const;  // at the end of its path
    // What it is allowed to do next: past its next stop (a crossing, the hold short point), as far
    // as the one after it. nextCrossing: the index of the crossing it may not enter yet, -1 when
    // that stop is the hold short point or there is none.
    int nextCrossing(int slot) const;
    void release(int slot);
    // Whether it can go on to toM now: no player or obstacle is in the way, and whoever goes first
    // there can still stop short of its way, so that release() puts it ahead of them.
    bool clearTo(int slot, double toM, const GroundView& view) const;
    // Stops it where it is, also when it is released (braking hard), and lets it go on.
    void halt(int slot, bool on);
    double secondsTo(int slot, double toM) const;  // from where it is, with nothing in the way

    // Another way for one that stands because of the player or an obstacle, or whose runway has
    // changed (runway: the one to depart from now; ignored for an arrival). mayTurnRound: also
    // back the way it came. A departure without another way to the runway goes back to a free spot
    // when mayTurnRound: its kind is Arrival then. False: nothing changed.
    bool reroute(int slot, int runway, bool mayTurnRound, const GroundView& view,
                 bool (*gateOk)(const void* context, int gate), const void* context);
    GroundKind kind(int slot) const;
    // How long the player has stood still, and whether this one stands in front of them.
    double playerStillS() const;
    bool facesPlayer(int slot, const GroundView& view) const;

    // A ring of aircraft that wait for each other for more than kRingS: one of them, -1 for none.
    // The rule above keeps rings from closing; this is the net below it.
    int ring(int field) const;
    // Goes on at 5 kt, whoever is first, until it stands clear of the one it waited for.
    void pushOn(int slot);

    int placeChanges(int field) const;  // how often two have changed places since it was opened
    // nullptr, or what is broken in the line, the spots or the movers.
    const char* check() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace fsim::traffic

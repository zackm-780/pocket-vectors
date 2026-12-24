#pragma once
// A6: the parking spots of one airport and who stands on them (TRAFFIC.md sections 4 and 6). The
// spots come from the apron outlines and the ends of the stands' own taxilanes; the airport's ident
// is the seed, so it always looks the same. Nothing is allocated after the constructor.

#include <array>
#include <cstdint>
#include <memory>

#include "core/TerrainQuery.h"
#include "traffic/ParkedAircraft.h"
#include "traffic/TaxiGraph.h"
#include "traffic/TrafficTypes.h"

namespace fsim::traffic {

constexpr int kMaxSpots = 96;
constexpr double kKeepFreeM = 30;  // around the player's start

enum class SpotSize : std::uint8_t { Light, Airliner, Heavy };
constexpr double kSpotSpacingM[3] = {15, 45, 75};
SpotSize spotSizeFor(const TrafficType& type);  // by span and length: at most 15, 45 or more

struct ParkingSpot {
    world::Pt2 at;
    SpotSize size = SpotSize::Light;
    double radiusM = 0;  // half the spacing: its own circle
    TaxiPlace joint;     // the nearest taxiway point; a stand: the spot's own place on its lane
    world::Pt2 jointAt;
    float headingTrueRad = 0;  // of one that stands there: nose to the joint (a stand: outward)
    bool stand = false;        // at the end of a taxilane made for it
    bool reachable = false;    // the way from the joint is clear of all other spots
    bool blocked = false;      // the player started here
};

// One that stands on a spot: on the ground, gear down.
TrafficPose parkedPose(const ParkingSpot& spot, const FieldRunways& runways,
                       const TerrainQuery& terrain);

class Parking {
public:
    Parking();
    ~Parking();
    // Works out the spots and the links' room (TaxiGraph::setRoom). types: all the traffic types;
    // jets only get spots where a runway takes them. keepFree: the player's start in the graph's
    // frame, null when the player is not on the ground here.
    void build(const Airport& airport, const FieldRunways& runways, TaxiGraph& graph,
               const TrafficType* types, int typeCount, const world::Pt2* keepFree);
    void clear();

    int spotCount() const { return count_; }
    const ParkingSpot& spot(int i) const { return spots_[static_cast<std::size_t>(i)]; }

    // Who stands on a spot: the type parked there, -1 nobody. heldBy: a moving aircraft's id that
    // starts from it, stands on it or is on its way to it, 0 none.
    int parkedType(int i) const { return parked_[static_cast<std::size_t>(i)]; }
    std::uint32_t heldBy(int i) const { return heldBy_[static_cast<std::size_t>(i)]; }
    bool free(int i) const { return !spot(i).blocked && parkedType(i) < 0 && heldBy(i) == 0; }
    void hold(int i, std::uint32_t id) { heldBy_[static_cast<std::size_t>(i)] = id; }
    // False, and nothing changed, when there are kMaxParked or too many triangles already, or the
    // spot is blocked or has somebody on it.
    bool park(int i, int typeIndex, const TrafficType* types);
    void unpark(int i);
    int parkedCount() const { return parkedCount_; }
    int parkedTriangles() const { return triangles_; }

    // Fills 30 to 60 % of the spots, the same way every time. types: those build() had.
    void fill(const Airport& airport, const TrafficType* types);

private:
    struct Work;  // what build() needs and nobody else: allocated by the constructor

    void addStands(SpotSize size, int most);
    // shared: one apron after the other takes one, else the largest is filled first.
    void addGrid(SpotSize size, int most, bool shared);
    // The places of one apron of the given bounds, into Work; how many.
    int scanApron(const world::Pt2& low, const world::Pt2& high, SpotSize size, int want);
    bool clearOfSpots(const world::Pt2& at, double radiusM) const;
    void add(ParkingSpot spot);
    // Marks the taxiways a heavy one needs from its spot to the runways; false: there is no way.
    bool keepWay(const ParkingSpot& spot);
    void setRooms();

    std::unique_ptr<Work> work_;
    std::array<ParkingSpot, kMaxSpots> spots_{};
    std::array<int, kMaxSpots> parked_{};
    std::array<int, kMaxSpots> spotTriangles_{};  // of who stands there
    std::array<std::uint32_t, kMaxSpots> heldBy_{};
    world::Pt2 apronMiddle_;  // of the largest one
    int count_ = 0, typeCount_ = 0, parkedCount_ = 0, triangles_ = 0;
};

}  // namespace fsim::traffic

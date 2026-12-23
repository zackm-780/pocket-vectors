#pragma once
// A1: the traffic around the player: a fixed pool of aircraft that move along their paths, and the
// bubble that decides who exists (TRAFFIC.md section 5). Simulation owns one and ticks it at 10 Hz
// of sim time. Everything is decided from PlayerView, the seed and the data, so the same inputs give
// the same traffic. Nothing is allocated after configure().

#include <array>
#include <cstdint>
#include <vector>

#include "core/NavDatabase.h"
#include "core/TerrainQuery.h"
#include "traffic/Callsigns.h"
#include "traffic/Conflict.h"
#include "traffic/ParkedAircraft.h"
#include "traffic/TrafficPath.h"
#include "traffic/TrafficTypes.h"

namespace fsim::traffic {

// SplitMix64: small, fast, and the same numbers everywhere.
class TrafficRng {
public:
    explicit TrafficRng(std::uint64_t seed = 1) : state_(seed) {}
    std::uint64_t next();
    double uniform();                      // [0, 1)
    double uniform(double lo, double hi);  // [lo, hi)
    int index(int count);                  // 0..count-1 (0 when count < 1)

private:
    std::uint64_t state_;
};

// The eviction order (section 5), as one comparison: true when a goes before b. Enroute first, the
// farthest first; then aircraft at an airport that is no longer active; then departures; then the
// pattern, the farthest first. Anything else (evictable() false) is never evicted.
bool evictable(const TrafficAircraft& a);
bool evictBefore(const TrafficAircraft& a, double aDistNm, const TrafficAircraft& b,
                 double bDistNm);

// Horizontal separation rule for an aircraft on a straight, level line and a player who keeps the
// present track, speed and vertical speed: false when they come within both kSeparationNm and
// kSeparationFt of each other during the next `horizonS`. Exact (no time steps).
bool clearOfPlayer(const TrafficPose& pose, const PlayerView& player, double horizonS);

// In the view cone, and at least 1 px wide.
bool wouldBeSeen(const TrafficPose& pose, float wingspanM, const PlayerView& player);

struct TrafficCounters {
    unsigned created = 0, removed = 0, evicted = 0;  // since reset(); removed includes evicted
};

class TrafficSystem {
public:
    // Takes what it needs from the database and the types; the only place that allocates. `nav` and
    // `terrain` must outlive this object. Density Off without placed aircraft: enabled() is false
    // and tick() does nothing. Empties the pool (with Removed events): call reset() next. Without
    // call signs every aircraft gets a plain registration.
    void configure(const TrafficOptions& options, const NavDatabase& nav,
                   const TerrainQuery& terrain, const std::vector<TrafficType>& types,
                   const Callsigns& callsigns = {});
    bool enabled() const { return enabled_; }

    // A jump (NEW FLIGHT, RESTART, RESUME, a changed setting): empties the pool and fills it again
    // around the player. Sim time may start anywhere.
    void reset(const PlayerView& player, std::uint32_t seed, double simTimeS = 0);
    // One tick of kTrafficTickS: move, remove, create.
    void tick(const PlayerView& player, double simTimeS);

    // The pool. Slots keep their place while an aircraft lives; empty ones have id 0.
    const std::array<TrafficAircraft, kMaxTraffic>& aircraft() const { return pool_; }
    int count() const;
    int poolLimit() const;     // 6 or 12
    int enrouteLimit() const;  // 2 or 4
    const TrafficType& type(int typeIndex) const { return types_[static_cast<size_t>(typeIndex)]; }
    int typeCount() const { return static_cast<int>(types_.size()); }
    // Slot i as drawn: between the last two ticks, alpha 0..1.
    TrafficPose pose(int slot, double alpha) const;

    // A6: who stands at airport `group` (0..kMaxParkedGroups - 1); the groups lie side by side.
    const ParkedGroup& parked(int group) const { return parked_[static_cast<size_t>(group)]; }
    // Copies the first kMaxParked (those of a type it does not have are left out). reset() and
    // configure() empty the groups.
    void setParked(int group, const ParkedAircraft* aircraft, int count);

    // A3: off its path, out of the player's way.
    bool givingWay(int slot) const;
    // A3: in the air and lined up to land on a runway (the alert is quiet low down there).
    bool playerOnFinal(const PlayerView& player) const;

    // Pinned: within 5 NM of the player, or until pinnedUntilS. Never removed or evicted.
    bool pinned(const TrafficAircraft& a, const PlayerView& player, double simTimeS) const;
    void pinUntil(std::uint32_t id, double simTimeS);  // only ever extends

    // For the airport cards: an aircraft on a path of the caller's. Returns its id, or 0 when the
    // pool is full (then makeRoom first).
    std::uint32_t add(TrafficState state, int typeIndex, const TrafficPath& path, double distM,
                      double simTimeS);
    void setState(std::uint32_t id, TrafficState state, double simTimeS);

    // A5: an aircraft whose pose its caller works out, tick by tick. tick() takes the pose instead
    // of moving it, gives way from there, and leaves it to the caller to remove it, so the runway
    // book is right before it goes (makeRoom may still evict one: see slotOf).
    std::uint32_t addDriven(TrafficState state, int typeIndex, const TrafficPose& pose,
                            double simTimeS);  // 0: pool full
    // Before tick(). ahead: where its path takes it aheadS from now, for giving way (else nullptr).
    void drive(std::uint32_t id, const TrafficPose& next, bool mayGiveWay,
               const TrafficPose* ahead = nullptr, double aheadS = 0);
    bool removeDriven(std::uint32_t id, double simTimeS);
    // Its giving-way offset becomes part of the caller's path: `actual` is where it is, and the
    // caller drives on from there. False (actual unchanged) when it is on the path.
    bool takeOffset(std::uint32_t id, TrafficPose& actual);
    // A driven aircraft, flying at its type's cruise speed, becomes an enroute one on the great
    // circle it is on, climbing to cruiseAltFt if it is below. False: no room among enroute, no
    // route, or too close to another at this moment.
    bool joinEnroute(std::uint32_t id, double cruiseAltFt, double simTimeS);
    int slotOf(std::uint32_t id) const;  // -1 when there is no such aircraft
    // The airports with a runway some type uses, within radiusNm, nearest first. At most
    // kMaxNearFields, whatever maxOut.
    static constexpr int kMaxNearFields = 32;
    int fieldsNear(double latDeg, double lonDeg, double radiusNm, const Airport** out,
                   int maxOut) const;

    void setAirportInactive(std::uint32_t id, bool inactive);
    // Frees a slot for something more important when the pool is full: removes the first unpinned
    // aircraft in the eviction order. False when nothing may go (the new one waits).
    bool makeRoom(const PlayerView& player, double simTimeS);

    // Events, for any number of readers: keep a cursor per reader, starting at 0. False when there
    // is nothing new. A reader that falls more than kEventRing events behind misses the oldest
    // ones. A reset does not rewind them: it posts Removed for every aircraft there was.
    static constexpr int kEventRing = 32;
    bool nextEvent(std::uint32_t& cursor, TrafficEvent& out) const;

    const TrafficCounters& counters() const { return counters_; }

private:
    static constexpr int kMaxCandidates = 96;
    // Places where aircraft left lately. More than one pool's worth, so that none is forgotten
    // within the 120 s it counts.
    static constexpr int kRemovedRing = 16;
    static constexpr int kMaxFinals = 16;
    // Terrain floors along a route ahead: 0.5 NM apart to 5 NM, then 1 NM apart to 55 NM.
    static constexpr int kLookSamples = 61;
    using Look = std::array<float, kLookSamples>;

    // An airport a route may start or end at, listed by configure().
    struct Field {
        double latDeg = 0, lonDeg = 0;
        float longestFt = 0, longestHardFt = 0;  // runways
        const Airport* airport = nullptr;
    };
    // The great circle an enroute aircraft follows for as long as it lives.
    struct Route {
        double originLatDeg = 0, originLonDeg = 0;
        double bearingTrueRad = 0;  // at the origin
    };
    // What a slot of the pool needs beyond what others may see.
    struct Slot {
        TrafficPath path;
        double distM = 0;
        Route route;
        double cruiseAltFt = 0;
        bool onRoute = false;  // made here: the path follows `route`, is extended and raised
        int placement = -1;    // index into placed_
        bool placedOnGround = false;
        TrafficPose onPath;  // the pose without giveWay; all that continues the path reads this
        GiveWay giveWay;
        std::uint32_t avoidId = 0;  // A5: the aircraft given way to, 0 for the player
        bool driven = false, mayGiveWay = true;
        TrafficPose next;   // driven: onPath of the coming tick
        TrafficPose ahead;  // driven: onPath aheadS later; aheadS 0: not told
        double aheadS = 0;
    };
    struct Placed {
        TrafficPlacement at;
        int typeIndex = 0;
    };
    // The airports around the player a new route is drawn between.
    struct Candidate {
        int field = 0;
        float eastM = 0, northM = 0;  // from where the list was made
    };
    struct CandidateList {
        std::array<Candidate, kMaxCandidates> items{};
        int count = 0;
        bool made = false;
        double latDeg = 0, lonDeg = 0;  // where the player was
    };
    struct Removal {
        double latDeg = 0, lonDeg = 0, simTimeS = 0;
    };
    // The runways the player is using (their final is kept free).
    struct Finals {
        std::array<const Runway*, kMaxFinals> runways{};
        int count = 0;
    };

    // TrafficSystem.cpp
    int activate(TrafficState state, int typeIndex, const TrafficPose& pose, bool placed,
                 double simTimeS);
    void remove(int slot, double simTimeS);
    void clearPool(double simTimeS);
    void post(TrafficEventKind kind, const TrafficAircraft& a, TrafficState from, double simTimeS);
    int enrouteCount() const;
    void startWait(double simTimeS);
    void placeScenario(double simTimeS);
    void giveWay(int slot, const PlayerView& player, double pathRiseFps);
    bool inConflict(int slot) const;
    bool trafficToAvoid(int slot, double pathRiseFps, PlayerView& out, double& nearNm,
                        double& nearFt, double& aheadS, Ahead& ahead, bool& turning);
    TrafficPose placedPose(const Placed& p, bool onGround, double simTimeS) const;
    void finishPose(TrafficPose& pose, const TrafficType& type, TrafficState state) const;

    // EnrouteTraffic.cpp
    void listAirports();
    void refreshList(CandidateList& list, const std::vector<Field>& fields, double radiusNm,
                     const PlayerView& player);
    void refreshOneList(const PlayerView& player);
    void fillEnroute(const PlayerView& player, double simTimeS);
    bool createEnroute(const PlayerView& player, double simTimeS, bool jump);
    int pickType(const PlayerView& player);
    bool pickRoute(const TrafficType& type, const PlayerView& player, Route& out);
    bool layRoute(const Route& route, const TrafficType& type, const TrafficPose& from,
                  double targetAltFt, bool climbing, TrafficPath& out) const;
    void followRoute(int slot);
    float highestTerrainFt(const Route& route, double fromM, double reachNm, double stepNm) const;
    void lookAhead(const Route& route, double fromM, Look& out) const;
    double groundSpeedKt(const TrafficType& type, double altMslFt, double trackTrueRad) const;
    Finals playerFinals(const PlayerView& player) const;
    void addFinals(const std::vector<Field>& fields, const PlayerView& player, Finals& out) const;
    bool crowded(double latDeg, double lonDeg, double altMslFt, double simTimeS) const;

    bool enabled_ = false;
    TrafficDensity density_ = TrafficDensity::Off;
    TrafficWind wind_;
    const NavDatabase* nav_ = nullptr;
    const TerrainQuery* terrain_ = nullptr;
    std::vector<TrafficType> types_;
    Callsigns callsigns_;  // A4: bound to types_
    std::vector<Placed> placed_;
    std::vector<Field> lightFields_, jetFields_;  // sorted by latitude
    // Runways light traffic does not use, which the player may: only their finals are kept free.
    std::vector<Field> otherFields_;  // sorted by latitude
    float highestThrFt_ = 0;          // of all their runways

    std::array<TrafficAircraft, kMaxTraffic> pool_{};
    std::array<Slot, kMaxTraffic> slots_{};
    std::array<ParkedGroup, kMaxParkedGroups> parked_{};
    std::uint32_t parkedRevision_ = 0;  // the last one given out, never reset
    CandidateList light_, jet_;
    std::array<Removal, kRemovedRing> removals_{};
    int removalCount_ = 0;  // ever, since the reset
    std::array<TrafficEvent, kEventRing> events_{};
    std::uint32_t eventCount_ = 0;
    std::uint32_t lastId_ = 0;
    TrafficCounters counters_;
    TrafficRng rng_;
    std::uint32_t ticks_ = 0;  // since the reset
    double waitUntilS_ = 0;    // no new enroute aircraft before
    double simTimeS_ = 0;      // of the last call
};

}  // namespace fsim::traffic

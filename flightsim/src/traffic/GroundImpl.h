#pragma once
// A6: what a GroundFlow keeps, private to its .cpp files: GroundFlow.cpp has the line and the
// driving, GroundPlans.cpp the ways.

#include <array>
#include <bitset>

#include "traffic/GroundFlow.h"

namespace fsim::traffic {
namespace ground {

constexpr double kTouchM = 3;          // two circles this close touch
constexpr double kClearOfPlayerM = 5;  // between the circles: the player is in the way
constexpr double kLeastPlayerM = 5;    // of the player's circle
constexpr double kStandsMps = 0.1;     // slower is standing
constexpr int kSizes = 3;              // of SpotSize
constexpr int kMaxDiscs = 4 + 32;      // the player now and soon, and the obstacles

// A path as chords, to tell quickly how near its way comes.
struct Band {
    static constexpr int kMaxChords = 4 * GroundPath::kMaxPieces;
    static constexpr int kGroup = 16;
    struct Chord {
        world::Pt2 a, b;
        double startM = 0, endM = 0, sagM = 0;  // sagM: how far the arc leaves it
    };
    struct Box {  // around one group of chords, their sag included
        world::Pt2 low, high;
        double endM = 0;
    };
    std::array<Chord, kMaxChords> chords{};
    std::array<Box, kMaxChords / kGroup + 1> boxes{};
    int count = 0;

    void make(const GroundPath& path);
    // Whether the way from fromM to its end comes nearer to p than nearM.
    bool within(const world::Pt2& p, double fromM, double nearM) const;
    // ... or the whole of it anywhere near the box.
    bool reaches(const world::Pt2& low, const world::Pt2& high, double fromM, double nearM) const;
};

struct Way {  // of one that moves, or would
    const GroundPath* path = nullptr;
    const Band* band = nullptr;
    double alongM = 0, radiusM = 0;
};
// Whether y's circle, somewhere from where it is to toM, touches the way x still has to go.
bool touches(const Way& y, double toM, const Way& x, double slackM = 0);

struct Disc {  // the player, where it is or will be, or an obstacle
    world::Pt2 at;
    double radiusM = 0;
    bool player = false;
};
// Of the centres: nearer than this a circle of radiusM is in the way of the disc ...
double conflictM(const Disc& d, double radiusM);
// ... and then it stops this far off it.
double keepM(const Disc& d, double radiusM);

struct Discs {
    std::array<Disc, kMaxDiscs> discs{};
    int count = 0;
    void make(const world::LocalFrame& frame, const GroundView& view);
    // The disc in whose way a circle of radiusM at p is, null for none.
    const Disc* at(const world::Pt2& p, double radiusM) const;
};

struct Swap {  // two that have changed places
    std::uint32_t first = 0, second = 0;
    double atS = 0;
};
struct Field {  // one airport
    bool open = false;
    int stepsDone = 0;  // of opening it, 0 when it is closed or open
    const Airport* airport = nullptr;
    world::Pt2 keepFree;
    bool hasKeepFree = false;
    TaxiGraph graph;
    Parking parking;
    FieldRunways runways;
    world::LocalFrame frame;
    const TrafficType* types = nullptr;
    int typeCount = 0;
    const TerrainQuery* terrain = nullptr;
    // Of each size: the half span its ways are searched with, the part of the network each
    // link is in (-1: too little room) and the parts with a spot to drive to.
    std::array<double, kSizes> halfSpanM{};
    std::array<std::array<std::int16_t, kMaxTaxiLinks>, kSizes> part{};
    std::array<std::bitset<2 * kMaxTaxiLinks>, kSizes> withSpot{};
    std::array<bool, kMaxSpots> noseIn{};
    std::array<int, kMaxTraffic> line{};  // slots, the first to go first
    int lineCount = 0;
    unsigned version = 1;  // of the line, its ways and releases
    long ticks = 0;
    std::array<Swap, 16> swaps{};
    int changes = 0;  // of places, since it was opened
};

}  // namespace ground

struct GroundFlow::Impl {
    struct Mover {
        GroundMover pub;
        GroundPath path;
        ground::Band band;
        std::array<GroundPlan::Leg, TaxiRoute::kMaxSteps> legs{};
        int legCount = 0;
        GroundKind kind = GroundKind::Departure;
        int gate = -1, runway = -1;
        double holdEndM = 0;      // Departure: the hold short point
        double runwayAlongM = 0;  // as GroundPlan's
        int released = 0;         // crossings it has been let over
        bool holdReleased = false, halted = false, pushed = false, spotHeld = false;
        double pendingM = 0;        // to be committed to as soon as the line allows
        double freeM = 0;           // it may drive to here, as far as the others go
        double blockedM = 0;        // where its circle would touch the blocker's way
        std::uint32_t blocker = 0;  // who limits it, earlier in the line or not
        unsigned seen = 0;          // the field's version freeM is from

        ground::Way way() const { return {&path, &band, pub.alongM, pub.radiusM}; }
        // To where it must be able to go without touching the way of anybody ahead of it.
        double mustM() const;
    };
    using Field = ground::Field;

    std::array<Field, kMaxGroundFields> fields;
    std::array<Mover, kMaxTraffic> movers;
    TaxiSearch search;
    // What a field that is not open shows.
    TaxiGraph noGraph;
    Parking noParking;
    double stillSinceS = -1, stillS = 0;  // the player stands on the ground

    // Scratch.
    mutable ground::Band trial;
    GroundPlan newPlan;

    // ---- GroundFlow.cpp: the line ---------------------------------------------------------------

    // Where a way may stand in the line of its field, `skip` left out: -1 nowhere. mustM as
    // Mover::mustM.
    int placeFor(const Field& f, const ground::Way& way, double mustM, int skip) const;
    bool standsAt(const Field& f, const ground::Way& way, double mustM, int at, int skip) const;
    void insert(Field& f, int slot, int at);
    void remove(Field& f, int slot);
    int slotOf(const Field& f, std::uint32_t id) const;
    void lookAhead(const Field& f, int slot);
    void changePlaces(Field& f, double nowS);
    void drive(Field& f, int slot, const ground::Discs& discs);
    void updateHold(Mover& m) const;
    // Where in the line it stands when it goes on to toM: where it is when nobody ahead is in that
    // part of its way, else before the first who is, -1 when that one, or one between them, can't
    // stop short of the way it has to go.
    int placeToGo(const Field& f, int slot, double toM) const;
    void commit(Field& f, int slot);

    // ---- GroundPlans.cpp: the ways --------------------------------------------------------------

    void openField(Field& f);
    bool gateFits(const Field& f, int gate, int typeIndex, GroundKind kind) const;
    bool departure(Field& f, int spot, int gate, int typeIndex, const GroundView& view,
                   GroundPlan& out);
    bool arrival(Field& f, int runway, int typeIndex, double alongM, double mps,
                 const GroundView& view, const GroundFlow& flow, GroundPlan& out);
    // Another way for one that moves, into newPlan; startM is where on it it is. False: none.
    bool another(Field& f, int slot, int runway, bool mayTurnRound, const GroundView& view,
                 bool (*gateOk)(const void* context, int gate), const void* context);
};

}  // namespace fsim::traffic

#pragma once
// A6: the taxiways of one airport as a network (TRAFFIC.md section 6): joined points, links between
// junctions, the places where a taxiway meets a runway, and the shortest ways. Built once when the
// airport becomes active. Pure geometry in the airport's local frame (world::LocalFrame at its
// reference point, as FieldRunways). Nothing is allocated after the constructor; every array has a
// fixed size, so an instance is large (keep it on the heap).

#include <array>
#include <cstdint>
#include <memory>

#include "core/NavTypes.h"
#include "traffic/PlayerIntent.h"
#include "world/TaxiwayGeometry.h"

namespace fsim::traffic {

constexpr int kMaxTaxiPoints = 3000;  // of all links' lines, after joining and thinning
constexpr int kMaxTaxiLinks = 1200;
constexpr int kMaxTaxiGates = 400;
constexpr double kTaxiJoinM = 1.0;    // points this close are one
constexpr double kRunwayStripM = 15;  // beyond the pavement's edge: still the runway's strip
constexpr double kHoldShortM = 60;    // of the runway's edge
// From a parking spot to the nearest taxiway point; beside a lane that keeps much free, and for a
// wide aircraft, a spot may be further (Parking).
constexpr double kSpotReachM = 60;

struct TaxiNode {
    world::Pt2 at;
    int firstEnd = 0, endCount = 0;  // of linkEnds()
    int network = 0;                 // nodes with the same number are connected
};
struct TaxiLink {  // a line without junctions, from node a to node b
    int a = -1, b = -1;
    int first = 0, count = 0;  // of points(), both nodes included
    double lenM = 0;
    bool lane = false;          // an OSM taxilane (all of it)
    std::uint16_t crosses = 0;  // the runway ends (bits) whose strip it leads across, 0: none
    float roomM = 1e9f;         // free on either side of the line (Parking works it out)
};
struct TaxiPlace {  // a point on a link
    int link = -1;
    double alongM = 0;  // from its node a
};
// Where a taxiway meets a runway. Listed for both ends of the pair, each in its own frame, sorted
// by runway and then alongM.
struct RunwayGate {
    int runway = -1;     // of Airport::runways
    TaxiPlace place;     // the last point outside the runway's strip: the end of its link
    int toward = 1;      // +1: that is the link's node b, -1: its node a
    double alongM = 0;   // where its line reaches the centerline, from the threshold
    double turnRad = 0;  // from the line toward the runway to the takeoff direction, 0..pi
};

class TaxiGraph {
public:
    TaxiGraph();
    ~TaxiGraph();
    // runways: built from the same airport. An airport without taxiways gives an empty graph; one
    // with too many points gets those that fit, in file order.
    void build(const Airport& airport, const FieldRunways& runways);
    void clear();
    bool empty() const { return linkCount_ == 0; }

    int nodeCount() const { return nodeCount_; }
    int linkCount() const { return linkCount_; }
    int pointCount() const { return pointCount_; }  // of all lines, shared nodes once
    int gateCount() const { return gateCount_; }
    const TaxiNode& node(int i) const { return nodes_[static_cast<std::size_t>(i)]; }
    const TaxiLink& link(int i) const { return links_[static_cast<std::size_t>(i)]; }
    const RunwayGate& gate(int i) const { return gates_[static_cast<std::size_t>(i)]; }
    const world::Pt2* points(const TaxiLink& l) const {
        return &points_[static_cast<std::size_t>(l.first)];
    }
    int linkEnd(int i) const;  // of a node's list: link * 2 + (1 when the link ends there: node b)
    void setRoom(int link, float roomM);
    // Of the line as it leaves the node at a link's end (as linkEnd gives it), over its first 10 m:
    // a unit vector.
    world::Pt2 leaving(int end) const { return leaving_[static_cast<std::size_t>(end)]; }

    world::Pt2 at(const TaxiPlace& p) const;
    // Of the line at a place, toward node b: a unit vector (east, north).
    world::Pt2 direction(const TaxiPlace& p) const;
    // The nearest point of any ordinary link (not one across a runway) within maxM. skipLane: a link
    // to leave out, -1 for none. False when there is none.
    bool nearest(const world::Pt2& p, double maxM, TaxiPlace& out, double& distM,
                 int skipLink = -1) const;
    // Links with a point within radiusM of p, at most maxOut; returns how many.
    int near(const world::Pt2& p, double radiusM, int* out, int maxOut) const;
    // Whether p is on a runway's strip (pavement plus kRunwayStripM, and 60 m past its ends).
    bool onStrip(const world::Pt2& p) const;

private:
    static constexpr int kMaxNodes = 2 * kMaxTaxiLinks;
    // A node's point is stored once for every link that ends there.
    static constexpr int kMaxStored = kMaxTaxiPoints + 2 * kMaxTaxiLinks;
    struct Work;  // what build() needs and nobody else: allocated by the constructor

    // Segments by the square cells they pass through; an item is the caller's segment number.
    struct Grid {
        static constexpr int kSide = 96, kMaxItems = 32768;
        world::Pt2 low;
        double cellM = 1;
        int cols = 0, rows = 0;
        std::array<int, kSide * kSide + 1> first{};  // of each cell, in items
        std::array<std::uint16_t, kMaxItems> items{};
        // ends(i, a, b): the two ends of segment i, false when there is none.
        template <class Ends> void build(int count, const Ends& ends);
        int column(double eM) const;
        int row(double nM) const;
    };
    // A runway pair's strip and pavement, in the frame of its first end.
    struct Strip {
        world::Pt2 thr;
        double dirE = 0, dirN = 1;
        double startM = 0, endM = 0, halfWidthM = 0;  // of the pavement
        std::array<int, 2> end{-1, -1};               // of Airport::runways
        std::uint16_t bits = 0;                       // of those ends
    };

    void makeStrips(const FieldRunways& runways);
    void readLines(const Airport& airport);
    void joinEnds();
    void cutAtStrips();
    void addOrdinaryLinks();
    void addInsideLinks();  // crossings, and where the gates are
    bool addLink(const int* chain, int count, bool lane, std::uint16_t crosses);
    void finishNodes();
    void addGates(const FieldRunways& runways);
    void gridSegments();
    int segmentAt(const TaxiLink& l, double alongM) const;  // index of its first point

    std::unique_ptr<Work> work_;
    std::array<TaxiNode, kMaxNodes> nodes_{};
    std::array<TaxiLink, kMaxTaxiLinks> links_{};
    std::array<world::Pt2, kMaxStored> points_{};
    std::array<double, kMaxStored> along_{};         // of each point, from its link's node a
    std::array<std::uint16_t, kMaxStored> owner_{};  // the link of each point
    std::array<world::Pt2, 2 * kMaxTaxiLinks> leaving_{};
    std::array<int, 2 * kMaxTaxiLinks> ends_{};
    std::array<RunwayGate, kMaxTaxiGates> gates_{};
    std::array<Strip, kMaxRunwayEnds> strips_{};
    Grid grid_;
    int nodeCount_ = 0, linkCount_ = 0, pointCount_ = 0, gateCount_ = 0;
    int stored_ = 0, stripCount_ = 0;
};

struct TaxiRoute {
    static constexpr int kMaxSteps = 256;
    std::array<std::int16_t, kMaxSteps> steps{};  // link * 2 + (1: from b to a)
    int count = 0;
    TaxiPlace from, to;  // on the first and the last step's link
    double lengthM = 0;  // of the lines from `from` to `to`
};
// Parts of links that are closed at the moment (the player stands there).
struct TaxiClosed {
    static constexpr int kMax = 64;
    struct Part {
        int link = -1;
        double fromM = 0, toM = 0;  // along it
    };
    std::array<Part, kMax> parts{};
    int count = 0;
};

// Shortest ways from one place to everywhere: one from() and then any number of questions.
class TaxiSearch {
public:
    TaxiSearch();
    // toward: +1 only toward the link's node b, -1 only toward a, 0 either way. halfSpanM: links
    // with less room are not used. closed may be null.
    void from(const TaxiGraph& graph, const TaxiPlace& place, int toward, double halfSpanM,
              const TaxiClosed* closed = nullptr);
    // Length plus the cost of sharp turns and runway crossings; < 0: out of reach. arrive: +1 only
    // coming from the link's node a (going toward b), -1 only from b, 0 either way.
    double cost(const TaxiPlace& to, int arrive = 0) const;
    bool route(const TaxiPlace& to, int arrive, TaxiRoute& out) const;

private:
    static constexpr int kMaxStates = 2 * kMaxTaxiLinks;  // a link and the way along it

    bool usable(int link) const;
    bool open(int link, double fromM, double toM) const;  // no closed part in between
    void leave(int state, double costAtEnd, int prev, int depth);
    double best(const TaxiPlace& to, int arrive, int& lastState) const;
    bool before(int a, int b) const;
    void up(int at);
    void down(int at);

    const TaxiGraph* graph_ = nullptr;
    TaxiPlace from_;
    int toward_ = 0;
    double needRoomM_ = 0;
    TaxiClosed closed_;
    std::array<double, kMaxStates> entry_{};  // cost on entering it at its first node
    // The state before, or -1 - way for the first step (on from_'s link).
    std::array<std::int16_t, kMaxStates> prev_{};
    std::array<std::int16_t, kMaxStates> depth_{};  // steps up to and with this one
    std::array<std::int16_t, kMaxStates> heap_{};
    std::array<std::int16_t, kMaxStates> slot_{};  // of each state in heap_, -1: not in it
    int heapCount_ = 0;
};

}  // namespace fsim::traffic

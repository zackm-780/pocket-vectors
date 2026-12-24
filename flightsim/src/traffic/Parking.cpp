#include "traffic/Parking.h"

#include <algorithm>
#include <bitset>
#include <cmath>

#include "core/Geo.h"
#include "core/Units.h"
#include "traffic/TrafficSystem.h"

namespace fsim::traffic {
namespace {

using world::Pt2;

constexpr double kJetSpanM = 15;          // wider ones need a paved runway and wide taxilanes
constexpr double kJetLaneM = 21;          // free on either side of a link: an A320's half span + 4
constexpr double kLightLaneM = 9;         // ... where there are no jets
constexpr double kWideLaneM = 36;         // ... beside the links the heavy ones use
constexpr double kHeavyHalfSpanM = 32.5;  // of the widest of them
constexpr double kRunwayClearM = 60;      // from a spot's circle to the pavement
constexpr double kStandMinM = 35, kStandMaxM = 130;  // a stand's own taxilane
constexpr double kStandBackM = 15;                   // from the lane's dead end
constexpr double kWaySlackM = 0.5;                   // a way may touch another circle by this much
constexpr double kRoomReachM = 50;    // links further from a spot's circle keep their room
constexpr float kNoRoomLimit = 1e9f;  // TaxiLink's default
constexpr int kMaxAprons = 64;        // the largest ones
constexpr int kMaxSegments = kMaxTaxiPoints + kMaxTaxiLinks;  // of the links' lines
constexpr int kMaxRing = 512;         // of an outline's points; longer ones lose some
constexpr int kMaxCandidates = 4096;  // grid places of one size, all aprons
constexpr int kLargeHeavy = 4, kLargeAirliner = 44, kLargeLight = 40;
constexpr int kJetFieldAirliner = 6, kJetFieldGrid = 3;  // airliners at other airports
constexpr double kMinShare = 0.3, kMaxShare = 0.6;       // of the spots, filled
constexpr double kReachableShare = 0.6;                  // of the reachable ones, at most
constexpr double kJetShare = 0.6;                        // of those parked at a large airport
constexpr int kMaxParkedHeavy = 2;

constexpr double radiusOf(SpotSize size) {
    return 0.5 * kSpotSpacingM[static_cast<int>(size)];
}
// How far from its joint a spot may be, beside a link that keeps widthM free.
constexpr double reachM(double radiusM, double widthM) {
    return std::max(kSpotReachM, 2 * radiusM + widthM);
}
constexpr double kMaxReachM = reachM(radiusOf(SpotSize::Heavy), kWideLaneM);

double square(double v) {
    return v * v;
}
// Squared, as all that is asked for every place of a grid. tOut: how far along, 0..1.
double segmentSqM(const Pt2& p, const Pt2& a, const Pt2& b, double* tOut = nullptr) {
    const double e = b.eM - a.eM, n = b.nM - a.nM, len2 = e * e + n * n;
    const double t =
        len2 > 0 ? std::clamp(((p.eM - a.eM) * e + (p.nM - a.nM) * n) / len2, 0.0, 1.0) : 0.0;
    if (tOut) *tOut = t;
    return square(p.eM - a.eM - t * e) + square(p.nM - a.nM - t * n);
}
double distM(const Pt2& a, const Pt2& b) {  // not hypot: too slow for how often this is asked
    return std::sqrt(square(a.eM - b.eM) + square(a.nM - b.nM));
}
double segmentM(const Pt2& p, const Pt2& a, const Pt2& b) {
    return std::sqrt(segmentSqM(p, a, b));
}
double lineM(const TaxiGraph& graph, int link, const Pt2& p) {
    const TaxiLink& l = graph.link(link);
    const Pt2* points = graph.points(l);
    double best = 1e18;
    for (int i = 1; i < l.count; ++i)
        best = std::min(best, segmentSqM(p, points[i - 1], points[i]));
    return std::sqrt(best);
}
double pavementM(const FieldRunways& runways, const Pt2& p) {
    double nearest = 1e9;
    for (int i = 0; i < runways.count(); ++i) {
        const RunwayEnd& r = runways[i];
        const double e = p.eM - r.thr.eM, n = p.nM - r.thr.nM;
        const double alongM = e * r.dirE + n * r.dirN, rightM = e * r.dirN - n * r.dirE;
        const Pt2 off{std::max({r.startM - alongM, alongM - r.endM, 0.0}),
                      std::max(std::fabs(rightM) - r.halfWidthM, 0.0)};
        nearest = std::min(nearest, distM(off, {}));
    }
    return nearest;
}

// Whether some runway here takes the type; jets only paved ones.
bool usable(const TrafficType& t, const Airport& airport) {
    const bool paved = t.hardRunwayOnly || t.wingspanM > kJetSpanM;
    return std::any_of(airport.runways.begin(), airport.runways.end(), [&](const Runway& r) {
        return (r.hard || !paved) && r.lengthFt >= t.minRunwayFt;
    });
}

}  // namespace

SpotSize spotSizeFor(const TrafficType& type) {
    const double acrossM = std::max(type.wingspanM, type.shape.lengthM);
    if (acrossM <= kSpotSpacingM[0]) return SpotSize::Light;
    return acrossM <= kSpotSpacingM[1] ? SpotSize::Airliner : SpotSize::Heavy;
}

TrafficPose parkedPose(const ParkingSpot& spot, const FieldRunways& runways,
                       const TerrainQuery& terrain) {
    const Airport& airport = *runways.airport();
    const LatLon where = world::LocalFrame(airport.latDeg, airport.lonDeg).toLatLon(spot.at);
    TrafficPose p;
    p.latDeg = where.latDeg;
    p.lonDeg = where.lonDeg;
    p.altMslFt = mToFt(terrain.elevationM(where.latDeg, where.lonDeg));
    p.headingTrueRad = p.trackTrueRad = spot.headingTrueRad;
    p.onGround = p.gearDown = true;
    return p;
}

struct Parking::Work {
    struct Area {
        int apron = 0;  // of Airport::aprons
        double m2 = 0;
        Pt2 low, high;
        int next = 0, end = 0;  // its candidates not yet taken
    };
    struct Candidate {
        Pt2 at;
        TaxiPlace joint;
        double offM = 0;  // to the joint
    };
    // A straight piece of a link's line.
    struct Segment {
        Pt2 a, b;
        double alongM = 0, lenM = 0;  // of a on the link, and to b
        int link = 0;
        bool crosses = false;  // a runway: stood off, but nobody joins it
    };
    // ... one near the apron at hand, in its grid's frame.
    struct Near {
        Segment s;
        double lowX = 0, highX = 0, lowY = 0, highY = 0;  // outside these it is too far
        double keepSqM = 0, reachSqM = 0;  // no closer to a spot; no further for its joint
    };

    const Airport* airport = nullptr;
    const FieldRunways* runways = nullptr;
    TaxiGraph* graph = nullptr;
    const Pt2* keepFree = nullptr;
    double laneHalfM = 0;
    std::array<Area, kMaxAprons> areas{};  // largest first
    int areaCount = 0;
    std::array<Pt2, kMaxRing> ring{};  // of one apron
    int ringCount = 0;
    std::array<int, kMaxRing> row{};  // edges near one row of the grid
    std::array<Candidate, kMaxCandidates> candidates{};
    int candidateCount = 0;
    std::array<Candidate, kMaxSpots> phase{}, best{};  // of one apron
    std::bitset<kMaxTaxiLinks> standLane;              // dead ends on an apron
    std::bitset<2 * kMaxTaxiLinks> gated;              // networks that reach a runway
    std::array<int, kMaxTaxiLinks> close{};
    std::array<Segment, kMaxSegments> segments{};  // of all links
    int segmentCount = 0;
    std::array<Near, kMaxSegments> nearby{};
    std::array<int, kMaxSegments> rowNearby{};  // of nearby, within reach of one row
    std::bitset<kMaxTaxiLinks> wide;            // links a heavy one needs
    TaxiSearch search;
    TaxiRoute route;

    double widthM(int link) const {
        return wide.test(static_cast<std::size_t>(link)) ? kWideLaneM : laneHalfM;
    }
    void listSegments() {
        segmentCount = 0;
        for (int i = 0; i < graph->linkCount(); ++i) {
            const TaxiLink& l = graph->link(i);
            const Pt2* p = graph->points(l);
            double alongM = 0;
            for (int k = 1; k < l.count; ++k) {
                const double lenM = distM(p[k - 1], p[k]);
                segments[static_cast<std::size_t>(segmentCount++)] = {
                    p[k - 1], p[k], alongM, lenM, i, l.crosses != 0};
                alongM += lenM;
            }
        }
    }

    void loadRing(int apron) {
        const world::LocalFrame frame(airport->latDeg, airport->lonDeg);
        const std::vector<LatLon>& points = airport->aprons[static_cast<std::size_t>(apron)].points;
        const std::size_t step = (points.size() + kMaxRing - 1) / kMaxRing;
        ringCount = 0;
        for (std::size_t i = 0; i < points.size(); i += step)
            ring[static_cast<std::size_t>(ringCount++)] = frame.toLocal(points[i]);
    }
    const Pt2& corner(int i) const { return ring[static_cast<std::size_t>(i % ringCount)]; }

    void listAreas() {
        areaCount = 0;
        for (int i = 0; i < static_cast<int>(airport->aprons.size()); ++i) {
            if (airport->aprons[static_cast<std::size_t>(i)].points.size() < 3) continue;
            loadRing(i);
            Area a{i, 0, corner(0), corner(0), 0, 0};
            for (int k = 0; k < ringCount; ++k) {
                const Pt2 &p = corner(k), &q = corner(k + 1);
                a.m2 += 0.5 * (p.eM * q.nM - q.eM * p.nM);
                a.low = {std::min(a.low.eM, p.eM), std::min(a.low.nM, p.nM)};
                a.high = {std::max(a.high.eM, p.eM), std::max(a.high.nM, p.nM)};
            }
            a.m2 = std::fabs(a.m2);
            int at = areaCount;
            while (at > 0 && areas[static_cast<std::size_t>(at - 1)].m2 < a.m2) --at;
            if (at == kMaxAprons) continue;
            areaCount = std::min(areaCount + 1, kMaxAprons);
            for (int k = areaCount - 1; k > at; --k)
                areas[static_cast<std::size_t>(k)] = areas[static_cast<std::size_t>(k - 1)];
            areas[static_cast<std::size_t>(at)] = a;
        }
    }

    bool onApron(const Pt2& p) {
        for (int i = 0; i < areaCount; ++i) {
            const Area& a = areas[static_cast<std::size_t>(i)];
            if (p.eM < a.low.eM || p.eM > a.high.eM || p.nM < a.low.nM || p.nM > a.high.nM)
                continue;
            loadRing(a.apron);
            bool inside = false;
            for (int k = 0; k < ringCount; ++k) {
                const Pt2 &u = corner(k), &v = corner(k + 1);
                if ((u.nM > p.nM) != (v.nM > p.nM) &&
                    p.eM < u.eM + (v.eM - u.eM) * (p.nM - u.nM) / (v.nM - u.nM))
                    inside = !inside;
            }
            if (inside) return true;
        }
        return false;
    }

    // The end of a link where a stand may be: 0 node a, 1 node b.
    bool deadEnd(const TaxiLink& l, int side) const {
        return graph->node(side == 0 ? l.a : l.b).endCount == 1;
    }
    void findStandLanes() {
        standLane.reset();
        for (int i = 0; i < graph->linkCount(); ++i) {
            const TaxiLink& l = graph->link(i);
            if (!l.lane || l.crosses != 0 || l.lenM < kStandMinM || l.lenM > kStandMaxM) continue;
            for (int side = 0; side < 2; ++side)
                if (deadEnd(l, side) && onApron(graph->node(side == 0 ? l.a : l.b).at))
                    standLane.set(static_cast<std::size_t>(i));
        }
    }
};

Parking::Parking() : work_(std::make_unique<Work>()) {
    clear();
}
Parking::~Parking() = default;

void Parking::clear() {
    count_ = typeCount_ = parkedCount_ = triangles_ = 0;
    parked_.fill(-1);
    spotTriangles_.fill(0);
    heldBy_.fill(0);
    apronMiddle_ = {};
}

void Parking::build(const Airport& airport, const FieldRunways& runways, TaxiGraph& graph,
                    const TrafficType* types, int typeCount, const world::Pt2* keepFree) {
    clear();
    typeCount_ = typeCount;
    Work& w = *work_;
    w.airport = &airport;
    w.runways = &runways;
    w.graph = &graph;
    w.keepFree = keepFree;

    bool jets = false, heavies = false;
    for (int i = 0; i < typeCount; ++i) {
        if (!usable(types[i], airport)) continue;
        jets = jets || types[i].wingspanM > kJetSpanM;
        heavies = heavies || spotSizeFor(types[i]) == SpotSize::Heavy;
    }
    w.laneHalfM = jets ? kJetLaneM : kLightLaneM;
    w.gated.reset();
    for (int i = 0; i < graph.gateCount(); ++i)
        w.gated.set(
            static_cast<std::size_t>(graph.node(graph.link(graph.gate(i).place.link).a).network));
    w.listAreas();
    if (w.areaCount > 0) {
        const Work::Area& a = w.areas[0];
        apronMiddle_ = {0.5 * (a.low.eM + a.high.eM), 0.5 * (a.low.nM + a.high.nM)};
    }
    w.findStandLanes();
    w.listSegments();
    w.wide.reset();
    for (int i = 0; i < graph.linkCount(); ++i) graph.setRoom(i, kNoRoomLimit);

    const bool large = airport.type == AirportType::Large;
    const int airliners = !jets ? 0 : large ? kLargeAirliner : kJetFieldAirliner;
    if (large && heavies) addGrid(SpotSize::Heavy, kLargeHeavy, false);
    const int heavyCount = count_;
    addStands(jets ? SpotSize::Airliner : SpotSize::Light, jets ? airliners : kMaxSpots);
    const int stands = count_ - heavyCount;
    if (jets)
        addGrid(SpotSize::Airliner,
                large ? airliners - stands : std::min(kJetFieldGrid, airliners - stands), true);
    int light = 0;
    for (int i = 0; i < count_; ++i) light += spot(i).size == SpotSize::Light;
    addGrid(SpotSize::Light, large ? kLargeLight - light : kMaxSpots, true);
    setRooms();
}

bool Parking::clearOfSpots(const Pt2& at, double radiusM) const {
    for (int i = 0; i < count_; ++i) {
        const ParkingSpot& s = spot(i);
        const double sumM = radiusM + s.radiusM;
        // Too far for it and for its way.
        if (std::fabs(at.eM - s.at.eM) > sumM + kMaxReachM ||
            std::fabs(at.nM - s.at.nM) > sumM + kMaxReachM)
            continue;
        if (square(at.eM - s.at.eM) + square(at.nM - s.at.nM) < square(sumM - 1e-6)) return false;
        // Nor in the way of one that can be driven to.
        if (s.reachable && segmentSqM(at, s.jointAt, s.at) < square(sumM - kWaySlackM))
            return false;
    }
    return true;
}

void Parking::add(ParkingSpot s) {
    Work& w = *work_;
    const TaxiGraph& graph = *w.graph;
    s.reachable =
        w.gated.test(static_cast<std::size_t>(graph.node(graph.link(s.joint.link).a).network));
    for (int i = 0; i < count_; ++i) {
        const ParkingSpot& o = spot(i);
        const double sumM = s.radiusM + o.radiusM - kWaySlackM;
        if (segmentM(o.at, s.jointAt, s.at) < sumM) s.reachable = false;
        // On a stand's lane, only between the junction and the one that stands there.
        if (o.stand && !s.stand && o.joint.link == s.joint.link) {
            const double endM = o.joint.alongM > 0.5 * graph.link(o.joint.link).lenM
                                    ? graph.link(o.joint.link).lenM
                                    : 0.0;
            if (std::fabs(s.joint.alongM - endM) < std::fabs(o.joint.alongM - endM) + sumM)
                s.reachable = false;
        }
    }
    s.blocked = w.keepFree && distM(*w.keepFree, s.at) < kKeepFreeM + s.radiusM;
    if (s.size == SpotSize::Heavy && s.reachable) s.reachable = keepWay(s);
    spots_[static_cast<std::size_t>(count_++)] = s;
}

bool Parking::keepWay(const ParkingSpot& s) {
    Work& w = *work_;
    const TaxiGraph& graph = *w.graph;
    // From a link already searched the ways are the same ones.
    for (int i = 0; i < count_; ++i)
        if (spot(i).size == SpotSize::Heavy && spot(i).reachable &&
            spot(i).joint.link == s.joint.link)
            return true;
    // Heavy ones stand well off every link, so all have room for them; the way back is the same.
    w.search.from(graph, s.joint, 0, kHeavyHalfSpanM);
    bool found = false;
    for (int i = 0; i < graph.gateCount(); ++i) {
        const RunwayGate& gate = graph.gate(i);
        if (!w.search.route(gate.place, gate.toward, w.route)) continue;
        found = true;
        for (int k = 0; k < w.route.count; ++k)
            w.wide.set(static_cast<std::size_t>(w.route.steps[static_cast<std::size_t>(k)] / 2));
    }
    return found;
}

void Parking::addStands(SpotSize size, int most) {
    Work& w = *work_;
    const TaxiGraph& graph = *w.graph;
    const double radiusM = radiusOf(size);
    const int end = std::min(count_ + most, kMaxSpots);
    for (int i = 0; i < graph.linkCount(); ++i) {
        // None on a heavy one's way.
        if (!w.standLane.test(static_cast<std::size_t>(i)) ||
            w.wide.test(static_cast<std::size_t>(i)))
            continue;
        const TaxiLink& l = graph.link(i);
        for (int side = 0; side < 2 && count_ < end; ++side) {
            if (!w.deadEnd(l, side) || !w.onApron(graph.node(side == 0 ? l.a : l.b).at)) continue;
            ParkingSpot s;
            s.size = size;
            s.radiusM = radiusM;
            s.stand = true;
            s.joint = {i, side == 0 ? kStandBackM : l.lenM - kStandBackM};
            s.at = s.jointAt = graph.at(s.joint);
            if (pavementM(*w.runways, s.at) < kRunwayClearM + radiusM ||
                !clearOfSpots(s.at, radiusM))
                continue;
            // Clear of every link but the other stands' own taxilanes.
            const int n = graph.near(s.at, radiusM + kWideLaneM, w.close.data(), kMaxTaxiLinks);
            if (std::any_of(w.close.begin(), w.close.begin() + n, [&](int other) {
                    const std::size_t o = static_cast<std::size_t>(other);
                    return (!w.standLane.test(o) || w.wide.test(o)) &&
                           lineM(graph, other, s.at) < radiusM + w.widthM(other) - 1e-6;
                }))
                continue;
            const Pt2 toB = graph.direction(s.joint);
            const double out = side == 0 ? 1.0 : -1.0;  // toward the junction
            s.headingTrueRad = static_cast<float>(wrap2Pi(std::atan2(out * toB.eM, out * toB.nM)));
            add(s);
        }
    }
}

// The places of the best of 2 x 2 phases of a grid along the loaded ring's longest edge, into
// best; no more than want.
int Parking::scanApron(const Pt2& low, const Pt2& high, SpotSize size, int want) {
    Work& w = *work_;
    const double radiusM = radiusOf(size), pitchM = 2 * radiusM;
    const double radiusSqM = square(radiusM - 1e-6);
    int longest = 0;
    double longestSqM = 0;
    for (int k = 0; k < w.ringCount; ++k) {
        const Pt2 &a = w.corner(k), &b = w.corner(k + 1);
        const double sqM = square(b.eM - a.eM) + square(b.nM - a.nM);
        if (sqM > longestSqM) longest = k, longestSqM = sqM;
    }
    if (longestSqM <= 0) return 0;
    const Pt2 origin = w.corner(longest), to = w.corner(longest + 1);
    const double lenM = std::sqrt(longestSqM);
    const Pt2 along{(to.eM - origin.eM) / lenM, (to.nM - origin.nM) / lenM};
    // The grid's own frame: x along that edge, y across.
    const auto turned = [&](const Pt2& p) {
        const double e = p.eM - origin.eM, n = p.nM - origin.nM;
        return Pt2{e * along.eM + n * along.nM, n * along.eM - e * along.nM};
    };
    double lowX = 1e9, highX = -1e9, lowY = 1e9, highY = -1e9;
    for (int k = 0; k < w.ringCount; ++k) {
        Pt2& p = w.ring[static_cast<std::size_t>(k)];
        p = turned(p);
        lowX = std::min(lowX, p.eM);
        highX = std::max(highX, p.eM);
        lowY = std::min(lowY, p.nM);
        highY = std::max(highY, p.nM);
    }
    if (highX - lowX < pitchM || highY - lowY < pitchM) return 0;
    // The pieces of links that matter to a place on this apron.
    int nearby = 0;
    for (int i = 0; i < w.segmentCount; ++i) {
        Work::Near n;
        n.s = w.segments[static_cast<std::size_t>(i)];
        const Pt2 &a = n.s.a, &b = n.s.b;
        if (std::max(a.eM, b.eM) < low.eM - kMaxReachM ||
            std::min(a.eM, b.eM) > high.eM + kMaxReachM ||
            std::max(a.nM, b.nM) < low.nM - kMaxReachM ||
            std::min(a.nM, b.nM) > high.nM + kMaxReachM)
            continue;
        n.s.a = turned(n.s.a);
        n.s.b = turned(n.s.b);
        // A heavy one rolls in between its neighbours: every link keeps it as far off.
        const double widthM = w.widthM(n.s.link);
        const double keepM = radiusM + (size == SpotSize::Heavy ? kWideLaneM : widthM) - 1e-6;
        const double farM = std::max(reachM(radiusM, widthM), keepM);
        n.lowX = std::min(n.s.a.eM, n.s.b.eM) - farM;
        n.highX = std::max(n.s.a.eM, n.s.b.eM) + farM;
        n.lowY = std::min(n.s.a.nM, n.s.b.nM) - farM;
        n.highY = std::max(n.s.a.nM, n.s.b.nM) + farM;
        if (n.highX < lowX || n.lowX > highX || n.highY < lowY || n.lowY > highY) continue;
        n.keepSqM = square(keepM);
        n.reachSqM = square(reachM(radiusM, widthM));
        w.nearby[static_cast<std::size_t>(nearby++)] = n;
    }
    if (nearby == 0) return 0;

    // Light ones lie so close that two phases will do, on the diagonal; the others try all four.
    const int phases = size == SpotSize::Light ? 2 : 4;
    int most = 0;
    for (int i = 0; i < phases && most < want; ++i) {
        const int phase = size == SpotSize::Light ? 3 * i : i;
        int found = 0;
        for (double y = lowY + radiusM + (phase / 2) * radiusM;
             y <= highY - radiusM + 1e-6 && found < want; y += pitchM) {
            int links = 0;
            for (int k = 0; k < nearby; ++k) {
                const Work::Near& n = w.nearby[static_cast<std::size_t>(k)];
                if (y >= n.lowY && y <= n.highY) w.rowNearby[static_cast<std::size_t>(links++)] = k;
            }
            if (links == 0) continue;
            int edges = 0;
            for (int k = 0; k < w.ringCount; ++k) {
                const double a = w.corner(k).nM, b = w.corner(k + 1).nM;
                if (std::min(a, b) <= y + radiusM && std::max(a, b) >= y - radiusM)
                    w.row[static_cast<std::size_t>(edges++)] = k;
            }
            for (double x = lowX + radiusM + (phase % 2) * radiusM;
                 x <= highX - radiusM + 1e-6 && found < want; x += pitchM) {
                // Off every link, with the nearest within reach: the joint.
                const Work::Near* joint = nullptr;
                bool clear = true;
                double bestSqM = 1e18, bestT = 0, t = 0;
                for (int k = 0; k < links && clear; ++k) {
                    const Work::Near& n = w.nearby[static_cast<std::size_t>(
                        w.rowNearby[static_cast<std::size_t>(k)])];
                    if (x < n.lowX || x > n.highX) continue;
                    const double sqM = segmentSqM({x, y}, n.s.a, n.s.b, &t);
                    clear = sqM >= n.keepSqM;
                    if (sqM < bestSqM && !n.s.crosses) joint = &n, bestSqM = sqM, bestT = t;
                }
                if (!clear || !joint || bestSqM > joint->reachSqM) continue;
                // The whole circle inside the ring.
                bool inside = false;
                for (int k = 0; k < edges && clear; ++k) {
                    const int e = w.row[static_cast<std::size_t>(k)];
                    const Pt2 &a = w.corner(e), &b = w.corner(e + 1);
                    if ((a.nM > y) != (b.nM > y) &&
                        x < a.eM + (b.eM - a.eM) * (y - a.nM) / (b.nM - a.nM))
                        inside = !inside;
                    clear = segmentSqM({x, y}, a, b) >= radiusSqM;
                }
                if (!inside || !clear) continue;
                Work::Candidate c;
                c.at = {origin.eM + x * along.eM - y * along.nM,
                        origin.nM + x * along.nM + y * along.eM};
                if (pavementM(*w.runways, c.at) < kRunwayClearM + radiusM ||
                    !clearOfSpots(c.at, radiusM))
                    continue;
                c.joint = {joint->s.link, joint->s.alongM + bestT * joint->s.lenM};
                c.offM = std::sqrt(bestSqM);
                w.phase[static_cast<std::size_t>(found++)] = c;
            }
        }
        if (found > most) {
            most = found;
            std::copy(w.phase.begin(), w.phase.begin() + found, w.best.begin());
        }
    }
    return most;
}

void Parking::addGrid(SpotSize size, int most, bool shared) {
    Work& w = *work_;
    int want = std::min(most, kMaxSpots - count_);
    if (want <= 0) return;
    w.candidateCount = 0;
    for (int i = 0; i < w.areaCount; ++i) {
        Work::Area& a = w.areas[static_cast<std::size_t>(i)];
        w.loadRing(a.apron);
        const int found =
            std::min(scanApron(a.low, a.high, size, want), kMaxCandidates - w.candidateCount);
        // The nearest the taxiway first.
        std::sort(w.best.begin(), w.best.begin() + found,
                  [](const Work::Candidate& p, const Work::Candidate& q) {
                      if (p.offM != q.offM) return p.offM < q.offM;
                      return p.at.eM != q.at.eM ? p.at.eM < q.at.eM : p.at.nM < q.at.nM;
                  });
        a.next = w.candidateCount;
        std::copy(w.best.begin(), w.best.begin() + found, w.candidates.begin() + w.candidateCount);
        a.end = w.candidateCount += found;
    }
    const double radiusM = radiusOf(size);
    for (bool took = true; took && want > 0;) {
        took = false;
        for (int i = 0; i < w.areaCount && want > 0; ++i) {
            Work::Area& a = w.areas[static_cast<std::size_t>(i)];
            while (a.next < a.end && want > 0) {
                const Work::Candidate& c = w.candidates[static_cast<std::size_t>(a.next++)];
                if (!clearOfSpots(c.at, radiusM)) continue;
                ParkingSpot s;
                s.at = c.at;
                s.size = size;
                s.radiusM = radiusM;
                s.joint = c.joint;
                s.jointAt = w.graph->at(c.joint);
                s.headingTrueRad = static_cast<float>(
                    wrap2Pi(std::atan2(s.jointAt.eM - s.at.eM, s.jointAt.nM - s.at.nM)));
                add(s);
                --want;
                took = true;
                if (shared) break;
            }
        }
    }
}

void Parking::setRooms() {
    Work& w = *work_;
    TaxiGraph& graph = *w.graph;
    for (int i = 0; i < count_; ++i) {
        const ParkingSpot& s = spot(i);
        const int n = graph.near(s.at, s.radiusM + kRoomReachM, w.close.data(), kMaxTaxiLinks);
        for (int k = 0; k < n; ++k) {
            const int link = w.close[static_cast<std::size_t>(k)];
            if (s.stand && link == s.joint.link) continue;
            const float roomM = static_cast<float>(lineM(graph, link, s.at) - s.radiusM);
            graph.setRoom(link, std::min(graph.link(link).roomM, roomM));
        }
    }
    // Nobody is sent along a lane that another stand's circle cuts into.
    for (int i = 0; i < count_; ++i) {
        ParkingSpot& s = spots_[static_cast<std::size_t>(i)];
        if (graph.link(s.joint.link).roomM < w.laneHalfM - kWaySlackM) s.reachable = false;
    }
}

bool Parking::park(int i, int typeIndex, const TrafficType* types) {
    const std::size_t k = static_cast<std::size_t>(i);
    const int triangles = types[typeIndex].shape.triangles;
    if (spot(i).blocked || parked_[k] >= 0 || parkedCount_ >= kMaxParked ||
        triangles_ + triangles > kMaxParkedTriangles)
        return false;
    parked_[k] = typeIndex;
    spotTriangles_[k] = triangles;
    triangles_ += triangles;
    ++parkedCount_;
    return true;
}

void Parking::unpark(int i) {
    const std::size_t k = static_cast<std::size_t>(i);
    if (parked_[k] < 0) return;
    parked_[k] = -1;
    triangles_ -= spotTriangles_[k];
    spotTriangles_[k] = 0;
    --parkedCount_;
}

void Parking::fill(const Airport& airport, const TrafficType* types) {
    for (int i = 0; i < count_; ++i) unpark(i);
    std::uint64_t seed = 1469598103934665603ull;  // FNV-1a of the ident
    for (const char c : airport.ident)
        seed = (seed ^ static_cast<unsigned char>(c)) * 1099511628211ull;
    TrafficRng rng(seed);

    const int share = static_cast<int>(std::lround(rng.uniform(kMinShare, kMaxShare) * count_));
    const int wanted =
        std::min(kMaxParked, std::max(static_cast<int>(std::ceil(kMinShare * count_)),
                                      std::min(share, static_cast<int>(kMaxShare * count_))));
    // How many of each size may be taken: all the unreachable ones, and a share of the others.
    std::array<int, 3> reachable{}, room{};
    int lights = 0;
    for (int i = 0; i < count_; ++i) {
        reachable[static_cast<std::size_t>(spot(i).size)] += spot(i).reachable;
        lights += spot(i).size == SpotSize::Light;
    }
    for (std::size_t k = 0; k < room.size(); ++k)
        room[k] = static_cast<int>(kReachableShare * reachable[k]);
    lights += room[0] - reachable[0];

    // By chance; at a large airport the airliners first, those nearest the largest apron's middle.
    const bool large = airport.type == AirportType::Large;
    std::array<int, kMaxSpots> order{};
    int jets = 0, n = 0;
    for (int i = 0; large && i < count_; ++i)
        if (spot(i).size != SpotSize::Light) order[static_cast<std::size_t>(n++)] = i;
    jets = n;
    std::sort(order.begin(), order.begin() + jets, [&](int a, int b) {
        const double da = distM(spot(a).at, apronMiddle_), db = distM(spot(b).at, apronMiddle_);
        return da != db ? da < db : a < b;
    });
    for (int i = 0; i < count_; ++i)
        if (!large || spot(i).size == SpotSize::Light) order[static_cast<std::size_t>(n++)] = i;
    for (int i = n - 1; i > jets; --i)
        std::swap(order[static_cast<std::size_t>(i)],
                  order[static_cast<std::size_t>(jets + rng.index(i - jets + 1))]);

    // The choice is made as if no spot were blocked, so the rest looks the same either way.
    int chosen = 0, heavies = 0, triangles = 0;
    std::bitset<kMaxSpots> done;
    const auto take = [&](int i) {
        const ParkingSpot& s = spot(i);
        const std::size_t size = static_cast<std::size_t>(s.size);
        if (done.test(static_cast<std::size_t>(i)) || (s.reachable && room[size] <= 0) ||
            (s.size == SpotSize::Heavy && heavies >= kMaxParkedHeavy))
            return;
        const auto fitting = [&](int t) {
            return spotSizeFor(types[t]) == s.size && usable(types[t], airport);
        };
        double total = 0;
        for (int t = 0; t < typeCount_; ++t)
            if (fitting(t)) total += types[t].weight;
        if (total <= 0) return;
        double pick = rng.uniform() * total;
        int type = -1;
        for (int t = 0; t < typeCount_ && pick >= 0; ++t)
            if (fitting(t) && types[t].weight > 0) {
                type = t;
                pick -= types[t].weight;
            }
        if (triangles + types[type].shape.triangles > kMaxParkedTriangles) return;
        done.set(static_cast<std::size_t>(i));
        triangles += types[type].shape.triangles;
        ++chosen;
        heavies += s.size == SpotSize::Heavy;
        room[size] -= s.reachable;
        if (heldBy(i) == 0) park(i, type, types);
    };
    const auto takeFrom = [&](int first, int end, int most) {
        for (int k = first; k < end && chosen < most; ++k) take(order[static_cast<std::size_t>(k)]);
    };
    // One heavy one first, to be seen; with two spots or more another stays free for arrivals.
    const auto heavy = [this](int i) { return spot(i).size == SpotSize::Heavy; };
    if (std::count_if(order.begin(), order.begin() + jets, heavy) >= 2)
        for (int k = 0; k < jets && heavies == 0; ++k)
            if (heavy(order[static_cast<std::size_t>(k)])) take(order[static_cast<std::size_t>(k)]);
    // More jets than their share only where the light spots will not make up the number.
    takeFrom(0, jets, std::max(static_cast<int>(kJetShare * wanted), wanted - lights));
    takeFrom(jets, n, wanted);
}

}  // namespace fsim::traffic

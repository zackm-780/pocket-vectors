// The ways that the moving aircraft of an airport are given: from a spot to a runway, from a runway
// to a spot and another way for one that is under way.

#include <algorithm>
#include <cmath>

#include "core/Units.h"
#include "traffic/GroundImpl.h"

namespace fsim::traffic {
namespace {

using world::Pt2;

constexpr double kClassHalfSpanM[ground::kSizes] = {5.6, 18, 32.5};  // of each SpotSize
constexpr double kRoomBesideM = 3;  // beside the wingtip, as TaxiSearch asks
constexpr double kLeastTaxiRadiusM = 8, kTaxiRadiusSpans = 0.4;
constexpr double kLeastRunwayRadiusM = 15;              // on and off the runway, or half the span
constexpr double kMostRunwayTurnRad = degToRad(100.5);  // at the centerline
constexpr double kPastCornerM = 3;                      // a departure's way goes on this far
constexpr double kLineUpMps = ktToMps(8);
constexpr double kRunwayBrakeMps2 = 2;
constexpr double kHoldLookM = 160;     // back along the way for the hold short point
constexpr double kOffPavementM = 5;    // between a circle that stops and the pavement
constexpr double kSpotShare = 0.8;     // of a spot's circle, kept off with ...
constexpr double kSpotMarginM = 1;     // ... half the span and this
constexpr double kOwnTurnM = 25;       // ... but for this far where it turns round on its own spot
constexpr double kOwnSpotTurnM = 1.5;  // radius of turning round on its own spot, between others
constexpr double kSpotStepM = 4;
constexpr double kClosedStepM = 4;
constexpr int kGateTries = 3, kSpotTries = 2, kRerouteSpotTries = 8;

double distM(const Pt2& a, const Pt2& b) {
    const double e = b.eM - a.eM, n = b.nM - a.nM;
    return std::sqrt(e * e + n * n);
}
double radiusOf(const TrafficType& type) {
    return 0.5 * std::max(type.wingspanM, type.shape.lengthM);
}
double taxiRadiusM(const TrafficType& type) {
    return std::max(kLeastTaxiRadiusM, kTaxiRadiusSpans * type.wingspanM);
}
double runwayRadiusM(const TrafficType& type) {
    return std::max(kLeastRunwayRadiusM, 0.5 * type.wingspanM);
}
Pt2 onRunway(const RunwayEnd& r, double alongM) {
    return {r.thr.eM + r.dirE * alongM, r.thr.nM + r.dirN * alongM};
}
// Between the landing direction and the way from a to b.
double offRunwayRad(const RunwayEnd& r, const Pt2& a, const Pt2& b) {
    const double e = b.eM - a.eM, n = b.nM - a.nM;
    return std::fabs(std::atan2(e * r.dirN - n * r.dirE, e * r.dirE + n * r.dirN));
}
// From p to the nearest of the pavements in `bits`.
double pavementM(const FieldRunways& runways, std::uint16_t bits, const Pt2& p) {
    double nearest = 1e9;
    for (int i = 0; i < runways.count(); ++i) {
        if ((bits >> i & 1u) == 0) continue;
        const RunwayEnd& r = runways[i];
        const double e = p.eM - r.thr.eM, n = p.nM - r.thr.nM;
        const double alongM = e * r.dirE + n * r.dirN, rightM = e * r.dirN - n * r.dirE;
        nearest = std::min(nearest, distM({}, {std::max({r.startM - alongM, alongM - r.endM, 0.0}),
                                               std::max(std::fabs(rightM) - r.halfWidthM, 0.0)}));
    }
    return nearest;
}
// The pavements the line from a to b comes within reachM of, both ends of each.
std::uint16_t pavementsBy(const FieldRunways& runways, const Pt2& a, const Pt2& b, double reachM) {
    std::uint16_t bits = 0;
    const int steps = static_cast<int>(distM(a, b) / 2) + 1;
    for (int i = 0; i < runways.count(); ++i) {
        const std::uint16_t bit = static_cast<std::uint16_t>(1u << i);
        for (int k = 0; k <= steps; ++k) {
            const double t = static_cast<double>(k) / steps;
            if (pavementM(runways, bit, {a.eM + t * (b.eM - a.eM), a.nM + t * (b.nM - a.nM)}) >=
                reachM)
                continue;
            bits = static_cast<std::uint16_t>(bits | bit);
            if (runways[i].opposite >= 0)
                bits = static_cast<std::uint16_t>(bits | 1u << runways[i].opposite);
            break;
        }
    }
    return bits;
}

// The hold short point before gateM, not before lowM: -1 when there is no room for the circle.
double holdAtM(const GroundPath& path, const FieldRunways& runways, std::uint16_t bits,
               double gateM, double lowM, double radiusM) {
    const double endM = std::max({lowM, gateM - kHoldLookM, 0.0});
    const auto offM = [&](double s) { return pavementM(runways, bits, path.at(s).at); };
    const double keepM = radiusM + kOffPavementM;
    double mostM = 0;
    for (double s = std::max(endM, gateM);; s = std::max(endM, s - 1)) {
        const double d = offM(s);
        if (d >= kHoldShortM && d >= keepM) return s;
        mostM = std::max(mostM, d);
        if (s <= endM) break;
    }
    for (double s = std::max(endM, gateM);; s = std::max(endM, s - 1)) {
        const double d = offM(s);
        if (d >= mostM - 1) return d >= keepM ? s : -1;
        if (s <= endM) return -1;
    }
}
// The first place from fromM where the circle is off the pavements, -1 for none.
double clearAtM(const GroundPath& path, const FieldRunways& runways, std::uint16_t bits,
                double fromM, double radiusM) {
    for (double s = fromM;; s = std::min(path.lengthM, s + 1)) {
        if (pavementM(runways, bits, path.at(s).at) >= radiusM + kOffPavementM) return s;
        if (s >= path.lengthM) return -1;
    }
}

// turnedM: up to here it is turning round on its spot, where the margin would keep it there for
// good.
bool keepsOffSpots(const Parking& parking, const GroundPath& path, double fromM, double turnedM,
                   double halfSpanM, int ownSpot) {
    for (double s = fromM;; s = std::min(path.lengthM, s + kSpotStepM)) {
        const Pt2 p = path.at(s).at;
        for (int i = 0; i < parking.spotCount(); ++i) {
            const ParkingSpot& spot = parking.spot(i);
            const double nearM =
                kSpotShare * spot.radiusM + halfSpanM + (s < turnedM ? 0.0 : kSpotMarginM);
            const double e = p.eM - spot.at.eM, n = p.nM - spot.at.nM;
            if (std::fabs(e) < nearM && e * e + n * n < nearM * nearM && i != ownSpot) return false;
        }
        if (s >= path.lengthM) return true;
    }
}

// The points a way is made of, and the stretches of them that follow a link.
struct Trail {
    std::array<Pt2, GroundPath::kMaxPoints> at;
    std::array<double, GroundPath::kMaxPoints> radiusM;
    struct Stretch {
        int link = 0, toward = 1, first = 0, last = 0;
    };
    std::array<Stretch, TaxiRoute::kMaxSteps> stretches;
    int count = 0, stretchCount = 0;
    bool full = false;

    void add(const Pt2& p, double radius) {
        if (count > 0 && distM(at[static_cast<std::size_t>(count - 1)], p) <= 0.1) {
            double& last = radiusM[static_cast<std::size_t>(count - 1)];
            last = std::max(last, radius);
            return;
        }
        if (count == GroundPath::kMaxPoints) {
            full = true;
            return;
        }
        at[static_cast<std::size_t>(count)] = p;
        radiusM[static_cast<std::size_t>(count++)] = radius;
    }
    void add(const TaxiGraph& graph, const TaxiRoute& route, double radius) {
        for (int k = 0; k < route.count; ++k) {
            const int step = route.steps[static_cast<std::size_t>(k)];
            const TaxiLink& l = graph.link(step / 2);
            const bool toB = step % 2 == 0;
            const double fromM = k == 0 ? route.from.alongM : toB ? 0.0 : l.lenM;
            const double toM = k + 1 == route.count ? route.to.alongM : toB ? l.lenM : 0.0;
            add(graph.at({step / 2, fromM}), radius);
            const int first = count - 1;
            const Pt2* points = graph.points(l);
            double goneM = toB ? 0.0 : l.lenM;
            for (int i = 1; i + 1 < l.count; ++i) {
                const int j = toB ? i : l.count - 1 - i;
                goneM += (toB ? 1 : -1) * distM(points[j], points[toB ? j - 1 : j + 1]);
                if ((goneM - fromM) * (goneM - toM) < 0) add(points[j], radius);
            }
            add(graph.at({step / 2, toM}), radius);
            stretches[static_cast<std::size_t>(stretchCount++)] = {step / 2, toB ? 1 : -1, first,
                                                                   count - 1};
        }
    }
};

struct Want {  // what a way is for
    GroundKind kind = GroundKind::Departure;
    const TrafficType* type = nullptr;
    double halfSpanM = 0;
    int ownSpot = -1;                    // may be passed close by
    const double* headingRad = nullptr;  // as GroundPath::append
    bool offRunway = false;              // an arrival from the runway
    int gate = -1;
    Pt2 meet;            // where the gate's line meets the centerline
    double fromM = 0;    // where on the way it is
    double turnedM = 0;  // turning round on its own spot up to here
};

// Where each stretch of the trail lies along the path, from fromM on.
void mapLegs(const Trail& trail, double fromM, GroundPlan& out) {
    double atM = fromM, trailM = 0;
    int point = 0;
    const auto find = [&](int to) {
        double stepM = 0;
        for (; point < to; ++point)
            stepM += distM(trail.at[static_cast<std::size_t>(point)],
                           trail.at[static_cast<std::size_t>(point + 1)]);
        trailM += stepM;
        atM = out.path.nearestM(trail.at[static_cast<std::size_t>(to)], atM, atM + stepM + 30);
        return static_cast<float>(atM);
    };
    for (int i = 0; i < trail.stretchCount && out.legCount < TaxiRoute::kMaxSteps; ++i) {
        const Trail::Stretch& s = trail.stretches[static_cast<std::size_t>(i)];
        GroundPlan::Leg& leg = out.legs[static_cast<std::size_t>(out.legCount++)];
        leg.link = static_cast<std::int16_t>(s.link);
        leg.toward = static_cast<std::int16_t>(s.toward);
        leg.fromM = find(s.first);
        leg.toM = find(s.last);
    }
}

// Makes the path of a trail after what `out` already has of one, with its stops for the runways.
// False: no way that keeps off the spots and has room to stop.
bool finishWay(const ground::Field& f, const Trail& trail, const Want& want, GroundPlan& out) {
    if (trail.full) return false;
    const double radiusM = radiusOf(*want.type);
    const GroundPath before = out.path;
    const int legsBefore = out.legCount;
    std::array<double, GroundPath::kMaxPoints> radii;
    bool made = false;
    // A second time with rounder corners cut less: half the radius.
    for (const double share : {1.0, 0.5}) {
        out.path = before;
        for (int i = 0; i < trail.count; ++i)
            radii[static_cast<std::size_t>(i)] = share * trail.radiusM[static_cast<std::size_t>(i)];
        if (!out.path.append(trail.at.data(), radii.data(), trail.count, want.headingRad)) continue;
        out.path.finish(want.offRunway, want.kind == GroundKind::Departure ? kLineUpMps : 0.0);
        made = keepsOffSpots(f.parking, out.path, want.fromM, want.turnedM, want.halfSpanM,
                             want.ownSpot);
        if (made) break;
    }
    if (!made) return false;
    out.legCount = legsBefore;
    mapLegs(trail, legsBefore > 0 ? out.legs[static_cast<std::size_t>(legsBefore - 1)].toM : 0.0,
            out);

    out.kind = want.kind;
    out.gate = want.gate;
    out.holdM = out.clearM = 0;
    out.runways = 0;
    out.path.crossingCount = 0;
    double lowM = want.fromM, gateM = 0;
    if (want.gate >= 0) {
        const RunwayGate& g = f.graph.gate(want.gate);
        const Pt2 place = f.graph.at(g.place);
        out.runway = g.runway;
        out.runways = static_cast<std::uint16_t>(
            pavementsBy(f.runways, place, want.meet,
                        std::max(radiusM + kOffPavementM, kRunwayStripM)) |
            pavementsBy(f.runways, want.meet, want.meet, 1));
        if (want.kind == GroundKind::Departure) {
            const double toEndM = distM(place, want.meet) + distM(want.meet, out.path.at(1e9).at);
            gateM = out.path.nearestM(place, out.path.lengthM - toEndM - 50, out.path.lengthM);
        } else {
            gateM = out.path.nearestM(place, 0, out.path.lengthM);
        }
        if (want.offRunway) {
            out.clearM = clearAtM(out.path, f.runways, out.runways, gateM, radiusM);
            if (out.clearM < 0) return false;
            lowM = out.clearM;
        }
    }
    for (int i = 0; i < out.legCount; ++i) {
        const GroundPlan::Leg& leg = out.legs[static_cast<std::size_t>(i)];
        const TaxiLink& l = f.graph.link(leg.link);
        if (l.crosses == 0 || leg.toM <= lowM) continue;
        std::uint16_t bits = l.crosses;
        const Pt2* points = f.graph.points(l);
        for (int k = 1; k < l.count; ++k)
            bits = static_cast<std::uint16_t>(
                bits | pavementsBy(f.runways, points[k - 1], points[k], radiusM + kOffPavementM));
        const double holdM = holdAtM(out.path, f.runways, bits, leg.fromM, lowM, radiusM);
        const double clearM = clearAtM(out.path, f.runways, bits, leg.toM, radiusM);
        if (holdM < 0 || clearM < 0 || out.path.crossingCount == GroundPath::kMaxCrossings)
            return false;
        out.path.crossings[static_cast<std::size_t>(out.path.crossingCount++)] = {holdM, clearM,
                                                                                  bits};
        lowM = clearM;
    }
    if (want.kind == GroundKind::Departure && want.gate >= 0) {
        out.holdM = holdAtM(out.path, f.runways, out.runways, gateM, lowM, radiusM);
        if (out.holdM < 0) return false;
    }
    return true;
}

// Of the way past the corner at the centerline, from where the gate's line meets it.
double pastMeetM(const TrafficType& type, double turnRad) {
    return runwayRadiusM(type) * std::tan(0.5 * turnRad) + kPastCornerM;
}

// The end of a departure's way: by the gate to the centerline and round into the takeoff direction.
bool toRunway(const ground::Field& f, int gate, Trail& trail, Want& want, GroundPlan& out) {
    const RunwayGate& g = f.graph.gate(gate);
    const RunwayEnd& r = f.runways[g.runway];
    want.gate = gate;
    want.meet = onRunway(r, g.alongM);
    const double turnRad = offRunwayRad(r, f.graph.at(g.place), want.meet);
    if (turnRad > kMostRunwayTurnRad) return false;
    const double radiusM = runwayRadiusM(*want.type);
    const double onM = pastMeetM(*want.type, turnRad);
    trail.add(want.meet, radiusM);
    trail.add(onRunway(r, g.alongM + onM), radiusM);
    out.runwayAlongM = g.alongM + onM;
    return true;
}

struct Spots {  // those an aircraft could be sent to, the nearest first
    std::array<std::pair<double, int>, kMaxSpots> at;
    int count = 0;

    void find(const Parking& parking, const TaxiSearch& search, SpotSize size, int own) {
        count = 0;
        for (int i = 0; i < parking.spotCount(); ++i) {
            const ParkingSpot& s = parking.spot(i);
            if (s.size != size || !s.reachable || !(parking.free(i) || i == own)) continue;
            const double cost = search.cost(s.joint);
            if (cost >= 0) at[static_cast<std::size_t>(count++)] = {cost, i};
        }
        std::sort(at.begin(), at.begin() + count);
    }
};

// Parts of links where a circle of radiusM would be in the way of a disc.
void closeFor(const TaxiGraph& graph, const ground::Discs& discs, double radiusM, TaxiClosed& out) {
    std::array<int, 64> links;
    out.count = 0;
    for (int i = 0; i < discs.count; ++i) {
        const ground::Disc& d = discs.discs[static_cast<std::size_t>(i)];
        const double reachM = ground::conflictM(d, radiusM);
        const int n = graph.near(d.at, reachM, links.data(), static_cast<int>(links.size()));
        for (int k = 0; k < n && out.count < TaxiClosed::kMax; ++k) {
            const int link = links[static_cast<std::size_t>(k)];
            const double lenM = graph.link(link).lenM;
            double firstM = -1, lastM = -1;
            for (double s = 0;; s = std::min(lenM, s + kClosedStepM)) {
                if (distM(graph.at({link, s}), d.at) < reachM) {
                    if (firstM < 0) firstM = s;
                    lastM = s;
                }
                if (s >= lenM) break;
            }
            if (firstM >= 0)
                out.parts[static_cast<std::size_t>(out.count++)] = {link, firstM - kClosedStepM,
                                                                    lastM + kClosedStepM};
        }
    }
}

// The place on a link nearest to p.
double alongLinkM(const TaxiGraph& graph, int link, const Pt2& p) {
    const TaxiLink& l = graph.link(link);
    const Pt2* points = graph.points(l);
    double goneM = 0, bestM = 1e9, found = 0;
    for (int i = 1; i < l.count; ++i) {
        const Pt2 &a = points[i - 1], &b = points[i];
        const double e = b.eM - a.eM, n = b.nM - a.nM, len2 = e * e + n * n;
        const double t =
            len2 > 0 ? std::clamp(((p.eM - a.eM) * e + (p.nM - a.nM) * n) / len2, 0.0, 1.0) : 0.0;
        const double d = distM(p, {a.eM + t * e, a.nM + t * n});
        if (d < bestM) {
            bestM = d;
            found = goneM + t * std::sqrt(len2);
        }
        goneM += std::sqrt(len2);
    }
    return found;
}

void reset(GroundPlan& out, int field, int typeIndex) {
    out.path.clear();
    out.field = field;
    out.typeIndex = typeIndex;
    out.runway = out.gate = out.spot = -1;
    out.holdM = out.clearM = out.runwayAlongM = out.startM = out.startMps = 0;
    out.legCount = 0;
}

}  // namespace

void GroundFlow::Impl::openField(Field& f) {
    for (int size = 0; size < ground::kSizes; ++size) {
        const std::size_t k = static_cast<std::size_t>(size);
        double halfM = kClassHalfSpanM[size];
        for (int t = 0; t < f.typeCount; ++t)
            if (static_cast<int>(spotSizeFor(f.types[t])) == size)
                halfM = std::max(halfM, 0.5 * f.types[t].wingspanM);
        f.halfSpanM[k] = halfM;
        // The links with room, joined at their nodes into parts.
        std::array<std::int16_t, kMaxTaxiLinks>& part = f.part[k];
        const auto usable = [&](int link) {
            return f.graph.link(link).roomM >= halfM + kRoomBesideM;
        };
        const auto root = [&part](int i) {
            while (part[static_cast<std::size_t>(i)] != i) {
                std::int16_t& up = part[static_cast<std::size_t>(i)];
                up = part[static_cast<std::size_t>(up)];
                i = up;
            }
            return i;
        };
        for (int i = 0; i < f.graph.linkCount(); ++i)
            part[static_cast<std::size_t>(i)] = static_cast<std::int16_t>(usable(i) ? i : -1);
        for (int n = 0; n < f.graph.nodeCount(); ++n) {
            const TaxiNode& node = f.graph.node(n);
            int first = -1;
            for (int i = 0; i < node.endCount; ++i) {
                const int link = f.graph.linkEnd(node.firstEnd + i) / 2;
                if (!usable(link)) continue;
                if (first < 0)
                    first = link;
                else
                    part[static_cast<std::size_t>(root(link))] =
                        static_cast<std::int16_t>(root(first));
            }
        }
        for (int i = 0; i < f.graph.linkCount(); ++i)
            if (part[static_cast<std::size_t>(i)] >= 0)
                part[static_cast<std::size_t>(i)] = static_cast<std::int16_t>(root(i));
        f.withSpot[k].reset();
        for (int i = 0; i < f.parking.spotCount(); ++i) {
            const ParkingSpot& s = f.parking.spot(i);
            const int in = part[static_cast<std::size_t>(s.joint.link)];
            if (static_cast<int>(s.size) == size && s.reachable && !s.blocked && in >= 0)
                f.withSpot[k].set(static_cast<std::size_t>(in));
        }
    }
}

bool GroundFlow::Impl::gateFits(const Field& f, int gate, int typeIndex, GroundKind kind) const {
    if (!f.open || gate < 0 || gate >= f.graph.gateCount()) return false;
    const RunwayGate& g = f.graph.gate(gate);
    // Departing it turns by turnRad onto the runway, arriving by the rest of half a circle.
    const double turnRad = kind == GroundKind::Departure ? g.turnRad : kPi - g.turnRad;
    if (turnRad > kMostRunwayTurnRad) return false;
    const std::size_t size = static_cast<std::size_t>(spotSizeFor(f.types[typeIndex]));
    const int part = f.part[size][static_cast<std::size_t>(g.place.link)];
    return part >= 0 && f.withSpot[size].test(static_cast<std::size_t>(part));
}

double GroundFlow::lineUpM(int field, int gate, int typeIndex) const {
    const Impl::Field& f = impl_->fields[static_cast<std::size_t>(field)];
    const RunwayGate& g = graph(field).gate(gate);
    const RunwayEnd& r = f.runways[g.runway];
    const double turnRad = offRunwayRad(r, f.graph.at(g.place), onRunway(r, g.alongM));
    return g.alongM + pastMeetM(f.types[typeIndex], turnRad);
}

bool GroundFlow::Impl::departure(Field& f, int spot, int gate, int typeIndex,
                                 const GroundView& view, GroundPlan& out) {
    if (!gateFits(f, gate, typeIndex, GroundKind::Departure) || spot < 0 ||
        spot >= f.parking.spotCount() || !f.parking.spot(spot).reachable)
        return false;
    const ParkingSpot& from = f.parking.spot(spot);
    const TrafficType& type = f.types[typeIndex];
    const RunwayGate& g = f.graph.gate(gate);
    Want want;
    want.type = &type;
    want.halfSpanM = f.halfSpanM[static_cast<std::size_t>(spotSizeFor(type))];
    want.ownSpot = spot;
    // One that taxied in itself stands nose in and first turns round.
    bool& noseIn = f.noseIn[static_cast<std::size_t>(spot)];
    noseIn = noseIn && f.parking.parkedType(spot) < 0;
    const double inRad = from.headingTrueRad + kPi;
    if (noseIn) {
        want.headingRad = &inRad;
        want.turnedM = kOwnTurnM;
    }

    ground::Discs discs;
    discs.make(f.frame, view);
    TaxiClosed closed;
    closeFor(f.graph, discs, radiusOf(type), closed);
    Trail trail;
    TaxiRoute route;
    // Round the player and the obstacles where there is another way.
    for (const bool avoid : {true, false}) {
        const TaxiClosed* shut = avoid ? &closed : nullptr;
        if (!shut && closed.count == 0) break;
        search.from(f.graph, from.joint, 0, want.halfSpanM, shut);
        if (!search.route(g.place, g.toward, route)) continue;
        reset(out, static_cast<int>(&f - fields.data()), typeIndex);
        out.spot = spot;
        trail.count = trail.stretchCount = 0;
        trail.add(from.at, noseIn ? kOwnSpotTurnM : taxiRadiusM(type));
        trail.add(from.jointAt, taxiRadiusM(type));
        trail.add(f.graph, route, taxiRadiusM(type));
        if (toRunway(f, gate, trail, want, out) && finishWay(f, trail, want, out)) return true;
    }
    return false;
}

bool GroundFlow::Impl::arrival(Field& f, int runway, int typeIndex, double alongM, double mps,
                               const GroundView& view, const GroundFlow& flow, GroundPlan& out) {
    if (!f.open || runway < 0 || runway >= f.runways.count()) return false;
    const TrafficType& type = f.types[typeIndex];
    const RunwayEnd& r = f.runways[runway];
    const SpotSize size = spotSizeFor(type);
    const double taxiM = taxiRadiusM(type), turnM = runwayRadiusM(type);
    Want want;
    want.kind = GroundKind::Arrival;
    want.type = &type;
    want.halfSpanM = f.halfSpanM[static_cast<std::size_t>(size)];
    want.offRunway = true;

    ground::Discs discs;
    discs.make(f.frame, view);
    TaxiClosed closed;
    closeFor(f.graph, discs, radiusOf(type), closed);
    Trail trail;
    TaxiRoute route;
    Spots spots;
    bool found = false;  // a way that keeps off them, fitting or not
    for (const bool avoid : {true, false}) {
        const TaxiClosed* shut = avoid ? &closed : nullptr;
        if (!shut && (closed.count == 0 || found)) break;
        int tried = 0;
        for (int gate = 0; gate < f.graph.gateCount() && tried < kGateTries; ++gate) {
            const RunwayGate& g = f.graph.gate(gate);
            if (g.runway != runway || !gateFits(f, gate, typeIndex, GroundKind::Arrival)) continue;
            // Far enough to brake to the speed of the turn off.
            const double brakeM = (mps * mps - 0.6 * turnM) / (2 * kRunwayBrakeMps2);
            if (g.alongM - alongM < std::max(1.0, brakeM)) continue;
            want.gate = gate;
            want.meet = onRunway(r, g.alongM);
            if (offRunwayRad(r, want.meet, f.graph.at(g.place)) > kMostRunwayTurnRad) continue;
            search.from(f.graph, g.place, -g.toward, want.halfSpanM, shut);
            spots.find(f.parking, search, size, -1);
            bool near = false;  // the gate, to brake for its corner
            for (int k = 0; k < std::min(spots.count, kSpotTries) && !near; ++k) {
                const int spot = spots.at[static_cast<std::size_t>(k)].second;
                const ParkingSpot& to = f.parking.spot(spot);
                if (!search.route(to.joint, 0, route)) continue;
                reset(out, static_cast<int>(&f - fields.data()), typeIndex);
                out.spot = want.ownSpot = spot;
                out.startMps = mps;
                trail.count = trail.stretchCount = 0;
                trail.add(onRunway(r, alongM), taxiM);
                trail.add(want.meet, turnM);
                trail.add(f.graph, route, taxiM);
                trail.add(to.jointAt, taxiM);
                trail.add(to.at, taxiM);
                if (!finishWay(f, trail, want, out)) continue;
                near = out.path.pieces[0].fromMps < mps - 0.01;
                if (near) continue;
                found = true;
                if (flow.fits(out, view)) return true;
            }
            if (spots.count > 0 && !near) ++tried;
        }
    }
    return false;
}

bool GroundFlow::Impl::another(Field& f, int slot, int runway, bool mayTurnRound,
                               const GroundView& view,
                               bool (*gateOk)(const void* context, int gate), const void* context) {
    const Mover& m = movers[static_cast<std::size_t>(slot)];
    const double alongM = m.pub.alongM;
    if (m.pushed || m.holdReleased || m.pub.committedM > alongM) return false;
    int now = 0;  // the leg it is on
    while (now < m.legCount && m.legs[static_cast<std::size_t>(now)].toM < alongM) ++now;
    if (now == m.legCount || m.legs[static_cast<std::size_t>(now)].fromM > alongM) return false;
    const GroundPlan::Leg leg = m.legs[static_cast<std::size_t>(now)];
    if (f.graph.link(leg.link).crosses != 0) return false;

    // Ahead: from the first straight place beyond where it can stop.
    double aheadM = alongM + m.pub.mps * m.pub.mps / 2 + 1;
    int aheadLeg = now;
    for (int i = 0; i < m.path.count; ++i) {
        const GroundPath::Piece& p = m.path.pieces[static_cast<std::size_t>(i)];
        if (p.curve != 0 && aheadM >= p.startM && aheadM < p.startM + p.lenM)
            aheadM = p.startM + p.lenM;
    }
    while (aheadLeg < m.legCount && m.legs[static_cast<std::size_t>(aheadLeg)].toM < aheadM)
        ++aheadLeg;
    const bool hasAhead =
        aheadLeg < m.legCount && aheadM < m.path.lengthM &&
        f.graph.link(m.legs[static_cast<std::size_t>(aheadLeg)].link).crosses == 0;
    const bool hasBack = mayTurnRound && m.pub.mps < ground::kStandsMps;

    const TrafficType& type = f.types[m.pub.typeIndex];
    const SpotSize size = spotSizeFor(type);
    const double radiusM = taxiRadiusM(type);
    ground::Discs discs;
    discs.make(f.frame, view);
    TaxiClosed closed;
    closeFor(f.graph, discs, m.pub.radiusM, closed);

    const int own = m.spotHeld ? m.pub.spot : -1;
    Trail trail;
    TaxiRoute route;
    Spots spots;
    Want want;
    want.type = &type;
    want.halfSpanM = f.halfSpanM[static_cast<std::size_t>(size)];
    GroundPlan& out = newPlan;
    double headingRad = 0;
    want.headingRad = &headingRad;

    // Puts what is kept of the old way into the new plan and starts the trail where that ends.
    const auto begin = [&](bool back) {
        const double branchM = back ? alongM : aheadM;
        const GroundPlan::Leg on = m.legs[static_cast<std::size_t>(back ? now : aheadLeg)];
        const GroundPath::At at = m.path.at(branchM);
        headingRad = at.headingRad;
        reset(out, m.pub.field, m.pub.typeIndex);
        trail.count = trail.stretchCount = 0;
        trail.add(at.at, radiusM);
        if (!back) {
            out.path = m.path;
            const double offM = out.path.trim(alongM, branchM);
            out.startM = alongM - offM;
            out.legs[0] = {on.link, on.toward, 0, static_cast<float>(branchM - offM)};
            out.legCount = 1;
        }
        want.fromM = out.startM;
        search.from(f.graph, {on.link, alongLinkM(f.graph, on.link, at.at)},
                    back ? -on.toward : on.toward, want.halfSpanM, &closed);
    };

    if (m.kind == GroundKind::Departure) {
        for (const bool back : {false, true}) {
            if (back ? !hasBack : !hasAhead) continue;
            want.kind = GroundKind::Departure;
            want.ownSpot = own;
            for (int gate = 0; gate < f.graph.gateCount(); ++gate) {
                const RunwayGate& g = f.graph.gate(gate);
                if (g.runway != runway || !gateFits(f, gate, m.pub.typeIndex, want.kind) ||
                    (gateOk && !gateOk(context, gate)))
                    continue;
                begin(back);
                if (!search.route(g.place, g.toward, route)) continue;
                out.spot = own;
                trail.add(f.graph, route, radiusM);
                if (toRunway(f, gate, trail, want, out) && finishWay(f, trail, want, out))
                    return true;
            }
        }
        if (!mayTurnRound) return false;
    }
    for (const bool back : {false, true}) {
        if (back ? !hasBack : !hasAhead) continue;
        want.kind = GroundKind::Arrival;
        want.gate = -1;
        begin(back);
        spots.find(f.parking, search, size, own);
        for (int k = 0; k < std::min(spots.count, kRerouteSpotTries); ++k) {
            const int spot = spots.at[static_cast<std::size_t>(k)].second;
            const ParkingSpot& to = f.parking.spot(spot);
            begin(back);
            if (!search.route(to.joint, 0, route)) continue;
            out.spot = want.ownSpot = spot;
            trail.add(f.graph, route, radiusM);
            trail.add(to.jointAt, radiusM);
            trail.add(to.at, radiusM);
            if (finishWay(f, trail, want, out)) return true;
        }
    }
    return false;
}

}  // namespace fsim::traffic

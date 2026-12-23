#include "traffic/TaxiGraph.h"

#include <algorithm>
#include <bitset>
#include <cmath>
#include <limits>

#include "core/Units.h"

namespace fsim::traffic {
namespace {

using world::Pt2;

constexpr int kMaxRawPoints = 8192;  // of the airport's lines, after joining
constexpr int kMaxCuts = 1024;       // more points, on the strips' edges
constexpr int kMaxNodesRaw = kMaxRawPoints + kMaxCuts;
constexpr int kMaxSegments = 8192;  // as they come from the airport
constexpr int kMaxSplits = 4096;    // line ends that meet another line's middle
constexpr int kMaxEdges = kMaxSegments + kMaxSplits + kMaxCuts;
constexpr int kHashSize = 8192;  // of the grid that joins points

constexpr double kCutM = 0.01;                 // no edge is cut closer to its end
constexpr double kStripEndM = 60;              // the strip goes this far past the pavement
constexpr double kThinM = 0.5;                 // a point that moves its line less is dropped
constexpr double kStubM = 2;                   // a shorter dead end is left out
constexpr double kLookM = 10;                  // a line's direction is taken over this
constexpr double kGateReachM = 150;            // from the strip's edge to the pavement
constexpr double kGateFlatRad = degToRad(25);  // flatter lines meet the centerline like this
constexpr double kGateInsideM = 10;            // a gate meets it this far inside its ends
constexpr double kGateBeyondM = 80;            // further outside them it is no gate
constexpr double kCrossReachM = 250;           // of the line across a strip
constexpr double kCrossShiftM = 120;           // further along the runway: less than this
constexpr double kGridM = 60;                  // cells of the segments, at least
constexpr double kTurnFreeRad = degToRad(30);  // no cost below this
constexpr double kTurnMaxRad = degToRad(135);  // no aircraft turns further
constexpr double kTurnCostM = 40;              // for each 90 degrees
constexpr double kCrossCostM = 200;            // for a runway crossing
constexpr double kRoomM = 3;                   // beside the wingtip
constexpr double kNone = std::numeric_limits<double>::max();

Pt2 minus(const Pt2& a, const Pt2& b) {
    return {a.eM - b.eM, a.nM - b.nM};
}
Pt2 between(const Pt2& a, const Pt2& b, double t) {
    return {a.eM + (b.eM - a.eM) * t, a.nM + (b.nM - a.nM) * t};
}
double dot(const Pt2& a, const Pt2& b) {
    return a.eM * b.eM + a.nM * b.nM;
}
double distM(const Pt2& a, const Pt2& b) {  // not hypot: too slow for how often this is asked
    const Pt2 d = minus(a, b);
    return std::sqrt(dot(d, d));
}
Pt2 unit(const Pt2& v) {
    const double len = std::hypot(v.eM, v.nM);
    return len > 0 ? Pt2{v.eM / len, v.nM / len} : Pt2{0, 1};
}
// The nearest point of the segment a-b to p, as a share of the way from a.
double nearestT(const Pt2& p, const Pt2& a, const Pt2& b) {
    const Pt2 ab = minus(b, a);
    const double len2 = dot(ab, ab);
    return len2 > 0 ? std::clamp(dot(minus(p, a), ab) / len2, 0.0, 1.0) : 0.0;
}
double segmentM(const Pt2& p, const Pt2& a, const Pt2& b) {
    return distM(p, between(a, b, nearestT(p, a, b)));
}

// Narrows [t0, t1] to where v0 + t * (v1 - v0) lies in [lo, hi]; false when nowhere.
bool clip(double v0, double v1, double lo, double hi, double& t0, double& t1) {
    const double d = v1 - v0;
    if (d == 0) return v0 >= lo && v0 <= hi;
    const double a = (lo - v0) / d, b = (hi - v0) / d;
    t0 = std::max(t0, std::min(a, b));
    t1 = std::min(t1, std::max(a, b));
    return t0 <= t1;
}

}  // namespace

struct TaxiGraph::Work {
    struct Segment {
        int a, b;
        bool lane;
    };
    struct Split {
        int segment, node;
        double t;
    };
    struct Edge {
        int a, b;
        bool lane;
        std::uint16_t strips;  // bits of the runway ends whose strip it lies in, 0: outside
    };

    std::array<Pt2, kMaxNodesRaw> at;
    std::array<bool, kMaxNodesRaw> lineEnd;
    std::array<int, kHashSize> hashHead;
    std::array<int, kMaxRawPoints> hashNext;
    std::array<Segment, kMaxSegments> segments;
    std::array<Split, kMaxSplits> splits;
    std::array<Edge, kMaxEdges> edges;
    std::array<int, kMaxNodesRaw> head;  // of each node's edges: edge * 2 + (1: it is b)
    std::array<int, 2 * kMaxEdges> next;
    std::array<int, kMaxNodesRaw> node;  // of the graph, -1: no link ends there
    std::array<bool, kMaxEdges> used;    // already in a link
    std::array<int, kMaxNodesRaw + 1> chain;
    std::array<int, kMaxNodesRaw + 1> kept;  // thinning: whether a point of the chain stays
    std::array<std::array<int, 2>, kMaxNodesRaw + 1> spans;
    // The search inside the strips.
    std::array<double, kMaxNodesRaw> dist;
    std::array<int, kMaxNodesRaw> parent, seen, open;
    std::array<std::uint16_t, kMaxNodesRaw> path;  // strips entered on the way
    std::array<bool, kMaxNodesRaw> settled;
    std::array<std::uint16_t, kMaxNodesRaw> gates;  // strips (not ends) a node is a gate of
    std::array<int, kMaxNodes> set;                 // union-find over the graph's nodes
    int nodes = 0, segmentCount = 0, splitCount = 0, edgeCount = 0;
    bool full = false;  // the graph has no room for another link

    int other(int half) const {
        const Edge& e = edges[static_cast<std::size_t>(half / 2)];
        return half % 2 == 0 ? e.b : e.a;
    }
    const Edge& edge(int half) const { return edges[static_cast<std::size_t>(half / 2)]; }
    Pt2 point(int n) const { return at[static_cast<std::size_t>(n)]; }
    int first(int n) const { return head[static_cast<std::size_t>(n)]; }
    int after(int half) const { return next[static_cast<std::size_t>(half)]; }
    // Edges of a node outside the strips, and all of them.
    void degrees(int n, int& outside, int& all) const {
        outside = all = 0;
        for (int h = first(n); h >= 0; h = after(h), ++all) outside += edge(h).strips == 0;
    }
    bool boundary(int n) const {
        int outside, all;
        degrees(n, outside, all);
        return outside > 0 && outside < all;
    }
    int addNode(const Pt2& p) {
        const std::size_t n = static_cast<std::size_t>(nodes);
        at[n] = p;
        lineEnd[n] = false;
        head[n] = node[n] = -1;
        seen[n] = -1;
        gates[n] = 0;
        return nodes++;
    }
    // The point at p: an earlier one within kTaxiJoinM, or a new one; -1 when there is no room.
    int join(const Pt2& p) {
        const long e = std::lround(std::floor(p.eM / kTaxiJoinM));
        const long n = std::lround(std::floor(p.nM / kTaxiJoinM));
        const auto bucket = [](long ce, long cn) {
            const auto h = static_cast<std::uint32_t>(ce) * 73856093u ^
                           static_cast<std::uint32_t>(cn) * 19349663u;
            return static_cast<std::size_t>(h % kHashSize);
        };
        int found = -1;
        for (long i = -1; i <= 1; ++i)
            for (long j = -1; j <= 1; ++j)
                for (int k = hashHead[bucket(e + i, n + j)]; k >= 0;
                     k = hashNext[static_cast<std::size_t>(k)])
                    if ((found < 0 || k < found) && distM(point(k), p) <= kTaxiJoinM) found = k;
        if (found >= 0 || nodes >= kMaxRawPoints) return found;
        const int id = addNode(p);
        hashNext[static_cast<std::size_t>(id)] = hashHead[bucket(e, n)];
        hashHead[bucket(e, n)] = id;
        return id;
    }
    void addEdge(int a, int b, bool lane, std::uint16_t strips) {
        if (a == b) return;
        for (int h = first(a); h >= 0; h = after(h))
            if (other(h) == b) {
                Edge& e = edges[static_cast<std::size_t>(h / 2)];
                e.lane = e.lane && lane;
                return;
            }
        if (edgeCount >= kMaxEdges) return;
        const int i = edgeCount++;
        edges[static_cast<std::size_t>(i)] = {a, b, lane, strips};
        used[static_cast<std::size_t>(i)] = false;
        for (int side = 0; side < 2; ++side) {
            const std::size_t n = static_cast<std::size_t>(side == 0 ? a : b);
            next[static_cast<std::size_t>(2 * i + side)] = head[n];
            head[n] = 2 * i + side;
        }
    }
};

int TaxiGraph::Grid::column(double eM) const {
    return static_cast<int>(std::clamp((eM - low.eM) / cellM, 0.0, cols - 1.0));
}
int TaxiGraph::Grid::row(double nM) const {
    return static_cast<int>(std::clamp((nM - low.nM) / cellM, 0.0, rows - 1.0));
}

template <class Ends> void TaxiGraph::Grid::build(int count, const Ends& ends) {
    Pt2 a, b, high{-kNone, -kNone};
    low = {kNone, kNone};
    for (int i = 0; i < count; ++i) {
        if (!ends(i, a, b)) continue;
        low = {std::min({low.eM, a.eM, b.eM}), std::min({low.nM, a.nM, b.nM})};
        high = {std::max({high.eM, a.eM, b.eM}), std::max({high.nM, a.nM, b.nM})};
    }
    cols = rows = 0;
    first.fill(0);
    if (high.eM < low.eM) return;
    // Larger cells until the field fits, and what goes into them.
    for (cellM = kGridM;; cellM *= 2) {
        const double wide = std::floor((high.eM - low.eM) / cellM) + 1;
        const double deep = std::floor((high.nM - low.nM) / cellM) + 1;
        if (wide > kSide || deep > kSide) continue;
        cols = static_cast<int>(wide);
        rows = static_cast<int>(deep);
        const double nearM = 0.7072 * cellM;  // half a cell's diagonal
        const auto visit = [&](auto&& put) {
            for (int i = 0; i < count; ++i) {
                if (!ends(i, a, b)) continue;
                for (int y = row(std::min(a.nM, b.nM)); y <= row(std::max(a.nM, b.nM)); ++y)
                    for (int x = column(std::min(a.eM, b.eM)); x <= column(std::max(a.eM, b.eM));
                         ++x)
                        if (segmentM({low.eM + (x + 0.5) * cellM, low.nM + (y + 0.5) * cellM}, a,
                                     b) <= nearM)
                            put(static_cast<std::size_t>(y * cols + x), i);
            }
        };
        first.fill(0);
        int total = 0;
        visit([&](std::size_t cell, int) {
            ++first[cell];
            ++total;
        });
        if (total > kMaxItems) continue;
        // Each cell's end, then filled backwards down to its start.
        for (std::size_t c = 1; c < first.size(); ++c) first[c] += first[c - 1];
        visit([&](std::size_t cell, int i) {
            items[static_cast<std::size_t>(--first[cell])] = static_cast<std::uint16_t>(i);
        });
        return;
    }
}

TaxiGraph::TaxiGraph() : work_(std::make_unique<Work>()) {}
TaxiGraph::~TaxiGraph() = default;

void TaxiGraph::clear() {
    nodeCount_ = linkCount_ = pointCount_ = gateCount_ = stored_ = stripCount_ = 0;
    grid_.cols = grid_.rows = 0;
}

void TaxiGraph::build(const Airport& airport, const FieldRunways& runways) {
    clear();
    makeStrips(runways);
    readLines(airport);
    joinEnds();
    cutAtStrips();
    addOrdinaryLinks();
    addInsideLinks();
    finishNodes();
    addGates(runways);
    gridSegments();
}

void TaxiGraph::makeStrips(const FieldRunways& runways) {
    std::uint32_t paired = 0;
    for (int i = 0; i < runways.count(); ++i) {
        if ((paired >> i & 1u) != 0) continue;
        const RunwayEnd& r = runways[i];
        Strip& s = strips_[static_cast<std::size_t>(stripCount_++)];
        s = {r.thr, r.dirE, r.dirN, r.startM, r.endM, r.halfWidthM, {i, -1}, 0};
        const int j = r.opposite;
        if (j > i && (paired >> j & 1u) == 0) s.end[1] = j;
        for (const int end : s.end)
            if (end >= 0) s.bits = static_cast<std::uint16_t>(s.bits | 1u << end);
        paired |= s.bits;
    }
}

bool TaxiGraph::onStrip(const Pt2& p) const {
    for (int i = 0; i < stripCount_; ++i) {
        const Strip& s = strips_[static_cast<std::size_t>(i)];
        const Pt2 d = minus(p, s.thr);
        const double alongM = d.eM * s.dirE + d.nM * s.dirN;
        const double rightM = d.eM * s.dirN - d.nM * s.dirE;
        if (alongM >= s.startM - kStripEndM && alongM <= s.endM + kStripEndM &&
            std::fabs(rightM) <= s.halfWidthM + kRunwayStripM)
            return true;
    }
    return false;
}

void TaxiGraph::readLines(const Airport& airport) {
    Work& w = *work_;
    w.nodes = w.segmentCount = w.splitCount = w.edgeCount = 0;
    w.full = false;
    w.hashHead.fill(-1);
    const world::LocalFrame frame(airport.latDeg, airport.lonDeg);
    for (const Taxiway& t : airport.taxiways) {
        int last = -1;
        for (std::size_t i = 0; i < t.points.size(); ++i) {
            const int n = w.join(frame.toLocal(t.points[i]));
            if (n >= 0 && (i == 0 || i + 1 == t.points.size()))
                w.lineEnd[static_cast<std::size_t>(n)] = true;
            if (n >= 0 && last >= 0 && n != last && w.segmentCount < kMaxSegments)
                w.segments[static_cast<std::size_t>(w.segmentCount++)] = {
                    last, n, t.kind == TaxiwayKind::Taxilane};
            last = n;
        }
    }
}

// A line's end that lies on another line's segment splits it there.
void TaxiGraph::joinEnds() {
    Work& w = *work_;
    const auto ends = [&w](int i, Pt2& a, Pt2& b) {
        const Work::Segment& s = w.segments[static_cast<std::size_t>(i)];
        a = w.point(s.a);
        b = w.point(s.b);
        return true;
    };
    grid_.build(w.segmentCount, ends);
    if (grid_.cols == 0) return;
    for (int n = 0; n < w.nodes; ++n) {
        if (!w.lineEnd[static_cast<std::size_t>(n)]) continue;
        const Pt2 p = w.point(n);
        const int from = w.splitCount;
        for (int y = grid_.row(p.nM - kTaxiJoinM); y <= grid_.row(p.nM + kTaxiJoinM); ++y)
            for (int x = grid_.column(p.eM - kTaxiJoinM); x <= grid_.column(p.eM + kTaxiJoinM);
                 ++x) {
                const std::size_t cell = static_cast<std::size_t>(y * grid_.cols + x);
                for (int k = grid_.first[cell]; k < grid_.first[cell + 1]; ++k) {
                    const int i = grid_.items[static_cast<std::size_t>(k)];
                    const Work::Segment& s = w.segments[static_cast<std::size_t>(i)];
                    Pt2 a, b;
                    ends(i, a, b);
                    if (s.a == n || s.b == n || segmentM(p, a, b) > kTaxiJoinM) continue;
                    bool listed = false;  // a segment in several cells
                    for (int q = from; q < w.splitCount; ++q)
                        listed = listed || w.splits[static_cast<std::size_t>(q)].segment == i;
                    if (!listed && w.splitCount < kMaxSplits)
                        w.splits[static_cast<std::size_t>(w.splitCount++)] = {i, n,
                                                                              nearestT(p, a, b)};
                }
            }
    }
    std::sort(w.splits.begin(), w.splits.begin() + w.splitCount,
              [](const Work::Split& a, const Work::Split& b) {
                  if (a.segment != b.segment) return a.segment < b.segment;
                  return a.t != b.t ? a.t < b.t : a.node < b.node;
              });
}

// The segments, split, become the edges; those that cross a strip's edge are cut exactly there.
void TaxiGraph::cutAtStrips() {
    Work& w = *work_;
    const auto edge = [&](int from, int to, bool lane) {
        const Pt2 p = w.point(from), q = w.point(to);
        const double lenM = distM(p, q);
        std::array<double, 2 * kMaxRunwayEnds + 2> t{};
        int count = 1;  // t[0] = 0
        const double marginT = lenM > 0 ? kCutM / lenM : 1;
        for (int i = 0; i < stripCount_; ++i) {
            const Strip& s = strips_[static_cast<std::size_t>(i)];
            const Pt2 a = minus(p, s.thr), b = minus(q, s.thr);
            const double halfM = s.halfWidthM + kRunwayStripM;
            double t0 = 0, t1 = 1;
            if (!clip(a.eM * s.dirE + a.nM * s.dirN, b.eM * s.dirE + b.nM * s.dirN,
                      s.startM - kStripEndM, s.endM + kStripEndM, t0, t1) ||
                !clip(a.eM * s.dirN - a.nM * s.dirE, b.eM * s.dirN - b.nM * s.dirE, -halfM, halfM,
                      t0, t1))
                continue;
            for (const double cut : {t0, t1})
                if (cut > marginT && cut < 1 - marginT) t[static_cast<std::size_t>(count++)] = cut;
        }
        std::sort(t.begin(), t.begin() + count);
        t[static_cast<std::size_t>(count)] = 1;
        // The strips of each part; neighbours that are alike (in or out) are one.
        std::array<std::uint16_t, 2 * kMaxRunwayEnds + 1> in{};
        int parts = 0;
        for (int i = 0; i < count; ++i) {
            const std::size_t k = static_cast<std::size_t>(i);
            const Pt2 mid = between(p, q, 0.5 * (t[k] + t[k + 1]));
            std::uint16_t bits = 0;
            for (int j = 0; j < stripCount_; ++j) {
                const Strip& s = strips_[static_cast<std::size_t>(j)];
                const Pt2 d = minus(mid, s.thr);
                const double alongM = d.eM * s.dirE + d.nM * s.dirN;
                if (alongM >= s.startM - kStripEndM && alongM <= s.endM + kStripEndM &&
                    std::fabs(d.eM * s.dirN - d.nM * s.dirE) <= s.halfWidthM + kRunwayStripM)
                    bits = static_cast<std::uint16_t>(bits | s.bits);
            }
            const std::size_t last = static_cast<std::size_t>(parts);
            if (parts > 0 && (in[last - 1] != 0) == (bits != 0)) {
                in[last - 1] = static_cast<std::uint16_t>(in[last - 1] | bits);
            } else {
                in[last] = bits;
                t[last] = t[k];
                ++parts;
            }
        }
        if (w.nodes + parts - 1 > kMaxNodesRaw) return;
        int a = from;
        for (int i = 0; i < parts; ++i) {
            const int b =
                i + 1 < parts ? w.addNode(between(p, q, t[static_cast<std::size_t>(i + 1)])) : to;
            w.addEdge(a, b, lane, in[static_cast<std::size_t>(i)]);
            a = b;
        }
    };
    int split = 0;
    for (int i = 0; i < w.segmentCount; ++i) {
        const Work::Segment& s = w.segments[static_cast<std::size_t>(i)];
        int a = s.a;
        for (; split < w.splitCount && w.splits[static_cast<std::size_t>(split)].segment == i;
             ++split) {
            const int n = w.splits[static_cast<std::size_t>(split)].node;
            edge(a, n, s.lane);
            a = n;
        }
        edge(a, s.b, s.lane);
    }
}

// Thins the line through the chain's nodes and adds it; false when it was left out.
bool TaxiGraph::addLink(const int* chain, int count, bool lane, std::uint16_t crosses) {
    Work& w = *work_;
    if (w.full) return false;
    // Douglas-Peucker: of each span the point farthest from its chord stays, if far enough.
    for (int i = 0; i < count; ++i) w.kept[static_cast<std::size_t>(i)] = i == 0 || i == count - 1;
    int depth = 0;
    w.spans[0] = {0, count - 1};
    for (++depth; depth > 0;) {
        const auto [i, j] = w.spans[static_cast<std::size_t>(--depth)];
        const Pt2 a = w.point(chain[i]), b = w.point(chain[j]);
        int far = -1;
        double farM = kThinM;
        for (int k = i + 1; k < j; ++k) {
            const double offM = segmentM(w.point(chain[k]), a, b);
            if (offM >= farM) {
                far = k;
                farM = offM;
            }
        }
        if (far < 0) continue;
        w.kept[static_cast<std::size_t>(far)] = 1;
        w.spans[static_cast<std::size_t>(depth++)] = {i, far};
        w.spans[static_cast<std::size_t>(depth++)] = {far, j};
    }
    int points = 0;
    double lenM = 0;
    Pt2 last;
    for (int i = 0; i < count; ++i) {
        if (!w.kept[static_cast<std::size_t>(i)]) continue;
        const Pt2 p = w.point(chain[i]);
        if (points++ > 0) lenM += distM(last, p);
        last = p;
    }
    const int ends[2] = {chain[0], chain[count - 1]};
    int newNodes = 0;
    bool deadEnd = false;
    for (int side = 0; side < 2; ++side) {
        int outside, all;
        w.degrees(ends[side], outside, all);
        deadEnd = deadEnd || all == 1;
        newNodes +=
            w.node[static_cast<std::size_t>(ends[side])] < 0 && (side == 0 || ends[1] != ends[0]);
    }
    if (deadEnd && lenM < kStubM) return false;
    if (linkCount_ >= kMaxTaxiLinks || pointCount_ + newNodes + points - 2 > kMaxTaxiPoints) {
        w.full = true;
        return false;
    }
    TaxiLink& l = links_[static_cast<std::size_t>(linkCount_)];
    l = {};
    for (int side = 0; side < 2; ++side) {
        int& n = w.node[static_cast<std::size_t>(ends[side])];
        if (n < 0) {
            n = nodeCount_++;
            nodes_[static_cast<std::size_t>(n)] = {w.point(ends[side]), 0, 0, 0};
            w.set[static_cast<std::size_t>(n)] = n;
        }
        (side == 0 ? l.a : l.b) = n;
    }
    l.first = stored_;
    l.count = points;
    l.lenM = lenM;
    l.lane = lane;
    l.crosses = crosses;
    double alongM = 0;
    for (int i = 0; i < count; ++i) {
        if (!w.kept[static_cast<std::size_t>(i)]) continue;
        const std::size_t k = static_cast<std::size_t>(stored_);
        points_[k] = w.point(chain[i]);
        if (stored_ > l.first) alongM += distM(points_[k - 1], points_[k]);
        along_[k] = alongM;
        owner_[k] = static_cast<std::uint16_t>(linkCount_);
        ++stored_;
    }
    pointCount_ += newNodes + points - 2;
    ++linkCount_;
    return true;
}

// The chains of edges outside the strips, from junction to junction.
void TaxiGraph::addOrdinaryLinks() {
    Work& w = *work_;
    const auto junction = [&w](int n) {
        int outside, all;
        w.degrees(n, outside, all);
        return outside != 2 || outside < all;
    };
    const auto walk = [&](int start, int half) {
        int count = 0;
        bool lane = true;
        w.chain[0] = start;
        while (half >= 0) {
            w.used[static_cast<std::size_t>(half / 2)] = true;
            lane = lane && w.edge(half).lane;
            const int n = w.other(half);
            w.chain[static_cast<std::size_t>(++count)] = n;
            half = -1;
            if (n == start || junction(n)) break;
            for (int h = w.first(n); h >= 0; h = w.after(h))
                if (!w.used[static_cast<std::size_t>(h / 2)]) half = h;
        }
        addLink(w.chain.data(), count + 1, lane, 0);
    };
    // First from the junctions; what is left are loops without one.
    for (const bool loops : {false, true})
        for (int n = 0; n < w.nodes; ++n) {
            if (!loops && !junction(n)) continue;
            for (int h = w.first(n); h >= 0; h = w.after(h))
                if (w.edge(h).strips == 0 && !w.used[static_cast<std::size_t>(h / 2)]) walk(n, h);
        }
}

// From each node on a strip's edge along the lines inside: whether they reach a pavement (a
// gate), and which nodes across the strip (a crossing).
void TaxiGraph::addInsideLinks() {
    Work& w = *work_;
    for (int u = 0; u < w.nodes; ++u) {
        if (!w.boundary(u)) continue;
        int open = 0;
        const auto reach = [&](int n, double d, int from, std::uint16_t path) {
            const std::size_t k = static_cast<std::size_t>(n);
            if (w.seen[k] != u) {
                w.seen[k] = u;
                w.settled[k] = false;
                w.open[static_cast<std::size_t>(open++)] = n;
            } else if (w.settled[k] || d >= w.dist[k]) {
                return;
            }
            w.dist[k] = d;
            w.parent[k] = from;
            w.path[k] = path;
        };
        reach(u, 0, -1, 0);
        while (open > 0) {
            int least = 0;
            for (int i = 1; i < open; ++i)
                if (w.dist[static_cast<std::size_t>(w.open[static_cast<std::size_t>(i)])] <
                    w.dist[static_cast<std::size_t>(w.open[static_cast<std::size_t>(least)])])
                    least = i;
            const int n = w.open[static_cast<std::size_t>(least)];
            w.open[static_cast<std::size_t>(least)] = w.open[static_cast<std::size_t>(--open)];
            const std::size_t k = static_cast<std::size_t>(n);
            w.settled[k] = true;
            if (w.dist[k] > kCrossReachM) break;
            if (n != u && w.boundary(n)) {
                // The other side of a strip it went through, and not far along that runway.
                bool across = false;
                for (int i = 0; i < stripCount_; ++i) {
                    const Strip& s = strips_[static_cast<std::size_t>(i)];
                    const Pt2 a = minus(w.point(u), s.thr), b = minus(w.point(n), s.thr);
                    const double shiftM = (b.eM - a.eM) * s.dirE + (b.nM - a.nM) * s.dirN;
                    across =
                        across ||
                        ((w.path[k] & s.bits) != 0 &&
                         (a.eM * s.dirN - a.nM * s.dirE) * (b.eM * s.dirN - b.nM * s.dirE) < 0 &&
                         std::fabs(shiftM) < kCrossShiftM);
                }
                if (across && n > u) {
                    bool lane = true;
                    int count = 0;
                    for (int m = n; m >= 0; m = w.parent[static_cast<std::size_t>(m)]) {
                        w.chain[static_cast<std::size_t>(count++)] = m;
                        for (int h = w.first(m); h >= 0; h = w.after(h))
                            if (w.other(h) == w.parent[static_cast<std::size_t>(m)])
                                lane = lane && w.edge(h).lane;
                    }
                    std::reverse(w.chain.begin(), w.chain.begin() + count);
                    addLink(w.chain.data(), count, lane, w.path[k]);
                }
                continue;  // no way goes on through the strip's edge
            }
            for (int h = w.first(n); h >= 0; h = w.after(h)) {
                const Work::Edge& e = w.edge(h);
                if (e.strips == 0) continue;
                const int m = w.other(h);
                const Pt2 p = w.point(n), q = w.point(m);
                const double lenM = distM(p, q);
                int outside, all;
                w.degrees(m, outside, all);
                for (int i = 0; i < stripCount_; ++i) {
                    const Strip& s = strips_[static_cast<std::size_t>(i)];
                    const Pt2 a = minus(p, s.thr), b = minus(q, s.thr);
                    double t0 = 0, t1 = 1;
                    const bool hit =
                        clip(a.eM * s.dirE + a.nM * s.dirN, b.eM * s.dirE + b.nM * s.dirN, s.startM,
                             s.endM, t0, t1) &&
                        clip(a.eM * s.dirN - a.nM * s.dirE, b.eM * s.dirN - b.nM * s.dirE,
                             -s.halfWidthM, s.halfWidthM, t0, t1);
                    // The pavement, or a dead end on the strip short of it.
                    const double alongM = b.eM * s.dirE + b.nM * s.dirN;
                    const bool stub =
                        all == 1 && alongM >= s.startM - kStripEndM &&
                        alongM <= s.endM + kStripEndM &&
                        std::fabs(b.eM * s.dirN - b.nM * s.dirE) <= s.halfWidthM + kRunwayStripM;
                    const double toM = w.dist[k] + (hit ? t0 : 1) * lenM;
                    if ((hit || stub) && toM <= kGateReachM)
                        w.gates[static_cast<std::size_t>(u)] = static_cast<std::uint16_t>(
                            w.gates[static_cast<std::size_t>(u)] | 1u << i);
                }
                reach(m, w.dist[k] + lenM, n, static_cast<std::uint16_t>(w.path[k] | e.strips));
            }
        }
    }
}

// The networks, each node's list of link ends and the direction of each end.
void TaxiGraph::finishNodes() {
    Work& w = *work_;
    const auto root = [&w](int n) {
        while (w.set[static_cast<std::size_t>(n)] != n) {
            int& up = w.set[static_cast<std::size_t>(n)];
            up = w.set[static_cast<std::size_t>(up)];
            n = up;
        }
        return n;
    };
    for (int i = 0; i < linkCount_; ++i) {
        const TaxiLink& l = links_[static_cast<std::size_t>(i)];
        const int a = root(l.a), b = root(l.b);
        w.set[static_cast<std::size_t>(std::max(a, b))] = std::min(a, b);
        ++nodes_[static_cast<std::size_t>(l.a)].endCount;
        ++nodes_[static_cast<std::size_t>(l.b)].endCount;
    }
    int networks = 0, first = 0;
    for (int n = 0; n < nodeCount_; ++n) {
        TaxiNode& node = nodes_[static_cast<std::size_t>(n)];
        // A set's root is its lowest node, so it has its number before the others ask.
        node.network =
            root(n) == n ? networks++ : nodes_[static_cast<std::size_t>(root(n))].network;
        node.firstEnd = first;
        first += node.endCount;
        node.endCount = 0;
    }
    for (int i = 0; i < linkCount_; ++i) {
        const TaxiLink& l = links_[static_cast<std::size_t>(i)];
        for (int side = 0; side < 2; ++side) {
            TaxiNode& node = nodes_[static_cast<std::size_t>(side == 0 ? l.a : l.b)];
            ends_[static_cast<std::size_t>(node.firstEnd + node.endCount++)] = 2 * i + side;
            const double lookM = std::min(kLookM, l.lenM);
            const Pt2 from = node.at;
            Pt2 to = at({i, side == 0 ? lookM : l.lenM - lookM});
            // A short loop comes back to where it started: its first segment then.
            if (distM(from, to) < kCutM) to = points(l)[side == 0 ? 1 : l.count - 2];
            leaving_[static_cast<std::size_t>(2 * i + side)] = unit(minus(to, from));
        }
    }
}

void TaxiGraph::addGates(const FieldRunways& runways) {
    const Work& w = *work_;
    const double flattest = 1 / std::tan(kGateFlatRad);  // along for each metre across
    for (int u = 0; u < w.nodes; ++u) {
        const int n = w.node[static_cast<std::size_t>(u)];
        const std::uint16_t strips = w.gates[static_cast<std::size_t>(u)];
        if (n < 0 || strips == 0) continue;
        // The link that comes to the strip's edge; of several, the one that leads straightest on.
        Pt2 inward;
        for (int h = w.first(u); h >= 0; h = w.after(h))
            if (w.edge(h).strips != 0) inward = unit(minus(w.point(w.other(h)), w.point(u)));
        const TaxiNode& node = nodes_[static_cast<std::size_t>(n)];
        int end = -1;
        double straightest = -2;
        for (int i = 0; i < node.endCount; ++i) {
            const int e = linkEnd(node.firstEnd + i);
            const double onward = -dot(leaving(e), inward);
            if (link(e / 2).crosses == 0 && onward > straightest) {
                end = e;
                straightest = onward;
            }
        }
        if (end < 0) continue;
        const Pt2 toward{-leaving(end).eM, -leaving(end).nM};
        const bool atB = end % 2 == 1;
        for (int i = 0; i < stripCount_; ++i) {
            if ((strips >> i & 1u) == 0) continue;
            for (const int runway : strips_[static_cast<std::size_t>(i)].end) {
                if (runway < 0 || gateCount_ >= kMaxTaxiGates) continue;
                const RunwayEnd& r = runways[runway];
                const Pt2 d = minus(node.at, r.thr);
                const double rightM = d.eM * r.dirN - d.nM * r.dirE;
                const double onward = toward.eM * r.dirE + toward.nM * r.dirN;
                const double cross = std::fabs(toward.eM * r.dirN - toward.nM * r.dirE);
                const double slope = std::fabs(onward) < flattest * cross
                                         ? onward / cross
                                         : std::copysign(flattest, onward);
                const double meetM = d.eM * r.dirE + d.nM * r.dirN + std::fabs(rightM) * slope;
                if (meetM < r.startM - kGateBeyondM || meetM > r.endM + kGateBeyondM) continue;
                RunwayGate& g = gates_[static_cast<std::size_t>(gateCount_++)];
                g.runway = runway;
                g.place = {end / 2, atB ? link(end / 2).lenM : 0};
                g.toward = atB ? 1 : -1;
                g.alongM = std::clamp(meetM, r.startM + kGateInsideM, r.endM - kGateInsideM);
                g.turnRad = std::acos(std::clamp(onward, -1.0, 1.0));
            }
        }
    }
    std::sort(gates_.begin(), gates_.begin() + gateCount_,
              [](const RunwayGate& a, const RunwayGate& b) {
                  if (a.runway != b.runway) return a.runway < b.runway;
                  return a.alongM != b.alongM ? a.alongM < b.alongM : a.place.link < b.place.link;
              });
}

void TaxiGraph::gridSegments() {
    grid_.build(stored_ - 1, [this](int i, Pt2& a, Pt2& b) {
        const std::size_t k = static_cast<std::size_t>(i);
        a = points_[k];
        b = points_[k + 1];
        return owner_[k] == owner_[k + 1];
    });
}

int TaxiGraph::linkEnd(int i) const {
    return ends_[static_cast<std::size_t>(i)];
}

void TaxiGraph::setRoom(int link, float roomM) {
    links_[static_cast<std::size_t>(link)].roomM = roomM;
}

int TaxiGraph::segmentAt(const TaxiLink& l, double alongM) const {
    const double* first = along_.data() + l.first;
    const double* next = std::upper_bound(first + 1, first + l.count - 1, alongM);
    return l.first + static_cast<int>(next - first) - 1;
}

Pt2 TaxiGraph::at(const TaxiPlace& p) const {
    const std::size_t k = static_cast<std::size_t>(segmentAt(link(p.link), p.alongM));
    const double lenM = along_[k + 1] - along_[k];
    const double t = lenM > 0 ? std::clamp((p.alongM - along_[k]) / lenM, 0.0, 1.0) : 0.0;
    return between(points_[k], points_[k + 1], t);
}

Pt2 TaxiGraph::direction(const TaxiPlace& p) const {
    const std::size_t k = static_cast<std::size_t>(segmentAt(link(p.link), p.alongM));
    return unit(minus(points_[k + 1], points_[k]));
}

bool TaxiGraph::nearest(const Pt2& p, double maxM, TaxiPlace& out, double& distanceM,
                        int skipLink) const {
    if (grid_.cols == 0) return false;
    const int x0 = grid_.column(p.eM), y0 = grid_.row(p.nM);
    double bestM = maxM;
    int found = -1, segment = 0;
    const auto look = [&](int x, int y) {
        if (x < 0 || x >= grid_.cols || y < 0 || y >= grid_.rows) return;
        const std::size_t cell = static_cast<std::size_t>(y * grid_.cols + x);
        for (int k = grid_.first[cell]; k < grid_.first[cell + 1]; ++k) {
            const int i = grid_.items[static_cast<std::size_t>(k)];
            const std::size_t s = static_cast<std::size_t>(i);
            const int l = owner_[s];
            if (l == skipLink || link(l).crosses != 0) continue;
            const double d = segmentM(p, points_[s], points_[s + 1]);
            if (d < bestM || (d == bestM && (found < 0 || l < found))) {
                bestM = d;
                found = l;
                segment = i;
            }
        }
    };
    // Ring by ring of cells around p's, until the next cannot hold anything nearer.
    const int rings = std::max(grid_.cols, grid_.rows);
    for (int ring = 0; ring < rings && (ring - 1) * grid_.cellM <= bestM; ++ring) {
        for (int x = x0 - ring; x <= x0 + ring; ++x) {
            look(x, y0 - ring);
            if (ring > 0) look(x, y0 + ring);
        }
        for (int y = y0 - ring + 1; y <= y0 + ring - 1; ++y) {
            look(x0 - ring, y);
            look(x0 + ring, y);
        }
    }
    if (found < 0) return false;
    const std::size_t s = static_cast<std::size_t>(segment);
    out = {found,
           along_[s] + nearestT(p, points_[s], points_[s + 1]) * (along_[s + 1] - along_[s])};
    distanceM = bestM;
    return true;
}

int TaxiGraph::near(const Pt2& p, double radiusM, int* out, int maxOut) const {
    if (grid_.cols == 0) return 0;
    std::bitset<kMaxTaxiLinks> close;
    for (int y = grid_.row(p.nM - radiusM); y <= grid_.row(p.nM + radiusM); ++y)
        for (int x = grid_.column(p.eM - radiusM); x <= grid_.column(p.eM + radiusM); ++x) {
            const std::size_t cell = static_cast<std::size_t>(y * grid_.cols + x);
            for (int k = grid_.first[cell]; k < grid_.first[cell + 1]; ++k) {
                const std::size_t s = grid_.items[static_cast<std::size_t>(k)];
                if (segmentM(p, points_[s], points_[s + 1]) <= radiusM) close.set(owner_[s]);
            }
        }
    int count = 0;
    for (int l = 0; l < linkCount_ && count < maxOut; ++l)
        if (close[static_cast<std::size_t>(l)]) out[count++] = l;
    return count;
}

// ---- searching ---------------------------------------------------------------------------------
// A state is a link and the way along it: link * 2 + (1: from b to a), which is also the number of
// the link end it starts at.

TaxiSearch::TaxiSearch() = default;

bool TaxiSearch::usable(int link) const {
    return graph_->link(link).roomM >= needRoomM_;
}

bool TaxiSearch::open(int link, double fromM, double toM) const {
    for (int i = 0; i < closed_.count; ++i) {
        const TaxiClosed::Part& p = closed_.parts[static_cast<std::size_t>(i)];
        if (p.link == link && p.fromM < toM && p.toM > fromM) return false;
    }
    return true;
}

bool TaxiSearch::before(int a, int b) const {
    const double ca = entry_[static_cast<std::size_t>(a)], cb = entry_[static_cast<std::size_t>(b)];
    return ca != cb ? ca < cb : a < b;
}

void TaxiSearch::up(int at) {
    const std::int16_t state = heap_[static_cast<std::size_t>(at)];
    for (; at > 0; at = (at - 1) / 2) {
        const std::int16_t parent = heap_[static_cast<std::size_t>((at - 1) / 2)];
        if (!before(state, parent)) break;
        heap_[static_cast<std::size_t>(at)] = parent;
        slot_[static_cast<std::size_t>(parent)] = static_cast<std::int16_t>(at);
    }
    heap_[static_cast<std::size_t>(at)] = state;
    slot_[static_cast<std::size_t>(state)] = static_cast<std::int16_t>(at);
}

void TaxiSearch::down(int at) {
    const std::int16_t state = heap_[static_cast<std::size_t>(at)];
    for (int child = 2 * at + 1; child < heapCount_; child = 2 * at + 1) {
        if (child + 1 < heapCount_ && before(heap_[static_cast<std::size_t>(child + 1)],
                                             heap_[static_cast<std::size_t>(child)]))
            ++child;
        const std::int16_t next = heap_[static_cast<std::size_t>(child)];
        if (!before(next, state)) break;
        heap_[static_cast<std::size_t>(at)] = next;
        slot_[static_cast<std::size_t>(next)] = static_cast<std::int16_t>(at);
        at = child;
    }
    heap_[static_cast<std::size_t>(at)] = state;
    slot_[static_cast<std::size_t>(state)] = static_cast<std::int16_t>(at);
}

// Offers the ways on from the node where `state` ends.
void TaxiSearch::leave(int state, double costAtEnd, int prev, int depth) {
    if (depth >= TaxiRoute::kMaxSteps) return;
    const TaxiLink& l = graph_->link(state / 2);
    const TaxiNode& node = graph_->node(state % 2 == 0 ? l.b : l.a);
    const world::Pt2 back = graph_->leaving(state ^ 1);
    for (int i = 0; i < node.endCount; ++i) {
        const int on = graph_->linkEnd(node.firstEnd + i);
        if (!usable(on / 2)) continue;
        const double turnRad = std::acos(std::clamp(-dot(back, graph_->leaving(on)), -1.0, 1.0));
        if (turnRad > kTurnMaxRad) continue;
        double cost = costAtEnd;
        if (turnRad > kTurnFreeRad) cost += kTurnCostM * turnRad / (0.5 * kPi);
        if (graph_->link(on / 2).crosses != 0) cost += kCrossCostM;
        const std::size_t k = static_cast<std::size_t>(on);
        if (cost >= entry_[k]) continue;
        entry_[k] = cost;
        prev_[k] = static_cast<std::int16_t>(prev);
        depth_[k] = static_cast<std::int16_t>(depth + 1);
        if (slot_[k] < 0) {
            slot_[k] = static_cast<std::int16_t>(heapCount_);
            heap_[static_cast<std::size_t>(heapCount_++)] = static_cast<std::int16_t>(on);
        }
        up(slot_[k]);
    }
}

void TaxiSearch::from(const TaxiGraph& graph, const TaxiPlace& place, int toward, double halfSpanM,
                      const TaxiClosed* closed) {
    graph_ = &graph;
    from_ = place;
    toward_ = toward;
    needRoomM_ = halfSpanM + kRoomM;
    closed_.count = closed ? closed->count : 0;
    for (int i = 0; i < closed_.count; ++i) {
        const std::size_t k = static_cast<std::size_t>(i);
        closed_.parts[k] = closed->parts[k];
    }
    entry_.fill(kNone);
    slot_.fill(-1);
    heapCount_ = 0;
    if (place.link < 0 || place.link >= graph.linkCount() || !usable(place.link)) return;
    const double lenM = graph.link(place.link).lenM;
    for (int way = 0; way < 2; ++way) {
        if (toward == (way == 0 ? -1 : 1)) continue;
        const double lowM = way == 0 ? place.alongM : 0, highM = way == 0 ? lenM : place.alongM;
        if (open(place.link, lowM, highM)) leave(2 * place.link + way, highM - lowM, -1 - way, 1);
    }
    while (heapCount_ > 0) {
        const int state = heap_[0];
        slot_[static_cast<std::size_t>(state)] = -1;
        heap_[0] = heap_[static_cast<std::size_t>(--heapCount_)];
        if (heapCount_ > 0) down(0);
        const std::size_t k = static_cast<std::size_t>(state);
        const double len = graph.link(state / 2).lenM;
        if (open(state / 2, 0, len)) leave(state, entry_[k] + len, state, depth_[k]);
    }
}

// The cheapest way to `to`; lastState is the step that ends there, -1 - way when it is straight
// along from_'s own link.
double TaxiSearch::best(const TaxiPlace& to, int arrive, int& lastState) const {
    double cost = kNone;
    if (!graph_ || to.link < 0 || to.link >= graph_->linkCount() || !usable(to.link)) return cost;
    const double lenM = graph_->link(to.link).lenM;
    for (int way = 0; way < 2; ++way) {
        if (arrive == (way == 0 ? -1 : 1)) continue;
        if (to.link == from_.link && toward_ != (way == 0 ? -1 : 1)) {
            const double aheadM = way == 0 ? to.alongM - from_.alongM : from_.alongM - to.alongM;
            if (aheadM >= 0 && aheadM <= cost &&
                open(to.link, std::min(to.alongM, from_.alongM),
                     std::max(to.alongM, from_.alongM))) {
                cost = aheadM;
                lastState = -1 - way;
            }
        }
        const int state = 2 * to.link + way;
        const double entry = entry_[static_cast<std::size_t>(state)];
        const double lowM = way == 0 ? 0 : to.alongM, highM = way == 0 ? to.alongM : lenM;
        if (entry < kNone && entry + highM - lowM < cost && open(to.link, lowM, highM)) {
            cost = entry + highM - lowM;
            lastState = state;
        }
    }
    return cost;
}

double TaxiSearch::cost(const TaxiPlace& to, int arrive) const {
    int last = 0;
    const double cost = best(to, arrive, last);
    return cost < kNone ? cost : -1;
}

bool TaxiSearch::route(const TaxiPlace& to, int arrive, TaxiRoute& out) const {
    int state = 0;
    if (!(best(to, arrive, state) < kNone)) return false;
    out.from = from_;
    out.to = to;
    if (state < 0) {
        out.count = 1;
        out.steps[0] = static_cast<std::int16_t>(2 * from_.link - 1 - state);
        out.lengthM = std::fabs(to.alongM - from_.alongM);
        return true;
    }
    out.count = depth_[static_cast<std::size_t>(state)];
    out.lengthM = state % 2 == 0 ? to.alongM : graph_->link(to.link).lenM - to.alongM;
    for (int i = out.count - 1; i > 0; --i) {
        out.steps[static_cast<std::size_t>(i)] = static_cast<std::int16_t>(state);
        state = prev_[static_cast<std::size_t>(state)];
        if (i > 1) out.lengthM += graph_->link(state / 2).lenM;
    }
    // Now -1 - way: the first step, what is left of from_'s link that way.
    const int way = -1 - state;
    out.steps[0] = static_cast<std::int16_t>(2 * from_.link + way);
    out.lengthM += way == 0 ? graph_->link(from_.link).lenM - from_.alongM : from_.alongM;
    return true;
}

}  // namespace fsim::traffic

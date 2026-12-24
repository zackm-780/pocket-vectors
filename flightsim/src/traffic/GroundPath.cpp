// The way of one aircraft on the ground: lines and arcs and how fast it may be on them.

#include <algorithm>
#include <cmath>
#include <limits>

#include "core/Geo.h"
#include "core/Units.h"
#include "traffic/GroundFlow.h"

namespace fsim::traffic {
namespace {

using world::Pt2;

constexpr double kStraightMps = ktToMps(15);
constexpr double kRunwayMps = ktToMps(40);
constexpr double kBrakeMps2 = 1, kRunwayBrakeMps2 = 2, kAccelMps2 = 1;
constexpr double kSideMps2 = 0.6;        // in an arc
constexpr double kTurnRateRadps = 0.35;  // and never turning faster than this
constexpr double kLeastRadiusM = 1.5;    // of a corner there is no room for
constexpr double kMostCornerRad = degToRad(170);
constexpr double kNoCornerRad = 1e-4;        // less is straight on
constexpr double kSameM = 0.1;               // points this close are one
constexpr double kAlignedRad = degToRad(1);  // a heading this far off the line is turned onto it
constexpr double kTurnRadiusM = 2;           // of turning round, at most
constexpr double kBackOnM = 20;              // on the line again after turning
constexpr double kThinM[] = {0.05, 0.5, 1, 2};

double distM(const Pt2& a, const Pt2& b) {
    const double e = b.eM - a.eM, n = b.nM - a.nM;
    return std::sqrt(e * e + n * n);
}
double bearingRad(const Pt2& from, const Pt2& to) {
    return std::atan2(to.eM - from.eM, to.nM - from.nM);
}
Pt2 ahead(const Pt2& p, double headingRad, double lenM) {
    return {p.eM + std::sin(headingRad) * lenM, p.nM + std::cos(headingRad) * lenM};
}
double segmentM(const Pt2& p, const Pt2& a, const Pt2& b, double& t) {
    const double e = b.eM - a.eM, n = b.nM - a.nM, len2 = e * e + n * n;
    t = len2 > 0 ? std::clamp(((p.eM - a.eM) * e + (p.nM - a.nM) * n) / len2, 0.0, 1.0) : 0.0;
    return distM(p, {a.eM + t * e, a.nM + t * n});
}

struct Line {  // a polyline with the radius of each of its points
    std::array<Pt2, GroundPath::kMaxPoints> at;
    std::array<double, GroundPath::kMaxPoints> radiusM;
    int count = 0;

    bool add(const Pt2& p, double radius) {
        if (count > 0 && distM(at[static_cast<std::size_t>(count - 1)], p) <= kSameM) {
            double& last = radiusM[static_cast<std::size_t>(count - 1)];
            last = std::max(last, radius);
            return true;
        }
        if (count == GroundPath::kMaxPoints) return false;
        at[static_cast<std::size_t>(count)] = p;
        radiusM[static_cast<std::size_t>(count++)] = radius;
        return true;
    }
};

// Douglas-Peucker: keeps the points that move the line by tolM or more, and those with a radius
// larger than the least (the runway's corners).
void thin(const Line& in, double tolM, Line& out) {
    std::array<bool, GroundPath::kMaxPoints> keep{};
    std::array<std::array<int, 2>, GroundPath::kMaxPoints> spans;
    double leastM = in.radiusM[1];  // the first one's is for turning round, not for a corner
    for (int i = 1; i < in.count; ++i)
        leastM = std::min(leastM, in.radiusM[static_cast<std::size_t>(i)]);
    int from = 0;
    keep[0] = true;
    for (int i = 1; i < in.count; ++i) {
        if (i + 1 < in.count && !(in.radiusM[static_cast<std::size_t>(i)] > leastM)) continue;
        keep[static_cast<std::size_t>(i)] = true;
        int depth = 0;
        spans[static_cast<std::size_t>(depth++)] = {from, i};
        while (depth > 0) {
            const auto [a, b] = spans[static_cast<std::size_t>(--depth)];
            int far = -1;
            double farM = tolM;
            for (int k = a + 1; k < b; ++k) {
                double t = 0;
                const double offM =
                    segmentM(in.at[static_cast<std::size_t>(k)], in.at[static_cast<std::size_t>(a)],
                             in.at[static_cast<std::size_t>(b)], t);
                if (offM >= farM) {
                    far = k;
                    farM = offM;
                }
            }
            if (far < 0) continue;
            keep[static_cast<std::size_t>(far)] = true;
            spans[static_cast<std::size_t>(depth++)] = {a, far};
            spans[static_cast<std::size_t>(depth++)] = {far, b};
        }
        from = i;
    }
    out.count = 0;
    for (int i = 0; i < in.count; ++i)
        if (keep[static_cast<std::size_t>(i)])
            out.add(in.at[static_cast<std::size_t>(i)], in.radiusM[static_cast<std::size_t>(i)]);
}

bool push(GroundPath& path, const Pt2& at, double headingRad, double lenM, double curve) {
    if (lenM <= 1e-6) return true;
    if (path.count == GroundPath::kMaxPieces) return false;
    GroundPath::Piece& p = path.pieces[static_cast<std::size_t>(path.count++)];
    p = {};
    p.at = at;
    p.headingRad = headingRad;
    p.lenM = lenM;
    p.curve = curve;
    p.startM = path.lengthM;
    path.lengthM += lenM;
    return true;
}

// Replaces the line's first point by a turn from the heading it has onto a straight that joins the
// line kBackOnM on, and puts that turn on the path.
bool turnOnto(GroundPath& path, Line& line, double headingRad) {
    const Pt2 from = line.at[0];
    // The point of the line kBackOnM along it, and the first one after that.
    Pt2 join = line.at[static_cast<std::size_t>(line.count - 1)];
    int next = line.count;
    double goneM = 0;
    for (int i = 1; i < line.count; ++i) {
        const Pt2 &a = line.at[static_cast<std::size_t>(i - 1)],
                  &b = line.at[static_cast<std::size_t>(i)];
        const double lenM = distM(a, b);
        if (goneM + lenM >= kBackOnM) {
            const double t = lenM > 0 ? (kBackOnM - goneM) / lenM : 0;
            join = {a.eM + t * (b.eM - a.eM), a.nM + t * (b.nM - a.nM)};
            next = i;
            break;
        }
        goneM += lenM;
    }
    const double offRad = wrapPi(bearingRad(from, join) - headingRad);
    if (std::fabs(offRad) <= kAlignedRad) return true;
    // Right when the way is back the way it came: 4 m to the right and onto the line.
    const double side = offRad > 0 || std::fabs(offRad) > kMostCornerRad ? 1.0 : -1.0;
    const double radiusM = std::clamp(line.radiusM[0], kLeastRadiusM, kTurnRadiusM);
    const Pt2 centre = ahead(from, headingRad + side * kPi / 2, radiusM);
    const double awayM = distM(centre, join);
    if (awayM <= radiusM + kSameM) return false;
    const double outRad = bearingRad(centre, join) + side * std::asin(radiusM / awayM);
    const double turnRad = wrap2Pi(side * (outRad - headingRad));
    if (!push(path, from, headingRad, radiusM * turnRad, side / radiusM)) return false;
    // The rest: from the end of the turn over the joining point.
    Line rest;
    rest.add(ahead(centre, outRad - side * kPi / 2, radiusM), line.radiusM[0]);
    rest.add(join, line.radiusM[0]);
    for (int i = next; i < line.count; ++i)
        rest.add(line.at[static_cast<std::size_t>(i)], line.radiusM[static_cast<std::size_t>(i)]);
    line = rest;
    return true;
}

// Lines and arcs along the polyline.
bool corners(GroundPath& path, const Line& line) {
    Pt2 from = line.at[0];
    double headingRad = bearingRad(from, line.at[1]);
    for (int i = 1; i + 1 < line.count; ++i) {
        const Pt2 &a = line.at[static_cast<std::size_t>(i - 1)],
                  &b = line.at[static_cast<std::size_t>(i)],
                  &c = line.at[static_cast<std::size_t>(i + 1)];
        const double onRad = bearingRad(b, c);
        const double turnRad = wrapPi(onRad - headingRad);
        if (std::fabs(turnRad) < kNoCornerRad) continue;
        if (std::fabs(turnRad) > kMostCornerRad) return false;
        const double k = std::tan(0.5 * std::fabs(turnRad));
        const double roomM = std::min(distM(a, b) * (i == 1 ? 1.0 : 0.5),
                                      distM(b, c) * (i + 2 == line.count ? 1.0 : 0.5));
        double tangentM = std::min(line.radiusM[static_cast<std::size_t>(i)] * k, roomM);
        double radiusM = tangentM / k;
        if (radiusM < kLeastRadiusM) {
            radiusM = kLeastRadiusM;
            tangentM = radiusM * k;
            if (tangentM > roomM + kSameM) return false;
        }
        const Pt2 start = ahead(b, headingRad + kPi, tangentM);
        const double straightM = (start.eM - from.eM) * std::sin(headingRad) +
                                 (start.nM - from.nM) * std::cos(headingRad);
        if (straightM < -kSameM) return false;
        if (!push(path, from, headingRad, straightM, 0) ||
            !push(path, start, headingRad, radiusM * std::fabs(turnRad),
                  std::copysign(1 / radiusM, turnRad)))
            return false;
        from = ahead(b, onRad, tangentM);
        headingRad = onRad;
    }
    const Pt2& end = line.at[static_cast<std::size_t>(line.count - 1)];
    return push(
        path, from, headingRad,
        (end.eM - from.eM) * std::sin(headingRad) + (end.nM - from.nM) * std::cos(headingRad), 0);
}

// The fastest from which `mps` can still be made after distM at brakeMps2.
double brakingMps(double mps, double brakeMps2, double distanceM) {
    return std::sqrt(mps * mps + 2 * brakeMps2 * std::max(0.0, distanceM));
}

int pieceAt(const GroundPath& path, double alongM) {
    const auto first = path.pieces.begin();
    const auto past =
        std::upper_bound(first + 1, first + std::max(path.count, 1), alongM,
                         [](double s, const GroundPath::Piece& p) { return s < p.startM; });
    return static_cast<int>(past - first) - 1;
}

GroundPath::At onPiece(const GroundPath::Piece& p, double intoM) {
    GroundPath::At at;
    at.curve = p.curve;
    at.headingRad = p.headingRad + p.curve * intoM;
    if (p.curve == 0) {
        at.at = ahead(p.at, p.headingRad, intoM);
    } else {
        at.at = {p.at.eM + (std::cos(p.headingRad) - std::cos(at.headingRad)) / p.curve,
                 p.at.nM + (std::sin(at.headingRad) - std::sin(p.headingRad)) / p.curve};
    }
    return at;
}

}  // namespace

void GroundPath::clear() {
    count = crossingCount = 0;
    lengthM = endMps = 0;
}

bool GroundPath::append(const Pt2* points, const double* radiusM, int pointCount,
                        const double* headingRad) {
    Line all, kept;
    for (int i = 0; i < pointCount; ++i)
        if (!all.add(points[i], radiusM[i])) return false;
    if (all.count < 2) return false;
    const int before = count;
    const double beforeM = lengthM;
    for (const double tolM : kThinM) {
        thin(all, tolM, kept);
        if ((!headingRad || turnOnto(*this, kept, *headingRad)) && corners(*this, kept))
            return true;
        count = before;
        lengthM = beforeM;
    }
    return false;
}

double GroundPath::trim(double fromM, double toM) {
    const int first = pieceAt(*this, fromM);
    const double offM = pieces[static_cast<std::size_t>(first)].startM;
    int n = 0;
    lengthM = 0;
    for (int i = first; i < count; ++i) {
        Piece p = pieces[static_cast<std::size_t>(i)];
        p.startM -= offM;
        p.lenM = std::min(p.lenM, toM - offM - p.startM);
        if (p.lenM <= 1e-6) break;
        lengthM = p.startM + p.lenM;
        pieces[static_cast<std::size_t>(n++)] = p;
    }
    count = n;
    return offM;
}

void GroundPath::finish(bool runwayStart, double endCapMps) {
    double turnMps = kStraightMps;
    for (int i = 0; i < count; ++i) {
        Piece& p = pieces[static_cast<std::size_t>(i)];
        p.brakeMps2 = kBrakeMps2;
        p.limitMps = kStraightMps;
        if (p.curve != 0) {
            const double radiusM = 1 / std::fabs(p.curve);
            turnMps =
                std::min({kStraightMps, std::sqrt(kSideMps2 * radiusM), kTurnRateRadps * radiusM});
            p.limitMps = turnMps;
        } else if (runwayStart && i == 0) {
            p.limitMps = kRunwayMps;
            p.brakeMps2 = kRunwayBrakeMps2;
        }
    }
    endMps = std::min(endCapMps, turnMps);
    double mps = endMps;
    for (int i = count - 1; i >= 0; --i) {
        Piece& p = pieces[static_cast<std::size_t>(i)];
        p.fromMps = mps = std::min(p.limitMps, brakingMps(mps, p.brakeMps2, p.lenM));
    }
}

GroundPath::At GroundPath::at(double alongM) const {
    if (count == 0) return {};
    const double s = std::clamp(alongM, 0.0, lengthM);
    const Piece& p = pieces[static_cast<std::size_t>(pieceAt(*this, s))];
    return onPiece(p, s - p.startM);
}

double GroundPath::nearestM(const Pt2& point, double fromM, double toM) const {
    double bestM = std::numeric_limits<double>::max(), found = fromM;
    for (int i = count > 0 ? pieceAt(*this, fromM) : 0; i < count; ++i) {
        const Piece& p = pieces[static_cast<std::size_t>(i)];
        if (p.startM > toM) break;
        const double lo = std::max(0.0, fromM - p.startM);
        const double hi = std::min(p.lenM, toM - p.startM);
        if (hi < lo) continue;
        if (p.curve == 0) {
            double t = 0;
            const double d = segmentM(point, onPiece(p, lo).at, onPiece(p, hi).at, t);
            if (d < bestM) {
                bestM = d;
                found = p.startM + lo + t * (hi - lo);
            }
            continue;
        }
        const int steps = static_cast<int>(hi - lo) + 1;
        for (int k = 0; k <= steps; ++k) {
            const double into = lo + (hi - lo) * k / steps;
            const double d = distM(point, onPiece(p, into).at);
            if (d < bestM) {
                bestM = d;
                found = p.startM + into;
            }
        }
    }
    return found;
}

double GroundPath::speedMps(double alongM, double stopM) const {
    if (count == 0) return 0;
    const int i = pieceAt(*this, alongM);
    const Piece& p = pieces[static_cast<std::size_t>(i)];
    const double endM = p.startM + p.lenM;
    const double onMps = i + 1 < count ? pieces[static_cast<std::size_t>(i + 1)].fromMps : endMps;
    double mps = std::min(p.limitMps, brakingMps(onMps, p.brakeMps2, endM - alongM));
    if (stopM < lengthM + 1) {
        // Past this piece it brakes no harder than on any other.
        const double beyondMps = brakingMps(0, kBrakeMps2, stopM - endM);
        mps = std::min(mps, brakingMps(beyondMps, p.brakeMps2, std::min(stopM, endM) - alongM));
    }
    return mps;
}

double GroundPath::secondsTo(double toM, double alongM, double nowMps) const {
    if (count == 0) return 0;
    toM = std::min(toM, lengthM);
    double s = std::max(alongM, 0.0), v = nowMps, seconds = 0;
    for (int i = pieceAt(*this, s); i < count && s < toM; ++i) {
        const Piece& p = pieces[static_cast<std::size_t>(i)];
        const double endM = std::min(p.startM + p.lenM, toM), lenM = endM - s;
        if (lenM <= 0) continue;
        const double onMps = endM < p.startM + p.lenM ? speedMps(endM, lengthM + 1)
                             : i + 1 < count ? pieces[static_cast<std::size_t>(i + 1)].fromMps
                                             : endMps;
        const double a = kAccelMps2, b = p.brakeMps2;
        const double outMps = std::min({onMps, p.limitMps, brakingMps(v, a, lenM)});
        // Up at a, along at the top and down at b.
        double top = std::min(
            p.limitMps, std::sqrt((2 * a * b * lenM + b * v * v + a * outMps * outMps) / (a + b)));
        top = std::max({top, v, outMps});
        const double up = (top - v) / a, down = (top - outMps) / b;
        const double restM =
            lenM - (top * top - v * v) / (2 * a) - (top * top - outMps * outMps) / (2 * b);
        seconds += up + down + std::max(0.0, restM) / std::max(top, 0.1);
        v = outMps;
        s = endM;
    }
    return seconds;
}

}  // namespace fsim::traffic

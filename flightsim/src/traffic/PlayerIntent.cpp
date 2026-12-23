#include "traffic/PlayerIntent.h"

#include <algorithm>
#include <cmath>

#include "core/Geo.h"
#include "core/Units.h"

namespace fsim::traffic {
namespace {

constexpr double kParallelRad = degToRad(15);
constexpr double kParallelApartM = ftToM(2500);  // closer parallel centerlines are one runway
constexpr double kCrossingApartM = 300;          // between the pavements of runways that cross
constexpr double kSameEndM = 100;                // two ends at the same place

double distM(const world::Pt2& a, const world::Pt2& b) {
    return std::hypot(a.eM - b.eM, a.nM - b.nM);
}

world::Pt2 alongLine(const RunwayEnd& r, double m) {
    return {r.thr.eM + r.dirE * m, r.thr.nM + r.dirN * m};
}

// From a point to the pavement's centerline, and from its whole line.
double toPavementM(const RunwayEnd& r, const world::Pt2& p) {
    const double alongM = (p.eM - r.thr.eM) * r.dirE + (p.nM - r.thr.nM) * r.dirN;
    return distM(p, alongLine(r, std::clamp(alongM, r.startM, r.endM)));
}
double toLineM(const RunwayEnd& r, const world::Pt2& p) {
    return std::fabs((p.eM - r.thr.eM) * r.dirN - (p.nM - r.thr.nM) * r.dirE);
}

bool conflicting(const RunwayEnd& a, const RunwayEnd& b) {
    const double offRad = std::fabs(wrapPi(a.courseTrueRad - b.courseTrueRad));
    if (std::min(offRad, kPi - offRad) <= kParallelRad) {
        const double apartM = std::min(toLineM(a, alongLine(b, 0.5 * (b.startM + b.endM))),
                                       toLineM(b, alongLine(a, 0.5 * (a.startM + a.endM))));
        return apartM < kParallelApartM;
    }
    const world::Pt2 a0 = alongLine(a, a.startM), a1 = alongLine(a, a.endM);
    const world::Pt2 b0 = alongLine(b, b.startM), b1 = alongLine(b, b.endM);
    // Which side of the other's line each end is on: opposite sides both ways means they cross.
    const auto side = [](const RunwayEnd& r, const world::Pt2& p) {
        return (p.eM - r.thr.eM) * r.dirN - (p.nM - r.thr.nM) * r.dirE;
    };
    if (side(a, b0) * side(a, b1) < 0 && side(b, a0) * side(b, a1) < 0) return true;
    const double gapM =
        std::min({toPavementM(a, b0), toPavementM(a, b1), toPavementM(b, a0), toPavementM(b, a1)});
    return gapM - a.halfWidthM - b.halfWidthM < kCrossingApartM;
}

}  // namespace

void FieldRunways::build(const Airport& airport) {
    airport_ = &airport;
    frame_ = world::LocalFrame(airport.latDeg, airport.lonDeg);
    count_ = static_cast<int>(std::min<std::size_t>(airport.runways.size(), kMaxRunwayEnds));
    for (int i = 0; i < count_; ++i) {
        const Runway& r = airport.runways[static_cast<std::size_t>(i)];
        RunwayEnd& e = ends_[static_cast<std::size_t>(i)];
        e = {};
        e.thr = frame_.toLocal({r.thrLatDeg, r.thrLonDeg});
        const world::Pt2 end = frame_.toLocal({r.endLatDeg, r.endLonDeg});
        const bool noStart = r.startLatDeg == 0 && r.startLonDeg == 0;
        const world::Pt2 start = noStart ? e.thr : frame_.toLocal({r.startLatDeg, r.startLonDeg});
        e.courseTrueRad = wrap2Pi(degToRad(r.headingTrueDeg));
        const double lenM = distM(e.thr, end);
        e.dirE = lenM > 1 ? (end.eM - e.thr.eM) / lenM : std::sin(e.courseTrueRad);
        e.dirN = lenM > 1 ? (end.nM - e.thr.nM) / lenM : std::cos(e.courseTrueRad);
        e.endM = lenM > 1 ? lenM : ftToM(r.lengthFt);
        e.startM = std::min(0.0, (start.eM - e.thr.eM) * e.dirE + (start.nM - e.thr.nM) * e.dirN);
        e.halfWidthM = 0.5 * ftToM(r.widthFt > 0 ? r.widthFt : r.hard ? 75.0 : 100.0);
        e.thrElevFt = r.thrElevFt;
        e.endElevFt = r.endElevFt;
        e.lengthFt = r.lengthFt;
        e.hard = r.hard;
        e.conflicts = static_cast<std::uint16_t>(1u << i);
    }
    for (int i = 0; i < count_; ++i) {
        RunwayEnd& a = ends_[static_cast<std::size_t>(i)];
        const Runway& ra = airport.runways[static_cast<std::size_t>(i)];
        for (int j = 0; j < count_; ++j) {
            if (i == j) continue;
            RunwayEnd& b = ends_[static_cast<std::size_t>(j)];
            const bool named =
                !ra.oppositeIdent.empty() &&
                airport.runways[static_cast<std::size_t>(j)].ident == ra.oppositeIdent;
            const bool sameEnds = distM(alongLine(a, a.startM), alongLine(b, b.endM)) < kSameEndM &&
                                  distM(alongLine(a, a.endM), alongLine(b, b.startM)) < kSameEndM;
            if (named || sameEnds) a.opposite = j;
            if (a.opposite == j || conflicting(a, b)) {
                a.conflicts = static_cast<std::uint16_t>(a.conflicts | 1u << j);
                b.conflicts = static_cast<std::uint16_t>(b.conflicts | 1u << i);
            }
        }
    }
}

RunwayPos FieldRunways::position(int runway, double latDeg, double lonDeg) const {
    const RunwayEnd& r = (*this)[runway];
    const world::Pt2 p = frame_.toLocal({latDeg, lonDeg});
    const double eM = p.eM - r.thr.eM, nM = p.nM - r.thr.nM;
    return {eM * r.dirE + nM * r.dirN, eM * r.dirN - nM * r.dirE};
}

LatLon FieldRunways::at(int runway, double alongM, double rightM) const {
    const RunwayEnd& r = (*this)[runway];
    const world::Pt2 p = alongLine(r, alongM);
    return frame_.toLatLon({p.eM + r.dirN * rightM, p.nM - r.dirE * rightM});
}

double FieldRunways::surfaceFt(int runway, double alongM) const {
    const RunwayEnd& r = (*this)[runway];
    const double t = r.endM > 0 ? std::clamp(alongM / r.endM, 0.0, 1.0) : 0.0;
    return r.thrElevFt + t * (r.endElevFt - r.thrElevFt);
}

}  // namespace fsim::traffic

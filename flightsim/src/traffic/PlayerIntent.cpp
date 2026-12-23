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

// What the player is seen doing (TRAFFIC.md section 7).
constexpr double kPersistS = 3;                // a new reading counts after this long
constexpr double kEdgeM = 10;                  // around the pavement: still on the runway
constexpr double kBesideM = 90;                // from the pavement's edge: holding short of it
constexpr double kRollKt = 40, kGainKt = 0.5;  // departing: faster than this, and than 1 s ago
constexpr double kLowFt = 200;                 // over the pavement: low along it
constexpr double kContactS = 1;  // on or along a runway this long before it was "left"
constexpr double kDepartedS = 60;
constexpr double kFinalM = nmToM(10);
constexpr double kConeRad = degToRad(15), kTrackRad = degToRad(30);
constexpr double kFinalFt = 3500, kClimbFpm = 200;
constexpr double kKeepM = 300;  // of cross-track, before another runway is taken
constexpr double kSlowKt = 30;  // the slowest an ETA is worked out with
constexpr double kPatternM = nmToM(3), kPatternFt = 2000;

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
// How far outside the pavement, 0 on it.
double outsideM(const RunwayEnd& r, const RunwayPos& p) {
    const double alongM = std::max({r.startM - p.alongM, p.alongM - r.endM, 0.0});
    return std::hypot(alongM, std::max(std::fabs(p.rightM) - r.halfWidthM, 0.0));
}
bool onPavement(const RunwayEnd& r, const RunwayPos& p) {
    return p.alongM >= r.startM - kEdgeM && p.alongM <= r.endM + kEdgeM &&
           std::fabs(p.rightM) <= r.halfWidthM + kEdgeM;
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

void PlayerIntent::update(const FieldRunways& runways, const PlayerView& player, double simTimeS) {
    const PlayerSeen now = read(runways, player, simTimeS);
    const auto same = [](const PlayerSeen& a, const PlayerSeen& b) {
        return a.doing == b.doing && a.runway == b.runway;
    };
    if (!started_ || !same(now, raw_)) raw_ = now;
    raw_.etaS = now.etaS;
    if (!started_ || (!same(raw_, seen_) && simTimeS - raw_.sinceS >= kPersistS - 1e-6))
        seen_ = raw_;
    if (same(raw_, seen_)) seen_.etaS = raw_.etaS;
    started_ = true;
}

PlayerSeen PlayerIntent::read(const FieldRunways& runways, const PlayerView& player,
                              double simTimeS) {
    // Faster than one second ago: against the newest speed that is at least that old.
    Speed before;
    for (const Speed& s : speeds_)
        if (s.timeS <= simTimeS - 1 + 1e-6 && s.timeS > before.timeS) before = s;
    speeds_[next_++ % speeds_.size()] = {simTimeS, player.gsKt};
    const bool faster = before.timeS > -1e8 && player.gsKt > before.gsKt + kGainKt;

    PlayerSeen out;
    out.sinceS = simTimeS;
    int touching = -1, arriving = -1, beside = -1;
    double bestOffRad = 10, bestCrossM = 1e9, bestBesideM = kBesideM, bestStartM = 1e9;
    double arrivingM = 0, keptCrossM = 1e9, keptM = 0, nearestM = 1e9;
    const int keep = raw_.doing == PlayerDoing::Arriving ? raw_.runway : -1;
    for (int i = 0; i < runways.count(); ++i) {
        const RunwayEnd& r = runways[i];
        const RunwayPos p = runways.position(i, player.latDeg, player.lonDeg);
        const double thrM = std::hypot(p.alongM, p.rightM);
        nearestM = std::min(nearestM, thrM);
        if (player.onGround) {
            const double offRad = std::fabs(wrapPi(player.headingTrueRad - r.courseTrueRad));
            if (onPavement(r, p) && offRad < bestOffRad) {
                touching = i;
                bestOffRad = offRad;
            }
            // Beside it: the nearer pavement, and of its two directions the one that starts here.
            const double outM = outsideM(r, p);
            const double startM = std::hypot(p.alongM - r.startM, p.rightM);
            const bool nearer =
                outM < bestBesideM - 1 || (outM < bestBesideM + 1 && startM < bestStartM);
            if (outM <= kBesideM && nearer) {
                beside = i;
                bestBesideM = outM;
                bestStartM = startM;
            }
            continue;
        }
        if (std::fabs(wrapPi(player.trackTrueRad - r.courseTrueRad)) > kTrackRad) continue;
        const bool over =
            onPavement(r, p) && player.altMslFt - runways.surfaceFt(i, p.alongM) < kLowFt;
        if (over) touching = i;
        if (over && rolled_) continue;  // lifting off and staying low is not arriving
        const bool cone = p.alongM < 0 && thrM <= kFinalM &&
                          std::atan2(std::fabs(p.rightM), -p.alongM) <= kConeRad &&
                          player.altMslFt - r.thrElevFt < kFinalFt;
        if ((!over && !cone) || player.vsFpm > kClimbFpm) continue;
        const double crossM = std::fabs(p.rightM);
        const double toGoM = over ? 0 : thrM;
        if (i == keep) {
            keptCrossM = crossM;
            keptM = toGoM;
        }
        if (crossM < bestCrossM) {
            arriving = i;
            bestCrossM = crossM;
            arrivingM = toGoM;
        }
    }
    if (arriving >= 0 && keptCrossM < bestCrossM + kKeepM) {
        arriving = keep;
        arrivingM = keptM;
    }

    if (touching >= 0) {
        if (touching != touch_) touchFromS_ = simTimeS;
        if (simTimeS - touchFromS_ >= kContactS - 1e-6) {
            left_ = touching;
            leftS_ = simTimeS;
        }
    } else if (player.onGround) {
        left_ = -1;  // taxied off: nothing has been left into the air
    }
    touch_ = touching;
    if (player.onGround) {
        const bool slowing = player.gsKt < kRollKt || player.gsKt < before.gsKt - kGainKt;
        rolled_ = touching >= 0 && !slowing && (rolled_ || faster);
    } else if (touching < 0) {
        rolled_ = false;
    }

    if (player.onGround) {
        if (touching >= 0) {
            const bool rolling = player.gsKt > kRollKt && faster;
            out.doing = rolling ? PlayerDoing::Departing : PlayerDoing::OnRunway;
            out.runway = touching;
        } else {
            out.doing = PlayerDoing::Holding;
            out.runway = beside;
        }
    } else if (arriving >= 0) {
        out.doing = PlayerDoing::Arriving;
        out.runway = arriving;
        out.etaS = simTimeS + arrivingM / ktToMps(std::max<double>(player.gsKt, kSlowKt));
    } else if (left_ >= 0 && simTimeS - leftS_ < kDepartedS) {
        out.doing = PlayerDoing::Departing;
        out.runway = left_;
        lastRunway_ = left_;
        lastLeftS_ = leftS_;
    } else if (nearestM <= kPatternM && runways.airport() &&
               player.altMslFt - runways.airport()->elevFt < kPatternFt) {
        out.doing = PlayerDoing::InPattern;
    }
    return out;
}

}  // namespace fsim::traffic

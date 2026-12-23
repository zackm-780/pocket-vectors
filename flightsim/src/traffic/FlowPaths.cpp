// Every air path is a polyline in the runway's frame (x along the landing direction from the
// threshold, y to the right) with a speed at each corner. One rule gives them all their heights
// (finishRoute), and TrafficPath makes them flyable.

#include "traffic/FlowPaths.h"

#include <algorithm>
#include <cmath>

#include "core/Geo.h"
#include "core/Units.h"
#include "nav/FlyBy.h"
#include "traffic/AirportOps.h"
#include "traffic/Conflict.h"

namespace fsim::traffic {
namespace {

constexpr double kMPerDeg = kEarthRadiusM * kRadPerDeg;
// The approach (start values).
constexpr double kGlide = 0.0524077793;  // tan 3 degrees
constexpr double kAimM = 300, kAimFrac = 0.15, kFlareJetFt = 25, kFlareFt = 12;
constexpr double kLevelJetFt = 3000, kLevelFt = 1500;  // above the field, until the glide path
constexpr double kFastJetKt = 210, kFastKt = 100;
constexpr double kJoinMinNm = 6, kJoinLegNm = 4, kHalfRoot2 = 0.70710678118;
// The circuit and the other paths.
constexpr double kDesignBankDeg = 22;         // TrafficPath's
constexpr double kRateMargin = 0.85;          // of the type's climb and descent rates
constexpr double kMaxDescent = 0.0699268119;  // tan 4 degrees
constexpr double kMinWidthNm = 0.8, kWidthRadii = 2.2;
constexpr double kFinalRadii = 2.1;  // a final at least this many radii
constexpr double kFinalJetNm = 2.5, kFinalNm = 1.0;
constexpr double kSideStepNm = 0.3, kGoAroundFt = 500, kSideStepRunNm = 0.9;
constexpr double kDepartTurnFt = 1000, kAwayNm = 10;
constexpr double kTerrainFt = 500, kTerrainFreeNm = 2, kTerrainStepNm = 0.5;
// The runway.
constexpr double kTouchSlope = 0.0069814;  // tan 0.4 degrees
constexpr double kTouchdownMaxFt = 3000;
constexpr double kRollS = 1.5, kBrakeMps2 = 2.0, kMaxBrakeMps2 = 4.0;
constexpr double kTaxiMps = 15 * 0.514444, kTurnMps = 8 * 0.514444, kTaxiMps2 = 1.0;
constexpr double kRollJetMps2 = 2.0, kRollLightMps2 = 1.6, kMaxRollMps2 = 4.5;
constexpr double kLiftFrac = 0.65, kAirborneByFrac = 0.8, kMinRollS = 3;
constexpr double kStopBesideM = 60, kRollOnM = 80;
constexpr double kPitchRate = degToRad(3), kRotatedRad = degToRad(8), kTouchPitchRad = degToRad(4);
constexpr double kCrabS = 3;  // the drift comes in over the last seconds of a takeoff

float compassRad(double rad) {
    const float r = static_cast<float>(wrap2Pi(rad));
    return r < static_cast<float>(kTwoPi) ? r : 0.0f;
}

const RunwayEnd& endOf(const FlowSite& s) {
    return (*s.runways)[s.runway];
}
double courseRad(const FlowSite& s) {
    return std::atan2(endOf(s).dirE, endOf(s).dirN);
}

// The wind along a track, and across it toward the right.
struct Along {
    double tailKt, crossKt;
};
Along windAlong(const TrafficWind& wind, double trackRad) {
    const double toRad = degToRad(wind.fromTrueDeg) + kPi;
    return {wind.kt * std::cos(toRad - trackRad), wind.kt * std::sin(toRad - trackRad)};
}
double gsKtAt(const FlowSite& s, double iasKt, double altFt, double trackRad) {
    const double tasKt = tasKtFromIas(iasKt, altFt);
    const Along w = windAlong(s.wind, trackRad);
    return w.tailKt + std::sqrt(std::max(0.0, tasKt * tasKt - w.crossKt * w.crossKt));
}
double speed(const FlowSite& s, double iasKt) {
    return std::clamp<double>(iasKt, s.type->minKt, s.type->maxKt);
}
double iasOf(const FlowSite& s, const TrafficPose& p) {
    const Along w = windAlong(s.wind, p.trackTrueRad);
    return speed(s, std::hypot(p.gsKt - w.tailKt, w.crossKt) / tasKtFromIas(1.0, p.altMslFt));
}
double liftKt(const FlowSite& s) {  // IAS
    return std::max(s.type->vrKt, s.type->minKt);
}

// The turn radius a path is sized with: the fastest the ground can go by.
double radiusAt(const FlowSite& s, double iasKt, double altFt) {
    return nmToM(flyByRadiusNm(tasKtFromIas(iasKt, altFt) + s.wind.kt, kDesignBankDeg));
}
// Height per distance that a rate allows at a speed, however the wind blows.
double gradient(const FlowSite& s, double rateFpm, double iasKt, double altFt) {
    return kRateMargin * rateFpm / mpsToFpm(ktToMps(tasKtFromIas(iasKt, altFt) + s.wind.kt));
}

// The 3 degree path to the aim point. flareM: along the runway, where an air path ends.
struct Approach {
    double aimM, aimFt, flareM;
    explicit Approach(const FlowSite& s) {
        aimM = std::min(kAimM, kAimFrac * endOf(s).endM);
        aimFt = s.runways->surfaceFt(s.runway, aimM);
        flareM = aimM - ftToM(s.type->jet() ? kFlareJetFt : kFlareFt) / kGlide;
    }
    double glideFt(double beforeM) const { return aimFt + mToFt((beforeM + aimM) * kGlide); }
    double beforeM(double altFt) const { return ftToM(altFt - aimFt) / kGlide - aimM; }
};

// The fastest the type can come down the glide path on a track (IAS).
double glideCapKt(const FlowSite& s, double altFt, double trackRad) {
    const double gsKt = mpsToKt(fpmToMps(0.97 * s.type->descentFpm)) / kGlide;
    const Along w = windAlong(s.wind, trackRad);
    const double tasKt = std::hypot(std::max(0.0, gsKt - w.tailKt), w.crossKt);
    return speed(s, tasKt / tasKtFromIas(1.0, altFt));
}

// ---- the one builder of air paths ---------------------------------------------------------------

struct Corner {
    double xM, yM, iasKt;
};
struct Route {
    std::array<Corner, 12> c;
    int n = 0;
    void add(double xM, double yM, double iasKt) {
        c[static_cast<std::size_t>(n++)] = {xM, yM, iasKt};
    }
};

// Climb from startFt at what the type can, up to topFt, and from corner onGlide (the final) on be
// on the glide path to the flare; before it, never higher than a descent to that corner allows.
// onGlide -1: a path that only climbs. nearRunway: it starts there, so no terrain check at first.
struct Heights {
    double startFt = 0, topFt = 0;
    int onGlide = -1;
    bool nearRunway = false;
    bool anyGround = false;  // no terrain check
};

bool finishRoute(const FlowSite& s, const Route& route, const Heights& h, AirPath& out) {
    const Approach app(s);
    const TrafficType& t = *s.type;
    const int n = route.n;
    std::array<double, 12> flownM{}, altFt{};  // flownM: the legs less what the arcs cut off
    for (int i = 1; i < n; ++i) {
        const auto k = static_cast<std::size_t>(i);
        const Corner &a = route.c[k - 1], &b = route.c[k];
        const double lenM = std::hypot(b.xM - a.xM, b.yM - a.yM);
        const double cutM = 0.22 * ((i > 1 ? radiusAt(s, a.iasKt, h.topFt) : 0) +
                                    (i + 1 < n ? radiusAt(s, b.iasKt, h.topFt) : 0));
        flownM[k] = flownM[k - 1] + std::max(0.0, lenM - cutM);
    }
    // On the glide path, this far from the end of the path.
    const auto glideFt = [&](double toEndM) {
        return std::min(h.topFt, app.glideFt(toEndM - app.flareM));
    };
    const auto flownToEndM = [&](int i) {
        return flownM[static_cast<std::size_t>(n - 1)] - flownM[static_cast<std::size_t>(i)];
    };
    std::array<TrafficPathPoint, 12> points{};
    double descent = 0;
    if (h.onGlide > 0)
        descent = std::min(
            kMaxDescent, gradient(s, t.descentFpm,
                                  route.c[static_cast<std::size_t>(h.onGlide - 1)].iasKt, h.topFt));
    for (int i = 0; i < n; ++i) {
        const auto k = static_cast<std::size_t>(i);
        const Corner& c = route.c[k];
        double ft = h.startFt;
        if (i > 0) {
            const double iasKt = std::max(route.c[k - 1].iasKt, c.iasKt);
            ft = altFt[k - 1] +
                 mToFt((flownM[k] - flownM[k - 1]) * gradient(s, t.climbFpm, iasKt, h.topFt));
        }
        if (h.onGlide >= 0 && i >= h.onGlide)
            ft = glideFt(flownToEndM(i));
        else if (h.onGlide > 0)
            ft = std::min(
                ft, glideFt(flownToEndM(h.onGlide)) +
                        mToFt((flownM[static_cast<std::size_t>(h.onGlide)] - flownM[k]) * descent));
        altFt[k] = std::min(ft, h.topFt);
        const LatLon where = s.runways->at(s.runway, c.xM, c.yM);
        // Off the glide path: climb from a leg's start, descend at its end.
        points[k] = {where.latDeg, where.lonDeg, altFt[k], static_cast<float>(c.iasKt),
                     h.onGlide >= 0 && i > h.onGlide ? HeightRule::Straight : HeightRule::TypeRate};
    }
    if (!out.path.build(points.data(), n, t, s.wind)) return false;
    if (h.onGlide >= 0) {
        // Arcs cut the corners: take the glide path's heights from where the path has the points.
        for (int i = h.onGlide; i + 1 < n; ++i)
            points[static_cast<std::size_t>(i)].altMslFt =
                glideFt(out.path.lengthM() - out.path.pointDistM(i));
        if (!out.path.build(points.data(), n, t, s.wind)) return false;
    }

    const double freeM = nmToM(kTerrainFreeNm);
    const double toM = out.path.lengthM() - (h.onGlide >= 0 ? freeM : 0);
    for (double d = h.nearRunway ? freeM : 0; d < toM && !h.anyGround; d += nmToM(kTerrainStepNm)) {
        const TrafficPose p = out.path.sample(d);
        if (p.altMslFt < mToFt(s.terrain->elevationM(p.latDeg, p.lonDeg)) + kTerrainFt)
            return false;
    }
    out.thrM = h.onGlide >= 0 ? out.path.lengthM() - app.flareM : 0;
    out.baseM = out.finalM = out.cruiseAltFt = 0;
    return true;
}

// The pattern of a runway end: which side, how high, how wide, how fast.
struct Circuit {
    double side, topFt, speedKt, baseKt, radiusM, widthM, finalM;
    explicit Circuit(const FlowSite& s) {
        const Airport& a = *s.runways->airport();
        side = rightTraffic(a, a.runways[static_cast<std::size_t>(s.runway)].ident) ? 1 : -1;
        topFt = patternAltMslFt(a, s.type->jet());
        speedKt = speed(s, 1.3 * s.type->vrefKt);
        baseKt = std::min(speed(s, 1.15 * s.type->vrefKt), glideCapKt(s, topFt, courseRad(s)));
        radiusM = radiusAt(s, speedKt, topFt);
        widthM = std::max(nmToM(kMinWidthNm), kWidthRadii * radiusM);
        finalM = std::max(nmToM(s.type->jet() ? kFinalJetNm : kFinalNm), kFinalRadii * radiusM);
    }
};

// The rest of a circuit, from a route that has arrived on the downwind at yM: the base turn finalM
// before the threshold, the final and the flare.
bool finishCircuit(const FlowSite& s, const Circuit& c, Route& route, Heights h, double yM,
                   double finalM, AirPath& out) {
    const Approach app(s);
    const double clearM = kFinalRadii * c.radiusM;  // of a turn, for a point of its own
    // Long enough to come down from abeam midfield at the type's rate.
    const double downM = 0.5 * endOf(s).endM + std::fabs(yM) - c.radiusM;
    const double slope = std::min(kMaxDescent, gradient(s, s.type->descentFpm, c.baseKt, h.topFt));
    finalM = std::max(finalM, (ftToM(h.topFt - app.aimFt) - app.aimM * kGlide - slope * downM) /
                                  (kGlide + slope));
    // Where the glide path begins on the final, the final is long enough to have a point there.
    const double interceptM = app.beforeM(h.topFt);
    const bool level = interceptM < finalM;
    if (level) finalM = std::max(finalM, interceptM + clearM);
    // A point abeam midfield, level: the climb is over by then and the descent starts after it.
    const double fromM = route.c[static_cast<std::size_t>(route.n - 1)].xM;
    const double midM = std::min(0.5 * endOf(s).endM, fromM - clearM);
    if (midM > clearM - finalM) route.add(midM, yM, c.speedKt);
    route.add(-finalM, yM, c.baseKt);
    const int onFinal = route.n;
    route.add(-finalM, 0, c.baseKt);
    if (level) route.add(-interceptM, 0, c.baseKt);
    route.add(app.flareM, 0, speed(s, s.type->vrefKt));
    h.onGlide = onFinal;
    if (!finishRoute(s, route, h, out)) return false;
    const double quarterM = 0.25 * kPi * radiusAt(s, c.baseKt, h.topFt);
    out.baseM = std::max(0.0, out.path.pointDistM(onFinal - 1) - quarterM);
    out.finalM = out.path.pointDistM(onFinal) + quarterM;
    return true;
}

// Where `from` is in the runway's frame, and its track off the landing direction.
struct Here {
    RunwayPos at;
    double offRad;
};
Here hereOf(const FlowSite& s, const TrafficPose& from) {
    return {s.runways->position(s.runway, from.latDeg, from.lonDeg),
            wrapPi(from.trackTrueRad - courseRad(s))};
}

// Departure and break-off: aheadM from the start on headingRad (off the landing direction), a turn
// by turnRad and on for onM (where it reaches endKt), climbing to topFt.
bool leavingPath(const FlowSite& s, const Corner& start, double startFt, double headingRad,
                 double aheadM, double turnRad, double climbKt, double endKt, double onM,
                 double topFt, AirPath& out, bool anyGround = false) {
    const double radiusM = radiusAt(s, endKt, topFt);
    Route route;
    route.add(start.xM, start.yM, start.iasKt);
    double x = start.xM + aheadM * std::cos(headingRad);
    double y = start.yM + aheadM * std::sin(headingRad);
    route.add(x, y, climbKt);
    if (std::fabs(turnRad) > kPi / 2 + 0.01) {  // more than a right angle: two corners
        x += 2.1 * radiusM * std::cos(headingRad + 0.5 * turnRad);
        y += 2.1 * radiusM * std::sin(headingRad + 0.5 * turnRad);
        route.add(x, y, climbKt);
    }
    route.add(x + onM * std::cos(headingRad + turnRad), y + onM * std::sin(headingRad + turnRad),
              endKt);
    return finishRoute(s, route, {startFt, topFt, -1, true, anyGround}, out);
}

}  // namespace

bool finalPath(const FlowSite& s, double lenNm, int side, AirPath& out) {
    const Approach app(s);
    const bool jet = s.type->jet();
    const double levelFt = endOf(s).thrElevFt + (jet ? kLevelJetFt : kLevelFt);
    const double lenM = nmToM(lenNm);
    const double joinM = side ? std::max(lenM - nmToM(kJoinLegNm), nmToM(kJoinMinNm)) : lenM;
    if (side && lenM < joinM + nmToM(1)) return false;

    // Slowing down: fast to 1.3 Vref by the first place, to Vref by the second.
    const double firstM = nmToM(jet ? 6 : 3), secondM = nmToM(jet ? 3 : 1);
    const double vref = speed(s, s.type->vrefKt);
    double capKt = glideCapKt(s, levelFt, courseRad(s));
    if (side) capKt = std::min(capKt, glideCapKt(s, levelFt, courseRad(s) - side * kPi / 4));
    const double interceptM = app.beforeM(levelFt);
    const auto speedAt = [&](double beforeM) {
        const double kt = beforeM > firstM + 1
                              ? speed(s, std::max(jet ? kFastJetKt : kFastKt, 1.3 * s.type->vrefKt))
                          : beforeM > secondM + 1 ? speed(s, 1.3 * s.type->vrefKt)
                                                  : vref;
        return beforeM < interceptM + 200 ? std::min(kt, capKt) : kt;
    };

    Route route;
    // At the turn onto the centerline: already slow where the legs after it are too short for that.
    const double joinKt = speedAt(side ? joinM - nmToM(2.5) : joinM);
    if (side)
        route.add(-joinM - (lenM - joinM) * kHalfRoot2, side * (lenM - joinM) * kHalfRoot2,
                  speedAt(lenM));
    route.add(-joinM, 0, joinKt);
    // The glide path's start and the speeds, farthest first, where the corner's arc leaves room.
    double nextM = joinM - (side ? radiusAt(s, joinKt, levelFt) : 200);
    for (const double beforeM : {interceptM, firstM, secondM}) {
        if (beforeM > nextM) continue;
        route.add(-beforeM, 0, speedAt(beforeM));
        nextM = beforeM - 200;
    }
    route.add(app.flareM, 0, vref);
    if (!finishRoute(s, route, {0, levelFt, 0, false}, out)) return false;
    if (side)
        out.baseM = out.finalM =
            out.path.pointDistM(1) + 0.125 * kPi * radiusAt(s, joinKt, levelFt);
    return true;
}

bool patternPath(const FlowSite& s, double liftM, double finalNm, double upwindExtraNm,
                 AirPath& out) {
    const Circuit c(s);
    const double startFt = s.runways->surfaceFt(s.runway, liftM);
    // Ahead until 300 ft under the pattern and past the far end.
    const double climbM = ftToM(std::max(0.0, c.topFt - 300 - startFt)) /
                          gradient(s, s.type->climbFpm, c.speedKt, c.topFt);
    const double turnM =
        std::max({endOf(s).endM, liftM + climbM, liftM + 3 * c.radiusM}) + nmToM(upwindExtraNm);
    Route route;
    route.add(liftM, 0, speed(s, liftKt(s)));
    route.add(turnM, 0, c.speedKt);
    route.add(turnM, c.side * c.widthM, c.speedKt);
    return finishCircuit(s, c, route, {startFt, c.topFt, -1, true}, c.side * c.widthM,
                         std::max(nmToM(finalNm), kFinalRadii * c.radiusM), out);
}

bool entryPath(const FlowSite& s, double lenNm, AirPath& out) {
    const Circuit c(s);
    const double midM = 0.5 * endOf(s).endM, legM = nmToM(lenNm) * kHalfRoot2;
    Route route;
    route.add(midM + legM, c.side * (c.widthM + legM),
              speed(s, std::max(s.type->jet() ? kFastJetKt : kFastKt, 1.3 * s.type->vrefKt)));
    route.add(midM, c.side * c.widthM, c.speedKt);
    return finishCircuit(s, c, route, {c.topFt, c.topFt, -1, false}, c.side * c.widthM, c.finalM,
                         out);
}

bool extendPath(const FlowSite& s, const TrafficPose& from, double finalNm, AirPath& out) {
    const Circuit c(s);
    const Here here = hereOf(s, from);
    if (std::fabs(wrapPi(here.offRad - kPi)) > degToRad(10)) return false;
    Route route;
    route.add(here.at.alongM, here.at.rightM, iasOf(s, from));
    const double finalM = std::max(
        {nmToM(finalNm), kFinalRadii * c.radiusM, kFinalRadii * c.radiusM - here.at.alongM});
    return finishCircuit(s, c, route, {from.altMslFt, from.altMslFt, -1, false}, here.at.rightM,
                         finalM, out);
}

bool goAroundPath(const FlowSite& s, const TrafficPose& from, int side, AirPath& out) {
    const Circuit c(s);
    const Here here = hereOf(s, from);
    if (std::fabs(here.offRad) > degToRad(10)) return false;
    const double topFt = std::max<double>(c.topFt, from.altMslFt);
    const double slope = gradient(s, s.type->climbFpm, c.speedKt, topFt);
    const double upFt = std::max(0.0, endOf(s).thrElevFt + kGoAroundFt - from.altMslFt);
    // Still turning in: a short leg along the track it has, then parallel to the runway.
    const bool turning = std::fabs(here.offRad) > degToRad(2);
    const double leadM = turning ? c.radiusM : 0;
    const double rightM = here.at.rightM + leadM * std::tan(here.offRad);
    const double x1 = here.at.alongM + leadM + std::max(ftToM(upFt) / slope, 2 * c.radiusM);
    const double x2 = x1 + nmToM(kSideStepRunNm), asideM = side * nmToM(kSideStepNm);
    const double climbM = ftToM(std::max(0.0, c.topFt - 300 - from.altMslFt)) / slope;
    const double turnM =
        std::max({endOf(s).endM, here.at.alongM + climbM, x2 + kFinalRadii * c.radiusM});
    // Wide enough for a crosswind leg from the side stepped to.
    const double yM = c.side * std::max(c.widthM, nmToM(kSideStepNm) + kFinalRadii * c.radiusM);
    Route route;
    route.add(here.at.alongM, here.at.rightM, iasOf(s, from));
    if (turning) route.add(here.at.alongM + leadM, rightM, iasOf(s, from));
    route.add(x1, rightM, c.speedKt);
    route.add(x2, asideM, c.speedKt);
    route.add(turnM, asideM, c.speedKt);
    route.add(turnM, yM, c.speedKt);
    return finishCircuit(s, c, route, {from.altMslFt, topFt, -1, true}, yM, c.finalM, out);
}

bool breakOffPath(const FlowSite& s, const TrafficPose& from, int side, AirPath& out) {
    const bool jet = s.type->jet();
    const Here here = hereOf(s, from);
    const double topFt = std::max<double>(from.altMslFt, endOf(s).thrElevFt + (jet ? 4000 : 2000));
    const double iasKt = iasOf(s, from);
    const double onKt = std::max(iasKt, speed(s, jet ? kFastJetKt : kFastKt));
    return leavingPath(s, {here.at.alongM, here.at.rightM, iasKt}, from.altMslFt, here.offRad,
                       std::max(2.1 * radiusAt(s, iasKt, topFt), nmToM(0.3)), side * kPi / 2, iasKt,
                       onKt, nmToM(kAwayNm), topFt, out, side == 0);
}

bool departurePath(const FlowSite& s, double liftM, double turnDeg, double magVarDeg,
                   AirPath& out) {
    const bool jet = s.type->jet();
    const double fieldFt = endOf(s).thrElevFt;
    const double startFt = s.runways->surfaceFt(s.runway, liftM);
    // The cruising level for the direction of flight (VFR: 500 ft more).
    const bool east = wrap360(radToDeg(courseRad(s)) + turnDeg - magVarDeg) < 180;
    double levelFt = jet ? (east ? 11000 : 12000) : (east ? 3500 : 4500);
    while (levelFt < fieldFt + (jet ? 5000 : 2000)) levelFt += 2000;

    const double climbKt = speed(s, std::max<double>(1.3 * s.type->vrefKt, liftKt(s)));
    const double cruiseKt = speed(s, s.type->cruiseKt);
    const double radiusM = radiusAt(s, cruiseKt, levelFt);
    const double slope = gradient(s, s.type->climbFpm, climbKt, fieldFt);
    const double aheadM =
        std::max(ftToM(std::max(0.0, fieldFt + kDepartTurnFt - startFt)) / slope, 3 * radiusM);
    // Room to reach the cruising speed (TrafficPath's ramp).
    const double rampM = 1.2 * (cruiseKt * cruiseKt - climbKt * climbKt) / cruiseKt *
                         ktToMps(tasKtFromIas(cruiseKt, levelFt) + s.wind.kt) /
                         (2 * kMaxSpeedChangeKtps);
    if (!leavingPath(s, {liftM, 0, speed(s, liftKt(s))}, startFt, 0, aheadM, degToRad(turnDeg),
                     climbKt, cruiseKt, std::max(nmToM(5), rampM + 2 * radiusM), levelFt, out))
        return false;
    out.cruiseAltFt = levelFt;
    return true;
}

namespace {

// The ground speed at distM under an IAS limit. The wind is read off the path's own sample there.
double pacedGsKt(const TrafficPath& path, double distM, const TrafficPose& p, double limitKt) {
    const double iasKt = path.iasKtAt(distM);
    if (limitKt <= 0 || iasKt <= limitKt) return p.gsKt;
    const double tasKt = tasKtFromIas(iasKt, p.altMslFt);
    const double limitTasKt = tasKtFromIas(limitKt, p.altMslFt);
    const double offRad = wrapPi(static_cast<double>(p.trackTrueRad) - p.headingTrueRad);
    const double crossKt = tasKt * std::sin(offRad), tailKt = p.gsKt - tasKt * std::cos(offRad);
    return tailKt + std::sqrt(std::max(0.0, limitTasKt * limitTasKt - crossKt * crossKt));
}
// Toward a ground speed at no more than kMaxSpeedChangeKtps.
double towardKt(double fromKt, double toKt, double dtS) {
    const double step = kMaxSpeedChangeKtps * dtS;
    return fromKt + std::clamp(toKt - fromKt, -step, step);
}

// Steps along a path as flyPath does, seconds at a time and with one sample a step.
struct Pacer {
    const TrafficPath& path;
    double limitKt, distM;
    double gsKt = 0, targetKt = 0, wasTargetKt = 0;

    Pacer(const TrafficPath& along, double fromM, double limit, double gsNowKt)
        : path(along), limitKt(limit), distM(fromM) {
        targetKt = wasTargetKt = pacedGsKt(path, distM, path.sample(distM), limitKt);
        gsKt = gsNowKt > 0 ? gsNowKt : targetKt;
    }
    // What the next dtS covers: at the speed half way through, from how the target has been moving.
    double reachM(double dtS) const {
        const double aimKt = targetKt + 0.5 * (targetKt - wasTargetKt);
        return ktToMps(towardKt(gsKt, aimKt, 0.5 * dtS)) * dtS;
    }
    TrafficPose step(double dtS) {
        distM += reachM(dtS);
        const TrafficPose p = path.sample(distM);
        wasTargetKt = targetKt;
        targetKt = pacedGsKt(path, distM, p, limitKt);
        gsKt = towardKt(gsKt, targetKt, dtS);
        return p;
    }
};

}  // namespace

TrafficPose flyPath(const FlowSite& s, const TrafficPath& path, double& distM,
                    const TrafficPose& last, double limitKt) {
    distM = std::min(distM + ktToMps(last.gsKt) * kTrafficTickS, path.lengthM());
    TrafficPose p = path.sample(distM);
    const double gsKt = towardKt(last.gsKt, pacedGsKt(path, distM, p, limitKt), kTrafficTickS);
    p.vsFpm = static_cast<float>(p.vsFpm * gsKt / p.gsKt);  // so that it stays on the path
    p.gsKt = static_cast<float>(gsKt);
    // The nose comes round from where a motion on the runway left it.
    const double step = kPitchRate * kTrafficTickS;
    p.pitchRad = static_cast<float>(last.pitchRad +
                                    std::clamp<double>(p.pitchRad - last.pitchRad, -step, step));
    p.gearDown = !s.type->retractableGear || p.altMslFt - endOf(s).thrElevFt < 1000;
    return p;
}

double secondsToGo(const TrafficPath& path, double distM, double toM, double limitKt, double gsKt) {
    constexpr double kStep = FlightTrack::kStepS;
    toM = std::min(toM, path.lengthM());
    if (path.empty() || distM >= toM) return 0;
    Pacer pace(path, distM, limitKt, gsKt);
    double tS = 0;
    while (pace.distM + pace.reachM(kStep) < toM && tS < 7200) {
        pace.step(kStep);
        tS += kStep;
    }
    return tS + kStep * (toM - pace.distM) / pace.reachM(kStep);
}

// ---- on the runway ------------------------------------------------------------------------------

// The place leftM into the piece that begins where the one before sM ends.
SurfaceMove::At SurfaceMove::along(double sM) const {
    double leftM = sM;
    int i = 0;
    while (i + 1 < pieceCount && leftM > pieces[static_cast<std::size_t>(i)].lenM)
        leftM -= pieces[static_cast<std::size_t>(i++)].lenM;
    const Piece& p = pieces[static_cast<std::size_t>(i)];
    if (p.turn == 0)
        return {p.xM + leftM * std::cos(p.angleRad), p.yM + leftM * std::sin(p.angleRad),
                p.angleRad, sM, 0};
    const double angle = p.angleRad + p.turn * leftM / radiusM;
    return {p.xM + p.turn * radiusM * (std::sin(angle) - std::sin(p.angleRad)),
            p.yM - p.turn * radiusM * (std::cos(angle) - std::cos(p.angleRad)), angle, sM, 0};
}

SurfaceMove::At SurfaceMove::at(double tS) const {
    const double t = std::clamp(tS, 0.0, durationS);
    int k = 0;
    while (k + 1 < phaseCount && phases[static_cast<std::size_t>(k + 1)].tS <= t) ++k;
    const Phase& f = phases[static_cast<std::size_t>(k)];
    const double dt = t - f.tS;
    At a = along(std::min(f.sM + f.vMps * dt + 0.5 * f.aMps2 * dt * dt, lengthM));
    a.vMps = std::max(0.0, f.vMps + f.aMps2 * dt);
    return a;
}

void SurfaceMove::piece(double len, double angleRad, int turn) {
    Piece& p = pieces[static_cast<std::size_t>(pieceCount)];
    if (pieceCount > 0) {
        const At end = along(lengthM);
        p.xM = end.xM;
        p.yM = end.yM;
    }
    p.angleRad = angleRad;
    p.lenM = std::max(0.0, len);
    p.turn = turn;
    lengthM += p.lenM;
    ++pieceCount;
}

void SurfaceMove::phase(double durS, double aMps2) {
    if (durS <= 1e-9) return;
    phases[static_cast<std::size_t>(phaseCount++)] = {durationS, endM, endMps, aMps2};
    durationS += durS;
    endM += endMps * durS + 0.5 * aMps2 * durS * durS;
    endMps += aMps2 * durS;
}

TrafficPose SurfaceMove::pose(const FlowSite& s, double tS) const {
    const At a = at(tS);
    const double t = std::clamp(tS, 0.0, durationS);
    const LatLon where = s.runways->at(s.runway, a.xM, a.yM);
    TrafficPose p;
    p.latDeg = where.latDeg;
    p.lonDeg = where.lonDeg;
    p.altMslFt = mToFt(s.terrain->elevationM(where.latDeg, where.lonDeg));
    p.onGround = p.gearDown = true;
    double crab = 0, pitch = 0;
    if (flareM > 0 && a.sM < flareM) {  // from the glide slope to 0.4 degrees
        const double c = (kGlide - kTouchSlope) / (2 * flareM), f = a.sM / flareM;
        p.altMslFt += mToFt(std::max(0.0, flareHeightM - kGlide * a.sM + c * a.sM * a.sM));
        p.vsFpm = static_cast<float>(mpsToFpm((2 * c * a.sM - kGlide) * a.vMps));
        p.onGround = false;
        crab = crabRad * (1 - f);
        pitch = pitchRad + (kTouchPitchRad - pitchRad) * f;
    } else if (flareM > 0) {
        pitch = std::max(0.0, kTouchPitchRad - kPitchRate * (t - touchdownS));
    } else if (rotateS >= 0) {
        pitch = std::clamp(kPitchRate * (t - rotateS), 0.0, kRotatedRad);
        const double from = std::max(0.0, durationS - kCrabS);
        crab = crabRad * std::clamp((t - from) / (durationS - from), 0.0, 1.0);
    }
    const double trackRad = courseRad(s) + a.angleRad;
    p.trackTrueRad = compassRad(trackRad);
    p.headingTrueRad = compassRad(trackRad + crab);
    p.pitchRad = static_cast<float>(pitch);
    p.gsKt = static_cast<float>(mpsToKt(a.vMps));
    return p;
}

namespace {

SurfaceMove moveFrom(const FlowSite& s, double xM, double yM, double speedMps) {
    SurfaceMove m;
    m.radiusM = std::max(15.0, 0.5 * s.type->wingspanM);
    m.pieces[0].xM = xM;
    m.pieces[0].yM = yM;
    m.endMps = speedMps;
    return m;
}

// Over the pieces at 15 kt straight and 8 kt in turns, 1 m/s2. Pieces meet at 8 kt: one of any two
// is a turn, or has no length.
void taxi(SurfaceMove& m, double toMps) {
    for (int i = 0; i < m.pieceCount; ++i) {
        const SurfaceMove::Piece& p = m.pieces[static_cast<std::size_t>(i)];
        const double limit = p.turn == 0 ? kTaxiMps : kTurnMps;
        const double a = m.endMps, b = i + 1 < m.pieceCount ? kTurnMps : toMps;
        const double top = std::max(
            {a, b, std::min(limit, std::sqrt(0.5 * (a * a + b * b) + kTaxiMps2 * p.lenM))});
        const double rampsM = (2 * top * top - a * a - b * b) / (2 * kTaxiMps2);
        m.phase((top - a) / kTaxiMps2, kTaxiMps2);
        m.phase(std::max(0.0, p.lenM - rampsM) / std::max(top, 0.1), 0);
        m.phase((top - b) / kTaxiMps2, -kTaxiMps2);
    }
}

}  // namespace

int apronSide(const FieldRunways& runways, int runway) {
    const Airport& a = *runways.airport();
    double sumM = a.aprons.empty() ? runways.position(runway, a.latDeg, a.lonDeg).rightM : 0;
    for (const Apron& apron : a.aprons)
        for (const LatLon& p : apron.points)
            sumM += runways.position(runway, p.latDeg, p.lonDeg).rightM;
    return sumM < -1 ? -1 : 1;  // on the centerline: right
}

double stopOffsetM(const FieldRunways& runways, int runway) {
    return runways[runway].halfWidthM + kStopBesideM;
}

bool landingMove(const FlowSite& s, const TrafficPose& atFlare, SurfaceMove& out) {
    const RunwayEnd& r = endOf(s);
    const double fromM = s.runways->position(s.runway, atFlare.latDeg, atFlare.lonDeg).alongM;
    const double groundFt = mToFt(s.terrain->elevationM(atFlare.latDeg, atFlare.lonDeg));
    out = moveFrom(s, fromM, 0, std::max(ktToMps(atFlare.gsKt), kTurnMps + 1));
    out.flareHeightM = std::max(0.5, ftToM(atFlare.altMslFt - groundFt));
    out.flareM = 2 * out.flareHeightM / (kGlide + kTouchSlope);
    out.crabRad = wrapPi(atFlare.headingTrueRad - courseRad(s));
    out.pitchRad = atFlare.pitchRad;
    if (fromM + out.flareM > std::min(r.endM / 3, ftToM(kTouchdownMaxFt))) return false;

    out.touchdownS = out.flareM / out.endMps;
    out.brakeS = out.touchdownS + kRollS;
    out.phase(out.brakeS, 0);
    // Room left before the turn off has to begin.
    const double roomM = r.endM - out.radiusM - 5 - (fromM + out.endM);
    const double energy = 0.5 * (out.endMps * out.endMps - kTurnMps * kTurnMps);
    const double brake = std::max(kBrakeMps2, energy / std::max(roomM, 1.0));
    if (brake > kMaxBrakeMps2) return false;
    out.phase((out.endMps - kTurnMps) / brake, -brake);
    out.piece(out.endM, 0, 0);
    return true;
}

bool takeoffMove(const FlowSite& s, double fromM, double speedMps, SurfaceMove& out) {
    const RunwayEnd& r = endOf(s);
    const double course = courseRad(s);
    const double liftMps = ktToMps(gsKtAt(s, liftKt(s), r.thrElevFt, course));
    double aMps2 = std::max(s.type->jet() ? kRollJetMps2 : kRollLightMps2,
                            liftMps * liftMps / (2 * kLiftFrac * std::max(1.0, r.endM - fromM)));
    if (aMps2 > kMaxRollMps2) return false;
    double durS = (liftMps - speedMps) / aMps2;
    if (durS < kMinRollS) {  // a touch and go, already fast enough
        durS = kMinRollS;
        aMps2 = (liftMps - speedMps) / durS;
    }
    out = moveFrom(s, fromM, 0, speedMps);
    out.phase(durS, aMps2);
    if (fromM + out.endM > kAirborneByFrac * r.endM) return false;
    out.piece(out.endM, 0, 0);
    const double vrMps = ktToMps(gsKtAt(s, s.type->vrKt, r.thrElevFt, course));
    out.rotateS = aMps2 > 0 ? std::clamp((vrMps - speedMps) / aMps2, 0.0, durS) : 0;
    const double tasKt = tasKtFromIas(liftKt(s), r.thrElevFt);
    out.crabRad = -std::asin(std::clamp(windAlong(s.wind, course).crossKt / tasKt, -1.0, 1.0));
    return true;
}

SurfaceMove brakeMove(const FlowSite& s, double fromM, double speedMps) {
    SurfaceMove m = moveFrom(s, fromM, 0, speedMps);
    m.phase(std::max(0.0, speedMps - kTurnMps) / kBrakeMps2, -kBrakeMps2);
    if (m.phaseCount == 0) m.phase(0.1, 0);
    m.piece(m.endM, 0, 0);
    return m;
}

SurfaceMove vacateMove(const FlowSite& s, double fromM, double rollOnM, int side) {
    SurfaceMove m = moveFrom(s, fromM, 0, kTurnMps);
    m.piece(rollOnM, 0, 0);
    m.piece(m.radiusM * kPi / 2, 0, side);
    m.piece(stopOffsetM(*s.runways, s.runway) - m.radiusM, side * kPi / 2, 0);
    taxi(m, 0);
    return m;
}

SurfaceMove lineUpMove(const FlowSite& s, double fromM, int side) {
    const double wM = stopOffsetM(*s.runways, s.runway), toward = -side * kPi / 2;
    SurfaceMove m = moveFrom(s, fromM, side * wM, 0);
    m.piece(wM - m.radiusM, toward, 0);
    m.piece(m.radiusM * kPi / 2, toward, side);
    taxi(m, kTurnMps);
    return m;
}

SurfaceMove taxiBackMove(const FlowSite& s, double fromM, int side, double holdM) {
    SurfaceMove m = moveFrom(s, fromM, side * stopOffsetM(*s.runways, s.runway), 0);
    m.piece(m.radiusM * kPi / 2, side * kPi / 2, side);
    m.piece(fromM - holdM - 2 * m.radiusM, side * kPi, 0);
    m.piece(m.radiusM * kPi / 2, side * kPi, side);
    taxi(m, 0);
    return m;
}

ExitPlan chooseExit(const FlowSite& s, double fromM, const Spot* spots, int count, int preferSide) {
    const FieldRunways& runways = *s.runways;
    const double radiusM = std::max(15.0, 0.5 * s.type->wingspanM);
    const double wM = stopOffsetM(runways, s.runway);
    const int preferred = preferSide ? preferSide : apronSide(runways, s.runway);
    const auto free = [&](int side, double xM) {
        // The last 60 m of the way off: not on or beside another runway.
        for (double outM = wM - kStopBesideM; outM <= wM; outM += 10) {
            const LatLon p = runways.at(s.runway, xM, side * outM);
            for (int i = 0; i < runways.count(); ++i) {
                if (i == s.runway || i == endOf(s).opposite) continue;
                const RunwayPos on = runways.position(i, p.latDeg, p.lonDeg);
                const RunwayEnd& r = runways[i];
                if (on.alongM > r.startM - kStopBesideM && on.alongM < r.endM + kStopBesideM &&
                    std::fabs(on.rightM) < r.halfWidthM + kStopBesideM)
                    return false;
            }
        }
        const LatLon stop = runways.at(s.runway, xM, side * wM);
        for (int i = 0; i < count; ++i)
            if (greatCircleDistM(stop.latDeg, stop.lonDeg, spots[i].at.latDeg, spots[i].at.lonDeg) <
                spots[i].clearM)
                return false;
        return true;
    };
    // A side asked for is worth rolling on for; the apron side only where both are free.
    for (int pass = preferSide ? 0 : 1; pass < 2; ++pass)
        for (double onM = 0; fromM + onM + radiusM <= endOf(s).endM; onM += kRollOnM)
            for (const int side : {preferred, -preferred})
                if ((pass == 1 || side == preferred) && free(side, fromM + onM + radiusM))
                    return {side, onM};
    return {preferred, 0, false};
}

// ---- future positions ---------------------------------------------------------------------------

namespace {

void addFix(FlightTrack& track, const TrafficPose& p, bool airborne) {
    track.fixes[static_cast<std::size_t>(track.count++)] = {
        static_cast<float>(p.latDeg), static_cast<float>(p.lonDeg), static_cast<float>(p.altMslFt),
        airborne};
}

}  // namespace

void FlightTrack::followPath(const TrafficPath& path, double distM, double atS, double nowS,
                             double limitKt, double gsKt) {
    first = static_cast<long>(std::floor(nowS / kStepS));
    count = 0;
    if (path.empty()) return;
    Pacer pace(path, distM, limitKt, gsKt);
    const double nowMps = ktToMps(pace.gsKt);
    double tS = atS;
    while (count < kFixes) {
        const double fixS = static_cast<double>(first + count) * kStepS;
        if (fixS <= atS) {
            addFix(*this, path.sample(std::max(0.0, distM - nowMps * (atS - fixS))), distM > 0);
            continue;
        }
        addFix(*this, pace.step(fixS - tS), true);
        tS = fixS;
        if (pace.distM >= path.lengthM()) break;
    }
}

void FlightTrack::straight(const TrafficPose& pose, double nowS, double durationS) {
    first = static_cast<long>(std::floor(nowS / kStepS));
    count = 0;
    while (count < kFixes) {
        const double dtS = static_cast<double>(first + count) * kStepS - nowS;
        TrafficPose p = pose;
        destinationPoint(pose.latDeg, pose.lonDeg, pose.trackTrueRad, ktToMps(pose.gsKt) * dtS,
                         p.latDeg, p.lonDeg);
        p.altMslFt += pose.vsFpm / 60.0 * dtS;
        addFix(*this, p, !pose.onGround);
        if (dtS >= durationS) break;
    }
}

bool tracksClear(const FlightTrack& a, const FlightTrack& b, double fromS, double sepNm,
                 double sepFt) {
    constexpr double kStep = FlightTrack::kStepS;
    const long from = std::max({a.first, b.first, static_cast<long>(std::floor(fromS / kStep))});
    const long to = std::min(a.first + a.count, b.first + b.count) - 1;
    if (from >= to) return true;
    const double mPerDegLon =
        kMPerDeg * std::cos(degToRad(a.fixes[static_cast<std::size_t>(from - a.first)].latDeg));
    for (long k = from; k < to; ++k) {
        const FlightTrack::Fix* p = &a.fixes[static_cast<std::size_t>(k - a.first)];
        const FlightTrack::Fix* q = &b.fixes[static_cast<std::size_t>(k - b.first)];
        if (!(p[0].airborne || p[1].airborne) || !(q[0].airborne || q[1].airborne)) continue;
        const double z0 = static_cast<double>(q[0].altFt) - p[0].altFt;
        const double z1 = static_cast<double>(q[1].altFt) - p[1].altFt;
        if ((z0 >= sepFt && z1 >= sepFt) || (z0 <= -sepFt && z1 <= -sepFt)) continue;
        // b seen from a, in units of the interval between the two fixes.
        RelativeMotion m;
        m.eastM = wrap180(static_cast<double>(q[0].lonDeg) - p[0].lonDeg) * mPerDegLon;
        m.northM = (static_cast<double>(q[0].latDeg) - p[0].latDeg) * kMPerDeg;
        m.upFt = z0;
        m.eastMps = wrap180(static_cast<double>(q[1].lonDeg) - p[1].lonDeg) * mPerDegLon - m.eastM;
        m.northMps = (static_cast<double>(q[1].latDeg) - p[1].latDeg) * kMPerDeg - m.northM;
        m.upFps = z1 - z0;
        // Too far apart along either axis to meet within the interval.
        const double sepM = nmToM(sepNm);
        if (std::fabs(m.eastM) - std::fabs(m.eastMps) >= sepM ||
            std::fabs(m.northM) - std::fabs(m.northMps) >= sepM)
            continue;
        const double u = std::clamp(fromS / kStep - static_cast<double>(k), 0.0, 1.0);
        m.eastM += m.eastMps * u;
        m.northM += m.northMps * u;
        m.upFt += m.upFps * u;
        if (predict(m, sepNm, sepFt, 1.0 - u).conflict) return false;
    }
    return true;
}

}  // namespace fsim::traffic

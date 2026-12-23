#include "traffic/TrafficPath.h"

#include <algorithm>
#include <cmath>

#include "core/Units.h"
#include "nav/FlyBy.h"

namespace fsim::traffic {
namespace {

constexpr double kMPerDeg = kEarthRadiusM * kRadPerDeg;
constexpr double kMaxLatDeg = 85.0;  // beyond, the flat frame is no good
constexpr double kMinLegM = 1.0;
constexpr double kNoArcDeg = 1.0;  // a smaller track change needs no arc
// Under the 25 degree limit: the height, and with it the true airspeed, changes along an arc.
constexpr double kDesignBankDeg = 22.0;
constexpr double kMaxCrossFrac = 0.9;  // of the true airspeed
constexpr double kMinGsKt = 20.0;
constexpr double kWindowS = 2.0;  // bank and pitch: this far ahead and behind
constexpr double kMinWindowM = 1.0;
constexpr double kPitchAtVrefDeg = 4.0;    // (start)
constexpr double kPitchAtCruiseDeg = 1.0;  // (start)

// Courses are clockwise from north. The frame's differ from true ones by well under a degree, which
// is good enough to size a path; sample() flies the true track.
struct WindTriangle {
    double tailKt = 0, crossKt = 0;  // cross: the wind's velocity toward the right of the course
    double gsKt(double tasKt) const {
        return tailKt + std::sqrt(std::max(0.0, tasKt * tasKt - crossKt * crossKt));
    }
};
WindTriangle windOn(double windEastKt, double windNorthKt, double sinCourse, double cosCourse) {
    return {windEastKt * sinCourse + windNorthKt * cosCourse,
            windEastKt * cosCourse - windNorthKt * sinCourse};
}

// Largest ground speed over the courses from courseRad through sweepRad (under 180 degrees).
double maxGsOnSweepKt(double windEastKt, double windNorthKt, double courseRad, double sweepRad,
                      double tasKt) {
    const double windKt = std::hypot(windEastKt, windNorthKt);
    const double toRad = std::atan2(windEastKt, windNorthKt);
    const double offRad = wrapPi(toRad - courseRad);
    if (sweepRad >= 0 ? offRad >= 0 && offRad <= sweepRad : offRad <= 0 && offRad >= sweepRad)
        return tasKt + windKt;
    auto gs = [&](double c) {
        return windOn(windEastKt, windNorthKt, std::sin(c), std::cos(c)).gsKt(tasKt);
    };
    return std::max(gs(courseRad), gs(courseRad + sweepRad));
}

}  // namespace

void TrafficPath::clear() {
    pointCount_ = 0;
    segmentCount_ = 0;
    lengthM_ = 0;
}

bool TrafficPath::build(const TrafficPathPoint* points, int count, const TrafficType& type,
                        const TrafficWind& wind) {
    clear();
    if (count < 2 || count > kMaxPathPoints) return false;
    double latMin = points[0].latDeg, latMax = points[0].latDeg;
    for (int i = 0; i < count; ++i) {
        const TrafficPathPoint& p = points[i];
        if (!(std::fabs(p.latDeg) <= kMaxLatDeg)) return false;
        if (!(p.iasKt >= type.minKt && p.iasKt <= type.maxKt)) return false;
        latMin = std::min(latMin, p.latDeg);
        latMax = std::max(latMax, p.latDeg);
    }
    lat0Deg_ = 0.5 * (latMin + latMax);
    lon0Deg_ = points[0].lonDeg;
    invCosLat0_ = 1.0 / std::cos(degToRad(lat0Deg_));
    windEastKt_ = -wind.kt * std::sin(degToRad(wind.fromTrueDeg));
    windNorthKt_ = -wind.kt * std::cos(degToRad(wind.fromTrueDeg));
    climbFpm_ = type.climbFpm;
    descentFpm_ = type.descentFpm;
    vrefKt_ = type.vrefKt;
    cruiseKt_ = type.cruiseKt;

    pointCount_ = count;  // the helpers below read it
    if (layOut(points, count) && fitProfile(points, count, type)) return true;
    clear();
    return false;
}

// The straights and arcs. Local flat frame (east / north metres), linear in latitude and longitude,
// so a straight leg is the same line in every frame.
bool TrafficPath::layOut(const TrafficPathPoint* points, int count) {
    const double mPerDegLon = kMPerDeg / invCosLat0_;
    std::array<double, kMaxPathPoints> east{}, north{};
    std::array<double, kMaxPathPoints - 1> len{}, course{};
    for (int i = 0; i < count; ++i) {
        east[i] = wrap180(points[i].lonDeg - lon0Deg_) * mPerDegLon;
        north[i] = (points[i].latDeg - lat0Deg_) * kMPerDeg;
    }
    for (int i = 0; i + 1 < count; ++i) {
        const double de = east[i + 1] - east[i], dn = north[i + 1] - north[i];
        len[i] = std::hypot(de, dn);
        if (!(len[i] >= kMinLegM)) return false;
        course[i] = std::atan2(de, dn);
    }

    // The arcs of nav/FlyBy.h, but built in this frame: flyByTurn works in a frame around the fix,
    // whose metres differ from ours by up to about 1 %, which would leave steps of several metres
    // where the arc meets the legs.
    std::array<double, kMaxPathPoints> turn{}, radius{}, tangent{};
    for (int i = 1; i + 1 < count; ++i) {
        turn[i] = wrapPi(course[i] - course[i - 1]);
        const double turnDeg = std::fabs(radToDeg(turn[i]));
        if (turnDeg > kMaxFlyByDeg + 1e-6) return false;
        if (turnDeg < kNoArcDeg) continue;
        const double tasKt = tasKtFromIas(points[i].iasKt, points[i].altMslFt);
        const double gsKt =
            maxGsOnSweepKt(windEastKt_, windNorthKt_, course[i - 1], turn[i], tasKt);
        radius[i] = nmToM(flyByRadiusNm(gsKt, kDesignBankDeg));
        tangent[i] = radius[i] * std::tan(0.5 * std::fabs(turn[i]));
        if (tangent[i] > 0.5 * len[i - 1] || tangent[i] > 0.5 * len[i]) return false;
    }

    double atM = 0, courseRad = course[0], bankCourseRad = course[0];
    abeamM_[0] = 0;
    for (int i = 0; i + 1 < count; ++i) {
        const double dirE = std::sin(course[i]), dirN = std::cos(course[i]);
        Segment& line = segments_[segmentCount_++];
        line = {};
        line.startM = atM;
        line.eastM = east[i] + dirE * tangent[i];
        line.northM = north[i] + dirN * tangent[i];
        line.dirEast = dirE;
        line.dirNorth = dirN;
        line.courseRad = courseRad;
        line.bankCourseRad = bankCourseRad;
        atM += len[i] - tangent[i] - tangent[i + 1];

        const int p = i + 1;  // the corner at the end of this leg
        abeamM_[p] = atM;
        if (p + 1 >= count) break;
        if (radius[p] <= 0) {
            courseRad += turn[p];  // a kink: nothing to bank into
            continue;
        }
        const double r = turn[p] > 0 ? radius[p] : -radius[p];
        const double arcM = radius[p] * std::fabs(turn[p]);
        Segment& arc = segments_[segmentCount_++];
        arc = {};
        arc.startM = atM;
        // T1, then the centre to the turn side of it; right of course (s, c) is (c, -s).
        arc.eastM = east[p] - dirE * tangent[p] + r * dirN;
        arc.northM = north[p] - dirN * tangent[p] - r * dirE;
        arc.radiusM = r;
        arc.courseRad = courseRad;
        arc.bankCourseRad = bankCourseRad;
        arc.curvaturePerM = 1.0 / r;
        abeamM_[p] = atM + 0.5 * arcM;
        atM += arcM;
        courseRad += turn[p];
        bankCourseRad += turn[p];
    }
    lengthM_ = atM;
    return lengthM_ <= nmToM(kMaxPathNm);
}

// Heights and speeds of each leg, and the checks that need them.
bool TrafficPath::fitProfile(const TrafficPathPoint* points, int count, const TrafficType& type) {
    int seg = 0;
    for (int i = 0; i + 1 < count; ++i) {
        const TrafficPathPoint& a = points[i];
        const TrafficPathPoint& b = points[i + 1];
        while (segments_[seg].radiusM != 0) ++seg;  // this leg's straight
        const Segment& line = segments_[seg];
        const double startM = line.startM;
        const double endM = seg + 1 < segmentCount_ ? segments_[seg + 1].startM : lengthM_;

        const double iasMin = std::min(a.iasKt, b.iasKt), iasMax = std::max(a.iasKt, b.iasKt);
        const double altMin = std::min(a.altMslFt, b.altMslFt);
        const double altMax = std::max(a.altMslFt, b.altMslFt);
        const double tasMin = tasKtFromIas(iasMin, altMin), tasMax = tasKtFromIas(iasMax, altMax);
        const WindTriangle w = windOn(windEastKt_, windNorthKt_, line.dirEast, line.dirNorth);
        if (std::fabs(w.crossKt) >= kMaxCrossFrac * tasMin || w.gsKt(tasMin) < kMinGsKt)
            return false;

        // The largest ground speed from abeam to abeam: the straight and the half arcs at its
        // ends.
        double gsMaxKt = w.gsKt(tasMax);
        for (const int n : {seg - 1, seg + 1}) {
            if (n < 0 || n >= segmentCount_ || segments_[n].radiusM == 0) continue;
            const double arcM =
                (n + 1 < segmentCount_ ? segments_[n + 1].startM : lengthM_) - segments_[n].startM;
            const double halfRad = 0.5 * arcM / segments_[n].radiusM;  // signed, as the turn
            gsMaxKt = std::max(gsMaxKt, maxGsOnSweepKt(windEastKt_, windNorthKt_, line.courseRad,
                                                       n < seg ? -halfRad : halfRad, tasMax));
        }
        ++seg;

        Leg& leg = legs_[i];
        leg.altAFt = a.altMslFt;
        leg.altBFt = b.altMslFt;
        leg.climbStartM = abeamM_[i];
        leg.climbEndM = abeamM_[i + 1];
        const double roomM = leg.climbEndM - leg.climbStartM;
        const double riseFt = b.altMslFt - a.altMslFt;
        if (riseFt != 0) {
            const double rateFpm = riseFt > 0 ? type.climbFpm : type.descentFpm;
            if (!(rateFpm > 0)) return false;
            const double needM = std::fabs(riseFt) / rateFpm * 60.0 * ktToMps(gsMaxKt);
            if (needM > roomM) return false;
            if (b.heightRule == HeightRule::TypeRate) {
                if (riseFt > 0)
                    leg.climbEndM = leg.climbStartM + needM;
                else
                    leg.climbStartM = leg.climbEndM - needM;
            }
        }

        // ias^2 linear in distance, steep enough for 1.5 kt/s where ground speed per knot of IAS
        // is largest.
        leg.iasAKt = a.iasKt;
        leg.iasBKt = b.iasKt;
        const double tasPerIas = tasKtFromIas(1.0, altMax);
        const double crossPerIas = w.crossKt / iasMax;
        const double gsPerIas =
            w.tailKt / (w.tailKt > 0 ? iasMin : iasMax) +
            std::sqrt(std::max(0.0, tasPerIas * tasPerIas - crossPerIas * crossPerIas));
        const double needM =
            (iasMax * iasMax - iasMin * iasMin) * ktToMps(gsPerIas) / (2.0 * kMaxSpeedChangeKtps);
        if (needM > endM - startM) return false;
        leg.rampStartM = b.iasKt > a.iasKt ? startM : endM - needM;
        leg.rampEndM = leg.rampStartM + needM;
    }

    // The arcs were sized at the point's height; check the bank where they are highest.
    for (int s = 0; s < segmentCount_; ++s) {
        const Segment& arc = segments_[s];
        if (arc.radiusM == 0) continue;
        const double endM = segments_[s + 1].startM;
        const int p = legAt(arc.startM) + 1;  // the arc's point
        const double altFt = std::max({altFtAt(arc.startM), altFtAt(abeamM_[p]), altFtAt(endM)});
        const double sweepRad = (endM - arc.startM) / arc.radiusM;
        const double gsKt = maxGsOnSweepKt(windEastKt_, windNorthKt_, arc.courseRad, sweepRad,
                                           tasKtFromIas(points[p].iasKt, altFt));
        const double v = ktToMps(gsKt);
        if (std::atan(v * v / (kStdGravityMps2 * std::fabs(arc.radiusM))) >
            degToRad(kMaxPathBankDeg))
            return false;
    }
    return true;
}

const TrafficPath::Segment& TrafficPath::segmentAt(double distM) const {
    const auto first = segments_.begin();
    const auto it = std::upper_bound(first + 1, first + segmentCount_, distM,
                                     [](double d, const Segment& s) { return d < s.startM; });
    return *(it - 1);
}

int TrafficPath::legAt(double distM) const {
    const auto first = abeamM_.begin();
    const auto it = std::upper_bound(first + 1, first + pointCount_ - 1, distM);
    return static_cast<int>(it - first) - 1;
}

double TrafficPath::altFtAt(double distM) const {
    const Leg& leg = legs_[legAt(distM)];
    if (distM <= leg.climbStartM) return leg.altAFt;
    if (distM >= leg.climbEndM) return leg.altBFt;
    const double t = (distM - leg.climbStartM) / (leg.climbEndM - leg.climbStartM);
    return leg.altAFt + (leg.altBFt - leg.altAFt) * t;
}

double TrafficPath::iasKtAt(double distM) const {
    if (empty()) return 0;
    const double s = std::clamp(distM, 0.0, lengthM_);
    const Leg& leg = legs_[legAt(s)];
    if (s <= leg.rampStartM) return leg.iasAKt;
    if (s >= leg.rampEndM) return leg.iasBKt;
    const double t = (s - leg.rampStartM) / (leg.rampEndM - leg.rampStartM);
    const double a2 = leg.iasAKt * leg.iasAKt, b2 = leg.iasBKt * leg.iasBKt;
    return std::sqrt(a2 + (b2 - a2) * t);
}

TrafficPose TrafficPath::sample(double distM) const {
    TrafficPose pose;
    if (empty()) return pose;
    const double s = std::clamp(distM, 0.0, lengthM_);

    const Segment& seg = segmentAt(s);
    const double dsM = s - seg.startM;
    double eastM, northM, sinC, cosC;
    if (seg.radiusM == 0) {
        sinC = seg.dirEast;
        cosC = seg.dirNorth;
        eastM = seg.eastM + sinC * dsM;
        northM = seg.northM + cosC * dsM;
    } else {
        const double courseRad = seg.courseRad + seg.curvaturePerM * dsM;
        sinC = std::sin(courseRad);
        cosC = std::cos(courseRad);
        eastM = seg.eastM - seg.radiusM * cosC;
        northM = seg.northM + seg.radiusM * sinC;
    }
    pose.latDeg = lat0Deg_ + northM / kMPerDeg;
    pose.lonDeg = wrap180(lon0Deg_ + eastM * invCosLat0_ / kMPerDeg);
    pose.altMslFt = altFtAt(s);

    // The frame's east metres are true metres at lat0 only.
    const double sinT = sinC * std::cos(degToRad(pose.latDeg)) * invCosLat0_;
    const double norm = std::sqrt(sinT * sinT + cosC * cosC);
    const double trackRad = wrap2Pi(std::atan2(sinT, cosC));
    const double iasKt = iasKtAt(s);
    const double tasKt = tasKtFromIas(iasKt, pose.altMslFt);
    const WindTriangle w = windOn(windEastKt_, windNorthKt_, sinT / norm, cosC / norm);
    const double gsKt = w.gsKt(tasKt);
    const double headingRad =
        wrap2Pi(trackRad - std::asin(std::clamp(w.crossKt / tasKt, -1.0, 1.0)));
    const double gsMps = ktToMps(gsKt);

    // Bank and pitch from the course and height a few seconds around here.
    const double reachM = std::max(kWindowS * gsMps, kMinWindowM);
    const double loM = std::max(0.0, s - reachM), hiM = std::min(lengthM_, s + reachM);
    const double windowM = std::max(hiM - loM, kMinWindowM);
    auto bankCourseRad = [this](double atM) {
        const Segment& g = segmentAt(atM);
        return g.bankCourseRad + g.curvaturePerM * (atM - g.startM);
    };
    const double curvaturePerM = (bankCourseRad(hiM) - bankCourseRad(loM)) / windowM;
    const double slope = ftToM(altFtAt(hiM) - altFtAt(loM)) / windowM;

    const double maxBankRad = degToRad(kMaxPathBankDeg);
    const double rollRad = std::clamp(std::atan(gsMps * gsMps * curvaturePerM / kStdGravityMps2),
                                      -maxBankRad, maxBankRad);
    const double fast01 =
        std::clamp((iasKt - vrefKt_) / std::max(cruiseKt_ - vrefKt_, 1.0), 0.0, 1.0);
    const double attitudeDeg = kPitchAtVrefDeg + (kPitchAtCruiseDeg - kPitchAtVrefDeg) * fast01;

    pose.headingTrueRad = static_cast<float>(headingRad);
    pose.trackTrueRad = static_cast<float>(trackRad);
    pose.gsKt = static_cast<float>(gsKt);
    // The window can reach into a neighbour leg flown slower, which would read as too fast.
    pose.vsFpm = static_cast<float>(std::clamp(mpsToFpm(slope * gsMps), -descentFpm_, climbFpm_));
    pose.rollRad = static_cast<float>(rollRad);
    pose.pitchRad = static_cast<float>(std::atan(slope) + degToRad(attitudeDeg));
    if (pose.headingTrueRad >= static_cast<float>(kTwoPi)) pose.headingTrueRad = 0;
    if (pose.trackTrueRad >= static_cast<float>(kTwoPi)) pose.trackTrueRad = 0;
    return pose;
}

}  // namespace fsim::traffic

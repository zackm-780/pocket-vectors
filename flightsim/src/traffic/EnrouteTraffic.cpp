// Enroute traffic: great circles between real airports that pass the player, at the height for
// their direction.

#include <algorithm>
#include <cmath>

#include "core/SyntheticNavDb.h"
#include "core/Units.h"
#include "traffic/TrafficSystem.h"

namespace fsim::traffic {
namespace {

constexpr double kMPerDeg = kEarthRadiusM * kRadPerDeg;
constexpr double kNmPerDeg = kMPerDeg * kNmPerM;

// Candidate airports (start values).
constexpr double kLightListNm = 100.0, kJetListNm = 600.0;
constexpr double kLightMovedNm = 15.0, kJetMovedNm = 60.0;  // then the list is made again
// Routes.
constexpr double kRouteNm = 10.0;       // passes this near the player
constexpr double kRoughRouteNm = 12.0;  // ... as judged in the flat frame first
// The last word on kRouteNm, on the great circle the aircraft will fly; the rest is rounding.
constexpr double kMaxAbeamNm = kRouteNm + 0.05;
constexpr double kFarEndNm = 15.0;  // the farther airport is at least this far off the abeam
constexpr double kMinLightRouteNm = 25.0, kMinJetRouteNm = 150.0;
constexpr int kRouteTries = 6;
constexpr double kInventedEndNm = 200.0;  // how far beyond the player an open line starts
constexpr double kResetMaxNm = 14.0;      // filling after a jump, under the removal ring
constexpr double kRingSlackM = 5.0;       // inside the rings, whatever the rounding
constexpr int kResetAttempts = 40;        // for each aircraft
// Heights.
constexpr double kEnrouteBandFt = 6000;                        // around the player's
constexpr double kLightCeilingFt = 9500, kJetFloorFt = 11000;  // the highest and lowest levels
constexpr double kLightTopFt = 10000, kJetTopFt = 41000;
constexpr double kAboveCruiseFt = 4000;
constexpr double kTerrainClearFt = 2000;
constexpr double kPlayerClearFt = 1000;
constexpr double kCreateLookNm = 35.0, kCreateStepNm = 1.0;  // all below a new one
constexpr double kClimbStepFt = 2000;
// The look ahead of a flying one: fine near it, coarser further on, as far as one path goes.
constexpr double kClearBeforeNm = 5.0;  // over terrain by kTerrainClearFt this far before it
constexpr double kNearStepNm = 0.5, kFarStepNm = 1.0;
constexpr double kLookPeriodS = 1.0;  // followRoute's
constexpr double kAheadNm = 55.0;     // as far as one path goes (it may hold 60)
// The path.
constexpr double kStationNm = 15.0;  // a point this often along the route
constexpr double kFirstPointNm = 1.0;
constexpr double kExtendNm = 22.5;  // less left: the next one
constexpr double kLeadS = 5.0;      // level before a climb, so the pitch builds up
constexpr double kLevelFpm = 50.0;
constexpr double kClimbMargin = 1.1;  // the climb is planned this much under the type's rate
// Guards.
constexpr double kRemovalClearNm = 3.0, kRemovalMemoryS = 120.0;
constexpr double kTrafficClearNm = 3.0, kTrafficClearFt = 1000;
// The player's runway and final.
constexpr double kFinalSearchNm = 12.0;
constexpr double kRunwayMarginM = 30.0;
constexpr double kApproachNm = 10.0;  // the player this near the threshold counts as arriving
constexpr double kApproachDeg = 30.0;
constexpr double kFinalHalfNm = 1.0;
constexpr double kFinalLengthNm = 8.0;
constexpr double kGlideDeg = 3.0;
constexpr double kApproachAboveFt = 2000, kFinalAboveFt = 1000;

bool lightFeasible(const PlayerView& p) {
    return p.altMslFt - kEnrouteBandFt < kLightCeilingFt;
}
bool jetFeasible(const PlayerView& p) {
    return p.altMslFt + kEnrouteBandFt > kJetFloorFt;
}

// Sample i of a look: every kNearStepNm to kClearBeforeNm, then every kFarStepNm to kAheadNm.
constexpr int kNearSamples = static_cast<int>(kClearBeforeNm / kNearStepNm);
constexpr double lookNm(int i) {
    return i <= kNearSamples ? i * kNearStepNm : kClearBeforeNm + (i - kNearSamples) * kFarStepNm;
}

// The next level of the 2,000 ft steps above levelFt that is at or over floorFt.
double levelOver(double levelFt, double floorFt) {
    while (levelFt < floorFt) levelFt += kClimbStepFt;
    return levelFt;
}

// The height a path gains in a mile, as layRoute plans a climb.
double climbFtPerNm(const TrafficType& t, double gsKt) {
    return t.climbFpm * 60.0 / (gsKt * kClimbMargin);
}

// What goes by before a climb shows: the level start of layRoute, the wait for the next look, and a
// far sample's spacing (that much later a peak between two samples is seen).
double climbLeadNm(double gsKt) {
    return kFarStepNm + gsKt * (kLeadS + kLookPeriodS) / 3600.0;
}

// The highest of the floors floorFt[0, count) that cannot wait: it is above levelFt, and from altFt
// a climb begun leadNm later would not be over it kClearBeforeNm before. levelFt when none.
double dueFloorFt(const float* floorFt, int count, double altFt, double levelFt, double ftPerNm,
                  double leadNm) {
    double dueFt = levelFt;
    for (int i = 0; i < count; ++i) {
        const double roomNm = std::max(0.0, lookNm(i) - kClearBeforeNm - leadNm);
        if (floorFt[i] > dueFt && floorFt[i] - altFt > ftPerNm * roomNm) dueFt = floorFt[i];
    }
    return dueFt;
}

bool suits(const TrafficType& t, float longestFt, float longestHardFt) {
    return (t.hardRunwayOnly ? longestHardFt : longestFt) >= t.minRunwayFt;
}

double distM(const LatLon& a, const LatLon& b) {
    return greatCircleDistM(a.latDeg, a.lonDeg, b.latDeg, b.lonDeg);
}

LatLon pointFrom(double latDeg, double lonDeg, double bearingTrueRad, double alongM) {
    LatLon p;
    destinationPoint(latDeg, lonDeg, bearingTrueRad, alongM, p.latDeg, p.lonDeg);
    return p;
}

// The most that the longitudes of two places within radiusM of each other can differ, when neither
// is farther from the equator than polewardDeg. From the haversine, so it never leaves one out.
double lonSpanDeg(double radiusM, double polewardDeg) {
    const double ratio =
        std::sin(0.5 * radiusM / kEarthRadiusM) / std::cos(degToRad(std::min(polewardDeg, 90.0)));
    return ratio < 1 ? radToDeg(2.0 * std::asin(ratio)) + 1e-6 : 180.0;
}

// The distance along a route of the point abeam p.
double alongRouteM(double originLatDeg, double originLonDeg, double bearingTrueRad,
                   const LatLon& p) {
    return alongTrackM(p, {originLatDeg, originLonDeg},
                       pointFrom(originLatDeg, originLonDeg, bearingTrueRad, nmToM(100)));
}

// The first 15 NM station far enough past alongM.
double nextStationM(double alongM) {
    const double stationM = nmToM(kStationNm);
    return std::ceil((alongM + nmToM(kFirstPointNm)) / stationM) * stationM;
}

// Metres from a runway's threshold: along its heading, and to the right of it.
struct RunwayPos {
    double alongM = 0, rightM = 0;
};
RunwayPos fromPoint(const Runway& r, double latDeg, double lonDeg, const LatLon& p) {
    const double n = (p.latDeg - latDeg) * kMPerDeg;
    const double e = wrap180(p.lonDeg - lonDeg) * kMPerDeg * std::cos(degToRad(latDeg));
    const double s = std::sin(degToRad(r.headingTrueDeg)), c = std::cos(degToRad(r.headingTrueDeg));
    return {e * s + n * c, e * c - n * s};
}

// The 3 degree path's height above the threshold.
double glideFt(double beforeThresholdM) {
    return mToFt(std::max(0.0, beforeThresholdM) * std::tan(degToRad(kGlideDeg)));
}

}  // namespace

void TrafficSystem::listAirports() {
    const std::vector<const Airport*> all = nav_->airportsInBox(-90, -180, 90, 180);
    highestThrFt_ = 0;
    for (const Airport* a : all) {
        if (a->runways.empty()) continue;
        Field f{a->latDeg, a->lonDeg, 0, 0, a};
        for (const Runway& r : a->runways) {
            f.longestFt = std::max(f.longestFt, r.lengthFt);
            if (r.hard) f.longestHardFt = std::max(f.longestHardFt, r.lengthFt);
            highestThrFt_ = std::max(highestThrFt_, r.thrElevFt);
        }
        // No traffic flies to a seaplane base, nor to XTST where it is merged into a real pack.
        const bool noTraffic = a->type == AirportType::Seaplane ||
                               (all.size() > 1 && a->ident == SyntheticNavDb::kIdent);
        bool light = false, jet = false;
        for (const TrafficType& t : types_) {
            if (noTraffic || !suits(t, f.longestFt, f.longestHardFt)) continue;
            (t.jet() ? jet : light) = true;
        }
        if (light) lightFields_.push_back(f);
        if (jet && f.longestHardFt > 0) jetFields_.push_back(f);
        if (!light) otherFields_.push_back(f);
    }
    const auto byLatitude = [](const Field& a, const Field& b) {
        if (a.latDeg != b.latDeg) return a.latDeg < b.latDeg;
        return a.airport->ident < b.airport->ident;
    };
    std::sort(lightFields_.begin(), lightFields_.end(), byLatitude);
    std::sort(jetFields_.begin(), jetFields_.end(), byLatitude);
    std::sort(otherFields_.begin(), otherFields_.end(), byLatitude);
}

// A random kMaxCandidates of the airports within radiusNm (reservoir sampling), so that a dense
// region costs no more than the pass over it.
void TrafficSystem::refreshList(CandidateList& list, const std::vector<Field>& fields,
                                double radiusNm, const PlayerView& player) {
    list.made = true;
    list.latDeg = player.latDeg;
    list.lonDeg = player.lonDeg;
    const double latSpanDeg = radiusNm / kNmPerDeg;
    const double nmPerDegLon = kNmPerDeg * std::cos(degToRad(player.latDeg));
    const auto first =
        std::lower_bound(fields.begin(), fields.end(), player.latDeg - latSpanDeg,
                         [](const Field& f, double latDeg) { return f.latDeg < latDeg; });
    int seen = 0;
    for (auto f = first; f != fields.end() && f->latDeg <= player.latDeg + latSpanDeg; ++f) {
        double dLonDeg = f->lonDeg - player.lonDeg;
        if (dLonDeg > 180) dLonDeg -= 360;
        if (dLonDeg < -180) dLonDeg += 360;
        const double eNm = dLonDeg * nmPerDegLon;
        if (std::fabs(eNm) > radiusNm) continue;
        const double nNm = (f->latDeg - player.latDeg) * kNmPerDeg;
        if (eNm * eNm + nNm * nNm > radiusNm * radiusNm) continue;
        const int at = seen < kMaxCandidates ? seen : rng_.index(seen + 1);
        if (at < kMaxCandidates)
            list.items[static_cast<size_t>(at)].field = static_cast<int>(f - fields.begin());
        ++seen;
    }
    list.count = std::min(seen, kMaxCandidates);
    for (int i = 0; i < list.count; ++i) {
        Candidate& c = list.items[static_cast<size_t>(i)];
        const Field& f = fields[static_cast<size_t>(c.field)];
        const double d = greatCircleDistM(player.latDeg, player.lonDeg, f.latDeg, f.lonDeg);
        const double brgRad =
            initialBearingTrueRad(player.latDeg, player.lonDeg, f.latDeg, f.lonDeg);
        c.eastM = static_cast<float>(d * std::sin(brgRad));
        c.northM = static_cast<float>(d * std::cos(brgRad));
    }
}

// At most one, so that no tick does two passes over the airports.
void TrafficSystem::refreshOneList(const PlayerView& player) {
    const auto stale = [&player](const CandidateList& list, double movedNm) {
        return !list.made || greatCircleDistM(player.latDeg, player.lonDeg, list.latDeg,
                                              list.lonDeg) > nmToM(movedNm);
    };
    if (lightFeasible(player) && stale(light_, kLightMovedNm))
        refreshList(light_, lightFields_, kLightListNm, player);
    else if (jetFeasible(player) && stale(jet_, kJetMovedNm))
        refreshList(jet_, jetFields_, kJetListNm, player);
}

void TrafficSystem::fillEnroute(const PlayerView& player, double simTimeS) {
    if (lightFeasible(player)) refreshList(light_, lightFields_, kLightListNm, player);
    if (jetFeasible(player)) refreshList(jet_, jetFields_, kJetListNm, player);
    const int wanted = std::min(enrouteLimit(), poolLimit() - count());
    for (int n = 0; n < wanted; ++n)
        for (int i = 0; i < kResetAttempts; ++i)
            if (createEnroute(player, simTimeS, true)) break;
}

int TrafficSystem::pickType(const PlayerView& player) {
    const auto feasible = [&player](const TrafficType& t) {
        return t.weight > 0 && (t.jet() ? jetFeasible(player) : lightFeasible(player));
    };
    double total = 0;
    for (const TrafficType& t : types_)
        if (feasible(t)) total += t.weight;
    double left = rng_.uniform() * total;
    int last = -1;
    for (int i = 0; i < typeCount(); ++i) {
        if (!feasible(type(i))) continue;
        last = i;
        left -= type(i).weight;
        if (left < 0) break;
    }
    return last;
}

// A route between two of the candidates that passes the player. Where the data has no such pair (a
// small pack, its edge, the sea): a line from or to one airport that runs on past the player.
bool TrafficSystem::pickRoute(const TrafficType& t, const PlayerView& player, Route& out) {
    const CandidateList& list = t.jet() ? jet_ : light_;
    const std::vector<Field>& fields = t.jet() ? jetFields_ : lightFields_;
    if (!list.made) return false;
    std::array<int, kMaxCandidates> fit{};
    int n = 0;
    for (int i = 0; i < list.count; ++i) {
        const Field& f = fields[static_cast<size_t>(list.items[static_cast<size_t>(i)].field)];
        if (suits(t, f.longestFt, f.longestHardFt)) fit[static_cast<size_t>(n++)] = i;
    }
    if (n == 0) return false;
    const auto candidate = [&](int i) -> const Candidate& {
        return list.items[static_cast<size_t>(fit[static_cast<size_t>(i)])];
    };

    const LatLon here{player.latDeg, player.lonDeg};
    const double movedM = greatCircleDistM(list.latDeg, list.lonDeg, here.latDeg, here.lonDeg);
    const double movedRad =
        initialBearingTrueRad(list.latDeg, list.lonDeg, here.latDeg, here.lonDeg);
    const double pe = movedM * std::sin(movedRad), pn = movedM * std::cos(movedRad);
    const double minLenM = nmToM(t.jet() ? kMinJetRouteNm : kMinLightRouteNm);

    for (int tries = 0; tries < kRouteTries; ++tries) {
        const Candidate& a = candidate(rng_.index(n));
        const int start = rng_.index(n);
        const Field& fa = fields[static_cast<size_t>(a.field)];
        for (int k = 0; k < n; ++k) {
            const Candidate& b = candidate((start + k) % n);
            if (b.field == a.field) continue;
            // The flat test first: it throws out nearly all pairs.
            const double dx = b.eastM - a.eastM, dy = b.northM - a.northM;
            const double len2 = dx * dx + dy * dy;
            if (len2 < 0.8 * minLenM * minLenM) continue;
            const double frac = ((pe - a.eastM) * dx + (pn - a.northM) * dy) / len2;
            if (frac <= 0 || frac >= 1) continue;
            const double crossArea = (pe - a.eastM) * dy - (pn - a.northM) * dx;
            if (crossArea * crossArea > nmToM(kRoughRouteNm) * nmToM(kRoughRouteNm) * len2)
                continue;

            const Field& fb = fields[static_cast<size_t>(b.field)];
            const LatLon pa{fa.latDeg, fa.lonDeg}, pb{fb.latDeg, fb.lonDeg};
            const double lenM = distM(pa, pb);
            if (lenM < minLenM) continue;
            if (std::fabs(crossTrackM(here, pa, pb)) > nmToM(kRouteNm)) continue;
            const double abeamM = alongTrackM(here, pa, pb);
            if (abeamM < 0 || abeamM > lenM) continue;
            if (std::max(abeamM, lenM - abeamM) < nmToM(kFarEndNm)) continue;
            out = {pa.latDeg, pa.lonDeg,
                   initialBearingTrueRad(pa.latDeg, pa.lonDeg, pb.latDeg, pb.lonDeg)};
            return true;
        }
    }

    const Field& f = fields[static_cast<size_t>(candidate(rng_.index(n)).field)];
    const double dM = greatCircleDistM(f.latDeg, f.lonDeg, here.latDeg, here.lonDeg);
    double brgRad = 0;
    if (dM <= nmToM(kRouteNm)) {
        brgRad = rng_.uniform(0, kTwoPi);  // every line from here passes near enough
    } else {
        const double missM = rng_.uniform(-nmToM(kRouteNm), nmToM(kRouteNm));
        brgRad = initialBearingTrueRad(f.latDeg, f.lonDeg, here.latDeg, here.lonDeg) +
                 std::asin(missM / dM);
    }
    if (rng_.uniform() < 0.5) {
        out = {f.latDeg, f.lonDeg, wrap2Pi(brgRad)};  // from the airport
    } else {
        const LatLon o = pointFrom(f.latDeg, f.lonDeg, brgRad, dM + nmToM(kInventedEndNm));
        out = {o.latDeg, o.lonDeg, initialBearingTrueRad(o.latDeg, o.lonDeg, f.latDeg, f.lonDeg)};
    }
    return true;
}

double TrafficSystem::groundSpeedKt(const TrafficType& t, double altMslFt,
                                    double trackTrueRad) const {
    const double tasKt = tasKtFromIas(t.cruiseKt, altMslFt);
    const double offRad = degToRad(wind_.fromTrueDeg) - trackTrueRad;
    const double headKt = wind_.kt * std::cos(offRad), crossKt = wind_.kt * std::sin(offRad);
    return std::sqrt(std::max(0.0, tasKt * tasKt - crossKt * crossKt)) - headKt;
}

float TrafficSystem::highestTerrainFt(const Route& route, double fromM, double reachNm,
                                      double stepNm) const {
    float highestM = 0;
    const int steps = static_cast<int>(std::lround(reachNm / stepNm));
    for (int i = 0; i <= steps; ++i) {
        const LatLon p = pointFrom(route.originLatDeg, route.originLonDeg, route.bearingTrueRad,
                                   fromM + nmToM(i * stepNm));
        highestM = std::max(highestM, terrain_->elevationM(p.latDeg, p.lonDeg));
    }
    return static_cast<float>(mToFt(highestM));
}

// The terrain plus kTerrainClearFt under each sample of a look from fromM.
void TrafficSystem::lookAhead(const Route& route, double fromM, Look& out) const {
    static_assert(lookNm(kLookSamples - 1) == kAheadNm);
    for (int i = 0; i < kLookSamples; ++i) {
        const LatLon p = pointFrom(route.originLatDeg, route.originLonDeg, route.bearingTrueRad,
                                   fromM + nmToM(lookNm(i)));
        out[static_cast<size_t>(i)] =
            static_cast<float>(mToFt(terrain_->elevationM(p.latDeg, p.lonDeg)) + kTerrainClearFt);
    }
}

// The next stretch of the route from `from`, level, or climbing to targetAltFt first.
bool TrafficSystem::layRoute(const Route& route, const TrafficType& t, const TrafficPose& from,
                             double targetAltFt, bool climbing, TrafficPath& out) const {
    std::array<TrafficPathPoint, 8> points{};
    const float iasKt = t.cruiseKt;
    points[0] = {from.latDeg, from.lonDeg, from.altMslFt, iasKt};
    int n = 1;

    const double alongM = alongRouteM(route.originLatDeg, route.originLonDeg, route.bearingTrueRad,
                                      {from.latDeg, from.lonDeg});
    const bool climb = targetAltFt > from.altMslFt + 1.0;
    const double gsMps = ktToMps(groundSpeedKt(t, targetAltFt, from.trackTrueRad));
    double stationM = nextStationM(alongM);
    double prevM = alongM, prevAltFt = from.altMslFt;
    if (climb && !climbing && std::fabs(from.vsFpm) < kLevelFpm) {
        // Level for a moment first, on the line to the first station.
        const LatLon p =
            pointFrom(route.originLatDeg, route.originLonDeg, route.bearingTrueRad, stationM);
        const double leadM = gsMps * kLeadS;
        const double frac = std::min(0.5, leadM / (stationM - alongM));
        points[1] = {from.latDeg + (p.latDeg - from.latDeg) * frac,
                     wrap180(from.lonDeg + wrap180(p.lonDeg - from.lonDeg) * frac), from.altMslFt,
                     iasKt};
        n = 2;
        prevM += frac * (stationM - alongM);
    }
    for (; stationM - alongM <= nmToM(kAheadNm) && n < static_cast<int>(points.size());
         stationM += nmToM(kStationNm)) {
        const LatLon p =
            pointFrom(route.originLatDeg, route.originLonDeg, route.bearingTrueRad, stationM);
        TrafficPathPoint& pt = points[static_cast<size_t>(n++)];
        pt = {p.latDeg, p.lonDeg, from.altMslFt, iasKt};
        if (climb) {
            // Straight up to each point, so the climb does not stop on the way; the last part at
            // the type's rate.
            const double reachFt =
                prevAltFt + (stationM - prevM) / (gsMps * kClimbMargin) * t.climbFpm / 60.0;
            if (reachFt < targetAltFt) {
                pt.altMslFt = reachFt;
                pt.heightRule = HeightRule::Straight;
            } else {
                pt.altMslFt = targetAltFt;
            }
        }
        prevM = stationM;
        prevAltFt = pt.altMslFt;
    }
    return out.build(points.data(), n, t, wind_);
}

// Terrain ahead and the end of the path, for an enroute aircraft made here.
//
// Climbing late is what matters, climbing early is what to avoid: a floor is taken on only when a
// climb that waits would not make it. The rest can wait, also below a floor just taken on: climbing
// keeps its margin over the gradient, and level flight uses it up until it is due in turn.
void TrafficSystem::followRoute(int slot) {
    Slot& s = slots_[static_cast<size_t>(slot)];
    const TrafficAircraft& a = pool_[static_cast<size_t>(slot)];
    const double alongM = alongRouteM(s.route.originLatDeg, s.route.originLonDeg,
                                      s.route.bearingTrueRad, {s.onPath.latDeg, s.onPath.lonDeg});
    const TrafficType& t = type(a.typeIndex);
    Look look;
    lookAhead(s.route, alongM, look);
    const double highestFt = *std::max_element(look.begin(), look.end());
    double targetFt = s.cruiseAltFt;
    if (highestFt > s.cruiseAltFt) {
        // One gradient for all, the flattest a climb could have: at the speed up there (a tail wind
        // counts), or the present one if that is faster.
        const double topFt = levelOver(s.cruiseAltFt, highestFt);
        const double gsKt =
            std::max<double>(s.onPath.gsKt, groundSpeedKt(t, topFt, s.onPath.trackTrueRad));
        const double dueFt = dueFloorFt(look.data(), kLookSamples, s.onPath.altMslFt, s.cruiseAltFt,
                                        climbFtPerNm(t, gsKt), climbLeadNm(gsKt));
        targetFt = levelOver(s.cruiseAltFt, dueFt);
    }
    if (targetFt <= s.cruiseAltFt && s.path.lengthM() - s.distM >= nmToM(kExtendNm)) return;
    TrafficPath next;
    const bool climbing = s.onPath.altMslFt < s.cruiseAltFt - 1.0;
    if (!layRoute(s.route, t, s.onPath, targetFt, climbing, next)) return;
    s.path = next;
    s.distM = 0;
    s.cruiseAltFt = targetFt;
}

bool TrafficSystem::joinEnroute(std::uint32_t id, double cruiseAltFt, double simTimeS) {
    const int i = slotOf(id);
    if (i < 0 || !slots_[static_cast<size_t>(i)].driven || enrouteCount() >= enrouteLimit() ||
        inConflict(i))
        return false;
    TrafficAircraft& a = pool_[static_cast<size_t>(i)];
    Slot& s = slots_[static_cast<size_t>(i)];
    const Route route{s.onPath.latDeg, s.onPath.lonDeg, s.onPath.trackTrueRad};
    const double targetFt = std::max(cruiseAltFt, s.onPath.altMslFt);
    TrafficPath path;
    if (!layRoute(route, type(a.typeIndex), s.onPath, targetFt, false, path)) return false;
    s.path = path;
    s.route = route;
    s.distM = 0;
    s.cruiseAltFt = targetFt;
    s.onRoute = true;
    s.driven = false;
    a.airportInactive = false;
    setState(id, TrafficState::Enroute, simTimeS);
    return true;
}

int TrafficSystem::fieldsNear(double latDeg, double lonDeg, double radiusNm, const Airport** out,
                              int maxOut) const {
    const int limit = std::min(maxOut, kMaxNearFields);
    std::array<double, kMaxNearFields> awayM{};
    int n = 0;
    const double latSpanDeg = radiusNm / kNmPerDeg;
    const double spanDeg = lonSpanDeg(nmToM(radiusNm), std::fabs(latDeg) + latSpanDeg);
    // A field may be in both lists.
    for (const std::vector<Field>* fields : {&lightFields_, &jetFields_}) {
        const auto first =
            std::lower_bound(fields->begin(), fields->end(), latDeg - latSpanDeg,
                             [](const Field& f, double atDeg) { return f.latDeg < atDeg; });
        for (auto f = first; f != fields->end() && f->latDeg <= latDeg + latSpanDeg; ++f) {
            const double dLonDeg = std::fabs(f->lonDeg - lonDeg);
            if (dLonDeg > spanDeg && dLonDeg < 360.0 - spanDeg) continue;  // either way round
            const double dM = distM({latDeg, lonDeg}, {f->latDeg, f->lonDeg});
            if (dM > nmToM(radiusNm) || std::find(out, out + n, f->airport) != out + n) continue;
            int at = n;
            while (at > 0 && (dM < awayM[static_cast<size_t>(at - 1)] ||
                              (dM == awayM[static_cast<size_t>(at - 1)] &&
                               f->airport->ident < out[at - 1]->ident)))
                --at;
            if (at >= limit) continue;
            n = std::min(n + 1, limit);
            for (int i = n - 1; i > at; --i) {
                out[i] = out[i - 1];
                awayM[static_cast<size_t>(i)] = awayM[static_cast<size_t>(i - 1)];
            }
            out[at] = f->airport;
            awayM[static_cast<size_t>(at)] = dM;
        }
    }
    return n;
}

// The runway the player stands on (both directions), or the ones they are about to land on.
TrafficSystem::Finals TrafficSystem::playerFinals(const PlayerView& player) const {
    Finals out;
    addFinals(lightFields_, player, out);
    addFinals(otherFields_, player, out);
    return out;
}

void TrafficSystem::addFinals(const std::vector<Field>& fields, const PlayerView& player,
                              Finals& out) const {
    const LatLon here{player.latDeg, player.lonDeg};
    const double latSpanDeg = kFinalSearchNm / kNmPerDeg;
    // The band of latitude goes all round the world: longitude first, it is much cheaper.
    const double spanDeg = lonSpanDeg(nmToM(kFinalSearchNm), std::fabs(player.latDeg) + latSpanDeg);
    const auto first =
        std::lower_bound(fields.begin(), fields.end(), player.latDeg - latSpanDeg,
                         [](const Field& f, double latDeg) { return f.latDeg < latDeg; });
    for (auto f = first; f != fields.end() && f->latDeg <= player.latDeg + latSpanDeg; ++f) {
        const double dLonDeg = std::fabs(f->lonDeg - player.lonDeg);
        if (dLonDeg > spanDeg && dLonDeg < 360.0 - spanDeg) continue;  // either way round
        if (distM(here, {f->latDeg, f->lonDeg}) > nmToM(kFinalSearchNm)) continue;
        for (const Runway& r : f->airport->runways) {
            bool uses = false;
            if (player.onGround) {
                const RunwayPos p = fromPoint(r, r.startLatDeg, r.startLonDeg, here);
                const RunwayPos end =
                    fromPoint(r, r.startLatDeg, r.startLonDeg, {r.endLatDeg, r.endLonDeg});
                uses = p.alongM >= -kRunwayMarginM && p.alongM <= end.alongM + kRunwayMarginM &&
                       std::fabs(p.rightM) <= 0.5 * ftToM(r.widthFt) + kRunwayMarginM;
            } else {
                const RunwayPos p = fromPoint(r, r.thrLatDeg, r.thrLonDeg, here);
                const RunwayPos end =
                    fromPoint(r, r.thrLatDeg, r.thrLonDeg, {r.endLatDeg, r.endLonDeg});
                const double offRad = wrapPi(player.trackTrueRad - degToRad(r.headingTrueDeg));
                uses = std::fabs(offRad) <= degToRad(kApproachDeg) &&
                       p.alongM >= -nmToM(kApproachNm) && p.alongM <= end.alongM &&
                       std::fabs(p.rightM) <= nmToM(kFinalHalfNm) &&
                       player.altMslFt <= r.thrElevFt + glideFt(-p.alongM) + kApproachAboveFt;
            }
            if (uses && out.count < kMaxFinals) out.runways[static_cast<size_t>(out.count++)] = &r;
        }
    }
}

// Near other traffic, or near where an aircraft has just left (it would seem to come back).
bool TrafficSystem::crowded(double latDeg, double lonDeg, double altMslFt, double simTimeS) const {
    const LatLon here{latDeg, lonDeg};
    for (int i = 0; i < std::min(removalCount_, kRemovedRing); ++i) {
        const Removal& r = removals_[static_cast<size_t>(i)];
        if (simTimeS - r.simTimeS <= kRemovalMemoryS &&
            distM(here, {r.latDeg, r.lonDeg}) < nmToM(kRemovalClearNm))
            return true;
    }
    for (const TrafficAircraft& a : pool_) {
        if (a.active() && std::fabs(a.cur.altMslFt - altMslFt) < kTrafficClearFt &&
            distM(here, {a.cur.latDeg, a.cur.lonDeg}) < nmToM(kTrafficClearNm))
            return true;
    }
    return false;
}

// One attempt at one new aircraft. `jump`: filling after reset(), when nothing has been seen yet.
bool TrafficSystem::createEnroute(const PlayerView& player, double simTimeS, bool jump) {
    if (count() >= poolLimit()) return false;
    const int typeIndex = pickType(player);
    if (typeIndex < 0) return false;
    const TrafficType& t = type(typeIndex);
    Route route;
    if (!pickRoute(t, player, route)) return false;

    // Where on the line: at a distance in the ring, coming closer.
    const LatLon here{player.latDeg, player.lonDeg};
    const LatLon origin{route.originLatDeg, route.originLonDeg};
    const LatLon onward = pointFrom(origin.latDeg, origin.lonDeg, route.bearingTrueRad, nmToM(100));
    const double missM = std::fabs(crossTrackM(here, origin, onward));
    if (missM > nmToM(kMaxAbeamNm)) return false;
    const double abeamM = alongTrackM(here, origin, onward);
    const double minM = nmToM(jump ? kResetMinNm : kCreateMinNm) + kRingSlackM;
    const double maxM = nmToM(jump ? kResetMaxNm : kCreateMaxNm) - kRingSlackM;
    const double dM = rng_.uniform(std::max(minM, missM), maxM);
    const double offM = std::sqrt(std::max(0.0, dM * dM - missM * missM));

    double alongM = 0;
    if (jump) {
        alongM = abeamM + (rng_.uniform() < 0.5 ? -offM : offM);
    } else {
        const double playerMps = ktToMps(player.gsKt);
        std::array<double, 2> closing{};
        int n = 0;
        for (const double s : {abeamM - offM, abeamM + offM}) {
            const LatLon p = pointFrom(origin.latDeg, origin.lonDeg, route.bearingTrueRad, s);
            const LatLon q =
                pointFrom(origin.latDeg, origin.lonDeg, route.bearingTrueRad, s + nmToM(1));
            const double trackRad = initialBearingTrueRad(p.latDeg, p.lonDeg, q.latDeg, q.lonDeg);
            const double brgRad =
                initialBearingTrueRad(here.latDeg, here.lonDeg, p.latDeg, p.lonDeg);
            const double mps = ktToMps(groundSpeedKt(t, player.altMslFt, trackRad));
            // The rate the distance changes at: the difference of the velocities along the
            // line of sight.
            const double rate = mps * std::cos(trackRad - brgRad) -
                                playerMps * std::cos(player.trackTrueRad - brgRad);
            if (rate < 0) closing[static_cast<size_t>(n++)] = s;
        }
        if (n == 0) return false;
        alongM = closing[static_cast<size_t>(rng_.index(n))];
    }
    const LatLon pos = pointFrom(origin.latDeg, origin.lonDeg, route.bearingTrueRad, alongM);
    const double gotM = distM(here, pos);
    if (gotM < nmToM(jump ? kResetMinNm : kCreateMinNm) ||
        gotM > nmToM(jump ? kResetMaxNm : kCreateMaxNm))
        return false;

    // The height: by the magnetic direction of flight, over the terrain, clear of the player.
    const LatLon next =
        pointFrom(origin.latDeg, origin.lonDeg, route.bearingTrueRad, nextStationM(alongM));
    const double trackRad = initialBearingTrueRad(pos.latDeg, pos.lonDeg, next.latDeg, next.lonDeg);
    const double magDeg = wrap360(radToDeg(trackRad) - nav_->magVarDeg(pos.latDeg, pos.lonDeg));
    const bool east = magDeg < 180;
    const double firstFt =
        t.jet() ? (east ? kJetFloorFt : kJetFloorFt + 1000) : (east ? 1500.0 : 2500.0);

    TrafficPose pose;
    pose.latDeg = pos.latDeg;
    pose.lonDeg = pos.lonDeg;
    pose.trackTrueRad = static_cast<float>(trackRad);
    // First the levels that the type and the player allow, which costs next to nothing.
    std::array<double, 32> levels{};
    int levelCount = 0;
    for (double altFt = firstFt; altFt <= (t.jet() ? kJetTopFt : kLightTopFt - 1); altFt += 2000) {
        const double offFt = std::fabs(altFt - player.altMslFt);
        if (altFt > t.cruiseAltFt + kAboveCruiseFt || offFt < kPlayerClearFt ||
            offFt > kEnrouteBandFt)
            continue;
        pose.altMslFt = altFt;
        pose.gsKt = static_cast<float>(groundSpeedKt(t, altFt, trackRad));
        if (clearOfPlayer(pose, player, kSeparationS))
            levels[static_cast<size_t>(levelCount++)] = altFt;
    }
    if (levelCount == 0) return false;

    // Then the terrain. A new one must stay level while it has to stay clear of the player: no climb
    // may be due even from where it is by then. Where none is due there none was before (every
    // sample only comes nearer), and what it has passed by then is below it. One look for all
    // levels, from where the fastest of them would be: farther on only takes more care.
    const double ceilingFt =
        std::min(t.jet() ? kJetTopFt : kLightTopFt, player.altMslFt + kEnrouteBandFt);
    const double levelNm =
        groundSpeedKt(t, ceilingFt, trackRad) * (kSeparationS + kLookPeriodS) / 3600.0;
    double floorFt = highestTerrainFt(route, alongM, levelNm, kCreateStepNm) + kTerrainClearFt;
    Look look;
    lookAhead(route, alongM + nmToM(levelNm), look);
    const double highestFt = *std::max_element(look.begin(), look.end());
    // All the ground out to kCreateLookNm is kept clear of: the look has sampled the rest of it.
    for (int i = 0; i < kLookSamples && lookNm(i) < kCreateLookNm - levelNm + kCreateStepNm; ++i)
        floorFt = std::max<double>(floorFt, look[static_cast<size_t>(i)]);
    int fit = 0;
    for (int i = 0; i < levelCount; ++i) {
        const double altFt = levels[static_cast<size_t>(i)];
        if (altFt < floorFt) continue;
        // The gradient and the lead as followRoute will take them, and one sample spacing more: its
        // samples fall in other places, and one may find a crest that this look steps over.
        pose.gsKt = static_cast<float>(groundSpeedKt(t, altFt, trackRad));
        const double gsKt =
            std::max<double>(pose.gsKt, groundSpeedKt(t, levelOver(altFt, highestFt), trackRad));
        if (dueFloorFt(look.data(), kLookSamples, altFt, altFt, climbFtPerNm(t, gsKt),
                       climbLeadNm(gsKt) + kFarStepNm) <= altFt)
            levels[static_cast<size_t>(fit++)] = altFt;
    }
    levelCount = fit;
    if (levelCount == 0) return false;
    pose.altMslFt = levels[static_cast<size_t>(rng_.index(levelCount))];
    pose.gsKt = static_cast<float>(groundSpeedKt(t, pose.altMslFt, trackRad));

    if (crowded(pose.latDeg, pose.lonDeg, pose.altMslFt, simTimeS)) return false;
    // Above the glide path to the far end of a final at the highest runway there is, none matters.
    const bool low =
        pose.altMslFt <= highestThrFt_ + glideFt(nmToM(kFinalLengthNm)) + kFinalAboveFt;
    const Finals finals = low ? playerFinals(player) : Finals{};
    for (int i = 0; i < finals.count; ++i) {
        const Runway& r = *finals.runways[static_cast<size_t>(i)];
        const RunwayPos p = fromPoint(r, r.thrLatDeg, r.thrLonDeg, pos);
        const RunwayPos end = fromPoint(r, r.thrLatDeg, r.thrLonDeg, {r.endLatDeg, r.endLonDeg});
        if (p.alongM >= -nmToM(kFinalLengthNm) && p.alongM <= end.alongM &&
            std::fabs(p.rightM) <= nmToM(kFinalHalfNm) &&
            pose.altMslFt <= r.thrElevFt + glideFt(-p.alongM) + kFinalAboveFt)
            return false;
    }

    TrafficPath path;
    if (!layRoute(route, t, pose, pose.altMslFt, false, path)) return false;
    TrafficPose first = path.sample(0);
    finishPose(first, t, TrafficState::Enroute);
    if (!jump && wouldBeSeen(first, t.wingspanM, player)) return false;

    const int i = activate(TrafficState::Enroute, typeIndex, first, false, simTimeS);
    Slot& s = slots_[static_cast<size_t>(i)];
    s.path = path;
    s.route = route;
    s.cruiseAltFt = first.altMslFt;
    s.onRoute = true;
    return true;
}

}  // namespace fsim::traffic

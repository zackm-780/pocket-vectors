#pragma once
// A7, A9: the legs of an approach and a pattern, as seen from the runway: what the radio's watch and
// the tower both mean by "final", "base" and "downwind". Pure arithmetic: no state, no allocation.

#include <cmath>

#include "core/Geo.h"
#include "core/Units.h"
#include "traffic/AirportFlow.h"
#include "traffic/PlayerIntent.h"

namespace fsim::traffic {

constexpr double kFinalRad = degToRad(15), kFinalSlope = 0.1, kFinalWideM = 60;
constexpr double kBaseRad = degToRad(35), kBaseOutM = 200;
constexpr double kDownwindRad = degToRad(20);
constexpr double kEntryRad = degToRad(135);  // off the runway's course, toward the centerline
constexpr double kPatternMinM = nmToM(0.3), kPatternMaxM = nmToM(3);
constexpr double kEdgeM = 10;    // around the pavement
constexpr double kTurnedNm = 1;  // the way to fly over the distance left: another way

// An aircraft as seen from its runway.
struct Where {
    double alongM = 0, rightM = 0;
    double offRad = 0;  // its track off the runway's course, + to the right
    int side = 0;       // of the centerline: -1 left, +1 right
};

inline Where locate(const FieldRunways& runways, int runway, double latDeg, double lonDeg,
                    double trackTrueRad) {
    const RunwayPos at = runways.position(runway, latDeg, lonDeg);
    return {at.alongM, at.rightM, wrapPi(trackTrueRad - runways[runway].courseTrueRad),
            at.rightM < 0 ? -1 : 1};
}
inline Where locate(const FieldRunways& runways, int runway, const TrafficPose& p) {
    return locate(runways, runway, p.latDeg, p.lonDeg, p.trackTrueRad);
}
inline Where locate(const FieldRunways& runways, int runway, const PlayerView& p) {
    return locate(runways, runway, p.latDeg, p.lonDeg, p.trackTrueRad);
}

// Where a final is flown, whatever the track.
inline bool overFinal(const Where& w) {
    return w.alongM < 0 && std::fabs(w.rightM) < kFinalSlope * -w.alongM + kFinalWideM;
}
inline bool finalLeg(const Where& w) {
    return overFinal(w) && std::fabs(w.offRad) < kFinalRad;
}
inline bool baseLeg(const Where& w) {
    return w.alongM < 0 && std::fabs(w.rightM) > kBaseOutM &&
           std::fabs(wrapPi(w.offRad + w.side * degToRad(90))) < kBaseRad;
}
inline bool patternWide(const Where& w) {
    return std::fabs(w.rightM) > kPatternMinM && std::fabs(w.rightM) < kPatternMaxM;
}
inline bool downwindLeg(const Where& w) {
    return patternWide(w) && std::fabs(wrapPi(w.offRad - kPi)) < kDownwindRad;
}
inline bool entryLeg(const Where& w) {
    return w.alongM > 0 && patternWide(w) &&
           std::fabs(wrapPi(w.offRad + w.side * kEntryRad)) < kDownwindRad;
}
// To the threshold, on base or final.
inline double toGoNm(const Where& w) {
    return mToNm((baseLeg(w) ? std::fabs(w.rightM) : 0.0) - w.alongM);
}

inline bool onStrip(const RunwayEnd& r, double alongM, double rightM, double edgeM) {
    return alongM >= r.startM - edgeM && alongM <= r.endM + edgeM &&
           std::fabs(rightM) <= r.halfWidthM + edgeM;
}
// On the pavement of this runway or of one that conflicts with it.
inline bool onConflictingPavement(const FieldRunways& runways, int runway, double latDeg,
                                  double lonDeg) {
    for (int i = 0; i < runways.count(); ++i) {
        const RunwayPos p = runways.position(i, latDeg, lonDeg);
        if (runways.conflict(runway, i) && onStrip(runways[i], p.alongM, p.rightM, kEdgeM))
            return true;
    }
    return false;
}
inline bool playerOnPavement(const FieldRunways& runways, int runway, const PlayerView& player) {
    return player.onGround && onConflictingPavement(runways, runway, player.latDeg, player.lonDeg);
}

// In the approach with far more way booked than the leftNm of this one: the flow sent it another.
inline bool sentElsewhere(const AirportFlow& flow, const FlowAircraft& f, double leftNm) {
    if (f.phase != FlowPhase::Approach) return false;
    const BookEntry* e = flow.book(f.field).find(f.bookId);
    return !e || e->distNm > leftNm + kTurnedNm;
}
// The flow has sent it another way, though it still looks to be on base or final.
inline bool turnedAway(const AirportFlow& flow, const FlowAircraft& f, const FieldRunways& runways,
                       const TrafficPose& p) {
    if (f.id == 0 || f.phase != FlowPhase::Approach) return false;
    const Where w = locate(runways, f.runway, p);
    return (finalLeg(w) || baseLeg(w)) && sentElsewhere(flow, f, toGoNm(w));
}

}  // namespace fsim::traffic

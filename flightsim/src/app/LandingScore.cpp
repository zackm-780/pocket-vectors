#include "app/LandingScore.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "app/FlightLog.h"  // FlightRecorder::kBounceS
#include "core/Geo.h"
#include "core/NavDatabase.h"
#include "core/Units.h"
#include "hud/SpeedBugs.h"

namespace fsim {
namespace {

// ---- the numbers ----------------------------------------------------------------------------------
// Start values: the owner tunes them after a device session. "Full" gives all points of a part,
// "zero" none, linear between.
constexpr int kMaxPoints[kLandingPartCount] = {40, 20, 20, 10, 10};  // order of LandingPart
constexpr int kBankPoints = 5, kCrabPoints = 5;                      // the two halves of BankCrab
constexpr float kSinkFullFpm = 150, kSinkZeroFpm = 600;
constexpr float kJetSinkFullFpm = 250, kJetSinkZeroFpm = 800;
constexpr float kCenterFullM = 2;  // zero at the runway's edge
constexpr float kZoneFullFromFt = 500, kZoneFullToFt = 2000;
constexpr float kShortRunwayFt = 6000;             // shorter: full from the threshold ...
constexpr float kShortZoneFraction = 1.0f / 3.0f;  // ... to this part of the runway
constexpr float kZoneZeroFraction = 0.5f;          // zero past this part of the runway
constexpr float kSpeedFullBelowKt = 5, kSpeedFullAboveKt = 10;  // around Vref
constexpr float kSpeedZeroBelowKt = 20, kSpeedZeroAboveKt = 25;
constexpr float kBankFullDeg = 3, kBankZeroDeg = 10;
constexpr float kCrabFullDeg = 3, kCrabZeroDeg = 12;
constexpr int kOffRunwayMaxTotal = 59;  // at most an E
constexpr int kGradeA = 90, kGradeB = 80, kGradeC = 70, kGradeD = 60;

// Finding the runway: a big airport's far threshold is more than 2 NM from its reference point.
constexpr int kSearchAirports = 16;
constexpr float kSearchRadiusNm = 5.0f;
constexpr float kHardWidthFt = 75, kSoftWidthFt = 100;  // unknown width, as AirportGeometry
constexpr float kMinCrabGsKt = 5.0f;                    // slower: the track means nothing
// A crash without the wheels has a place on a runway only this low. A belly landing is at about 11 ft
// (B747, 787-8); a midair collision can be anywhere above one.
constexpr float kBellyMaxAglFt = 50.0f;
// ---------------------------------------------------------------------------------------------------

// 1 up to `full`, 0 from `zero` on.
float falloff(float value, float full, float zero) {
    if (value <= full) return 1.0f;
    if (!(value < zero)) return 0.0f;
    return (zero - value) / (zero - full);
}

int scaled(int maxPoints, float fraction) {
    return static_cast<int>(std::lround(maxPoints * fraction));
}

float zoneFraction(const LandingContact& c) {
    const bool shortRunway = c.runwayFt < kShortRunwayFt;
    const float from = shortRunway ? 0.0f : kZoneFullFromFt;
    const float to = shortRunway ? c.runwayFt * kShortZoneFraction : kZoneFullToFt;
    if (!(c.distFt >= 0.0f)) return 0.0f;
    if (c.distFt < from) return c.distFt / from;
    return falloff(c.distFt, to, c.runwayFt * kZoneZeroFraction);
}

float speedFraction(const LandingContact& c) {
    if (c.vrefKt <= 0.0f) return 1.0f;
    const float over = c.iasKt - c.vrefKt;
    return over < 0 ? falloff(-over, kSpeedFullBelowKt, kSpeedZeroBelowKt)
                    : falloff(over, kSpeedFullAboveKt, kSpeedZeroAboveKt);
}

int pointsLost(const LandingScore& s, int part) {
    return kMaxPoints[part] - s.points[part];
}

// A whole number within [lo, hi] for the screen, 0 for garbage.
long whole(float v, long lo, long hi) {
    if (!std::isfinite(v)) return 0;
    return std::lround(
        std::clamp(static_cast<double>(v), static_cast<double>(lo), static_cast<double>(hi)));
}

// 1240 -> "1,240" (v >= 0).
std::string grouped(long v) {
    std::string s = std::to_string(v);
    for (int i = static_cast<int>(s.size()) - 3; i > 0; i -= 3) s.insert(i, 1, ',');
    return s;
}

std::string number(long v) {
    return std::to_string(v);
}

const char* sideOf(float offsetM) {
    return offsetM < 0 ? "LEFT" : "RIGHT";
}

}  // namespace

// ---- score ----------------------------------------------------------------------------------------

LandingScore scoreLanding(const LandingContact& c, bool bounced) {
    LandingScore s;
    s.contact = c;
    s.measured = true;
    s.bounced = bounced;
    s.points[0] = scaled(kMaxPoints[0], falloff(c.sinkFpm, c.jet ? kJetSinkFullFpm : kSinkFullFpm,
                                                c.jet ? kJetSinkZeroFpm : kSinkZeroFpm));
    if (c.onRunway) {
        s.points[1] =
            scaled(kMaxPoints[1], falloff(std::fabs(c.offsetM), kCenterFullM, c.widthM * 0.5f));
        s.points[2] = scaled(kMaxPoints[2], zoneFraction(c));
    }
    s.points[3] = scaled(kMaxPoints[3], speedFraction(c));
    s.points[4] = static_cast<int>(
        std::lround(kBankPoints * falloff(std::fabs(c.bankDeg), kBankFullDeg, kBankZeroDeg) +
                    kCrabPoints * falloff(std::fabs(c.crabDeg), kCrabFullDeg, kCrabZeroDeg)));
    for (int p : s.points) s.total += p;
    if (!c.onRunway) s.total = std::min(s.total, kOffRunwayMaxTotal);
    s.grade = landingGrade(s.total);
    return s;
}

int landingMaxPoints(LandingPart part) {
    return kMaxPoints[static_cast<int>(part)];
}

char landingGrade(int total) {
    if (total >= kGradeA) return 'A';
    if (total >= kGradeB) return 'B';
    if (total >= kGradeC) return 'C';
    if (total >= kGradeD) return 'D';
    return 'E';
}

LandingPart worstLandingPart(const LandingScore& s) {
    int worst = 0;
    for (int i = 1; i < kLandingPartCount; ++i)
        if (pointsLost(s, i) > pointsLost(s, worst)) worst = i;
    return static_cast<LandingPart>(worst);
}

bool findRunwayUnder(const NavDatabase& nav, double latDeg, double lonDeg, double trackTrueRad,
                     LandingContact& out) {
    out.onRunway = false;
    out.airportIdent.clear();
    out.runwayIdent.clear();
    out.distFt = out.offsetM = out.runwayFt = out.widthM = 0;
    const LatLon p{latDeg, lonDeg};
    double bestOffRad = kPi / 2.0;  // only the landing direction
    for (const Airport* a : nav.nearestAirports(latDeg, lonDeg, kSearchAirports, kSearchRadiusNm)) {
        for (const Runway& r : a->runways) {
            const LatLon thr{r.thrLatDeg, r.thrLonDeg}, end{r.endLatDeg, r.endLonDeg};
            const LatLon start = r.startLatDeg == 0.0 && r.startLonDeg == 0.0
                                     ? thr
                                     : LatLon{r.startLatDeg, r.startLonDeg};
            const double lengthM =
                greatCircleDistM(start.latDeg, start.lonDeg, end.latDeg, end.lonDeg);
            if (lengthM < 1.0) continue;
            const double offRad = std::fabs(wrapPi(trackTrueRad - degToRad(r.headingTrueDeg)));
            if (!(offRad < bestOffRad)) continue;
            const double widthM =
                ftToM(r.widthFt > 0 ? r.widthFt : (r.hard ? kHardWidthFt : kSoftWidthFt));
            const double crossM = crossTrackM(p, start, end);
            const double alongM = alongTrackM(p, start, end);
            if (std::fabs(crossM) > widthM * 0.5 || alongM < 0 || alongM > lengthM) continue;
            bestOffRad = offRad;
            out.onRunway = true;
            out.airportIdent = a->ident;
            out.runwayIdent = r.ident;
            out.distFt = static_cast<float>(mToFt(alongTrackM(p, thr, end)));
            out.offsetM = static_cast<float>(crossM);
            out.runwayFt = static_cast<float>(
                mToFt(greatCircleDistM(thr.latDeg, thr.lonDeg, end.latDeg, end.lonDeg)));
            out.widthM = static_cast<float>(widthM);
        }
    }
    return out.onRunway;
}

// ---- screen text ----------------------------------------------------------------------------------

void landingMessage(const LandingScore& s, char* out, size_t n) {
    const long total = std::clamp(s.total, 0, 100);
    if (s.crashed) {
        std::snprintf(out, n, "%c %ld  CRASHED", s.grade, total);
        return;
    }
    const long offsetM = whole(std::fabs(s.contact.offsetM), 0, 9999);
    std::string tail;
    if (!s.contact.onRunway)
        tail = "OFF RUNWAY";
    else if (s.bounced)
        tail = "BOUNCED";
    else if (offsetM == 0)
        tail = "CENTERLINE";
    else
        tail = number(offsetM) + " M " + sideOf(s.contact.offsetM);
    const long sinkFpm = whole(s.contact.sinkFpm, 0, 99999);
    std::snprintf(out, n, "%c %ld  %s%ld FPM  %s", s.grade, total, sinkFpm > 0 ? "-" : "", sinkFpm,
                  tail.c_str());
}

const char* landingPartLabel(LandingPart part) {
    switch (part) {
    case LandingPart::SinkRate: return "SINK RATE";
    case LandingPart::Centerline: return "CENTERLINE";
    case LandingPart::TouchdownZone: return "TOUCHDOWN";
    case LandingPart::Speed: return "SPEED";
    case LandingPart::BankCrab: return "BANK / CRAB";
    }
    return "";
}

std::string landingPartValue(const LandingScore& s, LandingPart part) {
    const LandingContact& c = s.contact;
    switch (part) {
    case LandingPart::SinkRate: return number(whole(c.sinkFpm, 0, 99999)) + " FPM";
    case LandingPart::Centerline: {
        if (!c.onRunway) return "OFF THE RUNWAY";
        const long m = whole(std::fabs(c.offsetM), 0, 9999);
        return m == 0 ? "ON IT" : number(m) + " M " + sideOf(c.offsetM);
    }
    case LandingPart::TouchdownZone: {
        if (!c.onRunway) return "-";
        const long ft = whole(c.distFt, -99999, 99999);
        return ft < 0 ? grouped(-ft) + " FT SHORT" : grouped(ft) + " FT IN";
    }
    case LandingPart::Speed: {
        std::string v = number(whole(c.iasKt, 0, 999)) + " KT";
        if (c.vrefKt > 0) v += ", REF " + number(whole(c.vrefKt, 0, 999));
        return v;
    }
    case LandingPart::BankCrab:
        return number(whole(std::fabs(c.bankDeg), 0, 180)) + " / " +
               number(whole(std::fabs(c.crabDeg), 0, 180)) + " DEG";
    }
    return "";
}

std::string landingHint(const LandingScore& s) {
    if (s.crashed) return "";
    const LandingContact& c = s.contact;
    const LandingPart worst = worstLandingPart(s);
    const bool nothingLost = pointsLost(s, static_cast<int>(worst)) <= 0;
    const std::string sink = number(whole(c.sinkFpm, 0, 99999)) + " FPM";
    if (s.bounced && (nothingLost || worst == LandingPart::SinkRate))
        return "YOU BOUNCED: " + sink + " ON THE HARDEST CONTACT";
    if (nothingLost) return "TEXTBOOK LANDING";
    switch (worst) {
    case LandingPart::SinkRate: return "FLARE MORE: YOU CAME DOWN AT " + sink;
    case LandingPart::Centerline:
        if (!c.onRunway) break;
        return "LINE UP EARLIER: " + number(whole(std::fabs(c.offsetM), 0, 999)) + " M " +
               sideOf(c.offsetM) + " OF THE CENTERLINE";
    case LandingPart::TouchdownZone: {
        if (!c.onRunway) break;
        const long ft = whole(c.distFt, -99999, 99999);
        if (c.distFt < 0) return "TOO SHORT: " + grouped(-ft) + " FT BEFORE THE THRESHOLD";
        if (c.runwayFt >= kShortRunwayFt && c.distFt < kZoneFullFromFt)
            return "AIM FURTHER IN: " + grouped(ft) + " FT PAST THE THRESHOLD";
        return "FLARE LATER: YOU FLOATED " + grouped(ft) + " FT";
    }
    case LandingPart::Speed: {
        const long refKt = whole(c.vrefKt, 0, 999);
        const long overKt = whole(c.iasKt, 0, 999) - refKt;
        return (overKt > 0 ? "SLOW DOWN: " : "KEEP YOUR SPEED: ") + number(std::labs(overKt)) +
               " KT " + (overKt > 0 ? "ABOVE" : "BELOW") + " VREF " + number(refKt);
    }
    case LandingPart::BankCrab: {
        const float bankLost = 1.0f - falloff(std::fabs(c.bankDeg), kBankFullDeg, kBankZeroDeg);
        const float crabLost = 1.0f - falloff(std::fabs(c.crabDeg), kCrabFullDeg, kCrabZeroDeg);
        if (bankLost * kBankPoints >= crabLost * kCrabPoints)
            return "LEVEL THE WINGS: " + number(whole(std::fabs(c.bankDeg), 0, 180)) +
                   " DEG OF BANK";
        return "LINE UP THE NOSE: " + number(whole(std::fabs(c.crabDeg), 0, 180)) +
               " DEG OFF THE TRACK";
    }
    }
    return "YOU MISSED THE RUNWAY";
}

// ---- scorer ---------------------------------------------------------------------------------------

void LandingScorer::begin(const AircraftProfile& profile, const AircraftState& s) {
    *this = LandingScorer{};
    vrefKt_ = profile.vrefKt;
    refWeightLbs_ = profile.refWeightLbs;
    jet_ = profile.category == AircraftCategory::Jet;
    wasOnGround_ = s.wowAny;
    crashed_ = s.crashed;
    if (s.valid && !s.wowAny) recordAir(s);
}

void LandingScorer::recordAir(const AircraftState& s) {
    haveAir_ = true;
    airSinkFpm_ = std::max(0.0f, -s.vsFpm);
    airIasKt_ = s.iasKt;
    airBankDeg_ = static_cast<float>(radToDeg(s.rollRad));
    airCrabDeg_ = s.gsKt < kMinCrabGsKt
                      ? 0.0f
                      : static_cast<float>(radToDeg(wrapPi(s.headingTrueRad - s.trackTrueRad)));
    airTrackTrueRad_ = s.trackTrueRad;
    airWeightLbs_ = s.grossWeightLbs;
}

LandingContact LandingScorer::contactAt(const AircraftState& s, const NavDatabase& nav) const {
    LandingContact c;
    c.latDeg = s.latDeg;
    c.lonDeg = s.lonDeg;
    c.sinkFpm = airSinkFpm_;
    c.iasKt = airIasKt_;
    c.vrefKt = vrefKt_ * speedBugWeightScale(airWeightLbs_, refWeightLbs_);
    c.bankDeg = airBankDeg_;
    c.crabDeg = airCrabDeg_;
    c.jet = jet_;
    findRunwayUnder(nav, c.latDeg, c.lonDeg, airTrackTrueRad_, c);
    return c;
}

bool LandingScorer::update(const AircraftState& s, double dtS, const NavDatabase& nav) {
    if (!s.valid || crashed_) return false;
    timeS_ += std::max(0.0, dtS);
    const bool contactNow = !wasOnGround_ && s.wowAny;
    if (wasOnGround_ && !s.wowAny) liftoffS_ = timeS_;
    wasOnGround_ = s.wowAny;
    if (!s.wowAny && timeS_ - liftoffS_ >= FlightRecorder::kBounceS)
        landed_ = armed_ = false;  // a takeoff: the landing before is over

    bool changed = false;
    if (s.crashed) {  // also with dtS 0: a crashed model is frozen
        onCrash(s, nav, contactNow);
        changed = true;
    } else if (contactNow) {
        changed = onContact(s, nav);
    }
    if (!s.wowAny) recordAir(s);  // after the above: they use the frame before
    news_ = news_ || changed;
    return changed;
}

bool LandingScorer::onContact(const AircraftState& s, const NavDatabase& nav) {
    const double airS = timeS_ - liftoffS_;
    stoppedS_ = 0;
    if (airS >= FlightRecorder::kBounceS) {
        last_ = scoreLanding(contactAt(s, nav), false);
        haveLast_ = landed_ = armed_ = true;
        contactS_ = timeS_;
        return true;
    }
    // A short hop: a bounce when it left the ground soon after the landing's last contact,
    // otherwise a skip on a takeoff roll.
    if (!haveLast_ || liftoffS_ - contactS_ >= FlightRecorder::kBounceS) return false;
    contactS_ = timeS_;
    const LandingContact c = contactAt(s, nav);
    const bool harder = c.sinkFpm > last_.contact.sinkFpm;
    const bool bounced = last_.bounced || airS >= kNamedBounceS;
    if (!harder && bounced == last_.bounced) return false;
    last_ = scoreLanding(harder ? c : last_.contact, bounced);
    return true;
}

void LandingScorer::onCrash(const AircraftState& s, const NavDatabase& nav, bool contactNow) {
    LandingScore crash;  // F, no points
    crash.crashed = true;
    if (contactNow) {
        crash.contact = contactAt(s, nav);
        crash.measured = true;
    } else if (s.wowAny) {
        if (landed_) {  // the roll of a landing goes on
            crash.contact = last_.contact;
            crash.measured = true;
        }
    } else if (haveAir_ && s.altAglFt < kBellyMaxAglFt) {  // no wheels: a belly landing, terrain
        crash.contact = contactAt(s, nav);
        crash.measured = crash.contact.onRunway;
    }
    last_ = crash;
    haveLast_ = true;
    crashed_ = crashDue_ = true;
    armed_ = false;
    sinceCrashS_ = 0;
}

bool LandingScorer::debriefDue(const AircraftState& s, double frameDtS) {
    if (frameDtS <= 0) return false;
    if (crashDue_) {
        sinceCrashS_ += frameDtS;
        if (sinceCrashS_ < kAfterCrashS) return false;
        crashDue_ = false;
        return true;
    }
    if (!armed_ || !s.wowAny || s.gsKt >= kStoppedKt) {
        stoppedS_ = 0;
        return false;
    }
    stoppedS_ += frameDtS;
    if (stoppedS_ < kStoppedS) return false;
    armed_ = false;
    return true;
}

}  // namespace fsim

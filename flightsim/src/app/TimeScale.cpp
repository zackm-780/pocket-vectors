#include "app/TimeScale.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "core/Geo.h"
#include "core/SimTime.h"
#include "core/Units.h"

namespace fsim {
namespace {

bool hasPosition(const Waypoint& w) {  // CA / VA / FA legs end at an altitude, not at a fix
    return w.latDeg != 0.0 || w.lonDeg != 0.0;
}

float distNm(double latDeg, double lonDeg, const Waypoint& w) {
    return static_cast<float>(mToNm(greatCircleDistM(latDeg, lonDeg, w.latDeg, w.lonDeg)));
}

// The AP flies the approach: LOC / GS active or armed, or NAV on an approach without a localizer
// (Autopilot::selectApr).
bool apInApr(const AutopilotState& ap, const NavState& nav) {
    if (!ap.apEngaged) return false;
    if (ap.latActive == LatMode::Loc || ap.latArmed == LatMode::Loc ||
        ap.vertActive == VertMode::Gs || ap.vertArmed == VertMode::Gs)
        return true;
    const bool localizer = std::strncmp(nav.approachName, "ILS", 3) == 0 ||
                           std::strncmp(nav.approachName, "LOC", 3) == 0;
    return !localizer && ap.latActive == LatMode::Nav;
}

// ROLL and PITCH hold an attitude, not a path, and GA is a maneuver.
bool holdsPath(const AutopilotState& ap) {
    const bool lateral = ap.latActive == LatMode::Hdg || ap.latActive == LatMode::Nav ||
                         ap.latActive == LatMode::Loc;
    const bool vertical = ap.vertActive == VertMode::Alt || ap.vertActive == VertMode::AltCapture ||
                          ap.vertActive == VertMode::Vs || ap.vertActive == VertMode::Flc ||
                          ap.vertActive == VertMode::Gs;
    return lateral && vertical;
}

}  // namespace

PlanProximity planProximity(const FlightPlan& plan, double latDeg, double lonDeg) {
    PlanProximity p;
    const int n = static_cast<int>(plan.legs.size());
    for (int i = n - 1; i >= 0; --i) {
        const Leg& leg = plan.legs[static_cast<size_t>(i)];
        if (leg.missedApproach || !hasPosition(leg.to)) continue;
        p.distToDestNm = distNm(latDeg, lonDeg, leg.to);
        p.destIdent = plan.destIdent.empty() ? leg.to.ident.c_str() : plan.destIdent.c_str();
        break;
    }
    for (int i = plan.approachStartLeg; i >= 0 && i < n; ++i) {
        const Leg& leg = plan.legs[static_cast<size_t>(i)];
        if (leg.missedApproach) break;
        if (!hasPosition(leg.to)) continue;
        p.distToApproachNm = distNm(latDeg, lonDeg, leg.to);
        break;
    }
    return p;
}

float highestTerrainAheadFt(const TerrainQuery& terrain, const AircraftState& s) {
    constexpr int kSamples = static_cast<int>(kTimeScaleTerrainAheadNm / kTimeScaleTerrainStepNm);
    constexpr double kMPerDeg = kEarthRadiusM * kRadPerDeg;
    const double stepM = nmToM(kTimeScaleTerrainStepNm);
    const double cosLat = std::max(0.05, std::cos(degToRad(s.latDeg)));
    const double dLatDeg = stepM * std::cos(s.trackTrueRad) / kMPerDeg;
    const double dLonDeg = stepM * std::sin(s.trackTrueRad) / (kMPerDeg * cosLat);
    float highestM = terrain.elevationM(s.latDeg, s.lonDeg);
    for (int i = 1; i <= kSamples; ++i)
        highestM =
            std::max(highestM, terrain.elevationM(s.latDeg + i * dLatDeg, s.lonDeg + i * dLonDeg));
    return static_cast<float>(mToFt(highestM));
}

// What the pilot moved this frame, or nullptr.
const char* TimeScale::pilotInput(const TimeScaleInputs& in) const {
    if (!in.actions) return nullptr;
    const ActionState& a = *in.actions;
    auto down = [&a](Action x) {
        return a.down[static_cast<int>(x)] || a.pressed[static_cast<int>(x)];
    };
    auto moved = [&a](Axis x) {
        return std::fabs(a.axis[static_cast<int>(x)]) > kTimeScaleStickDeadzoneNorm;
    };
    if (!in.ap->apEngaged) {
        if (moved(Axis::Pitch) || moved(Axis::Roll)) return "STICK";
        if (moved(Axis::Rudder)) return "RUDDER";
        if (down(Action::TrimNoseUp) || down(Action::TrimNoseDown) ||
            down(Action::RudderTrimLeft) || down(Action::RudderTrimRight))
            return "TRIM";
    }
    if (down(Action::Brakes) || down(Action::ParkingBrake)) return "BRAKES";
    if (down(Action::SpeedbrakeCycle)) return "SPEEDBRAKE";
    if (down(Action::GearToggle)) return "GEAR";
    if (down(Action::FlapsUp) || down(Action::FlapsDown)) return "FLAPS";
    const float throttle = a.axis[static_cast<int>(Axis::ThrottleRate)];
    const bool throttleMoved =
        in.throttleAbsolute ? std::fabs(throttle - throttleRefNorm_) > kTimeScaleThrottleMoveNorm
                            : moved(Axis::ThrottleRate);
    return throttleMoved ? "THROTTLE" : nullptr;
}

TimeScale::Limit TimeScale::limitFor(const TimeScaleInputs& in) const {
    const AircraftState& s = *in.aircraft;
    const AutopilotState& ap = *in.ap;
    const NavState& nav = *in.nav;
    Limit lim;
    auto cap = [&lim](int maxScale, const char* reason) {
        lim.maxScale = maxScale;
        std::snprintf(lim.reason, sizeof lim.reason, "%s", reason);
        return lim;
    };

    // 1x at once.
    if (s.crashed) return cap(1, "CRASH");
    if (in.paused) return cap(1, "PAUSED");
    if (in.gpwsWarning) return cap(1, "GPWS");
    if (in.stallWarning) return cap(1, "STALL");
    if (in.overspeed) return cap(1, "OVERSPEED");
    if (apWasOn_ && !ap.apEngaged) return cap(1, "AP OFF");
    if (atWasOn_ && !ap.atEngaged) return cap(1, "A/T OFF");
    if (const char* moved = pilotInput(in)) return cap(1, moved);
    if (in.undoOpen) return cap(1, "ROUTE CHANGED");

    // 1x only.
    if (!s.valid || s.wowAny) return cap(1, "ON GROUND");
    if (s.altAglFt < kTimeScaleMinAglFt) return cap(1, "BELOW 1000 FT AGL");
    if (in.plan) {
        const FlightPlan& plan = *in.plan;
        if (plan.approachStartLeg >= 0 && nav.activeLegIndex >= plan.approachStartLeg &&
            !apInApr(ap, nav))
            return cap(1, "ON APPROACH");
        const PlanProximity p = planProximity(plan, s.latDeg, s.lonDeg);
        if (p.distToDestNm >= 0 && p.distToDestNm <= kTimeScaleNearNm) {
            char text[24];
            std::snprintf(text, sizeof text, "NEAR %.8s", p.destIdent[0] ? p.destIdent : "DEST");
            return cap(1, text);
        }
        if (p.distToApproachNm >= 0 && p.distToApproachNm <= kTimeScaleNearNm)
            return cap(1, "NEAR APPROACH");
    }
    if (ap.apEngaged && s.altAglFt < kTimeScaleApMinAglFt) return cap(1, "BELOW 2500 FT AGL");

    // The lowest of the rest.
    if (!ap.apEngaged) cap(2, "AP OFF");
    int speedCap = kMaxTimeScale;
    while (speedCap > 1 && s.gsKt * static_cast<float>(speedCap) > kTimeScaleMaxGroundKt)
        speedCap /= 2;
    if (speedCap < lim.maxScale) cap(speedCap, "GROUND SPEED");
    if (lim.maxScale > 4 && !holdsPath(ap)) cap(4, "AP MODE");
    if (lim.maxScale > 4 && s.altAglFt < kTimeScaleTopAglFt &&
        !(in.terrain && s.altMslFt - highestTerrainAheadFt(*in.terrain, s) >=
                            static_cast<double>(kTimeScaleTopClearanceFt)))
        cap(4, "TERRAIN");
    return lim;
}

void TimeScale::say(const char* reason) {
    std::snprintf(message_, sizeof message_, "%cX: %.23s", static_cast<char>('0' + scale_), reason);
}

TimeScaleResult TimeScale::update(const TimeScaleInputs& in) {
    const Limit lim = limitFor(in);
    apWasOn_ = in.ap->apEngaged;
    atWasOn_ = in.ap->atEngaged;
    if (in.actions) {
        const float throttle = in.actions->axis[static_cast<int>(Axis::ThrottleRate)];
        if (std::fabs(throttle - throttleRefNorm_) > kTimeScaleThrottleMoveNorm)
            throttleRefNorm_ = throttle;
    }

    TimeScaleResult r;
    r.allowed = lim.maxScale;
    const bool press =
        in.actions && !in.paused && in.actions->pressed[static_cast<int>(Action::TimeScaleCycle)];
    if (dropped_) {  // an alert wins over a press in the same frame
        dropped_ = false;
        r.message = message_;
    } else if (press) {
        const int next = scale_ >= kMaxTimeScale ? 1 : scale_ * 2;
        slowS_ = 0;
        scale_ = next <= lim.maxScale ? next : 1;
        if (next > lim.maxScale) {
            say(lim.reason);
            r.message = message_;
        }
    } else if (scale_ > lim.maxScale) {
        scale_ = lim.maxScale;
        say(lim.reason);
        r.message = message_;
    }

    if (scale_ == 1 || in.paused || in.frameDtS <= kTimeScaleSlowFrameS) {
        slowS_ = 0;
    } else {
        slowS_ += std::min(in.frameDtS, kMaxFrameDtS);  // one long hitch is not a slow frame rate
        if (slowS_ >= kTimeScaleSlowHoldS) {
            slowS_ = 0;
            scale_ /= 2;
            if (!r.message) {
                say("FRAME RATE");
                r.message = message_;
            }
        }
    }
    r.scale = scale_;
    return r;
}

void TimeScale::drop(const char* reason) {
    if (scale_ == 1) return;
    scale_ = 1;
    slowS_ = 0;
    say(reason);
    dropped_ = true;
}

void TimeScale::reset() {
    *this = TimeScale();
}

}  // namespace fsim

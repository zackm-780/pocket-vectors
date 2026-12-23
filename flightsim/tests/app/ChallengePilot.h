#pragma once
// U6: the scripted pilot that shows the challenges can be flown. It flies a Simulation the way a
// careful player would: by ground track (so it crabs into the wind), down the glide path at
// approach speed, a flare, the nose lined up just before touchdown, then the centerline and the
// brakes. Without an engine it glides to a turning point on the extended centerline, circles there
// while too high and adds flaps only when the runway is certain. Per-aircraft numbers come from
// the fleet tables (tests/fleet); it starts from a trimmed flight in the air.

#include <algorithm>
#include <cmath>
#include <string>

#include "app/Simulation.h"
#include "fleet/FleetPilot.h"
#include "fleet/FleetSpecsExt.h"
#include "hud/SpeedBugs.h"

namespace fsim::test {

inline const fleet::FleetSpec* fleetSpecFor(const std::string& aircraftId) {
    for (const fleet::FleetSpec& s : fleet::kFleet)
        if (aircraftId == s.id) return &s;
    for (const fleet::FleetSpec& s : fleet::kFleetExt)
        if (aircraftId == s.id) return &s;
    return nullptr;
}

class ChallengePilot {
public:
    static constexpr double kFtPerSecPerKt = 1.68781;
    static constexpr double kShortRunwayFt = 4000;  // shorter: cross the threshold low
    static constexpr double kShortTchFt = 25;
    static constexpr double kMaxBankDeg = 20;
    static constexpr double kStickNeutralKt = 20;
    static constexpr double kJetTouchPitchDeg = 2, kJetIdleFt = 20;
    // Engine-out: the turning point is this far before the threshold, and the touchdown is
    // planned this far past it.
    static constexpr double kKeyFt = 7500, kGlideAimFt = 1000;
    static constexpr double kBestGlideKt = 65;  // the c172p, the only glider here

    // glide: no engine; the runway's direction is the one to land in.
    ChallengePilot(const Simulation& sim, const Runway& rwy, const fleet::FleetSpec& spec,
                   bool glide)
        : sp_(spec), thr_{rwy.thrLatDeg, rwy.thrLonDeg}, end_{rwy.endLatDeg, rwy.endLonDeg},
          thrElevFt_(rwy.thrElevFt), endElevFt_(rwy.endElevFt), headingTrueDeg_(rwy.headingTrueDeg),
          lengthFt_(
              mToFt(greatCircleDistM(rwy.thrLatDeg, rwy.thrLonDeg, rwy.endLatDeg, rwy.endLonDeg))),
          glide_(glide) {
        tchFt_ = lengthFt_ < kShortRunwayFt ? kShortTchFt : (rwy.ils ? rwy.ils->tchFt : 50.0);
        glideDeg_ = rwy.ils ? rwy.ils->gsAngleDeg : 3.0;
        pitch_.sync(sim.aircraft());
        speed_.sync(sim.pilot());
        phase_ = glide ? Phase::Circle : Phase::Approach;
        if (glide) {
            double latDeg = 0, lonDeg = 0;
            destinationPoint(rwy.thrLatDeg, rwy.thrLonDeg, degToRad(headingTrueDeg_ + 180.0),
                             ftToM(kKeyFt), latDeg, lonDeg);
            key_ = {latDeg, lonDeg};
            // Circle on the side the aircraft comes from.
            turn_ = crossFt(sim.aircraft()) > 0 ? 1 : -1;
            setCircle(1500.0);
        }
    }

    double alongFt(const AircraftState& s) const {
        return mToFt(alongTrackM({s.latDeg, s.lonDeg}, thr_, end_));
    }
    double crossFt(const AircraftState& s) const {  // + = right of the centerline
        return mToFt(crossTrackM({s.latDeg, s.lonDeg}, thr_, end_));
    }

    void update(Simulation& sim) {
        const AircraftState& s = sim.aircraft();
        ControlInputs& c = sim.pilot();
        const double along = alongFt(s);
        const double surfaceFt =
            thrElevFt_ + clampd(along / lengthFt_, 0.0, 1.0) * (endElevFt_ - thrElevFt_);
        const double wheelFt = s.altMslFt - surfaceFt - sp_.gearTouchAglFt;
        if (s.wowAny) touched_ = true;
        if (touched_) {
            if (!s.wowAny)
                flare(sim, wheelFt);  // a bounce
            else
                rollout(sim);
            return;
        }
        if (phase_ == Phase::Circle) {
            circle(sim);
            return;
        }
        // Without power the sink is steeper: round out earlier.
        const double flareFt = glide_ ? 2.5 * sp_.flareAglFt : sp_.flareAglFt;
        if (phase_ == Phase::Flare || (wheelFt < flareFt && along > -1500.0)) {
            flare(sim, wheelFt);
            return;
        }
        // Down the path, on the centerline.
        c.aileronNorm = bankHoldAileron(s, bankForCenterline(s));
        c.rudderNorm = 0;
        if (glide_) {
            c.elevatorNorm = holdSpeedWithPitch(s, kBestGlideKt);
            const double toAimFt = kGlideAimFt - along;
            const double heightFt = s.altMslFt - thrElevFt_;
            // Flaps only come out, one step at a time, once the runway is certain.
            const double ratio = toAimFt / std::max(heightFt, 50.0);
            const int want = ratio < 6.0 ? 3 : ratio < 7.0 ? 2 : ratio < 8.0 ? 1 : 0;
            if (std::fabs(wrap180(radToDeg(s.trackTrueRad) - headingTrueDeg_)) < 30.0)
                c.flapDetent = std::max(c.flapDetent, want);
            return;
        }
        const double pathAltFt =
            thrElevFt_ + tchFt_ - along * std::tan(degToRad(static_cast<double>(glideDeg_)));
        const double gsFps = std::max(30.0, s.gsKt * kFtPerSecPerKt);
        const double vsFpm = -gsFps * std::tan(degToRad(static_cast<double>(glideDeg_))) * 60.0 +
                             sp_.pathGainFpmPerFt * (pathAltFt - s.altMslFt);
        c.elevatorNorm = pitch_.vsHold(s, sp_, vsFpm, sp_.apchPitchMinDeg, sp_.apchPitchMaxDeg);
        setThrottles(sim, speed_.throttle(s, sp_, approachKt(sim)));
    }

private:
    enum class Phase { Circle, Approach, Flare };
    using PitchPilot = fleet::PitchPilot;
    using SpeedPilot = fleet::SpeedPilot;
    static double clampd(double v, double lo, double hi) { return fleet::clampd(v, lo, hi); }

    static void setThrottles(Simulation& sim, double v) {
        for (int i = 0; i < sim.aircraft().engineCount; ++i)
            sim.pilot().throttleNorm[i] = static_cast<float>(v);
    }

    // Vref for the weight, a little extra, and half of the gusts.
    double approachKt(const Simulation& sim) const {
        const AircraftProfile& p = sim.profile();
        const double vrefKt =
            p.vrefKt * speedBugWeightScale(sim.aircraft().grossWeightLbs, p.refWeightLbs);
        const world::WeatherConditions& w = sim.weather().conditions();
        const double gustKt = std::max(0.0f, w.gustKt - w.windKt);
        return vrefKt + std::min(3.0 + 0.5 * gustKt, 9.0);
    }

    // Bank that steers the ground track onto the extended centerline, so the nose takes up the
    // wind by itself.
    double bankForCenterline(const AircraftState& s) const {
        const double leadFt = std::max(600.0, s.gsKt * kFtPerSecPerKt * 9.0);
        const double cut = clampd(radToDeg(std::atan(crossFt(s) / leadFt)), -35.0, 35.0);
        const double err = wrap180(headingTrueDeg_ - cut - radToDeg(s.trackTrueRad));
        return clampd(1.3 * err, -kMaxBankDeg, kMaxBankDeg);
    }

    float holdSpeedWithPitch(const AircraftState& s, double targetKt) {
        const double err = s.iasKt - targetKt;  // + = fast: nose up
        pitch_.pitchCmdDeg = clampd(pitch_.pitchCmdDeg + 0.12 * err * fleet::kDt, -10.0, 6.0);
        const double pitchDeg = clampd(pitch_.pitchCmdDeg + 0.25 * err, -12.0, 10.0);
        return pitchHoldElevator(s, pitchDeg, sp_.pitchKp, sp_.pitchKd);
    }

    void setCircle(double radiusFt) {
        radiusFt_ = radiusFt;
        double latDeg = 0, lonDeg = 0;
        destinationPoint(key_.latDeg, key_.lonDeg, degToRad(headingTrueDeg_ + turn_ * 90.0),
                         ftToM(radiusFt), latDeg, lonDeg);
        center_ = {latDeg, lonDeg};
    }

    // Engine out: round a circle that touches the extended centerline at the turning point. Each
    // time round, the next circle's size follows from the height to spare.
    void circle(Simulation& sim) {
        const AircraftState& s = sim.aircraft();
        const double toCenterDeg =
            radToDeg(initialBearingTrueRad(s.latDeg, s.lonDeg, center_.latDeg, center_.lonDeg));
        const double distFt =
            mToFt(greatCircleDistM(s.latDeg, s.lonDeg, center_.latDeg, center_.lonDeg));
        const double corr = clampd((distFt - radiusFt_) / radiusFt_ * 70.0, -30.0, 90.0);
        const double trackDeg = toCenterDeg - turn_ * (90.0 - corr);
        const double err = wrap180(trackDeg - radToDeg(s.trackTrueRad));
        const double radiusBankDeg =
            distFt < 1.5 * radiusFt_
                ? turn_ * radToDeg(std::atan(std::pow(s.tasKt * kFtPerSecPerKt, 2) /
                                             (32.17 * radiusFt_)))
                : 0.0;
        sim.pilot().aileronNorm =
            bankHoldAileron(s, clampd(radiusBankDeg + 0.9 * err, -30.0, 30.0));
        sim.pilot().rudderNorm = 0;
        sim.pilot().elevatorNorm = holdSpeedWithPitch(s, kBestGlideKt);

        const double heightFt = s.altMslFt - thrElevFt_;
        const double offDeg = std::fabs(wrap180(radToDeg(s.trackTrueRad) - headingTrueDeg_));
        const double wantFt = (kKeyFt + kGlideAimFt) / 7.0;  // height to start the final with
        if (offDeg > 90.0) armed_ = true;
        const bool atKey =
            armed_ && offDeg < 12.0 && distFt < 1.3 * radiusFt_ && alongFt(s) < -0.5 * kKeyFt;
        if (atKey) {
            armed_ = false;
            // A circle loses about 2 pi R / 8 ft of height.
            const double spareFt = heightFt - wantFt;
            if (spareFt < 400.0)
                phase_ = Phase::Approach;
            else
                setCircle(clampd(spareFt * 8.0 / (2.0 * kPi), 700.0, 2200.0));
        }
        // Too low to finish the circle: turn final from here.
        const double remainFt =
            radiusFt_ * degToRad(std::fmod(
                            turn_ * (headingTrueDeg_ - radToDeg(s.trackTrueRad)) + 720.0, 360.0)) +
            kKeyFt + kGlideAimFt;
        if (heightFt < remainFt / 8.5) phase_ = Phase::Approach;
    }

    // Round out toward a small sink rate with the power coming off; near the ground, rudder
    // lines the nose up with the runway and a little bank holds off the drift.
    void flare(Simulation& sim, double wheelFt) {
        const AircraftState& s = sim.aircraft();
        ControlInputs& c = sim.pilot();
        if (phase_ != Phase::Flare) {
            phase_ = Phase::Flare;
            flarePitchDeg_ = radToDeg(s.pitchRad);
            flareStartFt_ = std::max(wheelFt, 1.0);
            pitch_.sync(s);
        }
        const double h = std::max(wheelFt, 0.0);
        const double vsFpm = -(h / sp_.flareTauS + sp_.touchdownSinkFps) * 60.0;
        // A nose-up scheduled with height (as the fleet pilot's jets), trimmed by the sink.
        const bool jet = sim.profile().category == AircraftCategory::Jet;
        // A jet that comes in nose low (fast, full flaps) needs a bigger pull to the same attitude.
        const double deltaDeg =
            jet ? std::max(sp_.flarePitchDeltaDeg, kJetTouchPitchDeg - flarePitchDeg_)
                : (glide_ ? 9.0 : 5.0);
        const double frac = clampd(1.0 - h / flareStartFt_, 0.0, 1.0);
        const double pitchDeg =
            flarePitchDeg_ + deltaDeg * frac + (jet ? sp_.flareVsGain : 0.004) * (vsFpm - s.vsFpm);
        c.elevatorNorm =
            pitchHoldElevator(s, clampd(pitchDeg, sp_.apchPitchMinDeg, sp_.flarePitchMaxDeg),
                              sp_.pitchKp, sp_.pitchKd);
        if (h < (jet ? kJetIdleFt : sp_.idleAglFt)) {  // jets keep power low down
            for (int e = 0; e < s.engineCount; ++e)
                c.throttleNorm[e] = std::max(
                    0.f, c.throttleNorm[e] - static_cast<float>(sp_.idleRatePerS * fleet::kDt));
        } else if (!glide_) {
            setThrottles(sim, speed_.throttle(s, sp_, approachKt(sim)));
        }
        // Late, so the wind has little time to push the aircraft off the line.
        const bool decrab = wheelFt < (jet ? 20 : 7);
        if (decrab) {
            c.rudderNorm = headingHoldRudder(s, headingTrueDeg_, 0.12, 0.05);
            const double err = wrap180(headingTrueDeg_ - clampd(crossFt(s) * 0.05, -3.0, 3.0) -
                                       radToDeg(s.trackTrueRad));
            // Yawing to the runway rolls away from the wind: hold it with firm aileron.
            c.aileronNorm = bankHoldAileron(s, clampd(2.0 * err, -7.0, 7.0), 0.15, 0.04);
        } else {
            c.rudderNorm = 0;
            c.aileronNorm = bankHoldAileron(s, bankForCenterline(s));
        }
    }

    void rollout(Simulation& sim) {
        const AircraftState& s = sim.aircraft();
        const AircraftProfile& p = sim.profile();
        ControlInputs& c = sim.pilot();
        if (touchS_ < 0) touchS_ = s.simTimeS;
        const double sinceS = s.simTimeS - touchS_;
        c.reverseThrust = false;
        double throttle = 0;
        if (p.hasReversers && s.gsKt > sp_.reverseOffKt && sinceS > sp_.reverseDelayS) {
            c.reverseThrust = true;
            reverse_ = std::min(sp_.reverseThrottle, reverse_ + 0.5 * fleet::kDt);
            // The reverser latches only at idle: after a wheel bounce, start again from idle.
            if (reverse_ > 0.45 && !s.engines[0].reverserDeployed) reverse_ = 0;
            throttle = reverse_;
        } else {
            reverse_ = 0;
        }
        setThrottles(sim, throttle);
        c.speedbrakeNorm = p.hasSpeedbrake ? 1.f : 0.f;
        if (!p.hasSpeedbrake && sinceS > 2.0) c.flapDetent = 0;  // dump lift
        // Slow: full brakes and the stick left alone, as a player stops.
        c.elevatorNorm = s.gsKt < kStickNeutralKt
                             ? 0.f
                             : pitchHoldElevator(s, sp_.rolloutPitchDeg, sp_.pitchKp, sp_.pitchKd);
        const float rudder = headingHoldRudder(
            s, headingTrueDeg_ - clampd(crossFt(s) * 0.08, -5.0, 5.0), sp_.groundKp, sp_.groundKd);
        c.rudderNorm = c.steeringNorm = rudder;
        c.aileronNorm = bankHoldAileron(s, 0, 0.15, 0.04);  // the upwind wing stays down
        const float brake = sinceS > sp_.brakeDelayS ? static_cast<float>(sp_.brakeNorm) : 0.f;
        c.brakeLeftNorm = c.brakeRightNorm = brake;
    }

    fleet::FleetSpec sp_;
    LatLon thr_, end_;
    double thrElevFt_, endElevFt_, headingTrueDeg_, lengthFt_;
    bool glide_;
    double tchFt_ = 50;
    float glideDeg_ = 3;
    Phase phase_ = Phase::Approach;
    PitchPilot pitch_;
    SpeedPilot speed_;
    bool touched_ = false, armed_ = true;
    double touchS_ = -1, reverse_ = 0, flarePitchDeg_ = 0, flareStartFt_ = 1;
    LatLon key_{}, center_{};
    int turn_ = -1;  // +1 right-hand circle, -1 left-hand
    double radiusFt_ = 1500;
};

}  // namespace fsim::test

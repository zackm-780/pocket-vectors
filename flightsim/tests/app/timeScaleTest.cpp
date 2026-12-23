// U4: time acceleration: every rule of app/TimeScale (the scale allowed, the reason, the instant
// drop, no climb back), and the simulation at 8x: the same flight step for step, LNAV accuracy in
// cruise, and undo after a plan edit.
#include <doctest/doctest.h>

#include <cmath>
#include <cstdio>
#include <functional>
#include <string>

#include "../SimFixture.h"
#include "app/TimeScale.h"
#include "core/MessageQueue.h"
#include "core/SimTime.h"
#include "nav/PlanEdit.h"

using namespace fsim;
using fsim::test::SimFixture;

namespace {

constexpr double kFrameS = 1.0 / 60.0;

// Flat ground with one ridge across the way north of `ridgeLatDeg`.
struct RidgeTerrain : TerrainQuery {
    float baseFt = 0, ridgeFt = 0;
    double ridgeLatDeg = 90;
    float elevationM(double latDeg, double) const override {
        return static_cast<float>(ftToM(latDeg >= ridgeLatDeg ? ridgeFt : baseFt));
    }
    LandClass landClass(double, double) const override { return LandClass::Grass; }
    void addFlattenArea(const FlattenArea&) override {}
    void clearFlattenAreas() override {}
    void prefetch(double, double, float) override {}
    bool isDetailReady(double, double) const override { return true; }
};

// A Skyhawk in cruise with the AP in NAV and ALT, high and far from everything: 8x is allowed.
struct Cruise {
    AircraftState s;
    AutopilotState ap;
    NavState nav;
    FlightPlan plan;
    RidgeTerrain terrain;
    ActionState actions;
    TimeScaleInputs in;
    TimeScale ts;

    Cruise() {
        s.valid = true;
        s.latDeg = 44;
        s.lonDeg = -123;
        s.altMslFt = 8000;
        s.altAglFt = 8000;
        s.gsKt = 110;
        s.trackTrueRad = 0;
        ap.apEngaged = true;
        ap.latActive = LatMode::Nav;
        ap.vertActive = VertMode::Alt;
        in.frameDtS = kFrameS;
    }
    TimeScaleResult frame() {
        in.aircraft = &s;
        in.ap = &ap;
        in.nav = &nav;
        in.plan = plan.legs.empty() ? nullptr : &plan;
        in.terrain = &terrain;
        in.actions = &actions;
        return ts.update(in);
    }
    TimeScaleResult press() {
        actions.pressed[static_cast<int>(Action::TimeScaleCycle)] = true;
        const TimeScaleResult r = frame();
        actions.pressed[static_cast<int>(Action::TimeScaleCycle)] = false;
        return r;
    }
    // Presses until the scale is `scale`.
    void go(int scale) {
        for (int i = 0; i < 4 && ts.scale() != scale; ++i) press();
        REQUIRE(ts.scale() == scale);
    }
};

std::string text(const TimeScaleResult& r) {
    return r.message ? r.message : "";
}

// From 8x: `change` drops the scale to `scale` in that very frame, says why once, and the scale
// does not come back when the cause is gone.
void checkDrop(const char* message, int scale, const std::function<void(Cruise&)>& change) {
    CAPTURE(message);
    Cruise c;
    c.go(8);
    const Cruise before = c;
    change(c);
    TimeScaleResult r = c.frame();
    CHECK(r.scale == scale);
    CHECK(r.allowed == scale);
    CHECK(text(r) == message);
    r = c.frame();
    CHECK(text(r).empty());  // once
    c.s = before.s;
    c.ap = before.ap;
    c.nav = before.nav;
    c.plan = before.plan;
    c.terrain = before.terrain;
    c.actions = before.actions;
    c.in = before.in;
    for (int i = 0; i < 600; ++i) r = c.frame();
    CHECK(r.allowed == 8);
    CHECK(r.scale == scale);
    CHECK(text(r).empty());
}

// Presses are refused with `message` (and leave the scale at 1x) while the scale may not leave 1x.
void checkOnly1x(const char* message, const std::function<void(Cruise&)>& change) {
    CAPTURE(message);
    Cruise c;
    change(c);
    TimeScaleResult r = c.frame();
    CHECK(r.allowed == 1);
    CHECK(text(r).empty());  // nothing dropped, nothing to say
    r = c.press();
    CHECK(r.scale == 1);
    CHECK(text(r) == message);
    checkDrop(message, 1, change);
}

// From 1x the presses reach `top`, and the next one goes back to 1x and says why.
void checkTop(int top, const char* message, const std::function<void(Cruise&)>& change) {
    CAPTURE(message);
    Cruise c;
    change(c);
    c.frame();
    for (int scale = 2; scale <= top; scale *= 2) {
        const TimeScaleResult r = c.press();
        CHECK(r.scale == scale);
        CHECK(text(r).empty());
    }
    const TimeScaleResult r = c.press();
    CHECK(r.scale == 1);
    CHECK(text(r) == message);
}

void press(Cruise& c, Action a) {
    c.actions.pressed[static_cast<int>(a)] = true;
}
void move(Cruise& c, Axis a, float x) {
    c.actions.axis[static_cast<int>(a)] = x;
}

Leg legTo(const char* ident, double latDeg, double lonDeg) {
    Leg l;
    l.type = LegType::TF;
    l.to.ident = ident;
    l.to.latDeg = latDeg;
    l.to.lonDeg = lonDeg;
    return l;
}

// KPDX (far north) to KOTH, `distNm` south of the aircraft; with an approach, whose first fix is
// `approachNm` south, and a missed approach that ends back at the aircraft.
void setPlan(Cruise& c, double destNm, double approachNm = -1) {
    const double lat = c.s.latDeg, lon = c.s.lonDeg;
    c.plan = FlightPlan{};
    c.plan.originIdent = "KPDX";
    c.plan.destIdent = "KOTH";
    c.plan.legs.push_back(legTo("KPDX", lat + 1.5, lon));
    c.plan.legs.push_back(legTo("CVO", lat + 1.0, lon));
    c.plan.activeLeg = c.nav.activeLegIndex = 1;
    if (approachNm >= 0) {
        c.plan.approachStartLeg = 2;
        c.plan.legs.push_back(legTo("EMIRE", lat - approachNm / 60.0, lon));
    }
    c.plan.legs.push_back(legTo("KOTH", lat - destNm / 60.0, lon));
    if (approachNm >= 0) {
        Leg missed = legTo("HOLD", lat, lon);
        missed.missedApproach = true;
        c.plan.legs.push_back(missed);
    }
}

}  // namespace

TEST_CASE("time scale: presses cycle 1x, 2x, 4x, 8x, 1x and nothing else speeds it up") {
    Cruise c;
    TimeScaleResult r = c.frame();
    CHECK(r.scale == 1);
    CHECK(r.allowed == 8);
    for (int expected : {2, 4, 8, 1, 2}) {
        r = c.press();
        CHECK(r.scale == expected);
        CHECK(text(r).empty());
        r = c.frame();
        CHECK(r.scale == expected);  // stays
    }
}

TEST_CASE("time scale: warnings, failures and pausing drop it to 1x at once") {
    checkOnly1x("1X: CRASH", [](Cruise& c) { c.s.crashed = true; });
    checkOnly1x("1X: GPWS", [](Cruise& c) { c.in.gpwsWarning = true; });
    checkOnly1x("1X: STALL", [](Cruise& c) { c.in.stallWarning = true; });
    checkOnly1x("1X: OVERSPEED", [](Cruise& c) { c.in.overspeed = true; });
    checkOnly1x("1X: ROUTE CHANGED", [](Cruise& c) { c.in.undoOpen = true; });
    checkDrop("1X: PAUSED", 1, [](Cruise& c) { c.in.paused = true; });
    // First match wins.
    checkDrop("1X: GPWS", 1, [](Cruise& c) {
        c.in.gpwsWarning = c.in.stallWarning = true;
        c.s.altAglFt = 500;
    });
}

TEST_CASE("time scale: the AP or the A/T going off drops it to 1x, then 2x is the most") {
    Cruise c;
    c.ap.atEngaged = true;
    c.go(8);
    c.ap.atEngaged = false;
    TimeScaleResult r = c.frame();
    CHECK(r.scale == 1);
    CHECK(text(r) == "1X: A/T OFF");
    CHECK(c.frame().allowed == 8);  // the AP still flies: up to the player again
    c.go(4);
    c.ap.apEngaged = false;
    r = c.frame();
    CHECK(r.scale == 1);  // not 2x: the player has to have the aircraft first
    CHECK(text(r) == "1X: AP OFF");
    CHECK(c.frame().allowed == 2);
    CHECK(c.press().scale == 2);
    r = c.press();
    CHECK(r.scale == 1);
    CHECK(text(r) == "1X: AP OFF");
}

TEST_CASE("time scale: pilot inputs drop it to 1x, sticks and trim only with the AP off") {
    // At any time.
    checkOnly1x("1X: BRAKES", [](Cruise& c) { press(c, Action::Brakes); });
    checkOnly1x("1X: BRAKES", [](Cruise& c) { press(c, Action::ParkingBrake); });
    checkOnly1x("1X: SPEEDBRAKE", [](Cruise& c) { press(c, Action::SpeedbrakeCycle); });
    checkOnly1x("1X: GEAR", [](Cruise& c) { press(c, Action::GearToggle); });
    checkOnly1x("1X: FLAPS", [](Cruise& c) { press(c, Action::FlapsUp); });
    checkOnly1x("1X: FLAPS", [](Cruise& c) { press(c, Action::FlapsDown); });
    checkOnly1x("1X: THROTTLE", [](Cruise& c) { move(c, Axis::ThrottleRate, -0.05f); });

    struct Input {
        const char* message;
        std::function<void(Cruise&)> apply;
    };
    const Input inputs[] = {
        {"1X: STICK", [](Cruise& c) { move(c, Axis::Pitch, 0.01f); }},
        {"1X: STICK", [](Cruise& c) { move(c, Axis::Roll, -0.01f); }},
        {"1X: RUDDER", [](Cruise& c) { move(c, Axis::Rudder, 0.01f); }},
        {"1X: TRIM", [](Cruise& c) { press(c, Action::TrimNoseUp); }},
        {"1X: TRIM", [](Cruise& c) { press(c, Action::TrimNoseDown); }},
        {"1X: TRIM", [](Cruise& c) { press(c, Action::RudderTrimLeft); }},
        {"1X: TRIM", [](Cruise& c) { press(c, Action::RudderTrimRight); }},
    };
    for (const Input& i : inputs) {
        CAPTURE(i.message);
        Cruise hand;
        hand.ap = AutopilotState{};
        hand.go(2);
        i.apply(hand);
        const TimeScaleResult r = hand.frame();
        CHECK(r.scale == 1);
        CHECK(text(r) == i.message);
        Cruise coupled;  // the AP flies: a nudge is not a takeover (a real one disconnects it)
        coupled.go(8);
        i.apply(coupled);
        CHECK(coupled.frame().scale == 8);
    }
    // Looking around, the HUD and the AP buttons do not touch it.
    Cruise c;
    c.go(8);
    move(c, Axis::LookYaw, 1);
    move(c, Axis::BugRate, 1);
    for (Action a : {Action::LookHold, Action::LookLeft, Action::HudDeclutter, Action::MapToggle,
                     Action::HdgBugInc, Action::AltBugDec, Action::ViewToggle, Action::BaroInc})
        press(c, a);
    CHECK(c.frame().scale == 8);
}

TEST_CASE("time scale: an absolute throttle stick counts when it moves, not where it is") {
    Cruise c;
    c.in.throttleAbsolute = true;
    move(c, Axis::ThrottleRate, 0.6f);
    c.frame();
    c.go(8);  // held at 80 % throttle
    move(c, Axis::ThrottleRate, 0.65f);
    CHECK(c.frame().scale == 8);
    move(c, Axis::ThrottleRate, 0.75f);
    const TimeScaleResult r = c.frame();
    CHECK(r.scale == 1);
    CHECK(text(r) == "1X: THROTTLE");
    CHECK(c.press().scale == 2);  // at rest again, at the new place
}

TEST_CASE("time scale: 1x only on the ground and low, higher up with the AP on") {
    checkOnly1x("1X: ON GROUND", [](Cruise& c) {
        c.s.wowAny = true;
        c.s.altAglFt = 4;
    });
    checkOnly1x("1X: BELOW 1000 FT AGL", [](Cruise& c) { c.s.altAglFt = 999; });
    checkOnly1x("1X: BELOW 2500 FT AGL", [](Cruise& c) { c.s.altAglFt = 2499; });
    checkTop(4, "1X: TERRAIN", [](Cruise& c) { c.s.altMslFt = c.s.altAglFt = 2500; });
    checkTop(2, "1X: AP OFF", [](Cruise& c) {
        c.s.altMslFt = c.s.altAglFt = 1000;
        c.ap = AutopilotState{};
    });
}

TEST_CASE("time scale: 1x near the destination and near the start of the approach") {
    checkOnly1x("1X: NEAR KOTH", [](Cruise& c) { setPlan(c, 9.9); });
    checkOnly1x("1X: NEAR APPROACH", [](Cruise& c) { setPlan(c, 25, 9.9); });
    checkTop(8, "", [](Cruise& c) { setPlan(c, 10.1); });
    // The missed approach ends at the aircraft: it is not the destination.
    checkTop(8, "", [](Cruise& c) { setPlan(c, 25, 10.1); });

    Cruise c;
    setPlan(c, 25, 12);
    PlanProximity p = planProximity(c.plan, c.s.latDeg, c.s.lonDeg);
    CHECK(p.distToDestNm == doctest::Approx(25).epsilon(0.01));
    CHECK(p.distToApproachNm == doctest::Approx(12).epsilon(0.01));
    CHECK(std::string(p.destIdent) == "KOTH");
    c.plan.destIdent.clear();  // a direct-to without an airport: the last fix
    CHECK(std::string(planProximity(c.plan, 0, 0).destIdent) == "KOTH");
    p = planProximity(FlightPlan{}, 44, -123);
    CHECK(p.distToDestNm < 0);
    CHECK(p.distToApproachNm < 0);
}

TEST_CASE("time scale: on an approach leg only with the AP in APR") {
    auto onApproach = [](Cruise& c) {
        setPlan(c, 40, 15);  // a long transition: past its first fix, still far out
        c.nav.activeLegIndex = 3;
        c.nav.phase = NavPhase::Approach;
        std::snprintf(c.nav.approachName, sizeof c.nav.approachName, "ILS 05");
    };
    checkOnly1x("1X: ON APPROACH", onApproach);
    checkOnly1x("1X: ON APPROACH", [&](Cruise& c) {
        onApproach(c);
        c.ap.latActive = LatMode::Hdg;
    });
    checkTop(8, "", [&](Cruise& c) {
        onApproach(c);
        c.ap.latArmed = LatMode::Loc;
        c.ap.vertArmed = VertMode::Gs;
    });
    checkTop(8, "", [&](Cruise& c) {
        onApproach(c);
        c.ap.latActive = LatMode::Loc;
        c.ap.vertActive = VertMode::Gs;
    });
    // APR on an approach without a localizer is NAV (Autopilot::selectApr).
    checkTop(8, "", [&](Cruise& c) {
        onApproach(c);
        std::snprintf(c.nav.approachName, sizeof c.nav.approachName, "RNAV 05");
    });
    checkOnly1x("1X: ON APPROACH", [&](Cruise& c) {
        onApproach(c);
        std::snprintf(c.nav.approachName, sizeof c.nav.approachName, "RNAV 05");
        c.ap.latActive = LatMode::Hdg;
    });
}

TEST_CASE("time scale: 8x needs a lateral and a vertical AP mode") {
    for (LatMode lat : {LatMode::Hdg, LatMode::Nav, LatMode::Loc})
        for (VertMode vert :
             {VertMode::Alt, VertMode::AltCapture, VertMode::Vs, VertMode::Flc, VertMode::Gs})
            checkTop(8, "", [&](Cruise& c) {
                c.ap.latActive = lat;
                c.ap.vertActive = vert;
            });
    checkTop(4, "1X: AP MODE", [](Cruise& c) { c.ap.latActive = LatMode::Roll; });
    checkTop(4, "1X: AP MODE", [](Cruise& c) { c.ap.vertActive = VertMode::Pitch; });
    checkTop(4, "1X: AP MODE", [](Cruise& c) { c.ap.vertActive = VertMode::Ga; });
    checkDrop("4X: AP MODE", 4, [](Cruise& c) { c.ap.vertActive = VertMode::Pitch; });
    // The flight director alone does not fly.
    checkTop(2, "1X: AP OFF", [](Cruise& c) {
        c.ap.apEngaged = false;
        c.ap.fdOn = true;
    });
}

TEST_CASE("time scale: 8x needs 5,000 ft AGL or 3,000 ft above the highest terrain ahead") {
    auto at4500 = [](Cruise& c) { c.s.altMslFt = c.s.altAglFt = 4500; };
    checkTop(8, "", at4500);  // flat ground
    auto ridge = [&](double aheadNm, float ridgeFt) {
        return [=](Cruise& c) {
            at4500(c);
            c.terrain.ridgeLatDeg = c.s.latDeg + aheadNm / 60.0;
            c.terrain.ridgeFt = ridgeFt;
        };
    };
    checkTop(8, "", ridge(5, 1400));
    checkTop(4, "1X: TERRAIN", ridge(5, 1600));
    checkDrop("4X: TERRAIN", 4, ridge(5, 1600));
    checkTop(8, "", ridge(kTimeScaleTerrainAheadNm + 1, 4000));  // not there yet
    checkTop(8, "", [&](Cruise& c) {                             // behind: flying away from it
        ridge(5, 1600)(c);
        c.s.trackTrueRad = static_cast<float>(degToRad(180.0));
    });
    checkTop(8, "", [&](Cruise& c) {  // high above the ground here is enough
        ridge(5, 4000)(c);
        c.s.altAglFt = 5000;
        c.s.altMslFt = 5000;
    });
}

TEST_CASE("time scale: ground speed x scale stays within 2,000 kt") {
    auto at = [](float gsKt) { return [gsKt](Cruise& c) { c.s.gsKt = gsKt; }; };
    checkTop(8, "", at(250));
    checkTop(4, "1X: GROUND SPEED", at(251));
    checkTop(4, "1X: GROUND SPEED", at(440));  // a 737 in cruise
    checkTop(4, "1X: GROUND SPEED", at(500));
    checkTop(2, "1X: GROUND SPEED", at(501));
    checkDrop("4X: GROUND SPEED", 4, at(260));
    // Without the AP the 2x limit is the lower one.
    checkTop(2, "1X: AP OFF", [](Cruise& c) {
        c.s.gsKt = 440;
        c.ap = AutopilotState{};
    });
}

TEST_CASE("time scale: slow frames step it down by one and it stays down") {
    Cruise c;
    c.go(8);
    c.in.frameDtS = 0.030;
    auto run = [&](double wallS) {
        std::string messages;
        for (double t = 0; t < wallS - 1e-9; t += c.in.frameDtS) messages += text(c.frame());
        return messages;
    };
    CHECK(run(1.95).empty());
    CHECK(c.ts.scale() == 8);
    CHECK(run(0.09) == "4X: FRAME RATE");
    CHECK(c.ts.scale() == 4);
    CHECK(run(1.95).empty());  // two more seconds for the next step
    CHECK(run(0.09) == "2X: FRAME RATE");
    c.in.frameDtS = 0.028;  // not above it
    CHECK(run(10).empty());
    CHECK(c.ts.scale() == 2);
    c.in.frameDtS = kFrameS;
    CHECK(run(10).empty());
    CHECK(c.ts.scale() == 2);     // nothing climbs back by itself
    CHECK(c.press().scale == 4);  // the player may

    // One fast frame restarts the clock, and one long hitch is not a slow frame rate.
    c.in.frameDtS = 0.030;
    run(1.8);
    c.in.frameDtS = 0.016;
    run(0.016);
    c.in.frameDtS = 0.030;
    CHECK(run(1.8).empty());
    c.in.frameDtS = kFrameS;
    c.frame();
    c.in.frameDtS = 5.0;
    CHECK(text(c.frame()).empty());
    CHECK(c.ts.scale() == 4);
}

TEST_CASE("time scale: drop() is the hook for alerts from outside the rules") {
    Cruise c;
    c.ts.drop("TRAFFIC");  // at 1x: nothing to drop, nothing to say
    CHECK(text(c.frame()).empty());
    c.go(8);
    c.ts.drop("LOW FUEL");
    CHECK(c.ts.scale() == 1);
    TimeScaleResult r = c.press();  // the alert wins over a press in the same frame
    CHECK(r.scale == 1);
    CHECK(text(r) == "1X: LOW FUEL");
    r = c.frame();
    CHECK(r.scale == 1);
    CHECK(text(r).empty());
    CHECK(c.press().scale == 2);
    // A long reason is cut to a message line.
    c.ts.drop("A VERY LONG REASON THAT DOES NOT FIT A LINE");
    r = c.frame();
    CHECK(text(r).size() < sizeof(Message::text));
    c.go(4);
    c.ts.reset();
    CHECK(c.ts.scale() == 1);
}

// ---------------------------------------------------------------------------------------------
// The simulation
// ---------------------------------------------------------------------------------------------

namespace {

// Every field that a step integrates or derives, compared exactly.
bool sameState(const AircraftState& a, const AircraftState& b) {
    bool same = a.simTimeS == b.simTimeS && a.latDeg == b.latDeg && a.lonDeg == b.lonDeg &&
                a.altMslFt == b.altMslFt && a.altAglFt == b.altAglFt && a.rollRad == b.rollRad &&
                a.pitchRad == b.pitchRad && a.headingTrueRad == b.headingTrueRad &&
                a.pRadps == b.pRadps && a.qRadps == b.qRadps && a.rRadps == b.rRadps &&
                a.iasKt == b.iasKt && a.tasKt == b.tasKt && a.alphaDeg == b.alphaDeg &&
                a.betaDeg == b.betaDeg && a.vsFpm == b.vsFpm && a.nzG == b.nzG &&
                a.gsKt == b.gsKt && a.trackTrueRad == b.trackTrueRad &&
                a.velNorthMps == b.velNorthMps && a.velEastMps == b.velEastMps &&
                a.velDownMps == b.velDownMps && a.elevTrimNorm == b.elevTrimNorm &&
                a.fuelTotalLbs == b.fuelTotalLbs && a.windKt == b.windKt;
    for (int i = 0; i < kMaxEngines; ++i)
        same = same && a.engines[i].rpm == b.engines[i].rpm &&
               a.engines[i].thrustLbf == b.engines[i].thrustLbf;
    return same;
}

}  // namespace

TEST_CASE("sim: time scale: 600 s of LNAV at 8x end in the same state as at 1x, bit for bit") {
    constexpr double kSimS = 600;
    AircraftState end1x;
    NavState nav1x;
    ControlInputs controls1x;
    for (int scale : {1, 8}) {
        for (int stepsPerFrame : {2, 5}) {  // 60 and 24 fps
            CAPTURE(scale);
            CAPTURE(stepsPerFrame);
            SimFixture f;
            REQUIRE_MESSAGE(f.initFile("ap_lnav_c172.ini"), f.error);
            CHECK(f.sim.timeScale() == 1);
            f.sim.setTimeScale(scale);
            const long frames = static_cast<long>(kSimS * kSimHz + 0.5) / (stepsPerFrame * scale);
            bool even = true;
            for (long i = 0; i < frames; ++i)
                even = f.sim.advance(stepsPerFrame * kSimDtS) == stepsPerFrame * scale && even;
            CHECK(even);
            const AircraftState& s = f.sim.aircraft();
            CHECK(s.simTimeS == doctest::Approx(kSimS));
            if (scale == 1 && stepsPerFrame == 2) {
                end1x = s;
                nav1x = f.sim.navState();
                controls1x = f.sim.finalControls();
                continue;
            }
            CHECK(sameState(s, end1x));
            CHECK(f.sim.navState().crossTrackNm == nav1x.crossTrackNm);
            CHECK(f.sim.navState().activeLegIndex == nav1x.activeLegIndex);
            CHECK(f.sim.finalControls().elevatorNorm == controls1x.elevatorNorm);
            CHECK(f.sim.finalControls().aileronNorm == controls1x.aileronNorm);
        }
    }
}

TEST_CASE(
    "sim: time scale: setTimeScale clamps, a long frame stays bounded, pause and init stop it") {
    SimFixture f;
    REQUIRE_MESSAGE(f.initFile("ap_lnav_c172.ini"), f.error);
    f.sim.setTimeScale(8);
    CHECK(f.sim.advance(5.0) == static_cast<int>(kMaxFrameDtS * kSimHz + 0.5) * 8);
    f.sim.setPaused(true);
    CHECK(f.sim.advance(0.1) == 0);
    f.sim.setPaused(false);
    f.sim.setTimeScale(100);
    CHECK(f.sim.timeScale() == kMaxTimeScale);
    f.sim.setTimeScale(0);
    CHECK(f.sim.timeScale() == 1);
    f.sim.setTimeScale(4);
    REQUIRE(f.initFile("ap_lnav_c172.ini"));
    CHECK(f.sim.timeScale() == 1);  // a new flight starts at normal speed
}

TEST_CASE(
    "sim: time scale: a 737 in cruise at 8x holds the route and the altitude for 30 minutes") {
    SimFixture f;
    REQUIRE_MESSAGE(f.initText("[scenario]\naircraft = 737\nairport = XTST\nrunway = 27\n"
                               "start = cruise\naltitude_ft = 33000\n"
                               "[wind]\nfrom_true_deg = 0\nspeed_kt = 40\n"),
                    f.error);
    // Three legs west with a 20 and a 25 degree turn, about 300 NM: longer than the flight.
    FlightPlan plan;
    plan.originIdent = "XTST";
    plan.legs = {legTo("XTST", 40.0, -100.0), legTo("AAAAA", 40.0, -101.6),
                 legTo("BBBBB", 40.6, -103.6), legTo("CCCCC", 40.4, -107.0)};
    plan.legs[0].type = LegType::IF;
    plan.activeLeg = 1;
    f.sim.navigator().setPlan(plan);
    f.run(0.1);  // the navigator knows the leg
    Autopilot& ap = f.sim.autopilot();
    REQUIRE(ap.engageAp(f.sim.aircraft(), f.sim.navState()));
    REQUIRE(ap.setAt(true, f.sim.aircraft()));
    ap.selectNav(f.sim.navState());
    ap.selectAltHold(f.sim.aircraft());
    const double altFt = f.sim.aircraft().altMslFt;

    f.sim.setTimeScale(8);
    const double startS = f.sim.aircraft().simTimeS;
    double maxXtkNm = 0, maxAltDevFt = 0, wallS = 0;
    int legs = 0, leg = f.sim.navState().activeLegIndex;
    while (f.sim.aircraft().simTimeS - startS < 30 * 60) {
        f.sim.advance(kFrameS);
        wallS += kFrameS;
        const NavState& n = f.sim.navState();
        if (n.activeLegIndex != leg) ++legs, leg = n.activeLegIndex;
        maxXtkNm = std::max(maxXtkNm, static_cast<double>(std::fabs(n.crossTrackNm)));
        maxAltDevFt = std::max(maxAltDevFt, std::fabs(f.sim.aircraft().altMslFt - altFt));
    }
    std::printf(
        "[U4] 737 at 8x: %.0f s wall, %d turns, max XTK %.3f NM, alt dev %.0f ft, GS %.0f\n", wallS,
        legs, maxXtkNm, maxAltDevFt, f.sim.aircraft().gsKt);
    CHECK(wallS == doctest::Approx(30 * 60 / 8.0).epsilon(0.001));
    CHECK(legs == 2);
    CHECK(maxXtkNm < 0.3);
    CHECK(maxAltDevFt < 100.0);
    CHECK(f.sim.autopilotState().apEngaged);
    CHECK(f.sim.autopilotState().latActive == LatMode::Nav);
}

TEST_CASE("sim: time scale: a plan edit made at 8x can still be undone for ten real seconds") {
    SimFixture f;
    REQUIRE_MESSAGE(f.initFile("ap_lnav_c172.ini"), f.error);
    Navigator& nav = f.sim.navigator();
    const size_t legs = nav.plan().legs.size();
    REQUIRE(legs > 3);
    AircraftState high;  // the rules see a cruise where 8x is allowed; the simulation is real
    AutopilotState ap;
    ap.apEngaged = true;
    ap.latActive = LatMode::Nav;
    ap.vertActive = VertMode::Alt;
    high.valid = true;
    high.altMslFt = high.altAglFt = 8000;
    high.gsKt = 110;
    TimeScale ts;
    ActionState actions;
    std::string message;
    auto frame = [&](bool pressed) {
        actions.pressed[static_cast<int>(Action::TimeScaleCycle)] = pressed;
        TimeScaleInputs in;
        in.aircraft = &high;
        in.ap = &ap;
        in.nav = &f.sim.navState();
        in.actions = &actions;
        in.undoOpen = nav.undoAvailable(f.sim.aircraft().simTimeS);
        in.frameDtS = kFrameS;
        const TimeScaleResult r = ts.update(in);
        if (r.message) message = r.message;
        f.sim.setTimeScale(r.scale);
        f.sim.advance(kFrameS);
    };
    for (int i = 0; i < 3; ++i) frame(true);
    for (int i = 0; i < 60; ++i) frame(false);
    REQUIRE(f.sim.timeScale() == 8);

    PlanEditResult edit;  // a destructive edit, like CLEAR ROUTE
    edit.ok = edit.destructive = true;
    edit.undoLabel = "ROUTE REPLACED";
    edit.plan = nav.plan();
    edit.plan.legs.resize(2);
    REQUIRE(nav.applyEdit(edit, f.sim.aircraft().simTimeS));
    REQUIRE(nav.plan().legs.size() == 2);
    for (int i = 0; i < 9 * 60; ++i) frame(false);  // 9 s of the player's time
    CHECK(message == "1X: ROUTE CHANGED");
    CHECK(f.sim.timeScale() == 1);
    REQUIRE(nav.undoAvailable(f.sim.aircraft().simTimeS));
    CHECK(nav.undo(f.sim.aircraft().simTimeS) == "ROUTE REPLACED");
    CHECK(nav.plan().legs.size() == legs);
    frame(true);
    CHECK(f.sim.timeScale() == 2);  // and on
}

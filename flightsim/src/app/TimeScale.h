#pragma once
// U4: the rules of time acceleration (L2 + X: 1x, 2x, 4x, 8x). Pure logic, no allocation: the app
// fills TimeScaleInputs once per frame before Simulation::advance, sets the simulation to the scale
// that comes back and posts the message. Handing the aircraft back at 1x at the right moment is the
// point; the player only ever speeds it up.
//
// update() finds the highest scale allowed now (first match wins, for the reason too):
//  1. 1x at once: a crash, pausing, any GPWS warning, stall, overspeed, the AP or the A/T going
//     off, a pilot input (stick, rudder and trim with the AP off; brakes, speed brakes, gear, flaps
//     and throttle always), and a route change that can still be undone (its 10 s are sim time).
//  2. 1x only: on the ground, below 1,000 ft AGL, on an approach leg without the AP in APR, within
//     10 NM of the destination or of the start of the approach, below 2,500 ft AGL with the AP on.
//  3. The lowest of: 2x without the AP; ground speed x scale <= 2,000 kt; 4x unless the AP holds a
//     lateral mode (HDG, NAV, LOC) and a vertical one (ALT, VS, FLC, GS); 4x below both 5,000 ft AGL
//     and 3,000 ft above the highest terrain ahead.
// A scale above that drops to it at once ("1X: NEAR KOTH"). It also steps down by one when frames
// stay slow. Nothing climbs back by itself: that takes a press, and a press that may not go higher
// goes back to 1x and says why ("1X: AP OFF").

#include "core/Actions.h"
#include "core/AircraftState.h"
#include "core/AutopilotState.h"
#include "core/NavState.h"
#include "core/NavTypes.h"
#include "core/TerrainQuery.h"

namespace fsim {

constexpr int kMaxTimeScale = 8;                     // 1, 2, 4, 8
constexpr float kTimeScaleMinAglFt = 1000.0f;        // below: 1x only
constexpr float kTimeScaleApMinAglFt = 2500.0f;      // the same with the AP on
constexpr float kTimeScaleNearNm = 10.0f;            // of the destination or the approach's start
constexpr float kTimeScaleMaxGroundKt = 2000.0f;     // ground speed x scale (start value: tiles)
constexpr float kTimeScaleTopAglFt = 5000.0f;        // 8x: above this,
constexpr float kTimeScaleTopClearanceFt = 3000.0f;  // or this far above the highest terrain ahead
constexpr float kTimeScaleTerrainAheadNm = 10.0f;  // how far ahead (start value: 40 s at 8x, C172)
constexpr float kTimeScaleTerrainStepNm = 0.5f;    // sample spacing on the ground track
constexpr double kTimeScaleSlowFrameS = 0.028;     // frames longer than this ...
constexpr double kTimeScaleSlowHoldS = 2.0;        // ... for this long: one step down
constexpr float kTimeScaleStickDeadzoneNorm = 0.002f;  // the axes are past the dead zone already
constexpr float kTimeScaleThrottleMoveNorm = 0.1f;     // absolute throttle: a stick move this big

// Where the plan puts the aircraft, straight-line distances. -1 = the plan has none.
struct PlanProximity {
    float distToDestNm = -1;      // the last fix before the missed approach
    float distToApproachNm = -1;  // the first fix of the approach
    const char* destIdent = "";   // points into the plan
};
PlanProximity planProximity(const FlightPlan& plan, double latDeg, double lonDeg);

// The highest surface (ft MSL) from the aircraft to kTimeScaleTerrainAheadNm along its ground track.
float highestTerrainAheadFt(const TerrainQuery& terrain, const AircraftState& s);

struct TimeScaleInputs {
    const AircraftState* aircraft = nullptr;  // required, like the next two
    const AutopilotState* ap = nullptr;
    const NavState* nav = nullptr;
    const FlightPlan* plan = nullptr;       // null: no plan
    const TerrainQuery* terrain = nullptr;  // null: only the AGL rule allows 8x
    const ActionState* actions = nullptr;   // what the flight gets this frame; null: nothing
    bool throttleAbsolute = false;          // StickTuning::throttleAbsolute
    bool gpwsWarning = false, stallWarning = false, overspeed = false;
    bool undoOpen = false;  // Navigator::undoAvailable
    bool paused = false;    // a menu is open (the map is not a pause)
    double frameDtS = 0;    // wall time of the last frame
};

struct TimeScaleResult {
    int scale = 1;    // for Simulation::setTimeScale
    int allowed = 1;  // the highest scale allowed now
    const char* message =
        nullptr;  // "1X: NEAR KOTH" once per drop or refused press; valid until the
                  // next call
};

class TimeScale {
public:
    // Once per frame, before Simulation::advance.
    TimeScaleResult update(const TimeScaleInputs& in);
    // Back to 1x now, from outside the rules (LOW FUEL, a traffic alert, a radio call). The message
    // ("1X: <reason>") comes with the next update(); nothing happens at 1x.
    void drop(const char* reason);
    void reset();  // a new flight
    int scale() const { return scale_; }

private:
    struct Limit {
        int maxScale = kMaxTimeScale;
        char reason[24] = {0};
    };
    Limit limitFor(const TimeScaleInputs& in) const;
    const char* pilotInput(const TimeScaleInputs& in) const;
    void say(const char* reason);

    int scale_ = 1;
    double slowS_ = 0;
    bool apWasOn_ = false, atWasOn_ = false;
    float throttleRefNorm_ = 0;  // absolute throttle: where the stick was at the last move
    bool dropped_ = false;       // drop() since the last update()
    char message_[32] = {0};     // fits a Message
};

}  // namespace fsim

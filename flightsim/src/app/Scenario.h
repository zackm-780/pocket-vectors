#pragma once
// Scenario files (ARCHITECTURE section 9): aircraft, airport/runway, start type, wind, scripted
// control inputs and autopilot settings. Used by the headless runs, tests and screenshots.

#include <optional>
#include <string>
#include <vector>

#include "app/ResumeState.h"  // U5
#include "core/AircraftProfile.h"
#include "core/ControlInputs.h"
#include "core/NavDatabase.h"
#include "sim/FlightModel.h"
#include "traffic/AirportFlow.h"   // A5
#include "traffic/TrafficTypes.h"  // A1
#include "world/CloudsLogic.h"     // W7
#include "world/Weather.h"         // X1

namespace fsim {

enum class ScriptCommand {
    Throttle,      // 0..1, all engines
    Elevator,      // -1..1, +1 = nose up
    Aileron,       // -1..1, +1 = roll right
    Rudder,        // -1..1, +1 = yaw right
    Steering,      // -1..1 nosewheel
    Brakes,        // 0..1, both wheel brakes
    ParkingBrake,  // 0 / 1
    Flaps,         // profile detent index
    Gear,          // 0 = up, 1 = down
    Trim,          // elevator trim, -1..1
    Mixture,       // 0..1
    Speedbrake,    // 0..1
    SpeedbrakeArm  // F10: 1 = arm, 0 = disarm
};

struct ScriptEvent {
    double timeS = 0;
    ScriptCommand command = ScriptCommand::Throttle;
    float value = 0;
};

struct Scenario {
    std::string aircraftId = "c172p";
    std::string airportIdent = "XTST";
    std::string runwayIdent = "27";
    std::string startKind = "runway";  // runway | final | cruise
    double distanceNm = 6;             // final only
    double altitudeFt = 0;             // cruise only (0 = profile cruise altitude)
    // Headless runs stop when the aircraft descends through this height (ft AGL), 0 = never. Keeps
    // coupled-approach demos from flying the hands-off landing after the AP disconnect (I1).
    float endAglFt = 0;
    std::string timeUtc;  // ISO "YYYY-MM-DDTHH:MM:SS" UTC; drives the sun (W4)
    // U1: [scenario] quick_flight = true (QUICK FLIGHT): route overlay and mini nav on for this
    // flight only, and the last aircraft setting is left alone.
    bool quickFlight = false;
    // U6: [scenario] challenge = <id>: the flight is a challenge (app/Challenge).
    std::string challengeId;
    float windFromTrueDeg = 0, windSpeedKt = 0;
    // X1: [weather] keys plus the [wind] keys when present (unset = METAR file, then default).
    // S3: [weather] precip = none | light rain | heavy snow | ... (light, moderate or heavy).
    world::WeatherSetup weather;
    // W7: [clouds] layer1..layer3 = "OVC 1500 3500" (cover, base and top ft above the field) or
    // clear = true. Without the section the clouds setting and the METAR decide.
    world::CloudSetup clouds;
    // A1: [traffic] density = off|light|normal, seed, and ac1..ac12 = "type, lat, lon, ft MSL,
    // true track, kt, seconds"; A3: acN_hold = 1 for one that never gives way to the player.
    // Without the section a headless run has no traffic.
    traffic::TrafficSetup traffic;
    // A5: [traffic] runway_flow = "<airport> <runway> <arrivals 0..4>" (commas work too): that
    // airport is in use, on that runway for the first 10 minutes, with arrivals waiting on final.
    std::optional<traffic::FlowRequest> runwayFlow;
    std::vector<ScriptEvent> inputs;  // sorted by time

    // N5: optional navigation setup. `plan` is an .fms file (resolved like --scenario paths),
    // `approach` an approach id ("I27", "R28L", "VIS09") loaded into that plan, or, without a
    // plan, a one-approach plan at the scenario's airport.
    std::string planPath, approachId;
    // N8: [scenario] approach_transition = the approach transition by name ("VECTORS" = none).
    std::string approachTransition;
    // F6: [scenario] fuel = default | full | auto | NN% | pounds (sim/FuelPlan.h).
    std::string fuel;
    // W8c: [scenario] lat_deg / lon_deg (both) and heading_true_deg override the start position
    // and heading of a runway (on the ground) or cruise start, e.g. on an apron.
    bool hasStartPosition = false, hasStartHeading = false;
    double startLatDeg = 0, startLonDeg = 0;
    float startHeadingTrueDeg = 0;

    // [autopilot] section; applied by the autopilot once N6 lands. Kept so scenarios are final.
    std::vector<std::string> apEngage;
    float hdgBugMagDeg = 0, altBugFt = 0;
    bool hasHdgBug = false, hasAltBug = false;
    float vsBugFpm = 0, spdBugKt = 0;  // N6: optional vs_bug_fpm / spd_bug_kt
    bool hasVsBug = false, hasSpdBug = false;

    // U3: [conditions] time, weather, wind, wind_from: the choices made on NEW FLIGHT (words from
    // ui/FlightConditions, empty = not chosen). Only remembered here: what flies is time_utc,
    // [weather] and [clouds], which FlightConditions fills from them.
    struct ConditionWords {
        std::string time, weather, wind, windFrom;
    };
    ConditionWords conditions;

    // U5: [resume] (conf/resume.ini only): start here instead, as the flight was left. Everything
    // above stays the flight's original start.
    std::optional<ResumeState> resume;
};

bool parseScenario(const std::string& iniText, Scenario& out, std::string& error);
bool loadScenario(const std::string& path, Scenario& out, std::string& error);

// Turns a scenario + nav database + aircraft profile into a concrete start condition.
bool resolveStart(const Scenario& scenario, const NavDatabase& nav, const AircraftProfile& profile,
                  StartCondition& out, std::string& error);

// Applies timeline events to a persistent ControlInputs as simulation time passes.
class ScriptedInputs {
public:
    void setEvents(std::vector<ScriptEvent> events);
    void reset() { next_ = 0; }
    // Applies every event with timeS <= simTimeS that has not been applied yet.
    void apply(double simTimeS, int engineCount, ControlInputs& controls);

private:
    std::vector<ScriptEvent> events_;
    size_t next_ = 0;
};

}  // namespace fsim

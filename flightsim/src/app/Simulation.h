#pragma once
// The headless-capable part of the app: scenario -> start condition -> fixed-step loop of
// pilot controls -> autopilot -> flight model -> nav (ARCHITECTURE section 3). Owns no window or
// GL, so tests and --headless runs use it directly.

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "app/Scenario.h"
#include "app/SpawnGate.h"  // F3
#include "app/Trace.h"
#include "autopilot/Autopilot.h"  // N6
#include "core/AircraftProfile.h"
#include "core/AircraftState.h"
#include "core/ControlInputs.h"
#include "core/NavDatabase.h"
#include "core/Paths.h"
#include "core/TerrainQuery.h"
#include "nav/Navigator.h"  // N5
#include "sim/FlightModel.h"
#include "sim/SpeedbrakeArm.h"      // F10
#include "traffic/AirportFlow.h"    // A5
#include "traffic/Collision.h"      // A3
#include "traffic/Conflict.h"       // A3
#include "traffic/RadioQueue.h"     // A7
#include "traffic/TrafficSystem.h"  // A1
#include "world/LandmarkMesh.h"     // W9b
#include "world/Weather.h"          // X1

namespace fsim {

class Simulation {
public:
    Simulation(const Paths& paths, const NavDatabase& nav, TerrainQuery& terrain);

    // Loads the aircraft profile, resolves the start and starts the flight model.
    // aircraftOverride (from --aircraft) wins over the scenario's aircraft when non-empty.
    bool init(const Scenario& scenario, const std::string& aircraftOverride, std::string& error);

    bool openTrace(const std::string& path) { return trace_.open(path); }

    // F3: spawn gating. init() prefetches terrain around the start (and the landing runway) and
    // waits, up to the timeout, until the finest detail there is resident. The pump integrates
    // finished tiles (TerrainService::update); without one init() does not wait.
    void setTerrainPump(TerrainPump pump) { terrainPump_ = std::move(pump); }
    void setSpawnGateTimeoutS(double timeoutS) { spawnTimeoutS_ = timeoutS; }
    const SpawnGateResult& spawnGate() const { return spawnGate_; }  // outcome of the last init()

    // X1: weather. Options (settings) apply to the next init(); the conditions are resolved there
    // from the scenario, a METAR file for its airport and the options.
    void setWeatherOptions(const world::WeatherOptions& o) { weatherOptions_ = o; }
    const world::Weather& weather() const { return weather_; }
    // W7: the METAR the last init() used (clouds), nullptr when there was none.
    const world::Metar* metar() const { return haveMetar_ ? &metar_ : nullptr; }
    // X1: the pilot's altimeter setting. setAltimeterSettingHpa clamps to 900..1100 hPa;
    // stepAltimeter moves it by `steps` of 0.01 inHg (inHg = true) or 1 hPa, snapping to the grid.
    float altimeterSettingHpa() const { return altimeterSettingHpa_; }
    void setAltimeterSettingHpa(float hpa);
    void stepAltimeter(int steps, bool inHg);

    // W9b: the obstacles the player can fly into: those of `kinds`, as they are drawn. db must
    // outlive the simulation; set it again after it changes. nullptr: nothing is solid.
    void setObstacles(const world::ObstacleDb* db,
                      world::LandmarkKinds kinds = world::kAllLandmarks) {
        solidLandmarks_.configure(db, kinds);
    }

    // A1: traffic. The defaults (the TRAFFIC setting, a new seed) stand for what the scenario does
    // not say, from the next init() on. Without them there is none.
    void setTrafficDefaults(traffic::TrafficDensity density, std::uint32_t seed) {
        trafficDefault_ = density;
        trafficSeedDefault_ = seed;
    }
    // The setting changed in flight: a jump to the new density, unless the scenario has one of its
    // own. True when the pool was filled again.
    bool setTrafficDensity(traffic::TrafficDensity density);
    const traffic::TrafficSystem& traffic() const { return traffic_; }
    const traffic::AirportFlow& airportFlow() const { return flow_; }  // A5
    // A3: the TRAFFIC alert, brought up to date at each traffic tick.
    const traffic::TrafficAlert& trafficAlert() const { return trafficAlert_; }
    // A7: what is said on the radio, brought up to date at each traffic tick. Off until set.
    void setRadioChatter(traffic::RadioChatter chatter) { radio_.setChatter(chatter); }
    void setRadioQuiet(bool gpwsTalks) { radioQuiet_ = gpwsTalks; }  // until the next call
    // A8: how long a call takes to say (audio/RadioSpeech.h); nullptr: the length of its text.
    void setRadioTalkTime(traffic::RadioTalkTime* talkTime) { radio_.setTalkTime(talkTime); }
    const traffic::Radio& radio() const { return radio_; }
    // A9: what the player says to the tower, and who the player is on the radio: "N4152B" is
    // SKYHAWK 52B in a c172p. Set it before a flight starts.
    void callTower(traffic::PlayerCall call) { radio_.call(call); }
    void setRegistration(std::string_view registration) { registration_ = registration; }
    const traffic::RadioExchange* radioCall() const {  // nullptr: nothing on the screen
        return model_.state().crashed ? nullptr : radio_.shown();
    }
    // Where the present moment lies between the last two traffic ticks, 0..1, for drawing.
    double trafficAlpha() const;
    // How often the pool was filled afresh; the traffic counters start again each time.
    unsigned trafficResets() const { return trafficResets_; }
    // The longest traffic tick (wall time) since this was last asked.
    double takeTrafficTickMaxUs();

    // Advance by wall-clock time using the fixed-step accumulator; returns steps executed.
    int advance(double wallDtS);
    // U4: simulated seconds per wall second in advance() (1..kMaxTimeScale; init() sets 1). Only the
    // number of fixed steps changes. app/TimeScale decides what is allowed.
    void setTimeScale(int scale);
    int timeScale() const { return timeScale_; }
    // Exactly one fixed step.
    void stepOnce();

    // Persistent pilot controls: the keyboard/gamepad layer edits these between frames, and
    // scripted scenario events edit them as simulation time passes.
    ControlInputs& pilot() { return pilot_; }
    const ControlInputs& pilot() const { return pilot_; }
    const ControlInputs& finalControls() const { return final_; }
    void setPaused(bool paused) { paused_ = paused; }
    bool paused() const { return paused_; }

    const AircraftState& aircraft() const { return model_.state(); }
    const NavState& navState() const { return navState_; }
    const AutopilotState& autopilotState() const { return autopilot_.state(); }
    const AircraftProfile& profile() const { return profile_; }
    const StartCondition& startCondition() const { return start_; }
    const Scenario& scenario() const { return scenario_; }  // the original start: no [resume]
    // U5: what the last init() resumed from, nullptr when it started the scenario from its start.
    const ResumeState* resumedFrom() const { return resumed_ ? &*resumed_ : nullptr; }
    // U5: how the flight plan came back; LegLost: the player has to check it (HDG is flown).
    ResumePlan resumePlan() const { return resumePlan_; }
    const NavDatabase& navDb() const { return nav_; }
    TerrainQuery& terrain() { return terrain_; }
    FlightModel& flightModel() { return model_; }
    const FlightModel& flightModel() const { return model_; }
    Navigator& navigator() { return navigator_; }  // N5: plan / approach / source control
    const Navigator& navigator() const { return navigator_; }
    Autopilot& autopilot() { return autopilot_; }  // N6: the app feeds ActionState to it
    const Autopilot& autopilot() const { return autopilot_; }
    // F10: what the armed speed brakes last did ("SPEEDBRAKE DEPLOYED" / "STOWED", or nullptr)
    // and how many such events so far, so the app can post each one to its message queue once.
    const char* lastSpeedbrakeEvent() const { return speedbrakeEvent_; }
    unsigned speedbrakeEventCount() const { return speedbrakeEventCount_; }

private:
    bool initNavigation(std::string& error);  // N5
    // A1
    bool initTraffic(std::string& error);
    bool loadTraffic(std::string& why);  // the type list, read on first need
    void fillTraffic();
    void namePlayer();  // A9
    void fillFlow();    // A5: the airports in use, after traffic_.reset
    void tickTraffic();
    bool hitObstacle();  // W9b: true when this step's flight ended on one
    traffic::FlowInputs flowInputs(const traffic::PlayerView& player);
    traffic::PlayerView playerView() const;

    const Paths& paths_;
    const NavDatabase& nav_;
    TerrainQuery& terrain_;
    FlightModel model_;
    Navigator navigator_;          // N5
    Autopilot autopilot_;          // N6
    SpeedbrakeArm speedbrakeArm_;  // F10
    const char* speedbrakeEvent_ = nullptr;
    unsigned speedbrakeEventCount_ = 0;
    AircraftProfile profile_;
    Scenario scenario_;
    std::optional<ResumeState> resumed_;            // U5
    ResumePlan resumePlan_ = ResumePlan::Restored;  // U5
    StartCondition start_;
    ScriptedInputs script_;
    TraceWriter trace_;
    NavState navState_;
    ControlInputs pilot_, final_;
    double accumulatorS_ = 0;
    int timeScale_ = 1;  // U4
    double nextTraceS_ = 0;
    bool paused_ = false;
    TerrainPump terrainPump_;      // F3
    double spawnTimeoutS_ = 10.0;  // F3
    SpawnGateResult spawnGate_;    // F3
    world::Weather weather_;       // X1
    world::Metar metar_;           // W7
    bool haveMetar_ = false;
    float altimeterSettingHpa_ = 1013.25f;
    world::WeatherOptions weatherOptions_;
    // A1
    traffic::TrafficSystem traffic_;
    std::vector<traffic::TrafficType> trafficTypes_;
    traffic::Callsigns callsigns_;  // A4: loaded with the types
    traffic::TrafficDensity trafficDefault_ = traffic::TrafficDensity::Off;
    traffic::TrafficDensity trafficDensity_ = traffic::TrafficDensity::Off;  // of this flight
    std::uint32_t trafficSeedDefault_ = 1, trafficSeed_ = 1;
    int trafficSteps_ = 0;                // in which sim time advanced, since the last tick
    traffic::AircraftShape playerShape_;  // A3
    traffic::PlayerView lastPlayer_;      // A3: at the last step, for the hit test
    double hitAlpha_ = -1;                // A3: trafficAlpha() after a collision, < 0: none
    traffic::TrafficAlert trafficAlert_;  // A3
    traffic::AirportFlow flow_;           // A5
    traffic::Radio radio_;                // A7
    bool radioQuiet_ = false;             // A7: the GPWS talks
    std::string registration_;            // A9
    char playerCallSign_[traffic::kCallSignLen] = {0};  // A9: of this flight
    std::string flowDestIdent_;  // A5: the plan's destination, as looked up last
    const Airport* flowDest_ = nullptr;
    unsigned trafficResets_ = 0;
    double trafficTickMaxUs_ = 0;
    world::SolidLandmarks solidLandmarks_;  // W9b
};

}  // namespace fsim

#include "app/Simulation.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string_view>

#include "app/TimeScale.h"  // U4
#include "core/Log.h"
#include "core/SimTime.h"
#include "core/SyntheticNavDb.h"  // findRunway
#include "core/Units.h"
#include "nav/ApproachBuilder.h"  // N5
#include "nav/FlightPlan.h"       // N5
#include "nav/Procedures.h"       // N4
#include "sim/FuelPlan.h"         // F6
#include "sim/ProfileLoader.h"
#include "world/Atmosphere.h"  // A5: parseUtc

namespace fsim {
namespace {
constexpr float kSpawnPrefetchRadiusM = 5000.0f;  // F3
// U4: subtracting many steps per frame leaves rounding errors; without this a flight at 8x and
// 24 fps (40 steps per frame) runs one step less than the same flight at 1x.
constexpr double kStepSlackS = 1e-9;
// A1: sim steps in one traffic tick.
constexpr int kStepsPerTrafficTick = static_cast<int>(kSimHz * traffic::kTrafficTickS + 0.5);
}  // namespace

Simulation::Simulation(const Paths& paths, const NavDatabase& nav, TerrainQuery& terrain)
    : paths_(paths), nav_(nav), terrain_(terrain), model_(paths.asset("jsbsim")), navigator_(nav) {
    // N4: real FAA CIFP approaches (<data root>/nav/procedures/{ICAO}.proc) are listed before the
    // synthesized ones; airports without a file keep the synthesized approaches.
    navigator_.setRealApproachProvider(makeCifpApproachProvider(paths.data("nav")));
}

bool Simulation::init(const Scenario& scenario, const std::string& aircraftOverride,
                      std::string& error) {
    scenario_ = scenario;
    // U5: a [resume] section is where to start; scenario_ stays the flight's original start.
    resumed_ = std::move(scenario_.resume);
    scenario_.resume.reset();
    resumePlan_ = ResumePlan::Restored;
    if (!aircraftOverride.empty()) {
        if (scenario_.aircraftId != aircraftOverride) resumed_.reset();  // another aircraft's state
        scenario_.aircraftId = aircraftOverride;
    }

    const std::string profilePath =
        paths_.asset("assets/aircraft/" + scenario_.aircraftId + ".ini");
    if (!loadAircraftProfile(profilePath, profile_, error)) return false;
    playerShape_ = traffic::aircraftShape(profile_);  // A3
    if (!resolveStart(scenario_, nav_, profile_, start_, error)) return false;
    if (resumed_) applyResumeStart(*resumed_, profile_, start_);  // U5

    // F3: the flight model's ground is the terrain. Make the start sit on it. The runway pads
    // (flatten areas) must already be registered (W5: App does it before init()).
    const Airport* airport = nav_.findAirport(scenario_.airportIdent);
    const Runway* runway = airport ? findRunway(*airport, scenario_.runwayIdent) : nullptr;
    std::vector<SpawnPoint> gatePoints{{start_.latDeg, start_.lonDeg}};
    if (runway && start_.kind != StartCondition::Kind::Runway && !resumed_)
        gatePoints.push_back({runway->thrLatDeg, runway->thrLonDeg});  // where it will land
    spawnGate_ = waitForSpawnDetail(terrain_, gatePoints, kSpawnPrefetchRadiusM, spawnTimeoutS_,
                                    terrainPump_);
    if (spawnGate_.timedOut)
        LOG_WARN("terrain detail not ready after %.1f s; starting anyway (ground may jump)",
                 spawnGate_.waitedS);
    else if (spawnGate_.polls > 0)
        LOG_INFO("terrain detail ready after %.2f s", spawnGate_.waitedS);
    // A runway start sits on the (flattened) surface, not at the nominal field elevation.
    start_.fieldElevFt = mToFt(terrain_.elevationM(start_.latDeg, start_.lonDeg));
    if (resumed_ && !resumed_->onGround && start_.altMslFt <= start_.fieldElevFt) {  // U5
        error = "the resumed position is below the terrain";
        return false;
    }
    model_.setTerrain(&terrain_);

    {  // X1: weather. The start wind is the profile wind at the start height (F1 trims in calm
        // air and then switches it on), later steps add gusts and turbulence.
        world::Metar& metar = metar_;  // W7 keeps it for the clouds
        metar = world::Metar{};
        const bool haveMetar =
            weatherOptions_.useMetar &&
            world::loadMetarFor(paths_.data("weather"), scenario_.airportIdent, metar);
        haveMetar_ = haveMetar;
        weather_.setConditions(world::resolveWeather(scenario_.weather, weatherOptions_,
                                                     haveMetar ? &metar : nullptr,
                                                     static_cast<float>(start_.headingTrueDeg)));
        const double startAglFt = start_.kind == StartCondition::Kind::Runway
                                      ? 0.0
                                      : std::max(0.0, start_.altMslFt - start_.fieldElevFt);
        weather_.reset(startAglFt);
        weather_.meanWindAt(startAglFt, start_.windFromTrueDeg, start_.windSpeedKt);
        const world::WeatherConditions& wc = weather_.conditions();
        altimeterSettingHpa_ = resumed_ ? resumed_->altimeterSettingHpa : wc.altimeterSettingHpa;
        model_.setBaro(wc.qnhHpa, altimeterSettingHpa_);
        LOG_INFO("weather (%s): wind %03.0f/%.0f kt gust %.0f, vis %.0f m, QNH %.1f hPa",
                 wc.source.c_str(), start_.windFromTrueDeg, start_.windSpeedKt, wc.gustKt,
                 wc.hasVisibility ? wc.visibilityM : -1.0f, wc.qnhHpa);
    }

    if (!resumed_) {  // F6: fuel on board
        FuelSetting fs;
        parseFuelSetting(scenario_.fuel, fs);  // validated by the scenario parser
        start_.fuelLbs = start_.fuelFraction = 0;
        switch (fs.kind) {
        case FuelSetting::Kind::Default: break;
        case FuelSetting::Kind::Full: start_.fuelFraction = 1; break;
        case FuelSetting::Kind::Fraction: start_.fuelFraction = fs.value; break;
        case FuelSetting::Kind::Lbs: start_.fuelLbs = fs.value; break;
        case FuelSetting::Kind::Auto: {
            // Trip = the scenario plan's length; cruise TAS ~ IAS + 2 % per 1,000 ft.
            double tripNm = 0;
            if (!scenario_.planPath.empty()) {
                const PlanBuildResult r =
                    loadPlanFromFmsFile(paths_.resolveInputFile(scenario_.planPath), nav_);
                if (r.ok) tripNm = planDistNm(r.plan);
            }
            const float tasKt = profile_.cruiseKt * (1.0f + 0.02f * profile_.cruiseAltFt / 1000.0f);
            const float lbs = plannedFuelLbs(tripNm, tasKt, profile_.cruiseFuelFlowLbsHr);
            if (lbs > 0)
                start_.fuelLbs = lbs;
            else
                start_.fuelFraction = 1;  // no plan or no cruise data: full tanks
            LOG_INFO("fuel AUTO: %.0f NM trip, %.0f lb planned", tripNm, lbs);
            break;
        }
        }
    }
    if (!model_.start(profile_, start_)) {
        error = "flight model failed to start " + profile_.id + " (see log)";
        return false;
    }
    // U5: a start JSBSim cannot trim (a resumed state at the edge) can end in NaN: not a flight.
    const AircraftState& started = model_.state();
    if (!std::isfinite(started.altMslFt) || !std::isfinite(started.nzG) ||
        !std::isfinite(started.engines[0].thrustLbf)) {
        error = "flight model has no valid state for this start of " + profile_.id;
        return false;
    }

    pilot_ = model_.startControls();
    if (resumed_) applyResumeControls(*resumed_, profile_, pilot_);  // U5
    speedbrakeArm_.reset();  // F10: the latch starts again with the flight
    speedbrakeEvent_ = nullptr;
    final_ = pilot_;
    script_.setEvents(scenario_.inputs);
    accumulatorS_ = 0;
    timeScale_ = 1;  // U4
    nextTraceS_ = 0;
    solidLandmarks_.reset();  // W9b
    navState_ = NavState{};
    if (!initNavigation(error)) return false;  // N5

    // N6: autopilot gains from the profile, bugs from the scenario (defaults: present heading and
    // altitude), then the scenario's engage list. The navigator runs once so NAV / APR can arm.
    autopilot_.configure(profile_);
    navState_ = navigator_.update(model_.state(), 0.0);
    autopilot_.syncBugs(model_.state(), navState_);
    if (resumed_) {  // U5: bugs, modes and switches as they were
        restoreResumeAutopilot(*resumed_, resumePlan_, model_.state(), navState_, autopilot_);
    } else {
        if (scenario_.hasHdgBug) autopilot_.setHdgBugMagDeg(scenario_.hdgBugMagDeg);
        if (scenario_.hasAltBug) autopilot_.setAltBugFt(scenario_.altBugFt);
        if (scenario_.hasVsBug) autopilot_.setVsBugFpm(scenario_.vsBugFpm);
        if (scenario_.hasSpdBug) autopilot_.setSpdBugKt(scenario_.spdBugKt);
        autopilot_.applyScenario(scenario_.apEngage, model_.state(), navState_);
    }
    if (!initTraffic(error)) return false;  // A1: last, it looks at where the player is

    LOG_INFO("start: %s at %s rwy %s (%s) lat %.5f lon %.5f alt %.0f ft hdg %.0f true",
             profile_.id.c_str(), scenario_.airportIdent.c_str(), scenario_.runwayIdent.c_str(),
             resumed_ ? "resumed" : scenario_.startKind.c_str(), start_.latDeg, start_.lonDeg,
             start_.kind == StartCondition::Kind::Runway ? start_.fieldElevFt : start_.altMslFt,
             start_.headingTrueDeg);
    return true;
}

// N5: optional `plan` / `approach` scenario keys. A plan is loaded from an .fms file; an approach
// id is loaded into it (or, without a plan, becomes a one-approach plan at the scenario airport).
// Scenarios that start in the air activate the leg nearest the aircraft.
bool Simulation::initNavigation(std::string& error) {
    navigator_.clearPlan();
    navigator_.setAircraftCategory(profile_.category);
    navigator_.setBankLimitDeg(autopilot_.config().bankLimitDeg);  // N10: fly-by turn bank
    const bool inAir = start_.kind != StartCondition::Kind::Runway;
    if (resumed_) {  // U5
        resumePlan_ =
            restoreResumePlan(*resumed_, nav_, paths_.data("nav"), model_.state(), navigator_);
        LOG_INFO("navigation: resumed, plan %zu legs, active leg %d, approach %s",
                 navigator_.plan().legs.size(), navigator_.plan().activeLeg,
                 navigator_.plan().approachId.c_str());
        return true;
    }
    if (!scenario_.planPath.empty()) {
        const std::string path = paths_.resolveInputFile(scenario_.planPath);
        FmsFile fmsFile;
        PlanBuildResult r = loadPlanFromFmsFile(path, nav_, &fmsFile);
        if (!r.ok) {
            error =
                "scenario plan '" + path + "': " + (r.errors.empty() ? "unreadable" : r.errors[0]);
            return false;
        }
        if (!scenario_.approachId.empty()) {
            r.plan.approachId = scenario_.approachId;
            r.plan.approachStartLeg = -1;
            const std::string rwy = runwayFromApproachId(scenario_.approachId);
            if (!rwy.empty()) r.plan.arrRunway = rwy;
        }
        // N8: the SID / STAR / approach transition the file names (scenario keys win).
        if (!scenario_.approachTransition.empty()) fmsFile.appTrans = scenario_.approachTransition;
        for (const std::string& note : applyFmsProcedures(r.plan, fmsFile, paths_.data("nav")))
            LOG_WARN("scenario plan: %s", note.c_str());
        navigator_.setPlan(std::move(r.plan));
        if (!scenario_.approachId.empty() && navigator_.plan().approachStartLeg < 0) {
            error = "scenario approach '" + scenario_.approachId + "' is not available for " +
                    navigator_.plan().destIdent + " " + navigator_.plan().arrRunway;
            return false;
        }
    } else if (!scenario_.approachId.empty()) {
        std::string rwy = runwayFromApproachId(scenario_.approachId);
        if (rwy.empty()) rwy = scenario_.runwayIdent;
        auto approach = findApproach(nav_, scenario_.airportIdent, rwy, scenario_.approachId,
                                     makeCifpApproachProvider(paths_.data("nav")));  // N4
        if (!approach) {
            error = "scenario approach '" + scenario_.approachId + "' is not available for " +
                    scenario_.airportIdent + " " + rwy;
            return false;
        }
        int transition = 0;  // vectors, unless the scenario names a transition (N8)
        for (size_t i = 0; i < approach->transitions.size(); ++i)
            if (!scenario_.approachTransition.empty() &&
                approach->transitions[i].name == scenario_.approachTransition)
                transition = static_cast<int>(i);
        if (!navigator_.startApproachOnly(*approach, LatLon{start_.latDeg, start_.lonDeg},
                                          transition)) {
            error = "cannot load approach " + scenario_.approachId;
            return false;
        }
    } else {
        return true;
    }
    if (inAir) navigator_.activateNearestLeg(model_.state());
    LOG_INFO("navigation: plan %zu legs, active leg %d, approach %s", navigator_.plan().legs.size(),
             navigator_.plan().activeLeg, navigator_.plan().approachId.c_str());
    return true;
}

// A1: the scenario's [traffic] over the defaults. Only a placed aircraft can fail the flight.
bool Simulation::initTraffic(std::string& error) {
    const traffic::TrafficSetup& setup = scenario_.traffic;
    trafficDensity_ = setup.density.value_or(trafficDefault_);
    trafficSeed_ = setup.seed.value_or(trafficSeedDefault_);
    for (size_t i = 0; i < setup.placed.size(); ++i) {
        const std::string& typeId = setup.placed[i].typeId;
        const int number = setup.placed[i].number;
        const std::string key =
            "[traffic] ac" + std::to_string(number > 0 ? number : static_cast<int>(i) + 1) + ": ";
        std::string why;
        if (!loadTraffic(why)) {
            error = key + why;
            return false;
        }
        if (traffic::findTrafficType(trafficTypes_, typeId) < 0) {
            error = key + "unknown aircraft type '" + typeId + "'";
            return false;
        }
    }
    fillTraffic();
    return true;
}

bool Simulation::loadTraffic(std::string& why) {
    if (!trafficTypes_.empty()) return true;
    if (!traffic::loadTrafficTypes(paths_.asset("assets/traffic/types.ini"),
                                   paths_.asset("assets/aircraft"), trafficTypes_, why))
        return false;
    std::string missing;  // A4: never fails the flight
    if (!callsigns_.loadFile(paths_.asset("assets/traffic/callsigns.ini"), missing))
        LOG_WARN("traffic: %s; plain registrations", missing.c_str());
    return true;
}

// A jump: configures the traffic for this flight and fills the pool around the player. With
// nothing to show it reads no file and logs nothing.
void Simulation::fillTraffic() {
    traffic::TrafficOptions options;
    options.density = trafficDensity_;
    // Placed aircraft are scripted, like [inputs]: a resume leaves them out. Their clock is sim
    // time, which starts again, so one whose time was up would come back.
    if (!resumed_) options.placed = scenario_.traffic.placed;
    std::string why;
    if (options.density != traffic::TrafficDensity::Off && !loadTraffic(why)) {
        LOG_WARN("traffic: %s; no traffic", why.c_str());
        options.density = traffic::TrafficDensity::Off;
    }
    weather_.meanWindAt(world::Weather::kProfileTopFtAgl, options.wind.fromTrueDeg,
                        options.wind.kt);
    namePlayer();  // A9: before the traffic takes the call signs
    traffic_.configure(options, nav_, terrain_, trafficTypes_, callsigns_);
    lastPlayer_ = playerView();
    traffic_.reset(lastPlayer_, trafficSeed_, model_.state().simTimeS);
    fillFlow();
    trafficAlert_.reset();  // A3
    trafficSteps_ = 0;
    hitAlpha_ = -1;
    trafficTickMaxUs_ = 0;
    ++trafficResets_;
    if (traffic_.enabled())
        LOG_INFO("traffic: %s, seed %u, %zu placed", traffic::trafficDensityName(options.density),
                 static_cast<unsigned>(trafficSeed_), options.placed.size());
}

// A9: "SKYHAWK 52B", the type and the last three of the registration, and no traffic call sign ends
// like it. Without a registration "123": the radio always has a name.
void Simulation::namePlayer() {
    char type[traffic::kRadioTypeLen];
    traffic::radioTypeName(profile_.id, type);
    std::string_view last = registration_.empty() ? std::string_view("123") : registration_;
    if (last.size() > 3) last.remove_prefix(last.size() - 3);
    std::snprintf(playerCallSign_, sizeof playerCallSign_, "%s %.*s", type,
                  static_cast<int>(last.size()), last.data());
    callsigns_.reserve(playerCallSign_);
    radio_.setPlayerCallSign(playerCallSign_);
}

// A5: the weather that decides the runway and the pattern, and the clock of tower and night.
void Simulation::fillFlow() {
    traffic::FlowConditions c;
    weather_.meanWindAt(33, c.surface.fromTrueDeg, c.surface.kt);
    const world::WeatherConditions& wc = weather_.conditions();
    if (wc.hasVisibility) c.visibilityM = wc.visibilityM;
    if (haveMetar_) {
        c.ceilingFt = metar_.ceilingFt;
    } else {
        for (const world::CloudLayerSpec& l : scenario_.clouds.layers)
            if ((l.cover == world::CloudCover::Broken || l.cover == world::CloudCover::Overcast) &&
                (c.ceilingFt < 0 || l.baseAglFt < c.ceilingFt))
                c.ceilingFt = l.baseAglFt;
    }
    world::UtcTime utc;
    if (world::parseUtc(scenario_.timeUtc, utc)) c.startUtc = utc;
    const traffic::FlowRequest* request = scenario_.runwayFlow ? &*scenario_.runwayFlow : nullptr;
    const traffic::TrafficDensity density =
        traffic_.enabled() ? trafficDensity_ : traffic::TrafficDensity::Off;
    flow_.configure(density, c, request, nav_, terrain_);
    flowDestIdent_.clear();
    flowDest_ = nullptr;
    // A7, and A9: before the flow, so that the new one has no clearance of the last.
    const int type = traffic::findTrafficType(trafficTypes_, profile_.id);
    radio_.reset({c.surface, c.startUtc, &nav_, profile_.id, &terrain_,
                  type < 0 ? nullptr : &trafficTypes_[static_cast<std::size_t>(type)],
                  density == traffic::TrafficDensity::Off});
    flow_.reset(traffic_, flowInputs(lastPlayer_), trafficSeed_);
}

traffic::FlowInputs Simulation::flowInputs(const traffic::PlayerView& player) {
    const std::string& ident = navigator_.plan().destIdent;
    if (ident != flowDestIdent_) {
        flowDestIdent_ = ident;
        flowDest_ = ident.empty() ? nullptr : nav_.findAirport(ident);
    }
    return {player, model_.state().simTimeS, timeScale_, flowDest_,
            radio_.tower().promise()};  // A9
}

bool Simulation::setTrafficDensity(traffic::TrafficDensity density) {
    trafficDefault_ = density;
    if (!model_.state().valid || scenario_.traffic.density || density == trafficDensity_)
        return false;
    trafficDensity_ = density;
    fillTraffic();
    return true;
}

traffic::PlayerView Simulation::playerView() const {
    const AircraftState& s = model_.state();
    traffic::PlayerView p;
    p.latDeg = s.latDeg;
    p.lonDeg = s.lonDeg;
    p.altMslFt = s.altMslFt;
    p.altAglFt = s.altAglFt;
    p.gsKt = s.gsKt;
    p.vsFpm = s.vsFpm;
    p.trackTrueRad = s.trackTrueRad;
    p.headingTrueRad = s.headingTrueRad;
    p.pitchRad = s.pitchRad;
    p.rollRad = s.rollRad;
    p.onGround = s.wowAny;
    p.wingspanM = profile_.wingspanM;
    return p;
}

void Simulation::tickTraffic() {
    const int step = ++trafficSteps_;
    const traffic::PlayerView player = playerView();
    // A3: what is on the screen in this step: the player from the last step to here, the traffic
    // that much further from prev to cur. A hit ends the flight there, and the picture stays at
    // the contact. The model ignores a hit right after a start.
    if (!model_.state().crashed) {
        const traffic::Hit hit = traffic::playerHit(traffic_, playerShape_, lastPlayer_, player,
                                                    double(step - 1) / kStepsPerTrafficTick,
                                                    double(step) / kStepsPerTrafficTick);
        if (hit.kind != traffic::HitKind::None) {
            model_.crash(traffic::hitReason(hit.kind));
            if (model_.state().crashed) {
                hitAlpha_ = hit.atShare;
                return;
            }
        }
    }
    lastPlayer_ = player;
    if (step < kStepsPerTrafficTick) return;
    trafficSteps_ = 0;
    const auto start = std::chrono::steady_clock::now();
    flow_.tick(traffic_, flowInputs(player));  // A5: it drives what traffic_ then moves
    traffic_.tick(player, model_.state().simTimeS);
    // A3: the alert, from where the traffic is now. Finding the player's final goes over the
    // runways nearby, so it is only asked where it can quiet the alert.
    const bool onFinal = player.altAglFt < traffic::kQuietAglFt && traffic_.playerOnFinal(player);
    trafficAlert_.update(traffic_.aircraft(), player, onFinal, model_.state().simTimeS);
    radio_.tick(traffic_, flow_,  // A7
                {player, model_.state().simTimeS, timeScale_, radioQuiet_,
                 onFinal && player.altAglFt < traffic::kRadioQuietAglFt});
    const std::chrono::duration<double, std::micro> took = std::chrono::steady_clock::now() - start;
    trafficTickMaxUs_ = std::max(trafficTickMaxUs_, took.count());
}

double Simulation::trafficAlpha() const {
    if (hitAlpha_ >= 0) return hitAlpha_;  // A3
    // After a crash sim time stands still, and so does the picture.
    const double share = model_.state().crashed ? 0.0 : accumulatorS_ / kSimDtS;
    return std::clamp((trafficSteps_ + share) / kStepsPerTrafficTick, 0.0, 1.0);
}

double Simulation::takeTrafficTickMaxUs() {
    const double us = trafficTickMaxUs_;
    trafficTickMaxUs_ = 0;
    return us;
}

// W9b
bool Simulation::hitObstacle() {
    if (!solidLandmarks_.update(traffic::poseOf(playerView()), playerShape_, terrain_))
        return false;
    model_.crash("hit an obstacle");  // ignored right after a start
    return model_.state().crashed;
}

void Simulation::stepOnce() {
    const double simTimeS = model_.state().simTimeS;
    script_.apply(simTimeS, profile_.engineCount, pilot_);
    // F10: armed speed brakes, on the pilot's controls before the AP (the A/T's levers count:
    // syncPilot copies them back each step).
    if (const char* ev = speedbrakeArm_.update(model_.state(), profile_, pilot_)) {
        speedbrakeEvent_ = ev;
        ++speedbrakeEventCount_;
    }
    final_ = autopilot_.update(pilot_, model_.state(), navState_, kSimDtS);
    autopilot_.syncPilot(pilot_);  // N6: levers follow the A/T, trim follows the AP
    {                              // X1: wind (profile + gusts + turbulence) for this step
        const world::WindNedFps w = weather_.step(kSimDtS, model_.state().altAglFt);
        model_.setWindNedFps(w.northFps, w.eastFps, w.downFps);
    }
    model_.step(final_, kSimDtS);
    const AircraftState& s = model_.state();
    navState_ = navigator_.update(s, kSimDtS);
    const bool struck =
        solidLandmarks_.active() && s.simTimeS > simTimeS && !s.crashed && hitObstacle();  // W9b
    if (!struck && traffic_.enabled() && s.simTimeS > simTimeS)
        tickTraffic();  // A1: not after a crash
    if (trace_.isOpen() && s.simTimeS + 1e-9 >= nextTraceS_) {
        trace_.write(s, navState_, autopilot_.state(), final_);
        nextTraceS_ += kTraceIntervalS;
    }
}

void Simulation::setAltimeterSettingHpa(float hpa) {
    altimeterSettingHpa_ = std::clamp(hpa, 900.0f, 1100.0f);
    model_.setBaro(weather_.conditions().qnhHpa, altimeterSettingHpa_);
}

void Simulation::stepAltimeter(int steps, bool inHg) {
    if (inHg) {
        const double inHgNow = std::round(hpaToInHg(altimeterSettingHpa_) * 100.0) / 100.0;
        setAltimeterSettingHpa(static_cast<float>(inHgToHpa(inHgNow + 0.01 * steps)));
    } else {
        setAltimeterSettingHpa(static_cast<float>(std::round(altimeterSettingHpa_) + steps));
    }
}

void Simulation::setTimeScale(int scale) {
    timeScale_ = std::clamp(scale, 1, kMaxTimeScale);
}

int Simulation::advance(double wallDtS) {
    if (paused_) return 0;
    accumulatorS_ += std::min(wallDtS, kMaxFrameDtS) * timeScale_;
    int steps = 0;
    while (accumulatorS_ >= kSimDtS - kStepSlackS) {
        stepOnce();
        accumulatorS_ -= kSimDtS;
        ++steps;
    }
    return steps;
}

}  // namespace fsim

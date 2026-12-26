#include "app/App.h"

#include <SDL.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <string_view>

#include "app/FlightSession.h"  // U2, U5
#include "app/FrameStats.h"     // X3
#include "app/GpuClock.h"       // X3c
#include "app/RadioButton.h"    // A9
#include "app/RenderQuality.h"  // X3
#include "app/Settings.h"       // P3
#include "app/Simulation.h"
#include "app/TimeScale.h"        // U4
#include "audio/AudioControl.h"   // S1
#include "audio/AudioEngine.h"    // S1
#include "audio/Callouts.h"       // S2
#include "audio/GroundSurface.h"  // S3
#include "audio/RadioBank.h"      // A8
#include "audio/RadioSpeech.h"    // A8
#include "audio/VoiceBank.h"      // S2
#include "core/Baro.h"            // X1
#include "core/FlatTerrain.h"
#include "core/Log.h"
#include "core/MessageQueue.h"  // P2
#include "core/Paths.h"
#include "core/SimTime.h"
#include "core/SyntheticNavDb.h"
#include "core/Units.h"
#include "gfx/Camera.h"
#include "gfx/DebugRenderer.h"
#include "gfx/Screenshot.h"
#include "hud/GpwsMonitor.h"           // X2
#include "hud/Hud.h"                   // H2
#include "hud/HudLogic.h"              // X1
#include "hud/MiniNav.h"               // H7
#include "hud/NavHud.h"                // H3
#include "hud/NavHudFake.h"            // H3
#include "hud/RadioList.h"             // A9
#include "hud/RadioPanel.h"            // A7
#include "hud/Renderer2D.h"            // H1
#include "hud/Renderer2DGlyphSheet.h"  // H1
#include "input/InputSystem.h"         // P2
#include "input/LookControl.h"         // I2
#include "input/PilotControls.h"       // P2
#include "nav/NavDb.h"
#include "nav/PlanEdit.h"  // N11b
#include "platform/Window.h"
#include "sim/FuelPlan.h"                  // F6
#include "sim/ProfileLoader.h"             // A2
#include "ui/FlightConditions.h"           // U3
#include "ui/MapPage.h"                    // H4
#include "ui/MenuSystem.h"                 // H5
#include "world/AirportGeometry.h"         // W5
#include "world/AirportRenderer.h"         // W5
#include "world/Atmosphere.h"              // W4
#include "world/CityBlocks.h"              // W9c
#include "world/Clouds.h"                  // W7
#include "world/ExternalView.h"            // V1
#include "world/Landmarks.h"               // W9b
#include "world/Precipitation.h"           // W10
#include "world/Sky.h"                     // W4
#include "world/TerrainRenderer.h"         // W2
#include "world/TrafficRenderer.h"         // A2
#include "world/Weather.h"                 // X1
#include "world/WorldOverlay.h"            // W6
#include "world/terrain/TerrainService.h"  // W1

namespace fsim {
namespace {

// N11b: a plan edit's HUD lines. A message longer than a message line holds is split after a
// comma ("DEPARTURE RWY 10R," / "SID X REMOVED"); `line2` ("R1+START UNDO") goes under it. The
// newest message is drawn on top, so the lines are posted bottom first.
void postHudLines(MessageQueue& q, const std::string& message, const std::string& line2) {
    constexpr size_t kLineChars = sizeof(Message::text) - 1;
    if (!line2.empty()) q.post(line2.c_str());
    if (message.empty()) return;
    const size_t comma =
        message.size() > kLineChars ? message.rfind(", ", kLineChars - 1) : std::string::npos;
    if (comma == std::string::npos) {
        q.post(message.c_str());
        return;
    }
    q.post(message.substr(comma + 2).c_str());
    q.post(message.substr(0, comma + 1).c_str());
}

constexpr double kDefaultHeadlessDurationS = 60.0;
constexpr int kDefaultScreenshotFrames = 60;
constexpr double kFixedFrameDtS = 1.0 / 60.0;  // deterministic frame time when --frames is used
constexpr double kLandingMessageS = 8.0;       // U1: the line with the score at touchdown
constexpr int kLandingMessageTag = 1;          // U1: MessageQueue::drop

// A1: a line about the traffic once a minute of sim time. Call after every step or frame.
class TrafficLog {
public:
    void update(Simulation& sim) {
        const traffic::TrafficSystem& tr = sim.traffic();
        if (!tr.enabled()) return;
        const double simTimeS = sim.aircraft().simTimeS;
        if (sim.trafficResets() != resets_) {  // a new flight: time and counters start again
            resets_ = sim.trafficResets();
            nextS_ = kIntervalS * (std::floor(simTimeS / kIntervalS) + 1);
            created_ = removed_ = 0;
        }
        if (simTimeS + 1e-6 < nextS_) return;  // the sum of the steps falls just short
        int byState[traffic::kTrafficStateCount] = {};
        for (const traffic::TrafficAircraft& a : tr.aircraft())
            if (a.active()) ++byState[static_cast<int>(a.state)];
        std::string states;
        for (int i = 0; i < traffic::kTrafficStateCount; ++i) {
            if (byState[i] == 0) continue;
            states += states.empty() ? " (" : ", ";
            states += traffic::trafficStateName(static_cast<traffic::TrafficState>(i));
            states += " " + std::to_string(byState[i]);
        }
        if (!states.empty()) states += ")";
        const traffic::TrafficCounters& c = tr.counters();
        LOG_INFO("traffic t=%.0f s: %d aircraft%s, created %u, removed %u, longest tick %.0f us",
                 nextS_, tr.count(), states.c_str(), c.created - created_, c.removed - removed_,
                 sim.takeTrafficTickMaxUs());
        created_ = c.created;
        removed_ = c.removed;
        nextS_ += kIntervalS;
    }

private:
    static constexpr double kIntervalS = 60;
    double nextS_ = kIntervalS;
    unsigned resets_ = 0, created_ = 0, removed_ = 0;
};

// A7: a line for each exchange on the radio and, once a minute of sim time, how many were said and
// why calls were dropped. Call after TrafficLog.
class RadioLogger {
public:
    void update(Simulation& sim) {
        const traffic::Radio& radio = sim.radio();
        const double simTimeS = sim.aircraft().simTimeS;
        if (sim.trafficResets() != resets_) {  // the radio was reset: its counts start again
            resets_ = sim.trafficResets();
            nextS_ = kIntervalS * (std::floor(simTimeS / kIntervalS) + 1);
            said_ = 0;
            dropped_ = {};
        }
        // count() goes on over flights, log() holds only this one's.
        const int fresh =
            std::min(static_cast<int>(radio.count() - seen_), radio.logCount());  // newest at 0
        for (int i = fresh - 1; i >= 0; --i) {
            const traffic::RadioExchange& e = radio.log(i);
            const char* second = e.text.rows[1].text;
            LOG_INFO("radio t=%.1f s: %s%s%s", e.startS, e.text.rows[0].text,
                     second[0] ? " / " : "", second);
            ++said_;
        }
        seen_ = radio.count();
        if (simTimeS + 1e-6 < nextS_) return;
        std::string drops;
        const traffic::RadioCounts& c = radio.counts();
        for (int i = 0; i < traffic::kRadioDrops; ++i) {
            const auto at = static_cast<std::size_t>(i);
            const unsigned n = c.dropped[at] - dropped_[at];
            if (n == 0) continue;
            drops += drops.empty() ? ", dropped " : ", ";
            drops += std::to_string(n) + " " +
                     traffic::radioDropName(static_cast<traffic::RadioDrop>(i));
        }
        if (said_ > 0 || !drops.empty())
            LOG_INFO("radio t=%.0f s: %u said%s", nextS_, said_, drops.c_str());
        said_ = 0;
        dropped_ = c.dropped;
        nextS_ += kIntervalS;
    }

private:
    static constexpr double kIntervalS = 60;
    double nextS_ = kIntervalS;
    unsigned resets_ = 0, seen_ = 0, said_ = 0;
    std::array<unsigned, traffic::kRadioDrops> dropped_{};
};

// A7: the radio is quiet while the GPWS talks: a warning is on, or a callout or alert (the TRAFFIC
// voice is one) came in the last 2 s of sim time.
class RadioQuiet {
public:
    void reset(Simulation& sim) {  // a flight starts
        heard_ = false;
        untilS_ = 0;
        sim.setRadioQuiet(false);
    }
    void heard() { heard_ = true; }  // a GpwsEvent or a new traffic alert
    void update(Simulation& sim, bool warning) {
        const double simTimeS = sim.aircraft().simTimeS;
        if (simTimeS < lastS_) untilS_ = 0;  // time went back
        lastS_ = simTimeS;
        if (heard_) untilS_ = simTimeS + kHoldS;
        heard_ = false;
        sim.setRadioQuiet(warning || simTimeS < untilS_);
    }

private:
    static constexpr double kHoldS = 2;
    double lastS_ = 0, untilS_ = 0;
    bool heard_ = false;
};

// A3: the mini nav as Hud::draw's inset, so that warnings and messages are drawn over it. Lives on
// the stack for one frame.
template <class DrawFn> struct HudInset final : HudOverlay {
    explicit HudInset(const DrawFn& fn) : drawFn(fn) {}
    void draw(const HudFrame& frame) override { drawFn(frame.r); }
    const DrawFn& drawFn;
};

// A2: the model kind of each traffic type, from the aircraft's own profile. At a flight's start.
void loadTrafficModels(const Paths& paths, const traffic::TrafficSystem& tr,
                       world::TrafficRenderer& renderer) {
    std::vector<world::ExternalModelKind> kinds;
    std::vector<float> wingspansM;
    for (int i = 0; i < tr.typeCount(); ++i) {
        AircraftProfile profile;
        std::string error;
        const std::string path = paths.asset("assets/aircraft/" + tr.type(i).id + ".ini");
        if (loadAircraftProfile(path, profile, error)) {
            kinds.push_back(world::externalModelFor(profile));
        } else {
            LOG_WARN("traffic: %s", error.c_str());
            kinds.push_back(world::ExternalModelKind::Single);
        }
        wingspansM.push_back(tr.type(i).wingspanM);
    }
    renderer.setTypes(kinds, wingspansM);
}

void printSummary(const Simulation& sim, double simulatedS) {
    const AircraftState& s = sim.aircraft();
    std::printf(
        "%s: simulated %.1f s | lat %.5f lon %.5f | alt %.0f ft MSL (%.0f AGL) | IAS %.1f kt | "
        "GS %.1f kt | VS %.0f fpm | hdg %.0f true | pitch %.1f roll %.1f deg | %s%s%s\n",
        sim.profile().id.c_str(), simulatedS, s.latDeg, s.lonDeg, s.altMslFt, s.altAglFt, s.iasKt,
        s.gsKt, s.vsFpm, radToDeg(s.headingTrueRad), radToDeg(s.pitchRad), radToDeg(s.rollRad),
        s.crashed ? "CRASHED (" : "ok", s.crashed ? s.crashReason : "", s.crashed ? ")" : "");
}

int runHeadless(Simulation& sim, const CliOptions& opt, terrain::TerrainService* terrainSvc,
                FlightSession& session) {  // U1
    const double durationS = opt.durationS > 0 ? opt.durationS : kDefaultHeadlessDurationS;
    const long steps = static_cast<long>(durationS * kSimHz + 0.5);
    GpwsMonitor gpws;                                         // X2
    TrafficLog trafficLog;                                    // A1
    RadioLogger radioLog;                                     // A7
    RadioQuiet radioQuiet;                                    // A7
    unsigned seenTrafficAlerts = sim.trafficAlert().count();  // A3
    for (long i = 0; i < steps; ++i) {
        sim.stepOnce();
        trafficLog.update(sim);
        radioLog.update(sim);                                   // A7
        if (sim.trafficAlert().count() != seenTrafficAlerts) {  // A3
            seenTrafficAlerts = sim.trafficAlert().count();
            radioQuiet.heard();  // A7
            LOG_INFO("TRAFFIC t=%.1f s: %s", sim.aircraft().simTimeS, sim.trafficAlert().text());
        }
        // X2: GPWS-lite events are logged with their time (no HUD or audio in headless runs).
        gpws.update(sim.aircraft(), sim.profile(), &sim.navState(), sim.terrain(), &sim.navDb());
        for (GpwsEvent ev; gpws.consumeEvent(ev);) {
            radioQuiet.heard();  // A7
            LOG_INFO("GPWS t=%.1f s: %s (agl %.0f ft)", sim.aircraft().simTimeS, ev.text,
                     sim.aircraft().altAglFt);
        }
        radioQuiet.update(sim, gpws.warnings() != 0);  // A7: for the next step
        session.frame(false, gpws.warnings() != 0);    // U1
        // U6: a challenge is judged when its debrief would open, and the run ends there.
        if (session.challenge().active() &&
            session.landing().debriefDue(sim.aircraft(), 1.0 / kSimHz) &&
            session.finishChallenge().result.outcome != ChallengeOutcome::InProgress)
            break;
        // W1: integrate finished tiles and keep the load ring on the aircraft.
        if (terrainSvc) terrainSvc->update(sim.aircraft().latDeg, sim.aircraft().lonDeg);
        // I1: [scenario] end_agl_ft: stop on the way down (a coupled-approach demo ends before the
        // AP disconnect hands the landing to nobody).
        const float endAglFt = sim.scenario().endAglFt;
        if (endAglFt > 0 && sim.aircraft().altAglFt <= endAglFt && sim.aircraft().vsFpm < 0 &&
            !sim.aircraft().wowAny) {
            LOG_INFO("scenario end: descended through %.0f ft AGL", endAglFt);
            break;
        }
    }
    printSummary(sim, sim.aircraft().simTimeS);
    return 0;
}

// H5: (re)starts a flight from a menu-built scenario: flat-terrain elevation, runway pads, the
// simulation and the terrain prefetch. Returns false with `error` when the simulation refuses.
using BeginFlightFn = std::function<bool(const Scenario&, std::string&)>;

struct FlightHooks {
    BeginFlightFn begin;
    // U2, U5: once per frame after the simulation step (app/FlightSession): is the game paused, is
    // there a GPWS warning.
    std::function<void(bool, bool)> frame;
    std::function<bool(Scenario&)> loadResume;  // U5: the flight in conf/resume.ini, if any
    FlightSession* session = nullptr;  // U1: its landing score, for the message and debrief
};

int runWindowed(Simulation& sim, const CliOptions& opt, const Paths& paths,
                terrain::TerrainService* terrainSvc, Settings& settings, const FlightHooks& hooks,
                const world::ObstacleDb& obstacles, bool startInMenu) {
    Window window;
    WindowConfig wc;
    wc.width = opt.windowWidth;
    wc.height = opt.windowHeight;
    wc.fullscreen = opt.fullscreen;
    if (!window.create(wc)) return 1;

    gfx::DebugRenderer renderer(window.gl(), window.flavor());
    if (!renderer.init()) return 1;
    const Airport* airport = sim.navDb().findAirport(sim.scenario().airportIdent);
    if (airport) {
        // W5: AirportRenderer draws the runways; the debug ground grid sits at the lowest runway.
        renderer.setDrawRunways(false);
        renderer.setWorld(*airport, static_cast<float>(world::airportLowestFlatElevM(*airport)));
    }

    // W4: shared atmosphere (time from the scenario, else local solar noon) and the sky pass.
    world::Atmosphere atmosphere;
    SkyClock skyClock;         // U3: the sun moves with the simulation time
    auto setSkyTime = [&]() {  // H5: also called when a menu starts another flight
        const world::UtcTime startUtc = flightStartUtc(sim);  // U5: or the time it was left at
        skyClock.start(startUtc);
        atmosphere.setUtc(startUtc);
    };
    setSkyTime();
    // X1: weather visibility drives the fog (a flight without any keeps the default).
    auto setWeatherVisibility = [&]() {
        const world::WeatherConditions& wc = sim.weather().conditions();
        atmosphere.setVisibilityM(wc.hasVisibility ? world::fogVisibilityM(wc)
                                                   : world::Atmosphere::kDefaultVisibilityM);
    };
    setWeatherVisibility();
    world::Sky sky(window.gl(), window.flavor());
    if (!sky.init()) return 1;
    renderer.setAtmosphere(&atmosphere, &sky);
    // W2: with a terrain pack the TerrainRenderer replaces the flat ground grid. The env hooks
    // FSIM_W2_CAMERA / FSIM_W2_VISIBILITY_KM override the view pose and fog for screenshots.
    const world::TerrainDebugOverrides dbg = world::readTerrainDebugEnv();
    if (dbg.visibilityKm > 0) atmosphere.setVisibilityM(dbg.visibilityKm * 1000.0f);
    std::unique_ptr<world::TerrainRenderer> terrainRenderer;
    // W9b: skylines, masts and wind turbines. Without the shaders nothing is drawn, and then
    // nothing is solid either.
    world::Landmarks landmarks(window.gl(), window.flavor());
    const bool landmarksOk = landmarks.init();
    if (landmarksOk) {
        landmarks.setObstacles(&obstacles);
        landmarks.setTerrain(&sim.terrain());
    } else {
        LOG_WARN("landmarks: shader failed; none are drawn or solid");
        sim.setObstacles(nullptr);
    }
    // W9c: low made-up boxes on built-up ground; drawn only, not solid.
    world::CityBlocks city(window.gl(), window.flavor());
    const bool cityOk = city.init();
    if (cityOk) {
        city.setTerrain(&sim.terrain());
        city.setNavDatabase(&sim.navDb());
    } else {
        LOG_WARN("city: shader failed; no city blocks are drawn");
    }
    // X3: the graphics_quality preset (the FSIM_W2_PX_PER_CELL hook still wins for the LOD).
    GraphicsQuality appliedQuality = settings.graphicsQuality;
    auto applyGraphicsQuality = [&]() {
        appliedQuality = settings.graphicsQuality;
        const RenderQuality rq = renderQualityFor(settings.graphicsQuality);
        if (landmarksOk) {  // W9b: what is not drawn is not solid
            landmarks.setConfig({rq.landmarkRangeM, rq.landmarkKinds});
            sim.setObstacles(&obstacles, rq.landmarkKinds);
        }
        if (cityOk) {  // W9c
            world::CityConfig cc;
            cc.detail = {rq.cityRangeM, rq.cityFullDetailM};
            city.setConfig(cc);
        }
        if (!terrainRenderer) return;
        world::TerrainRenderConfig tc = terrainRenderer->config();
        applyRenderQuality(rq, tc);
        if (dbg.pixelsPerCell > 0) tc.lod.pixelsPerCell = dbg.pixelsPerCell;
        terrainRenderer->setConfig(tc);
        LOG_INFO("graphics quality %s: terrain %.1f px/cell, %d uploads/frame, detail %s",
                 graphicsQualityLabel(settings.graphicsQuality), tc.lod.pixelsPerCell,
                 tc.uploadsPerFrame, world::detailNoiseName(tc.detailNoise));
    };
    if (terrainSvc) {
        terrainRenderer =
            std::make_unique<world::TerrainRenderer>(window.gl(), window.flavor(), *terrainSvc);
        if (terrainRenderer->init())
            renderer.setTerrain(terrainRenderer.get());
        else
            terrainRenderer.reset();
    }
    applyGraphicsQuality();
    auto viewState = [&]() {  // W2: the aircraft state, or the debug camera pose
        AircraftState s = sim.aircraft();
        if (dbg.hasCamera) {
            s.latDeg = dbg.latDeg, s.lonDeg = dbg.lonDeg, s.altMslFt = dbg.altMslFt;
            s.headingTrueRad = static_cast<float>(degToRad(dbg.headingTrueDeg));
            s.pitchRad = static_cast<float>(degToRad(dbg.pitchDeg));
            s.rollRad = 0;
            s.eyeBodyM[0] = s.eyeBodyM[1] = s.eyeBodyM[2] = 0;
            const float groundFt =
                terrainSvc ? static_cast<float>(mToFt(terrainSvc->elevationM(s.latDeg, s.lonDeg)))
                           : 0;
            s.altAglFt = std::max(0.0f, static_cast<float>(s.altMslFt) - groundFt);
        }
        return s;
    };
    // W5: airports near the camera (runways, markings, lights, PAPI); registers flatten areas.
    world::AirportRenderer airports(window.gl(), window.flavor());
    if (!airports.init()) return 1;
    world::WorldOverlay worldOverlay(window.gl(), window.flavor());  // W6
    if (!worldOverlay.init()) LOG_WARN("world overlay: shader failed; markers stay hidden");
    world::Clouds clouds(window.gl(), window.flavor());  // W7
    if (!clouds.init()) LOG_WARN("clouds: shader failed; no cloud layers");
    world::Precipitation precipitation(window.gl(), window.flavor());  // W10
    if (!precipitation.init()) LOG_WARN("precipitation: shader failed; rain and snow stay unseen");
    // W7: layers from the scenario, the clouds setting or the METAR, above the start airport.
    float precipTopFtMsl = 0;  // S3: where the rain comes from, for its sound
    auto setClouds = [&]() {
        const Airport* ap = sim.navDb().findAirport(sim.scenario().airportIdent);
        const float fieldFt = ap ? static_cast<float>(ap->elevFt) : 0.0f;
        const world::CloudMode mode =
            cloudModeForFlight(settings.clouds, sim.scenario());  // U3: a chosen WEATHER wins
        const world::CloudDeck deck = world::resolveClouds(sim.scenario().clouds, sim.metar(), mode,
                                                           settings.cloudBaseFt, fieldFt);
        clouds.setDeck(deck, ap ? ap->latDeg : sim.aircraft().latDeg,
                       ap ? ap->lonDeg : sim.aircraft().lonDeg);
        if (deck.count > 0)
            LOG_INFO("clouds (%s): %d layer(s), lowest %s %.0f-%.0f ft", deck.source.c_str(),
                     deck.count, world::cloudCoverName(deck.layers[0].cover),
                     deck.layers[0].baseFtMsl, deck.layers[0].topFtMsl);
        // S3: with CLOUDS OFF the drawn deck is empty, but the rain still falls from the weather's.
        precipTopFtMsl = world::precipTopFtMsl(
            mode == world::CloudMode::Off
                ? world::resolveClouds(sim.scenario().clouds, sim.metar(), world::CloudMode::Auto,
                                       settings.cloudBaseFt, fieldFt)
                : deck,
            fieldFt);
        const world::Precip& precip = sim.weather().conditions().precip;
        if (precip.any())
            LOG_INFO("precipitation: %s below %.0f ft", world::precipName(precip), precipTopFtMsl);
    };
    setClouds();
    world::ExternalView externalView(window.gl(), window.flavor());  // V1
    if (!externalView.init()) LOG_WARN("external view: shader failed; no aircraft model");
    std::string externalViewProfile;  // profile id the model was built for
    world::TrafficRenderer trafficRenderer(window.gl(), window.flavor());  // A2
    if (!trafficRenderer.init()) LOG_WARN("traffic: shader failed; traffic stays invisible");
    world::TrafficModelLimiter trafficLimiter;  // A2: fewer models on slow frames
    airports.setNavDatabase(&sim.navDb());
    airports.setTerrain(&sim.terrain());
    airports.setAtmosphere(&atmosphere);
    // H1: 2D HUD renderer (one batched draw call per frame). The glyph sheet is a debug view.
    Renderer2D hud2d(window.gl(), window.flavor());
    if (!hud2d.init()) return 1;

    gfx::Camera camera;
    camera.setLens(settings.fovVerticalDeg);  // P3
    // P2: gamepad/keyboard -> ActionState -> pilot controls; feedback goes to the message queue
    // (the HUD, H2, will draw it later; for now it is logged).
    InputSystem input;
    input.loadFiles(paths.asset("assets/controls_default.ini"), paths.conf("controls.ini"));
    input.openControllers();
    PilotControls pilotControls;
    pilotControls.setStickTuning(settings.stickTuning());  // P3
    bool showFps = effectiveShowFps(opt, settings);        // P3
    // I2: L2 look layer -> camera look angles. FSIM_LOOK_DEG=yaw,pitch holds a look for
    // screenshots (like the FSIM_W2_* hooks).
    LookControl look;
    float lookHoldYawDeg = 0, lookHoldPitchDeg = 0;
    if (const char* env = std::getenv("FSIM_LOOK_DEG"))
        std::sscanf(env, "%f,%f", &lookHoldYawDeg, &lookHoldPitchDeg);
    // U4: FSIM_TIME_SCALE=2|4|8 presses TimeScaleCycle at the start of a --frames run (screenshots;
    // the rules still apply).
    int hookTimeScale = 1;
    if (const char* env = std::getenv("FSIM_TIME_SCALE")) hookTimeScale = std::atoi(env);
    // A9: FSIM_RADIO=call presses the call that fits at the start of a --frames run, list holds
    // the list open (screenshots).
    bool hookRadioCall = false, hookRadioList = false;
    if (const char* env = std::getenv("FSIM_RADIO")) {
        hookRadioCall = std::string_view(env) == "call";
        hookRadioList = std::string_view(env) == "list";
    }
    constexpr int kHookRadioFrame = 30;  // the tower has looked by then
    RadioButton radioButton;             // A9: L2 + A
    RadioWaitNotice radioWait;           // A9
    MessageQueue messages;
    unsigned shownSpeedbrakeEvents = 0;  // F10
    Hud hud;                             // H2: flight HUD, drawn every frame after the 3D scene
    HudOptions hudOptions;  // H2: declutter level, color, paused flag, magnetic variation
    GpwsMonitor gpws;       // X2: ground proximity warnings and radio altitude callouts
    // A3: a count, not a flag, and it goes on over flights: one more is one alert to say.
    unsigned seenTrafficAlerts = sim.trafficAlert().count();
    TimeScale timeScale;     // U4: what L2 + X may do, and when it drops back to 1x
    double lightClockS = 0;  // U4: flight time at 1x, for the approach light flashers
    MapPage mapPage;         // H4: moving map (MapToggle), replaces the HUD while shown
    bool mapShown = opt.mapZoomNm > 0;
    if (mapShown) mapPage.setZoomNm(static_cast<float>(opt.mapZoomNm));
    if (opt.mapTrackUp) mapPage.setOrientation(MapOrientation::TrackUp);
    NavHud navHud;    // H3: FMA, nav box, CDI/LOC/GS, marks, bugs, FD, minimums
    MiniNav miniNav;  // H7: track-up route inset, off unless settings.hudMiniNav
    hud.setOverlay(&navHud);
    // H2: P3 settings give the starting HUD color and declutter level.
    hudOptions.baroInHg = settings.pressureUnits == PressureUnits::InHg;
    switch (settings.hudColor) {
    case HudColor::White: hudOptions.color = HudPalette::White; break;
    case HudColor::Amber: hudOptions.color = HudPalette::Amber; break;
    case HudColor::Green: hudOptions.color = HudPalette::Green; break;
    }
    switch (settings.hudDeclutterDefault) {
    case HudDeclutter::Full: hudOptions.declutter = Declutter::Full; break;
    case HudDeclutter::Std: hudOptions.declutter = Declutter::Std; break;
    case HudDeclutter::Min: hudOptions.declutter = Declutter::Min; break;
    }
    unsigned long shownMessages = 0;
    // H5: menus (main, new flight, pause, settings). The flight context lets the pause menu edit
    // the flight plan; the menu itself never touches the simulation.
    MenuEnv menuEnv;
    menuEnv.nav = &sim.navDb();
    menuEnv.settings = &settings;
    menuEnv.settingsPath = paths.conf("settings.ini");
    menuEnv.aircraftDir = paths.asset("assets/aircraft");
    menuEnv.planDirs = {paths.data("plans"), paths.asset("assets/plans")};
    menuEnv.lastFlightPath = paths.conf("last_flight.ini");
    menuEnv.loadResume = hooks.loadResume;                // U5
    menuEnv.flightLogPath = paths.conf("flightlog.csv");  // U2
    menuEnv.menuPlanPath = paths.conf("menu_plan.fms");
    menuEnv.navDir = paths.data("nav");
    menuEnv.controlsDefaultsPath = paths.asset("assets/controls_default.ini");
    menuEnv.controlsUserPath = paths.conf("controls.ini");
    menuEnv.helpDir = paths.asset("assets/help");
    menuEnv.attributionPath = paths.data("ATTRIBUTION.txt");
    menuEnv.challengeDir = paths.asset("assets/challenges");  // U6
    menuEnv.challengeResultsPath = paths.conf("challenges.csv");
    if (terrainSvc) menuEnv.groundElevFt = packGroundElevFn(terrainSvc->pack());
    MenuSystem menu(menuEnv);
    menu.setFlight(
        {&sim.navigator(), &sim.aircraft(), &sim.profile(), &sim.scenario(), &sim.radio()});
    input.setPitchExpoOverride(sim.profile().pitchExpo);  // F9
    if (!opt.menuSpec.empty()) {
        std::string menuError;
        if (!menu.openCanned(opt.menuSpec, menuError)) {
            LOG_ERROR("--menu: %s", menuError.c_str());
            return 2;
        }
    } else if (startInMenu) {
        menu.openMain();
    }

    int frames = opt.frames;
    if (!opt.screenshotPath.empty() && frames == 0) frames = kDefaultScreenshotFrames;
    const bool interactive = frames == 0;  // --frames runs are scripted and deterministic

    // The clips the engine plays, GPWS (S2) and radio (A8), declared before it: the audio thread
    // must stop before they go.
    audio::VoiceBank voiceBank;
    audio::RadioBank radioBank;
    // S1: procedural audio. No device is never an error (init just returns false); scripted
    // --frames runs stay silent.
    audio::AudioEngine audioEngine;
    audio::AudioControl audioControl;
    audio::GroundSurface groundSurface;  // S3
    audio::AudioParams audioParams;
    std::vector<audio::AudioEvent> audioEvents;
    audioEvents.reserve(16);
    std::vector<audio::AudioEvent> gpwsToneBuf;  // X2: GPWS tones for S1, reused per frame
    LowFuelMonitor lowFuel;                      // F6
    gpwsToneBuf.reserve(8);
    // S2: GPWS voice clips (missing clips fall back to the tones).
    {
        const int n = voiceBank.loadDir(paths.asset("assets/audio/voice"));
        LOG_INFO("voice: %d of %d GPWS clips (%zu KiB)", n, audio::kVoiceClipCount,
                 voiceBank.bytes() / 1024);
    }
    audioEngine.setVoiceBank(&voiceBank);
    audioControl.setVoiceBank(settings.gpwsVoice ? &voiceBank : nullptr);
    if (interactive)
        audioEngine.init(
            audio::audioBufferSamples(settings.audioBufferSamples, isPortMasterPlatform()));
    // A8: the calls are spoken where there is sound. Headless and scripted runs stay text only.
    audio::RadioTalker radioTalker;
    if (audioEngine.deviceOpen()) {
        const int n = radioBank.loadDir(paths.asset("assets/audio/radio"));
        LOG_INFO("radio: %d of %d voices (%zu KiB)", n, audio::kRadioVoices,
                 radioBank.bytes() / 1024);
        audioEngine.setRadioBank(&radioBank);
        radioTalker.setBank(settings.radioVoice ? &radioBank : nullptr);
        radioTalker.setOwnVoice(settings.radioOwnVoice);  // A9
        sim.setRadioTalkTime(&radioTalker);
    }
    struct TalkTimeHook {  // unhooks before the talker goes out of scope
        Simulation& sim;
        ~TalkTimeHook() { sim.setRadioTalkTime(nullptr); }
    } talkTimeHook{sim};

    AppState state = AppState::Flying;
    bool quitRequested = false;
    // U5: a resumed flight waits, paused and with the HUD in view, until Start is pressed.
    bool resumeHold = false;
    auto holdResumedFlight = [&]() {
        resumeHold = sim.resumedFrom() != nullptr;
        hudOptions.flownBeforeS = resumeHold ? sim.resumedFrom()->simTimeS : 0;
        if (!resumeHold) return;
        messages.clear();
        if (sim.resumePlan() != ResumePlan::Restored) messages.post("CHECK FLIGHT PLAN");
        messages.post("RESUMED: PRESS START");
    };
    holdResumedFlight();
    // U6: the goal of a challenge that starts from its beginning.
    auto postChallengeGoal = [&]() {
        if (!hooks.session || !hooks.session->challenge().active() || sim.resumedFrom()) return;
        messages.post(challengeGoalText(hooks.session->challenge().challenge()).c_str());
    };
    postChallengeGoal();
    // H5: applies edited settings to the running game (HUD color, sticks, FOV, FPS display).
    // X3: per-pass frame timing, always collected (a few counter reads per frame). The window goes
    // to the log once a second with show_fps; the session table when the pause menu opens, every
    // 2 minutes, when the quality preset changes and at exit.
    const double perfFreq = static_cast<double>(SDL_GetPerformanceFrequency());
    FrameStats frameStats;
    PerfFrame perf;
    PerfTotals shownPerf;  // the last full second, for the on-screen readout
    std::uint64_t passStart = 0;
    long perfLoggedFrames = 0;
    double perfSessionClockS = 0;  // the table also goes to the log every 2 minutes, because
                                   // Select + Start (gptokeyb) can kill the game before its exit
    const bool perfSync = settings.perfGpuSync;
    if (perfSync) LOG_INFO("perf: perf_gpu_sync on (glFinish after each pass)");
    GpuClock gpuClock;  // X3c: Mali devfreq clock with the timing; absent on most desktops
    if (gpuClock.open()) LOG_INFO("%s", gpuClock.describe().c_str());
    auto passEnd = [&](PerfPass p) {
        if (perfSync) window.gl().Finish();
        const std::uint64_t t = SDL_GetPerformanceCounter();
        perf.setPass(p, static_cast<double>(t - passStart) * 1000.0 / perfFreq);
        passStart = t;
    };
    // The table is labelled with the quality preset (and the sync mode) it was measured with.
    auto logPerfSession = [&](long minNewFrames) {
        if (frameStats.sessionFrames() - perfLoggedFrames < std::max(1L, minNewFrames)) return;
        perfLoggedFrames = frameStats.sessionFrames();
        char label[32];
        std::snprintf(label, sizeof label, "%s%s", graphicsQualityLabel(appliedQuality),
                      perfSync ? ", gpu sync" : "");
        LOG_INFO("%s", frameStats.sessionSummary(label).c_str());
        if (gpuClock.available()) LOG_INFO("%s", gpuClock.describe().c_str());  // X3c
    };
    TrafficLog trafficLog;  // A1
    RadioLogger radioLog;   // A7
    RadioQuiet radioQuiet;  // A7
    auto applySettings = [&]() {
        switch (settings.hudColor) {
        case HudColor::White: hudOptions.color = HudPalette::White; break;
        case HudColor::Amber: hudOptions.color = HudPalette::Amber; break;
        case HudColor::Green: hudOptions.color = HudPalette::Green; break;
        }
        hudOptions.baroInHg = settings.pressureUnits == PressureUnits::InHg;
        pilotControls.setStickTuning(settings.stickTuning());
        camera.setLens(settings.fovVerticalDeg);
        showFps = effectiveShowFps(opt, settings);  // X3: SHOW FPS OFF also hides the readout
        if (settings.graphicsQuality != appliedQuality) {  // X3: a new timing table per preset
            logPerfSession(1);
            frameStats.resetSession();
            perfLoggedFrames = 0;
            applyGraphicsQuality();
        }
        setClouds();                                                           // W7
        audioControl.setVoiceBank(settings.gpwsVoice ? &voiceBank : nullptr);  // S2
        if (interactive) sim.setTrafficDensity(settings.traffic);              // A1
        sim.setRadioChatter(settings.radioChatter);                            // A7
        if (audioEngine.deviceOpen()) {                                        // A8
            radioTalker.setBank(settings.radioVoice ? &radioBank : nullptr);
            radioTalker.setOwnVoice(settings.radioOwnVoice);  // A9
        }
    };
    // X3: frames left out of the timing after the window opens or a flight starts (shader
    // compiles and the first tile uploads are load time, not the frame rate).
    int perfSkipFrames = 10;
    // H5: a flight (re)started: the ground grid, sky time and HUD follow the new airport.
    auto flightStarted = [&]() {
        perfSkipFrames = 10;   // X3
        look.reset();          // I2
        externalView.reset();  // V1
        lowFuel.reset();       // F6
        timeScale.reset();     // U4
        radioWait.reset();     // A9
        hudOptions.timeScale = 1;
        if (const Airport* ap = sim.navDb().findAirport(sim.scenario().airportIdent))
            renderer.setWorld(*ap, static_cast<float>(world::airportLowestFlatElevM(*ap)));
        setSkyTime();
        setWeatherVisibility();  // X1
        setClouds();             // W7
        menu.setFlight(
            {&sim.navigator(), &sim.aircraft(), &sim.profile(), &sim.scenario(), &sim.radio()});
        radioQuiet.reset(sim);                                // A7
        input.setPitchExpoOverride(sim.profile().pitchExpo);  // F9: the aircraft's pitch expo
        pilotControls.resetFlight();                          // F9: no auto-trim hold carried over
        holdResumedFlight();                                  // U5
        messages.drop(kLandingMessageTag);                    // U1: the flight before's score
        postChallengeGoal();                                  // U6
    };
    auto startOrReport = [&](const Scenario& sc) {
        std::string err;
        if (hooks.begin(sc, err)) {
            menu.close();
            flightStarted();
            return true;
        }
        LOG_ERROR("%s", err.c_str());
        for (char& c : err) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
        menu.showError(err);
        return false;
    };
    // U4: applies the time acceleration rules to this frame: the scale, the HUD and the message.
    auto updateTimeScale = [&](const ActionState& flightActions, bool paused, double frameDtS) {
        TimeScaleInputs in;
        in.aircraft = &sim.aircraft();
        in.ap = &sim.autopilotState();
        in.nav = &sim.navState();
        in.plan = sim.navigator().hasPlan() ? &sim.navigator().plan() : nullptr;
        in.terrain = &sim.terrain();
        in.actions = &flightActions;
        in.throttleAbsolute = pilotControls.stickTuning().throttleAbsolute;
        const std::uint32_t warnings =
            activeWarnings(sim.aircraft(), sim.finalControls(), sim.profile(), hudOptions);
        in.gpwsWarning = gpws.warnings() != 0;
        in.stallWarning = (warnings & warningBit(WarningId::Stall)) != 0;
        in.overspeed = (warnings & warningBit(WarningId::Overspeed)) != 0;
        in.undoOpen = sim.navigator().undoAvailable(sim.aircraft().simTimeS);
        in.paused = paused;
        in.frameDtS = frameDtS;
        const TimeScaleResult r = timeScale.update(in);
        if (r.message) messages.post(r.message);
        if (r.scale != sim.timeScale()) LOG_INFO("time scale %dX", r.scale);
        sim.setTimeScale(r.scale);
        hudOptions.timeScale = r.scale;
    };
    int frame = 0;
    std::uint64_t lastCounter = SDL_GetPerformanceCounter();
    double fpsClockS = 0;
    if (terrainRenderer) {  // W2: load and build the first view before the first frame
        int pw = 0, ph = 0;
        window.drawableSize(pw, ph);
        camera.setViewport(pw, ph);
        for (int pass = 0; pass < 4; ++pass) {
            const AircraftState vs = viewState();
            terrainSvc->update(vs.latDeg, vs.lonDeg);
            terrainSvc->waitForIdle(10.0);
            camera.setPoseFromAircraft(vs);
            if (terrainRenderer->prewarm(camera, 800) == 0) break;
        }
    }

    while (true) {
        const std::uint64_t now = SDL_GetPerformanceCounter();
        const double wallDtS = static_cast<double>(now - lastCounter) / perfFreq;
        lastCounter = now;
        const double dtS = interactive ? std::min(wallDtS, kMaxFrameDtS) : kFixedFrameDtS;
        passStart = now;  // X3

        SDL_Event event;
        while (SDL_PollEvent(&event)) input.handleEvent(event);
        ActionState actions = input.update(dtS);  // P2
        if (!resumeHold) messages.tick(dtS);      // U5: its message stays up
        // I2: a frame the menu owns gives the flight no buttons, also when the menu closes in it.
        // U5: nor does the Start that ends the hold after a resume.
        const bool menuOwnsFrame = menu.active() || resumeHold;
        {  // A9: the tower's button first, as its list takes the D-pad from everything after it
            ActionState hook;
            hook.down[static_cast<int>(Action::RadioCall)] =
                hookRadioList || (hookRadioCall && frame == kHookRadioFrame);
            const bool usable = !menuOwnsFrame && !sim.aircraft().crashed &&
                                !actions.pressed[static_cast<int>(Action::Pause)];
            const traffic::PlayerCalls& calls = sim.radio().playerCalls();
            const RadioPress press =
                radioButton.update(interactive ? actions : hook, calls, dtS, usable);
            if (press.began) timeScale.drop("RADIO");  // said at the next updateTimeScale
            if (press.called) {
                if (press.call != traffic::PlayerCall::None)
                    sim.callTower(press.call);
                else if (calls.no != traffic::RadioNo::None)
                    messages.post(traffic::radioNoText(calls.no));
            }
            if (radioButton.takesDpad()) blockRadioDpad(actions);
        }
        // H4: the map takes MapToggle; while shown it consumes the D-pad / A / B / Y actions.
        ActionState flightActions = actions;
        if (menu.active()) {
            // H5: an open menu owns the input; the map page stays as it was
        } else if (actions.pressed[static_cast<int>(Action::MapToggle)] && !mapShown) {
            mapShown = true;
            mapPage.resetSelection();
        } else if (mapShown) {
            const MapPageResult mr = mapPage.update(
                actions, sim.navigator().hasPlan() ? &sim.navigator().plan() : nullptr);
            Navigator& nav = sim.navigator();
            if (mr.directToLeg >= 1 && nav.hasPlan() &&
                mr.directToLeg < static_cast<int>(nav.plan().legs.size())) {  // N11b: rule 1
                const PlanEditResult edit =
                    directToLegIndex(nav.plan(), mr.directToLeg, planEditContext(sim.aircraft()));
                const bool ok = nav.applyEdit(edit, sim.aircraft().simTimeS);
                postHudLines(messages, edit.message, ok && edit.destructive ? kUndoHint : "");
            }
            if (mr.close) mapShown = false;
            for (Action a : {Action::MenuUp, Action::MenuDown, Action::MenuLeft, Action::MenuRight,
                             Action::MenuAccept, Action::MenuBack, Action::HudDeclutter,
                             Action::TrimNoseUp, Action::TrimNoseDown, Action::FlapsUp,
                             Action::FlapsDown, Action::GearToggle, Action::MapToggle}) {
                flightActions.pressed[static_cast<int>(a)] = false;
                flightActions.down[static_cast<int>(a)] = false;
            }
        }
        if (input.quitRequested()) break;
        // H5: an open menu consumes the input (X/Y/Start are menu buttons there); otherwise the
        // Pause button opens the pause menu.
        if (menu.active()) {
            const PadProbe& probe = input.padProbe();
            MenuSystem::PadProbeView view;
            view.valid = probe.valid;
            view.axis = probe.axis;
            view.sdlCode = probe.sdlCode;
            view.serial = probe.serial;
            menu.setPadProbe(view);
            const MenuResult res = menu.update(menuInputFromActions(actions));
            postHudLines(messages, res.message, res.message2);  // N11b: and its second line
            if (res.settingsChanged) applySettings();
            switch (res.action) {
            case MenuAction::StartFlight:
                // U1: QUICK FLIGHT's view; not on a restart, so what the pilot turned off stays off.
                if (startOrReport(res.scenario)) settings.setFlightView(res.scenario.quickFlight);
                break;
            case MenuAction::RestartFlight: startOrReport(Scenario(sim.scenario())); break;
            case MenuAction::ResumeFlight: menu.close(); break;
            case MenuAction::Quit: quitRequested = true; break;
            case MenuAction::None: break;
            }
        } else {
            Hud::applyActions(flightActions, hudOptions, &messages);  // H2: Action::HudDeclutter
            if (resumeHold) {                                         // U5
                if (actions.pressed[static_cast<int>(Action::Pause)]) resumeHold = false;
            } else if (actions.pressed[static_cast<int>(Action::Pause)]) {
                mapShown = false;
                menu.openPause();
                logPerfSession(300);  // X3: about 10 s new; usually opened before quitting
            }
        }
        if (quitRequested) break;
        state = !menu.active() ? (resumeHold ? AppState::Paused : AppState::Flying)
                               : (menu.fullScreen() ? AppState::Menu : AppState::Paused);
        sim.setPaused(state != AppState::Flying);

        if (state == AppState::Flying) {
            // I2: the press that closed a menu stays in the menu. On the pad A is MenuAccept and
            // GearToggle, so resuming or starting a flight with A used to move the gear.
            ActionState cmdActions = actions;
            if (menuOwnsFrame) {
                clearButtons(flightActions);
                clearButtons(cmdActions);
            }
            pilotControls.setAutopilotEngaged(sim.autopilotState().apEngaged);  // F9: auto trim
            if (interactive)
                pilotControls.update(flightActions, sim.profile(), sim.aircraft(), dtS, sim.pilot(),
                                     &messages);  // P2
            // I2: L2 look layer (frozen while a menu is open, eases back when L2 is released).
            if (interactive) look.update(flightActions, dtS);
            // N6: AP / FD / A/T engage, mode and bug actions.
            if (interactive)
                sim.autopilot().handleActions(cmdActions, sim.aircraft(), sim.navState(), dtS);
            if (interactive &&
                cmdActions.pressed[static_cast<int>(Action::OverlayPreset)]) {  // W6: L3 presets
                world::OverlayToggles layers = settings.overlayToggles();
                const int preset = world::overlayCycle(layers);
                settings.setOverlayToggles(layers);
                if (!menuEnv.settingsPath.empty() && !settings.save(menuEnv.settingsPath))
                    LOG_WARN("settings: cannot write %s", menuEnv.settingsPath.c_str());
                messages.postf("OVERLAYS %s", world::overlayPresetName(preset));
            }
            if (interactive && cmdActions.pressed[static_cast<int>(Action::ViewToggle)]) {  // V1
                settings.externalView = !settings.externalView;
                externalView.reset();
                look.reset();
                if (!menuEnv.settingsPath.empty() && !settings.save(menuEnv.settingsPath))
                    LOG_WARN("settings: cannot write %s", menuEnv.settingsPath.c_str());
                messages.post(settings.externalView ? "VIEW CHASE" : "VIEW COCKPIT");
            }
            if (interactive) {  // X1: altimeter setting (R1 + D-pad up/down, R1 + Select = STD)
                const bool inHg = settings.pressureUnits == PressureUnits::InHg;
                auto pr = [&](Action a) { return cmdActions.pressed[static_cast<int>(a)]; };
                if (pr(Action::BaroStd)) sim.setAltimeterSettingHpa(static_cast<float>(kStdQnhHpa));
                const int steps = (pr(Action::BaroInc) ? 1 : 0) - (pr(Action::BaroDec) ? 1 : 0);
                if (steps != 0) sim.stepAltimeter(steps, inHg);
                if (pr(Action::BaroStd) || steps != 0) {
                    char t[16];
                    formatAltimeterSetting(t, sizeof t, sim.altimeterSettingHpa(), inHg);
                    messages.postf("ALTIMETER %s", t);
                }
            }
            if (interactive) {  // I2: R1 + Y nav source, L1 + Select direct-to
                auto pr = [&](Action a) { return cmdActions.pressed[static_cast<int>(a)]; };
                Navigator& nav = sim.navigator();
                if (pr(Action::NavSourceCycle)) {
                    const NavSource shown = sim.navState().source;
                    const NavSourceSelect next =
                        nextNavSourceSelect(shown, nav.locAvailable(), nav.vorTuned());
                    nav.setSourceSelect(next);
                    const char* text = "NAV SOURCE GPS";
                    if (next == NavSourceSelect::Loc) text = "NAV SOURCE LOC";
                    if (next == NavSourceSelect::Vor) text = "NAV SOURCE VOR";
                    if (shown != NavSource::Loc && shown != NavSource::Vor &&
                        next == NavSourceSelect::Auto)
                        text = "NO LOC OR VOR TUNED";
                    messages.post(text);
                }
                if (pr(Action::DirectTo)) {  // N11b: DIRECT TO NEXT (rule 8)
                    PlanEditResult edit;
                    if (nav.hasPlan())
                        edit = directToNext(nav.plan(), planEditContext(sim.aircraft()));
                    if (edit.ok && nav.applyEdit(edit, sim.aircraft().simTimeS)) {
                        postHudLines(messages, edit.message, "");
                    } else {  // no plan (or it is flown out): pick a waypoint from the list
                        mapShown = false;
                        menu.openDirectTo();
                    }
                }
                if (pr(Action::PlanUndo)) {  // N11b: R1 + Start, Ctrl+Z
                    const double t = sim.aircraft().simTimeS;
                    if (nav.undoAvailable(t))
                        messages.post(undoneMessage(nav.undo(t)).c_str());
                    else
                        messages.post("NOTHING TO UNDO");
                }
            }
            if (interactive) {  // U4: before the simulation advances
                updateTimeScale(flightActions, false, wallDtS);
            } else {
                ActionState hook;  // one press in each of the first frames: 2x, 4x, 8x
                hook.pressed[static_cast<int>(Action::TimeScaleCycle)] =
                    frame < 3 && (2 << frame) <= hookTimeScale;
                updateTimeScale(hook, false, dtS);
            }
            sim.advance(dtS);
            trafficLog.update(sim);                                    // A1
            radioLog.update(sim);                                      // A7
            if (radioWait.update(sim.radio().tower().waiting(), dtS))  // A9
                messages.post("CALL WAITS FOR ITS TURN");
            lightClockS += dtS;
            // F10: what the armed speed brakes did (deployed at touchdown, stowed on a go-around).
            if (sim.speedbrakeEventCount() != shownSpeedbrakeEvents) {
                shownSpeedbrakeEvents = sim.speedbrakeEventCount();
                if (sim.lastSpeedbrakeEvent()) messages.post(sim.lastSpeedbrakeEvent());
            }
        } else {
            updateTimeScale(flightActions, true, wallDtS);  // U4: a pause ends the acceleration
        }
        {  // F6: LOW FUEL at 30 and 15 minutes of endurance
            const AircraftState& as = sim.aircraft();
            const int mins = lowFuel.update(enduranceMin(as.fuelTotalLbs, as.fuelFlowLbsPerHr),
                                            !as.wowAny && as.valid);
            if (mins > 0) {
                messages.postf("LOW FUEL %d MIN", mins);
                timeScale.drop("LOW FUEL");  // U4
            }
        }
        if (hooks.frame) hooks.frame(sim.paused(), gpws.warnings() != 0);  // U2, U5
        if (hooks.session) {  // U1: the score at a touchdown, the debrief when it is over
            LandingScorer& landing = hooks.session->landing();
            if (landing.consumeNews()) {
                messages.drop(kLandingMessageTag);
                const LandingScore* score = landing.last();
                if (score && !score->crashed) {
                    char text[sizeof(Message::text)];
                    landingMessage(*score, text, sizeof text);
                    messages.postFor(text, kLandingMessageS, kLandingMessageTag);
                }
            }
            // Time counts only while the flight is flown, so a menu holds the debrief back.
            const double flownDtS = state == AppState::Flying && !menu.active() ? dtS : 0.0;
            if (landing.debriefDue(sim.aircraft(), flownDtS)) {
                std::optional<ChallengeDebrief> challenge;  // U6
                if (hooks.session->challenge().active())
                    challenge = hooks.session->finishChallenge();
                if (challenge && challenge->result.outcome == ChallengeOutcome::InProgress) {
                    messages.postf("AIRPORT %d OF %d", challenge->result.airports,
                                   challenge->challenge.minAirports);
                } else if (challenge || settings.landingDebrief) {
                    mapShown = false;
                    menu.openDebrief({*landing.last(), hooks.session->entry().flightS,
                                      sim.profile().id, sim.aircraft().crashReason,
                                      std::move(challenge)});
                }
            }
        }
        gpwsToneBuf.clear();
        {  // X2: GPWS-lite; text callouts go to the message queue, tones to S1
            gpws.update(sim.aircraft(), sim.profile(), &sim.navState(), sim.terrain(),
                        &sim.navDb());
            for (GpwsEvent ev; gpws.consumeEvent(ev);) {
                radioQuiet.heard();  // A7
                if (ev.kind == GpwsEventKind::Callout || ev.kind == GpwsEventKind::TooLowGear ||
                    ev.kind == GpwsEventKind::TooLowFlaps)
                    messages.post(ev.text);
                // S2: spoken when the clip is loaded (and the voice is on), else the X2 tone.
                audio::AlertKind kind = audio::AlertKind::Callout;
                switch (ev.kind) {
                case GpwsEventKind::Callout: kind = audio::AlertKind::Callout; break;
                case GpwsEventKind::SinkRate: kind = audio::AlertKind::SinkRate; break;
                case GpwsEventKind::Terrain: kind = audio::AlertKind::Terrain; break;
                case GpwsEventKind::PullUp: kind = audio::AlertKind::PullUp; break;
                case GpwsEventKind::TooLowGear: kind = audio::AlertKind::TooLowGear; break;
                case GpwsEventKind::TooLowFlaps: kind = audio::AlertKind::TooLowFlaps; break;
                }
                gpwsToneBuf.push_back(
                    audio::alertEvent(kind, ev.valueFt, settings.gpwsVoice ? &voiceBank : nullptr));
            }
        }
        if (sim.trafficAlert().count() != seenTrafficAlerts) {  // A3: said once, and 1x
            seenTrafficAlerts = sim.trafficAlert().count();
            gpwsToneBuf.push_back(audio::alertEvent(audio::AlertKind::Traffic, 0,
                                                    settings.gpwsVoice ? &voiceBank : nullptr));
            timeScale.drop("TRAFFIC");  // takes effect at the next updateTimeScale
            radioQuiet.heard();         // A7
            LOG_INFO("TRAFFIC t=%.1f s: %s", sim.aircraft().simTimeS, sim.trafficAlert().text());
        }
        radioQuiet.update(sim, gpws.warnings() != 0);  // A7: for the next traffic tick
        if (audioEngine.deviceOpen()) {  // S1: sim state -> audio params and one-shot events
            const AircraftState& as = sim.aircraft();
            audio::AudioFrameInput ain;
            ain.state = &as;
            ain.profile = &sim.profile();
            const AutopilotState& apState = sim.autopilotState();
            ain.ap = &apState;
            ain.stallWarning = (activeWarnings(as, sim.finalControls(), sim.profile(), hudOptions) &
                                warningBit(WarningId::Stall)) != 0;
            ain.minimumsAlert = navHud.consumeMinimumsAlert();
            ain.paused = state != AppState::Flying;
            ain.volumePct = settings.volumePct;  // live: H5's settings menu edits it
            ain.dtS = static_cast<float>(dtS);
            // S3: what the wheels roll on, and rain on the windshield (snow makes no sound).
            ain.groundSoft =
                groundSurface.update(as, &sim.navDb(), ain.dtS) == audio::GroundKind::Grass;
            const world::Precip& precip = sim.weather().conditions().precip;
            if (precip.kind == world::PrecipKind::Rain)
                ain.rain01 =
                    world::precipAmount01(precip, precipTopFtMsl, static_cast<float>(as.altMslFt));
            audioEvents.clear();
            audioControl.update(ain, audioParams, audioEvents);
            // A8: before this frame's alerts are posted, so that they cut a call said now.
            audioParams.radioGain01 = audio::radioVolumeGain(settings.radioVolume);
            switch (radioTalker.update(sim.radioCall(), sim.timeScale())) {
            case audio::RadioTalker::Action::Say: audioEngine.say(radioTalker.speech()); break;
            case audio::RadioTalker::Action::Stop: {
                audio::AudioEvent stop;
                stop.type = audio::AudioEventType::RadioStop;
                audioEngine.postEvent(stop);
                break;
            }
            case audio::RadioTalker::Action::None: break;
            }
            if (!ain.paused)  // X2: GPWS tones
                audioEvents.insert(audioEvents.end(), gpwsToneBuf.begin(), gpwsToneBuf.end());
            audioEngine.update(audioParams, audioEvents);
        }
        // W1: once per frame (also while paused, so tiles keep arriving).
        const AircraftState view = viewState();  // W2
        if (terrainSvc) terrainSvc->update(view.latDeg, view.lonDeg);

        // P2: log new feedback messages (until the HUD draws them)
        shownMessages = std::max(shownMessages, messages.totalPosted() - messages.size());
        for (; shownMessages < messages.totalPosted(); ++shownMessages)
            LOG_INFO(
                "%s",
                messages.newest(static_cast<int>(messages.totalPosted() - shownMessages - 1)).text);

        int w = 0, h = 0;
        window.drawableSize(w, h);
        camera.setViewport(w, h);
        // I2: the look angles (or the FSIM_LOOK_DEG screenshot hook).
        if (lookHoldYawDeg != 0 || lookHoldPitchDeg != 0)
            camera.setPoseFromAircraft(view, static_cast<float>(degToRad(lookHoldYawDeg)),
                                       static_cast<float>(degToRad(lookHoldPitchDeg)));
        else
            camera.setPoseFromAircraft(view, look.yawRad(), look.pitchRad());
        // V1: chase view (not on the map page or behind a full-screen menu).
        const bool chase = settings.externalView && state != AppState::Menu && !mapShown;
        if (sim.profile().id != externalViewProfile) {
            externalView.setAircraft(sim.profile());
            externalViewProfile = sim.profile().id;
        }
        if (chase) {
            const bool held = lookHoldYawDeg != 0 || lookHoldPitchDeg != 0;
            externalView.placeCamera(
                camera, view, held ? static_cast<float>(degToRad(lookHoldYawDeg)) : look.yawRad(),
                held ? static_cast<float>(degToRad(lookHoldPitchDeg)) : look.pitchRad(),
                &sim.terrain(), dtS);
        }
        world::UtcTime skyUtc;  // U3
        if (skyClock.advance(sim.aircraft().simTimeS, skyUtc)) atmosphere.setUtc(skyUtc);
        atmosphere.setObserver(camera.eyeGeo().latDeg, camera.eyeGeo().lonDeg,  // W4
                               ftToM(view.altAglFt));
        // W10: the landing light goes with the aircraft, the wet look with the weather.
        atmosphere.setLamp(world::landingLampFor(
            view, static_cast<float>(radToDeg(atmosphere.sun().elevationRad)), camera.eyeEcef()));
        airports.setWetness01(world::wetSurface01(sim.weather().conditions().precip));
        passEnd(PerfPass::Update);  // X3
        renderer.render(camera, w, h);
        passEnd(PerfPass::Terrain);
        const bool cloudsOn = state != AppState::Menu && !mapShown;
        if (cityOk && cloudsOn)  // W9c: before the airports, whose lights write no depth
            city.render(camera, atmosphere);
        else
            city.clearFrame();
        passEnd(PerfPass::City);
        airports.render(camera, w, h, lightClockS);  // W5: after the ground; U4: flashers at 1x
        passEnd(PerfPass::Airports);
        if (cloudsOn)  // W9b: before the traffic and the clouds, which cover them
            landmarks.render(camera, h, atmosphere, lightClockS);
        else
            landmarks.clearFrame();
        passEnd(PerfPass::Landmarks);
        // A2: traffic, before the clouds so that a layer covers what is behind it.
        const bool trafficOn = sim.traffic().enabled();
        world::TrafficDrawInputs trafficInputs{};  // also for the map symbols
        double trafficMs = 0;
        if (trafficOn) {
            if (sim.traffic().typeCount() != trafficRenderer.typeCount())
                loadTrafficModels(paths, sim.traffic(), trafficRenderer);
            trafficInputs = world::trafficDrawInputs(sim.traffic(), sim.trafficAlpha());
        }
        if (trafficOn && cloudsOn) {
            trafficRenderer.render(camera, w, h, trafficInputs, trafficLimiter.limit(), atmosphere,
                                   clouds.deck(), lightClockS);
            trafficRenderer.renderParked(camera, h, &sim.traffic().parked(0),  // A6
                                         traffic::kMaxParkedGroups, atmosphere);
            passEnd(PerfPass::Model);
            trafficMs = perf.passMs[static_cast<int>(PerfPass::Model)];  // added back below
        } else {
            trafficRenderer.clearFrame();
        }
        // W7 clouds (blended, no depth writes) before the chase model, so the aircraft stays in
        // view inside a cloud; a layer surface is always farther away than the model.
        if (cloudsOn) clouds.render(camera, atmosphere);
        passEnd(PerfPass::Clouds);
        if (trafficOn && cloudsOn) trafficRenderer.renderAfterClouds(camera);  // A2: timed as Model
        if (chase) externalView.render(camera, view, atmosphere.light());      // V1: one draw
        passEnd(PerfPass::Model);
        perf.passMs[static_cast<int>(PerfPass::Model)] += trafficMs;  // A2
        {  // W10: rain and snow, in front of the model and behind the overlays; timed as Clouds
            world::PrecipInputs rain;
            rain.precip = sim.weather().conditions().precip;
            rain.topFtMsl = precipTopFtMsl;
            rain.eyeAltMslFt = static_cast<float>(mToFt(camera.eyeGeo().altMslM));
            rain.windFromTrueDeg = view.windFromTrueDeg;
            rain.windKt = view.windKt;
            rain.eyeVelNedMps[0] = view.velNorthMps;
            rain.eyeVelNedMps[1] = view.velEastMps;
            rain.eyeVelNedMps[2] = view.velDownMps;
            rain.maxDrops = renderQualityFor(settings.graphicsQuality).precipDrops;
            rain.viewShown = cloudsOn;
            precipitation.render(camera, atmosphere, rain, view.simTimeS, h);
            if (precipitation.lastDrawCalls() > 0) {
                const double cloudsMs = perf.passMs[static_cast<int>(PerfPass::Clouds)];
                passEnd(PerfPass::Clouds);
                perf.passMs[static_cast<int>(PerfPass::Clouds)] += cloudsMs;
            }
        }
        {  // W6: route, vertical path, airports, runway outlines (at most 4 draws)
            // H10: route and path in AUTO show only at FULL declutter (a Y press applies next frame).
            const world::OverlayToggles layers = world::resolveOverlay(
                settings.overlayToggles(), hudOptions.declutter == Declutter::Full);
            const bool layersOn = layers.route || layers.vpath || layers.airports || layers.runways;
            const bool showOverlays =
                layersOn && state != AppState::Menu && !mapShown && !opt.glyphSheet;
            if (showOverlays) {
                worldOverlay.render(
                    camera, sim.navigator().hasPlan() ? &sim.navigator().plan() : nullptr,
                    &sim.navDb(), &sim.terrain(), layers, settings.overlayAirportRadiusNm,
                    sim.navState().turnRadiusNm);  // N10: fly-by arcs
            } else {
                worldOverlay.clearFrame();
            }
        }
        passEnd(PerfPass::Overlay);
        int hudDraws = 0;  // X3
        {  // H2: HUD every frame (H1's --glyph-sheet debug view replaces it when requested)
            // H5: the pause menu says PAUSED itself. U5: a resumed flight has no menu open.
            hudOptions.paused = resumeHold && !menu.active();
            hudOptions.externalView = chase;  // V1: status strip and messages only
            hudOptions.approachLoaded = sim.navState().approachName[0] != 0;  // H9: REF / APP
            hudOptions.magVarDeg =
                sim.navDb().magVarDeg(sim.aircraft().latDeg, sim.aircraft().lonDeg);
            {  // H3: nav / autopilot state for the overlay (or a canned one with --hud-fake)
                NavState hudNav = sim.navState();
                AutopilotState hudAp = sim.autopilotState();
                std::uint32_t fakeWarn = 0;
                if (!opt.hudFake.empty() && hudFake(opt.hudFake, frame, sim.aircraft(),
                                                    hudOptions.magVarDeg, hudNav, hudAp, fakeWarn))
                    hudOptions.extraWarnings = fakeWarn;
                else
                    hudOptions.extraWarnings =
                        hudAp.disconnectWarning ? warningBit(WarningId::ApOff) : 0;
                hudOptions.extraWarnings |= gpws.warnings();  // X2
                if (sim.trafficAlert().active())              // A3
                    hudOptions.extraWarnings |= warningBit(WarningId::Traffic);
                hudOptions.trafficText = sim.trafficAlert().text();  // "" without one
                navHud.setStates(hudNav, hudAp);
            }
            world::TrafficSymbols trafficMarks;  // A2: for the map page and the mini nav
            auto trafficSymbolsNow = [&]() -> const world::TrafficSymbols* {
                if (!trafficOn) return nullptr;
                const AircraftState& a = sim.aircraft();
                trafficMarks = world::trafficSymbols(trafficInputs, a.latDeg, a.lonDeg, a.altMslFt);
                return &trafficMarks;
            };
            hud2d.begin(w, h);
            if (opt.glyphSheet)
                drawGlyphSheet(hud2d);  // H1
            else if (mapShown) {        // H4
                mapPage.draw(hud2d, sim.aircraft(), sim.navState(),
                             sim.navigator().hasPlan() ? &sim.navigator().plan() : nullptr,
                             sim.navDb(), hudOptions.magVarDeg, trafficSymbolsNow());
                Hud::drawTimeScale(hud2d, hudOptions.timeScale);  // U4
            } else if (state != AppState::Menu) {
                const auto drawMiniNav = [&](Renderer2D& r) {
                    miniNav.draw(r, sim.aircraft(), sim.navState(),
                                 sim.navigator().hasPlan() ? &sim.navigator().plan() : nullptr,
                                 settings.hudMiniNavRangeNm, trafficSymbolsNow());
                };
                HudInset inset(drawMiniNav);
                const bool miniNavOn =
                    !chase && miniNavShown(settings.miniNavOn(), hudOptions.declutter, false);
                hud.draw(hud2d, camera, sim.aircraft(), sim.finalControls(), sim.profile(),
                         messages, hudOptions, miniNavOn ? &inset : nullptr);
                worldOverlay.drawLabels(hud2d);  // W6
                // A7: in the chase view too (this branch draws both), not at MIN.
                if (hudOptions.declutter != Declutter::Min)
                    if (const traffic::RadioExchange* call = sim.radioCall())
                        drawRadioPanel(hud2d, call->text, hudBaseColor(hudOptions.color));
            }
            if (showFps && !opt.glyphSheet && state != AppState::Menu) {  // X3: the device has
                char line[48];  // no window title, so show_fps also puts the last second here
                if (shownPerf.frames > 0)
                    std::snprintf(line, sizeof line, "%.0f FPS %.1f MS", shownPerf.fps(),
                                  shownPerf.meanFrameMs());
                else
                    std::snprintf(line, sizeof line, "-- FPS");
                const Color c = colors::kWhite.withAlpha(0.85f);
                const HudRect& z = hudzones::kFpsReadout;  // X3c: a zone the chase layout avoids
                hud2d.text(hud2d.leftX() + z.x, z.y + 9, line, TextSize::S, c);
                if (shownPerf.frames > 0) {
                    std::snprintf(line, sizeof line, "CPU %.1f MS", shownPerf.meanCpuMs());
                    hud2d.text(hud2d.leftX() + z.x, z.y + 25, line, TextSize::S, c);
                }
            }
            hud2d.end();
            hudDraws = hud2d.stats().drawCalls;  // X3
            // A9: the list while the button is held, at every declutter level, in the chase view
            // and over the map. Its own batch, so its plate covers the HUD strokes beneath.
            if (radioButton.listOpen() && !menu.active() && !opt.glyphSheet) {
                hud2d.begin(w, h);
                const traffic::PlayerCalls& calls = sim.radio().playerCalls();
                drawRadioList(hud2d, calls, calls.station, hudBaseColor(hudOptions.color));
                hud2d.end();
                hudDraws += hud2d.stats().drawCalls;
            }
            if (menu.active()) {  // H5: own batch, so its panels cover the HUD strokes beneath
                hud2d.begin(w, h);
                menu.draw(hud2d);
                hud2d.end();
                hudDraws += hud2d.stats().drawCalls;
            }
        }
        passEnd(PerfPass::Hud);
        ++frame;

        if (frames > 0 && frame >= frames) {
            if (!opt.screenshotPath.empty() &&
                !gfx::saveScreenshotPng(window.gl(), w, h, opt.screenshotPath))
                return 1;
            printSummary(sim, sim.aircraft().simTimeS);
            if (terrainRenderer) LOG_INFO("%s", terrainRenderer->stats().summary().c_str());  // W2
            if (!obstacles.empty()) LOG_INFO("%s", landmarks.stats().summary().c_str());      // W9b
            if (city.stats().tilesHeld > 0 || city.stats().drawnFrames > 0)                   // W9c
                LOG_INFO("%s", city.stats().summary().c_str());
            break;
        }
        window.swap();
        passEnd(PerfPass::Swap);

        {  // X3: one frame of timing, filed under what it showed
            perf.frameMs = static_cast<double>(passStart - now) * 1000.0 / perfFreq;
            perf.scene = state != AppState::Flying ? PerfScene::Menu
                         : mapShown                ? PerfScene::Map
                         : chase                   ? PerfScene::Chase
                                                   : PerfScene::Cockpit;
            perf.sky = !cloudsOn                          ? PerfSky::Clear
                       : clouds.lastInsideAlpha() > 0.01f ? PerfSky::Inside
                       : clouds.lastDrawCalls() > 0       ? PerfSky::Layer
                                                          : PerfSky::Clear;
            const world::TerrainRenderStats* ts =
                terrainRenderer ? &terrainRenderer->stats() : nullptr;
            perf.terrainTriangles = ts ? ts->triangles : 0;
            perf.drawCalls = (ts ? ts->drawCalls : 0) + airports.stats().drawCalls +  // X3c
                             clouds.lastDrawCalls() + (chase ? externalView.lastDrawCalls() : 0) +
                             worldOverlay.lastDrawCalls() + hudDraws;
            perf.drawCalls += trafficRenderer.stats().drawCalls;  // A2
            perf.drawCalls += precipitation.lastDrawCalls();      // W10
            perf.terrainTriangles += trafficRenderer.stats().triangles;
            perf.drawCalls += landmarks.stats().drawCalls;  // W9b
            perf.terrainTriangles += landmarks.stats().triangles;
            perf.drawCalls += city.stats().drawCalls;  // W9c
            perf.terrainTriangles += city.stats().triangles;
            if (perfSkipFrames > 0) {
                --perfSkipFrames;
            } else {
                frameStats.add(perf);
                // A2: scripted runs keep the top limit, so they stay deterministic.
                const bool flown =
                    perf.scene == PerfScene::Cockpit || perf.scene == PerfScene::Chase;
                if (interactive && trafficOn && flown && trafficLimiter.update(perf.frameMs))
                    LOG_INFO("traffic: %d models at most (frame time)", trafficLimiter.limit());
            }
        }
        perfSessionClockS += wallDtS;
        if (perfSessionClockS >= 120.0) {
            perfSessionClockS = 0;
            logPerfSession(300);
        }
        fpsClockS += wallDtS;
        if (fpsClockS >= 1.0) {
            if (showFps) {
                const AircraftState& s = sim.aircraft();
                char title[160];
                std::snprintf(title, sizeof title, "Pocket Vectors | %.0f fps | %.0f kt | %.0f ft",
                              frameStats.window().fps(), s.iasKt, s.altMslFt);
                window.setTitle(title);
                LOG_INFO("%s%s | %dX", frameStats.windowLine().c_str(),
                         gpuClock.windowTag().c_str(),
                         sim.timeScale());  // X3, X3c: the GPU clock, U4: the time scale
                if (terrainRenderer)
                    LOG_INFO("%s", terrainRenderer->stats().summary().c_str());               // W2
                if (!obstacles.empty()) LOG_INFO("%s", landmarks.stats().summary().c_str());  // W9b
                if (city.stats().tilesHeld > 0 || city.stats().drawnFrames > 0)               // W9c
                    LOG_INFO("%s", city.stats().summary().c_str());
            }
            shownPerf = frameStats.window();  // X3: the on-screen readout shows the last second
            frameStats.resetWindow();
            fpsClockS = 0;
        }
    }
    logPerfSession(1);  // X3
    return 0;
}

}  // namespace

int App::run() {
    // P3: settings first (they live in the conf root), then the final paths (CLI > settings).
    const Paths confPaths = Paths::resolve({options_.assetDir, "", options_.confDir});
    Settings settings;
    settings.load(confPaths.asset("assets/settings_default.ini"), confPaths.conf("settings.ini"));
    const Paths paths = Paths::resolve(effectivePathOverrides(options_, settings));
    const bool interactiveRun = !options_.headless && options_.frames == 0 &&
                                options_.screenshotPath.empty();  // P3: only these save state

    if (!options_.headless) {
        // The log file lives in the writable conf root. Headless runs log to stderr only.
        if (makeDirs(paths.confRoot())) log::openFile(paths.conf("log.txt"));
    }

    Scenario scenario;
    std::string error;
    const std::string lastFlightPath = paths.conf("last_flight.ini");
    std::string scenarioPath = options_.scenarioPath;
    if (scenarioPath.empty() && options_.resume) {  // P3; U5: resume.ini wins, see below
        if (fileExists(lastFlightPath)) scenarioPath = lastFlightPath;
    }
    std::string aircraftId = options_.aircraftId;  // P3: --aircraft > last_aircraft setting
    if (aircraftId.empty() && interactiveRun && scenarioPath.empty() && !options_.resume)
        aircraftId = settings.lastAircraft;
    if (!scenarioPath.empty() &&
        !loadScenario(paths.resolveInputFile(scenarioPath), scenario, error)) {
        LOG_ERROR("%s", error.c_str());
        return 2;
    }
    // U6: a file with a [challenge] section is flown as that challenge, wherever it is.
    std::optional<Challenge> fileChallenge;
    if (!scenarioPath.empty()) {
        Challenge c;
        std::string why;
        if (loadChallenge(paths.resolveInputFile(scenarioPath), c, why)) {
            scenario = c.scenario;
            fileChallenge = std::move(c);
        } else if (why != "no [challenge] section") {
            LOG_WARN("challenge %s: %s", scenarioPath.c_str(), why.c_str());
        }
    }

    // Missing data never crashes (ARCHITECTURE section 8): the synthetic world is always there.
    // N2: with a nav pack at <data root>/nav (nav.ini present) use CsvNavDatabase, which merges XTST
    // in; otherwise the synthetic XTST-only database.
    std::unique_ptr<NavDatabase> navDbOwner;
    const std::string navDir = paths.data("nav");
    if (fileExists(Paths::join(navDir, "nav.ini"))) {
        auto csvNav = std::make_unique<CsvNavDatabase>();
        std::string navError;
        if (csvNav->load(navDir, navError))
            navDbOwner = std::move(csvNav);
        else
            LOG_ERROR("nav database: %s; using the synthetic database", navError.c_str());
    }
    const bool csvNavLoaded = navDbOwner != nullptr;
    if (!navDbOwner) navDbOwner = std::make_unique<SyntheticNavDb>();
    const NavDatabase& navDb = *navDbOwner;
    // W9b: the pack's obstacles, less those a position error would put in the way at a runway.
    // Before sim: it keeps a pointer to them.
    world::ObstacleDb obstacles;
    if (csvNavLoaded) {
        obstacles.load(Paths::join(navDir, "obstacles.csv"));
        world::removeNearRunways(obstacles, navDb);
    }
    FlatTerrain terrain;

    // W1: with a terrain pack at <data root>/terrain (pack.ini present) use TerrainService, else
    // keep FlatTerrain. F3: either way it is the flight model's ground (Simulation::init).
    std::unique_ptr<terrain::TerrainService> terrainSvc;
    const std::string terrainDir = paths.data("terrain");
    if (fileExists(Paths::join(terrainDir, "pack.ini"))) {
        auto svc = std::make_unique<terrain::TerrainService>(terrainDir);
        if (svc->isOpen())
            terrainSvc = std::move(svc);
        else
            LOG_ERROR("terrain pack: %s; using flat terrain", svc->error().c_str());
    }
    TerrainQuery& terrainQuery = terrainSvc ? static_cast<TerrainQuery&>(*terrainSvc) : terrain;
    // U5: conf/resume.ini, when it can be flown here. Everything else falls back to the last flight.
    const auto loadResumeFile = [&](Scenario& out) {
        std::string why;
        const TerrainCoversFn covered = [&](double latDeg, double lonDeg) {
            return !terrainSvc || terrainSvc->pack().finestLevelAt(latDeg, lonDeg) >= 0;
        };
        if (loadResume(paths.conf("resume.ini"), navDb, paths.asset("assets/aircraft"), covered,
                       out, why))
            return true;
        if (!why.empty()) LOG_WARN("resume: %s", why.c_str());
        return false;
    };
    Scenario resumable;
    const bool haveResume = !options_.headless && loadResumeFile(resumable);
    if (options_.scenarioPath.empty() && options_.resume) {
        if (haveResume)
            scenario = resumable;
        else if (scenarioPath.empty())
            LOG_WARN("--resume: no last flight saved; starting the default flight");
    }
    // W5: the start airport's runway pads exist with or without a window (AirportRenderer keeps
    // them in sync with the active airport set afterwards).
    const auto prepareGround = [&](const Scenario& sc) {
        if (const Airport* ap = navDb.findAirport(sc.airportIdent)) {
            terrain.setElevationM(static_cast<float>(ftToM(ap->elevFt)));
            world::registerAirportFlatten(*ap, terrainQuery);
        }
        if (sc.resume && sc.resume->onGround)  // U5: parked at another airport
            for (const Airport* ap :
                 navDb.nearestAirports(sc.resume->latDeg, sc.resume->lonDeg, 4, 3.0f))
                world::registerAirportFlatten(*ap, terrainQuery);
    };
    prepareGround(scenario);

    Simulation sim(paths, navDb, terrainQuery);
    sim.setObstacles(&obstacles);  // W9b
    // X1: weather options from the settings (re-read for each menu-started flight below)
    auto applyWeatherOptions = [&]() {
        sim.setWeatherOptions(
            {settings.weatherMetar, settings.weatherGusts, settings.weatherTurbulence});
    };
    applyWeatherOptions();
    sim.setRadioChatter(settings.radioChatter);  // A7: in every run mode
    // A9: who the player is on the radio. Made once and kept; the runs that save nothing make none.
    if (interactiveRun) {
        std::random_device device;
        const std::uint64_t seed = static_cast<std::uint64_t>(device()) << 32 | device();
        if (settings.ensureRegistration(seed) && !settings.save(paths.conf("settings.ini")))
            LOG_WARN("settings: cannot write %s", paths.conf("settings.ini").c_str());
    }
    sim.setRegistration(settings.registration);  // every flight of this run
    // A1: the TRAFFIC setting and a new seed for each flight. Only an interactive run has them;
    // the others fly the scenario's [traffic] or none.
    auto applyTrafficDefaults = [&]() {
        if (!interactiveRun) return;
        std::random_device seed;
        sim.setTrafficDefaults(settings.traffic, seed());
    };
    applyTrafficDefaults();
    // F3: spawn gating needs finished tiles integrated while it waits for the start detail.
    if (terrainSvc)
        sim.setTerrainPump([svc = terrainSvc.get()](double latDeg, double lonDeg) {
            svc->update(latDeg, lonDeg);
        });
    // U5: a resume the flight model refuses starts the same flight from its beginning.
    const auto initFlight = [&](const Scenario& sc, const std::string& aircraft, std::string& err) {
        if (sim.init(sc, aircraft, err)) return true;
        if (!sc.resume) return false;
        LOG_WARN("resume: %s; starting the flight again", err.c_str());
        Scenario original = sc;
        original.resume.reset();
        return sim.init(original, aircraft, err);
    };
    if (!initFlight(scenario, aircraftId, error)) {
        LOG_ERROR("%s", error.c_str());
        return 2;
    }
    if (terrainSvc) {  // W1: start loading detail around the start position
        terrainSvc->prefetch(sim.startCondition().latDeg, sim.startCondition().lonDeg, 15000.0f);
        terrainSvc->update(sim.aircraft().latDeg, sim.aircraft().lonDeg);
    }
    if (!options_.tracePath.empty() && !sim.openTrace(options_.tracePath)) {
        LOG_ERROR("cannot write trace file '%s'", options_.tracePath.c_str());
        return 2;
    }

    // H5: no --scenario / --resume on an interactive run (the device launch) shows the main menu.
    const bool startInMenu = interactiveRun && options_.scenarioPath.empty() && !options_.resume;
    bool flightBegun = false;  // a menu-started flight exists (else the default one stays unsaved)

    // U2, U5: the flight log and the resume files (interactive runs only, like last_flight.ini).
    // U1: the session runs in every run (the landing score); the others write nothing, unless the
    // dev hook FSIM_FLIGHT_LOG=<file> names a log for them.
    FlightSession::Files files;
    if (interactiveRun)
        files = {paths.conf("flightlog.csv"), paths.conf("flightlog_open.csv"),
                 paths.conf("resume.ini"), paths.conf("resume_plan.fms")};
    else if (const char* env = std::getenv("FSIM_FLIGHT_LOG"))
        files.log = env;
    FlightSession session(sim, navDb, files);
    // U6: the results are saved by interactive runs, and by the dev hook FSIM_CHALLENGE_RESULTS.
    std::string resultsPath;
    if (interactiveRun)
        resultsPath = paths.conf("challenges.csv");
    else if (const char* env = std::getenv("FSIM_CHALLENGE_RESULTS"))
        resultsPath = env;
    session.setChallenges(
        [&](const std::string& id, Challenge& out) {
            if (fileChallenge && fileChallenge->id == id) {
                out = *fileChallenge;
                return true;
            }
            std::string why;
            return loadChallenge(paths.asset("assets/challenges/" + id + ".ini"), out, why);
        },
        resultsPath);
    if (interactiveRun) session.recover();
    const auto rememberFlight = [&]() {  // P3
        Scenario last = sim.scenario();
        last.aircraftId = sim.profile().id;
        writeLastFlight(lastFlightPath, last);
        // U1, U6: a quick flight's or a challenge's aircraft was not the player's choice.
        if (!last.quickFlight && last.challengeId.empty()) settings.lastAircraft = last.aircraftId;
    };
    const auto flightBegins = [&]() {
        session.started();
        if (!interactiveRun) return;
        rememberFlight();  // U5: also here, because Select + Start can kill the game
    };

    FlightHooks hooks;
    hooks.loadResume = loadResumeFile;
    hooks.session = &session;  // U1
    hooks.frame = [&](bool paused, bool gpwsWarning) { session.frame(paused, gpwsWarning); };
    hooks.begin = [&](const Scenario& sc, std::string& err) {
        session.beforeStart();
        prepareGround(sc);
        applyWeatherOptions();   // X1
        applyTrafficDefaults();  // A1
        if (!initFlight(sc, "", err)) return false;
        flightBegun = true;
        flightBegins();
        if (terrainSvc) {
            terrainSvc->prefetch(sim.startCondition().latDeg, sim.startCondition().lonDeg,
                                 15000.0f);
            terrainSvc->update(sim.aircraft().latDeg, sim.aircraft().lonDeg);
        }
        return true;
    };
    if (!startInMenu) {  // --scenario / --resume start flying at once
        settings.setFlightView(sim.scenario().quickFlight);  // U1
        flightBegins();
    }
    const int rc = options_.headless ? runHeadless(sim, options_, terrainSvc.get(), session)
                                     : runWindowed(sim, options_, paths, terrainSvc.get(), settings,
                                                   hooks, obstacles, startInMenu);
    session.quit();
    if (rc == 0 && interactiveRun && (!startInMenu || flightBegun)) {  // P3: remember the flight
        rememberFlight();
        settings.save(paths.conf("settings.ini"));
    }
    log::closeFile();
    return rc;
}

}  // namespace fsim

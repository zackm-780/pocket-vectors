#pragma once
// P3: user settings (conf/settings.ini over assets/settings_default.ini), safe file writes and the
// "resume last flight" file (conf/last_flight.ini, a scenario-compatible INI).
//
// Precedence everywhere: command line > settings.ini > settings_default.ini > built-in defaults.
// Every value is clamped / validated on load, so a hand-edited file can never produce an invalid
// Settings. Missing or corrupt files fall back to the defaults with a log line.

#include <cstdint>
#include <string>

#include "app/Cli.h"
#include "app/Scenario.h"
#include "audio/AudioTypes.h"  // A8
#include "core/Paths.h"
#include "input/PilotControls.h"
#include "traffic/RadioCalls.h"       // A7
#include "world/WorldOverlayLogic.h"  // H10

namespace fsim {

enum class HudColor { Green, White, Amber };
enum class HudDeclutter { Full, Std, Min };
enum class PressureUnits { Hpa, InHg };
enum class GraphicsQuality { Low, Med, High };
enum class ThrottleMode { Rate, Absolute };
using RadioVolume = audio::RadioVolume;  // A8: Low, Normal, High

struct Settings {
    std::string dataDir;           // empty = <asset root>/data
    float fovVerticalDeg = 55.0f;  // 30..110
    bool showFps = false;
    HudColor hudColor = HudColor::Green;
    HudDeclutter hudDeclutterDefault = HudDeclutter::Std;
    bool hudMiniNav = false;         // H7: track-up inset, off until the player turns it on
    float hudMiniNavRangeNm = 0.0f;  // 0 = follow the next waypoint (2..20 NM); else a fixed range
    PressureUnits pressureUnits = PressureUnits::Hpa;
    int simHz = 120;  // 120 | 60 (stored; the fixed step is still core/SimTime.h kSimHz)
    GraphicsQuality graphicsQuality = GraphicsQuality::Med;
    int volumePct = 80;  // 0..100
    bool assistAutoRudder = false;
    bool assistAutoTrim = false;
    bool assistPitchDamper = false;  // F9: pitch-rate damping near the stick centre
    ThrottleMode throttleMode = ThrottleMode::Rate;
    float pitchSens = 1.0f, rollSens = 1.0f, rudderSens = 1.0f;  // 0.25..2
    float pitchExpo = 0.0f, rollExpo = 0.0f, rudderExpo = 0.0f;  // 0..1
    // X1: weather
    bool weatherMetar = true;        // use <data>/weather/<ICAO>.txt when the airport has one
    bool weatherGusts = true;        // gusts from the scenario or METAR
    float weatherTurbulence = 0.0f;  // 0..1 light turbulence (scenario value wins)
    // W6: world overlays. Radius clamps to 5..80 NM. H10: route and path are auto | on | off
    // (auto: shown only at FULL HUD declutter); airports and runways stay off until turned on.
    world::OverlayMode overlayRoute = world::OverlayMode::Auto;
    world::OverlayMode overlayVpath = world::OverlayMode::Auto;
    bool overlayAirports = false;
    bool overlayRunways = false;
    float overlayAirportRadiusNm = 25.0f;
    // V1: external chase view instead of the cockpit (L2 + L3 toggles and saves it).
    bool externalView = false;
    // W7: clouds. auto = the scenario's [clouds], else the METAR; off = none; few / sct / bkn /
    // ovc = one layer at cloudBaseFt above the field (500..12000).
    world::CloudMode clouds = world::CloudMode::Auto;
    float cloudBaseFt = 2500.0f;
    traffic::TrafficDensity traffic = traffic::TrafficDensity::Light;  // A1: other aircraft
    traffic::RadioChatter radioChatter = traffic::RadioChatter::Key;   // A7: radio calls
    // A8: the radio calls spoken (off: text only), and how loud.
    bool radioVoice = true;
    RadioVolume radioVolume = RadioVolume::Normal;
    // A9: the player's own calls spoken too (off: the tower only). And the US registration the
    // player is called by, "N4152B": made once (ensureRegistration) and kept. Empty: none yet.
    bool radioOwnVoice = true;
    std::string registration;
    // S2: spoken GPWS callouts (off: the X2 tones).
    bool gpwsVoice = true;
    // S2 part A: audio buffer in samples, read at start. 0 = automatic (1024 under PortMaster,
    // else 512); otherwise a power of two in 256..4096 (audio::audioBufferSamples).
    int audioBufferSamples = 0;
    // X3: glFinish after each render pass so the frame timing holds GPU time (read at start).
    bool perfGpuSync = false;
    // U1: the debrief after a landing or a crash; off leaves only the message.
    bool landingDebrief = true;
    std::string lastAircraft;

    // U1: QUICK FLIGHT's view, for the present flight only: never read from or written to a file.
    bool routeThisFlight = false, miniNavThisFlight = false;
    // A flight starts: QUICK FLIGHT turns the route overlay and the mini nav on for it.
    void setFlightView(bool quickFlight) { routeThisFlight = miniNavThisFlight = quickFlight; }
    // U1: the mini nav as shown; setMiniNav is the pilot's choice and ends the flight's own.
    bool miniNavOn() const { return hudMiniNav || miniNavThisFlight; }
    void setMiniNav(bool on) {
        hudMiniNav = on;
        miniNavThisFlight = false;
    }

    // Parses settings text onto *this (keys that are absent or invalid keep their current value;
    // invalid values are logged). Returns the number of rejected values.
    int applyText(const std::string& text);
    // Loads `defaultsPath` then `userPath` on top. Missing/unreadable files are logged and
    // skipped. Always leaves a valid Settings. Returns false if the override file existed but was
    // unreadable.
    bool load(const std::string& defaultsPath, const std::string& userPath);
    // Writes the settings to `userPath`, preserving unknown keys, other sections and comment lines
    // of an existing file. Safe write. Returns false on IO failure.
    bool save(const std::string& userPath) const;

    // A9: makes a registration from `seed` when there is none. True: the settings have changed.
    bool ensureRegistration(std::uint64_t seed);

    // Clamps every numeric field into its legal range and normalises simHz.
    void clampAll();
    // The input hooks (stick sensitivity/expo, throttle mode).
    StickTuning stickTuning() const;
    // H10: the four overlay settings as toggles (route / vpath not yet resolved), and back.
    // U1: as shown, so the route is on during a quick flight; setting them ends that.
    world::OverlayToggles overlayToggles() const;
    void setOverlayToggles(const world::OverlayToggles& t);
    // Text form of the whole settings block, "key = value" lines in file order.
    std::string toKeyValueText() const;
};

// Write `text` to `path` through `path + ".tmp"`: write, flush, fsync (POSIX), rename. The temp
// file is removed on failure. Creates no directories.
bool writeFileAtomic(const std::string& path, const std::string& text);

// Path overrides with settings applied under the CLI: CLI --data-dir wins, else settings data_dir.
PathOverrides effectivePathOverrides(const CliOptions& cli, const Settings& settings);
// show_fps: the CLI flag turns it on; the setting alone also turns it on.
bool effectiveShowFps(const CliOptions& cli, const Settings& settings);

// ---- resume last flight -------------------------------------------------------------------
// Serialises the start-defining parts of a scenario (aircraft, airport, runway, start type and
// position, time_utc, wind, autopilot bugs). Scripted [inputs] are not saved. last_flight.ini starts
// the same flight again; the position the aircraft reached is in [resume] (U5, app/ResumeState.h),
// which only conf/resume.ini has.
std::string scenarioToIni(const Scenario& scenario);
bool writeLastFlight(const std::string& path, const Scenario& scenario);

}  // namespace fsim

#include <doctest/doctest.h>

#include <unistd.h>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>

#include "app/Cli.h"
#include "app/Scenario.h"
#include "app/Settings.h"
#include "core/Ini.h"
#include "core/Log.h"
#include "core/Paths.h"
#include "input/PilotControls.h"

using namespace fsim;
namespace fs = std::filesystem;

namespace {

struct TempDir {
    std::string path;
    TempDir() {
        static int counter = 0;
        path = (fs::temp_directory_path() / ("fsim_settings_test_" + std::to_string(::getpid()) +
                                             "_" + std::to_string(counter++)))
                   .string();
        fs::remove_all(path);
        fs::create_directories(path);
    }
    ~TempDir() { fs::remove_all(path); }
    std::string file(const std::string& name) const { return path + "/" + name; }
};

void writeText(const std::string& path, const std::string& text) {
    std::ofstream(path, std::ios::binary) << text;
}

std::string readAll(const std::string& path) {
    std::string t;
    readTextFile(path, t);
    return t;
}

const char* kDefaults = "assets/settings_default.ini";

}  // namespace

TEST_CASE("settings: shipped defaults file equals the built-in defaults") {
    Settings s;
    REQUIRE(s.load(kDefaults, ""));
    const Settings d;
    CHECK(s.toKeyValueText() == d.toKeyValueText());
}

TEST_CASE("settings: missing files give defaults") {
    TempDir t;
    Settings s;
    s.volumePct = 3;  // load() must reset to defaults first
    CHECK(s.load(t.file("nope_default.ini"), t.file("nope.ini")));
    CHECK(s.toKeyValueText() == Settings{}.toKeyValueText());
}

TEST_CASE("settings: round trip of every key") {
    TempDir t;
    Settings s;
    s.dataDir = "/mnt/sd/data \xC3\xA9;#x";  // verbatim UTF-8, ';' and '#' inside the value
    s.fovVerticalDeg = 72.5f;
    s.showFps = true;
    s.hudColor = HudColor::Amber;
    s.hudDeclutterDefault = HudDeclutter::Min;
    s.pressureUnits = PressureUnits::InHg;
    s.simHz = 60;
    s.graphicsQuality = GraphicsQuality::High;
    s.volumePct = 35;
    s.assistAutoRudder = true;
    s.assistAutoTrim = true;
    s.assistPitchDamper = true;  // F9
    s.throttleMode = ThrottleMode::Absolute;
    s.pitchSens = 0.5f;
    s.rollSens = 1.5f;
    s.rudderSens = 2.0f;
    s.pitchExpo = 0.25f;
    s.rollExpo = 0.5f;
    s.rudderExpo = 1.0f;
    s.audioBufferSamples = 2048;
    s.lastAircraft = "737";
    s.landingDebrief = false;                  // U1
    s.overlayRoute = world::OverlayMode::Off;  // H10
    s.overlayVpath = world::OverlayMode::On;
    s.traffic = traffic::TrafficDensity::Normal;   // A1
    s.radioChatter = traffic::RadioChatter::Full;  // A7
    s.radioVoice = false;                          // A8
    s.radioVolume = RadioVolume::High;
    s.radioOwnVoice = false;  // A9
    s.registration = "N4152B";
    REQUIRE(s.save(t.file("settings.ini")));

    Settings r;
    REQUIRE(r.load(kDefaults, t.file("settings.ini")));
    CHECK(r.toKeyValueText() == s.toKeyValueText());
    CHECK(r.dataDir == s.dataDir);
    CHECK(r.fovVerticalDeg == doctest::Approx(72.5f));
    CHECK(r.hudColor == HudColor::Amber);
    CHECK(r.simHz == 60);
    CHECK(r.throttleMode == ThrottleMode::Absolute);
    CHECK(r.rudderExpo == doctest::Approx(1.0f));
    CHECK(r.audioBufferSamples == 2048);
    CHECK(r.lastAircraft == "737");
    CHECK_FALSE(r.landingDebrief);
    CHECK(r.overlayRoute == world::OverlayMode::Off);
    CHECK(r.overlayVpath == world::OverlayMode::On);
    CHECK(r.traffic == traffic::TrafficDensity::Normal);
    CHECK(r.radioChatter == traffic::RadioChatter::Full);
    CHECK_FALSE(r.radioVoice);
    CHECK(r.radioVolume == RadioVolume::High);
    CHECK_FALSE(r.radioOwnVoice);
    CHECK(r.registration == "N4152B");
}

TEST_CASE(
    "settings: overlay_route and overlay_vpath read auto, on, off and the old booleans (H10)") {
    Settings s;
    CHECK(s.overlayRoute == world::OverlayMode::Auto);  // the default
    CHECK(s.overlayVpath == world::OverlayMode::Auto);
    CHECK(s.applyText("[settings]\noverlay_route = on\noverlay_vpath = OFF\n") == 0);
    CHECK(s.overlayRoute == world::OverlayMode::On);
    CHECK(s.overlayVpath == world::OverlayMode::Off);
    CHECK(s.applyText("[settings]\noverlay_route = auto\n") == 0);
    CHECK(s.overlayRoute == world::OverlayMode::Auto);
    // A 1.3 settings.ini: false was everyone's default, so it reads as auto; true is on.
    CHECK(s.applyText("[settings]\noverlay_route = false\noverlay_vpath = true\n") == 0);
    CHECK(s.overlayRoute == world::OverlayMode::Auto);
    CHECK(s.overlayVpath == world::OverlayMode::On);
    CHECK(s.applyText("[settings]\noverlay_route = sometimes\n") == 1);  // rejected, kept
    CHECK(s.overlayRoute == world::OverlayMode::Auto);
    CHECK(s.toKeyValueText().find("overlay_vpath = on") != std::string::npos);
    const world::OverlayToggles t = s.overlayToggles();
    CHECK(t.routeMode == world::OverlayMode::Auto);
    CHECK(t.vpathMode == world::OverlayMode::On);
}

TEST_CASE("settings: out-of-range and invalid values are clamped or rejected") {
    log::setStderrEnabled(false);
    Settings s;
    const int rejected = s.applyText("[settings]\n"
                                     "fov_vertical_deg = 500\n"
                                     "volume_pct = -20\n"
                                     "pitch_sensitivity = 99\n"
                                     "roll_sensitivity = 0\n"
                                     "pitch_expo = 7\n"
                                     "rudder_expo = -1\n"
                                     "sim_hz = 90\n"
                                     "hud_color = purple\n"
                                     "show_fps = maybe\n"
                                     "graphics_quality = HIGH\n"
                                     "audio_buffer_samples = -64\n");
    log::setStderrEnabled(true);
    CHECK(s.fovVerticalDeg == doctest::Approx(110.0f));
    CHECK(s.volumePct == 0);
    CHECK(s.pitchSens == doctest::Approx(2.0f));
    CHECK(s.rollSens == doctest::Approx(0.25f));
    CHECK(s.pitchExpo == doctest::Approx(1.0f));
    CHECK(s.rudderExpo == doctest::Approx(0.0f));
    CHECK(s.simHz == 120);
    CHECK(s.hudColor == HudColor::Green);  // invalid keeps the default
    CHECK(s.showFps == false);
    CHECK(s.graphicsQuality == GraphicsQuality::High);  // case-insensitive
    CHECK(s.audioBufferSamples == 0);                   // negative: automatic
    CHECK(rejected == 3);                               // sim_hz, hud_color, show_fps
}

TEST_CASE("settings: corrupt files fall back to defaults") {
    TempDir t;
    log::setStderrEnabled(false);
    SUBCASE("binary garbage") {
        writeText(t.file("settings.ini"), std::string("\x01\x02\0\xFF\xFE garbage", 14));
        Settings s;
        CHECK(s.load(kDefaults, t.file("settings.ini")));
        CHECK(s.toKeyValueText() == Settings{}.toKeyValueText());
        // saving over it replaces the garbage with a valid file
        s.volumePct = 10;
        REQUIRE(s.save(t.file("settings.ini")));
        Settings r;
        r.load(kDefaults, t.file("settings.ini"));
        CHECK(r.volumePct == 10);
        CHECK(readAll(t.file("settings.ini")).find('\0') == std::string::npos);
    }
    SUBCASE("nonsense text") {
        writeText(t.file("settings.ini"), "[[[\n=\n=====\nfov_vertical_deg = abc\n[settings\nx\n");
        Settings s;
        CHECK(s.load(kDefaults, t.file("settings.ini")));
        CHECK(s.fovVerticalDeg == doctest::Approx(55.0f));
    }
    SUBCASE("user path is a directory") {
        Settings s;
        s.load(kDefaults, t.path);  // unreadable as a file: defaults, no crash
        CHECK(s.toKeyValueText() == Settings{}.toKeyValueText());
    }
    log::setStderrEnabled(true);
}

TEST_CASE("settings: save preserves unknown keys, other sections and comments") {
    TempDir t;
    writeText(t.file("settings.ini"), "; my comment\n"
                                      "# another\n"
                                      "[future]\n"
                                      "thing = 1\n"
                                      "[settings]\n"
                                      "; about fov\n"
                                      "FOV_Vertical_Deg = 60\n"
                                      "future_key = keep me; really\n"
                                      "volume_pct = 10\n"
                                      "\n"
                                      "[tail]\n"
                                      "z = 9\n");
    Settings s;
    s.load(kDefaults, t.file("settings.ini"));
    CHECK(s.fovVerticalDeg == doctest::Approx(60.0f));
    s.volumePct = 55;
    s.lastAircraft = "c172p";
    REQUIRE(s.save(t.file("settings.ini")));

    const std::string out = readAll(t.file("settings.ini"));
    CHECK(out.find("; my comment\n") != std::string::npos);
    CHECK(out.find("# another\n") != std::string::npos);
    CHECK(out.find("; about fov\n") != std::string::npos);
    CHECK(out.find("future_key = keep me; really\n") != std::string::npos);
    CHECK(out.find("[future]\nthing = 1\n") != std::string::npos);
    CHECK(out.find("[tail]\nz = 9\n") != std::string::npos);
    CHECK(out.find("volume_pct = 55\n") != std::string::npos);
    CHECK(out.find("volume_pct = 10") == std::string::npos);

    Ini ini;
    ini.loadText(out);
    CHECK(ini.getString("settings", "future_key") == "keep me; really");
    CHECK(ini.getString("settings", "last_aircraft") == "c172p");  // added inside [settings]
    CHECK(ini.getString("tail", "z") == "9");
    CHECK(ini.getInt("future", "thing") == 1);
    // idempotent: saving again changes nothing
    REQUIRE(s.save(t.file("settings.ini")));
    CHECK(readAll(t.file("settings.ini")) == out);
}

TEST_CASE("settings: safe write leaves no temp file and replaces atomically") {
    TempDir t;
    const std::string path = t.file("a.ini");
    REQUIRE(writeFileAtomic(path, "one\n"));
    REQUIRE(writeFileAtomic(path, "two\n"));
    CHECK(readAll(path) == "two\n");
    CHECK_FALSE(fileExists(path + ".tmp"));
    // failure (directory missing) reports false and leaves no temp file
    log::setStderrEnabled(false);
    CHECK_FALSE(writeFileAtomic(t.file("missing/dir/a.ini"), "x"));
    log::setStderrEnabled(true);
    CHECK_FALSE(fileExists(t.file("missing/dir/a.ini.tmp")));
    // a failed rename (target is a non-empty directory) cleans up the temp file
    fs::create_directories(t.file("blocked/inner"));
    log::setStderrEnabled(false);
    CHECK_FALSE(writeFileAtomic(t.file("blocked"), "x"));
    log::setStderrEnabled(true);
    CHECK_FALSE(fileExists(t.file("blocked.tmp")));
    // a settings save leaves only settings.ini behind
    Settings s;
    REQUIRE(s.save(t.file("settings.ini")));
    int count = 0;
    for (const auto& e : fs::directory_iterator(t.path))
        if (e.path().filename().string().rfind("settings", 0) == 0) ++count;
    CHECK(count == 1);
}

TEST_CASE("settings: precedence CLI > settings > defaults") {
    Settings s;
    CliOptions cli;
    CHECK(effectivePathOverrides(cli, s).dataDir.empty());  // default: Paths picks <asset>/data
    s.dataDir = "/from/settings";
    CHECK(effectivePathOverrides(cli, s).dataDir == "/from/settings");
    cli.dataDir = "/from/cli";
    cli.confDir = "/conf";
    cli.assetDir = "/assets";
    const PathOverrides o = effectivePathOverrides(cli, s);
    CHECK(o.dataDir == "/from/cli");
    CHECK(o.confDir == "/conf");
    CHECK(o.assetDir == "/assets");
    // through the real resolver
    CHECK(Paths::resolve(o).dataRoot() == "/from/cli");
    cli.dataDir.clear();
    CHECK(Paths::resolve(effectivePathOverrides(cli, s)).dataRoot() == "/from/settings");

    CliOptions c2;
    Settings s2;
    CHECK_FALSE(effectiveShowFps(c2, s2));
    s2.showFps = true;
    CHECK(effectiveShowFps(c2, s2));
    s2.showFps = false;
    c2.showFps = true;
    CHECK(effectiveShowFps(c2, s2));

    std::string err;
    CliOptions r;
    REQUIRE(parseCli({"--resume", "--conf-dir", "/c"}, r, err));
    CHECK(r.resume);
    CHECK(r.confDir == "/c");
}

TEST_CASE("settings: conf dir is created on demand") {
    TempDir t;
    const std::string conf = t.file("a/b/conf");
    REQUIRE(makeDirs(conf));
    Settings s;
    REQUIRE(s.save(Paths::join(conf, "settings.ini")));
    CHECK(fileExists(Paths::join(conf, "settings.ini")));
}

TEST_CASE("settings: last_flight.ini round trips through the scenario loader") {
    TempDir t;
    Scenario sc;
    sc.aircraftId = "737";
    sc.airportIdent = "XTST";
    sc.runwayIdent = "09";
    sc.startKind = "cruise";
    sc.distanceNm = 8.5;
    sc.altitudeFt = 12000;
    sc.timeUtc = "2026-06-21T18:00:00";
    sc.windFromTrueDeg = 270;
    sc.windSpeedKt = 12;
    sc.apEngage = {"hdg", "alt"};
    sc.hasHdgBug = true;
    sc.hdgBugMagDeg = 90;
    sc.hasAltBug = true;
    sc.altBugFt = 5000;
    sc.inputs.push_back({1.0, ScriptCommand::Throttle, 1.0f});  // not saved

    REQUIRE(writeLastFlight(t.file("last_flight.ini"), sc));
    CHECK_FALSE(fileExists(t.file("last_flight.ini.tmp")));
    Scenario r;
    std::string err;
    REQUIRE_MESSAGE(loadScenario(t.file("last_flight.ini"), r, err), err);
    CHECK(r.aircraftId == "737");
    CHECK(r.airportIdent == "XTST");
    CHECK(r.runwayIdent == "09");
    CHECK(r.startKind == "cruise");
    CHECK(r.distanceNm == doctest::Approx(8.5));
    CHECK(r.altitudeFt == doctest::Approx(12000));
    CHECK(r.timeUtc == "2026-06-21T18:00:00");
    CHECK(r.windFromTrueDeg == doctest::Approx(270));
    CHECK(r.windSpeedKt == doctest::Approx(12));
    CHECK(r.apEngage == sc.apEngage);
    CHECK(r.hasHdgBug);
    CHECK(r.hdgBugMagDeg == doctest::Approx(90));
    CHECK(r.hasAltBug);
    CHECK(r.altBugFt == doctest::Approx(5000));
    CHECK(r.inputs.empty());
}

TEST_CASE("settings: default scenario also round trips") {
    Scenario sc, r;
    std::string err;
    REQUIRE(parseScenario(scenarioToIni(sc), r, err));
    CHECK(scenarioToIni(r) == scenarioToIni(sc));
}

TEST_CASE("settings: the [weather] section round trips through the last flight file") {
    const char* text =
        "[scenario]\naircraft = c172p\nairport = XTST\nrunway = 27\nstart = final\n"
        "[weather]\nwind_from_true_deg = 200\nwind_kt = 14\ngust_kt = 24\naloft_from_true_deg = "
        "230\n"
        "aloft_kt = 30\nvisibility_m = 3000\nqnh_hpa = 1005\naltimeter_hpa = 1013.25\ntemp_c = 4\n"
        "turbulence = 0.4\nmetar = off\nseed = 7\n";
    Scenario a, b;
    std::string err;
    REQUIRE_MESSAGE(parseScenario(text, a, err), err);
    REQUIRE_MESSAGE(parseScenario(scenarioToIni(a), b, err), err);
    const world::WeatherSetup &x = a.weather, &y = b.weather;
    CHECK(y.windFromTrueDeg == x.windFromTrueDeg);
    CHECK(y.windKt == x.windKt);
    CHECK(y.gustKt == x.gustKt);
    CHECK(y.aloftFromTrueDeg == x.aloftFromTrueDeg);
    CHECK(y.aloftKt == x.aloftKt);
    CHECK(y.visibilityM == x.visibilityM);
    CHECK(y.qnhHpa == x.qnhHpa);
    CHECK(y.altimeterHpa == x.altimeterHpa);
    CHECK(y.tempC == x.tempC);
    CHECK(y.turbulence == x.turbulence);
    CHECK(y.metar == x.metar);
    CHECK(y.seed == 7u);
    CHECK(y.uniformWind == x.uniformWind);
    CHECK(scenarioToIni(b) == scenarioToIni(a));

    // legacy [wind] only: stays a uniform wind
    Scenario c, d;
    REQUIRE(parseScenario("[scenario]\nairport = XTST\n[wind]\nfrom_true_deg = 90\nspeed_kt = 8\n",
                          c, err));
    REQUIRE(parseScenario(scenarioToIni(c), d, err));
    CHECK(d.weather.uniformWind);
    CHECK(d.weather.windKt == c.weather.windKt);
    CHECK_FALSE(d.weather.gustKt.has_value());
}

TEST_CASE("settings: stick tuning reaches the pilot controls") {
    Settings s;
    s.pitchSens = 0.5f;
    s.rollExpo = 1.0f;
    s.throttleMode = ThrottleMode::Absolute;
    const StickTuning t = s.stickTuning();
    CHECK(t.pitchSens == doctest::Approx(0.5f));
    CHECK(t.rollExpo == doctest::Approx(1.0f));
    CHECK(t.throttleAbsolute);

    PilotControls pc;
    pc.setStickTuning(t);
    AircraftProfile profile;
    profile.engineCount = 1;
    AircraftState state;
    ActionState in;
    in.axis[static_cast<int>(Axis::Pitch)] = 1.0f;
    in.axis[static_cast<int>(Axis::Roll)] = 0.5f;
    in.axis[static_cast<int>(Axis::ThrottleRate)] = 1.0f;
    ControlInputs c;
    pc.update(in, profile, state, 1.0 / 60, c);
    CHECK(c.elevatorNorm == doctest::Approx(0.5f));     // sens
    CHECK(c.aileronNorm == doctest::Approx(0.125f));    // pure cubic expo
    CHECK(c.throttleNorm[0] == doctest::Approx(1.0f));  // absolute: stick up = full
    in.axis[static_cast<int>(Axis::ThrottleRate)] = -1.0f;
    pc.update(in, profile, state, 1.0 / 60, c);
    CHECK(c.throttleNorm[0] == doctest::Approx(0.0f));
}

TEST_CASE("settings: landing_debrief is on by default and reads off (U1)") {
    Settings s;
    CHECK(s.landingDebrief);
    CHECK(s.applyText("[settings]\nlanding_debrief = false\n") == 0);
    CHECK_FALSE(s.landingDebrief);
    CHECK(s.toKeyValueText().find("landing_debrief = false") != std::string::npos);
}

TEST_CASE("settings: traffic is light by default, reads off and normal, rejects others (A1)") {
    Settings s;
    CHECK(s.traffic == traffic::TrafficDensity::Light);
    CHECK(s.applyText("[settings]\ntraffic = off\n") == 0);
    CHECK(s.traffic == traffic::TrafficDensity::Off);
    CHECK(s.applyText("[settings]\ntraffic = NORMAL\n") == 0);
    CHECK(s.traffic == traffic::TrafficDensity::Normal);
    log::setStderrEnabled(false);
    CHECK(s.applyText("[settings]\ntraffic = heavy\n") == 1);  // rejected, kept
    log::setStderrEnabled(true);
    CHECK(s.traffic == traffic::TrafficDensity::Normal);
    CHECK(s.toKeyValueText().find("traffic = normal") != std::string::npos);
}

TEST_CASE("settings: radio_chatter is key by default, reads full and off, rejects others (A7)") {
    Settings s;
    CHECK(s.radioChatter == traffic::RadioChatter::Key);
    CHECK(s.applyText("[settings]\nradio_chatter = full\n") == 0);
    CHECK(s.radioChatter == traffic::RadioChatter::Full);
    CHECK(s.applyText("[settings]\nradio_chatter = OFF\n") == 0);
    CHECK(s.radioChatter == traffic::RadioChatter::Off);
    log::setStderrEnabled(false);
    CHECK(s.applyText("[settings]\nradio_chatter = loud\n") == 1);  // rejected, kept
    log::setStderrEnabled(true);
    CHECK(s.radioChatter == traffic::RadioChatter::Off);
    CHECK(s.toKeyValueText().find("radio_chatter = off") != std::string::npos);
    CHECK(s.applyText("[settings]\nradio_chatter = key\n") == 0);
    CHECK(s.radioChatter == traffic::RadioChatter::Key);
}

TEST_CASE("settings: the view of a quick flight is shown and never saved (U1)") {
    TempDir t;
    Settings s;
    REQUIRE(s.save(t.file("settings.ini")));
    const std::string text = s.toKeyValueText(), file = readAll(t.file("settings.ini"));

    s.setFlightView(true);
    CHECK(s.miniNavOn());
    CHECK(s.overlayToggles().routeMode == world::OverlayMode::On);
    CHECK_FALSE(s.hudMiniNav);
    CHECK(s.overlayRoute == world::OverlayMode::Auto);
    CHECK(s.toKeyValueText() == text);
    REQUIRE(s.save(t.file("settings.ini")));
    CHECK(readAll(t.file("settings.ini")) == file);

    s.setMiniNav(false);  // a toggle starts from what is shown, then the setting decides
    CHECK_FALSE(s.miniNavOn());
    world::OverlayToggles layers = s.overlayToggles();
    layers.routeMode = world::OverlayMode::Off;
    s.setOverlayToggles(layers);
    CHECK(s.overlayToggles().routeMode == world::OverlayMode::Off);
    CHECK_FALSE(s.routeThisFlight);

    s.setFlightView(true);
    s.setFlightView(false);  // the next flight is an ordinary one
    CHECK_FALSE(s.miniNavOn());
    CHECK(s.overlayToggles().routeMode == world::OverlayMode::Off);
}

TEST_CASE("settings: quick_flight round trips through the last flight file (U1)") {
    Scenario sc;
    CHECK(scenarioToIni(sc).find("quick_flight") == std::string::npos);
    sc.quickFlight = true;
    sc.startKind = "final";
    Scenario r;
    std::string err;
    REQUIRE_MESSAGE(parseScenario(scenarioToIni(sc), r, err), err);
    CHECK(r.quickFlight);
    CHECK(scenarioToIni(r) == scenarioToIni(sc));
    REQUIRE(parseScenario("[scenario]\naircraft = c172p\n", r, err));
    CHECK_FALSE(r.quickFlight);
}

TEST_CASE("settings: radio_voice is on and radio_volume normal by default (A8)") {
    Settings s;
    CHECK(s.radioVoice);
    CHECK(s.radioVolume == RadioVolume::Normal);
    CHECK(s.applyText("[settings]\nradio_voice = false\nradio_volume = low\n") == 0);
    CHECK_FALSE(s.radioVoice);
    CHECK(s.radioVolume == RadioVolume::Low);
    CHECK(s.applyText("[settings]\nradio_voice = loud\nradio_volume = 3\n") == 2);  // kept
    CHECK_FALSE(s.radioVoice);
    CHECK(s.radioVolume == RadioVolume::Low);
    CHECK(s.toKeyValueText().find("radio_voice = false") != std::string::npos);
    CHECK(s.toKeyValueText().find("radio_volume = low") != std::string::npos);
    CHECK(s.applyText("[settings]\nradio_voice = true\nradio_volume = HIGH\n") == 0);
    CHECK(s.radioVoice);
    CHECK(s.radioVolume == RadioVolume::High);
    CHECK(s.applyText("[settings]\nradio_volume = normal\n") == 0);
    CHECK(s.radioVolume == RadioVolume::Normal);
}

TEST_CASE("settings: radio_own_voice is on and there is no registration by default (A9)") {
    Settings s;
    CHECK(s.radioOwnVoice);
    CHECK(s.registration.empty());
    Settings shipped;
    REQUIRE(shipped.load(kDefaults, ""));
    CHECK(shipped.radioOwnVoice);
    CHECK(shipped.registration.empty());
    CHECK(s.applyText("[settings]\nradio_own_voice = false\nregistration = n4152b\n") == 0);
    CHECK_FALSE(s.radioOwnVoice);
    CHECK(s.registration == "N4152B");
    CHECK(s.applyText("[settings]\nradio_own_voice = perhaps\n") == 1);  // kept
    CHECK_FALSE(s.radioOwnVoice);
    for (const char* bad : {"N", "N12", "N012B", "NA123", "4152B", "D-EABC", "N123456", "N1ABC",
                            "N12I", "N12O", "N1A2", "N41 2B"}) {
        CAPTURE(bad);
        CHECK(s.applyText(std::string("[settings]\nregistration = ") + bad + "\n") == 1);
        CHECK(s.registration == "N4152B");
    }
    for (const char* good : {"N123", "N12345", "N1234Z", "N987ZZ", "N5XY"}) {
        CAPTURE(good);
        CHECK(s.applyText(std::string("[settings]\nregistration = ") + good + "\n") == 0);
        CHECK(s.registration == good);
    }
    CHECK(s.applyText("[settings]\nregistration =\n") == 0);  // none: one is made at the start
    CHECK(s.registration.empty());
}

TEST_CASE("settings: a registration is made once, and is one the file takes (A9)") {
    for (std::uint64_t seed = 0; seed < 500; ++seed) {
        CAPTURE(seed);
        Settings s;
        CHECK(s.ensureRegistration(seed));
        const std::string made = s.registration;
        Settings back;
        CHECK(back.applyText("[settings]\nregistration = " + made + "\n") == 0);
        CHECK(back.registration == made);
        CHECK_FALSE(s.ensureRegistration(seed + 1));  // kept
        CHECK(s.registration == made);
    }
    TempDir t;
    Settings s;
    REQUIRE(s.ensureRegistration(7));
    REQUIRE(s.save(t.file("settings.ini")));
    Settings r;
    REQUIRE(r.load(kDefaults, t.file("settings.ini")));
    CHECK(r.registration == s.registration);
    // A value that is no registration is replaced, and a new one made.
    REQUIRE(writeFileAtomic(t.file("bad.ini"), "[settings]\nregistration = HB-ABC\n"));
    REQUIRE(r.load(kDefaults, t.file("bad.ini")));
    CHECK(r.registration.empty());
    CHECK(r.ensureRegistration(7));
    CHECK(r.registration == s.registration);
}

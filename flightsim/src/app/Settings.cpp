#include "app/Settings.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <string_view>
#include <utility>
#include <vector>

#if !defined(_WIN32)
#include <unistd.h>
#endif

#include "core/Ini.h"
#include "core/Log.h"
#include "traffic/Callsigns.h"      // A9
#include "traffic/TrafficSystem.h"  // A9: TrafficRng

namespace fsim {
namespace {

constexpr const char* kSection = "settings";

template <typename E> struct EnumName {
    const char* name;
    E value;
};

constexpr EnumName<HudColor> kHudColors[] = {
    {"green", HudColor::Green}, {"white", HudColor::White}, {"amber", HudColor::Amber}};
constexpr EnumName<HudDeclutter> kDeclutters[] = {
    {"full", HudDeclutter::Full}, {"std", HudDeclutter::Std}, {"min", HudDeclutter::Min}};
constexpr EnumName<PressureUnits> kPressure[] = {{"hpa", PressureUnits::Hpa},
                                                 {"inhg", PressureUnits::InHg}};
constexpr EnumName<GraphicsQuality> kQuality[] = {
    {"low", GraphicsQuality::Low}, {"med", GraphicsQuality::Med}, {"high", GraphicsQuality::High}};
constexpr EnumName<ThrottleMode> kThrottle[] = {{"rate", ThrottleMode::Rate},
                                                {"absolute", ThrottleMode::Absolute}};
// H10: route and path overlays. Before 1.4 they were booleans: true reads as on and false as auto
// (false was everyone's default). Written back as the words.
constexpr EnumName<world::OverlayMode> kOverlayModes[] = {{"auto", world::OverlayMode::Auto},
                                                          {"on", world::OverlayMode::On},
                                                          {"off", world::OverlayMode::Off}};
constexpr EnumName<world::CloudMode> kClouds[] = {  // W7
    {"auto", world::CloudMode::Auto},  {"off", world::CloudMode::Off},
    {"few", world::CloudMode::Few},    {"sct", world::CloudMode::Scattered},
    {"bkn", world::CloudMode::Broken}, {"ovc", world::CloudMode::Overcast}};
constexpr EnumName<traffic::TrafficDensity> kTraffic[] = {  // A1
    {"off", traffic::TrafficDensity::Off},
    {"light", traffic::TrafficDensity::Light},
    {"normal", traffic::TrafficDensity::Normal}};
constexpr EnumName<traffic::RadioChatter> kRadioChatter[] = {  // A7
    {"full", traffic::RadioChatter::Full},
    {"key", traffic::RadioChatter::Key},
    {"off", traffic::RadioChatter::Off}};
constexpr EnumName<RadioVolume> kRadioVolume[] = {  // A8
    {"low", RadioVolume::Low},
    {"normal", RadioVolume::Normal},
    {"high", RadioVolume::High}};

template <typename E, size_t N>
bool parseEnum(const EnumName<E> (&table)[N], const std::string& text, E& out) {
    const std::string t = toLower(text);
    for (const auto& e : table) {
        if (t == e.name) {
            out = e.value;
            return true;
        }
    }
    return false;
}

template <typename E, size_t N> const char* enumText(const EnumName<E> (&table)[N], E value) {
    for (const auto& e : table)
        if (e.value == value) return e.name;
    return table[0].name;
}

std::string fmtFloat(float v) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%.6g", static_cast<double>(v));
    return buf;
}

bool parseFloatStrict(const std::string& s, float& out) {
    char* end = nullptr;
    const float v = std::strtof(s.c_str(), &end);
    if (end == s.c_str() || *end != '\0' || !(v == v)) return false;  // also rejects NaN
    out = v;
    return true;
}

bool parseIntStrict(const std::string& s, int& out) {
    char* end = nullptr;
    const long v = std::strtol(s.c_str(), &end, 10);
    if (end == s.c_str() || *end != '\0') return false;
    out = static_cast<int>(std::clamp<long>(v, -1000000, 1000000));
    return true;
}

bool parseBoolStrict(const std::string& s, bool& out) {
    const std::string t = toLower(s);
    if (t == "1" || t == "true" || t == "yes" || t == "on") {
        out = true;
        return true;
    }
    if (t == "0" || t == "false" || t == "no" || t == "off") {
        out = false;
        return true;
    }
    return false;
}

// A9: a US registration as makeRegistration makes them: "N", a digit 1-9, then up to four
// characters, digits first and at most two letters (never I or O) at the end.
bool isUsRegistration(const std::string& s) {
    if (s.size() < 4 || s.size() > 6 || s[0] != 'N' || s[1] < '1' || s[1] > '9') return false;
    int letters = 0;
    for (size_t i = 2; i < s.size(); ++i) {
        const char c = s[i];
        if (c >= '0' && c <= '9') {
            if (letters > 0) return false;
        } else if (c >= 'A' && c <= 'Z' && c != 'I' && c != 'O') {
            ++letters;
        } else {
            return false;
        }
    }
    return letters <= 2;
}

}  // namespace

bool Settings::ensureRegistration(std::uint64_t seed) {
    if (!registration.empty()) return false;
    traffic::TrafficRng rng(seed);
    char made[traffic::kRegistrationLen];
    traffic::makeRegistration(rng, made);
    registration = made;
    return true;
}

void Settings::clampAll() {
    // NaN-safe: std::clamp of NaN would pass it through, so reset those first.
    auto fix = [](float& v, float lo, float hi, float def) {
        v = (v == v) ? std::clamp(v, lo, hi) : def;
    };
    fix(fovVerticalDeg, 30.0f, 110.0f, 55.0f);
    for (float* s : {&pitchSens, &rollSens, &rudderSens}) fix(*s, 0.25f, 2.0f, 1.0f);
    fix(weatherTurbulence, 0.0f, 1.0f, 0.0f);     // X1
    fix(cloudBaseFt, 500.0f, 12000.0f, 2500.0f);  // W7
    if (!(hudMiniNavRangeNm == hudMiniNavRangeNm) || hudMiniNavRangeNm <= 0.0f)
        hudMiniNavRangeNm = 0.0f;  // H7: 0 = auto
    else
        hudMiniNavRangeNm = std::clamp(hudMiniNavRangeNm, 2.0f, 20.0f);
    if (!(overlayAirportRadiusNm == overlayAirportRadiusNm))
        overlayAirportRadiusNm = 25.0f;  // W6
    else
        overlayAirportRadiusNm = std::clamp(overlayAirportRadiusNm, 5.0f, 80.0f);
    for (float* e : {&pitchExpo, &rollExpo, &rudderExpo}) fix(*e, 0.0f, 1.0f, 0.0f);
    volumePct = std::clamp(volumePct, 0, 100);
    if (audioBufferSamples < 0) audioBufferSamples = 0;  // S2: 0 = automatic
    if (audioBufferSamples > 4096) audioBufferSamples = 4096;
    if (simHz != 60 && simHz != 120) simHz = 120;
}

int Settings::applyText(const std::string& text) {
    Ini ini;
    ini.loadText(text);
    int rejected = 0;
    auto reject = [&rejected](const char* key, const std::string& value) {
        LOG_WARN("settings: ignoring invalid value '%s' for %s", value.c_str(), key);
        ++rejected;
    };
    auto str = [&](const char* key, std::string& dst) {
        if (ini.has(kSection, key)) dst = ini.getString(kSection, key);
    };
    auto num = [&](const char* key, float& dst) {
        if (!ini.has(kSection, key)) return;
        const std::string v = ini.getString(kSection, key);
        float f = 0;
        if (parseFloatStrict(v, f))
            dst = f;
        else
            reject(key, v);
    };
    auto integer = [&](const char* key, int& dst) {
        if (!ini.has(kSection, key)) return;
        const std::string v = ini.getString(kSection, key);
        int i = 0;
        if (parseIntStrict(v, i))
            dst = i;
        else
            reject(key, v);
    };
    auto flag = [&](const char* key, bool& dst) {
        if (!ini.has(kSection, key)) return;
        const std::string v = ini.getString(kSection, key);
        bool b = false;
        if (parseBoolStrict(v, b))
            dst = b;
        else
            reject(key, v);
    };
    auto choice = [&](const char* key, auto& table, auto& dst) {
        if (!ini.has(kSection, key)) return;
        const std::string v = ini.getString(kSection, key);
        if (!parseEnum(table, v, dst)) reject(key, v);
    };

    str("data_dir", dataDir);
    num("fov_vertical_deg", fovVerticalDeg);
    flag("show_fps", showFps);
    choice("hud_color", kHudColors, hudColor);
    choice("hud_declutter_default", kDeclutters, hudDeclutterDefault);
    flag("hud_mini_nav", hudMiniNav);  // H7
    num("hud_mini_nav_range_nm", hudMiniNavRangeNm);
    choice("pressure_units", kPressure, pressureUnits);
    integer("sim_hz", simHz);
    choice("graphics_quality", kQuality, graphicsQuality);
    integer("volume_pct", volumePct);
    flag("assist_auto_rudder", assistAutoRudder);
    flag("assist_auto_trim", assistAutoTrim);
    flag("assist_pitch_damper", assistPitchDamper);  // F9
    choice("throttle_mode", kThrottle, throttleMode);
    num("pitch_sensitivity", pitchSens);
    num("roll_sensitivity", rollSens);
    num("rudder_sensitivity", rudderSens);
    num("pitch_expo", pitchExpo);
    num("roll_expo", rollExpo);
    num("rudder_expo", rudderExpo);
    flag("weather_metar", weatherMetar);  // X1
    flag("weather_gusts", weatherGusts);
    num("weather_turbulence", weatherTurbulence);
    auto overlayMode = [&](const char* key, world::OverlayMode& dst) {  // H10
        if (!ini.has(kSection, key)) return;
        const std::string v = ini.getString(kSection, key);
        bool b = false;
        if (parseEnum(kOverlayModes, v, dst)) return;
        if (parseBoolStrict(v, b))
            dst = b ? world::OverlayMode::On : world::OverlayMode::Auto;
        else
            reject(key, v);
    };
    overlayMode("overlay_route", overlayRoute);  // W6, H10
    overlayMode("overlay_vpath", overlayVpath);
    flag("overlay_airports", overlayAirports);
    flag("overlay_runways", overlayRunways);
    num("overlay_airport_radius_nm", overlayAirportRadiusNm);
    flag("external_view", externalView);  // V1
    choice("clouds", kClouds, clouds);    // W7
    num("cloud_base_ft", cloudBaseFt);
    choice("traffic", kTraffic, traffic);                  // A1
    choice("radio_chatter", kRadioChatter, radioChatter);  // A7
    flag("radio_voice", radioVoice);                       // A8
    choice("radio_volume", kRadioVolume, radioVolume);
    flag("radio_own_voice", radioOwnVoice);  // A9
    if (ini.has(kSection, "registration")) {
        std::string v = ini.getString(kSection, "registration");
        for (char& ch : v) ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
        if (v.empty() || isUsRegistration(v))
            registration = v;
        else
            reject("registration", ini.getString(kSection, "registration"));
    }
    flag("gpws_voice", gpwsVoice);                        // S2
    integer("audio_buffer_samples", audioBufferSamples);  // S2 part A
    flag("perf_gpu_sync", perfGpuSync);                   // X3
    flag("landing_debrief", landingDebrief);              // U1
    str("last_aircraft", lastAircraft);

    if (ini.has(kSection, "sim_hz") && simHz != 60 && simHz != 120)
        reject("sim_hz", ini.getString(kSection, "sim_hz"));
    clampAll();
    return rejected;
}

bool Settings::load(const std::string& defaultsPath, const std::string& userPath) {
    *this = Settings{};
    std::string text;
    if (readTextFile(defaultsPath, text))
        applyText(text);
    else
        LOG_WARN("settings: defaults file '%s' not readable; using built-in defaults",
                 defaultsPath.c_str());
    if (userPath.empty() || !fileExists(userPath)) {
        LOG_INFO("settings: no user settings at '%s'; using defaults", userPath.c_str());
        return true;
    }
    if (!readTextFile(userPath, text)) {
        LOG_WARN("settings: cannot read '%s'; using defaults", userPath.c_str());
        return false;
    }
    if (text.find('\0') != std::string::npos) {
        LOG_WARN("settings: '%s' is corrupt (binary data); using defaults", userPath.c_str());
        return true;
    }
    const int rejected = applyText(text);
    if (rejected > 0)
        LOG_WARN("settings: %d invalid value(s) in '%s' replaced by defaults", rejected,
                 userPath.c_str());
    return true;
}

StickTuning Settings::stickTuning() const {
    StickTuning t;
    t.pitchSens = pitchSens;
    t.rollSens = rollSens;
    t.rudderSens = rudderSens;
    t.pitchExpo = pitchExpo;
    t.rollExpo = rollExpo;
    t.rudderExpo = rudderExpo;
    t.throttleAbsolute = throttleMode == ThrottleMode::Absolute;
    t.pitchDamper = assistPitchDamper;  // F9
    t.autoTrim = assistAutoTrim;
    return t;
}

world::OverlayToggles Settings::overlayToggles() const {  // H10
    world::OverlayToggles t;
    t.routeMode = routeThisFlight ? world::OverlayMode::On : overlayRoute;  // U1
    t.vpathMode = overlayVpath;
    t.airports = overlayAirports;
    t.runways = overlayRunways;
    return t;
}

void Settings::setOverlayToggles(const world::OverlayToggles& t) {
    overlayRoute = t.routeMode;
    overlayVpath = t.vpathMode;
    overlayAirports = t.airports;
    overlayRunways = t.runways;
    routeThisFlight = false;  // U1: from here on the settings decide
}

namespace {

std::vector<std::pair<std::string, std::string>> settingsPairs(const Settings& s) {
    auto b = [](bool v) { return std::string(v ? "true" : "false"); };
    return {
        {"data_dir", s.dataDir},
        {"fov_vertical_deg", fmtFloat(s.fovVerticalDeg)},
        {"show_fps", b(s.showFps)},
        {"hud_color", enumText(kHudColors, s.hudColor)},
        {"hud_declutter_default", enumText(kDeclutters, s.hudDeclutterDefault)},
        {"hud_mini_nav", b(s.hudMiniNav)},  // H7
        {"hud_mini_nav_range_nm", fmtFloat(s.hudMiniNavRangeNm)},
        {"pressure_units", enumText(kPressure, s.pressureUnits)},
        {"sim_hz", std::to_string(s.simHz)},
        {"graphics_quality", enumText(kQuality, s.graphicsQuality)},
        {"volume_pct", std::to_string(s.volumePct)},
        {"assist_auto_rudder", b(s.assistAutoRudder)},
        {"assist_auto_trim", b(s.assistAutoTrim)},
        {"assist_pitch_damper", b(s.assistPitchDamper)},
        {"throttle_mode", enumText(kThrottle, s.throttleMode)},
        {"pitch_sensitivity", fmtFloat(s.pitchSens)},
        {"roll_sensitivity", fmtFloat(s.rollSens)},
        {"rudder_sensitivity", fmtFloat(s.rudderSens)},
        {"pitch_expo", fmtFloat(s.pitchExpo)},
        {"roll_expo", fmtFloat(s.rollExpo)},
        {"rudder_expo", fmtFloat(s.rudderExpo)},
        {"weather_metar", b(s.weatherMetar)},  // X1
        {"weather_gusts", b(s.weatherGusts)},
        {"weather_turbulence", fmtFloat(s.weatherTurbulence)},
        {"overlay_route", enumText(kOverlayModes, s.overlayRoute)},  // W6, H10
        {"overlay_vpath", enumText(kOverlayModes, s.overlayVpath)},
        {"overlay_airports", b(s.overlayAirports)},
        {"overlay_runways", b(s.overlayRunways)},
        {"overlay_airport_radius_nm", fmtFloat(s.overlayAirportRadiusNm)},
        {"external_view", b(s.externalView)},     // V1
        {"clouds", enumText(kClouds, s.clouds)},  // W7
        {"cloud_base_ft", fmtFloat(s.cloudBaseFt)},
        {"traffic", enumText(kTraffic, s.traffic)},                  // A1
        {"radio_chatter", enumText(kRadioChatter, s.radioChatter)},  // A7
        {"radio_voice", b(s.radioVoice)},                            // A8
        {"radio_volume", enumText(kRadioVolume, s.radioVolume)},
        {"radio_own_voice", b(s.radioOwnVoice)},  // A9
        {"registration", s.registration},
        {"gpws_voice", b(s.gpwsVoice)},                                  // S2
        {"audio_buffer_samples", std::to_string(s.audioBufferSamples)},  // S2 part A
        {"perf_gpu_sync", b(s.perfGpuSync)},                             // X3
        {"landing_debrief", b(s.landingDebrief)},                        // U1
        {"last_aircraft", s.lastAircraft},
    };
}

}  // namespace

std::string Settings::toKeyValueText() const {
    std::string out;
    for (const auto& [k, v] : settingsPairs(*this)) out += k + " = " + v + "\n";
    return out;
}

bool Settings::save(const std::string& userPath) const {
    std::string existing;
    if (fileExists(userPath) && readTextFile(userPath, existing) &&
        existing.find('\0') != std::string::npos)
        existing.clear();  // corrupt: do not carry binary garbage forward

    std::vector<std::pair<std::string, std::string>> pending = settingsPairs(*this);
    std::vector<std::string> lines;
    {
        size_t pos = 0;
        while (pos < existing.size()) {
            size_t nl = existing.find('\n', pos);
            if (nl == std::string::npos) nl = existing.size();
            std::string line = existing.substr(pos, nl - pos);
            if (!line.empty() && line.back() == '\r') line.pop_back();
            lines.push_back(std::move(line));
            pos = nl + 1;
        }
    }

    std::string section;
    bool sawSettings = false;
    size_t insertAt = lines.size();  // where missing keys go: end of the [settings] section
    for (size_t i = 0; i < lines.size(); ++i) {
        const std::string_view t = trim(lines[i]);
        if (t.empty() || t[0] == ';' || t[0] == '#') continue;
        if (t.front() == '[') {
            if (section == kSection && insertAt == lines.size()) insertAt = i;
            const size_t close = t.find(']');
            section = toLower(
                trim(t.substr(1, close == std::string_view::npos ? t.size() - 1 : close - 1)));
            if (section == kSection) sawSettings = true;
            continue;
        }
        if (section != kSection) continue;
        const size_t eq = t.find('=');
        if (eq == std::string_view::npos) continue;
        const std::string key = toLower(trim(t.substr(0, eq)));
        for (auto it = pending.begin(); it != pending.end(); ++it) {
            if (it->first == key) {
                lines[i] = key + " = " + it->second;
                pending.erase(it);
                break;
            }
        }
    }
    if (section == kSection && insertAt == lines.size()) insertAt = lines.size();
    // Don't append after trailing blank lines of the section.
    while (sawSettings && insertAt > 0 && trim(lines[insertAt - 1]).empty()) --insertAt;

    std::vector<std::string> add;
    if (!sawSettings) {
        if (!lines.empty()) add.push_back("");
        add.push_back("[settings]");
        insertAt = lines.size();
    }
    for (const auto& [k, v] : pending) add.push_back(k + " = " + v);
    lines.insert(lines.begin() + static_cast<std::ptrdiff_t>(insertAt), add.begin(), add.end());

    std::string out;
    if (existing.empty())
        out = "; flightsim settings. Comments are whole lines; see assets/settings_default.ini.\n";
    for (const std::string& l : lines) out += l + "\n";
    return writeFileAtomic(userPath, out);
}

bool writeFileAtomic(const std::string& path, const std::string& text) {
    const std::string tmp = path + ".tmp";
    std::FILE* f = std::fopen(tmp.c_str(), "wb");
    if (!f) {
        LOG_ERROR("cannot write '%s'", tmp.c_str());
        return false;
    }
    bool ok = std::fwrite(text.data(), 1, text.size(), f) == text.size();
    ok = std::fflush(f) == 0 && ok;
#if !defined(_WIN32)
    ok = ::fsync(::fileno(f)) == 0 && ok;
#endif
    ok = std::fclose(f) == 0 && ok;
    if (ok) {
#if defined(_WIN32)
        std::remove(path.c_str());  // rename does not replace on Windows
#endif
        ok = std::rename(tmp.c_str(), path.c_str()) == 0;
    }
    if (!ok) {
        std::remove(tmp.c_str());
        LOG_ERROR("cannot write '%s'", path.c_str());
    }
    return ok;
}

PathOverrides effectivePathOverrides(const CliOptions& cli, const Settings& settings) {
    PathOverrides o{cli.assetDir, cli.dataDir, cli.confDir};
    if (o.dataDir.empty()) o.dataDir = settings.dataDir;
    return o;
}

bool effectiveShowFps(const CliOptions& cli, const Settings& settings) {
    return cli.showFps || settings.showFps;
}

std::string scenarioToIni(const Scenario& sc) {
    auto num = [](double v) {
        char buf[32];
        std::snprintf(buf, sizeof buf, "%.6g", v);
        return std::string(buf);
    };
    std::string out = "; flightsim last flight (written on exit; loaded by --resume)\n[scenario]\n";
    out += "aircraft = " + sc.aircraftId + "\n";
    out += "airport = " + sc.airportIdent + "\n";
    out += "runway = " + sc.runwayIdent + "\n";
    out += "start = " + sc.startKind + "\n";
    out += "distance_nm = " + num(sc.distanceNm) + "\n";
    out += "altitude_ft = " + num(sc.altitudeFt) + "\n";
    if (sc.quickFlight) out += "quick_flight = true\n";                          // U1
    if (!sc.challengeId.empty()) out += "challenge = " + sc.challengeId + "\n";  // U6
    auto degrees = [](double v) {  // U5: positions need more digits
        char buf[32];
        std::snprintf(buf, sizeof buf, "%.10g", v);
        return std::string(buf);
    };
    if (sc.hasStartPosition)
        out += "lat_deg = " + degrees(sc.startLatDeg) + "\nlon_deg = " + degrees(sc.startLonDeg) +
               "\n";
    if (sc.hasStartHeading) out += "heading_true_deg = " + num(sc.startHeadingTrueDeg) + "\n";
    if (!sc.timeUtc.empty()) out += "time_utc = " + sc.timeUtc + "\n";
    if (!sc.planPath.empty()) out += "plan = " + sc.planPath + "\n";          // N5
    if (!sc.approachId.empty()) out += "approach = " + sc.approachId + "\n";  // N5
    if (!sc.approachTransition.empty())
        out += "approach_transition = " + sc.approachTransition + "\n";  // N8
    if (!sc.fuel.empty()) out += "fuel = " + sc.fuel + "\n";             // F6
    out += "\n[wind]\nfrom_true_deg = " + num(sc.windFromTrueDeg) +
           "\nspeed_kt = " + num(sc.windSpeedKt) + "\n";
    {  // X1: [weather]. A uniform wind (legacy [wind] only) stays in [wind]; gusts or aloft keys
        // make it a profile wind and the wind keys move here.
        const world::WeatherSetup& w = sc.weather;
        std::string wx;
        auto put = [&](const char* key, const std::optional<float>& v) {
            if (v) wx += std::string(key) + " = " + num(*v) + "\n";
        };
        if (!w.uniformWind) {
            put("wind_from_true_deg", w.windFromTrueDeg);
            put("wind_kt", w.windKt);
        }
        put("gust_kt", w.gustKt);
        put("aloft_from_true_deg", w.aloftFromTrueDeg);
        put("aloft_kt", w.aloftKt);
        put("visibility_m", w.visibilityM);
        put("qnh_hpa", w.qnhHpa);
        put("altimeter_hpa", w.altimeterHpa);
        put("temp_c", w.tempC);
        put("turbulence", w.turbulence);
        if (w.metar) wx += std::string("metar = ") + (*w.metar ? "on" : "off") + "\n";
        if (w.precip) wx += std::string("precip = ") + world::precipName(*w.precip) + "\n";  // S3
        if (w.seed != 1) wx += "seed = " + std::to_string(w.seed) + "\n";
        if (!wx.empty()) out += "\n[weather]\n" + wx;
    }
    if (sc.clouds.set) {  // W7
        out += "\n[clouds]\n";
        if (sc.clouds.layers.empty()) out += "clear = true\n";
        for (size_t i = 0; i < sc.clouds.layers.size() && i < world::kMaxCloudLayers; ++i) {
            const world::CloudLayerSpec& l = sc.clouds.layers[i];
            out += "layer" + std::to_string(i + 1) + " = " + world::cloudCoverName(l.cover) + " " +
                   num(l.baseAglFt);
            if (l.topAglFt > l.baseAglFt) out += " " + num(l.topAglFt);
            out += "\n";
        }
    }
    if (sc.traffic.set) {  // A1
        out += "\n[traffic]\n";
        if (sc.traffic.density)
            out +=
                std::string("density = ") + traffic::trafficDensityName(*sc.traffic.density) + "\n";
        if (sc.traffic.seed) out += "seed = " + std::to_string(*sc.traffic.seed) + "\n";
        // Each under its own number; one without gets the next free one.
        auto valid = [](int n) { return n >= 1 && n <= traffic::kMaxTraffic; };
        std::array<bool, traffic::kMaxTraffic + 1> taken{}, written{};
        for (const traffic::TrafficPlacement& p : sc.traffic.placed)
            if (valid(p.number)) taken[static_cast<size_t>(p.number)] = true;
        int next = 1;
        for (const traffic::TrafficPlacement& p : sc.traffic.placed) {
            int number = p.number;
            if (!valid(number) || written[static_cast<size_t>(number)]) {
                while (valid(next) && taken[static_cast<size_t>(next)]) ++next;
                if (!valid(next)) continue;  // more than a scenario holds
                number = next++;
            }
            written[static_cast<size_t>(number)] = true;
            out += "ac" + std::to_string(number) + " = " + p.typeId;
            for (double v : {p.latDeg, p.lonDeg, p.altMslFt, p.trackTrueDeg, p.gsKt, p.durationS})
                out += ", " + degrees(v);
            out += "\n";
            if (p.hold) out += "ac" + std::to_string(number) + "_hold = 1\n";  // A3
        }
    }
    {  // U3: the choices behind the time, weather and clouds above
        const Scenario::ConditionWords& c = sc.conditions;
        std::string words;
        auto put = [&](const char* key, const std::string& word) {
            if (!word.empty()) words += std::string(key) + " = " + word + "\n";
        };
        put("time", c.time);
        put("weather", c.weather);
        put("wind", c.wind);
        put("wind_from", c.windFrom);
        if (!words.empty()) out += "\n[conditions]\n" + words;
    }
    if (!sc.apEngage.empty() || sc.hasHdgBug || sc.hasAltBug || sc.hasVsBug || sc.hasSpdBug) {
        out += "\n[autopilot]\n";
        if (!sc.apEngage.empty()) {
            out += "engage =";
            for (const std::string& m : sc.apEngage) out += " " + m;
            out += "\n";
        }
        if (sc.hasHdgBug) out += "hdg_bug_mag_deg = " + num(sc.hdgBugMagDeg) + "\n";
        if (sc.hasAltBug) out += "alt_bug_ft = " + num(sc.altBugFt) + "\n";
        if (sc.hasVsBug) out += "vs_bug_fpm = " + num(sc.vsBugFpm) + "\n";
        if (sc.hasSpdBug) out += "spd_bug_kt = " + num(sc.spdBugKt) + "\n";
    }
    if (sc.resume) out += resumeToIni(*sc.resume);  // U5
    return out;
}

bool writeLastFlight(const std::string& path, const Scenario& scenario) {
    return writeFileAtomic(path, scenarioToIni(scenario));
}

}  // namespace fsim

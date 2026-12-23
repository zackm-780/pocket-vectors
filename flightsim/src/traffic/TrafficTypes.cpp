#include "traffic/TrafficTypes.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <system_error>

#include "core/Ini.h"
#include "core/Log.h"
#include "core/Units.h"
#include "sim/ProfileLoader.h"
#include "traffic/Collision.h"

namespace fsim::traffic {
namespace {

constexpr float kMinRateFpm = 100, kMaxRateFpm = 6000;  // a typo in types.ini, not an aircraft
constexpr double kTasPerKftFrac = 0.02;

// False (with a warning) when the profile and its section don't make a usable type.
bool fillType(const Ini& ini, const AircraftProfile& p, TrafficType& t) {
    t.id = p.id;
    t.category = p.category;
    t.retractableGear = p.hasRetractableGear;
    t.wingspanM = p.wingspanM;
    t.vrKt = p.vrKt;
    t.vrefKt = p.vrefKt;
    t.minKt = p.vrefKt;
    t.maxKt = p.vmoKt > 0 ? p.vmoKt : p.vnoKt;
    t.cruiseKt = p.cruiseKt;
    t.cruiseAltFt = p.cruiseAltFt;
    t.weight = ini.getFloat(p.id, "weight", 1.0f);
    t.climbFpm = ini.getFloat(p.id, "climb_fpm");
    t.descentFpm = ini.getFloat(p.id, "descent_fpm");
    t.minRunwayFt = ini.getFloat(p.id, "min_runway_ft");
    t.hardRunwayOnly = ini.getBool(p.id, "hard_surface", false);

    const char* bad = nullptr;
    if (!(t.weight >= 0))
        bad = "weight";
    else if (!(t.climbFpm >= kMinRateFpm && t.climbFpm <= kMaxRateFpm))
        bad = "climb_fpm";
    else if (!(t.descentFpm >= kMinRateFpm && t.descentFpm <= kMaxRateFpm))
        bad = "descent_fpm";
    else if (!(t.vrKt > 0 && t.vrefKt > 0 && t.cruiseKt > 0 && t.maxKt >= t.minKt))
        bad = "profile speeds";
    else if (!(t.wingspanM > 0))
        bad = "profile wingspan";
    if (bad) {
        LOG_WARN("traffic types: skipping %s: bad %s", p.id.c_str(), bad);
        return false;
    }
    t.cruiseKt = std::clamp(t.cruiseKt, t.minKt, t.maxKt);
    t.shape = aircraftShape(p);  // A3
    return true;
}

}  // namespace

bool loadTrafficTypes(const std::string& typesIniPath, const std::string& aircraftDir,
                      std::vector<TrafficType>& out, std::string& error) {
    out.clear();
    Ini ini;
    if (!ini.loadFile(typesIniPath)) {
        error = "cannot open " + typesIniPath;
        return false;
    }
    std::vector<std::filesystem::path> files;
    std::error_code ec;
    for (const auto& de : std::filesystem::directory_iterator(aircraftDir, ec)) {
        const std::string name = de.path().filename().string();
        if (name.empty() || name[0] == '.') continue;  // macOS leaves ._ files on SD cards
        if (de.is_regular_file(ec) && de.path().extension() == ".ini") files.push_back(de.path());
    }
    std::sort(files.begin(), files.end());

    for (const std::filesystem::path& file : files) {
        AircraftProfile p;
        std::string err;
        if (!loadAircraftProfile(file.string(), p, err)) {
            LOG_WARN("traffic types: skipping %s: %s", file.string().c_str(), err.c_str());
            continue;
        }
        if (!ini.hasSection(p.id)) continue;
        TrafficType t;
        if (fillType(ini, p, t)) out.push_back(std::move(t));
    }
    std::sort(out.begin(), out.end(),
              [](const TrafficType& a, const TrafficType& b) { return a.id < b.id; });
    if (out.empty()) {
        error = "no usable traffic type in " + typesIniPath + " for " + aircraftDir;
        return false;
    }
    return true;
}

int findTrafficType(const std::vector<TrafficType>& types, std::string_view id) {
    const std::string wanted = toLower(id);
    for (size_t i = 0; i < types.size(); ++i)
        if (toLower(types[i].id) == wanted) return static_cast<int>(i);
    return -1;
}

double tasKtFromIas(double iasKt, double altMslFt) {
    return iasKt * (1.0 + kTasPerKftFrac * std::max(0.0, altMslFt) / 1000.0);
}

TrafficPose interpolatePose(const TrafficPose& a, const TrafficPose& b, double alpha) {
    const double t = std::clamp(alpha, 0.0, 1.0);
    auto lerp = [t](double x, double y) { return x + (y - x) * t; };
    auto lerpF = [&](float x, float y) { return static_cast<float>(lerp(x, y)); };
    // Angles the short way round.
    auto angle = [t](float x, float y) { return x + wrapPi(double(y) - double(x)) * t; };
    // A float just under 2 pi can round up to it.
    auto compass = [&](float x, float y) {
        const float r = static_cast<float>(wrap2Pi(angle(x, y)));
        return r < static_cast<float>(kTwoPi) ? r : 0.0f;
    };

    TrafficPose p;
    p.latDeg = lerp(a.latDeg, b.latDeg);
    p.lonDeg = wrap180(a.lonDeg + wrap180(b.lonDeg - a.lonDeg) * t);
    p.altMslFt = lerp(a.altMslFt, b.altMslFt);
    p.headingTrueRad = compass(a.headingTrueRad, b.headingTrueRad);
    p.pitchRad = static_cast<float>(wrapPi(angle(a.pitchRad, b.pitchRad)));
    p.rollRad = static_cast<float>(wrapPi(angle(a.rollRad, b.rollRad)));
    p.trackTrueRad = compass(a.trackTrueRad, b.trackTrueRad);
    p.gsKt = lerpF(a.gsKt, b.gsKt);
    p.vsFpm = lerpF(a.vsFpm, b.vsFpm);
    p.gearDown = t >= 0.5 ? b.gearDown : a.gearDown;
    p.onGround = t >= 0.5 ? b.onGround : a.onGround;
    return p;
}

const char* trafficStateName(TrafficState s) {
    switch (s) {
    case TrafficState::None: return "none";
    case TrafficState::Enroute: return "enroute";
    case TrafficState::Arrival: return "arrival";
    case TrafficState::Pattern: return "pattern";
    case TrafficState::Departure: return "departure";
    case TrafficState::Taxi: return "taxi";
    case TrafficState::Parked: return "parked";
    }
    return "?";
}

}  // namespace fsim::traffic

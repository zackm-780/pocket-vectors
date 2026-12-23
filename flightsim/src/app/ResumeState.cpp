#include "app/ResumeState.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <utility>

#include "app/Scenario.h"
#include "app/Settings.h"  // writeFileAtomic, scenarioToIni
#include "app/Simulation.h"
#include "core/Ini.h"
#include "core/Log.h"
#include "core/NavDatabase.h"
#include "core/Paths.h"
#include "core/SyntheticNavDb.h"  // findRunway
#include "core/Units.h"
#include "nav/FlightPlan.h"
#include "nav/Procedures.h"
#include "ui/FlightConditions.h"  // the sky's clock

namespace fsim {
namespace {

constexpr double kSameFixNm = 1.0;
constexpr double kFpmPerKt = 101.2686;  // fpm of VS per kt of TAS at a 90 degree climb

template <typename E> struct Word {
    const char* name;
    E value;
};
constexpr Word<LegType> kLegTypes[] = {
    {"IF", LegType::IF}, {"TF", LegType::TF}, {"CF", LegType::CF}, {"DF", LegType::DF},
    {"CA", LegType::CA}, {"VA", LegType::VA}, {"FA", LegType::FA}, {"HM", LegType::HM},
    {"HA", LegType::HA}, {"HF", LegType::HF}, {"RF", LegType::RF}};
constexpr Word<LatMode> kLatModes[] = {{"off", LatMode::Off},
                                       {"rol", LatMode::Roll},
                                       {"hdg", LatMode::Hdg},
                                       {"nav", LatMode::Nav},
                                       {"loc", LatMode::Loc}};
constexpr Word<VertMode> kVertModes[] = {{"off", VertMode::Off}, {"pit", VertMode::Pitch},
                                         {"alt", VertMode::Alt}, {"alt*", VertMode::AltCapture},
                                         {"vs", VertMode::Vs},   {"gs", VertMode::Gs},
                                         {"flc", VertMode::Flc}, {"ga", VertMode::Ga}};
constexpr Word<NavSourceSelect> kSources[] = {{"auto", NavSourceSelect::Auto},
                                              {"gps", NavSourceSelect::Gps},
                                              {"loc", NavSourceSelect::Loc},
                                              {"vor", NavSourceSelect::Vor}};

template <typename E, size_t N> const char* nameOf(const Word<E> (&words)[N], E value) {
    for (const Word<E>& w : words)
        if (w.value == value) return w.name;
    return words[0].name;
}
template <typename E, size_t N>
bool valueOf(const Word<E> (&words)[N], const std::string& name, E& out) {
    for (const Word<E>& w : words)
        if (name == w.name) {
            out = w.value;
            return true;
        }
    return false;
}

double distNm(const LatLon& a, const LatLon& b) {
    return mToNm(greatCircleDistM(a.latDeg, a.lonDeg, b.latDeg, b.lonDeg));
}

// ---- plan legs ----------------------------------------------------------------------------------

using PlanLeg = ResumeState::PlanLeg;

bool altLeg(LegType t) {
    return t == LegType::CA || t == LegType::VA || t == LegType::FA;
}
bool holdLeg(LegType t) {
    return t == LegType::HM || t == LegType::HA || t == LegType::HF;
}
// What an edit makes of any leg that ends at a fix, a course, an arc or a hold too: a Direct-To a
// DF, a rejoin a TF. The type is then in the file, not in the procedure.
bool straightLeg(LegType t) {
    return t == LegType::IF || t == LegType::TF || t == LegType::DF;
}

std::string oneWord(std::string ident) {  // ' ' and '@' separate things in the list of legs
    std::replace(ident.begin(), ident.end(), ' ', '_');
    std::replace(ident.begin(), ident.end(), '@', '_');
    return ident;
}

PlanLeg planLegOf(const Leg& l) {
    return PlanLeg{l.type, oneWord(l.to.ident), l.missedApproach, l.alt};
}

bool sameLeg(const PlanLeg& saved, const Leg& l) {
    if (saved.ident != oneWord(l.to.ident) || saved.missedApproach != l.missedApproach)
        return false;
    if (straightLeg(saved.type)) return l.type != LegType::CA && l.type != LegType::VA;
    return altLeg(saved.type) == altLeg(l.type) && holdLeg(saved.type) == holdLeg(l.type);
}

// Which of `legs` are the saved ones, in order; empty when they are not all there. Matched from the
// end: a flight loses legs at the front, and a fix that comes twice (a missed approach back to the
// first fix) must be the later one.
std::vector<size_t> matchLegs(const std::vector<PlanLeg>& saved, const std::vector<Leg>& legs) {
    std::vector<size_t> found(saved.size());
    size_t j = legs.size();
    for (size_t i = saved.size(); i-- > 0;) {
        while (j > 0 && !sameLeg(saved[i], legs[j - 1])) --j;
        if (j == 0) return {};
        found[i] = --j;
    }
    return found;
}

// The name of the approach transition the plan's approach legs came from ("VECTORS" for none), when
// the navigator chose it by itself: after a Direct-To it could choose another one.
std::string transitionInPlan(const Approach& approach, const FlightPlan& plan) {
    std::vector<PlanLeg> legs;
    for (size_t i = static_cast<size_t>(plan.approachStartLeg); i < plan.legs.size(); ++i)
        legs.push_back(planLegOf(plan.legs[i]));
    for (size_t t = 0; t < approach.transitions.size(); ++t) {
        const std::string& name = approach.transitions[t].name;
        const std::vector<Leg> all = approach.synthesized
                                         ? approachPlanLegs(approach, static_cast<int>(t))
                                         : assembleApproachLegs(approach, name);
        if (!matchLegs(legs, all).empty()) return name.empty() ? "VECTORS" : name;
    }
    return "";
}

// The plan as .fms text. Positions an .fms file cannot name (the PPOS a Direct-To starts from)
// become lat/lon points of their own.
std::string resumePlanText(const Navigator& navigator, const NavDatabase& nav,
                           bool& autoTransition) {
    FlightPlan plan = navigator.plan();
    autoTransition = plan.approachTransition.empty();
    if (autoTransition && plan.approachStartLeg >= 0 && navigator.activeApproach())
        plan.approachTransition = transitionInPlan(*navigator.activeApproach(), plan);
    const size_t enrouteEnd = static_cast<size_t>(enrouteEndIndex(plan));
    for (size_t i = 0; i < plan.legs.size() && i < enrouteEnd; ++i) {
        Waypoint& wp = plan.legs[i].to;
        if (wp.kind == WaypointKind::Synthetic || (i > 0 && wp.kind == WaypointKind::Runway))
            wp.kind = WaypointKind::LatLon;
    }
    return writePlanFmsText(plan, nav);
}

// ---- [resume] reading -----------------------------------------------------------------------------

bool toNumber(const std::string& s, double& out) {
    char* end = nullptr;
    out = std::strtod(s.c_str(), &end);
    return end != s.c_str() && *end == '\0' && std::isfinite(out);
}

// Reads required keys and remembers the first one that is missing or wrong.
struct Reader {
    const Ini& ini;
    std::string bad;

    void fail(const char* key) {
        if (bad.empty()) bad = key;
    }
    std::string text(const char* key) {
        if (!ini.has("resume", key)) fail(key);
        return ini.getString("resume", key);
    }
    template <typename T> void number(const char* key, T& out, double lo, double hi) {
        double v = 0;
        if (!toNumber(text(key), v) || v < lo || v > hi)
            fail(key);
        else
            out = static_cast<T>(v);
    }
    void flag(const char* key, bool& out) {
        const std::string v = text(key);
        if (v != "yes" && v != "no") fail(key);
        out = v == "yes";
    }
    template <typename E, size_t N> void word(const char* key, const Word<E> (&words)[N], E& out) {
        if (!valueOf(words, text(key), out)) fail(key);
    }
};

// The altitude limit of a leg: "" none, "@=5000" at, "@+5000" at or above, "@-5000" at or below,
// "@5000:7000" between.
std::string altText(const AltConstraint& a) {
    char b[48] = {0};
    const double alt = static_cast<double>(a.altFt), alt2 = static_cast<double>(a.alt2Ft);
    switch (a.kind) {
    case AltConstraintKind::None: break;
    case AltConstraintKind::At: std::snprintf(b, sizeof b, "@=%.8g", alt); break;
    case AltConstraintKind::AtOrAbove: std::snprintf(b, sizeof b, "@+%.8g", alt); break;
    case AltConstraintKind::AtOrBelow: std::snprintf(b, sizeof b, "@-%.8g", alt); break;
    case AltConstraintKind::Between: std::snprintf(b, sizeof b, "@%.8g:%.8g", alt, alt2); break;
    }
    return b;
}
bool parseAlt(const std::string& text, AltConstraint& out) {  // without the '@'
    if (text.empty()) return false;
    double alt = 0, alt2 = 0;
    std::string first = text.substr(1);
    switch (text[0]) {
    case '=': out.kind = AltConstraintKind::At; break;
    case '+': out.kind = AltConstraintKind::AtOrAbove; break;
    case '-': out.kind = AltConstraintKind::AtOrBelow; break;
    default: {
        out.kind = AltConstraintKind::Between;
        const size_t colon = text.find(':');
        if (colon == std::string::npos || !toNumber(text.substr(colon + 1), alt2)) return false;
        first = text.substr(0, colon);
    }
    }
    if (!toNumber(first, alt)) return false;
    out.altFt = static_cast<float>(alt);
    out.alt2Ft = static_cast<float>(alt2);
    return true;
}

// "TF:SEA DF:OLM@+5000 M/HM:KOTH" (M/ = missed approach, no ident for a climb leg).
std::string legsText(const std::vector<PlanLeg>& legs) {
    std::string out;
    for (const PlanLeg& l : legs) {
        if (!out.empty()) out += ' ';
        if (l.missedApproach) out += "M/";
        out += nameOf(kLegTypes, l.type);
        out += ':' + l.ident + altText(l.alt);
    }
    return out;
}
bool parseLegs(const std::string& text, std::vector<PlanLeg>& out) {
    out.clear();
    for (std::string part : splitTrim(text, ' ')) {
        if (part.empty()) continue;
        PlanLeg l;
        l.missedApproach = part.compare(0, 2, "M/") == 0;
        if (l.missedApproach) part.erase(0, 2);
        const size_t colon = part.find(':');
        if (colon == std::string::npos || !valueOf(kLegTypes, part.substr(0, colon), l.type))
            return false;
        l.ident = part.substr(colon + 1);
        const size_t at = l.ident.rfind('@');
        if (at != std::string::npos) {
            if (!parseAlt(l.ident.substr(at + 1), l.alt)) return false;
            l.ident.erase(at);
        }
        out.push_back(std::move(l));
    }
    return true;
}

std::string numbersText(const std::vector<float>& values) {
    std::string out;
    for (float v : values) {
        char b[32];
        std::snprintf(b, sizeof b, "%.8g", static_cast<double>(v));
        if (!out.empty()) out += ' ';
        out += b;
    }
    return out;
}
bool parseNumbers(const std::string& text, double lo, double hi, std::vector<float>& out) {
    out.clear();
    for (const std::string& part : splitTrim(text, ' ')) {
        double v = 0;
        if (part.empty()) continue;
        if (!toNumber(part, v) || v < lo || v > hi) return false;
        out.push_back(static_cast<float>(v));
    }
    return !out.empty();
}

std::string upper(std::string s) {
    for (char& c : s) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return s;
}

const Airport* airportAt(const NavDatabase& nav, double latDeg, double lonDeg, double radiusNm) {
    const std::vector<const Airport*> near =
        nav.nearestAirports(latDeg, lonDeg, 1, static_cast<float>(radiusNm));
    return near.empty() ? nullptr : near.front();
}

}  // namespace

// ---- capture --------------------------------------------------------------------------------------

world::UtcTime flightStartUtc(const Simulation& sim) {
    if (sim.resumedFrom()) return sim.resumedFrom()->skyUtc;
    world::UtcTime t;
    if (!world::parseUtc(sim.scenario().timeUtc, t))
        t = defaultStartUtc(sim.startCondition().lonDeg);
    return t;
}

ResumeState captureResume(const Simulation& sim, const std::string& logRow, std::string& planText) {
    const AircraftState& s = sim.aircraft();
    const ControlInputs& c = sim.pilot();
    ResumeState r;
    r.onGround = s.wowAny;
    r.latDeg = s.latDeg;
    r.lonDeg = s.lonDeg;
    r.altMslFt = s.altMslFt;
    r.headingTrueDeg = static_cast<float>(wrap360(radToDeg(s.headingTrueRad)));
    r.iasKt = s.iasKt;
    if (s.tasKt > 1.0f)
        r.flightPathDeg = static_cast<float>(
            radToDeg(std::asin(std::clamp(s.vsFpm / (s.tasKt * kFpmPerKt), -1.0, 1.0))));
    r.flapDetent = c.flapDetent;
    r.gearDown = c.gearDown;
    r.speedbrakeNorm = c.speedbrakeNorm;
    r.speedbrakeArmed = c.speedbrakeArmed;
    r.fuelTanksLbs = sim.flightModel().fuelTanksLbs();
    r.throttleNorm = c.throttleNorm[0];
    r.mixtureNorm = c.mixtureNorm;
    r.elevTrimNorm = c.elevTrimNorm;
    r.aileronTrimNorm = c.aileronTrimNorm;
    r.rudderTrimNorm = c.rudderTrimNorm;
    r.simTimeS = s.simTimeS + (sim.resumedFrom() ? sim.resumedFrom()->simTimeS : 0.0);
    r.skyUtc = utcPlusSeconds(flightStartUtc(sim), s.simTimeS);
    r.altimeterSettingHpa = sim.altimeterSettingHpa();

    planText.clear();
    const Navigator& navigator = sim.navigator();
    const FlightPlan& plan = navigator.plan();
    r.guidance = navigator.guidance();
    if (plan.legs.size() >= 2 && r.guidance.activeLeg >= 0) {
        planText = resumePlanText(navigator, sim.navDb(), r.autoTransition);
        r.originIdent = plan.originIdent;
        r.destIdent = plan.destIdent;
        r.cruiseAltFt = plan.cruiseAltFt;
        r.distToDestNm = sim.navState().distToDestNm;
        for (const Leg& l : plan.legs) r.legs.push_back(planLegOf(l));
        r.approachStartLeg = plan.approachStartLeg;
        const Waypoint& fix = plan.legs[static_cast<size_t>(r.guidance.activeLeg)].to;
        r.legFix = LatLon{fix.latDeg, fix.lonDeg};
    }
    r.ap = sim.autopilotState();
    r.apTargets = sim.autopilot().targets();
    r.logRow = logRow;
    return r;
}

std::string resumeToIni(const ResumeState& r) {
    std::string out = "\n[resume]\nversion = " + std::to_string(ResumeState::kVersion) + "\n";
    auto text = [&](const char* key, const std::string& v) {
        out += std::string(key) + " = " + v + "\n";
    };
    auto num = [&](const char* key, double v) {
        char b[40];
        std::snprintf(b, sizeof b, "%.10g", v);
        text(key, b);
    };
    auto flag = [&](const char* key, bool v) { text(key, v ? "yes" : "no"); };
    flag("on_ground", r.onGround);
    num("lat_deg", r.latDeg);
    num("lon_deg", r.lonDeg);
    num("alt_msl_ft", r.altMslFt);
    num("heading_true_deg", r.headingTrueDeg);
    num("ias_kt", r.iasKt);
    num("flight_path_deg", r.flightPathDeg);
    num("flap_detent", r.flapDetent);
    flag("gear_down", r.gearDown);
    num("speedbrake", r.speedbrakeNorm);
    flag("speedbrake_armed", r.speedbrakeArmed);
    text("fuel_tanks_lbs", numbersText(r.fuelTanksLbs));
    num("throttle", r.throttleNorm);
    num("mixture", r.mixtureNorm);
    num("trim_elevator", r.elevTrimNorm);
    num("trim_aileron", r.aileronTrimNorm);
    num("trim_rudder", r.rudderTrimNorm);
    num("sim_time_s", r.simTimeS);
    text("sky_utc", utcText(r.skyUtc));
    num("altimeter_hpa", r.altimeterSettingHpa);

    const Navigator::Guidance& g = r.guidance;
    text("nav_source", nameOf(kSources, g.select));
    flag("loc_latched", g.locLatched);
    text("plan", r.planPath);
    if (!r.planPath.empty()) {
        text("origin", r.originIdent);
        text("destination", r.destIdent);
        num("cruise_alt_ft", r.cruiseAltFt);
        num("dist_to_dest_nm", r.distToDestNm);
        flag("transition_auto", r.autoTransition);
        text("legs", legsText(r.legs));
        num("approach_leg", r.approachStartLeg);
        num("leg_index", g.activeLeg);
        num("leg_lat_deg", r.legFix.latDeg);
        num("leg_lon_deg", r.legFix.lonDeg);
        num("leg_entry_lat_deg", g.legEntry.latDeg);
        num("leg_entry_lon_deg", g.legEntry.lonDeg);
        flag("turning", g.turn.valid);
        if (g.turn.valid) {
            num("turn_fix_lat_deg", g.turn.fix.latDeg);
            num("turn_fix_lon_deg", g.turn.fix.lonDeg);
            num("turn_in_true_deg", g.turn.inCourseTrueDeg);
            num("turn_out_true_deg", g.turn.outCourseTrueDeg);
            num("turn_radius_nm", g.turn.radiusNm);
        }
    }

    flag("ap", r.ap.apEngaged);
    flag("fd", r.ap.fdOn);
    flag("at", r.ap.atEngaged);
    text("lateral", nameOf(kLatModes, r.ap.latActive));
    text("lateral_armed", nameOf(kLatModes, r.ap.latArmed));
    text("vertical", nameOf(kVertModes, r.ap.vertActive));
    text("vertical_armed", nameOf(kVertModes, r.ap.vertArmed));
    num("hdg_bug_mag_deg", r.ap.hdgBugMagDeg);
    num("alt_bug_ft", r.ap.altBugFt);
    num("vs_bug_fpm", r.ap.vsBugFpm);
    num("spd_bug_kt", r.ap.spdBugKt);
    num("hold_roll_deg", r.apTargets.rollHoldDeg);
    num("hold_pitch_deg", r.apTargets.pitchHoldDeg);
    num("hold_alt_ft", r.apTargets.holdAltFt);
    num("capture_alt_ft", r.apTargets.captureAltFt);
    num("ga_speed_kt", r.apTargets.gaSpeedKt);
    text("log", r.logRow);
    text("complete", "yes");  // the last line: a cut-off file has none
    return out;
}

bool parseResume(const Ini& ini, ResumeState& out, std::string& error) {
    const int version = ini.getInt("resume", "version", 0);
    if (version != ResumeState::kVersion) {
        error = "[resume] version " + std::to_string(version) + " (this game reads " +
                std::to_string(ResumeState::kVersion) + ")";
        return false;
    }
    if (ini.getString("resume", "complete") != "yes") {
        error = "[resume] is cut off";
        return false;
    }
    Reader in{ini, {}};
    ResumeState r;
    in.flag("on_ground", r.onGround);
    in.number("lat_deg", r.latDeg, -90, 90);
    in.number("lon_deg", r.lonDeg, -180, 180);
    in.number("alt_msl_ft", r.altMslFt, -2000, 70000);
    in.number("heading_true_deg", r.headingTrueDeg, 0, 360);
    in.number("ias_kt", r.iasKt, r.onGround ? 0 : 20, 700);
    in.number("flight_path_deg", r.flightPathDeg, -90, 90);
    in.number("flap_detent", r.flapDetent, 0, 100);
    in.flag("gear_down", r.gearDown);
    in.number("speedbrake", r.speedbrakeNorm, 0, 1);
    in.flag("speedbrake_armed", r.speedbrakeArmed);
    if (!parseNumbers(in.text("fuel_tanks_lbs"), 0, 1e6, r.fuelTanksLbs)) in.fail("fuel_tanks_lbs");
    in.number("throttle", r.throttleNorm, 0, 1);
    in.number("mixture", r.mixtureNorm, 0, 1);
    in.number("trim_elevator", r.elevTrimNorm, -1, 1);
    in.number("trim_aileron", r.aileronTrimNorm, -1, 1);
    in.number("trim_rudder", r.rudderTrimNorm, -1, 1);
    in.number("sim_time_s", r.simTimeS, 0, 1e9);
    if (!world::parseUtc(in.text("sky_utc"), r.skyUtc)) in.fail("sky_utc");
    in.number("altimeter_hpa", r.altimeterSettingHpa, 900, 1100);

    Navigator::Guidance& g = r.guidance;
    in.word("nav_source", kSources, g.select);
    in.flag("loc_latched", g.locLatched);
    r.planPath = in.text("plan");
    if (!r.planPath.empty()) {
        r.originIdent = in.text("origin");
        r.destIdent = in.text("destination");
        in.number("cruise_alt_ft", r.cruiseAltFt, 0, 70000);
        in.number("dist_to_dest_nm", r.distToDestNm, 0, 25000);
        in.flag("transition_auto", r.autoTransition);
        if (!parseLegs(in.text("legs"), r.legs) || r.legs.size() < 2) in.fail("legs");
        in.number("approach_leg", r.approachStartLeg, -1, static_cast<double>(r.legs.size()) - 1);
        in.number("leg_index", g.activeLeg, 0, static_cast<double>(r.legs.size()) - 1);
        in.number("leg_lat_deg", r.legFix.latDeg, -90, 90);
        in.number("leg_lon_deg", r.legFix.lonDeg, -180, 180);
        in.number("leg_entry_lat_deg", g.legEntry.latDeg, -90, 90);
        in.number("leg_entry_lon_deg", g.legEntry.lonDeg, -180, 180);
        bool turning = false;
        in.flag("turning", turning);
        if (turning) {
            LatLon fix, from, to;
            double inDeg = 0, outDeg = 0, radiusNm = 0;
            in.number("turn_fix_lat_deg", fix.latDeg, -90, 90);
            in.number("turn_fix_lon_deg", fix.lonDeg, -180, 180);
            in.number("turn_in_true_deg", inDeg, -360, 360);
            in.number("turn_out_true_deg", outDeg, -360, 360);
            in.number("turn_radius_nm", radiusNm, 0.01, 100);
            // Legs long enough that the arc keeps its radius.
            const double legM = nmToM(8 * std::max(radiusNm, 0.01));
            destinationPoint(fix.latDeg, fix.lonDeg, degToRad(inDeg) + kPi, legM, from.latDeg,
                             from.lonDeg);
            destinationPoint(fix.latDeg, fix.lonDeg, degToRad(outDeg), legM, to.latDeg, to.lonDeg);
            g.turn = flyByTurn(from, fix, to, radiusNm);
        }
    }

    in.flag("ap", r.ap.apEngaged);
    in.flag("fd", r.ap.fdOn);
    in.flag("at", r.ap.atEngaged);
    in.word("lateral", kLatModes, r.ap.latActive);
    in.word("lateral_armed", kLatModes, r.ap.latArmed);
    in.word("vertical", kVertModes, r.ap.vertActive);
    in.word("vertical_armed", kVertModes, r.ap.vertArmed);
    in.number("hdg_bug_mag_deg", r.ap.hdgBugMagDeg, 0, 360);
    in.number("alt_bug_ft", r.ap.altBugFt, 0, 70000);
    in.number("vs_bug_fpm", r.ap.vsBugFpm, -20000, 20000);
    in.number("spd_bug_kt", r.ap.spdBugKt, 0, 700);
    in.number("hold_roll_deg", r.apTargets.rollHoldDeg, -90, 90);
    in.number("hold_pitch_deg", r.apTargets.pitchHoldDeg, -90, 90);
    in.number("hold_alt_ft", r.apTargets.holdAltFt, -2000, 70000);
    in.number("capture_alt_ft", r.apTargets.captureAltFt, -2000, 70000);
    in.number("ga_speed_kt", r.apTargets.gaSpeedKt, 0, 700);
    r.logRow = in.text("log");
    if (!in.bad.empty()) {
        error = "[resume] " + in.bad + " is missing or wrong";
        return false;
    }
    out = std::move(r);
    return true;
}

// ---- putting it back ----------------------------------------------------------------------------------

namespace {
int clampDetent(const ResumeState& r, const AircraftProfile& profile) {
    return std::clamp(r.flapDetent, 0,
                      std::max(0, static_cast<int>(profile.flapDetents.size()) - 1));
}
}  // namespace

void applyResumeStart(const ResumeState& r, const AircraftProfile& profile, StartCondition& start) {
    // Cruise: the heading is the aircraft's, not its track (Final would crab into the wind).
    start.kind = r.onGround ? StartCondition::Kind::Runway : StartCondition::Kind::Cruise;
    start.latDeg = r.latDeg;
    start.lonDeg = r.lonDeg;
    start.altMslFt = r.altMslFt;
    start.headingTrueDeg = r.headingTrueDeg;
    start.iasKt = r.iasKt;
    start.flightPathDeg = r.flightPathDeg;
    start.flapDetent = clampDetent(r, profile);
    start.gearDown = r.gearDown;
    start.throttleNorm = r.throttleNorm;
    start.fuelFraction = 0;
    start.fuelTanksLbs = r.fuelTanksLbs;
    start.fuelLbs = 0.1f;  // another number of tanks (the model changed): the same pounds
    for (float lbs : r.fuelTanksLbs) start.fuelLbs += lbs;
}

void applyResumeControls(const ResumeState& r, const AircraftProfile& profile, ControlInputs& c) {
    for (float& t : c.throttleNorm) t = r.throttleNorm;
    c.mixtureNorm = r.mixtureNorm;
    c.elevTrimNorm = r.elevTrimNorm;
    c.aileronTrimNorm = r.aileronTrimNorm;
    c.rudderTrimNorm = r.rudderTrimNorm;
    c.flapDetent = clampDetent(r, profile);
    c.speedbrakeNorm = r.speedbrakeNorm;
    c.speedbrakeArmed = r.speedbrakeArmed;
}

ResumePlan restoreResumePlan(const ResumeState& r, const NavDatabase& nav,
                             const std::string& navDir, const AircraftState& s,
                             Navigator& navigator) {
    navigator.setSourceSelect(r.guidance.select);
    if (r.planPath.empty()) return ResumePlan::Restored;
    FmsFile file;
    PlanBuildResult built = loadPlanFromFmsFile(r.planPath, nav, &file);
    if (!built.ok) {
        LOG_WARN("resume plan: %s", built.errors.empty() ? "unreadable" : built.errors[0].c_str());
        return ResumePlan::LegLost;
    }
    FlightPlan loaded = std::move(built.plan);
    loaded.originIdent = r.originIdent;
    loaded.destIdent = r.destIdent;
    loaded.cruiseAltFt = r.cruiseAltFt;
    if (r.legs[0].ident == loaded.legs[0].to.ident && r.legs[0].ident == "PPOS")
        loaded.legs[0].to.kind = WaypointKind::Synthetic;
    for (const std::string& note : applyFmsProcedures(loaded, file, navDir))
        LOG_WARN("resume plan: %s", note.c_str());
    navigator.setPlan(std::move(loaded));  // the approach too, by its id and transition

    FlightPlan& plan = navigator.editPlan();
    if (r.autoTransition) plan.approachTransition.clear();
    Navigator::Guidance g = r.guidance;
    const std::vector<size_t> kept = matchLegs(r.legs, plan.legs);
    if (!kept.empty() && (r.approachStartLeg < 0 || plan.approachStartLeg >= 0)) {
        std::vector<Leg> legs;
        for (size_t i = 0; i < kept.size(); ++i) {
            Leg l = plan.legs[kept[i]];
            if (straightLeg(r.legs[i].type)) l.type = r.legs[i].type;
            l.alt = r.legs[i].alt;
            legs.push_back(std::move(l));
        }
        plan.legs = std::move(legs);
        plan.approachStartLeg = r.approachStartLeg;
        const Waypoint& fix = plan.legs[static_cast<size_t>(g.activeLeg)].to;
        if (distNm(LatLon{fix.latDeg, fix.lonDeg}, r.legFix) <= kSameFixNm) {
            navigator.restoreGuidance(g);
            return ResumePlan::Restored;
        }
    }

    // Not the same legs (the data changed): the active fix, nearest to its old place from the end.
    const PlanLeg& active = r.legs[static_cast<size_t>(g.activeLeg)];
    const int fromEnd = static_cast<int>(r.legs.size()) - g.activeLeg;
    const int n = static_cast<int>(plan.legs.size());
    int best = -1;
    for (int i = 1; i < n; ++i) {
        const Leg& l = plan.legs[static_cast<size_t>(i)];
        if (!sameLeg(active, l) || distNm(LatLon{l.to.latDeg, l.to.lonDeg}, r.legFix) > kSameFixNm)
            continue;
        if (best < 0 || std::abs(n - i - fromEnd) < std::abs(n - best - fromEnd)) best = i;
    }
    if (best < 0) {
        LOG_WARN("resume plan: the active leg %s is gone", active.ident.c_str());
        navigator.activateNearestLeg(s);
        return ResumePlan::LegLost;
    }
    LOG_WARN("resume plan: not the same legs as before; flying to %s", active.ident.c_str());
    Leg& leg = plan.legs[static_cast<size_t>(best)];
    if (straightLeg(active.type)) leg.type = active.type;
    g.activeLeg = best;
    navigator.restoreGuidance(g);
    return ResumePlan::Changed;
}

void restoreResumeAutopilot(const ResumeState& r, ResumePlan plan, const AircraftState& s,
                            const NavState& nav, Autopilot& autopilot) {
    AutopilotState ap = r.ap;
    Autopilot::Targets targets = r.apTargets;
    const auto onPlan = [](LatMode m) { return m == LatMode::Nav || m == LatMode::Loc; };
    if (plan == ResumePlan::LegLost && (onPlan(ap.latActive) || onPlan(ap.latArmed))) {
        ap.latArmed = LatMode::Off;
        if (onPlan(ap.latActive)) {
            ap.latActive = LatMode::Hdg;
            ap.hdgBugMagDeg = static_cast<float>(std::round(
                wrap360(radToDeg(s.headingTrueRad) - static_cast<double>(nav.magVarDeg))));
        }
        if (ap.vertArmed == VertMode::Gs) ap.vertArmed = VertMode::Off;
        if (ap.vertActive == VertMode::Gs) {  // no glideslope to follow: hold this height
            ap.vertActive = VertMode::Alt;
            targets.holdAltFt = static_cast<float>(s.altMslFt + s.altBaroOffsetFt);
        }
    }
    autopilot.restore(ap, targets, s, nav);
}

// ---- when to save -----------------------------------------------------------------------------------------

bool resumeStablePoint(const AircraftState& s, bool gpwsWarning) {
    if (!s.valid || s.crashed) return false;
    if (s.wowAny) return s.wowAll && s.gsKt < kResumeStoppedKt;
    return s.altAglFt > kResumeMinAglFt && !s.stallWarning && !gpwsWarning &&
           std::fabs(radToDeg(s.rollRad)) < kResumeMaxBankDeg &&
           std::fabs(radToDeg(s.pitchRad)) < kResumeMaxPitchDeg;
}

void ResumeTracker::begin(const std::string& departureIdent, const AircraftState& s, bool flown) {
    *this = ResumeTracker{};
    active_ = true;
    departureIdent_ = departureIdent;
    wasAirborne_ = flown || (s.valid && !s.wowAny);
}

ResumeTracker::Do ResumeTracker::update(const AircraftState& s, double dtS, bool paused,
                                        bool gpwsWarning, const NavDatabase& nav) {
    if (!active_ || crashed_) return Do::Nothing;
    gpwsWarning_ = gpwsWarning;
    if (s.crashed) {
        crashed_ = true;
        return Do::Remove;
    }
    if (paused && !wasPaused_) due_ = true;
    wasPaused_ = paused;
    if (!paused) {
        sinceSaveS_ += dtS;
        if (sinceSaveS_ >= kSaveEveryS) due_ = true;
        if (!s.wowAny) {
            wasAirborne_ = true;
            finished_ = false;
            stoppedS_ = 0;
        } else if (s.gsKt >= kResumeStoppedKt) {
            stoppedS_ = 0;
        } else if (wasAirborne_ && !finished_) {
            const bool now = stoppedS_ < kFinishedS && stoppedS_ + dtS >= kFinishedS;
            stoppedS_ += dtS;
            if (now) {  // looked up once per stop
                const std::vector<const Airport*> near =
                    nav.nearestAirports(s.latDeg, s.lonDeg, 8, static_cast<float>(kArrivalNm));
                // A heliport next door does not make the airport of departure another one.
                finished_ =
                    !near.empty() && std::none_of(near.begin(), near.end(), [&](const Airport* a) {
                        return a->ident == departureIdent_;
                    });
                if (finished_) return Do::Remove;
            }
        }
    }
    if (!due_ || finished_ || !resumeStablePoint(s, gpwsWarning)) return Do::Nothing;
    due_ = false;
    sinceSaveS_ = 0;
    return Do::Save;
}

ResumeTracker::Do ResumeTracker::quit(const AircraftState& s) const {
    if (!active_) return Do::Nothing;
    if (crashed_ || finished_ || s.crashed) return Do::Remove;
    return resumeStablePoint(s, gpwsWarning_) ? Do::Save : Do::Nothing;
}

// ---- files --------------------------------------------------------------------------------------------------

ResumeFile::ResumeFile(std::string iniPath, const std::string& planPath)
    : iniPath_(std::move(iniPath)), planPaths_{planPath, planPath + "2"} {
    const size_t dot = planPath.rfind(".fms");
    if (dot != std::string::npos) planPaths_[1] = planPath.substr(0, dot) + "2.fms";
}

bool ResumeFile::save(const Simulation& sim, const std::string& logRow) {
    const auto fileName = [](const std::string& path) {
        const size_t slash = path.find_last_of("/\\");
        return slash == std::string::npos ? path : path.substr(slash + 1);
    };
    if (planInUse_ < 0) {  // the first save: which plan file does an older resume.ini name?
        Ini old;
        planInUse_ =
            old.loadFile(iniPath_) && old.getString("resume", "plan", "") == fileName(planPaths_[0])
                ? 0
                : 1;  // so that the first plan goes to resume_plan.fms
    }
    std::string planText;
    Scenario sc = sim.scenario();
    sc.inputs.clear();
    sc.resume = captureResume(sim, logRow, planText);
    int plan = planInUse_;
    if (!planText.empty()) {
        if (planText != planOnDisk_) {
            plan = 1 - planInUse_;
            if (!writeFileAtomic(planPaths_[plan], planText)) return false;
        }
        sc.resume->planPath = fileName(planPaths_[plan]);
    }
    if (!writeFileAtomic(iniPath_, scenarioToIni(sc))) return false;
    // The old plan stays: on a FAT card a power cut could undo the rename but not a deletion.
    planInUse_ = plan;
    planOnDisk_ = planText;
    return true;
}

void ResumeFile::remove() {
    planOnDisk_.clear();
    planInUse_ = 1;
    std::remove(iniPath_.c_str());
    for (const std::string& path : planPaths_) std::remove(path.c_str());
}

bool loadResume(const std::string& path, const NavDatabase& nav, const std::string& aircraftDir,
                const TerrainCoversFn& covered, Scenario& out, std::string& error) {
    error.clear();
    if (path.empty() || !fileExists(path)) return false;
    Scenario sc;
    if (!loadScenario(path, sc, error)) return false;
    if (!sc.resume) {
        error = path + ": no [resume] section";
        return false;
    }
    if (!fileExists(Paths::join(aircraftDir, sc.aircraftId + ".ini"))) {
        error = path + ": unknown aircraft '" + sc.aircraftId + "'";
        return false;
    }
    const Airport* airport = nav.findAirport(sc.airportIdent);
    if (!airport || !findRunway(*airport, sc.runwayIdent)) {
        error = path + ": " + sc.airportIdent + " " + sc.runwayIdent +
                " is not in the navigation database";
        return false;
    }
    if (covered && !covered(sc.resume->latDeg, sc.resume->lonDeg)) {
        error = path + ": the position is outside the terrain";
        return false;
    }
    out = std::move(sc);
    return true;
}

// ---- the main menu -------------------------------------------------------------------------------------------

std::string resumeLabel(const Scenario& s, const NavDatabase& nav) {
    std::string out = "RESUME: " + upper(s.aircraftId);
    if (!s.resume) return out;
    const ResumeState& r = *s.resume;
    if (!r.onGround && !r.destIdent.empty()) {
        char b[24];
        std::snprintf(b, sizeof b, ", %.0f NM TO ", static_cast<double>(r.distToDestNm));
        return out + b + r.destIdent;
    }
    const Airport* at = airportAt(nav, r.latDeg, r.lonDeg, r.onGround ? 2.0 : 100.0);
    if (at) return out + (r.onGround ? ", AT " : ", NEAR ") + at->ident;
    return out + (r.onGround ? ", ON THE GROUND" : ", IN THE AIR");
}

std::string resumeSummary(const Scenario& s) {
    if (!s.resume) return "";
    const ResumeState& r = *s.resume;
    const long minutes = std::lround(r.simTimeS / 60.0);
    char b[64];
    if (r.onGround)
        std::snprintf(b, sizeof b, "ON THE GROUND  %ld:%02ld FLOWN", minutes / 60, minutes % 60);
    else
        std::snprintf(b, sizeof b, "%.0f FT  %.0f KT  %ld:%02ld FLOWN",
                      std::round(r.altMslFt / 100.0) * 100.0, static_cast<double>(r.iasKt),
                      minutes / 60, minutes % 60);
    return b;
}

}  // namespace fsim

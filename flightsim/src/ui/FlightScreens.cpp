// Settings, pause menu and in-flight flight plan screens (WP H5).

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "core/Log.h"
#include "hud/StrokeFont.h"
#include "nav/FlightPlan.h"
#include "sim/FuelPlan.h"        // F6
#include "traffic/RadioQueue.h"  // A7
#include "ui/MenuScreens.h"
#include "ui/UiPainter.h"
#include "world/WorldOverlayLogic.h"

namespace fsim {

using namespace uilayout;

namespace {

// ---- settings ------------------------------------------------------------------------------------------------

struct SettingDef {
    const char* label;
    bool numeric;  // A does not change numbers (Left/Right do)
    std::string (*show)(const Settings&);
    void (*change)(Settings&, int dir);
};

std::string fmt(const char* f, double v) {
    char b[32];
    std::snprintf(b, sizeof b, f, v);
    return b;
}

template <class E> E cycleEnum(E v, int dir, int count) {
    return static_cast<E>(((static_cast<int>(v) + dir) % count + count) % count);
}

const SettingDef kSettingDefs[] = {
    {"HUD COLOR", false,
     [](const Settings& s) -> std::string {
         return s.hudColor == HudColor::Green   ? "GREEN"
                : s.hudColor == HudColor::White ? "WHITE"
                                                : "AMBER";
     },
     [](Settings& s, int d) { s.hudColor = cycleEnum(s.hudColor, d, 3); }},
    {"HUD DECLUTTER AT START", false,
     [](const Settings& s) -> std::string {
         return s.hudDeclutterDefault == HudDeclutter::Full  ? "FULL"
                : s.hudDeclutterDefault == HudDeclutter::Std ? "STD"
                                                             : "MIN";
     },
     [](Settings& s, int d) { s.hudDeclutterDefault = cycleEnum(s.hudDeclutterDefault, d, 3); }},
    {"PRESSURE UNITS", false,
     [](const Settings& s) -> std::string {
         return s.pressureUnits == PressureUnits::Hpa ? "HPA" : "INHG";
     },
     [](Settings& s, int d) { s.pressureUnits = cycleEnum(s.pressureUnits, d, 2); }},
    {"SHOW FPS", false, [](const Settings& s) -> std::string { return s.showFps ? "ON" : "OFF"; },
     [](Settings& s, int) { s.showFps = !s.showFps; }},
    {"MINI NAV", false,  // U1: as shown (a quick flight has it on)
     [](const Settings& s) -> std::string { return s.miniNavOn() ? "ON" : "OFF"; },
     [](Settings& s, int) { s.setMiniNav(!s.miniNavOn()); }},
    {"MINI NAV RANGE", false,
     [](const Settings& s) -> std::string {
         return s.hudMiniNavRangeNm <= 0 ? "AUTO" : fmt("%.0f NM", s.hudMiniNavRangeNm);
     },
     [](Settings& s, int d) {
         static const float kSteps[] = {0, 2, 5, 10, 20};
         int best = 0;
         float err = 1e9f;
         for (int i = 0; i < 5; ++i) {
             const float e = std::fabs(s.hudMiniNavRangeNm - kSteps[i]);
             if (e < err) {
                 err = e;
                 best = i;
             }
         }
         best = std::clamp(best + (d >= 0 ? 1 : -1), 0, 4);
         s.hudMiniNavRangeNm = kSteps[best];
     }},
    {"FIELD OF VIEW", true, [](const Settings& s) { return fmt("%.0f DEG", s.fovVerticalDeg); },
     [](Settings& s, int d) { s.fovVerticalDeg += 5.0f * static_cast<float>(d); }},
    {"GRAPHICS QUALITY", false,  // X3: terrain detail preset, applied at once
     [](const Settings& s) -> std::string {
         return s.graphicsQuality == GraphicsQuality::Low   ? "LOW"
                : s.graphicsQuality == GraphicsQuality::Med ? "MED"
                                                            : "HIGH";
     },
     [](Settings& s, int d) { s.graphicsQuality = cycleEnum(s.graphicsQuality, d, 3); }},
    {"VOLUME", true, [](const Settings& s) { return fmt("%.0f%%", s.volumePct); },
     [](Settings& s, int d) { s.volumePct += 10 * d; }},
    {"THROTTLE MODE", false,
     [](const Settings& s) -> std::string {
         return s.throttleMode == ThrottleMode::Rate ? "RATE" : "ABSOLUTE";
     },
     [](Settings& s, int d) { s.throttleMode = cycleEnum(s.throttleMode, d, 2); }},
    {"AUTO RUDDER", false,
     [](const Settings& s) -> std::string { return s.assistAutoRudder ? "ON" : "OFF"; },
     [](Settings& s, int) { s.assistAutoRudder = !s.assistAutoRudder; }},
    {"AUTO TRIM", false,
     [](const Settings& s) -> std::string { return s.assistAutoTrim ? "ON" : "OFF"; },
     [](Settings& s, int) { s.assistAutoTrim = !s.assistAutoTrim; }},
    {"PITCH DAMPER", false,  // F9
     [](const Settings& s) -> std::string { return s.assistPitchDamper ? "ON" : "OFF"; },
     [](Settings& s, int) { s.assistPitchDamper = !s.assistPitchDamper; }},
    {"PITCH SENSITIVITY", true, [](const Settings& s) { return fmt("%.2f", s.pitchSens); },
     [](Settings& s, int d) { s.pitchSens += 0.25f * static_cast<float>(d); }},
    {"ROLL SENSITIVITY", true, [](const Settings& s) { return fmt("%.2f", s.rollSens); },
     [](Settings& s, int d) { s.rollSens += 0.25f * static_cast<float>(d); }},
    {"RUDDER SENSITIVITY", true, [](const Settings& s) { return fmt("%.2f", s.rudderSens); },
     [](Settings& s, int d) { s.rudderSens += 0.25f * static_cast<float>(d); }},
    {"PITCH EXPO", true, [](const Settings& s) { return fmt("%.1f", s.pitchExpo); },
     [](Settings& s, int d) { s.pitchExpo += 0.1f * static_cast<float>(d); }},
    {"ROLL EXPO", true, [](const Settings& s) { return fmt("%.1f", s.rollExpo); },
     [](Settings& s, int d) { s.rollExpo += 0.1f * static_cast<float>(d); }},
    {"RUDDER EXPO", true, [](const Settings& s) { return fmt("%.1f", s.rudderExpo); },
     [](Settings& s, int d) { s.rudderExpo += 0.1f * static_cast<float>(d); }},
    {"WEATHER FROM METAR", false,  // X1
     [](const Settings& s) -> std::string { return s.weatherMetar ? "ON" : "OFF"; },
     [](Settings& s, int) { s.weatherMetar = !s.weatherMetar; }},
    {"TURBULENCE", true, [](const Settings& s) { return fmt("%.1f", s.weatherTurbulence); },
     [](Settings& s, int d) { s.weatherTurbulence += 0.1f * static_cast<float>(d); }},
    {"CLOUDS", false,  // W7
     [](const Settings& s) -> std::string {
         static const char* const kNames[] = {"AUTO", "OFF", "FEW", "SCT", "BKN", "OVC"};
         return kNames[static_cast<int>(s.clouds)];
     },
     [](Settings& s, int d) { s.clouds = cycleEnum(s.clouds, d, 6); }},
    {"CLOUD BASE", true, [](const Settings& s) { return fmt("%.0f FT", s.cloudBaseFt); },
     [](Settings& s, int d) { s.cloudBaseFt += 500.0f * static_cast<float>(d); }},
    {"TRAFFIC", false,  // A1: other aircraft
     [](const Settings& s) -> std::string {
         static const char* const kNames[] = {"OFF", "LIGHT", "NORMAL"};
         return kNames[static_cast<int>(s.traffic)];
     },
     [](Settings& s, int d) { s.traffic = cycleEnum(s.traffic, d, 3); }},
    {"RADIO CHATTER", false,  // A7: radio calls as text
     [](const Settings& s) -> std::string {
         static const char* const kNames[] = {"FULL", "KEY", "OFF"};
         return kNames[static_cast<int>(s.radioChatter)];
     },
     [](Settings& s, int d) { s.radioChatter = cycleEnum(s.radioChatter, d, 3); }},
    {"RADIO VOICE", false,  // A8: the calls spoken
     [](const Settings& s) -> std::string { return s.radioVoice ? "ON" : "OFF"; },
     [](Settings& s, int) { s.radioVoice = !s.radioVoice; }},
    {"RADIO: MY VOICE", false,  // A9: the player's calls spoken (needs RADIO VOICE)
     [](const Settings& s) -> std::string { return s.radioOwnVoice ? "ON" : "OFF"; },
     [](Settings& s, int) { s.radioOwnVoice = !s.radioOwnVoice; }},
    {"RADIO VOLUME", false,
     [](const Settings& s) -> std::string {
         static const char* const kNames[] = {"LOW", "NORMAL", "HIGH"};
         return kNames[static_cast<int>(s.radioVolume)];
     },
     [](Settings& s, int d) { s.radioVolume = cycleEnum(s.radioVolume, d, 3); }},
    {"GPWS VOICE", false,  // S2
     [](const Settings& s) -> std::string { return s.gpwsVoice ? "ON" : "OFF"; },
     [](Settings& s, int) { s.gpwsVoice = !s.gpwsVoice; }},
    {"LANDING DEBRIEF", false,  // U1
     [](const Settings& s) -> std::string { return s.landingDebrief ? "ON" : "OFF"; },
     [](Settings& s, int) { s.landingDebrief = !s.landingDebrief; }},
    {"OVERLAY ROUTE", false,                 // H10: AUTO (FULL HUD only) -> ON -> OFF
     [](const Settings& s) -> std::string {  // U1: as shown (a quick flight has it on)
         return world::overlayModeName(s.overlayToggles().routeMode);
     },
     [](Settings& s, int d) {
         s.overlayRoute = cycleEnum(s.overlayToggles().routeMode, d, 3);
         s.routeThisFlight = false;
     }},
    {"OVERLAY PATH", false,
     [](const Settings& s) -> std::string { return world::overlayModeName(s.overlayVpath); },
     [](Settings& s, int d) { s.overlayVpath = cycleEnum(s.overlayVpath, d, 3); }},
    {"OVERLAY AIRPORTS", false,
     [](const Settings& s) -> std::string { return s.overlayAirports ? "ON" : "OFF"; },
     [](Settings& s, int) { s.overlayAirports = !s.overlayAirports; }},
    {"OVERLAY RUNWAYS", false,
     [](const Settings& s) -> std::string { return s.overlayRunways ? "ON" : "OFF"; },
     [](Settings& s, int) { s.overlayRunways = !s.overlayRunways; }},
    {"AIRPORT RADIUS", false,
     [](const Settings& s) { return fmt("%.0f NM", s.overlayAirportRadiusNm); },
     [](Settings& s, int d) {
         static const float kSteps[] = {5, 10, 15, 25, 40, 60, 80};
         int best = 0;
         float err = 1e9f;
         for (int i = 0; i < 7; ++i) {
             const float e = std::fabs(s.overlayAirportRadiusNm - kSteps[i]);
             if (e < err) {
                 err = e;
                 best = i;
             }
         }
         best = std::clamp(best + (d >= 0 ? 1 : -1), 0, 6);
         s.overlayAirportRadiusNm = kSteps[best];
     }},
};
constexpr int kSettingCount = static_cast<int>(sizeof kSettingDefs / sizeof kSettingDefs[0]);

class SettingsScreen : public Screen {
public:
    SettingsScreen() : nav_(kSettingCount, kListRows) {}
    ScreenId id() const override { return ScreenId::Settings; }

    void update(const MenuInput& in, MenuSystem& m) override {
        nav_.handle(in);
        Settings& s = m.settings();
        const SettingDef& def = kSettingDefs[nav_.selected()];
        int dir = 0;
        if (in.right) dir = 1;
        if (in.left) dir = -1;
        if (in.accept && !def.numeric) dir = 1;
        if (dir != 0) {
            def.change(s, dir);
            s.clampAll();
            changed_ = true;
        }
        if (in.back || in.start) {
            if (changed_) {
                if (!m.env().settingsPath.empty() && !s.save(m.env().settingsPath))
                    LOG_WARN("settings: cannot write %s", m.env().settingsPath.c_str());
                MenuResult res;
                res.settingsChanged = true;
                m.post(std::move(res));
            }
            m.pop();
        }
    }

    void draw(Renderer2D& r, const UiTheme& t, const MenuSystem& m) const override {
        drawScreenFrame(r, t, "SETTINGS", "SAVED WHEN YOU LEAVE THIS SCREEN",
                        "UP DOWN MOVE   LEFT RIGHT CHANGE   B SAVE AND BACK");
        std::vector<ListRow> rows;
        for (const SettingDef& d : kSettingDefs) {
            ListRow row;
            row.label = d.label;
            row.value = d.show(m.settings());
            row.adjustable = true;
            rows.push_back(std::move(row));
        }
        drawList(r, t, r.centered(kContentX), kListTop, kContentW, kRowH, nav_, rows);
    }

private:
    ListNav nav_;
    bool changed_ = false;
};

// ---- radio log (A7) -------------------------------------------------------------------------------------------

// Sim time as mm:ss, h:mm:ss from an hour.
void formatCallTime(char* out, std::size_t n, double simTimeS) {
    const int s = static_cast<int>(std::clamp(simTimeS, 0.0, 359999.0));
    if (s >= 3600)
        std::snprintf(out, n, "%d:%02d:%02d", s / 3600, s / 60 % 60, s % 60);
    else
        std::snprintf(out, n, "%02d:%02d", s / 60, s % 60);
}

// The last radio calls, newest first, two lines each; all of them fit, so nothing scrolls.
class RadioLogScreen : public Screen {
public:
    ScreenId id() const override { return ScreenId::RadioLog; }

    void update(const MenuInput& in, MenuSystem& m) override {
        if (in.back) {
            m.pop();
        } else if (in.start) {
            MenuResult res;
            res.action = MenuAction::ResumeFlight;
            m.post(std::move(res));
        }
    }

    void draw(Renderer2D& r, const UiTheme& t, const MenuSystem& m) const override {
        const bool off = m.settings().radioChatter == traffic::RadioChatter::Off;
        const traffic::Radio* radio = m.flight().radio;
        const int count = radio ? radio->logCount() : 0;
        drawScreenFrame(r, t, "RADIO LOG",
                        off && count > 0 ? "RADIO CHATTER IS OFF" : "THE LAST CALLS, NEWEST FIRST",
                        "B BACK   START RESUME");
        const float x = r.centered(kContentX);
        if (count == 0) {
            r.text(x + 10, kListTop + 30, off ? "RADIO CHATTER IS OFF" : "NO CALLS YET",
                   TextSize::S, t.dim);
            return;
        }
        constexpr float kEntryStep = 36.0f, kLineStep = 14.0f, kTextX = 70.0f;
        static_assert(kListTop + 12 + (traffic::kRadioLog - 1) * kEntryStep + kLineStep <
                          kFooterRuleY,
                      "the whole log is on one page");
        float y = kListTop + 12;
        for (int i = 0; i < count; ++i, y += kEntryStep) {
            const traffic::RadioExchange& e = radio->log(i);
            char when[32];
            formatCallTime(when, sizeof when, e.startS);
            r.text(x, y, when, TextSize::S, t.dim);
            float lineY = y;
            for (const traffic::RadioText::Row& row : e.text.rows) {
                drawRow(r, t, x + kTextX, lineY, row);
                lineY += kLineStep;
            }
        }
    }

private:
    // The station in the accent color, the rest in the text color.
    static void drawRow(Renderer2D& r, const UiTheme& t, float x, float y,
                        const traffic::RadioText::Row& row) {
        const std::string line = row.text;
        const int len = static_cast<int>(line.size());
        const int a = std::clamp(row.stationAt, 0, len);
        const int b = std::clamp(row.stationAt + row.stationLen, a, len);
        const float adv = StrokeFont::advancePx(TextSize::S);
        const auto piece = [&](int from, int to, Color c) {
            if (to > from)
                r.text(
                    x + static_cast<float>(from) * adv, y,
                    line.substr(static_cast<std::size_t>(from), static_cast<std::size_t>(to - from))
                        .c_str(),
                    TextSize::S, c);
        };
        piece(0, a, t.text);
        piece(a, b, t.accent);
        piece(b, len, t.text);
    }
};

// ---- pause menu ---------------------------------------------------------------------------------------------------

class PauseScreen : public Screen {
public:
    explicit PauseScreen(const MenuSystem& m) : nav_(kPauseRows, kPauseRows) {
        const AircraftState* a = m.flight().aircraft;
        if (m.hasFlight() && a && a->crashed) nav_.select(2);  // U1: RESTART FLIGHT
    }
    ScreenId id() const override { return ScreenId::Pause; }

    void update(const MenuInput& in, MenuSystem& m) override {
        nav_.handle(in);
        if (in.back || in.start) {
            resume(m);
            return;
        }
        if (!in.accept) return;
        switch (nav_.selected()) {
        case 0: resume(m); break;
        case 1: m.push(makeFlightPlanScreen(m)); break;
        case 2:
            m.confirm("RESTART THIS FLIGHT?", [](MenuSystem& mm) {
                MenuResult res;
                res.action = MenuAction::RestartFlight;
                mm.post(std::move(res));
            });
            break;
        case 3: m.push(makeSetupScreen()); break;
        case 4: m.push(makeSettingsScreen()); break;
        case 5:
            m.confirm("LEAVE THIS FLIGHT AND GO\nTO THE MAIN MENU?", [](MenuSystem& mm) {
                mm.clearStack();
                mm.push(makeMainScreen(mm));
            });
            break;
        case 6:
            m.confirm("QUIT THE GAME?", [](MenuSystem& mm) {
                MenuResult res;
                res.action = MenuAction::Quit;
                mm.post(std::move(res));
            });
            break;
        case 7: m.push(makeHelpScreen(m, "")); break;
        case 8: {
            Settings& s = m.settings();
            s.setMiniNav(!s.miniNavOn());  // U1: from what is shown
            if (!m.env().settingsPath.empty() && !s.save(m.env().settingsPath))
                LOG_WARN("settings: cannot write %s", m.env().settingsPath.c_str());
            break;
        }
        case 9: {
            Settings& s = m.settings();
            world::OverlayToggles t = s.overlayToggles();
            world::overlayCycle(t);
            s.setOverlayToggles(t);
            if (!m.env().settingsPath.empty() && !s.save(m.env().settingsPath))
                LOG_WARN("settings: cannot write %s", m.env().settingsPath.c_str());
            break;
        }
        case 10: m.push(makeRadioLogScreen()); break;  // A7
        }
    }

    void draw(Renderer2D& r, const UiTheme& t, const MenuSystem& m) const override {
        float px = 0, py = 0;
        drawPanelFrame(r, t, 340, 440, "PAUSED", px, py);
        std::vector<ListRow> rows(kPauseRows);
        rows[0].label = "RESUME";
        rows[1].label = "FLIGHT PLAN";
        rows[2].label = "RESTART FLIGHT";
        rows[3].label = "NEW FLIGHT";
        rows[4].label = "SETTINGS";
        rows[5].label = "QUIT TO MENU";
        rows[6].label = "QUIT";
        rows[7].label = "HELP";
        rows[8].label = "MINI NAV";
        rows[8].value = m.settings().miniNavOn() ? "ON" : "OFF";  // U1
        rows[9].label = "OVERLAYS";
        rows[9].value =
            world::overlayPresetName(world::overlayMatchingPreset(m.settings().overlayToggles()));
        rows[10].label = "RADIO LOG";  // A7: last, so that the other rows keep their places
        drawList(r, t, px + 16, py + 44, 308, kPauseRowH, nav_, rows);
        r.text(r.centerX(), py + 44 + kPauseRows * kPauseRowH + 12, "A SELECT   START RESUME",
               TextSize::S, t.dim, HAlign::Center);
    }

private:
    static constexpr int kPauseRows = 11;
    static constexpr float kPauseRowH = 31.0f;  // A7: 11 rows and the hint in the 440 px panel

    static void resume(MenuSystem& m) {
        MenuResult res;
        res.action = MenuAction::ResumeFlight;
        m.post(std::move(res));
    }
    ListNav nav_;
};

// ---- flight plan in flight --------------------------------------------------------------------------------------

const char* legTypeName(LegType t) {
    static const char* const names[] = {"IF", "TF", "CF", "DF", "CA", "VA",
                                        "FA", "HM", "HA", "HF", "RF"};
    return names[static_cast<int>(t)];
}

std::string altText(const AltConstraint& a) {
    char b[32] = "";
    switch (a.kind) {
    case AltConstraintKind::None: break;
    case AltConstraintKind::At: std::snprintf(b, sizeof b, "%.0f", a.altFt); break;
    case AltConstraintKind::AtOrAbove: std::snprintf(b, sizeof b, "%.0f+", a.altFt); break;
    case AltConstraintKind::AtOrBelow: std::snprintf(b, sizeof b, "%.0f-", a.altFt); break;
    case AltConstraintKind::Between:
        std::snprintf(b, sizeof b, "%.0f-%.0f", a.alt2Ft, a.altFt);
        break;
    }
    return b;
}

// N11b: every change goes through the PlanEdit rules (NAVIGATION 2.4). Action rows first, then the
// legs: A = Direct-To (rule 1), X = ACTIVATE LEG, Y = DELETE (rule 7).
class FlightPlanScreen : public Screen {
public:
    explicit FlightPlanScreen(const MenuSystem& m) : nav_(kFixedRows, kListRows) {
        load(m);
        if (plan_.activeLeg >= 1 && plan_.activeLeg < static_cast<int>(legs_.size()))
            nav_.select(actionRows_ + plan_.activeLeg);
    }
    ScreenId id() const override { return ScreenId::FlightPlan; }

    void update(const MenuInput& in, MenuSystem& m) override {
        nav_.handle(in);
        if (in.back) {
            m.pop();
            return;
        }
        if (in.start) {
            MenuResult res;
            res.action = MenuAction::ResumeFlight;
            m.post(std::move(res));
            return;
        }
        const int sel = nav_.selected();
        if (sel >= actionRows_) {
            legButtons(in, m, sel - actionRows_);
            return;
        }
        if (!in.accept) return;
        const FlightContext& f = m.flight();
        switch (sel) {
        case kRowDirectTo: m.push(makeSearchScreen(SearchMode::DirectTo, m)); break;
        case kRowNewDest: m.push(makeSearchScreen(SearchMode::NewDestination, m)); break;
        case kRowApproach: m.push(makeApproachScreen(ApproachMode::Flight, m)); break;
        case kRowStar: m.push(makeProcedureScreen(false, ApproachMode::Flight, m)); break;  // N8
        case kRowSid: m.push(makeProcedureScreen(true, ApproachMode::Flight, m)); break;    // N8
        case kRowDepRunway: m.push(makeDepartureRunwayScreen(m)); break;
        case kRowActivateApproach: {
            MenuResult res;
            if (f.navigator && f.navigator->reenterApproach()) {
                res.action = MenuAction::ResumeFlight;
                res.message = "ACTIVATE APPROACH";
                m.post(std::move(res));
            } else {
                m.push(makeConfirmScreen("NO APPROACH TO ACTIVATE", nullptr));
            }
            break;
        }
        case kRowUndo:
            if (f.navigator) {
                MenuResult res;
                res.action = MenuAction::ResumeFlight;
                res.message = undoPlanEdit(*f.navigator, flightSimTimeS(m));
                m.post(std::move(res));
            }
            break;
        default: break;
        }
    }

    void draw(Renderer2D& r, const UiTheme& t, const MenuSystem&) const override {
        std::string sub = "NO FLIGHT PLAN";
        if (!legs_.empty()) {
            char b[96];
            std::snprintf(b, sizeof b, "%s > %s   %.0f NM%s%s", plan_.originIdent.c_str(),
                          plan_.destIdent.c_str(), distNm_,
                          plan_.approachId.empty() ? "" : "   APP ", plan_.approachId.c_str());
            sub = b;
        }
        const bool onLeg = nav_.selected() >= actionRows_;
        drawScreenFrame(r, t, "FLIGHT PLAN", sub,
                        onLeg ? "A DIRECT TO   X ACTIVATE   Y DELETE   B BACK"
                              : "A SELECT   B BACK   START RESUME");
        // 1.3: the F6 fuel line shares the subtitle's line, right aligned (at y 66 it was
        // drawn over the subtitle); it drops above the footer when both do not fit.
        if (fuelLine_[0]) {
            const float x0 = r.centered(kContentX);
            const float need = StrokeFont::measure(sub.c_str(), TextSize::S) +
                               StrokeFont::measure(fuelLine_, TextSize::S) +
                               3 * StrokeFont::advancePx(TextSize::S);
            if (need <= kContentW)
                r.text(x0 + kContentW, kSubtitleY, fuelLine_, TextSize::S, t.dim, HAlign::Right);
            else
                r.text(x0, kFooterRuleY - 10, fuelLine_, TextSize::S, t.dim);
        }
        std::vector<ListRow> rows(static_cast<size_t>(nav_.count()));
        const bool havePlan = !legs_.empty();
        rows[kRowDirectTo].label = "DIRECT TO IDENT...";
        rows[kRowNewDest].label = "NEW DESTINATION...";
        rows[kRowApproach].label = "CHANGE APPROACH...";
        rows[kRowStar] = {"ARRIVAL (STAR)...",
                          FlightSetup::procedureText(plan_.starId, plan_.starTransition)};
        rows[kRowSid] = {"DEPARTURE (SID)...",
                         FlightSetup::procedureText(plan_.sidId, plan_.sidTransition)};
        rows[kRowDepRunway] = {"DEPARTURE RUNWAY...", plan_.depRunway.empty() && havePlan
                                                          ? std::string("NONE")
                                                          : plan_.depRunway};
        rows[kRowActivateApproach].label = "ACTIVATE APPROACH";
        for (int i = kRowStar; i <= kRowDepRunway; ++i) {
            rows[static_cast<size_t>(i)].enabled = !nav_.isDisabled(i);
            rows[static_cast<size_t>(i)].dimValue = nav_.isDisabled(i);
        }
        rows[kRowActivateApproach].enabled = hasApproach_;
        if (actionRows_ > kFixedRows) rows[kRowUndo].label = "UNDO " + undoLabel_;
        for (size_t i = 0; i < legs_.size(); ++i) {
            const LegSummary& l = legs_[i];
            char b[96];
            char dtk[8] = "";
            if (l.dtkMagDeg) std::snprintf(dtk, sizeof dtk, "%03.0fM", *l.dtkMagDeg);
            char dist[16] = "";
            if (i > 0) std::snprintf(dist, sizeof dist, "%.1fNM", l.distNm);
            std::snprintf(b, sizeof b, "%c%2d %-7s %-2s %4s %7s",
                          static_cast<int>(i) == plan_.activeLeg ? '>' : ' ', l.index,
                          l.ident.c_str(), legTypeName(l.type), dtk, dist);
            ListRow& row = rows[static_cast<size_t>(actionRows_) + i];
            row.label = b;
            row.value = altText(l.alt);
            row.enabled = i > 0;
            row.dimValue = l.missedApproach;
        }
        const float x = r.centered(kContentX);
        drawList(r, t, x, kListTop, kContentW, kRowH, nav_, rows);
        // 1.3: the hint goes below the action rows (it sat on DEPARTURE once N8 made them 5).
        if (legs_.empty())
            r.text(x + 10, kListTop + static_cast<float>(actionRows_) * kRowH + 20,
                   "DIRECT TO CREATES A ONE-LEG PLAN", TextSize::S, t.dim);
    }

private:
    // N11b: the action rows. UNDO is there only while an undo is available (10 s).
    enum : int {
        kRowDirectTo,
        kRowNewDest,
        kRowApproach,
        kRowStar,
        kRowSid,
        kRowDepRunway,
        kRowActivateApproach,
        kRowUndo
    };
    static constexpr int kFixedRows = kRowUndo;

    void load(const MenuSystem& m) {
        const FlightContext& f = m.flight();
        plan_ = FlightPlan{};
        legs_.clear();
        fuelLine_[0] = 0;
        hasApproach_ = false;
        if (f.navigator && f.navigator->hasPlan()) {
            plan_ = f.navigator->plan();
            hasApproach_ = f.navigator->activeApproach() != nullptr;
            const NavDatabase& db = m.nav();
            legs_ = planSummary(plan_,
                                [&db](double lat, double lon) { return db.magVarDeg(lat, lon); });
            distNm_ = planDistNm(plan_);
            if (f.aircraft) {  // F6: fuel on board, endurance, and what is left at the destination
                const AircraftState& a = *f.aircraft;
                const double remNm = distRemainingNm(plan_, LatLon{a.latDeg, a.lonDeg}, false);
                const float gs = std::max(a.gsKt, 60.0f);
                char e[16], num[16], dest[16];
                formatEndurance(e, sizeof e, enduranceMin(a.fuelTotalLbs, a.fuelFlowLbsPerHr));
                std::snprintf(num, sizeof num, "%.0f", a.fuelTotalLbs);
                std::snprintf(dest, sizeof dest, "%.0f",
                              fuelAtDestinationLbs(a.fuelTotalLbs, a.fuelFlowLbsPerHr, remNm, gs));
                std::snprintf(fuelLine_, sizeof fuelLine_, "FUEL %s LB  %s  AT %s %s LB", num, e,
                              plan_.destIdent.c_str(), dest);
            }
        }
        const bool undo = f.navigator && f.navigator->undoAvailable(flightSimTimeS(m));
        undoLabel_ = undo ? f.navigator->undoLabel() : std::string();
        actionRows_ = kFixedRows + (undo ? 1 : 0);
        const bool onGround = f.aircraft && f.aircraft->wowAny;
        nav_.setCount(actionRows_ + static_cast<int>(legs_.size()));
        std::vector<char> disabled(static_cast<size_t>(nav_.count()), 0);
        disabled[kRowStar] = disabled[kRowSid] = legs_.empty() ? 1 : 0;  // N8: ARRIVAL, DEPARTURE
        disabled[kRowDepRunway] = legs_.empty() || !onGround ? 1 : 0;    // N11b: on the ground only
        disabled[kRowActivateApproach] = hasApproach_ ? 0 : 1;
        if (!legs_.empty()) disabled[static_cast<size_t>(actionRows_)] = 1;  // leg 0 = the origin
        nav_.setDisabled(disabled);
    }

    // A = Direct-To the leg's waypoint (rule 1), X = ACTIVATE LEG (rule 8), Y = DELETE (rule 7).
    void legButtons(const MenuInput& in, MenuSystem& m, int leg) {
        const FlightContext& f = m.flight();
        if (!f.navigator || leg < 1 || leg >= static_cast<int>(plan_.legs.size())) return;
        const Leg& l = plan_.legs[static_cast<size_t>(leg)];
        PlanEditResult edit;
        if (in.accept) {
            if (l.type == LegType::CA || l.type == LegType::VA) {  // an altitude, not a fix
                m.push(makeConfirmScreen("NO FIX: X ACTIVATES THE LEG", nullptr));
                return;
            }
            edit = directToLegIndex(plan_, leg, flightEditContext(m));
        } else if (in.x) {
            edit = activateLeg(plan_, leg, flightEditContext(m));
        } else if (in.y) {
            edit = deleteWaypoint(plan_, leg, flightEditContext(m));
        } else {
            return;
        }
        MenuResult res;
        if (!applyFlightEdit(m, edit, res)) {
            m.push(makeConfirmScreen(edit.message, nullptr));
            return;
        }
        if (in.y) {  // stay on the list to delete more; the message goes to the HUD now
            m.post(std::move(res));
            const bool wasActive = leg == plan_.activeLeg;
            const int keep = nav_.selected();
            load(m);
            // The active one: the plan is now [PPOS, DF next, ...], so select the new active leg.
            if (wasActive && plan_.activeLeg >= 1)
                nav_.select(actionRows_ + plan_.activeLeg);
            else
                nav_.select(std::min(keep, nav_.count() - 1));
            if (nav_.isDisabled(nav_.selected())) nav_.move(1);
            return;
        }
        res.action = MenuAction::ResumeFlight;
        m.post(std::move(res));
    }

    FlightPlan plan_;
    std::vector<LegSummary> legs_;
    char fuelLine_[96] = {0};  // F6
    double distNm_ = 0;
    bool hasApproach_ = false;
    int actionRows_ = kFixedRows;
    std::string undoLabel_;
    ListNav nav_;
};

}  // namespace

std::unique_ptr<Screen> makeSettingsScreen() {
    return std::make_unique<SettingsScreen>();
}
std::unique_ptr<Screen> makePauseScreen(const MenuSystem& menu) {
    return std::make_unique<PauseScreen>(menu);
}
std::unique_ptr<Screen> makeFlightPlanScreen(const MenuSystem& menu) {
    return std::make_unique<FlightPlanScreen>(menu);
}
std::unique_ptr<Screen> makeRadioLogScreen() {
    return std::make_unique<RadioLogScreen>();
}

}  // namespace fsim

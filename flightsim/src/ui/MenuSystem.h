#pragma once
// Menu system (WP H5): a stack of screens driven by MenuInput, drawn with Renderer2D. The state
// logic is independent of GL: update() consumes one frame of input and returns what the app should
// do ("start this scenario", "resume", "restart", "quit"); draw() only paints the current state.
//
//   Startup (no --scenario):  Main -> New flight (hub) -> Aircraft / Airport / Runway / Start type /
//                             Flight plan -> Approach -> START FLIGHT -> MenuAction::StartFlight
//   In flight (Pause button): Pause menu -> Resume / Flight plan / Restart / New flight / Settings /
//                             Quit to menu / Quit / Help / Mini nav / Overlays /
//                             Radio log (A7)
//   After a landing / crash:  Debrief -> Fly it again / Continue / New flight / Quit to menu (U1)
//   Challenges (U6):          Main -> Challenges -> a challenge or RANDOM LANDING; its debrief ->
//                             Fly it again / Next challenge / Challenges / Quit to menu
//
// Screens (internal, see MenuScreens.cpp) are pushed and popped through deferred commands, so a
// screen may request navigation from inside its own update().

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "app/Challenge.h"     // U6
#include "app/LandingScore.h"  // U1
#include "app/Scenario.h"
#include "app/Settings.h"
#include "core/AircraftProfile.h"
#include "core/AircraftState.h"
#include "core/NavDatabase.h"
#include "hud/Renderer2D.h"
#include "nav/ApproachBuilder.h"
#include "nav/Navigator.h"
#include "ui/FlightSetup.h"
#include "ui/ListNav.h"
#include "ui/MenuInput.h"
#include "ui/UiPainter.h"

namespace fsim {

namespace traffic {
class Radio;  // A7
}

enum class ScreenId {
    None,
    Main,
    Setup,
    Aircraft,
    AirportSearch,
    Runway,
    StartType,
    Plan,
    PlanFiles,
    Approach,
    Settings,
    Pause,
    FlightPlan,
    Confirm,
    Help,
    Procedure,   // N8: SID / STAR / transition lists
    FlightLog,   // U2: past flights (main menu)
    Conditions,  // U3: time, weather and wind of a new flight
    Debrief,     // U1: after a landing or a crash
    Challenges,  // U6: the list of challenges (main menu)
    RadioLog     // A7: the last radio calls (pause menu)
};
const char* screenName(ScreenId id);

enum class MenuAction {
    None,
    StartFlight,    // MenuResult::scenario: (re)initialise the simulation with it
    ResumeFlight,   // close the menu and fly on
    RestartFlight,  // re-initialise with the current flight's scenario
    Quit            // leave the game
};

// N11b: the second HUD line after a destructive plan edit (MenuResult::message2).
inline constexpr const char* kUndoHint = "R1+START UNDO";

struct MenuResult {
    MenuAction action = MenuAction::None;
    Scenario scenario;
    std::string message;           // short HUD message to show (e.g. "DIRECT TO KOTH")
    bool settingsChanged = false;  // settings were edited and saved: re-apply them
    // Additive (N11b): a second HUD line shown under `message` ("R1+START UNDO" after a
    // destructive plan edit); empty = none.
    std::string message2;
};

// Everything the menus need from the app. Directories and files are explicit so tests can point
// them anywhere. All pointers must outlive the MenuSystem.
struct MenuEnv {
    const NavDatabase* nav = nullptr;
    Settings* settings = nullptr;
    std::string settingsPath;           // saved on leaving the settings screen; empty = do not save
    std::string aircraftDir;            // assets/aircraft
    std::vector<std::string> planDirs;  // data/plans, assets/plans (earlier wins)
    std::string lastFlightPath;         // conf/last_flight.ini; empty or missing = not offered
    // U5: loads conf/resume.ini, false when there is nothing to resume (app/ResumeState
    // loadResume). Called each time the main menu opens; may be empty.
    std::function<bool(Scenario&)> loadResume;
    std::string flightLogPath;            // U2: conf/flightlog.csv; empty = no log
    std::string menuPlanPath;             // where a menu-built plan is written (conf/menu_plan.fms)
    std::string navDir;                   // <data>/nav, for real approach procedures
    std::string controlsDefaultsPath;     // assets/controls_default.ini (Help, H6)
    std::string controlsUserPath;         // conf/controls.ini, written by the button-test swaps
    std::string helpDir;                  // assets/help
    std::string attributionPath;          // data/ATTRIBUTION.txt, optional
    double refLatDeg = 0, refLonDeg = 0;  // nearest-airport reference when no flight is active
    bool hasRef = false;
    // U6: assets/challenges and conf/challenges.csv; empty = no challenges / no results. The
    // ground under RANDOM LANDING's final; empty = not checked.
    std::string challengeDir;
    std::string challengeResultsPath;
    GroundElevFn groundElevFt;
};

// What the pause menu may look at and change while a flight exists.
struct FlightContext {
    Navigator* navigator = nullptr;
    const AircraftState* aircraft = nullptr;
    const AircraftProfile* profile = nullptr;
    const Scenario* scenario = nullptr;
    const traffic::Radio* radio = nullptr;  // A7: for the RADIO LOG
};

// U1: what the debrief shows.
struct LandingDebrief {
    LandingScore landing;
    double flightS = 0;
    std::string aircraftId, crashReason;
    std::optional<ChallengeDebrief> challenge{};  // U6: the flight was a challenge
};

class MenuSystem;

class Screen {
public:
    virtual ~Screen() = default;
    virtual ScreenId id() const = 0;
    virtual void update(const MenuInput& in, MenuSystem& menu) = 0;
    virtual void draw(Renderer2D& r, const UiTheme& theme, const MenuSystem& menu) const = 0;
    // Overlays (dialogs) are drawn on top of the screen below them instead of replacing it.
    virtual bool isOverlay() const { return false; }
};

class MenuSystem {
public:
    explicit MenuSystem(MenuEnv env);
    ~MenuSystem();
    MenuSystem(const MenuSystem&) = delete;
    MenuSystem& operator=(const MenuSystem&) = delete;

    // ---- opening -------------------------------------------------------------------------
    void openMain();   // startup menu
    void openPause();  // needs setFlight() first
    // Additive (I2): L1 + Select with no flight plan opens the direct-to search on its own; B
    // closes it and the flight resumes. Needs setFlight() first.
    void openDirectTo();
    // U1: the debrief over the flight (needs setFlight() first).
    void openDebrief(const LandingDebrief& debrief);
    // Canned screens for screenshots and tests (documented in src/ui/README.md):
    //   main | setup | aircraft | airport[:TEXT] | runway[:ICAO] | start | conditions |
    //   plan[:FILE] | approach[:FILE] | settings | pause | radiolog | flightplan | confirm |
    //   challenges[:ID]
    // Returns false (with `error`) for an unknown spec.
    bool openCanned(const std::string& spec, std::string& error);
    void close();
    bool active() const { return !stack_.empty(); }
    ScreenId top() const { return stack_.empty() ? ScreenId::None : stack_.back()->id(); }
    int depth() const { return static_cast<int>(stack_.size()); }
    // True while the bottom screen is the main menu (no flight is shown behind it).
    bool fullScreen() const { return !stack_.empty() && stack_.front()->id() == ScreenId::Main; }

    // The flight the pause menu operates on (pointers must stay valid while it is set).
    void setFlight(const FlightContext& ctx) {
        flight_ = ctx;
        hasFlight_ = true;
    }
    void clearFlight() {
        hasFlight_ = false;
        flight_ = FlightContext{};
    }
    bool hasFlight() const { return hasFlight_; }
    const FlightContext& flight() const { return flight_; }

    // A flight failed to start: show the reason (single OK button).
    void showError(const std::string& message);

    // ---- frame ---------------------------------------------------------------------------
    MenuResult update(const MenuInput& in);
    void draw(Renderer2D& r) const;

    // ---- state shared with the screens -----------------------------------------------------
    const MenuEnv& env() const { return env_; }
    const NavDatabase& nav() const { return *env_.nav; }
    Settings& settings() { return *env_.settings; }
    const Settings& settings() const { return *env_.settings; }
    FlightSetup& setup() { return setup_; }
    const FlightSetup& setup() const { return setup_; }
    const std::vector<AircraftEntry>& aircraft() const { return aircraft_; }
    const AircraftEntry* aircraftEntry(const std::string& id) const;
    const RealApproachProvider& approachProvider() const { return provider_; }
    // Position nearest lists are measured from: the aircraft in flight, else the position of the
    // airport last selected (env refLat/LonDeg), else KPDX, else XTST.
    void referencePosition(double& latDeg, double& lonDeg) const;
    bool lastFlightAvailable() const;
    // U1: QUICK FLIGHT: the c172p on a 6 NM final to KPDX 28L with its ILS, few clouds and a light
    // wind ahead (XTST 27 without that runway). setup() is left as it is.
    Scenario quickFlightScenario() const;
    // U6: RANDOM LANDING: setup()'s aircraft on a 5 NM final to a runway long enough for it, within
    // 150 NM of setup()'s airport, in SURPRISE ME conditions. The same for the same seed (the clock
    // aside, which only REAL TIME NOW and, S3, the chance of rain under OVERCAST use). Nullopt: no
    // runway in range.
    std::optional<Scenario> randomLandingScenario(std::uint32_t seed) const;

    // Last gamepad event, copied in by the app each frame for the Help button test.
    struct PadProbeView {
        bool valid = false;
        bool axis = false;
        int sdlCode = -1;
        unsigned serial = 0;
    };
    void setPadProbe(const PadProbeView& probe) { probe_ = probe; }
    const PadProbeView& padProbe() const { return probe_; }

    // Deferred navigation (applied after the current update() returns).
    void push(std::unique_ptr<Screen> screen);
    void pop();
    void popTo(ScreenId id);  // keeps `id` on top; clears everything when it is not on the stack
    void replaceTop(std::unique_ptr<Screen> screen);
    void clearStack();
    // Results for the app, returned by the current update().
    void post(MenuResult result);
    // Builds the scenario from setup(), writes the plan and posts StartFlight. Shows a message
    // dialog and returns false on failure.
    bool startFlight();
    // Initialises setup() from a scenario (the pause menu's "New flight").
    void seedSetupFrom(const Scenario& s);
    void confirm(const std::string& message, std::function<void(MenuSystem&)> onYes);

private:
    struct Command {
        enum class Kind { Push, Pop, PopTo, Replace, Clear } kind = Kind::Pop;
        std::unique_ptr<Screen> screen;
        ScreenId target = ScreenId::None;
    };
    void applyCommands();

    MenuEnv env_;
    std::vector<std::unique_ptr<Screen>> stack_;
    std::vector<Command> commands_;
    FlightSetup setup_;
    std::vector<AircraftEntry> aircraft_;
    RealApproachProvider provider_;
    FlightContext flight_;
    bool hasFlight_ = false;
    MenuResult pending_;
    PadProbeView probe_;
};

// Menu spec helpers shared with App/Cli (parsing is trivial; kept here for tests).
std::string lastFlightSummary(const Scenario& s);

}  // namespace fsim

#include <doctest/doctest.h>

#include <filesystem>
#include <fstream>

#include "SimFixture.h"
#include "app/FlightLog.h"
#include "hud/Renderer2D.h"
#include "nav/NavDb.h"
#include "ui/FakeNavDb.h"
#include "ui/MenuScreens.h"
#include "ui/MenuSystem.h"

using namespace fsim;

namespace {

std::string tempDir(const char* leaf) {
    const std::filesystem::path p = std::filesystem::temp_directory_path() / "fsim_h5_tests" / leaf;
    std::filesystem::remove_all(p);
    std::filesystem::create_directories(p);
    return p.string();
}

// Presses a button `times` frames in a row; returns the last frame that produced a result.
MenuResult tap(MenuSystem& m, bool MenuInput::*button, int times = 1) {
    MenuResult last;
    for (int i = 0; i < times; ++i) {
        MenuInput in;
        in.*button = true;
        MenuResult r = m.update(in);
        if (r.action != MenuAction::None || r.settingsChanged || !r.message.empty()) last = r;
    }
    return last;
}

// A menu over the synthetic world (XTST only, or `navOverride`) with a simulation as the flight.
struct MenuFixture {
    test::SimFixture f;
    Settings settings;
    std::string dir;
    MenuEnv env;
    std::unique_ptr<MenuSystem> menu;

    explicit MenuFixture(const char* leaf, const NavDatabase* navOverride = nullptr) {
        dir = tempDir(leaf);
        env.nav = navOverride ? navOverride : &f.nav;
        env.settings = &settings;
        env.settingsPath = dir + "/settings.ini";
        env.aircraftDir = f.paths.asset("assets/aircraft");
        env.planDirs = {dir + "/plans", f.paths.asset("assets/plans")};
        env.lastFlightPath = dir + "/last_flight.ini";
        env.menuPlanPath = dir + "/menu_plan.fms";
        env.controlsDefaultsPath = f.paths.asset("assets/controls_default.ini");
        env.controlsUserPath = dir + "/controls.ini";
        env.helpDir = f.paths.asset("assets/help");
        env.attributionPath = dir + "/ATTRIBUTION.txt";
        menu = std::make_unique<MenuSystem>(env);
    }
    // Starts a cruise flight over XTST with the sample plan and its ILS 09 approach loaded.
    void startFlying() {
        REQUIRE(f.initText("[scenario]\naircraft = c172p\nairport = XTST\nrunway = 27\n"
                           "start = cruise\naltitude_ft = 5000\n"
                           "plan = assets/plans/XTST-pattern.fms\napproach = I09\n"));
        f.run(0.5);
        menu->setFlight(
            {&f.sim.navigator(), &f.sim.aircraft(), &f.sim.profile(), &f.sim.scenario()});
    }
};

}  // namespace

TEST_CASE("ui: main menu without a last flight starts on Quick flight, then New flight") {
    MenuFixture mf("main_nolast");
    MenuSystem& m = *mf.menu;
    m.openMain();
    CHECK(m.active());
    CHECK(m.top() == ScreenId::Main);
    CHECK(m.fullScreen());
    tap(m, &MenuInput::down);  // U1: no dead row, the cursor starts on Quick flight
    tap(m, &MenuInput::accept);
    CHECK(m.top() == ScreenId::Setup);
    tap(m, &MenuInput::back);
    CHECK(m.top() == ScreenId::Main);
    tap(m, &MenuInput::down, 2);  // U2: Flight log (U6: under Challenges)
    tap(m, &MenuInput::accept);
    CHECK(m.top() == ScreenId::FlightLog);
    tap(m, &MenuInput::back);
    CHECK(m.top() == ScreenId::Main);
    tap(m, &MenuInput::down);  // Settings
    tap(m, &MenuInput::accept);
    CHECK(m.top() == ScreenId::Settings);
    tap(m, &MenuInput::back);
    CHECK(m.top() == ScreenId::Main);
}

TEST_CASE("ui: resume last flight returns the saved scenario") {
    MenuFixture mf("main_last");
    Scenario last;
    last.aircraftId = "c172p";
    last.airportIdent = "XTST";
    last.runwayIdent = "09";
    last.startKind = "final";
    last.distanceNm = 6;
    REQUIRE(writeLastFlight(mf.env.lastFlightPath, last));
    MenuSystem m(mf.env);  // reads the last flight on construction
    CHECK(m.lastFlightAvailable());
    m.openMain();
    const MenuResult r = tap(m, &MenuInput::accept);  // first row = resume
    CHECK(r.action == MenuAction::StartFlight);
    CHECK(r.scenario.runwayIdent == "09");
    CHECK(r.scenario.startKind == "final");
    CHECK(r.scenario.distanceNm == doctest::Approx(6));
    // The New flight screen starts from the last flight's selections.
    CHECK(m.setup().runwayIdent == "09");
    CHECK(m.setup().startType == StartType::Final6Nm);
    CHECK(lastFlightSummary(last) == "C172P  XTST 09  6 NM FINAL");
}

TEST_CASE("ui: the first row resumes the flight when there is one, else flies the last one again") {
    MenuFixture mf("main_resume");
    Scenario last;
    last.runwayIdent = "09";
    REQUIRE(writeLastFlight(mf.env.lastFlightPath, last));
    bool available = true;
    mf.env.loadResume = [&](Scenario& out) {
        if (!available) return false;
        out = Scenario{};
        out.runwayIdent = "27";
        out.resume = ResumeState{};
        out.resume->altMslFt = 4321;
        return true;
    };
    MenuSystem m(mf.env);
    m.openMain();
    MenuResult r = tap(m, &MenuInput::accept);
    CHECK(r.action == MenuAction::StartFlight);
    REQUIRE(r.scenario.resume);
    CHECK(r.scenario.resume->altMslFt == 4321);
    available = false;  // asked again each time the main menu opens
    m.close();
    m.openMain();
    r = tap(m, &MenuInput::accept);
    CHECK(r.action == MenuAction::StartFlight);
    CHECK_FALSE(r.scenario.resume);
    CHECK(r.scenario.runwayIdent == "09");
}

TEST_CASE("ui: quit asks for confirmation") {
    MenuFixture mf("quit");
    MenuSystem& m = *mf.menu;
    m.openMain();
    tap(m, &MenuInput::down, 6);  // Quit (row 7; U1: Quick flight is the first)
    CHECK(tap(m, &MenuInput::accept).action == MenuAction::None);
    CHECK(m.top() == ScreenId::Confirm);
    CHECK(tap(m, &MenuInput::accept).action == MenuAction::None);  // the default answer is NO
    CHECK(m.top() == ScreenId::Main);
    tap(m, &MenuInput::accept);
    tap(m, &MenuInput::back);  // B = no
    CHECK(m.top() == ScreenId::Main);
    tap(m, &MenuInput::accept);
    tap(m, &MenuInput::left);  // YES
    CHECK(tap(m, &MenuInput::accept).action == MenuAction::Quit);
}

TEST_CASE("ui: new flight setup by typing an airport and starting") {
    test::FakeNavDb fake;
    MenuFixture mf("setup_flow", &fake);
    MenuSystem& m = *mf.menu;
    m.openMain();
    tap(m, &MenuInput::down);
    tap(m, &MenuInput::accept);  // New flight
    REQUIRE(m.top() == ScreenId::Setup);

    // Aircraft: the list comes from assets/aircraft; pick another entry.
    REQUIRE(m.aircraft().size() >= 2);
    tap(m, &MenuInput::accept);
    CHECK(m.top() == ScreenId::Aircraft);
    tap(m, &MenuInput::down);
    tap(m, &MenuInput::accept);
    CHECK(m.top() == ScreenId::Setup);
    const std::string picked = m.setup().aircraftId;
    CHECK(m.aircraftEntry(picked) != nullptr);

    // Airport: type "BBB" on the keyboard (A is under the cursor, B is one key to the right).
    tap(m, &MenuInput::down);
    tap(m, &MenuInput::accept);
    REQUIRE(m.top() == ScreenId::AirportSearch);
    tap(m, &MenuInput::right);
    tap(m, &MenuInput::accept, 3);
    tap(m, &MenuInput::start);   // done: focus moves to the results
    tap(m, &MenuInput::accept);  // first result: the exact ident KBBB
    CHECK(m.setup().airportIdent == "KBBB");
    CHECK(m.top() == ScreenId::Runway);
    tap(m, &MenuInput::down);  // 34
    tap(m, &MenuInput::accept);
    CHECK(m.top() == ScreenId::Setup);
    CHECK(m.setup().runwayIdent == "34");

    // Start type: Left/Right on the row cycles, A opens the list.
    tap(m, &MenuInput::down, 2);  // START row
    tap(m, &MenuInput::right, 2);
    CHECK(m.setup().startType == StartType::Final6Nm);
    tap(m, &MenuInput::accept);
    CHECK(m.top() == ScreenId::StartType);
    tap(m, &MenuInput::down, 2);   // IN THE AIR
    tap(m, &MenuInput::right, 3);  // AUTO -> 3,000 -> 3,500 -> 4,000
    tap(m, &MenuInput::accept);
    CHECK(m.top() == ScreenId::Setup);
    CHECK(m.setup().startType == StartType::InAir);
    CHECK(m.setup().inAirAltFt == 4000);

    // Start button.
    const MenuResult r = tap(m, &MenuInput::start);
    REQUIRE(r.action == MenuAction::StartFlight);
    CHECK(r.scenario.aircraftId == picked);
    CHECK(r.scenario.airportIdent == "KBBB");
    CHECK(r.scenario.runwayIdent == "34");
    CHECK(r.scenario.startKind == "cruise");
    CHECK(r.scenario.altitudeFt == doctest::Approx(4000));
    CHECK(m.top() == ScreenId::Setup);  // the app closes the menu once the flight has started
    m.close();
    CHECK_FALSE(m.active());
}

TEST_CASE("ui: airport search keyboard: delete, and B on an empty text leaves") {
    test::FakeNavDb fake;
    MenuFixture mf("search_flow", &fake);
    MenuSystem& m = *mf.menu;
    m.push(makeSearchScreen(SearchMode::StartAirport, m, "KAA"));
    m.update(MenuInput{});  // applies the push
    REQUIRE(m.top() == ScreenId::AirportSearch);
    tap(m, &MenuInput::back, 3);  // delete A, A, K
    CHECK(m.top() == ScreenId::AirportSearch);
    tap(m, &MenuInput::back);  // empty text: leaves the screen
    CHECK_FALSE(m.active());
}

TEST_CASE("ui: plan file and approach selection feed the scenario") {
    MenuFixture mf("plan_flow");
    MenuSystem& m = *mf.menu;
    std::string err;
    REQUIRE(m.openCanned("plan:XTST-pattern", err));
    INFO(err);
    CHECK(m.top() == ScreenId::Plan);
    CHECK(m.setup().planKind == PlanKind::File);
    CHECK(m.setup().approachId == "I09");
    CHECK(m.setup().airportIdent == "XTST");
    CHECK(m.setup().runwayIdent == "09");

    // Approach list: "no approach", I09, R09, VIS09. It opens on the current one.
    tap(m, &MenuInput::down, 5);  // APPROACH row (after DEPARTURE, ARRIVAL, DEST RUNWAY: N8)
    tap(m, &MenuInput::accept);
    REQUIRE(m.top() == ScreenId::Approach);
    tap(m, &MenuInput::down);  // R09
    tap(m, &MenuInput::accept);
    // N8: then its transition: AUTO, VECTORS, the IAFs.
    REQUIRE(m.top() == ScreenId::Procedure);
    tap(m, &MenuInput::down);  // VECTORS
    tap(m, &MenuInput::accept);
    CHECK(m.top() == ScreenId::Plan);
    CHECK(m.setup().approachId == "R09");
    CHECK(m.setup().approachTransition == "VECTORS");

    // Back on the hub, the START FLIGHT row writes the plan to menu_plan.fms and the scenario
    // references it.
    tap(m, &MenuInput::back);
    REQUIRE(m.top() == ScreenId::Setup);
    tap(m, &MenuInput::down, 8);  // START FLIGHT (after FUEL, F6, and CONDITIONS, U3)
    const MenuResult r = tap(m, &MenuInput::accept);
    REQUIRE(r.action == MenuAction::StartFlight);
    CHECK(r.scenario.planPath == mf.env.menuPlanPath);
    CHECK(r.scenario.approachId == "R09");
    REQUIRE(std::filesystem::exists(mf.env.menuPlanPath));
    std::ifstream in(mf.env.menuPlanPath);
    const std::string text((std::istreambuf_iterator<char>(in)), {});
    CHECK(text.find("APP R09") != std::string::npos);
    CHECK(text.find("APPTRANS VECTORS") != std::string::npos);  // N8

    // ... and the simulation takes it.
    REQUIRE(mf.f.sim.init(r.scenario, "", mf.f.error));
    CHECK(mf.f.sim.navigator().plan().approachId == "R09");
    CHECK(mf.f.sim.navigator().plan().approachStartLeg > 0);
}

TEST_CASE("ui: pause menu resumes, restarts and leaves") {
    MenuFixture mf("pause");
    MenuSystem& m = *mf.menu;
    mf.startFlying();
    m.openPause();
    CHECK(m.top() == ScreenId::Pause);
    CHECK_FALSE(m.fullScreen());
    CHECK(tap(m, &MenuInput::accept).action == MenuAction::ResumeFlight);  // RESUME
    m.openPause();
    CHECK(tap(m, &MenuInput::start).action == MenuAction::ResumeFlight);  // Start resumes
    m.openPause();
    CHECK(tap(m, &MenuInput::back).action == MenuAction::ResumeFlight);  // B resumes

    // Restart needs a yes.
    m.openPause();
    tap(m, &MenuInput::down, 2);
    CHECK(tap(m, &MenuInput::accept).action == MenuAction::None);
    CHECK(m.top() == ScreenId::Confirm);
    CHECK(tap(m, &MenuInput::accept).action == MenuAction::None);  // default NO
    CHECK(m.top() == ScreenId::Pause);
    tap(m, &MenuInput::accept);
    tap(m, &MenuInput::left);
    CHECK(tap(m, &MenuInput::accept).action == MenuAction::RestartFlight);

    // New flight is seeded from the running flight.
    m.openPause();
    tap(m, &MenuInput::down, 3);
    tap(m, &MenuInput::accept);
    CHECK(m.top() == ScreenId::Setup);
    CHECK(m.setup().airportIdent == "XTST");
    CHECK(m.setup().startType == StartType::InAir);
    CHECK(m.setup().inAirAltFt == 5000);

    // Quit to menu: confirm, then the main menu is the bottom of the stack.
    m.openPause();
    tap(m, &MenuInput::down, 5);
    tap(m, &MenuInput::accept);
    tap(m, &MenuInput::left);
    CHECK(tap(m, &MenuInput::accept).action == MenuAction::None);
    CHECK(m.top() == ScreenId::Main);
    CHECK(m.fullScreen());

    // Quit the game.
    m.openPause();
    tap(m, &MenuInput::down, 6);
    tap(m, &MenuInput::accept);
    tap(m, &MenuInput::left);
    CHECK(tap(m, &MenuInput::accept).action == MenuAction::Quit);

    // Mini nav is row 8 and writes the setting without leaving the pause menu.
    m.openPause();
    CHECK_FALSE(mf.settings.hudMiniNav);
    tap(m, &MenuInput::down, 8);
    CHECK(tap(m, &MenuInput::accept).action == MenuAction::None);
    CHECK(m.top() == ScreenId::Pause);
    CHECK(mf.settings.hudMiniNav);
    CHECK(std::filesystem::exists(mf.env.settingsPath));
    Settings saved;
    saved.load("", mf.env.settingsPath);
    CHECK(saved.hudMiniNav);

    // Overlays is the next row. Accept cycles AUTO -> ROUTE+PATH (H10) and saves immediately.
    CHECK(mf.settings.overlayRoute == world::OverlayMode::Auto);
    tap(m, &MenuInput::down, 1);
    CHECK(tap(m, &MenuInput::accept).action == MenuAction::None);
    CHECK(m.top() == ScreenId::Pause);
    CHECK(mf.settings.overlayRoute == world::OverlayMode::On);
    CHECK(mf.settings.overlayVpath == world::OverlayMode::On);
    saved.load("", mf.env.settingsPath);
    CHECK(saved.overlayRoute == world::OverlayMode::On);
}

TEST_CASE("ui: RADIO CHATTER is the settings row after TRAFFIC (A7)") {
    MenuFixture mf("radio_setting");
    MenuSystem& m = *mf.menu;
    std::string err;
    REQUIRE(m.openCanned("settings", err));
    tap(m, &MenuInput::down, 23);  // TRAFFIC
    tap(m, &MenuInput::right);
    CHECK(mf.settings.traffic == traffic::TrafficDensity::Normal);
    tap(m, &MenuInput::down);  // RADIO CHATTER
    CHECK(mf.settings.radioChatter == traffic::RadioChatter::Key);
    tap(m, &MenuInput::right);
    CHECK(mf.settings.radioChatter == traffic::RadioChatter::Off);
    tap(m, &MenuInput::accept);  // A cycles on: round to FULL
    CHECK(mf.settings.radioChatter == traffic::RadioChatter::Full);
    tap(m, &MenuInput::left);
    CHECK(mf.settings.radioChatter == traffic::RadioChatter::Off);
    CHECK(tap(m, &MenuInput::back).settingsChanged);
    Settings saved;
    saved.load("", mf.env.settingsPath);
    CHECK(saved.radioChatter == traffic::RadioChatter::Off);
}

TEST_CASE("ui: RADIO VOICE, MY VOICE and VOLUME are the rows after RADIO CHATTER (A8, A9)") {
    MenuFixture mf("radio_voice_setting");
    MenuSystem& m = *mf.menu;
    std::string err;
    REQUIRE(m.openCanned("settings", err));
    tap(m, &MenuInput::down, 25);  // TRAFFIC, RADIO CHATTER, RADIO VOICE
    CHECK(mf.settings.radioVoice);
    tap(m, &MenuInput::right);
    CHECK_FALSE(mf.settings.radioVoice);
    tap(m, &MenuInput::down);  // RADIO: MY VOICE (A9)
    CHECK(mf.settings.radioOwnVoice);
    tap(m, &MenuInput::accept);
    CHECK_FALSE(mf.settings.radioOwnVoice);
    CHECK_FALSE(mf.settings.radioVoice);  // the row above untouched
    tap(m, &MenuInput::down);             // RADIO VOLUME
    CHECK(mf.settings.radioVolume == RadioVolume::Normal);
    tap(m, &MenuInput::right);
    CHECK(mf.settings.radioVolume == RadioVolume::High);
    tap(m, &MenuInput::accept);  // A cycles on: round to LOW
    CHECK(mf.settings.radioVolume == RadioVolume::Low);
    tap(m, &MenuInput::left);
    CHECK(mf.settings.radioVolume == RadioVolume::High);
    CHECK(mf.settings.radioChatter == traffic::RadioChatter::Key);  // the row above untouched
    CHECK(mf.settings.gpwsVoice);
    CHECK(tap(m, &MenuInput::back).settingsChanged);
    Settings saved;
    saved.load("", mf.env.settingsPath);
    CHECK_FALSE(saved.radioVoice);
    CHECK_FALSE(saved.radioOwnVoice);
    CHECK(saved.radioVolume == RadioVolume::High);
}

TEST_CASE("ui: RADIO LOG is the pause menu's last row; B goes back, Start resumes (A7)") {
    MenuFixture mf("radio_log");
    MenuSystem& m = *mf.menu;
    mf.startFlying();
    m.openPause();
    tap(m, &MenuInput::down, 10);
    CHECK(tap(m, &MenuInput::accept).action == MenuAction::None);
    CHECK(m.top() == ScreenId::RadioLog);
    CHECK(std::string(screenName(m.top())) == "radiolog");
    tap(m, &MenuInput::back);
    CHECK(m.top() == ScreenId::Pause);
    tap(m, &MenuInput::accept);  // the row is still selected
    REQUIRE(m.top() == ScreenId::RadioLog);
    CHECK(tap(m, &MenuInput::start).action == MenuAction::ResumeFlight);
    // Eleven rows: up from the first one wraps to it.
    m.openPause();
    tap(m, &MenuInput::up);
    tap(m, &MenuInput::accept);
    CHECK(m.top() == ScreenId::RadioLog);
}

TEST_CASE("ui: in-flight plan screen: direct-to a leg, re-enter the approach, direct-to an ident") {
    MenuFixture mf("flightplan");
    MenuSystem& m = *mf.menu;
    mf.startFlying();
    Navigator& nav = mf.f.sim.navigator();
    REQUIRE(nav.hasPlan());
    REQUIRE(nav.activeApproach() != nullptr);
    const int active = nav.plan().activeLeg;
    REQUIRE(active >= 1);
    REQUIRE(active + 1 < static_cast<int>(nav.plan().legs.size()));
    const std::string fix = nav.plan().legs[static_cast<size_t>(active) + 1].to.ident;

    m.openPause();
    tap(m, &MenuInput::down);
    tap(m, &MenuInput::accept);  // FLIGHT PLAN
    REQUIRE(m.top() == ScreenId::FlightPlan);
    // Rows: 7 actions (N11b), then the legs. The list opens on the active leg: go to the next one.
    tap(m, &MenuInput::down);
    MenuResult r = tap(m, &MenuInput::accept);
    CHECK(r.action == MenuAction::ResumeFlight);
    CHECK(r.message.find("DIRECT TO") == 0);
    CHECK(nav.plan().legs[static_cast<size_t>(nav.plan().activeLeg)].to.ident == fix);

    // ACTIVATE APPROACH (was RE-ENTER APPROACH): the last action row.
    m.openPause();
    tap(m, &MenuInput::down);
    tap(m, &MenuInput::accept);
    tap(m, &MenuInput::up);  // the active leg is now leg 1 (row 8); row 7 (leg 0) is disabled
    r = tap(m, &MenuInput::accept);
    CHECK(r.action == MenuAction::ResumeFlight);
    CHECK(r.message == "ACTIVATE APPROACH");

    // Direct-to an ident through the search screen; "XTST" is the only airport in this database.
    m.push(makeSearchScreen(SearchMode::DirectTo, m, "XTST"));
    m.update(MenuInput{});
    REQUIRE(m.top() == ScreenId::AirportSearch);
    tap(m, &MenuInput::start);  // done: focus on the results
    r = tap(m, &MenuInput::accept);
    CHECK(r.action == MenuAction::ResumeFlight);
    CHECK(r.message == "DIRECT TO XTST");
    CHECK(nav.plan().legs[static_cast<size_t>(nav.plan().activeLeg)].to.ident == "XTST");
}

// ---- N11b: plan edits on the screens ------------------------------------------------------------

namespace {

// Runs `fn` inside a menu frame, the way a screen does (results are posted from update()).
class RunScreen : public Screen {
public:
    explicit RunScreen(std::function<void(MenuSystem&)> fn) : fn_(std::move(fn)) {}
    ScreenId id() const override { return ScreenId::None; }
    void update(const MenuInput&, MenuSystem& m) override {
        if (!fn_) return;
        auto fn = std::move(fn_);
        fn_ = nullptr;
        fn(m);
    }
    void draw(Renderer2D&, const UiTheme&, const MenuSystem&) const override {}

private:
    std::function<void(MenuSystem&)> fn_;
};

MenuResult runInMenu(MenuSystem& m, std::function<void(MenuSystem&)> fn) {
    m.push(std::make_unique<RunScreen>(std::move(fn)));
    m.update(MenuInput{});  // applies the push
    return m.update(MenuInput{});
}

// Pause -> FLIGHT PLAN; the list opens on the active leg.
void openPlanScreen(MenuSystem& m) {
    m.openPause();
    tap(m, &MenuInput::down);
    tap(m, &MenuInput::accept);
    REQUIRE(m.top() == ScreenId::FlightPlan);
}

// The in-flight NEW DESTINATION search with `ident` typed, A on the first hit.
void newDestinationSearch(MenuSystem& m, const char* ident) {
    m.push(makeSearchScreen(SearchMode::NewDestination, m, ident));
    m.update(MenuInput{});
    REQUIRE(m.top() == ScreenId::AirportSearch);
    tap(m, &MenuInput::start);  // done: focus on the results
    tap(m, &MenuInput::accept);
}

}  // namespace

TEST_CASE("ui: N11b plan screen rows and leg buttons: A direct-to, X activate, Y delete") {
    MenuFixture mf("n11b_legs");
    MenuSystem& m = *mf.menu;
    REQUIRE(
        mf.f.initText("[scenario]\naircraft = c172p\nairport = XTST\nrunway = 27\n"
                      "start = cruise\naltitude_ft = 5000\nplan = assets/plans/XTST-lnav.fms\n"));
    mf.f.run(0.5);
    m.setFlight(
        {&mf.f.sim.navigator(), &mf.f.sim.aircraft(), &mf.f.sim.profile(), &mf.f.sim.scenario()});
    Navigator& nav = mf.f.sim.navigator();
    REQUIRE(nav.plan().approachStartLeg < 0);

    // A on the next leg: Direct-To it (rule 1); the plan is [PPOS, DF X, ...], X active.
    openPlanScreen(m);
    tap(m, &MenuInput::down);
    MenuResult r = tap(m, &MenuInput::accept);
    CHECK(r.action == MenuAction::ResumeFlight);
    CHECK(r.message.rfind("DIRECT TO ", 0) == 0);
    CHECK(r.message2.empty());  // not destructive
    REQUIRE(nav.plan().activeLeg == 1);
    m.close();
    const FlightPlan p0 = nav.plan();
    const int enrouteEnd =
        p0.approachStartLeg >= 0 ? p0.approachStartLeg : static_cast<int>(p0.legs.size()) - 1;
    REQUIRE(enrouteEnd >= 3);  // legs 2 and 3 are enroute waypoints

    // X on leg 2: ACTIVATE LEG, no direct-to (the legs stay).
    openPlanScreen(m);
    tap(m, &MenuInput::down);
    r = tap(m, &MenuInput::x);
    CHECK(r.action == MenuAction::ResumeFlight);
    CHECK(r.message == "ACTIVATE LEG " + p0.legs[2].to.ident);
    CHECK(nav.plan().activeLeg == 2);
    CHECK(nav.plan().legs.size() == p0.legs.size());
    m.close();

    // Y on the leg after the active one: deleted (rule 7); the list stays open on the next row.
    openPlanScreen(m);
    tap(m, &MenuInput::down);
    const std::string gone = nav.plan().legs[3].to.ident;
    r = tap(m, &MenuInput::y);
    CHECK(r.action == MenuAction::None);
    CHECK(r.message == gone + " DELETED");
    CHECK(m.top() == ScreenId::FlightPlan);
    CHECK(nav.plan().legs.size() == p0.legs.size() - 1);
    CHECK(nav.plan().activeLeg == 2);

    // The action rows, upward from the active leg (row 7 + 2): leg 0 is disabled, and so are
    // ACTIVATE APPROACH (no approach) and DEPARTURE RUNWAY (in the air). Then SID, STAR, CHANGE
    // APPROACH, NEW DESTINATION, DIRECT TO.
    m.close();
    openPlanScreen(m);
    tap(m, &MenuInput::up, 2);  // leg 1, then DEPARTURE (SID)
    tap(m, &MenuInput::accept);
    CHECK(m.top() == ScreenId::Procedure);
    tap(m, &MenuInput::back);
    tap(m, &MenuInput::up, 2);  // ARRIVAL, CHANGE APPROACH
    tap(m, &MenuInput::accept);
    CHECK(m.top() == ScreenId::Approach);
    tap(m, &MenuInput::back);
    tap(m, &MenuInput::up);  // NEW DESTINATION
    tap(m, &MenuInput::accept);
    CHECK(m.top() == ScreenId::AirportSearch);
    tap(m, &MenuInput::back);  // B on the empty keyboard leaves
    CHECK(m.top() == ScreenId::FlightPlan);
    tap(m, &MenuInput::up);  // DIRECT TO
    tap(m, &MenuInput::accept);
    CHECK(m.top() == ScreenId::AirportSearch);
}

TEST_CASE("ui: N11b new destination: KEEP / CLEAR prompt (CLEAR, B cancels), offer, undo window") {
    test::FakeNavDb db;
    MenuFixture mf("n11b_newdest", &db);
    MenuSystem& m = *mf.menu;
    mf.startFlying();
    Navigator& nav = mf.f.sim.navigator();
    const double t0 = mf.f.sim.aircraft().simTimeS;
    REQUIRE(nav.plan().destIdent == "XTST");
    const FlightPlan before = nav.plan();

    // The prompt opens on CLEAR ROUTE; B cancels without a change.
    openPlanScreen(m);
    newDestinationSearch(m, "KBBB");
    REQUIRE(m.top() == ScreenId::Confirm);
    tap(m, &MenuInput::back);
    CHECK(m.top() == ScreenId::FlightPlan);
    CHECK(nav.plan().destIdent == "XTST");
    CHECK(nav.plan().legs.size() == before.legs.size());
    CHECK_FALSE(nav.undoAvailable(t0));

    // A on the default: CLEAR ROUTE (rule 5), then the new airport's approaches with NOT NOW.
    newDestinationSearch(m, "KBBB");
    REQUIRE(m.top() == ScreenId::Confirm);
    tap(m, &MenuInput::accept);
    CHECK(m.top() == ScreenId::Approach);
    CHECK(nav.plan().destIdent == "KBBB");
    CHECK(nav.plan().legs.size() == 2);  // [PPOS, DF KBBB]
    CHECK(nav.undoAvailable(t0));
    MenuResult r = tap(m, &MenuInput::accept);  // NOT NOW is selected
    CHECK(r.action == MenuAction::ResumeFlight);
    CHECK(r.message == "NEW DEST KBBB, ROUTE CLEARED");
    CHECK(r.message2 == kUndoHint);
    CHECK(nav.plan().approachStartLeg < 0);
    m.close();

    // Inside the window the UNDO row sits above the legs; it brings the old plan back.
    openPlanScreen(m);
    tap(m, &MenuInput::up);  // leg 0 is disabled: UNDO PLAN CLEARED
    r = tap(m, &MenuInput::accept);
    CHECK(r.action == MenuAction::ResumeFlight);
    CHECK(r.message == "PLAN CLEARED UNDONE");
    CHECK(nav.plan().destIdent == "XTST");
    CHECK(nav.plan().legs.size() == before.legs.size());
    CHECK(nav.plan().approachId == before.approachId);
    m.close();

    // KEEP ROUTE: the enroute legs stay and end at the new destination.
    openPlanScreen(m);
    newDestinationSearch(m, "KBBB");
    tap(m, &MenuInput::up);  // KEEP ROUTE
    tap(m, &MenuInput::accept);
    REQUIRE(m.top() == ScreenId::Approach);
    r = tap(m, &MenuInput::back);  // B on the offer = NOT NOW
    CHECK(r.action == MenuAction::ResumeFlight);
    CHECK(r.message == "NEW DEST KBBB, ROUTE KEPT");
    CHECK(r.message2 == kUndoHint);
    CHECK(nav.plan().destIdent == "KBBB");
    CHECK(nav.plan().legs.size() > 2);
    m.close();

    // A new flight never offers the last flight's undo (its sim clock starts again).
    {
        REQUIRE(nav.applyEdit(
            changeDestination(nav.plan(), db, "KBBB", "", false, flightEditContext(m)),
            mf.f.sim.aircraft().simTimeS));
        REQUIRE(nav.undoAvailable(mf.f.sim.aircraft().simTimeS));
        mf.startFlying();
        CHECK_FALSE(nav.undoAvailable(mf.f.sim.aircraft().simTimeS));
        openPlanScreen(m);
        tap(m, &MenuInput::up);
        r = tap(m, &MenuInput::accept);
        CHECK(r.message.find("UNDONE") == std::string::npos);
        CHECK(nav.plan().destIdent == "XTST");
        m.close();
        newDestinationSearch(m, "KBBB");  // back to the state the next check expects
        tap(m, &MenuInput::up);
        tap(m, &MenuInput::accept);
        tap(m, &MenuInput::back);
        m.close();
    }

    // Outside the window there is no UNDO row and nothing to undo.
    mf.f.run(Navigator::kUndoWindowS + 1.0);
    CHECK_FALSE(nav.undoAvailable(mf.f.sim.aircraft().simTimeS));
    openPlanScreen(m);
    tap(m, &MenuInput::up);
    r = tap(m, &MenuInput::accept);
    CHECK(r.message.find("UNDONE") == std::string::npos);
    CHECK(nav.plan().destIdent == "KBBB");
    CHECK(undoPlanEdit(nav, mf.f.sim.aircraft().simTimeS) == "NOTHING TO UNDO");
}

TEST_CASE("ui: N11b Direct-To with NAV engaged: off the plan, another airport, new destination") {
    test::FakeNavDb db;
    MenuFixture mf("n11b_nav", &db);
    MenuSystem& m = *mf.menu;
    REQUIRE(mf.f.initText("[scenario]\naircraft = c172p\nairport = XTST\nrunway = 27\n"
                          "start = cruise\naltitude_ft = 5000\n"
                          "plan = assets/plans/XTST-pattern.fms\n"
                          "[autopilot]\nengage = ap nav alt\nalt_bug_ft = 5000\n"));
    mf.f.run(0.5);
    m.setFlight(
        {&mf.f.sim.navigator(), &mf.f.sim.aircraft(), &mf.f.sim.profile(), &mf.f.sim.scenario()});
    Navigator& nav = mf.f.sim.navigator();
    const AutopilotState& ap = mf.f.sim.autopilot().state();
    REQUIRE(ap.apEngaged);
    REQUIRE(ap.latActive == LatMode::Nav);

    // A fix off the plan (rule 2): DIRECT TO X, THEN Y; NAV stays engaged and flies it.
    const Waypoint x{"OFFPL", WaypointKind::Fix, 40.08, -99.85};
    MenuResult r = runInMenu(m, [x](MenuSystem& mm) { directToInFlight(mm, x); });
    CHECK(r.action == MenuAction::ResumeFlight);
    CHECK(r.message.rfind("DIRECT TO OFFPL, THEN ", 0) == 0);
    CHECK(r.message2.empty());
    m.close();
    CHECK(nav.plan().legs[static_cast<size_t>(nav.plan().activeLeg)].to.ident == "OFFPL");
    mf.f.run(5.0);
    CHECK(ap.latActive == LatMode::Nav);

    // NEW DESTINATION with CLEAR ROUTE: NAV stays engaged.
    openPlanScreen(m);
    newDestinationSearch(m, "KBBB");
    tap(m, &MenuInput::accept);      // CLEAR ROUTE
    r = tap(m, &MenuInput::accept);  // NOT NOW
    CHECK(r.message == "NEW DEST KBBB, ROUTE CLEARED");
    m.close();
    mf.f.run(5.0);
    CHECK(ap.latActive == LatMode::Nav);
    CHECK(mf.f.sim.navState().activeLegIndex == 1);

    // Direct-To another airport through the search screen (rule 4): its approaches are offered;
    // NOT NOW flies on direct, NAV still engaged.
    std::string err;
    REQUIRE(m.openCanned("directto:KAAA", err));
    m.update(MenuInput{});  // runs the search screen's Direct-To
    CHECK(m.top() == ScreenId::Approach);
    CHECK(nav.plan().destIdent == "KAAA");
    r = tap(m, &MenuInput::accept);  // NOT NOW
    CHECK(r.action == MenuAction::ResumeFlight);
    CHECK(r.message == "DIRECT TO KAAA, ROUTE REPLACED");
    CHECK(r.message2 == kUndoHint);
    m.close();
    mf.f.run(5.0);
    CHECK(ap.latActive == LatMode::Nav);
    CHECK(nav.plan().legs.back().to.ident == "KAAA");
}

TEST_CASE("ui: N11b setup: a new destination with a plan loaded asks KEEP / CLEAR") {
    test::FakeNavDb db;
    MenuFixture mf("n11b_setup", &db);
    MenuSystem& m = *mf.menu;
    FlightSetup& s = m.setup();
    REQUIRE(s.setAirport(db, "KAAA"));
    std::string err;
    REQUIRE(s.makeQuickPlan(db, "KOTX", "05", 5500.0f, err));
    REQUIRE(m.openCanned("plan:none", err));  // the setup FLIGHT PLAN screen over this setup
    REQUIRE(m.top() == ScreenId::Plan);
    m.push(makeRunwayScreen(RunwayMode::QuickPlanDest, "KBBB", m));
    m.update(MenuInput{});
    REQUIRE(m.top() == ScreenId::Runway);
    tap(m, &MenuInput::accept);  // runway 16
    REQUIRE(m.top() == ScreenId::Confirm);
    tap(m, &MenuInput::back);  // cancel: back to the runway list, the plan as it was
    CHECK(m.top() == ScreenId::Runway);
    CHECK(s.plan.destIdent == "KOTX");
    tap(m, &MenuInput::accept);
    tap(m, &MenuInput::up);  // KEEP ROUTE
    tap(m, &MenuInput::accept);
    CHECK(m.top() == ScreenId::Plan);
    CHECK(s.plan.destIdent == "KBBB");
    CHECK(s.plan.arrRunway == "16");
    CHECK(s.planFile.ades == "KBBB");
    CHECK(s.planKind == PlanKind::Quick);
}

TEST_CASE("ui: in-flight approach change and removal") {
    MenuFixture mf("approach_flight");
    MenuSystem& m = *mf.menu;
    mf.startFlying();
    Navigator& nav = mf.f.sim.navigator();
    REQUIRE(nav.plan().approachId == "I09");

    m.push(makeApproachScreen(ApproachMode::Flight, m));
    m.update(MenuInput{});
    REQUIRE(m.top() == ScreenId::Approach);
    tap(m, &MenuInput::down);  // I09 -> R09
    tap(m, &MenuInput::accept);
    REQUIRE(m.top() == ScreenId::Procedure);  // N8: transition, AUTO first
    MenuResult r = tap(m, &MenuInput::accept);
    CHECK(r.action == MenuAction::ResumeFlight);
    CHECK(r.message == "APPROACH R09");
    CHECK(nav.plan().approachId == "R09");
    CHECK(nav.plan().approachTransition.empty());

    // N8: the same approach again via VECTORS: no transition legs before the final segment.
    m.push(makeApproachScreen(ApproachMode::Flight, m));
    m.update(MenuInput{});
    tap(m, &MenuInput::accept);  // R09 (it opens on the current one)
    REQUIRE(m.top() == ScreenId::Procedure);
    tap(m, &MenuInput::down);  // VECTORS
    r = tap(m, &MenuInput::accept);
    CHECK(r.message == "APPROACH R09 VIA VECTORS");
    CHECK(nav.plan().approachTransition == "VECTORS");

    m.push(makeApproachScreen(ApproachMode::Flight, m));
    m.update(MenuInput{});
    tap(m, &MenuInput::up, 2);  // R09 (row 2) -> "remove approach" (row 0)
    r = tap(m, &MenuInput::accept);
    CHECK(r.message == "APPROACH REMOVED");
    CHECK(nav.plan().approachId.empty());
    CHECK(nav.plan().approachStartLeg < 0);
}

TEST_CASE("ui: settings are edited and saved when leaving the screen") {
    MenuFixture mf("settings");
    MenuSystem& m = *mf.menu;
    std::string err;
    REQUIRE(m.openCanned("settings", err));
    CHECK(m.top() == ScreenId::Settings);
    CHECK(mf.settings.hudColor == HudColor::Green);
    tap(m, &MenuInput::right);  // HUD COLOR -> white
    CHECK(mf.settings.hudColor == HudColor::White);
    tap(m, &MenuInput::down, 3);  // SHOW FPS
    tap(m, &MenuInput::accept);   // A toggles
    CHECK(mf.settings.showFps);
    tap(m, &MenuInput::down);  // MINI NAV
    tap(m, &MenuInput::accept);
    CHECK(mf.settings.hudMiniNav);
    tap(m, &MenuInput::down, 2);  // MINI NAV RANGE, then FIELD OF VIEW
    tap(m, &MenuInput::accept);
    CHECK(mf.settings.fovVerticalDeg == doctest::Approx(55.0f));
    tap(m, &MenuInput::right, 100);  // clamps at 110
    CHECK(mf.settings.fovVerticalDeg == doctest::Approx(110.0f));
    tap(m, &MenuInput::down);    // X3: GRAPHICS QUALITY
    tap(m, &MenuInput::accept);  // MED -> HIGH
    CHECK(mf.settings.graphicsQuality == GraphicsQuality::High);
    CHECK_FALSE(std::filesystem::exists(mf.env.settingsPath));  // nothing written yet

    const MenuResult r = tap(m, &MenuInput::back);
    CHECK(r.settingsChanged);
    CHECK(m.top() == ScreenId::Main);
    REQUIRE(std::filesystem::exists(mf.env.settingsPath));
    Settings reloaded;
    reloaded.load("", mf.env.settingsPath);
    CHECK(reloaded.hudColor == HudColor::White);
    CHECK(reloaded.showFps);
    CHECK(reloaded.hudMiniNav);
    CHECK(reloaded.fovVerticalDeg == doctest::Approx(110.0f));
    CHECK(reloaded.graphicsQuality == GraphicsQuality::High);

    // Leaving without a change reports nothing.
    REQUIRE(m.openCanned("settings", err));
    CHECK_FALSE(tap(m, &MenuInput::back).settingsChanged);
}

TEST_CASE("ui: an error dialog is dismissed with A") {
    MenuFixture mf("error");
    MenuSystem& m = *mf.menu;
    m.openMain();
    m.showError("COULD NOT START");
    CHECK(m.top() == ScreenId::Confirm);
    tap(m, &MenuInput::accept);
    CHECK(m.top() == ScreenId::Main);
}

TEST_CASE("ui: canned screens open and draw inside the canvas; bad specs are rejected") {
    MenuFixture mf("canned");
    MenuSystem& m = *mf.menu;
    mf.startFlying();
    std::string err;
    static const gfx::GlApi noGl{};
    for (const char* spec : {"main",
                             "setup",
                             "aircraft",
                             "airport",
                             "airport:XT",
                             "runway",
                             "runway:XTST",
                             "start",
                             "conditions",
                             "plan:XTST-pattern",
                             "plan:none",
                             "approach:XTST-pattern",
                             "settings",
                             "flightlog",
                             "pause",
                             "radiolog",
                             "flightplan",
                             "confirm",
                             "help",
                             "help:controls",
                             "help:controls:l1",
                             "help:controls:r1",
                             "help:controls:l2",
                             "help:controls:map",
                             "help:controls:menus",
                             "help:buttons",
                             "help:howto",
                             "help:howto:ils",
                             "help:about",
                             "challenges",
                             "challenges:first_landing"}) {
        INFO(spec);
        REQUIRE(m.openCanned(spec, err));
        CHECK(m.active());
        for (int width : {640, 853}) {  // 4:3 and 16:9 canvases, 480 high
            Renderer2D r(noGl, gfx::GlFlavor::Es2);
            r.begin(width, 480);
            m.draw(r);
            r.end();
            CHECK(r.batchVertexCount() > 100);
            const float vw = r.virtualWidth();
            int outside = 0;
            for (int i = 0; i < r.batchVertexCount(); ++i) {
                const Renderer2D::Vertex& v = r.batchData()[i];
                if (v.x < -2 || v.x > vw + 2 || v.y < -2 || v.y > 482) ++outside;
            }
            CHECK(outside == 0);
        }
    }
    CHECK_FALSE(m.openCanned("nonsense", err));
    CHECK(err.find("nonsense") != std::string::npos);
    CHECK_FALSE(m.openCanned("plan:NoSuchPlan", err));
    CHECK_FALSE(m.openCanned("runway:ZZZZ", err));
    MenuFixture noFlight("canned_noflight");
    CHECK_FALSE(noFlight.menu->openCanned("pause", err));
}

TEST_CASE("ui: help opens from the main menu and from a canned page") {
    MenuFixture mf("help_nav");
    MenuSystem& m = *mf.menu;
    m.openMain();
    tap(m, &MenuInput::down, 5);  // Help (cursor starts on Quick flight)
    tap(m, &MenuInput::accept);
    CHECK(m.top() == ScreenId::Help);
    tap(m, &MenuInput::accept);  // Controls
    tap(m, &MenuInput::back);    // back to the help index
    CHECK(m.top() == ScreenId::Help);
    tap(m, &MenuInput::back);
    CHECK(m.top() == ScreenId::Main);

    std::string err;
    REQUIRE(m.openCanned("help:controls:map", err));
    CHECK(m.top() == ScreenId::Help);
    tap(m, &MenuInput::back);
    CHECK(m.top() == ScreenId::Help);
    tap(m, &MenuInput::back);
    CHECK(m.top() == ScreenId::Main);
}

// ---- U1: quick flight and the debrief -------------------------------------------------------------

namespace {

// A landing on XTST 27 with a soft touchdown, scored.
LandingContact goodContact() {
    LandingContact c;
    c.sinkFpm = 180;
    c.iasKt = 66;
    c.vrefKt = 65;
    c.onRunway = true;
    c.airportIdent = "XTST";
    c.runwayIdent = "27";
    c.distFt = 1100;
    c.offsetM = -4;
    c.runwayFt = 10000;
    c.widthM = 45;
    return c;
}

LandingDebrief landed() {
    return {scoreLanding(goodContact(), false), 240.0, "c172p", ""};
}

LandingDebrief crashed() {
    LandingDebrief d = landed();
    d.landing = LandingScore{};
    d.landing.crashed = true;
    d.crashReason = "Terrain collision";
    return d;
}

void passGuard(MenuSystem& m) {
    for (int i = 0; i < debrieflayout::kGuardFrames; ++i) m.update(MenuInput{});
}

void openDebriefNow(MenuSystem& m, const LandingDebrief& d) {
    m.openDebrief(d);
    passGuard(m);
}

}  // namespace

TEST_CASE("ui: QUICK FLIGHT's place with and without a last flight (U1)") {
    MenuFixture none("quick_nolast");
    none.menu->openMain();
    MenuResult r = tap(*none.menu, &MenuInput::accept);  // the first row
    REQUIRE(r.action == MenuAction::StartFlight);
    CHECK(r.scenario.quickFlight);

    MenuFixture mf("quick_last");
    Scenario last;
    last.runwayIdent = "09";
    REQUIRE(writeLastFlight(mf.env.lastFlightPath, last));
    bool resume = false;
    mf.env.loadResume = [&](Scenario& out) {
        out = Scenario{};
        out.resume = ResumeState{};
        return resume;
    };
    MenuSystem m(mf.env);
    for (const bool withResume : {false, true}) {
        resume = withResume;
        m.openMain();
        r = tap(m, &MenuInput::accept);  // RESUME / FLY LAST FLIGHT AGAIN stays first
        REQUIRE(r.action == MenuAction::StartFlight);
        CHECK_FALSE(r.scenario.quickFlight);
        CHECK(r.scenario.resume.has_value() == withResume);
        m.openMain();
        tap(m, &MenuInput::down);  // then QUICK FLIGHT
        r = tap(m, &MenuInput::accept);
        REQUIRE(r.action == MenuAction::StartFlight);
        CHECK(r.scenario.quickFlight);
        m.openMain();
        tap(m, &MenuInput::down, 2);  // then NEW FLIGHT
        tap(m, &MenuInput::accept);
        CHECK(m.top() == ScreenId::Setup);
    }
}

TEST_CASE("ui: QUICK FLIGHT without a pack is the XTST 27 ILS, and it flies (U1)") {
    MenuFixture mf("quick_xtst");
    MenuSystem& m = *mf.menu;
    REQUIRE(m.setup().setAirport(m.nav(), "XTST"));
    m.setup().setRunway("09");
    m.setup().startType = StartType::Runway;
    const std::string before = mf.settings.toKeyValueText();

    const Scenario s = m.quickFlightScenario();
    CHECK(s.aircraftId == "c172p");
    CHECK(s.airportIdent == "XTST");
    CHECK(s.runwayIdent == "27");
    CHECK(s.approachId == "I27");
    CHECK(s.startKind == "final");
    CHECK(s.distanceNm == doctest::Approx(6));
    CHECK(s.planPath.empty());
    CHECK(s.timeUtc.empty());
    CHECK(s.quickFlight);
    CHECK(conditionsFromScenario(s).weather == WeatherChoice::Few);
    CHECK(conditionsFromScenario(s).wind == WindChoice::Light);
    CHECK(conditionsFromScenario(s).windFrom == WindFrom::Ahead);
    CHECK(s.clouds.layers.size() == 1);
    REQUIRE(s.weather.windFromTrueDeg);
    CHECK(*s.weather.windFromTrueDeg == doctest::Approx(270));
    // The player's NEW FLIGHT selections and settings are not touched.
    CHECK(m.setup().runwayIdent == "09");
    CHECK(m.setup().startType == StartType::Runway);
    CHECK(mf.settings.toKeyValueText() == before);

    REQUIRE_MESSAGE(mf.f.sim.init(s, "", mf.f.error), mf.f.error);
    CHECK(mf.f.sim.navigator().plan().approachId == "I27");
    CHECK(mf.f.sim.scenario().quickFlight);
}

TEST_CASE("ui: QUICK FLIGHT is the KPDX 28L ILS when the database has it (U1)") {
    MenuFixture mf("quick_kpdx");
    std::string dir = __FILE__;
    dir = dir.substr(0, dir.find_last_of('/'));
    dir = dir.substr(0, dir.find_last_of('/')) + "/fixtures/nav";
    CsvNavDatabase db;
    std::string error;
    REQUIRE_MESSAGE(db.load(dir, error), error);
    mf.env.nav = &db;
    mf.env.navDir = dir;
    MenuSystem m(mf.env);
    const Scenario s = m.quickFlightScenario();
    CHECK(s.airportIdent == "KPDX");
    CHECK(s.runwayIdent == "28L");
    REQUIRE_FALSE(s.approachId.empty());
    bool ils = false;
    for (const ApproachChoice& c : approachChoices(db, "KPDX", "28L", dir, m.approachProvider()))
        if (c.id == s.approachId) ils = c.kind == ApproachKind::Ils;
    CHECK(ils);
    CHECK(s.startKind == "final");
}

TEST_CASE("ui: the pause menu's rows during a quick flight turn off what is shown (U1)") {
    MenuFixture mf("quick_pause");
    MenuSystem& m = *mf.menu;
    mf.startFlying();
    mf.settings.setFlightView(true);

    m.openPause();
    tap(m, &MenuInput::down, 8);  // MINI NAV, shown ON
    tap(m, &MenuInput::accept);
    CHECK_FALSE(mf.settings.miniNavOn());
    CHECK_FALSE(mf.settings.hudMiniNav);
    Settings saved;
    saved.load("", mf.env.settingsPath);
    CHECK_FALSE(saved.hudMiniNav);
    CHECK(saved.overlayRoute == world::OverlayMode::Auto);  // the flight's route is not saved
    CHECK(mf.settings.overlayToggles().routeMode == world::OverlayMode::On);

    world::OverlayToggles expected = mf.settings.overlayToggles();
    world::overlayCycle(expected);  // one step from what is shown
    tap(m, &MenuInput::down);       // OVERLAYS
    tap(m, &MenuInput::accept);
    CHECK_FALSE(mf.settings.routeThisFlight);
    CHECK(mf.settings.overlayRoute == expected.routeMode);
    CHECK(mf.settings.overlayVpath == expected.vpathMode);
    saved.load("", mf.env.settingsPath);
    CHECK(saved.overlayRoute == expected.routeMode);

    // Back at the main menu the flight is left, and so is its view.
    mf.settings.setFlightView(true);
    m.openMain();
    CHECK_FALSE(mf.settings.routeThisFlight);
    CHECK_FALSE(mf.settings.miniNavThisFlight);
}

TEST_CASE("ui: the settings rows show and change the quick flight's view (U1)") {
    MenuFixture mf("quick_settings");
    MenuSystem& m = *mf.menu;
    mf.startFlying();
    mf.settings.setFlightView(true);
    m.openPause();
    tap(m, &MenuInput::down, 4);
    tap(m, &MenuInput::accept);
    REQUIRE(m.top() == ScreenId::Settings);
    tap(m, &MenuInput::down, 4);  // MINI NAV
    tap(m, &MenuInput::accept);
    CHECK_FALSE(mf.settings.miniNavOn());
    CHECK_FALSE(mf.settings.hudMiniNav);
}

TEST_CASE("ui: the debrief: fly it again, continue, new flight, quit to menu (U1)") {
    MenuFixture mf("debrief");
    MenuSystem& m = *mf.menu;
    mf.startFlying();

    m.openDebrief(landed());
    CHECK(m.top() == ScreenId::Debrief);
    CHECK_FALSE(m.fullScreen());
    CHECK(std::string(screenName(m.top())) == "debrief");
    // The guard frames: the pilot's brakes (B) must not close it.
    for (int i = 0; i < debrieflayout::kGuardFrames; ++i)
        CHECK(tap(m, i % 2 ? &MenuInput::back : &MenuInput::accept).action == MenuAction::None);
    CHECK(m.top() == ScreenId::Debrief);
    CHECK(tap(m, &MenuInput::accept).action == MenuAction::RestartFlight);  // no question
    CHECK(m.top() == ScreenId::Debrief);

    openDebriefNow(m, landed());
    tap(m, &MenuInput::down);
    CHECK(tap(m, &MenuInput::accept).action == MenuAction::ResumeFlight);  // CONTINUE

    openDebriefNow(m, landed());
    tap(m, &MenuInput::down, 2);
    CHECK(tap(m, &MenuInput::accept).action == MenuAction::None);
    CHECK(m.top() == ScreenId::Setup);
    tap(m, &MenuInput::back);
    CHECK(m.top() == ScreenId::Debrief);

    openDebriefNow(m, landed());
    tap(m, &MenuInput::down, 3);
    CHECK(tap(m, &MenuInput::accept).action == MenuAction::None);  // no question
    CHECK(m.top() == ScreenId::Main);
    CHECK(m.fullScreen());

    openDebriefNow(m, landed());
    CHECK(tap(m, &MenuInput::back).action == MenuAction::ResumeFlight);
    openDebriefNow(m, landed());
    CHECK(tap(m, &MenuInput::start).action == MenuAction::ResumeFlight);
}

TEST_CASE("ui: the debrief after a crash, and the pause menu's selection (U1)") {
    MenuFixture mf("debrief_crash");
    MenuSystem& m = *mf.menu;
    mf.startFlying();
    // Without a crash the pause menu starts on RESUME.
    m.openPause();
    CHECK(tap(m, &MenuInput::accept).action == MenuAction::ResumeFlight);

    AircraftState wreck = mf.f.sim.aircraft();
    wreck.crashed = true;
    m.setFlight({&mf.f.sim.navigator(), &wreck, &mf.f.sim.profile(), &mf.f.sim.scenario()});
    for (const auto button : {&MenuInput::back, &MenuInput::start}) {
        openDebriefNow(m, crashed());
        CHECK(tap(m, button).action == MenuAction::None);
        REQUIRE(m.top() == ScreenId::Pause);
        CHECK(m.depth() == 1);
        tap(m, &MenuInput::accept);  // RESTART FLIGHT is selected; its question stays
        CHECK(m.top() == ScreenId::Confirm);
        tap(m, &MenuInput::left);
        CHECK(tap(m, &MenuInput::accept).action == MenuAction::RestartFlight);
    }
    openDebriefNow(m, crashed());
    CHECK(tap(m, &MenuInput::accept).action == MenuAction::RestartFlight);  // FLY IT AGAIN
    openDebriefNow(m, crashed());
    tap(m, &MenuInput::down);  // no CONTINUE: NEW FLIGHT is the second row
    CHECK(tap(m, &MenuInput::accept).action == MenuAction::None);
    CHECK(m.top() == ScreenId::Setup);
}

TEST_CASE("ui: the debrief's words and the best score here (U1)") {
    const std::string path = tempDir("debrief_best") + "/flightlog.csv";
    const LandingDebrief d = landed();
    REQUIRE(d.landing.total > 80);

    DebriefText t = debriefText(d, path);
    CHECK(t.title ==
          std::string("LANDING  ") + d.landing.grade + " " + std::to_string(d.landing.total));
    CHECK(t.subtitle == "XTST 27   C172P");
    REQUIRE(t.rows.size() == 5);
    CHECK(t.rows[0].label == "SINK RATE");
    CHECK(t.rows[0].value == "180 FPM");
    CHECK(t.rows[0].points == std::to_string(d.landing.points[0]) + "/40");
    CHECK(t.note == landingHint(d.landing));
    CHECK(t.time == "FLIGHT TIME 0:04");
    CHECK(t.best == "FIRST SCORE HERE");
    CHECK(debriefText(d, "").best.empty());

    auto log = [&](int score, const char* runway, const char* aircraft) {
        FlightLogEntry e;
        e.startUtc = "2026-12-23T10:00:00Z";
        e.aircraftId = aircraft;
        e.arrAirport = "XTST";
        e.arrRunway = runway;
        e.outcome = "LANDED";
        e.score = score;
        e.grade = landingGrade(score);
        e.tdDistFt = 900.0f;
        REQUIRE(appendFlightLog(path, e));
    };
    log(99, "09", "c172p");  // another runway and another aircraft don't count
    log(99, "27", "pa28");
    CHECK(debriefText(d, path).best == "FIRST SCORE HERE");
    log(74, "27", "c172p");
    CHECK(debriefText(d, path).best == "NEW BEST, WAS C 74");
    CHECK(debriefText(crashed(), path).best.empty());  // a crash without a runway
    log(95, "27", "c172p");
    CHECK(debriefText(d, path).best == "BEST HERE A 95");

    // A crash on the runway: the reason, the values without points, and the best so far.
    LandingDebrief wreck = crashed();
    wreck.landing.measured = true;
    wreck.landing.contact = goodContact();
    t = debriefText(wreck, path);
    CHECK(t.title == "CRASHED");
    CHECK(t.note == "TERRAIN COLLISION");
    REQUIRE(t.rows.size() == 5);
    for (const DebriefRow& row : t.rows) {
        CHECK(row.points.empty());
        CHECK_FALSE(row.worst);
    }
    CHECK(t.best == "BEST HERE A 95");
    CHECK(debriefText(crashed(), path).rows.empty());

    LandingDebrief off = landed();
    off.landing.contact.onRunway = false;
    off.landing = scoreLanding(off.landing.contact, false);
    CHECK(debriefText(off, path).best.empty());
    CHECK(debriefText(off, path).subtitle == "C172P");
}

TEST_CASE("ui: the debrief of a midair over a runway has no landing in it (A3)") {
    const SyntheticNavDb nav;
    const Runway* r = findRunway(nav.airport(), "27");
    AircraftState s;
    s.valid = true;
    s.latDeg = r->thrLatDeg;
    s.lonDeg = r->thrLonDeg;
    s.altAglFt = 3000;
    s.iasKt = s.gsKt = 100;
    s.headingTrueRad = s.trackTrueRad = static_cast<float>(degToRad(r->headingTrueDeg));
    LandingScorer scorer;
    scorer.begin(AircraftProfile{}, s);
    s.crashed = true;
    scorer.update(s, 0.0, nav);
    REQUIRE(scorer.last());

    const DebriefText t = debriefText({*scorer.last(), 240.0, "c172p", "midair collision"}, "");
    CHECK(t.title == "CRASHED");
    CHECK(t.subtitle == "C172P");
    CHECK(t.rows.empty());
    CHECK(t.note == "MIDAIR COLLISION");
    CHECK(t.noteWarn);
    CHECK(t.time == "FLIGHT TIME 0:04");
    CHECK(t.best.empty());
}

TEST_CASE("ui: the debrief's longest texts fit its panel (U1)") {
    using namespace debrieflayout;
    LandingContact c = goodContact();
    c.airportIdent = "KPDX";
    c.runwayIdent = "28L";
    c.sinkFpm = 99999;
    c.iasKt = c.vrefKt = 999;
    c.offsetM = 9999;
    c.bankDeg = c.crabDeg = 180;
    LandingDebrief d{scoreLanding(c, true), 359999.0, "a-very-long-aircraft-id-0123456789", ""};
    std::vector<LandingDebrief> all{d};
    d.landing = scoreLanding(c, false);
    for (const float distFt : {-99999.0f, 99999.0f}) {
        d.landing.contact.distFt = distFt;
        all.push_back(d);
    }
    d.landing.contact.onRunway = false;
    all.push_back(d);
    d.landing.contact.onRunway = true;
    d.landing.crashed = true;
    d.crashReason = std::string(47, 'W');  // AircraftState::crashReason
    all.push_back(d);

    const float inner = kPanelW - 2 * kMarginX;
    for (const LandingDebrief& each : all) {
        const DebriefText t = debriefText(each, "");
        INFO(t.title);
        CHECK(StrokeFont::measure(t.title.c_str(), TextSize::L) <= inner);
        CHECK(StrokeFont::measure(t.subtitle.c_str(), TextSize::S) <= inner);
        CHECK(StrokeFont::measure(t.note.c_str(), TextSize::M) <= inner);
        CHECK(StrokeFont::measure(t.time.c_str(), TextSize::M) +
                  StrokeFont::measure("NEW BEST, WAS A 100", TextSize::M) <
              inner);
        for (const DebriefRow& row : t.rows) {
            INFO(row.label << ": " << row.value);
            CHECK(kMarginX + StrokeFont::measure(row.label.c_str(), TextSize::M) < kValueX);
            CHECK(kValueX + StrokeFont::measure(row.value.c_str(), TextSize::M) <
                  kPanelW - kMarginX - StrokeFont::measure(row.points.c_str(), TextSize::M));
        }
    }

    // ... and everything it draws stays on the canvas.
    MenuFixture mf("debrief_draw");
    MenuSystem& m = *mf.menu;
    mf.startFlying();
    static const gfx::GlApi noGl{};
    for (const LandingDebrief& each : all) {
        m.openDebrief(each);
        for (int width : {640, 853}) {
            Renderer2D r(noGl, gfx::GlFlavor::Es2);
            r.begin(width, 480);
            m.draw(r);
            r.end();
            CHECK(r.batchVertexCount() > 100);
            int outside = 0;
            for (int i = 0; i < r.batchVertexCount(); ++i) {
                const Renderer2D::Vertex& v = r.batchData()[i];
                if (v.x < -2 || v.x > r.virtualWidth() + 2 || v.y < -2 || v.y > 482) ++outside;
            }
            CHECK(outside == 0);
        }
    }
}

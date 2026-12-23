// U5: resume where you left off. Saving, reading back and flying on; the save rules; broken files.

#include <doctest/doctest.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>

#include "SimFixture.h"
#include "app/FlightLog.h"
#include "app/FlightSession.h"
#include "app/ResumeState.h"
#include "app/Settings.h"
#include "core/Ini.h"
#include "nav/FlightPlan.h"
#include "nav/NavDb.h"
#include "nav/PlanEdit.h"

using namespace fsim;
using namespace fsim::test;

namespace {

struct TempDir {
    std::string path;
    explicit TempDir(const std::string& name) : path("resume_test/" + name) {
        std::filesystem::remove_all(path);
        std::filesystem::create_directories(path);
    }
    ~TempDir() { std::filesystem::remove_all(path); }
    std::string file(const char* name) const { return path + "/" + name; }
};

std::string testsDir() {
    std::string f = __FILE__;  // .../tests/app/resumeStateTest.cpp
    f = f.substr(0, f.find_last_of('/'));
    return f.substr(0, f.find_last_of('/'));
}

// KPDX and KOTH with their FAA procedures (tests/fixtures/nav), over sea level.
struct RealNavFixture {
    Paths paths = Paths::resolve({"", testsDir() + "/fixtures", ""});
    CsvNavDatabase nav;
    FlatTerrain terrain{0.0f};
    Simulation sim{paths, nav, terrain};
    std::string error;
    RealNavFixture() { REQUIRE_MESSAGE(nav.load(paths.data("nav"), error), error); }
    void run(double simTimeS) {
        const long steps = static_cast<long>(simTimeS * kSimHz + 0.5);
        for (long i = 0; i < steps; ++i) sim.stepOnce();
    }
};

std::string readText(const std::string& path) {
    std::string text;
    REQUIRE(readTextFile(path, text));
    return text;
}
void writeText(const std::string& path, const std::string& text) {
    std::ofstream(path, std::ios::binary) << text;
}
void replaceOnce(std::string& text, const std::string& from, const std::string& to) {
    const size_t at = text.find(from);
    REQUIRE_MESSAGE(at != std::string::npos, from);
    text.replace(at, from.size(), to);
}

double courseDiffDeg(double a, double b) {
    return std::fabs(wrap180(a - b));
}

// Saves `a`, starts `b` from the file and compares what the player had.
template <typename Fixture> void saveAndResume(Fixture& a, Fixture& b, const TempDir& dir) {
    ResumeFile file(dir.file("resume.ini"), dir.file("resume_plan.fms"));
    REQUIRE(file.save(a.sim, "ROW"));
    Scenario sc;
    std::string error;
    const bool loaded = loadResume(
        file.path(), b.nav, b.paths.asset("assets/aircraft"), [](double, double) { return true; },
        sc, error);
    INFO(error);
    REQUIRE(loaded);
    const bool started = b.sim.init(sc, "", error);
    INFO(error);
    REQUIRE(started);
    REQUIRE(b.sim.resumedFrom());
    CHECK(b.sim.resumePlan() == ResumePlan::Restored);
    CHECK(b.sim.resumedFrom()->logRow == "ROW");

    const AircraftState &s = a.sim.aircraft(), &t = b.sim.aircraft();
    CHECK(mToNm(greatCircleDistM(s.latDeg, s.lonDeg, t.latDeg, t.lonDeg)) < 0.001);
    CHECK(courseDiffDeg(radToDeg(s.headingTrueRad), radToDeg(t.headingTrueRad)) < 1.0);
    CHECK(t.fuelTotalLbs == doctest::Approx(s.fuelTotalLbs).epsilon(0.001));
    CHECK(b.sim.pilot().flapDetent == a.sim.pilot().flapDetent);
    CHECK(b.sim.pilot().gearDown == a.sim.pilot().gearDown);

    const FlightPlan &p = a.sim.navigator().plan(), &q = b.sim.navigator().plan();
    REQUIRE(q.legs.size() == p.legs.size());
    CHECK(q.activeLeg == p.activeLeg);
    CHECK(q.approachStartLeg == p.approachStartLeg);
    CHECK(q.approachId == p.approachId);
    CHECK(q.approachTransition == p.approachTransition);
    CHECK(q.originIdent == p.originIdent);
    CHECK(q.destIdent == p.destIdent);
    for (size_t i = 0; i < p.legs.size(); ++i) {
        CHECK(q.legs[i].to.ident == p.legs[i].to.ident);
        CHECK(q.legs[i].type == p.legs[i].type);
        CHECK(q.legs[i].missedApproach == p.legs[i].missedApproach);
    }
    CHECK(b.sim.navigator().sourceSelect() == a.sim.navigator().sourceSelect());
    CHECK(b.sim.navState().source == a.sim.navState().source);

    const AutopilotState &m = a.sim.autopilotState(), &n = b.sim.autopilotState();
    CHECK(n.apEngaged == m.apEngaged);
    CHECK(n.fdOn == m.fdOn);
    CHECK(n.atEngaged == m.atEngaged);
    CHECK(n.latActive == m.latActive);
    CHECK(n.latArmed == m.latArmed);
    CHECK(n.vertActive == m.vertActive);
    CHECK(n.vertArmed == m.vertArmed);
    CHECK(n.hdgBugMagDeg == doctest::Approx(m.hdgBugMagDeg));
    CHECK(n.altBugFt == doctest::Approx(m.altBugFt));
    CHECK(n.vsBugFpm == doctest::Approx(m.vsBugFpm));
    CHECK(n.spdBugKt == doctest::Approx(m.spdBugKt));
}

// 30 s later both flights are in the same place.
void flyOnAndCompare(SimFixture& a, SimFixture& b, double maxXtkNm) {
    a.run(30);
    b.run(30);
    const AircraftState &s = a.sim.aircraft(), &t = b.sim.aircraft();
    const double heightFt = t.altMslFt - s.altMslFt, speedKt = t.iasKt - s.iasKt,
                 xtkNm = b.sim.navState().crossTrackNm - a.sim.navState().crossTrackNm;
    MESSAGE("after 30 s: height ", heightFt, " ft, speed ", speedKt, " kt, cross-track ", xtkNm,
            " NM");
    CHECK_FALSE(t.crashed);
    CHECK(std::fabs(heightFt) < 100);
    CHECK(std::fabs(speedKt) < 5);
    CHECK(std::fabs(xtkNm) < maxXtkNm);
    CHECK(b.sim.navigator().plan().activeLeg == a.sim.navigator().plan().activeLeg);
}

// Returns the bank the flight was saved in.
double roundTrip(const std::string& name, const std::string& ini, double seconds,
                 double maxXtkNm = 0.1) {
    CAPTURE(name);
    const TempDir dir(name);
    const auto a = std::make_unique<SimFixture>(), b = std::make_unique<SimFixture>();
    REQUIRE_MESSAGE(a->initText(ini), a->error);
    a->run(seconds);
    const double bankDeg = std::fabs(radToDeg(a->sim.aircraft().rollRad));
    saveAndResume(*a, *b, dir);
    flyOnAndCompare(*a, *b, maxXtkNm);
    return bankDeg;
}

std::string lnavIni(const std::string& aircraft, int altFt, const std::string& ap) {
    return "[scenario]\naircraft = " + aircraft +
           "\nairport = XTST\nrunway = 27\nstart = cruise\naltitude_ft = " + std::to_string(altFt) +
           "\nplan = assets/plans/XTST-lnav.fms\n[wind]\nfrom_true_deg = 0\nspeed_kt = 10\n"
           "[autopilot]\n" +
           ap;
}
std::string ilsIni(const std::string& aircraft, const std::string& ap) {
    return "[scenario]\naircraft = " + aircraft +
           "\nairport = XTST\nrunway = 27\nstart = final\ndistance_nm = 10\napproach = I27\n"
           "[wind]\nfrom_true_deg = 360\nspeed_kt = 10\n[autopilot]\n" +
           ap;
}

}  // namespace

// ---- round trips ------------------------------------------------------------------------------

TEST_CASE("sim: resume in cruise with the AP in NAV and ALT") {
    const std::string jet = "engage = ap at nav alt\nalt_bug_ft = 6000\nspd_bug_kt = 250\n";
    CHECK(roundTrip("c172p_nav", lnavIni("c172p", 4500, "engage = ap nav alt\nalt_bug_ft = 4500\n"),
                    90) < 2);
    CHECK(roundTrip("737_nav", lnavIni("737", 6000, jet), 35) < 2);
    CHECK(roundTrip("A320_nav", lnavIni("A320", 6000, jet), 35) < 2);
    // In a fly-by turn the flight comes back wings level and has to roll in again: 3 s, ~0.13 NM.
    CHECK(roundTrip("737_turn", lnavIni("737", 6000, jet), 60, 0.2) > 8);
}

TEST_CASE("sim: resume hand flying") {
    const std::string c = "[scenario]\nairport = XTST\nrunway = 27\nstart = cruise\n";
    roundTrip("c172p_hand", c + "aircraft = c172p\naltitude_ft = 4500\n", 60);
    roundTrip("737_hand", c + "aircraft = 737\naltitude_ft = 10000\n", 60);  // three fuel tanks
    roundTrip("A320_hand", c + "aircraft = A320\naltitude_ft = 10000\n", 60);
}

TEST_CASE("sim: resume on an ILS with the approach captured") {
    roundTrip("c172p_ils", ilsIni("c172p", "engage = ap apr\n"), 90);
    roundTrip("737_ils", ilsIni("737", "engage = ap at apr\nspd_bug_kt = 145\n"), 60);
    roundTrip("A320_ils", ilsIni("A320", "engage = ap at apr\nspd_bug_kt = 173\n"), 60);
}

TEST_CASE("sim: resume in a climb or descent the throttle does not balance") {
    // JSBSim has no trim for these at a steady speed; a failed trim used to end in NaN.
    struct Case {
        const char* aircraft;
        float throttle, elevator;
    };
    for (const Case& c : {Case{"c172p", 1.0f, 0.0f}, Case{"c172p", 0.0f, 0.0f},
                          Case{"737", 1.0f, 0.1f}, Case{"737", 0.0f, -0.05f}}) {
        CAPTURE(c.aircraft);
        CAPTURE(c.throttle);
        const TempDir dir("unbalanced");
        const auto a = std::make_unique<SimFixture>(), b = std::make_unique<SimFixture>();
        REQUIRE(a->initText("[scenario]\nairport = XTST\nrunway = 27\nstart = cruise\n"
                            "altitude_ft = 9000\naircraft = " +
                            std::string(c.aircraft) + "\n"));
        for (float& t : a->sim.pilot().throttleNorm) t = c.throttle;
        a->sim.pilot().elevatorNorm = c.elevator;
        a->run(8);
        a->sim.pilot().elevatorNorm = 0;
        saveAndResume(*a, *b, dir);
        CHECK(b->sim.aircraft().vsFpm == doctest::Approx(a->sim.aircraft().vsFpm).epsilon(0.02));
        a->run(30);
        b->run(30);
        CHECK(std::fabs(b->sim.aircraft().altMslFt - a->sim.aircraft().altMslFt) < 200);
        CHECK(std::fabs(b->sim.aircraft().iasKt - a->sim.aircraft().iasKt) < 5);
    }
}

TEST_CASE("sim: resume parked on the ground") {
    const TempDir dir("ground");
    SimFixture a, b;
    REQUIRE(a.initText("[scenario]\naircraft = c172p\nairport = XTST\nrunway = 09\n"));
    a.run(5);
    CHECK(resumeStablePoint(a.sim.aircraft(), false));
    saveAndResume(a, b, dir);
    CHECK(b.sim.aircraft().wowAll);
    CHECK(b.sim.aircraft().gsKt < kResumeStoppedKt);
    b.run(5);
    CHECK_FALSE(b.sim.aircraft().crashed);
}

// ---- the flight plan ------------------------------------------------------------------------------

TEST_CASE("sim: resume brings back the plan, the approach and the active leg after edits") {
    const TempDir dir("plan");
    RealNavFixture a;
    Scenario sc;
    REQUIRE(parseScenario("[scenario]\naircraft = c172p\nairport = KPDX\nrunway = 10R\n"
                          "start = cruise\naltitude_ft = 7500\nplan = assets/plans/KPDX-KOTH.fms\n"
                          "approach = I05-Z\n[autopilot]\nengage = ap nav alt\nalt_bug_ft = 7500\n",
                          sc, a.error));
    REQUIRE_MESSAGE(a.sim.init(sc, "", a.error), a.error);
    a.run(20);
    AltConstraint above;  // an .fms file has no "at or above"
    above.kind = AltConstraintKind::AtOrAbove;
    above.altFt = 7000;
    REQUIRE(setAltConstraint(a.sim.navigator().editPlan(), 2, above));
    auto check = [&](const char* what) {
        CAPTURE(what);
        RealNavFixture b;
        saveAndResume(a, b, dir);
        const FlightPlan &p = a.sim.navigator().plan(), &q = b.sim.navigator().plan();
        for (size_t i = 0; i < p.legs.size(); ++i) {
            const Leg &l = p.legs[i], &m = q.legs[i];
            CAPTURE(i);
            CAPTURE(l.to.ident);
            CHECK(greatCircleDistM(l.to.latDeg, l.to.lonDeg, m.to.latDeg, m.to.lonDeg) < 5);
            CHECK(m.to.kind == l.to.kind);
            CHECK(m.courseTrueDeg == doctest::Approx(l.courseTrueDeg));
            CHECK(static_cast<int>(m.alt.kind) == static_cast<int>(l.alt.kind));
            CHECK(m.alt.altFt == l.alt.altFt);
            CHECK(m.alt.alt2Ft == l.alt.alt2Ft);
            CHECK(m.speedLimitKt == l.speedLimitKt);
            CHECK(m.flyOver == l.flyOver);
            CHECK(m.arcRadiusNm == l.arcRadiusNm);
            CHECK(static_cast<int>(m.source) == static_cast<int>(l.source));
        }
        a.run(5);
        b.run(5);
        CHECK(b.sim.navState().distToWptNm ==
              doctest::Approx(a.sim.navState().distToWptNm).epsilon(0.01));
        CHECK(std::fabs(b.sim.navState().crossTrackNm - a.sim.navState().crossTrackNm) < 0.02);
        CHECK(b.sim.navState().distToDestNm ==
              doctest::Approx(a.sim.navState().distToDestNm).epsilon(0.001));
    };
    auto edit = [&](const PlanEditResult& r) {
        REQUIRE_MESSAGE(a.sim.navigator().applyEdit(r, a.sim.aircraft().simTimeS), r.message);
        a.run(5);
    };
    auto context = [&]() { return planEditContext(a.sim.aircraft()); };
    const auto plan = [&]() -> const FlightPlan& { return a.sim.navigator().plan(); };
    check("as filed");
    REQUIRE(plan().approachStartLeg > 2);

    edit(directToLegIndex(plan(), 2, context()));  // the present position is a leg of its own
    check("direct to an enroute fix");
    edit(deleteWaypoint(plan(), 2, context()));
    check("a fix deleted");
    edit(directToLegIndex(plan(), plan().approachStartLeg + 1, context()));
    check("direct to a fix inside the approach");
    edit(activateLeg(plan(), static_cast<int>(plan().legs.size()) - 1, context()));
    check("the missed approach");
    a.sim.navigator().setSourceSelect(NavSourceSelect::Loc);
    a.run(1);
    check("LOC selected by hand");
}

TEST_CASE("sim: resume after a Direct-To any leg of an approach flies the same line") {
    const TempDir dir("direct_to");
    // The FAA procedure: courses, a missed approach with a course to a fix and a hold there.
    const auto start = [](RealNavFixture& f) {
        Scenario sc;
        REQUIRE(
            parseScenario("[scenario]\naircraft = c172p\nairport = KPDX\nrunway = 10R\n"
                          "start = cruise\naltitude_ft = 7500\nplan = assets/plans/KPDX-KOTH.fms\n"
                          "approach = I05-Z\n[autopilot]\nengage = ap nav alt\nalt_bug_ft = 7500\n",
                          sc, f.error));
        REQUIRE_MESSAGE(f.sim.init(sc, "", f.error), f.error);
        f.run(5);
    };
    const auto compare = [&](RealNavFixture& a) {
        RealNavFixture b;
        a.run(5);
        saveAndResume(a, b, dir);
        for (int i = 0; i < 2; ++i) {
            const NavState &m = a.sim.navState(), &n = b.sim.navState();
            CHECK(b.sim.navigator().plan().activeLeg == a.sim.navigator().plan().activeLeg);
            CHECK(std::fabs(n.crossTrackNm - m.crossTrackNm) < 0.02);
            CHECK(courseDiffDeg(static_cast<double>(n.desiredTrackTrueDeg),
                                static_cast<double>(m.desiredTrackTrueDeg)) < 0.5);
            CHECK(n.distToWptNm == doctest::Approx(m.distToWptNm).epsilon(0.01));
            a.run(5);
            b.run(5);
        }
    };
    RealNavFixture first;
    start(first);
    const FlightPlan filed = first.sim.navigator().plan();
    const int n = static_cast<int>(filed.legs.size());
    int courses = 0, holds = 0;
    for (int i = filed.approachStartLeg; i < n; ++i) {
        const Leg& leg = filed.legs[static_cast<size_t>(i)];
        if (leg.type == LegType::CA || leg.type == LegType::VA) continue;  // no fix to go to
        CAPTURE(i);
        CAPTURE(leg.to.ident);
        courses += leg.type == LegType::CF;
        holds += leg.type == LegType::HM;
        RealNavFixture a;
        start(a);
        Navigator& navigator = a.sim.navigator();
        const PlanEditResult r =
            directToLegIndex(navigator.plan(), i, planEditContext(a.sim.aircraft()));
        REQUIRE_MESSAGE(navigator.applyEdit(r, a.sim.aircraft().simTimeS), r.message);
        compare(a);
    }
    CHECK(courses > 0);
    CHECK(holds > 0);

    // To a fix the plan has left behind, joining the approach after it.
    const PlanEditContext context = planEditContext(first.sim.aircraft());
    const auto comesAgain = [&](int i) {
        for (int j = i + 1; j < n; ++j)
            if (filed.legs[static_cast<size_t>(j)].to.ident ==
                filed.legs[static_cast<size_t>(i)].to.ident)
                return true;
        return false;
    };
    int at = filed.approachStartLeg;
    while (at < n - 2 && comesAgain(at)) ++at;
    Navigator& navigator = first.sim.navigator();
    REQUIRE(navigator.applyEdit(directToLegIndex(navigator.plan(), at + 1, context), 0));
    REQUIRE(navigator.applyEdit(
        directTo(navigator.plan(), filed.legs[static_cast<size_t>(at)].to, context), 0));
    REQUIRE(navigator.plan().approachStartLeg == 2);
    compare(first);
}

TEST_CASE("sim: resume keeps a course or a hold that an edit made a straight leg") {
    const TempDir dir("straight");
    RealNavFixture a;
    Scenario sc;
    REQUIRE(parseScenario("[scenario]\naircraft = c172p\nairport = KPDX\nrunway = 10R\n"
                          "start = cruise\naltitude_ft = 7500\nplan = assets/plans/KPDX-KOTH.fms\n"
                          "approach = I05-Z\n",
                          sc, a.error));
    REQUIRE_MESSAGE(a.sim.init(sc, "", a.error), a.error);
    // Any leg with a fix: a straight type is taken from the file, whatever the procedure says.
    FlightPlan& plan = a.sim.navigator().editPlan();
    for (const LegType was : {LegType::CF, LegType::HM})
        for (Leg& l : plan.legs)
            if (l.type == was) l.type = LegType::TF;
    RealNavFixture b;
    saveAndResume(a, b, dir);  // compares the types
}

TEST_CASE("sim: resume without its plan flies the present heading") {
    const TempDir dir("lost_plan");
    SimFixture a, b;
    REQUIRE(a.initText(lnavIni("c172p", 4500, "engage = ap nav alt\nalt_bug_ft = 4500\n")));
    a.run(20);
    ResumeFile file(dir.file("resume.ini"), dir.file("resume_plan.fms"));
    REQUIRE(file.save(a.sim, "ROW"));
    Scenario sc;
    std::string error;
    SUBCASE("the plan file is gone") {
        std::remove(dir.file("resume_plan.fms").c_str());
    }
    SUBCASE("the plan file is damaged") {
        writeText(dir.file("resume_plan.fms"), "I\n1100 Ver");
    }
    SUBCASE("the active fix is somewhere else") {
        std::string ini = readText(file.path());
        const size_t at = ini.find("leg_lat_deg = ");
        ini.replace(at, ini.find('\n', at) - at, "leg_lat_deg = 45.5");
        writeText(file.path(), ini);
    }
    REQUIRE(loadScenario(file.path(), sc, error));
    REQUIRE_MESSAGE(b.sim.init(sc, "", error), error);
    CHECK(b.sim.resumePlan() == ResumePlan::LegLost);
    CHECK(b.sim.autopilotState().apEngaged);
    CHECK(b.sim.autopilotState().latActive == LatMode::Hdg);
    CHECK(b.sim.autopilotState().vertActive == VertMode::Alt);
    b.run(20);
    CHECK(courseDiffDeg(radToDeg(b.sim.aircraft().headingTrueRad),
                        radToDeg(a.sim.aircraft().headingTrueRad)) < 2);
    CHECK(std::fabs(b.sim.aircraft().altMslFt - 4500) < 50);
}

TEST_CASE("sim: resume with other legs in the plan finds the active fix again") {
    const TempDir dir("changed_plan");
    SimFixture a, b;
    REQUIRE(a.initText(lnavIni("c172p", 4500, "engage = ap nav alt\nalt_bug_ft = 4500\n")));
    a.run(20);
    ResumeFile file(dir.file("resume.ini"), dir.file("resume_plan.fms"));
    REQUIRE(file.save(a.sim, "ROW"));
    std::string ini = readText(file.path());
    replaceOnce(ini, "TF:RW09", "TF:GONE TF:RW09");  // as if the data had lost a fix
    writeText(file.path(), ini);
    Scenario sc;
    std::string error;
    REQUIRE(loadScenario(file.path(), sc, error));
    REQUIRE_MESSAGE(b.sim.init(sc, "", error), error);
    CHECK(b.sim.resumePlan() == ResumePlan::Changed);
    CHECK(b.sim.navigator().plan().activeLeg == a.sim.navigator().plan().activeLeg);
    CHECK(b.sim.autopilotState().latActive == LatMode::Nav);
}

// ---- the file ----------------------------------------------------------------------------------------

namespace {
// A saved C172 flight in `dir`; returns its text.
std::string savedFlight(const TempDir& dir) {
    SimFixture f;
    REQUIRE(f.initText(lnavIni("c172p", 4500, "engage = ap nav alt\nalt_bug_ft = 4500\n")));
    f.run(2);
    ResumeFile file(dir.file("resume.ini"), dir.file("resume_plan.fms"));
    REQUIRE(file.save(f.sim, "ROW"));
    return readText(file.path());
}
bool loads(const TempDir& dir, const std::string& text, std::string& error, bool covered = true) {
    const SyntheticNavDb nav;
    const Paths paths = Paths::resolve({});
    writeText(dir.file("resume.ini"), text);
    Scenario sc;
    return loadResume(
        dir.file("resume.ini"), nav, paths.asset("assets/aircraft"),
        [&](double, double) { return covered; }, sc, error);
}
}  // namespace

TEST_CASE("sim: resume file reads back what was written") {
    const TempDir dir("text");
    const std::string text = savedFlight(dir);
    Ini ini;
    ini.loadText(text);
    ResumeState r;
    std::string error;
    REQUIRE_MESSAGE(parseResume(ini, r, error), error);
    CHECK(text.substr(text.find("\n[resume]")) == resumeToIni(r));
    // It is a scenario file: without its [resume] section it starts the original flight.
    Scenario sc;
    REQUIRE(parseScenario(text, sc, error));
    CHECK(sc.startKind == "cruise");
    CHECK(sc.altitudeFt == 4500);
    CHECK(sc.planPath == "assets/plans/XTST-lnav.fms");
}

TEST_CASE("app: resume keeps every kind of leg and altitude limit") {
    ResumeState r;
    r.planPath = "p.fms";
    r.logRow = "ROW";
    r.iasKt = 100;
    r.fuelTanksLbs = {99.5f, 100};
    r.skyUtc = {2026, 6, 21, 18, 0, 0};
    r.guidance.activeLeg = 1;
    using K = AltConstraintKind;
    r.legs = {{LegType::IF, "PPOS", false, {}},
              {LegType::TF, "+40.000_-100.150", false, {K::At, 4500, 0}},
              {LegType::CF, "CVO", false, {K::AtOrAbove, 7000, 0}},
              {LegType::RF, "D251M", false, {K::AtOrBelow, 9000.5f, 0}},
              {LegType::CA, "", true, {K::Between, 3000, 5000}},
              {LegType::HM, "KOTH", true, {}}};
    const std::string text = resumeToIni(r);
    CHECK(text.find("legs = IF:PPOS TF:+40.000_-100.150@=4500 CF:CVO@+7000 RF:D251M@-9000.5 "
                    "M/CA:@3000:5000 M/HM:KOTH\n") != std::string::npos);
    Ini ini;
    ini.loadText(text);
    ResumeState back;
    std::string error;
    REQUIRE_MESSAGE(parseResume(ini, back, error), error);
    CHECK(resumeToIni(back) == text);
}

TEST_CASE("sim: resume refuses a broken file") {
    const TempDir dir("broken");
    const std::string good = savedFlight(dir);
    std::string error;
    REQUIRE_MESSAGE(loads(dir, good, error), error);
    std::string text = good;
    SUBCASE("not an INI file") {
        CHECK_FALSE(loads(dir, std::string("\x7f\x00\xff[[[", 6), error));
    }
    SUBCASE("empty") {
        CHECK_FALSE(loads(dir, "", error));
    }
    SUBCASE("a value that is no number") {
        replaceOnce(text, "ias_kt = ", "ias_kt = x");
        CHECK_FALSE(loads(dir, text, error));
        CHECK(error.find("ias_kt") != std::string::npos);
    }
    SUBCASE("not a number") {
        const size_t at = text.find("alt_msl_ft = ");
        text.replace(at, text.find('\n', at) - at, "alt_msl_ft = nan");
        CHECK_FALSE(loads(dir, text, error));
    }
    SUBCASE("an unknown mode") {
        replaceOnce(text, "lateral = nav", "lateral = warp");
        CHECK_FALSE(loads(dir, text, error));
    }
    SUBCASE("a leg that is not in the plan") {
        replaceOnce(text, "leg_index = ", "leg_index = 9");
        CHECK_FALSE(loads(dir, text, error));
    }
    CHECK_FALSE(error.empty());
}

TEST_CASE("sim: resume refuses a file that was cut off, wherever") {
    const TempDir dir("cut");
    const std::string good = savedFlight(dir);
    std::string error;
    for (size_t n = 0; n + 1 < good.size(); n += 7) {
        CAPTURE(n);
        CHECK_FALSE(loads(dir, good.substr(0, n), error));
    }
}

TEST_CASE("sim: resume ignores another version") {
    const TempDir dir("version");
    std::string text = savedFlight(dir), error;
    replaceOnce(text, "version = 1", "version = 2");
    CHECK_FALSE(loads(dir, text, error));
    CHECK(error.find("version 2") != std::string::npos);
    replaceOnce(text, "version = 2\n", "");
    CHECK_FALSE(loads(dir, text, error));
}

TEST_CASE("sim: resume refuses what this installation cannot fly") {
    const TempDir dir("install");
    const std::string good = savedFlight(dir);
    std::string text = good, error;
    SUBCASE("the airport is not in the pack") {
        replaceOnce(text, "airport = XTST", "airport = KZZZ");
        CHECK_FALSE(loads(dir, text, error));
        CHECK(error.find("KZZZ") != std::string::npos);
    }
    SUBCASE("unknown aircraft") {
        replaceOnce(text, "aircraft = c172p", "aircraft = zeppelin");
        CHECK_FALSE(loads(dir, text, error));
        CHECK(error.find("zeppelin") != std::string::npos);
    }
    SUBCASE("the position is outside the terrain") {
        CHECK_FALSE(loads(dir, text, error, false));
        CHECK(error.find("terrain") != std::string::npos);
    }
    SUBCASE("no file: nothing to report") {
        Scenario sc;
        const SyntheticNavDb nav;
        CHECK_FALSE(loadResume(dir.file("none.ini"), nav, "", nullptr, sc, error));
        CHECK(error.empty());
    }
}

TEST_CASE("sim: a resume below the terrain is refused, the flight itself starts") {
    const TempDir dir("below");
    std::string text = savedFlight(dir), error;
    const size_t at = text.find("alt_msl_ft = ");
    text.replace(at, text.find('\n', at) - at, "alt_msl_ft = 1500");  // XTST is at 2000 ft
    Scenario sc;
    REQUIRE(parseScenario(text, sc, error));
    SimFixture f;
    CHECK_FALSE(f.sim.init(sc, "", error));
    CHECK(error.find("below the terrain") != std::string::npos);
    sc.resume.reset();
    CHECK(f.sim.init(sc, "", error));
}

TEST_CASE("sim: a new plan does not touch the last good save until the new one is complete") {
    const TempDir dir("two_plans");
    SimFixture a;
    REQUIRE(a.initText(lnavIni("c172p", 4500, "engage = ap nav alt\nalt_bug_ft = 4500\n")));
    a.run(5);
    const std::string ini = dir.file("resume.ini");
    const std::string one = dir.file("resume_plan.fms"), two = dir.file("resume_plan2.fms");
    const auto edit = [&]() {
        Navigator& nav = a.sim.navigator();
        REQUIRE(nav.applyEdit(directToLegIndex(nav.plan(), 2, planEditContext(a.sim.aircraft())),
                              a.sim.aircraft().simTimeS));
        a.run(5);
    };
    const auto resumes = [&]() {
        Scenario sc;
        std::string error;
        SimFixture b;
        REQUIRE_MESSAGE(loadScenario(ini, sc, error), error);
        REQUIRE_MESSAGE(b.sim.init(sc, "", error), error);
        return b.sim.resumePlan() == ResumePlan::Restored;
    };
    std::string oldIni, oldPlan;
    {
        ResumeFile file(ini, one);
        REQUIRE(file.save(a.sim, "ROW"));
        CHECK(fileExists(one));
        CHECK_FALSE(fileExists(two));
        CHECK(resumes());
        const std::string used = fileExists(one) ? one : two;
        oldIni = readText(ini);
        oldPlan = readText(used);
        edit();
        REQUIRE(file.save(a.sim, "ROW"));
        CHECK(fileExists(one) != fileExists(two));
        CHECK_FALSE(fileExists(used));  // the new plan went to the other name
        CHECK(resumes());
        // The power goes after the new plan and before the new state.
        writeText(used, oldPlan);
        writeText(ini, oldIni);
        CHECK(resumes());
    }
    // The next session does not write over the plan its resume.ini names either.
    ResumeFile file(ini, one);
    const std::string used = oldIni.find("resume_plan2.fms") != std::string::npos ? two : one;
    edit();
    REQUIRE(file.save(a.sim, "ROW"));
    CHECK_FALSE(fileExists(used));
    CHECK(fileExists(used == one ? two : one));
    CHECK(resumes());
    file.remove();
    CHECK_FALSE((fileExists(ini) || fileExists(one) || fileExists(two)));
}

TEST_CASE("sim: saving a resume file is quick") {
    const TempDir dir("time");
    SimFixture f;
    REQUIRE(f.initText(lnavIni("c172p", 4500, "engage = ap nav alt\nalt_bug_ft = 4500\n")));
    ResumeFile file(dir.file("resume.ini"), dir.file("resume_plan.fms"));
    REQUIRE(file.save(f.sim, "ROW"));
    using Clock = std::chrono::steady_clock;
    const auto msSince = [](Clock::time_point t) {
        return std::chrono::duration<double, std::milli>(Clock::now() - t).count();
    };
    double bestSaveMs = 1e9, bestTextMs = 1e9;
    for (int i = 0; i < 20; ++i) {
        Clock::time_point t = Clock::now();
        std::string plan;
        const std::string text = resumeToIni(captureResume(f.sim, "ROW", plan));
        bestTextMs = std::min(bestTextMs, msSince(t));
        t = Clock::now();
        REQUIRE(file.save(f.sim, "ROW"));
        bestSaveMs = std::min(bestSaveMs, msSince(t));
    }
    MESSAGE("save ", bestSaveMs, " ms, of it text ", bestTextMs, " ms");
    CHECK(bestTextMs < 2.0);  // the rest is the disk's fsync
}

TEST_CASE("app: resume row of the main menu") {
    const SyntheticNavDb nav;
    Scenario sc;
    sc.resume = ResumeState{};
    ResumeState& r = *sc.resume;
    r.latDeg = SyntheticNavDb::kLatDeg + 0.2;
    r.lonDeg = SyntheticNavDb::kLonDeg;
    r.altMslFt = 6480;
    r.iasKt = 117.6f;
    r.simTimeS = 72 * 60;
    r.destIdent = "KOTH";
    r.distToDestNm = 41.7f;
    CHECK(resumeLabel(sc, nav) == "RESUME: C172P, 42 NM TO KOTH");
    CHECK(resumeSummary(sc) == "6500 FT  118 KT  1:12 FLOWN");
    r.destIdent.clear();
    CHECK(resumeLabel(sc, nav) == "RESUME: C172P, NEAR XTST");
    r.latDeg = 50;
    CHECK(resumeLabel(sc, nav) == "RESUME: C172P, IN THE AIR");
    r.latDeg = SyntheticNavDb::kLatDeg;
    r.onGround = true;
    r.destIdent = "KOTH";
    CHECK(resumeLabel(sc, nav) == "RESUME: C172P, AT XTST");
    CHECK(resumeSummary(sc) == "ON THE GROUND  1:12 FLOWN");
}

// ---- when to save ---------------------------------------------------------------------------------------

namespace {
AircraftState flying(double latDeg = 40.2) {
    AircraftState s;
    s.valid = true;
    s.latDeg = latDeg;
    s.lonDeg = -100;
    s.altMslFt = 4000;
    s.altAglFt = 2000;
    s.iasKt = s.gsKt = 100;
    return s;
}
AircraftState stopped(double latDeg) {
    AircraftState s = flying(latDeg);
    s.altAglFt = 4;
    s.iasKt = s.gsKt = 0;
    s.wowAny = s.wowAll = true;
    return s;
}
using Do = ResumeTracker::Do;
}  // namespace

TEST_CASE("app: resume saves only from a stable point") {
    CHECK(resumeStablePoint(flying(), false));
    CHECK_FALSE(resumeStablePoint(flying(), true));  // a GPWS warning
    AircraftState s = flying();
    s.altAglFt = 299;
    CHECK_FALSE(resumeStablePoint(s, false));
    s = flying();
    s.rollRad = static_cast<float>(degToRad(-46));
    CHECK_FALSE(resumeStablePoint(s, false));
    s = flying();
    s.pitchRad = static_cast<float>(degToRad(-35));
    CHECK_FALSE(resumeStablePoint(s, false));
    s = flying();
    s.stallWarning = true;
    CHECK_FALSE(resumeStablePoint(s, false));
    s = flying();
    s.crashed = true;
    CHECK_FALSE(resumeStablePoint(s, false));
    CHECK_FALSE(resumeStablePoint(AircraftState{}, false));
    CHECK(resumeStablePoint(stopped(40), false));
    s = stopped(40);
    s.gsKt = 15;  // taxiing
    CHECK_FALSE(resumeStablePoint(s, false));
}

TEST_CASE("app: resume saves every 60 s, on pause and on quit") {
    const SyntheticNavDb nav;
    ResumeTracker t;
    AircraftState s = flying(), banked = flying();
    banked.rollRad = 1.0f;
    CHECK(t.quit(s) == Do::Nothing);  // no flight yet
    t.begin("XTST", s, false);
    int saves = 0;
    for (int i = 0; i < 1190; ++i) saves += t.update(s, 0.1, false, false, nav) == Do::Save;
    CHECK(saves == 1);
    // Due in a steep turn: it waits for the wings, then saves once.
    for (int i = 0; i < 50; ++i) CHECK(t.update(banked, 0.1, false, false, nav) == Do::Nothing);
    CHECK(t.quit(banked) == Do::Nothing);
    CHECK(t.update(s, 0.1, false, false, nav) == Do::Save);
    CHECK(t.update(s, 0.1, false, false, nav) == Do::Nothing);
    // A pause saves once, however long it is.
    CHECK(t.update(s, 0, true, false, nav) == Do::Save);
    CHECK(t.update(s, 0, true, false, nav) == Do::Nothing);
    CHECK(t.update(s, 0.1, false, false, nav) == Do::Nothing);
    CHECK(t.quit(s) == Do::Save);
    t.update(s, 0.1, false, true, nav);  // TERRAIN
    CHECK(t.quit(s) == Do::Nothing);
    // A resumed flight waits, paused, for Start: nothing new to save.
    t.begin("XTST", s, true);
    CHECK(t.update(s, 0, true, false, nav) == Do::Nothing);
}

TEST_CASE("app: a crash or a finished flight leaves nothing to resume") {
    const SyntheticNavDb nav;
    ResumeTracker t;
    AircraftState crash = stopped(40.2);
    crash.crashed = true;
    t.begin("XTST", flying(), false);
    CHECK(t.update(crash, 0.1, false, false, nav) == Do::Remove);
    CHECK(t.update(crash, 0.1, false, false, nav) == Do::Nothing);
    CHECK(t.quit(crash) == Do::Remove);

    const AircraftState at = stopped(SyntheticNavDb::kLatDeg);
    REQUIRE(nav.nearestAirports(at.latDeg, at.lonDeg, 1, 2.0f).size() == 1);
    auto stopFor = [&](double seconds) {
        Do last = Do::Nothing;
        for (double x = 0; x < seconds; x += 0.5) {
            const Do d = t.update(at, 0.5, false, false, nav);
            if (d != Do::Nothing) last = d;
        }
        return last;
    };
    // Waiting for takeoff, or back at the airport of departure: not finished.
    t.begin("XTST", at, false);
    CHECK(stopFor(130) == Do::Save);
    t.update(flying(), 0.5, false, false, nav);
    CHECK(stopFor(130) == Do::Save);
    CHECK_FALSE(t.finished());
    CHECK(t.quit(at) == Do::Save);
    // At another airport it is, after a minute; also when the landing was before a resume.
    for (const bool flown : {false, true}) {
        t.begin("KOTH", flown ? at : flying(), flown);
        t.update(flown ? at : flying(), 0.5, false, false, nav);
        stopFor(50);
        CHECK_FALSE(t.finished());
        CHECK(t.quit(at) == Do::Save);
        CHECK(stopFor(15) == Do::Remove);
        CHECK(t.finished());
        CHECK(stopFor(130) == Do::Nothing);
        CHECK(t.quit(at) == Do::Remove);
        // Off again: the flight goes on.
        t.update(flying(), 0.5, false, false, nav);
        CHECK(t.quit(flying()) == Do::Save);
    }
    // A stop in a field is no arrival.
    t.begin("KOTH", flying(), false);
    for (int i = 0; i < 300; ++i) t.update(stopped(41), 0.5, false, false, nav);
    CHECK_FALSE(t.finished());
}

// ---- the session: flight log and files -------------------------------------------------------------------

namespace {
FlightSession::Files filesIn(const TempDir& dir) {
    return {dir.file("flightlog.csv"), dir.file("flightlog_open.csv"), dir.file("resume.ini"),
            dir.file("resume_plan.fms")};
}
// One start of the game: its own simulation and session over the files in `dir`.
struct Game {
    SimFixture f;
    FlightSession session;
    std::string resumePath;
    explicit Game(const TempDir& dir)
        : session(f.sim, f.nav, filesIn(dir)), resumePath(dir.file("resume.ini")) {
        session.recover();
    }
    bool loadFile(Scenario& out) {
        std::string error;
        return loadResume(resumePath, f.nav, f.paths.asset("assets/aircraft"), nullptr, out, error);
    }
    void start(const Scenario& sc) {
        session.beforeStart();
        std::string error;
        REQUIRE_MESSAGE(f.sim.init(sc, "", error), error);
        session.started();
    }
    void resume() {
        Scenario r;
        REQUIRE(loadFile(r));
        start(r);
    }
    void fly(double seconds) {
        for (int i = 0; i < static_cast<int>(seconds * 10 + 0.5); ++i) {
            f.run(0.1);
            session.frame(false, false);
        }
    }
};
Scenario cruise() {
    Scenario sc;
    std::string error;
    REQUIRE(parseScenario(lnavIni("c172p", 4500, "engage = ap nav alt\nalt_bug_ft = 4500\n"), sc,
                          error));
    return sc;
}
}  // namespace

TEST_CASE("sim: resume twice leaves one row in the flight log") {
    const TempDir dir("one_row");
    const std::string log = dir.file("flightlog.csv"), open = dir.file("flightlog_open.csv");
    double leftLonDeg = 0;
    {
        Game g(dir);
        g.start(cruise());
        g.fly(59);
        CHECK_FALSE(fileExists(g.resumePath));  // not before 60 s
        g.fly(2);
        CHECK(fileExists(g.resumePath));
        g.fly(4);
        leftLonDeg = g.f.sim.aircraft().lonDeg;
    }  // Select + Start: no quit
    CHECK(readFlightLog(log).empty());
    std::string startUtc;
    {
        Game g(dir);
        CHECK(readFlightLog(log).empty());
        g.resume();
        // Within a minute of where it was left.
        CHECK(std::fabs(g.f.sim.aircraft().lonDeg - leftLonDeg) < 0.05);
        CHECK(g.f.sim.scenario().startKind == "cruise");  // RESTART FLIGHT: the original start
        CHECK_FALSE(g.f.sim.scenario().resume);
        startUtc = readFlightLog(open).at(0).startUtc;
        g.fly(10);
        g.session.quit();
    }
    CHECK(readFlightLog(log).empty());  // still open: it can be resumed
    {
        Game g(dir);
        g.resume();
        CHECK(g.f.sim.resumedFrom()->simTimeS == doctest::Approx(70).epsilon(0.02));
        g.fly(5);
        g.start(cruise());  // another flight closes it
        g.fly(1);
        CHECK_FALSE(fileExists(g.resumePath));
        const std::vector<FlightLogEntry> rows = readFlightLog(log);
        REQUIRE(rows.size() == 1);
        CHECK(rows[0].startUtc == startUtc);
        CHECK(rows[0].outcome == "IN FLIGHT");
        CHECK(rows[0].flightS == doctest::Approx(75).epsilon(0.03));
        CHECK(rows[0].distNm > 1.5);
        CHECK(rows[0].depAirport == "XTST");
        CHECK(rows[0].plan == "XTST-lnav.fms");
        CHECK(rows[0].fuelUsedLbs() >= 1);
    }
}

TEST_CASE("sim: a flight that is not resumed is closed in the log as before") {
    const TempDir dir("not_resumed");
    const std::string log = dir.file("flightlog.csv");
    const auto flyAndLeave = [&](bool quit) {
        Game g(dir);
        g.start(cruise());
        g.fly(61);
        if (quit) g.session.quit();
    };
    SUBCASE("quit, then another flight") {
        flyAndLeave(true);
        Game g(dir);
        CHECK(readFlightLog(log).empty());
        g.start(cruise());
        REQUIRE(readFlightLog(log).size() == 1);
        CHECK(readFlightLog(log)[0].outcome == "IN FLIGHT");
    }
    SUBCASE("game closed, then another flight") {
        flyAndLeave(false);
        Game g(dir);
        g.start(cruise());
        REQUIRE(readFlightLog(log).size() == 1);
        CHECK(readFlightLog(log)[0].outcome == "GAME CLOSED");
    }
    SUBCASE("the resume file is broken") {
        flyAndLeave(false);
        writeText(dir.file("resume.ini"), "[resume]\nversion = 1\n");
        Game g(dir);
        REQUIRE(readFlightLog(log).size() == 1);
        CHECK(readFlightLog(log)[0].outcome == "GAME CLOSED");
    }
    SUBCASE("the resume fails and the flight starts again") {
        flyAndLeave(false);
        Game g(dir);
        Scenario r;
        REQUIRE(g.loadFile(r));
        g.session.beforeStart();
        r.resume.reset();
        std::string error;
        REQUIRE(g.f.sim.init(r, "", error));
        g.session.started();
        REQUIRE(readFlightLog(log).size() == 1);
        CHECK(readFlightLog(log)[0].outcome == "GAME CLOSED");
        CHECK_FALSE(fileExists(g.resumePath));
    }
    SUBCASE("another flight fails to start: the one before is still there, once") {
        Game g(dir);
        g.start(cruise());
        g.fly(61);
        const std::string saved = readText(g.resumePath);
        Scenario bad = cruise();
        bad.airportIdent = "NONE";
        std::string error;
        g.session.beforeStart();
        REQUIRE_FALSE(g.f.sim.init(bad, "", error));
        g.session.frame(true, false);  // the simulation is not that flight any more
        CHECK(readText(g.resumePath) == saved);
        CHECK(readFlightLog(log).empty());
        SUBCASE("resumed") {
            g.resume();
            g.fly(5);
            g.start(cruise());
        }
        SUBCASE("quit, then another flight") {
            g.session.quit();
            CHECK(readText(g.resumePath) == saved);
            CHECK(readFlightLog(log).empty());
            Game next(dir);
            next.start(cruise());
        }
        CHECK(readFlightLog(log).size() == 1);
    }
    SUBCASE("resume.ini cannot be flown for now: the entry waits for it") {
        flyAndLeave(false);
        std::string text = readText(dir.file("resume.ini"));
        const std::string good = text;
        replaceOnce(text, "aircraft = c172p", "aircraft = not_installed");
        writeText(dir.file("resume.ini"), text);
        {
            Game g(dir);
            Scenario r;
            CHECK_FALSE(g.loadFile(r));
            CHECK(readFlightLog(log).empty());
        }
        writeText(dir.file("resume.ini"), good);
        Game g(dir);
        g.resume();
        g.fly(5);
        g.start(cruise());
        CHECK(readFlightLog(log).size() == 1);
    }
    SUBCASE("resumed from the menu of the same session: the entry goes on") {
        Game g(dir);
        g.start(cruise());
        g.fly(61);
        g.session.frame(true, false);  // pause, QUIT TO MENU, RESUME
        g.resume();
        g.fly(5);
        CHECK(readFlightLog(log).empty());
        g.session.quit();
        g.start(cruise());
        CHECK(readFlightLog(log).size() == 1);
    }
}

TEST_CASE("sim: a crash removes the resume files, an unusual attitude keeps the last ones") {
    const TempDir dir("crash");
    Game g(dir);
    g.start(cruise());
    g.fly(5);
    g.session.frame(true, false);
    CHECK(readFlightLog(dir.file("flightlog_open.csv")).size() == 1);  // the log entry with it
    const std::string saved = readText(g.resumePath);
    g.f.sim.autopilot().disengageAp(true);
    g.f.sim.pilot().aileronNorm = 1;
    g.fly(4);
    REQUIRE(std::fabs(radToDeg(g.f.sim.aircraft().rollRad)) > kResumeMaxBankDeg);
    g.session.frame(true, false);
    CHECK(readText(g.resumePath) == saved);
    g.f.sim.pilot().elevatorNorm = -1;
    for (int i = 0; i < 600 && !g.f.sim.aircraft().crashed; ++i) g.fly(0.1);
    REQUIRE(g.f.sim.aircraft().crashed);
    CHECK_FALSE(fileExists(g.resumePath));
    CHECK_FALSE(fileExists(dir.file("resume_plan.fms")));
    CHECK_FALSE(fileExists(dir.file("resume_plan2.fms")));
    REQUIRE(readFlightLog(dir.file("flightlog.csv")).size() == 1);
    g.session.quit();
    CHECK(readFlightLog(dir.file("flightlog.csv")).size() == 1);
}

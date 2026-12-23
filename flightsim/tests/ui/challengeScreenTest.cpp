// U6: the CHALLENGES screen, RANDOM LANDING, a challenge's debrief and the ground read from a pack.
#include <doctest/doctest.h>

#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "SimFixture.h"
#include "hud/Renderer2D.h"
#include "sim/ProfileLoader.h"
#include "ui/FakeNavDb.h"
#include "ui/MenuScreens.h"
#include "ui/MenuSystem.h"
#include "world/terrain/SyntheticPack.h"
#include "world/terrain/TerrainPack.h"

using namespace fsim;

namespace {

MenuResult tap(MenuSystem& m, bool MenuInput::*button, int times = 1) {
    MenuResult last;
    for (int i = 0; i < times; ++i) {
        MenuInput in;
        in.*button = true;
        MenuResult r = m.update(in);
        if (r.action != MenuAction::None) last = r;
    }
    return last;
}

// A menu over FakeNavDb with its own challenge folder and results file.
struct Fixture {
    test::FakeNavDb db;
    test::SimFixture f;
    Settings settings;
    std::string dir;
    MenuEnv env;

    explicit Fixture(const char* leaf) {
        const auto p = std::filesystem::temp_directory_path() / "fsim_u6_tests" / leaf;
        std::filesystem::remove_all(p);
        std::filesystem::create_directories(p / "challenges");
        dir = p.string();
        env.nav = &db;
        env.settings = &settings;
        env.aircraftDir = f.paths.asset("assets/aircraft");
        env.challengeDir = dir + "/challenges";
        env.challengeResultsPath = dir + "/challenges.csv";
    }
    // `scenario` and `challenge` are more lines for the two sections (the last of a key counts).
    void add(const std::string& id, int order, const std::string& scenario = "",
             const std::string& challenge = "") {
        std::ofstream(env.challengeDir + "/" + id + ".ini")
            << "[scenario]\naircraft = c172p\nairport = KOTX\nrunway = 05\nstart = final\n"
               "distance_nm = 4\n"
            << scenario << "\n[challenge]\ntitle = " << id
            << "\nbrief = one | two\norder = " << order
            << "\nminutes = 4\nland_at = KOTX, 05\nbronze = 60\nsilver = 75\ngold = 85\n"
            << challenge << "\n";
    }
    void results(const std::string& rows) {
        std::ofstream(env.challengeResultsPath) << "id,best_score,medal,tries,date\n" << rows;
    }
};

std::string joined(const std::vector<std::string>& lines) {
    std::string out;
    for (const std::string& l : lines) out += l + "|";
    return out;
}

bool has(const std::string& text, const char* part) {
    return text.find(part) != std::string::npos;
}

// Draws at 4:3 and 16:9 and checks that nothing leaves the canvas.
void checkDraws(const MenuSystem& m) {
    static const gfx::GlApi noGl{};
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

}  // namespace

TEST_CASE("ui: challenges: rows, medals, what the pack lacks, and the selection (U6)") {
    Fixture fx("list");
    fx.add("gold_one", 1);
    fx.add("no_medal", 3);
    fx.add("open_one", 2);
    fx.add("no_airport", 4, "airport = KZZZ");
    fx.add("no_runway", 5, "runway = 14");
    fx.add("no_goal", 6, "", "land_at = KZZZ");
    fx.add("no_goal_rwy", 7, "", "land_at = KBBB, 05");
    fx.add("no_approach", 8, "approach = I99");
    fx.add("with_ils", 9, "approach = I05");
    fx.results("gold_one,92,gold,3,2026-12-23\nno_medal,40,none,1,2026-12-23\n");
    MenuSystem m(fx.env);

    ChallengeList l = challengeList(m);
    REQUIRE(l.items.size() == 10);
    const char* order[] = {"GOLD_ONE",  "OPEN_ONE",      "NO_MEDAL",    "NO_AIRPORT",
                           "NO_RUNWAY", "NO_GOAL",       "NO_GOAL_RWY", "NO_APPROACH",
                           "WITH_ILS",  "RANDOM LANDING"};
    for (size_t i = 0; i < l.items.size(); ++i) CHECK(l.items[i].title == order[i]);
    CHECK(l.items[0].length == "4 MIN");
    CHECK(l.items[0].medalText == "GOLD 92");
    CHECK(l.items[1].medalText == "-");
    CHECK(l.items[2].medalText == "40");
    for (int i = 3; i <= 7; ++i) {
        CAPTURE(l.items[static_cast<size_t>(i)].title);
        CHECK_FALSE(l.items[static_cast<size_t>(i)].flyable);
        CHECK(l.items[static_cast<size_t>(i)].medalText == "NOT IN THIS DATA PACK");
    }
    CHECK(l.items[8].flyable);
    CHECK(has(joined(l.items[8].info), "ILS"));
    CHECK(l.items.back().length.empty());
    CHECK(l.items.back().medalText.empty());
    CHECK(l.subtitle == "1 OF 9 MEDALS   1 GOLD");
    CHECK(l.selected == 1);  // the first without a medal
    CHECK(challengeList(m, "gold_one").selected == 0);
    CHECK(challengeList(m, "no_airport").selected == 1);  // it cannot be selected

    // A starts the selected one at once; dimmed rows are passed over; B goes back.
    m.openMain();
    tap(m, &MenuInput::down, 2);  // QUICK FLIGHT, NEW FLIGHT, then CHALLENGES
    tap(m, &MenuInput::accept);
    REQUIRE(m.top() == ScreenId::Challenges);
    CHECK(std::string(screenName(m.top())) == "challenges");
    checkDraws(m);
    MenuResult r = tap(m, &MenuInput::accept);
    REQUIRE(r.action == MenuAction::StartFlight);
    CHECK(r.scenario.challengeId == "open_one");
    CHECK_FALSE(r.scenario.quickFlight);
    tap(m, &MenuInput::down, 2);  // NO_MEDAL, then past five dimmed rows
    CHECK(tap(m, &MenuInput::accept).scenario.challengeId == "with_ils");
    tap(m, &MenuInput::back);
    CHECK(m.top() == ScreenId::Main);

    std::string error;
    REQUIRE(m.openCanned("challenges:no_medal", error));
    CHECK(tap(m, &MenuInput::accept).scenario.challengeId == "no_medal");
}

TEST_CASE("ui: challenges: the details in words (U6)") {
    Fixture fx("details");
    fx.add("base", 1,
           "time_utc = 2026-06-21T22:00:00\n[weather]\nwind_kt = 0\n[clouds]\nclear = true",
           "max_minutes = 6\nscore = touchdown_zone");
    MenuSystem m(fx.env);
    const auto item = [&]() { return challengeList(m).items.front(); };
    ChallengeItem i = item();
    CHECK(i.brief[0] == "ONE");
    CHECK(i.brief[1] == "TWO");
    REQUIRE(i.info.size() == 4);
    CHECK(i.info[0] == "CESSNA 172P SKYHAWK   KOTX 05   4 NM FINAL");
    CHECK(i.info[1] == "CLEAR SKY   NO WIND   AFTERNOON");
    CHECK(i.info[2] == "BRONZE 60   SILVER 75   GOLD 85   NOT FLOWN YET");
    CHECK(i.info[3] == "SCORE: TOUCHDOWN ZONE ONLY   TIME LIMIT 6 MINUTES");
    fx.results("base,-,none,3,2026-12-23\n");
    CHECK(has(item().info[2], "NOT PASSED, 3 TRIES"));
    fx.results("base,92,gold,1,2026-12-23\n");
    CHECK(has(item().info[2], "BEST 92, 1 TRY"));

    // Runway 05 heads 050 true.
    const std::pair<int, const char*> winds[] = {
        {75, "FROM AHEAD"}, {320, "FROM THE LEFT"}, {140, "FROM THE RIGHT"}, {215, "FROM BEHIND"}};
    for (const auto& [fromDeg, side] : winds) {
        fx.add("base", 1,
               "[weather]\nwind_kt = 10\nvisibility_m = 2400\ngust_kt = 22\nwind_from_true_deg = " +
                   std::to_string(fromDeg) +
                   "\n[clouds]\nlayer1 = OVC 900 1800\nlayer2 = FEW 3500");
        const std::string text = joined(item().info);
        CHECK(has(text, "OVERCAST 900 FT   VISIBILITY 2.4 KM   WIND 10 KT "));
        CHECK(has(text, side));
        CHECK(has(text, "GUSTS 22 KT"));
    }
    const std::pair<const char*, const char*> times[] = {
        {"2026-06-22T07:00:00", "NIGHT"},   {"2026-06-21T13:00:00", "DAWN"},
        {"2026-06-21T16:00:00", "MORNING"}, {"2026-06-21T20:15:00", "NOON"},
        {"2026-06-22T03:45:00", "DUSK"},    {"", "NOON"}};
    for (const auto& [utc, word] : times) {
        fx.add("base", 1, std::string("time_utc = ") + utc);
        CAPTURE(utc);
        CHECK(has(joined(item().info), word));
    }
    // In the air, with a goal that is not the start runway.
    fx.add("base", 1, "start = cruise\naltitude_ft = 4500", "land_at = KOTX");
    CHECK(has(joined(item().info), "KOTX   AT 4,500 FT   LAND AT KOTX"));
}

TEST_CASE("ui: challenges: the longest texts fit, and the rows scroll (U6)") {
    using namespace challengelayout;
    CHECK(uilayout::kListTop + kRows * kRowH <= kRuleY);
    CHECK(kBriefY - StrokeFont::capHeightPx(TextSize::M) > kRuleY);
    CHECK(kInfoY - StrokeFont::capHeightPx(TextSize::S) >
          kBriefY + (kChallengeBriefLines - 1) * kBriefStepY);
    CHECK(kInfoY + (kInfoLines - 1) * kInfoStepY < uilayout::kFooterRuleY - 4);
    const float m9 = StrokeFont::advancePx(TextSize::M);
    CHECK(10 + kChallengeTitleChars * m9 < kLengthRight - 6 * m9);  // "99 MIN"
    CHECK(kLengthRight < kMedalRight - 21 * m9);                    // NOT IN THIS DATA PACK
    CHECK(kMedalRight <= uilayout::kContentW - 8);

    Fixture fx("fit");
    const std::string wide(kChallengeBriefChars + 9, 'W');
    for (int n = 0; n < 14; ++n)
        fx.add("c" + std::to_string(10 + n), n,
               "aircraft = global5000\nstart = cruise\naltitude_ft = 12500\napproach = I05\n"
               "[weather]\nwind_from_true_deg = 140\nwind_kt = 100\ngust_kt = 128\n"
               "visibility_m = 2400\n[clouds]\nlayer1 = SCT 12500",
               "title = " + wide + "\nbrief = " + wide + " | " + wide +
                   "\nmin_airports = 3\nmax_minutes = 120\nscore = touchdown_zone");
    MenuSystem menu(fx.env);
    REQUIRE(menu.setup().setAirport(fx.db, "KBBB"));
    const ChallengeList l = challengeList(menu);
    for (const ChallengeItem& i : l.items) {
        CHECK(static_cast<int>(i.title.size()) <= kChallengeTitleChars);
        CHECK(static_cast<int>(i.info.size()) <= kInfoLines);
        for (const std::string& b : i.brief)
            CHECK(StrokeFont::measure(b.c_str(), TextSize::M) <= uilayout::kContentW);
        for (const std::string& s : i.info)
            CHECK(StrokeFont::measure(s.c_str(), TextSize::S) <= uilayout::kContentW);
    }
    std::string error;
    REQUIRE(menu.openCanned("challenges", error));
    checkDraws(menu);
    tap(menu, &MenuInput::up);  // wraps to RANDOM LANDING at the end of the scrolled list
    checkDraws(menu);
    CHECK(tap(menu, &MenuInput::accept).scenario.distanceNm == doctest::Approx(kRandomFinalNm));
}

TEST_CASE("ui: challenges: RANDOM LANDING is a 5 NM final to a long enough runway (U6)") {
    Fixture fx("random");
    MenuSystem m(fx.env);
    REQUIRE(m.setup().setAirport(fx.db, "KBBB"));
    m.setup().aircraftId = "c172p";
    AircraftProfile profile;
    std::string error;
    REQUIRE(loadAircraftProfile(fx.env.aircraftDir + "/c172p.ini", profile, error));
    for (std::uint32_t seed = 1; seed <= 12; ++seed) {
        CAPTURE(seed);
        const std::optional<Scenario> s = m.randomLandingScenario(seed);
        REQUIRE(s);
        CHECK(s->airportIdent != "KBBB");  // not the last one
        const Airport* a = fx.db.findAirport(s->airportIdent);
        REQUIRE(a);
        const Runway* r = findRunway(*a, s->runwayIdent);
        REQUIRE(r);
        CHECK(r->lengthFt >= kRandomRunwayFactor * landingDistanceFt(profile));
        CHECK(s->startKind == "final");
        CHECK(s->distanceNm == doctest::Approx(5));
        CHECK(s->aircraftId == "c172p");
        CHECK(s->challengeId.empty());
        CHECK_FALSE(s->quickFlight);
        CHECK(conditionsFromScenario(*s) ==
              surpriseConditions(seed, AircraftCategory::Piston, !s->approachId.empty()));
        const std::optional<Scenario> again = m.randomLandingScenario(seed);
        REQUIRE(again);
        CHECK(again->airportIdent + again->runwayIdent == s->airportIdent + s->runwayIdent);
    }
    CHECK(m.setup().airportIdent == "KBBB");  // the setup is left alone

    std::string canned;
    REQUIRE(m.openCanned("challenges", canned));
    const ChallengeItem random = challengeList(m).items.back();
    CHECK(random.brief[0] == "A RUNWAY WITHIN 150 NM OF KBBB, FROM 5 NM OUT.");
    CHECK(random.info.front() == "CESSNA 172P SKYHAWK");
    const MenuResult r = tap(m, &MenuInput::accept);
    REQUIRE(r.action == MenuAction::StartFlight);
    CHECK(r.scenario.distanceNm == doctest::Approx(5));

    // No ground under any final: no runway, and the dialog says so.
    fx.env.groundElevFt = [](double, double) { return std::optional<float>(); };
    MenuSystem none(fx.env);
    CHECK_FALSE(none.randomLandingScenario(1));
    REQUIRE(none.openCanned("challenges", canned));
    CHECK(tap(none, &MenuInput::accept).action == MenuAction::None);
    CHECK(none.top() == ScreenId::Confirm);
    tap(none, &MenuInput::accept);
    CHECK(none.top() == ScreenId::Challenges);
}

TEST_CASE("ui: challenges: the debrief's medal, best and rows (U6)") {
    Fixture fx("debrief");
    fx.add("alpha", 1);
    fx.add("lacking", 2, "airport = KZZZ");
    fx.add("charlie", 3);
    MenuSystem m(fx.env);
    std::vector<Challenge> all = loadChallenges(fx.env.challengeDir);
    REQUIRE(all.size() == 3);

    LandingContact c;
    c.sinkFpm = 180;
    c.iasKt = c.vrefKt = 65;
    c.onRunway = true;
    c.airportIdent = "KOTX";
    c.runwayIdent = "05";
    c.distFt = 1000;
    c.runwayFt = 5300;
    c.widthM = 45;
    LandingDebrief d{scoreLanding(c, false), 240.0, "c172p", ""};
    const DebriefText normal = debriefText(d, "");
    CHECK(normal.medalLine.empty());
    CHECK(normal.subtitle == "KOTX 05   C172P");

    ChallengeDebrief cd;
    cd.challenge = all[0];
    cd.result = {ChallengeOutcome::Passed, 92, Medal::Gold, 1};
    cd.news.now = {"alpha", 92, Medal::Gold, 3, "2026-12-23"};
    cd.news.before = {"alpha", 84, Medal::Silver, 2, "2026-12-22"};
    cd.news.newBest = cd.news.newMedal = true;
    d.challenge = cd;
    DebriefText t = debriefText(d, "");
    CHECK(t.title == normal.title);
    CHECK(t.subtitle == "ALPHA   KOTX 05   C172P");
    CHECK(t.medalLine == "NEW MEDAL: GOLD");
    CHECK(t.medal == Medal::Gold);
    CHECK_FALSE(t.failed);
    CHECK(t.best == "NEW BEST, WAS 84");
    d.challenge->news.before.score = -1;
    CHECK(debriefText(d, "").best == "FIRST PASS");
    d.challenge->news.newBest = d.challenge->news.newMedal = false;
    CHECK(debriefText(d, "").best == "BEST 92 GOLD");
    d.challenge->result = {ChallengeOutcome::Crashed, 0, Medal::None, 0};
    d.challenge->news.now = {"alpha", -1, Medal::None, 3, "2026-12-23"};
    t = debriefText(d, "");
    CHECK(t.medalLine == "NO MEDAL: YOU CRASHED");
    CHECK(t.failed);
    CHECK(t.best == "TRY 3");

    // FLY IT AGAIN, NEXT CHALLENGE (past the one the pack lacks), CHALLENGES, QUIT TO MENU.
    const auto open = [&](const Challenge& which) {
        d.challenge->challenge = which;
        m.openDebrief(d);
        for (int i = 0; i < debrieflayout::kGuardFrames; ++i) m.update(MenuInput{});
    };
    open(all[0]);
    checkDraws(m);
    CHECK(tap(m, &MenuInput::accept).action == MenuAction::RestartFlight);
    tap(m, &MenuInput::down);
    MenuResult r = tap(m, &MenuInput::accept);
    REQUIRE(r.action == MenuAction::StartFlight);
    CHECK(r.scenario.challengeId == "charlie");

    // The last one has no NEXT: CHALLENGES is the second row. It, B and Start go to the list with
    // this one selected, also after a crash.
    d.landing.crashed = true;
    for (const auto button : {&MenuInput::accept, &MenuInput::back, &MenuInput::start}) {
        open(all[2]);
        if (button == &MenuInput::accept) tap(m, &MenuInput::down);
        CHECK(tap(m, button).action == MenuAction::None);
        REQUIRE(m.top() == ScreenId::Challenges);
        CHECK(m.depth() == 2);
        CHECK(tap(m, &MenuInput::accept).scenario.challengeId == "charlie");
        tap(m, &MenuInput::back);
        CHECK(m.top() == ScreenId::Main);
    }
    open(all[2]);
    tap(m, &MenuInput::down, 2);  // QUIT TO MENU
    tap(m, &MenuInput::accept);
    CHECK(m.top() == ScreenId::Main);
}

TEST_CASE("ui: challenges: RANDOM LANDING's ground comes from the pack, however far (U6)") {
    using namespace terrain;
    testing::TempDir dir;
    testing::PackWriter w(dir.path, 5, 6);
    const TileId coarse = tileAt(5, 45.5, -122.6), fine = tileAt(6, 45.5, -122.6);
    w.writeTile(coarse, [](double, double) { return 100.0; });
    w.writeTile(fine, [](double, double) { return 250.0; });
    w.finish();
    TerrainPack pack;
    std::string error;
    REQUIRE(pack.open(dir.path, error));
    const GroundElevFn ground = packGroundElevFn(pack);
    CHECK(*ground(45.5, -122.6) == doctest::Approx(mToFt(250.0)));
    const TileBounds b = bounds(coarse), f = bounds(fine);
    const double lat = f.southDeg > b.southDeg ? b.southDeg + 0.1 : b.northDeg - 0.1;
    CHECK(*ground(lat, -122.6) == doctest::Approx(mToFt(100.0)));  // only the coarse tile
    CHECK_FALSE(ground(10.0, 10.0));
}

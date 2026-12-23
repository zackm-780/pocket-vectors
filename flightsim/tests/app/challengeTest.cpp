// U6: challenges. The file, the judging, the medals, the results file, the words, RANDOM LANDING's
// pick, and one challenge flown to a medal through FlightSession.
#include <doctest/doctest.h>

#include <algorithm>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "SimFixture.h"
#include "app/Challenge.h"
#include "app/FlightLog.h"
#include "app/FlightSession.h"
#include "app/Settings.h"
#include "core/Geo.h"
#include "core/Paths.h"
#include "core/SyntheticNavDb.h"
#include "core/Units.h"
#include "sim/ProfileLoader.h"

using namespace fsim;

namespace {

const char* const kGood =
    "[scenario]\naircraft = c172p\nairport = KOTH\nrunway = 05\nstart = final\n"
    "[challenge]\ntitle = Coast breeze\nbrief = first line | second line\norder = 2\n"
    "skill = crosswind\nminutes = 4\nland_at = KOTH, 05\nmax_minutes = 6\n"
    "bronze = 60\nsilver = 75\ngold = 85\n";

Challenge parsed(const std::string& text, const std::string& id = "coast_breeze") {
    Challenge c;
    std::string error;
    REQUIRE_MESSAGE(parseChallenge(text, id, c, error), error);
    return c;
}

// The error for kGood with `extra` keys added to [challenge] (the last of a key counts).
std::string errorWith(const std::string& extra) {
    Challenge c;
    std::string error;
    CHECK_FALSE(parseChallenge(kGood + extra, "x", c, error));
    return error;
}

LandingScore landed(const char* airport, const char* runway, int total = 90) {
    LandingScore l;
    l.measured = true;
    l.total = total;
    l.contact.onRunway = true;
    l.contact.airportIdent = airport;
    l.contact.runwayIdent = runway;
    return l;
}

ChallengeResult judged(const Challenge& c, const LandingScore& l, double flightS = 100) {
    ChallengeRun run;
    run.begin(c);
    run.onContact(l, flightS);
    return run.judge(l);
}

ChallengeResult passed(int score, Medal medal) {
    return {ChallengeOutcome::Passed, score, medal, 1};
}

std::string tmpDir(const char* name) {
    const std::string dir = std::string("challenge_test/") + name;
    std::filesystem::remove_all(dir);
    std::filesystem::create_directories(dir);
    return dir;
}

void write(const std::string& path, const std::string& text) {
    std::ofstream(path, std::ios::binary) << text;
}

std::string read(const std::string& path) {
    std::string text;
    REQUIRE(readTextFile(path, text));
    return text;
}

std::string fixturePath() {
    const std::string file = __FILE__;
    return file.substr(0, file.find_last_of("/\\")) + "/../fixtures/challenges/xtst_hands_off.ini";
}

// ---- airports for the random pick

constexpr double kHomeLatDeg = 45.0, kHomeLonDeg = -122.0;

Runway strip(const char* ident, float lengthFt) {
    Runway r;
    r.ident = ident;
    r.headingTrueDeg = 90;
    r.lengthFt = lengthFt;
    r.thrElevFt = 100;
    return r;
}

Airport field(const char* ident, double latDeg, double lonDeg, std::vector<Runway> runways) {
    Airport a;
    a.ident = ident;
    a.latDeg = latDeg;
    a.lonDeg = lonDeg;
    for (Runway& r : runways) {
        r.thrLatDeg = latDeg;
        r.thrLonDeg = lonDeg;
    }
    a.runways = std::move(runways);
    return a;
}

struct ListDb : SyntheticNavDb {
    std::vector<Airport> airports;
    std::vector<const Airport*> nearestAirports(double latDeg, double lonDeg, int,
                                                float maxDistNm) const override {
        std::vector<const Airport*> out;
        for (const Airport& a : airports)
            if (mToNm(greatCircleDistM(latDeg, lonDeg, a.latDeg, a.lonDeg)) <= maxDistNm)
                out.push_back(&a);
        return out;
    }
};

// "KAAA 09", "" when nothing was found.
std::string pick(const ListDb& db, std::uint32_t seed, const std::string& except = "",
                 const GroundElevFn& ground = {}, float neededFt = 3000) {
    const LandingSite s =
        pickRandomLanding(db, kHomeLatDeg, kHomeLonDeg, neededFt, except, ground, seed);
    if (!s.runway) return "";
    REQUIRE(s.airport);
    return s.airport->ident + " " + s.runway->ident;
}

std::set<std::string> picks(const ListDb& db, const std::string& except = "",
                            const GroundElevFn& ground = {}, float neededFt = 3000) {
    std::set<std::string> out;
    for (std::uint32_t seed = 0; seed < 200; ++seed)
        out.insert(pick(db, seed, except, ground, neededFt));
    return out;
}

}  // namespace

// ---- the file -------------------------------------------------------------------------------------

TEST_CASE("app: a challenge file is read") {
    const Challenge c = parsed(kGood);
    CHECK(c.id == "coast_breeze");
    CHECK(c.title == "Coast breeze");
    CHECK(c.brief[0] == "first line");
    CHECK(c.brief[1] == "second line");
    CHECK(c.order == 2);
    CHECK(c.skill == ChallengeSkill::Crosswind);
    CHECK(c.lengthMin == 4);
    CHECK(c.landAirport == "KOTH");
    CHECK(c.landRunway == "05");
    CHECK(c.maxMinutes == 6);
    CHECK(c.minAirports == 1);
    CHECK(c.measure == ChallengeMeasure::Landing);
    CHECK(c.bronze == 60);
    CHECK(c.silver == 75);
    CHECK(c.gold == 85);
    CHECK(c.scenario.airportIdent == "KOTH");
    CHECK(c.scenario.startKind == "final");
    CHECK(c.scenario.challengeId == "coast_breeze");

    // Unknown keys are ignored; any runway, a tour, the touchdown zone, the defaults.
    const Challenge tour =
        parsed("[challenge]\ntitle = Tour\nminutes = 20\nmin_airports = 3\nscore = touchdown_zone\n"
               "colour = blue\nbronze = 1\nsilver = 2\ngold = 100\n");
    CHECK(tour.skill == ChallengeSkill::Landing);
    CHECK(tour.landAirport.empty());
    CHECK(tour.minAirports == 3);
    CHECK(tour.measure == ChallengeMeasure::TouchdownZone);
    CHECK(tour.maxMinutes == 0);
    CHECK(tour.brief[0].empty());
    CHECK(parsed(std::string(kGood) + "land_at = KCVO\n").landRunway.empty());
    for (const char* skill :
         {"landing", "crosswind", "instrument", "night", "glide", "short_field"})
        parsed(std::string(kGood) + "skill = " + skill + "\n");
}

TEST_CASE("app: a challenge file with an error says which") {
    Challenge c;
    std::string error;
    CHECK_FALSE(parseChallenge("[scenario]\naircraft = c172p\n", "B747_x", c, error));
    CHECK(error == "no [challenge] section");
    CHECK_FALSE(parseChallenge(kGood, "Coast Breeze", c, error));
    CHECK(error.find("challenge id") != std::string::npos);
    CHECK_FALSE(
        parseChallenge(std::string(kGood) + "[scenario]\nstart = nowhere\n", "x", c, error));
    CHECK(error.find("start must be") != std::string::npos);

    CHECK(errorWith("title =\n") == "no title");
    CHECK(errorWith("skill = aerobatics\n") == "unknown skill 'aerobatics'");
    CHECK(errorWith("score = style\n") == "unknown score 'style'");
    CHECK(errorWith("land_at =\n") == "no land_at");
    CHECK(errorWith("minutes = 0\n") == "minutes must be 1 or more");
    CHECK(errorWith("max_minutes = -1\n") == "max_minutes must not be negative");
    CHECK(errorWith("min_airports = 0\n") == "min_airports must be 1 or more");
    for (const char* medals :
         {"bronze = 0\n", "bronze = 75\n", "silver = 85\n", "gold = 101\n", "gold = none\n"})
        CHECK(errorWith(medals) == "medals must be 0 < bronze < silver < gold <= 100");
}

TEST_CASE("app: the challenges of a folder, by order, without the bad ones") {
    const std::string dir = tmpDir("folder");
    write(dir + "/b.ini", std::string(kGood) + "order = 1\n");
    write(dir + "/c.ini", std::string(kGood) + "order = 2\n");
    write(dir + "/a.ini", std::string(kGood) + "order = 2\n");
    write(dir + "/bad.ini", std::string(kGood) + "title =\n");
    write(dir + "/plain.ini", "[scenario]\naircraft = c172p\n");
    write(dir + "/.hidden.ini", kGood);
    write(dir + "/notes.txt", kGood);
    const std::vector<Challenge> all = loadChallenges(dir);
    REQUIRE(all.size() == 3);
    CHECK(all[0].id == "b");
    CHECK(all[1].id == "a");
    CHECK(all[2].id == "c");
    CHECK(loadChallenges(dir + "/nothing").empty());

    Challenge c;
    std::string error;
    CHECK_FALSE(loadChallenge(dir + "/nothing.ini", c, error));
    CHECK_FALSE(error.empty());
    std::filesystem::remove_all(dir);
}

TEST_CASE("app: the scenario loader ignores [challenge] and keeps the challenge id") {
    Scenario s;
    std::string error;
    REQUIRE_MESSAGE(parseScenario(kGood, s, error), error);
    CHECK(s.challengeId.empty());
    CHECK(s.airportIdent == "KOTH");

    Scenario back;
    REQUIRE_MESSAGE(parseScenario(scenarioToIni(parsed(kGood).scenario), back, error), error);
    CHECK(back.challengeId == "coast_breeze");
    CHECK(scenarioToIni(s).find("challenge") == std::string::npos);
}

// ---- judging --------------------------------------------------------------------------------------

TEST_CASE("app: the goal of a challenge") {
    const Challenge c = parsed(kGood);  // KOTH 05, within 6 minutes
    const ChallengeResult good = judged(c, landed("KOTH", "05", 80));
    CHECK(good.outcome == ChallengeOutcome::Passed);
    CHECK(good.score == 80);
    CHECK(good.medal == Medal::Silver);
    CHECK(good.airports == 1);

    Challenge any = c;
    any.landRunway.clear();
    CHECK(judged(any, landed("KOTH", "23")).outcome == ChallengeOutcome::Passed);

    const auto failed = [&](const LandingScore& l, double flightS = 100) {
        const ChallengeResult r = judged(c, l, flightS);
        CHECK(r.score == 0);
        CHECK(r.medal == Medal::None);
        return r.outcome;
    };
    CHECK(failed(landed("KPDX", "05")) == ChallengeOutcome::WrongAirport);
    CHECK(failed(landed("KOTH", "23")) == ChallengeOutcome::WrongRunway);
    LandingScore off = landed("KOTH", "05");
    off.contact.onRunway = false;
    CHECK(failed(off) == ChallengeOutcome::OffRunway);
    CHECK(judged(c, landed("KOTH", "05"), 360).outcome == ChallengeOutcome::Passed);
    CHECK(failed(landed("KOTH", "05"), 360.5) == ChallengeOutcome::TooSlow);
    LandingScore crash = landed("KOTH", "05");
    crash.crashed = true;
    CHECK(failed(crash, 1000) == ChallengeOutcome::Crashed);
}

TEST_CASE("app: a tour is judged at its last airport") {
    Challenge c = parsed(kGood);
    c.landAirport.clear();
    c.landRunway.clear();
    c.minAirports = 3;
    c.maxMinutes = 0;
    ChallengeRun run;
    CHECK_FALSE(run.active());
    run.onContact(landed("KAAA", "09"), 10);  // not begun: nothing happens
    run.begin(c);
    CHECK(run.active());
    CHECK(run.challenge().minAirports == 3);
    const auto land = [&](const char* airport) {
        run.onContact(landed(airport, "09"), 100);
        return run.judge(landed(airport, "09"));
    };
    CHECK(land("KAAA").outcome == ChallengeOutcome::InProgress);
    const ChallengeResult again = land("KAAA");  // a bounce, or the same airport later
    CHECK(again.outcome == ChallengeOutcome::InProgress);
    CHECK(again.airports == 1);
    CHECK(land("KBBB").airports == 2);
    const ChallengeResult done = land("KCCC");
    CHECK(done.outcome == ChallengeOutcome::Passed);
    CHECK(done.airports == 3);

    run.begin(c);  // a new flight starts from nothing
    CHECK(land("KAAA").airports == 1);
    run.stop();
    CHECK_FALSE(run.active());
}

TEST_CASE("app: medals at their limits") {
    const Challenge c = parsed(kGood);  // 60 75 85
    CHECK(medalFor(c, 100) == Medal::Gold);
    CHECK(medalFor(c, 85) == Medal::Gold);
    CHECK(medalFor(c, 84) == Medal::Silver);
    CHECK(medalFor(c, 75) == Medal::Silver);
    CHECK(medalFor(c, 74) == Medal::Bronze);
    CHECK(medalFor(c, 60) == Medal::Bronze);
    CHECK(medalFor(c, 59) == Medal::None);
}

TEST_CASE("app: the score of a touchdown zone challenge is that part alone") {
    Challenge c = parsed(kGood);
    LandingScore l = landed("KOTH", "05", 40);
    l.points[static_cast<int>(LandingPart::TouchdownZone)] = 17;
    CHECK(challengeScore(c, l) == 40);
    c.measure = ChallengeMeasure::TouchdownZone;
    CHECK(challengeScore(c, l) == 85);
    CHECK(judged(c, l).medal == Medal::Gold);
}

// ---- results --------------------------------------------------------------------------------------

TEST_CASE("app: the best result is kept when a later try is worse") {
    const std::string dir = tmpDir("results");
    const std::string path = dir + "/challenges.csv";
    CHECK(readChallengeResults(path).empty());

    ChallengeNews n = recordChallenge(path, "a", passed(70, Medal::Bronze), "2026-01-01");
    CHECK(n.before.tries == 0);
    CHECK(n.now.tries == 1);
    CHECK(n.newBest);
    CHECK(n.newMedal);
    CHECK(read(path) == "id,best_score,medal,tries,date\na,70,bronze,1,2026-01-01\n");

    n = recordChallenge(path, "a", passed(65, Medal::Bronze), "2026-01-02");
    CHECK_FALSE(n.newBest);
    CHECK_FALSE(n.newMedal);
    CHECK(n.now.score == 70);
    CHECK(n.now.tries == 2);
    CHECK(n.now.date == "2026-01-01");

    n = recordChallenge(path, "a", {ChallengeOutcome::Crashed}, "2026-01-03");
    CHECK_FALSE(n.newBest);
    CHECK(n.now.score == 70);
    CHECK(n.now.medal == Medal::Bronze);
    CHECK(n.now.tries == 3);

    n = recordChallenge(path, "a", passed(90, Medal::Gold), "2026-01-04");
    CHECK(n.newBest);
    CHECK(n.newMedal);
    CHECK(n.before.score == 70);
    CHECK(n.before.medal == Medal::Bronze);
    CHECK(n.now.date == "2026-01-04");

    // Never passed: no score, the date of the last try. Other rows stay.
    n = recordChallenge(path, "b", {ChallengeOutcome::OffRunway}, "2026-01-05");
    n = recordChallenge(path, "b", {ChallengeOutcome::TooSlow}, "2026-01-06");
    CHECK_FALSE(n.newBest);
    CHECK_FALSE(n.newMedal);
    CHECK(read(path) ==
          "id,best_score,medal,tries,date\na,90,gold,4,2026-01-04\nb,-,none,2,2026-01-06\n");
    const std::vector<ChallengeBest> rows = readChallengeResults(path);
    REQUIRE(findChallengeBest(rows, "b"));
    CHECK(findChallengeBest(rows, "b")->score == -1);
    CHECK_FALSE(findChallengeBest(rows, "c"));
    std::filesystem::remove_all(dir);
}

TEST_CASE("app: a broken results file is replaced and not fatal") {
    const std::string dir = tmpDir("broken");
    const std::string path = dir + "/challenges.csv";
    for (const std::string& junk :
         {std::string("this is not a table\n"), std::string("\x00\xff\x7f,\n\x01,,,,\n", 12),
          std::string("id,best_score,medal,tries,date\nx,92,go"),
          std::string("x,101,gold,1,d\nx,50,tin,1,d\nx,50,gold,0,d\nX,50,gold,1,d\nx,5a,gold,1,d\n"
                      "x,50,gold,1\nx,50,gold,1,d,more\n")}) {
        CAPTURE(junk);
        write(path, junk);
        CHECK(readChallengeResults(path).empty());
        recordChallenge(path, "a", passed(70, Medal::Bronze), "2026-01-01");
        CHECK(read(path) == "id,best_score,medal,tries,date\na,70,bronze,1,2026-01-01\n");
    }
    // A wrong header and Windows line ends keep the good rows; a second row of an id counts only
    // when it is better.
    write(path, "name,score\r\nother,80,silver,2,2026-01-01\r\n,,,,\r\nother,70,bronze,9,d\r\n"
                "two,-,none,1,d\r\ntwo,60,bronze,2,e\r\n");
    std::vector<ChallengeBest> rows = readChallengeResults(path);
    REQUIRE(rows.size() == 2);
    CHECK(rows[0].score == 80);
    CHECK(rows[0].tries == 2);
    CHECK(rows[1].score == 60);
    recordChallenge(path, "a", passed(70, Medal::Bronze), "2026-01-02");
    rows = readChallengeResults(path);
    REQUIRE(rows.size() == 3);
    CHECK(findChallengeBest(rows, "other")->medal == Medal::Silver);

    // Nowhere to write: the news is still told.
    for (const std::string& nowhere : {dir + "/no/such/folder.csv", std::string()}) {
        const ChallengeNews n =
            recordChallenge(nowhere, "a", passed(70, Medal::Bronze), "2026-01-01");
        CHECK(n.newMedal);
        CHECK(n.now.tries == 1);
    }
    CHECK_FALSE(fileExists(".tmp"));
    std::filesystem::remove_all(dir);
}

// ---- words ----------------------------------------------------------------------------------------

TEST_CASE("app: the words of a challenge") {
    CHECK(std::string(medalLabel(Medal::None)) == "NO MEDAL");
    CHECK(std::string(medalLabel(Medal::Bronze)) == "BRONZE");
    CHECK(std::string(medalLabel(Medal::Silver)) == "SILVER");
    CHECK(std::string(medalLabel(Medal::Gold)) == "GOLD");
    CHECK(std::string(challengeSkillLabel(ChallengeSkill::Landing)) == "LANDING");
    CHECK(std::string(challengeSkillLabel(ChallengeSkill::Crosswind)) == "CROSSWIND");
    CHECK(std::string(challengeSkillLabel(ChallengeSkill::Instrument)) == "INSTRUMENT");
    CHECK(std::string(challengeSkillLabel(ChallengeSkill::Night)) == "NIGHT");
    CHECK(std::string(challengeSkillLabel(ChallengeSkill::Glide)) == "ENGINE-OUT GLIDE");
    CHECK(std::string(challengeSkillLabel(ChallengeSkill::ShortField)) == "SHORT FIELD");

    Challenge c = parsed(kGood);
    CHECK(challengeGoalText(c) == "LAND AT KOTH 05");
    c.landRunway.clear();
    CHECK(challengeGoalText(c) == "LAND AT KOTH");
    c.minAirports = 3;
    CHECK(challengeGoalText(c) == "3 AIRPORTS, LAST KOTH");
    c.landAirport = "K7S3X";
    c.landRunway = "16R";
    CHECK(challengeGoalText(c).size() <= 31);
    c.landAirport.clear();
    c.landRunway.clear();
    CHECK(challengeGoalText(c) == "LAND AT 3 AIRPORTS");
}

TEST_CASE("app: the debrief's medal line") {
    const Challenge base = parsed(kGood);  // 60 75 85
    const auto verdict = [&](ChallengeResult r, bool newMedal = false,
                             const Challenge* of = nullptr) {
        ChallengeDebrief d{of ? *of : base, r, {}};
        d.news.newMedal = newMedal;
        const std::string v = challengeVerdict(d);
        CHECK(v.size() <= 50);
        return v;
    };
    CHECK(verdict(passed(90, Medal::Gold), true) == "NEW MEDAL: GOLD");
    CHECK(verdict(passed(65, Medal::Bronze), true) == "NEW MEDAL: BRONZE   SILVER FROM 75");
    CHECK(verdict(passed(90, Medal::Gold)) == "GOLD MEDAL");
    CHECK(verdict(passed(80, Medal::Silver)) == "SILVER MEDAL   GOLD FROM 85");
    CHECK(verdict(passed(30, Medal::None)) == "NO MEDAL   BRONZE FROM 60");
    CHECK(verdict({ChallengeOutcome::Crashed}) == "NO MEDAL: YOU CRASHED");
    CHECK(verdict({ChallengeOutcome::OffRunway}) == "NO MEDAL: OFF THE RUNWAY");
    CHECK(verdict({ChallengeOutcome::WrongAirport}) == "NO MEDAL: LAND AT KOTH 05");
    CHECK(verdict({ChallengeOutcome::WrongRunway}) == "NO MEDAL: LAND AT KOTH 05");
    CHECK(verdict({ChallengeOutcome::TooSlow}) == "NO MEDAL: OVER 6 MINUTES");

    Challenge zone = base;
    zone.measure = ChallengeMeasure::TouchdownZone;
    CHECK(verdict(passed(85, Medal::Gold), false, &zone) == "ZONE 85: GOLD MEDAL");
    zone.gold = 100;
    zone.silver = 99;
    zone.bronze = 98;
    CHECK(verdict(passed(98, Medal::Bronze), true, &zone) ==
          "ZONE 98: NEW MEDAL: BRONZE   SILVER FROM 99");
    CHECK(verdict({ChallengeOutcome::Crashed}, false, &zone) == "NO MEDAL: YOU CRASHED");
}

// ---- RANDOM LANDING -------------------------------------------------------------------------------

TEST_CASE("app: the landing distance covers every aircraft's measured one") {
    // tests/fleet/README.md, "Landing distance from the threshold, ft".
    const std::pair<const char*, float> measured[] = {
        {"c172p", 1801}, {"c310", 1845},  {"global5000", 2986}, {"737", 3141},  {"B747", 3317},
        {"A320", 4670},  {"787-8", 5100}, {"MD11", 2850},       {"c182", 1660}, {"pa28", 2330}};
    const Paths paths = Paths::resolve({});
    int profiles = 0;
    for (const auto& de : std::filesystem::directory_iterator(paths.asset("assets/aircraft")))
        profiles += de.path().extension() == ".ini" ? 1 : 0;
    CHECK(profiles == static_cast<int>(std::size(measured)));
    for (const auto& [id, distFt] : measured) {
        CAPTURE(id);
        AircraftProfile p;
        std::string error;
        REQUIRE_MESSAGE(loadAircraftProfile(
                            paths.asset(std::string("assets/aircraft/") + id + ".ini"), p, error),
                        error);
        CHECK(landingDistanceFt(p) >= distFt);
        CHECK(landingDistanceFt(p) < 2.2f * distFt);
    }
    AircraftProfile none, slow;
    none.vrefKt = 70;
    slow.vs0Kt = 50;
    CHECK(landingDistanceFt(AircraftProfile{}) == landingDistanceFt(none));
    none.vrefKt = 65;
    CHECK(landingDistanceFt(slow) == doctest::Approx(landingDistanceFt(none)));
}

TEST_CASE("app: a random landing takes hard surveyed runways that are long enough and near") {
    ListDb db;
    Runway soft = strip("18", 8000), rough = strip("27", 8000), displaced = strip("36", 3500);
    soft.hard = false;
    rough.approxGeometry = true;
    displaced.displacedFt = 600;
    db.airports = {field("KAAA", 45.1, -122.0, {strip("09", 3000), strip("05", 2999), soft, rough}),
                   field("KBBB", 45.2, -122.0, {strip("16", 5000), strip("34", 5000), displaced}),
                   field("KSFT", 45.3, -122.0, {soft, rough, displaced}),
                   field("KNEA", 47.4, -122.0, {strip("09", 5000)}),   // 144 NM
                   field("KFAR", 47.6, -122.0, {strip("09", 5000)})};  // 156 NM
    CHECK(picks(db) == std::set<std::string>{"KAAA 09", "KBBB 16", "KBBB 34", "KNEA 09"});
    CHECK(picks(db, "", {}, 2900).count("KSFT 36") == 1);
    CHECK(picks(db, "KNEA") == std::set<std::string>{"KAAA 09", "KBBB 16", "KBBB 34"});
    for (std::uint32_t seed = 0; seed < 20; ++seed) CHECK(pick(db, seed) == pick(db, seed));
    CHECK(pick(db, 1, "", {}, 20000).empty());
}

TEST_CASE("app: a random landing falls back to the airport it left, then to XTST") {
    ListDb db;
    db.airports = {field("XTST", 45.0, -122.0, {strip("27", 10000)}),
                   field("KHOM", 45.1, -122.0, {strip("09", 5000)}),
                   field("KBBB", 45.2, -122.0, {strip("16", 5000)})};
    CHECK(picks(db, "KHOM") == std::set<std::string>{"KBBB 16"});
    db.airports.pop_back();
    CHECK(picks(db, "KHOM") == std::set<std::string>{"KHOM 09"});
    db.airports.pop_back();
    CHECK(picks(db, "KHOM") == std::set<std::string>{"XTST 27"});
    db.airports.clear();
    CHECK(pick(db, 1).empty());
}

TEST_CASE("app: a random landing needs a final clear of the terrain") {
    ListDb db;  // both land to the east: the final is west of the threshold
    db.airports = {field("KAAA", 45.0, -122.0, {strip("09", 5000)}),
                   field("KBBB", 45.5, -122.0, {strip("09", 5000)})};
    // Ground `elevFt` high between nearNm and farNm on the final of KAAA, else sea level.
    const auto hill = [](float elevFt, double nearNm, double farNm) {
        return GroundElevFn([=](double latDeg, double lonDeg) -> std::optional<float> {
            const double distNm = mToNm(greatCircleDistM(45.0, -122.0, latDeg, lonDeg));
            return latDeg < 45.25 && distNm > nearNm && distNm < farNm ? elevFt : 0.0f;
        });
    };
    const std::set<std::string> both{"KAAA 09", "KBBB 09"}, onlyB{"KBBB 09"};
    CHECK(picks(db, "", hill(0, 0, 10)) == both);
    // At 2 NM the path is 687 ft above the threshold (100 ft) and keeps half of that.
    CHECK(picks(db, "", hill(100 + 343, 1.9, 2.1)) == both);
    CHECK(picks(db, "", hill(100 + 345, 1.9, 2.1)) == onlyB);
    // At 5 NM it is 1,642 ft up and keeps 500 ft.
    CHECK(picks(db, "", hill(100 + 1141, 4.9, 5.1)) == both);
    CHECK(picks(db, "", hill(100 + 1143, 4.9, 5.1)) == onlyB);
    CHECK(picks(db, "", hill(9000, 5.1, 10)) == both);

    const GroundElevFn noData = [](double latDeg, double) -> std::optional<float> {
        if (latDeg < 45.25) return std::nullopt;
        return 0.0f;
    };
    CHECK(picks(db, "", noData) == onlyB);
    CHECK(picks(db, "KBBB", noData) == onlyB);  // nothing else passes
    CHECK(pick(db, 1, "", [](double, double) { return std::optional<float>(); }).empty());
}

// ---- flown ----------------------------------------------------------------------------------------

namespace {

// The fixture flown through FlightSession as the app does it, with `inputs` added to its script.
struct FlownChallenge {
    test::SimFixture f;
    std::string dir;
    std::string log, results, resume;
    FlightSession session;

    explicit FlownChallenge(const std::string& dirName)
        : dir(dirName), log(dir + "/flightlog.csv"), results(dir + "/challenges.csv"),
          resume(dir + "/resume.ini"),
          session(f.sim, f.nav, {log, dir + "/open.csv", resume, dir + "/resume_plan.fms"}) {
        session.setChallenges(
            [](const std::string& id, Challenge& out) {
                std::string error;
                return loadChallenge(fixturePath(), out, error) && out.id == id;
            },
            results);
    }
    void start(const std::string& inputs = "") {
        Challenge c;
        std::string error;
        REQUIRE_MESSAGE(loadChallenge(fixturePath(), c, error), error);
        Scenario s = c.scenario;
        if (!inputs.empty()) {
            Scenario added;
            REQUIRE_MESSAGE(parseScenario("[inputs]\n" + inputs, added, error), error);
            s.inputs = added.inputs;
        }
        session.beforeStart();
        REQUIRE_MESSAGE(f.sim.init(s, "", error), error);
        session.started();
    }
    // Until the debrief is due.
    bool fly(double maxS = 120) {
        const long steps = static_cast<long>(maxS * kSimHz);
        for (long i = 0; i < steps; ++i) {
            f.sim.stepOnce();
            session.frame(false, false);
            if (session.landing().debriefDue(f.sim.aircraft(), 1.0 / kSimHz)) return true;
        }
        return false;
    }
};

}  // namespace

TEST_CASE("sim: a challenge at XTST is flown to a medal") {
    const std::string dir = tmpDir("flown");
    FlownChallenge c(dir);
    c.start();
    REQUIRE(c.session.challenge().active());
    CHECK(c.session.challenge().challenge().id == "xtst_hands_off");
    REQUIRE(c.fly());
    c.session.frame(true, false);  // a pause saves the resume file, which keeps the challenge
    CHECK(read(c.resume).find("challenge = xtst_hands_off\n") != std::string::npos);

    const ChallengeDebrief d = c.session.finishChallenge();
    CHECK(d.result.outcome == ChallengeOutcome::Passed);
    CHECK(d.result.medal == Medal::Silver);
    CHECK(d.result.score == c.session.landing().last()->total);
    CHECK(d.news.newBest);
    CHECK(d.news.newMedal);
    CHECK_FALSE(c.session.challenge().active());
    CHECK_FALSE(fileExists(c.resume));
    std::vector<ChallengeBest> rows = readChallengeResults(c.results);
    REQUIRE(rows.size() == 1);
    CHECK(rows[0].id == "xtst_hands_off");
    CHECK(rows[0].score == d.result.score);
    CHECK(rows[0].medal == Medal::Silver);
    CHECK(rows[0].tries == 1);
    CHECK(rows[0].date.size() == 10);
    c.session.quit();
    CHECK_FALSE(fileExists(c.resume));
    std::vector<FlightLogEntry> flights = readFlightLog(c.log);
    REQUIRE(flights.size() == 1);
    CHECK(flights[0].score == d.result.score);
    CHECK(flights[0].outcome == "LANDED");

    // Again, into the ground: the medal stays.
    c.start("1.0 = elevator -0.6\n");
    REQUIRE(c.fly());
    const ChallengeDebrief crash = c.session.finishChallenge();
    CHECK(crash.result.outcome == ChallengeOutcome::Crashed);
    CHECK_FALSE(crash.news.newBest);
    CHECK_FALSE(crash.news.newMedal);
    CHECK(crash.news.now.medal == Medal::Silver);
    CHECK_FALSE(fileExists(c.resume));
    rows = readChallengeResults(c.results);
    REQUIRE(rows.size() == 1);
    CHECK(rows[0].score == d.result.score);
    CHECK(rows[0].medal == Medal::Silver);
    CHECK(rows[0].tries == 2);
    c.session.quit();
    CHECK(readFlightLog(c.log).size() == 2);
    std::filesystem::remove_all(dir);
}

TEST_CASE("sim: an unknown challenge id flies as a normal flight") {
    test::SimFixture f;
    REQUIRE_MESSAGE(f.initText("[scenario]\nstart = final\nchallenge = gone\n"), f.error);
    FlightSession session(f.sim, f.nav, {});
    session.started();  // without setChallenges
    CHECK_FALSE(session.challenge().active());
    int asked = 0;
    session.setChallenges(
        [&](const std::string& id, Challenge&) {
            asked += id == "gone" ? 1 : 0;
            return false;
        },
        "");
    session.started();
    CHECK(asked == 1);
    CHECK_FALSE(session.challenge().active());
    CHECK(session.entry().depAirport == "XTST");
}

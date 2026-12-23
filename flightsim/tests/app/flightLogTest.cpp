// U2: flight log. The recorder over synthetic state sequences, the CSV file, the open-flight
// recovery and the arrival lookup. No simulation, no data pack.
#include <doctest/doctest.h>

#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>

#include "app/FlightLog.h"
#include "app/LandingScore.h"
#include "app/Scenario.h"
#include "core/Geo.h"
#include "core/Paths.h"
#include "core/SyntheticNavDb.h"
#include "core/Units.h"

using namespace fsim;

namespace {

std::string tempPath(const char* leaf) {
    const std::string dir = "flightlog_test";
    makeDirs(dir);
    const std::string p = dir + "/" + leaf;
    std::remove(p.c_str());
    return p;
}

Scenario xtstScenario() {
    Scenario sc;
    sc.aircraftId = "c172p";
    sc.airportIdent = "XTST";
    sc.runwayIdent = "27";
    sc.startKind = "runway";
    sc.planPath = "assets/plans/XTST-lnav.fms";
    return sc;
}

AircraftState ground(double simS, float gsKt = 0, float fuel = 200) {
    AircraftState s;
    s.valid = true;
    s.simTimeS = simS;
    s.wowAny = s.wowAll = true;
    s.gsKt = gsKt;
    s.altMslFt = 2000;
    s.fuelTotalLbs = fuel;
    s.latDeg = SyntheticNavDb::kLatDeg;
    s.lonDeg = SyntheticNavDb::kLonDeg;
    return s;
}

AircraftState air(double simS, double altFt, float vsFpm = 0, float gsKt = 100, float fuel = 200) {
    AircraftState s = ground(simS, gsKt, fuel);
    s.wowAny = s.wowAll = false;
    s.altMslFt = altFt;
    s.vsFpm = vsFpm;
    return s;
}

// Steps the recorder through `seconds` of a constant state at 10 Hz.
void hold(FlightRecorder& r, AircraftState s, double& t, double seconds, bool paused = false) {
    for (int i = 0; i < static_cast<int>(seconds * 10 + 0.5); ++i) {
        if (!paused) t += 0.1;
        s.simTimeS = t;
        r.update(s, 0.1, paused);
    }
}

}  // namespace

TEST_CASE("app: flight log records a takeoff, a flight and a landing") {
    FlightRecorder r;
    double t = 0;
    r.begin(xtstScenario(), "c172p", "2026-11-07T14:02:00Z", ground(0));
    CHECK(r.active());
    hold(r, ground(0, 40, 199), t, 20);            // takeoff roll: 20 s at 40 kt
    hold(r, air(0, 3000, 500, 100, 190), t, 600);  // 10 min airborne at 100 kt
    hold(r, air(0, 2010, -420, 70, 185), t, 5);    // short final, 420 fpm down
    hold(r, ground(0, 50, 185), t, 30);            // touchdown and rollout
    hold(r, ground(0, 0, 185), t, 10);             // stopped
    const FlightLogEntry e = r.end(FlightEnd::NewFlight);
    CHECK_FALSE(r.active());
    CHECK(e.outcome == "LANDED");
    CHECK(e.landings == 1);
    CHECK(e.touchdownFpm == doctest::Approx(420));
    CHECK(e.flightS == doctest::Approx(665).epsilon(0.001));
    CHECK(e.airborneS == doctest::Approx(605).epsilon(0.001));
    CHECK(e.distNm ==
          doctest::Approx((20 * 40 + 600 * 100 + 5 * 70 + 30 * 50) / 3600.0).epsilon(0.002));
    CHECK(e.maxAltFt == doctest::Approx(3000));
    CHECK(e.fuelStartLbs == doctest::Approx(200));
    CHECK(e.fuelUsedLbs() == doctest::Approx(15));
    CHECK(e.depAirport == "XTST");
    CHECK(e.depRunway == "27");
    CHECK(e.plan == "XTST-lnav.fms");
    CHECK(e.approach == "-");
}

TEST_CASE("app: flight log counts a bounced landing once, and a takeoff hop not at all") {
    FlightRecorder r;
    double t = 0;
    r.begin(xtstScenario(), "c172p", "2026-11-07T14:02:00Z", air(0, 2100, -300));
    hold(r, air(0, 2050, -600), t, 10);
    hold(r, ground(0, 60), t, 0.5);          // touchdown, 600 fpm
    hold(r, air(0, 2003, 200, 58), t, 1.5);  // bounce: 1.5 s in the air
    hold(r, ground(0, 50), t, 20);           // down again: the same landing
    CHECK(r.entry().landings == 1);
    CHECK(r.entry().touchdownFpm == doctest::Approx(600));
    // A takeoff that skips once on the roll is not a landing either.
    hold(r, air(0, 2002, 100, 60), t, 1.0);
    hold(r, ground(0, 61), t, 1.0);
    hold(r, air(0, 2100, 500, 70), t, 30);
    CHECK(r.entry().landings == 1);
    CHECK(r.end(FlightEnd::Quit).outcome == "IN FLIGHT");  // QUIT while airborne
}

TEST_CASE("app: flight log outcomes: crash, never airborne, pause excluded, checkpoints") {
    FlightRecorder r;
    double t = 0;
    r.begin(xtstScenario(), "c172p", "2026-11-07T14:02:00Z", air(0, 2500));
    hold(r, air(0, 2400, -900), t, 30);
    AircraftState crash = ground(t, 80);
    crash.crashed = true;
    std::strncpy(crash.crashReason, "terrain impact", sizeof crash.crashReason - 1);
    r.update(crash, 0.1, false);
    CHECK(r.end(FlightEnd::Crash).outcome == "CRASHED: TERRAIN IMPACT");

    FlightRecorder g;
    t = 0;
    g.begin(xtstScenario(), "c172p", "2026-11-07T15:00:00Z", ground(0));
    hold(g, ground(0, 10), t, 30);
    hold(g, ground(0, 10), t, 120, true);  // two minutes in the pause menu
    const FlightLogEntry e = g.end(FlightEnd::NewFlight);
    CHECK(e.outcome == "ON GROUND");
    CHECK(e.flightS == doctest::Approx(30).epsilon(0.001));
    CHECK(e.landings == 0);

    // The open-flight file is due every 60 s of flight and at each touchdown.
    FlightRecorder c;
    t = 0;
    c.begin(xtstScenario(), "c172p", "2026-11-07T16:00:00Z", air(0, 3000));
    hold(c, air(0, 3000), t, 59);
    CHECK_FALSE(c.checkpointDue());
    hold(c, air(0, 3000), t, 1.5);
    CHECK(c.checkpointDue());
    c.checkpointDone();
    CHECK_FALSE(c.checkpointDue());
    hold(c, air(0, 2010, -300), t, 10);
    hold(c, ground(0, 50), t, 0.2);
    CHECK(c.checkpointDue());  // touchdown
}

TEST_CASE("app: flight log CSV round trip, damaged lines skipped, newest first") {
    const std::string path = tempPath("flightlog.csv");
    FlightLogEntry a;
    a.startUtc = "2026-11-07T14:02:00Z";
    a.aircraftId = "c172p";
    a.depAirport = "KPDX";
    a.depRunway = "28L";
    a.startKind = "runway";
    a.plan = "KPDX,KOTH.fms";  // a comma in a name becomes a space
    a.arrAirport = "KOTH";
    a.arrRunway = "04";
    a.flightS = 4320;
    a.airborneS = 4100;
    a.distNm = 160.4;
    a.maxAltFt = 8020;
    a.landings = 1;
    a.touchdownFpm = 210;
    a.fuelStartLbs = 240;
    a.fuelEndLbs = 170;
    a.outcome = "LANDED";
    REQUIRE(appendFlightLog(path, a));
    {
        std::ofstream f(path, std::ios::app);
        f << "this,is,not,a,flight\n"
          << "2026-11-07T15:00:00Z,c172p,KPDX\n";  // damaged
    }
    FlightLogEntry b = a;
    b.startUtc = "2026-11-08T09:30:00Z";
    b.outcome = "CRASHED: TERRAIN";
    b.landings = 0;
    REQUIRE(appendFlightLog(path, b));

    std::ifstream in(path);
    std::string first;
    std::getline(in, first);
    CHECK(first == flightLogHeader());  // one header, written with the first row

    const std::vector<FlightLogEntry> got = readFlightLog(path);
    REQUIRE(got.size() == 2);
    CHECK(got[0].startUtc == b.startUtc);  // newest first
    CHECK(got[0].outcome == "CRASHED: TERRAIN");
    const FlightLogEntry& g = got[1];
    CHECK(g.plan == "KPDX KOTH.fms");
    CHECK(g.arrRunway == "04");
    CHECK(g.flightS == doctest::Approx(4320));
    CHECK(g.distNm == doctest::Approx(160.4));
    CHECK(g.landings == 1);
    CHECK(g.fuelUsedLbs() == doctest::Approx(70));
    CHECK(flightLogListLine(g) == "11-07 14:02  C172P  KPDX 28L > KOTH 04  1:12  LANDED");
    CHECK(readFlightLog(path, 1).size() == 1);
    CHECK(readFlightLog(tempPath("missing.csv")).empty());  // a missing file is not an error
}

TEST_CASE("app: a flight the game did not close is recovered as GAME CLOSED") {
    const std::string log = tempPath("recover_log.csv");
    const std::string open = tempPath("recover_open.csv");
    CHECK_FALSE(recoverOpenFlight(open, log));  // nothing to recover
    FlightRecorder r;
    double t = 0;
    r.begin(xtstScenario(), "c172p", "2026-11-08T10:00:00Z", air(0, 4000));
    hold(r, air(0, 4500, 0, 110), t, 61);
    FlightLogEntry e = r.entry();
    e.outcome = "IN FLIGHT";
    REQUIRE(writeOpenFlight(open, e));
    CHECK(fileExists(open));
    CHECK(recoverOpenFlight(open, log));
    CHECK_FALSE(fileExists(open));
    const std::vector<FlightLogEntry> got = readFlightLog(log);
    REQUIRE(got.size() == 1);
    CHECK(got[0].outcome == "GAME CLOSED");
    CHECK(got[0].maxAltFt == doctest::Approx(4500));
    CHECK(got[0].flightS == doctest::Approx(61).epsilon(0.01));
}

TEST_CASE("app: the arrival is the runway nearest the last touchdown, within 2 NM") {
    SyntheticNavDb db;
    const Runway* r27 = findRunway(*db.findAirport("XTST"), "27");
    REQUIRE(r27);
    FlightLogEntry e;
    e.landings = 1;
    double lat = 0, lon = 0;  // 300 m past the 27 threshold, 5 m right of the centerline
    destinationPoint(r27->thrLatDeg, r27->thrLonDeg, degToRad(r27->headingTrueDeg), 300.0, lat,
                     lon);
    fillArrival(e, lat, lon, db);
    CHECK(e.arrAirport == "XTST");
    CHECK(e.arrRunway == "27");
    FlightLogEntry far;
    far.landings = 1;
    fillArrival(far, SyntheticNavDb::kLatDeg + 0.2, SyntheticNavDb::kLonDeg, db);  // 12 NM north
    CHECK(far.arrAirport == "-");
    FlightLogEntry none;  // never landed
    fillArrival(none, lat, lon, db);
    CHECK(none.arrAirport == "-");
}

// ---- U1: the landing score columns ----------------------------------------------------------------

namespace {

// A file as 1.4 wrote it.
const char* kOldHeader =
    "start_utc,aircraft,dep_airport,dep_runway,start,plan,approach,arr_airport,arr_runway,"
    "flight_s,airborne_s,dist_nm,max_alt_ft,landings,touchdown_fpm,fuel_start_lbs,fuel_end_lbs,"
    "fuel_used_lbs,outcome";
const char* kOldRow1 =
    "2026-12-20T18:04:11Z,c172p,KPDX,28L,runway,KPDX-KOTH.fms,I04,KOTH,04,4320,4100,160.4,8020,1,"
    "210,240,170,70,LANDED";
const char* kOldRow2 =
    "2026-12-22T09:30:02Z,737,XTST,27,final,-,-,-,-,62,62,2.1,2210,0,0,12000,11980,20,"
    "CRASHED: GEAR-UP LANDING";

FlightLogEntry scored(const char* startUtc, int score, const char* runway = "27",
                      const char* aircraft = "c172p") {
    FlightLogEntry e;
    e.startUtc = startUtc;
    e.aircraftId = aircraft;
    e.depAirport = "XTST";
    e.depRunway = "27";
    e.startKind = "final";
    e.arrAirport = "XTST";
    e.arrRunway = runway;
    e.landings = 1;
    e.score = score;
    e.grade = score >= 80 ? 'B' : 'D';
    e.tdDistFt = 1240.0f;
    e.tdOffsetM = -4.3f;
    e.tdIasKt = 66.0f;
    e.tdBankDeg = -2.0f;
    e.outcome = "LANDED";
    return e;
}

std::string fileText(const std::string& path) {
    std::string text;
    REQUIRE(readTextFile(path, text));
    return text;
}

}  // namespace

TEST_CASE("app: a flight log of 1.4 gets the new header once and keeps its rows") {
    const std::string newHeader = flightLogHeader();
    CHECK(newHeader ==
          std::string(kOldHeader) + ",score,grade,td_dist_ft,td_offset_m,td_ias_kt,td_bank_deg");
    for (const char* eol : {"\n", "\r\n"}) {
        const std::string path = tempPath("old_log.csv");
        const std::string rows = std::string(kOldRow1) + eol + kOldRow2 + eol;
        std::ofstream(path, std::ios::binary) << kOldHeader << eol << rows;
        REQUIRE(readFlightLog(path).size() == 2);

        const FlightLogEntry e = scored("2026-12-23T10:00:00Z", 84);
        REQUIRE(appendFlightLog(path, e));
        CHECK(fileText(path) == newHeader + "\n" + rows + flightLogRow(e) + "\n");
        CHECK_FALSE(fileExists(path + ".tmp"));
        std::vector<FlightLogEntry> got = readFlightLog(path);
        REQUIRE(got.size() == 3);
        CHECK(got[0].score == 84);
        CHECK(got[1].outcome == "CRASHED: GEAR-UP LANDING");
        CHECK(got[2].arrAirport == "KOTH");
        for (const FlightLogEntry* old : {&got[1], &got[2]}) {
            CHECK(old->score == -1);
            CHECK(old->grade == '-');
            CHECK_FALSE(old->tdDistFt);
            CHECK_FALSE(old->tdBankDeg);
        }

        const std::string before = fileText(path);
        const FlightLogEntry next = scored("2026-12-23T11:00:00Z", 62);
        REQUIRE(appendFlightLog(path, next));
        CHECK(fileText(path) == before + flightLogRow(next) + "\n");  // the header stays
    }
}

TEST_CASE("app: flight log score columns round trip, and an old row still parses") {
    const FlightLogEntry e = scored("2026-12-23T10:00:00Z", 84);
    const std::string row = flightLogRow(e);
    CHECK(row.substr(row.size() - 28) == ",LANDED,84,B,1240,-4.3,66,-2");
    FlightLogEntry got;
    REQUIRE(parseFlightLogRow(row, got));
    CHECK(got.score == 84);
    CHECK(got.grade == 'B');
    REQUIRE((got.tdDistFt && got.tdOffsetM && got.tdIasKt && got.tdBankDeg));
    CHECK(*got.tdDistFt == doctest::Approx(1240));
    CHECK(*got.tdOffsetM == doctest::Approx(-4.3));
    CHECK(*got.tdIasKt == doctest::Approx(66));
    CHECK(*got.tdBankDeg == doctest::Approx(-2));
    CHECK(flightLogRow(got) == row);

    FlightLogEntry none = e;
    none.score = -1;
    none.grade = '-';
    none.tdDistFt = none.tdOffsetM = none.tdIasKt = none.tdBankDeg = std::nullopt;
    const std::string bare = flightLogRow(none);
    CHECK(bare.substr(bare.size() - 19) == ",LANDED,-,-,-,-,-,-");
    REQUIRE(parseFlightLogRow(bare, got));
    CHECK(got.score == -1);
    CHECK_FALSE(got.tdOffsetM);

    // The log_row of a resume.ini written by 1.4, or its flightlog_open.csv.
    REQUIRE(parseFlightLogRow(kOldRow1, got));
    CHECK(got.score == -1);
    CHECK(got.landings == 1);
    CHECK_FALSE(parseFlightLogRow(std::string(kOldRow1) + ",84,B,x,-4.3,66,-2", got));
    CHECK_FALSE(parseFlightLogRow(std::string(kOldRow1) + ",many,B,-,-,-,-", got));
    CHECK_FALSE(parseFlightLogRow(std::string(kOldRow1) + ",84", got));
}

TEST_CASE("app: best landing score at this runway in this aircraft") {
    const std::string path = tempPath("best.csv");
    CHECK(bestLandingScore(path, "XTST", "27", "c172p") == -1);  // no file
    REQUIRE(appendFlightLog(path, scored("2026-12-23T10:00:00Z", 62)));
    REQUIRE(appendFlightLog(path, scored("2026-12-23T11:00:00Z", 84)));
    REQUIRE(appendFlightLog(path, scored("2026-12-23T12:00:00Z", 70)));
    REQUIRE(appendFlightLog(path, scored("2026-12-23T13:00:00Z", 99, "09")));
    REQUIRE(appendFlightLog(path, scored("2026-12-23T14:00:00Z", 98, "27", "737")));
    FlightLogEntry crash = scored("2026-12-23T15:00:00Z", 97);
    crash.grade = 'F';
    REQUIRE(appendFlightLog(path, crash));
    FlightLogEntry off = scored("2026-12-23T16:00:00Z", 96);
    off.tdDistFt = off.tdOffsetM = std::nullopt;
    REQUIRE(appendFlightLog(path, off));
    CHECK(bestLandingScore(path, "XTST", "27", "c172p") == 84);
    CHECK(bestLandingScore(path, "XTST", "09", "c172p") == 99);
    CHECK(bestLandingScore(path, "KPDX", "28L", "c172p") == -1);
}

TEST_CASE("app: the score goes into the log entry, with the runway under the wheels") {
    FlightLogEntry e = scored("2026-12-23T10:00:00Z", 10);
    e.arrRunway = "09";  // fillArrival past the half
    e.touchdownFpm = 80;
    LandingContact c;
    c.onRunway = true;
    c.airportIdent = "XTST";
    c.runwayIdent = "27";
    c.sinkFpm = 420;
    c.distFt = 6000;
    c.offsetM = 3;
    c.iasKt = 70;
    c.bankDeg = 1;
    c.runwayFt = 10000;
    c.widthM = 45;
    LandingScore l = scoreLanding(c, false);
    applyLanding(e, l);
    CHECK(e.score == l.total);
    CHECK(e.grade == l.grade);
    CHECK(e.arrRunway == "27");
    CHECK(e.touchdownFpm == doctest::Approx(420));
    CHECK(*e.tdDistFt == doctest::Approx(6000));
    CHECK(*e.tdOffsetM == doctest::Approx(3));
    CHECK(*e.tdIasKt == doctest::Approx(70));
    CHECK(*e.tdBankDeg == doctest::Approx(1));

    l.contact.onRunway = false;  // off the runway: the arrival stays, no touchdown point
    l.contact.sinkFpm = 500;
    applyLanding(e, l);
    CHECK(e.arrRunway == "27");
    CHECK(e.touchdownFpm == doctest::Approx(500));
    CHECK_FALSE(e.tdDistFt);
    CHECK_FALSE(e.tdOffsetM);
    REQUIRE((e.tdIasKt && e.tdBankDeg));  // measured at any contact
    CHECK(*e.tdIasKt == doctest::Approx(70));
    CHECK(*e.tdBankDeg == doctest::Approx(1));

    e.tdDistFt = 5.0f;
    LandingScore crash;  // a crash that was not measured
    crash.crashed = true;
    applyLanding(e, crash);
    CHECK(e.score == 0);
    CHECK(e.grade == 'F');
    CHECK(e.touchdownFpm == doctest::Approx(500));
    CHECK_FALSE(e.tdDistFt);
    CHECK_FALSE(e.tdIasKt);
    CHECK_FALSE(e.tdBankDeg);
}

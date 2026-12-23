// U1: the landing score. The points, the scorer over synthetic state sequences, the runway under the
// wheels, the screen text, and one real flight through FlightSession.
#include <doctest/doctest.h>

#include <cmath>
#include <cstring>
#include <filesystem>
#include <limits>
#include <string>
#include <vector>

#include "SimFixture.h"
#include "app/FlightLog.h"
#include "app/FlightSession.h"
#include "app/LandingScore.h"
#include "core/Geo.h"
#include "core/Paths.h"
#include "core/SyntheticNavDb.h"
#include "core/Units.h"

using namespace fsim;

namespace {

constexpr LandingPart kSink = LandingPart::SinkRate, kCenter = LandingPart::Centerline,
                      kZone = LandingPart::TouchdownZone, kSpeed = LandingPart::Speed,
                      kBankCrab = LandingPart::BankCrab;

// A perfect contact on a 10,000 x 150 ft runway.
LandingContact perfect(bool jet = false) {
    LandingContact c;
    c.onRunway = true;
    c.airportIdent = "XTST";
    c.runwayIdent = "27";
    c.sinkFpm = 100;
    c.iasKt = 65;
    c.vrefKt = 65;
    c.distFt = 1000;
    c.runwayFt = 10000;
    c.widthM = static_cast<float>(ftToM(150));
    c.jet = jet;
    return c;
}

int points(const LandingContact& c, LandingPart part) {
    return scoreLanding(c, false).points[static_cast<int>(part)];
}
int with(float LandingContact::*field, float value, LandingPart part, bool jet = false) {
    LandingContact c = perfect(jet);
    c.*field = value;
    return points(c, part);
}

// The point `distFt` past the threshold of an XTST runway, `offsetM` right of the centerline.
LatLon onXtst(const char* ident, double distFt, double offsetM = 0) {
    const SyntheticNavDb db;
    const Runway* r = findRunway(db.airport(), ident);
    const double headingRad = degToRad(r->headingTrueDeg);
    LatLon along, p;
    destinationPoint(r->thrLatDeg, r->thrLonDeg, headingRad, ftToM(distFt), along.latDeg,
                     along.lonDeg);
    destinationPoint(along.latDeg, along.lonDeg, headingRad + kPi / 2, offsetM, p.latDeg, p.lonDeg);
    return p;
}

AircraftProfile c172() {
    AircraftProfile p;
    p.id = "c172p";
    p.vrefKt = 65;
    p.refWeightLbs = 2300;
    return p;
}

// Drives a LandingScorer at 10 Hz over runway 27 of XTST.
struct Flight {
    SyntheticNavDb nav;
    LandingScorer scorer;
    AircraftState s;
    AircraftProfile profile = c172();

    explicit Flight(bool airborne = true) {
        s.valid = true;
        s.grossWeightLbs = 2300;
        s.headingTrueRad = s.trackTrueRad = static_cast<float>(degToRad(270));
        place(1000);
        setAir(100);
        if (!airborne) setGround(0);
        scorer.begin(profile, s);
    }
    void place(double distFt, double offsetM = 0) {
        const LatLon p = onXtst("27", distFt, offsetM);
        s.latDeg = p.latDeg;
        s.lonDeg = p.lonDeg;
    }
    void setAir(float sinkFpm) {
        s.wowAny = s.wowAll = false;
        s.vsFpm = -sinkFpm;
        s.iasKt = s.gsKt = 65;
    }
    void setGround(float gsKt) {
        s.wowAny = s.wowAll = true;
        s.vsFpm = 0;
        s.iasKt = s.gsKt = gsKt;
    }
    bool step(double dtS = 0.1) { return scorer.update(s, dtS, nav); }
    void steps(double seconds) {
        for (int i = 0; i < static_cast<int>(seconds * 10 + 0.5); ++i) step();
    }
    void fly(double seconds, float sinkFpm) {
        setAir(sinkFpm);
        steps(seconds);
    }
    void roll(double seconds, float gsKt = 40) {
        setGround(gsKt);
        steps(seconds);
    }
    void crash() {
        s.crashed = true;
        std::strncpy(s.crashReason, "hard landing", sizeof s.crashReason - 1);
        step(0.0);  // the model is frozen
    }
    // Times debriefDue returns true over `seconds` of the present state.
    int debriefs(double seconds, double frameDtS = 0.1) {
        int n = 0;
        for (int i = 0; i < static_cast<int>(seconds * 10 + 0.5); ++i)
            n += scorer.debriefDue(s, frameDtS) ? 1 : 0;
        return n;
    }
    const LandingScore& last() {
        REQUIRE(scorer.last());
        return *scorer.last();
    }
};

struct ListDb : SyntheticNavDb {
    Airport a;
    std::vector<const Airport*> nearestAirports(double, double, int, float) const override {
        return {&a};
    }
};

// A runway from `start`, `lengthFt` long, with the threshold displaced by `displacedFt`.
Runway testRunway(const char* ident, double headingTrueDeg, LatLon start, double lengthFt,
                  double displacedFt, float widthFt) {
    Runway r;
    r.ident = ident;
    r.headingTrueDeg = static_cast<float>(headingTrueDeg);
    r.startLatDeg = start.latDeg;
    r.startLonDeg = start.lonDeg;
    const double h = degToRad(headingTrueDeg);
    destinationPoint(start.latDeg, start.lonDeg, h, ftToM(displacedFt), r.thrLatDeg, r.thrLonDeg);
    destinationPoint(start.latDeg, start.lonDeg, h, ftToM(lengthFt), r.endLatDeg, r.endLonDeg);
    r.widthFt = widthFt;
    return r;
}

LatLon offsetFrom(LatLon p, double bearingDeg, double distFt) {
    LatLon out;
    destinationPoint(p.latDeg, p.lonDeg, degToRad(bearingDeg), ftToM(distFt), out.latDeg,
                     out.lonDeg);
    return out;
}

}  // namespace

// ---- points ---------------------------------------------------------------------------------------

TEST_CASE("app: landing sink rate points, light aircraft and jet") {
    CHECK(with(&LandingContact::sinkFpm, 0, kSink) == 40);
    CHECK(with(&LandingContact::sinkFpm, 150, kSink) == 40);
    CHECK(with(&LandingContact::sinkFpm, 375, kSink) == 20);
    CHECK(with(&LandingContact::sinkFpm, 600, kSink) == 0);
    CHECK(with(&LandingContact::sinkFpm, 900, kSink) == 0);
    CHECK(with(&LandingContact::sinkFpm, 250, kSink, true) == 40);
    CHECK(with(&LandingContact::sinkFpm, 525, kSink, true) == 20);
    CHECK(with(&LandingContact::sinkFpm, 800, kSink, true) == 0);
}

TEST_CASE("app: landing centerline points") {
    const float halfM = static_cast<float>(ftToM(75));
    CHECK(with(&LandingContact::offsetM, 2, kCenter) == 20);
    CHECK(with(&LandingContact::offsetM, -2, kCenter) == 20);
    CHECK(with(&LandingContact::offsetM, (2 + halfM) / 2, kCenter) == 10);
    CHECK(with(&LandingContact::offsetM, -(2 + halfM) / 2, kCenter) == 10);
    CHECK(with(&LandingContact::offsetM, halfM, kCenter) == 0);
}

TEST_CASE("app: landing touchdown zone points, long and short runways") {
    const auto zone = [](float distFt) { return with(&LandingContact::distFt, distFt, kZone); };
    CHECK(zone(-1) == 0);
    CHECK(zone(0) == 0);
    CHECK(zone(250) == 10);
    CHECK(zone(500) == 20);
    CHECK(zone(2000) == 20);
    CHECK(zone(3500) == 10);
    CHECK(zone(5000) == 0);
    CHECK(zone(8000) == 0);
    const auto shortZone = [](float distFt) {
        LandingContact c = perfect();
        c.runwayFt = 3000;
        c.distFt = distFt;
        return points(c, kZone);
    };
    CHECK(shortZone(-10) == 0);
    CHECK(shortZone(0) == 20);
    CHECK(shortZone(1000) == 20);
    CHECK(shortZone(1250) == 10);
    CHECK(shortZone(1500) == 0);
    CHECK(shortZone(2000) == 0);
}

TEST_CASE("app: landing speed, bank and crab points") {
    const auto speed = [](float iasKt) { return with(&LandingContact::iasKt, iasKt, kSpeed); };
    CHECK(speed(60) == 10);
    CHECK(speed(75) == 10);
    CHECK(speed(52.5f) == 5);
    CHECK(speed(82.5f) == 5);
    CHECK(speed(45) == 0);
    CHECK(speed(90) == 0);
    CHECK(with(&LandingContact::vrefKt, 0, kSpeed) == 10);

    const auto bankCrab = [](float bankDeg, float crabDeg) {
        LandingContact c = perfect();
        c.bankDeg = bankDeg;
        c.crabDeg = crabDeg;
        return points(c, kBankCrab);
    };
    CHECK(bankCrab(3, -3) == 10);
    CHECK(bankCrab(-10, 0) == 5);
    CHECK(bankCrab(0, 12) == 5);
    CHECK(bankCrab(10, 12) == 0);
    CHECK(bankCrab(6.5f, 0) == 8);  // 2.5 + 5, rounded as one part
    CHECK(bankCrab(6.5f, 7.5f) == 5);
}

TEST_CASE("app: landing total and grade") {
    const LandingScore greaser = scoreLanding(perfect(), false);
    CHECK(greaser.total == 100);
    CHECK(greaser.grade == 'A');
    CHECK(greaser.measured);
    CHECK_FALSE(greaser.crashed);
    for (bool jet : {false, true}) {
        LandingContact hard = perfect(jet);
        hard.sinkFpm = 700;
        CHECK(scoreLanding(hard, false).total < 70);  // not above D
    }
    LandingContact off = perfect();
    off.onRunway = false;
    const LandingScore missed = scoreLanding(off, false);
    CHECK(missed.points[static_cast<int>(kCenter)] == 0);
    CHECK(missed.points[static_cast<int>(kZone)] == 0);
    CHECK(missed.total == 59);
    CHECK(missed.grade == 'E');

    CHECK(landingGrade(100) == 'A');
    CHECK(landingGrade(90) == 'A');
    CHECK(landingGrade(89) == 'B');
    CHECK(landingGrade(80) == 'B');
    CHECK(landingGrade(79) == 'C');
    CHECK(landingGrade(70) == 'C');
    CHECK(landingGrade(69) == 'D');
    CHECK(landingGrade(60) == 'D');
    CHECK(landingGrade(59) == 'E');
    int sum = 0;
    for (int i = 0; i < kLandingPartCount; ++i)
        sum += landingMaxPoints(static_cast<LandingPart>(i));
    CHECK(sum == 100);
    CHECK(worstLandingPart(greaser) == kSink);  // a tie: the first
    CHECK(worstLandingPart(missed) == kCenter);
}

// ---- the scorer -----------------------------------------------------------------------------------

TEST_CASE("app: the scorer measures a landing") {
    Flight f;
    f.s.rollRad = static_cast<float>(degToRad(2));
    f.s.headingTrueRad = static_cast<float>(degToRad(275));
    f.fly(10, 200);
    CHECK_FALSE(f.scorer.last());
    CHECK_FALSE(f.scorer.consumeNews());
    f.place(1200, 4);
    f.setGround(60);
    CHECK(f.step());
    CHECK(f.scorer.consumeNews());
    CHECK_FALSE(f.scorer.consumeNews());
    f.roll(2);
    const LandingScore& l = f.last();
    CHECK(l.measured);
    CHECK_FALSE(l.bounced);
    CHECK_FALSE(l.crashed);
    CHECK(l.contact.sinkFpm == doctest::Approx(200));
    CHECK(l.contact.iasKt == doctest::Approx(65));  // the last frame in the air
    CHECK(l.contact.vrefKt == doctest::Approx(65));
    CHECK(l.contact.bankDeg == doctest::Approx(2));
    CHECK(l.contact.crabDeg == doctest::Approx(5));
    CHECK(l.contact.onRunway);
    CHECK(l.contact.airportIdent == "XTST");
    CHECK(l.contact.runwayIdent == "27");
    CHECK(l.contact.distFt == doctest::Approx(1200).epsilon(0.001));
    CHECK(l.contact.offsetM == doctest::Approx(4).epsilon(0.05));
    CHECK_FALSE(f.scorer.consumeNews());
}

TEST_CASE("app: the reference speed follows the weight, and no crab at walking pace") {
    Flight f;
    f.s.grossWeightLbs = 2300 * 1.21f;
    f.s.headingTrueRad = static_cast<float>(degToRad(300));
    f.setAir(100);
    f.s.gsKt = 3;
    f.steps(5);
    f.setGround(50);
    f.step();
    CHECK(f.last().contact.vrefKt == doctest::Approx(65 * 1.1));
    CHECK(f.last().contact.crabDeg == 0);
}

TEST_CASE("app: a bounce is one landing, scored on its hardest contact") {
    for (const bool hardFirst : {false, true}) {
        CAPTURE(hardFirst);
        Flight f;
        f.fly(5, hardFirst ? 500.0f : 200.0f);
        f.place(1000);
        f.roll(0.5);
        CHECK(f.scorer.consumeNews());
        f.fly(1.5, hardFirst ? 200.0f : 500.0f);
        f.place(1400, -3);
        f.roll(5);
        const LandingScore& l = f.last();
        CHECK(l.bounced);
        CHECK(l.contact.sinkFpm == doctest::Approx(500));
        // The whole contact: its place too.
        CHECK(l.contact.distFt == doctest::Approx(hardFirst ? 1000 : 1400).epsilon(0.001));
        CHECK(f.scorer.consumeNews());
    }
}

TEST_CASE("app: a short skip on the struts is not called a bounce") {
    Flight f;
    f.fly(5, 200);
    f.roll(0.5);
    f.fly(0.2, 300);
    f.roll(1);
    CHECK_FALSE(f.last().bounced);
    CHECK(f.last().contact.sinkFpm == doctest::Approx(300));  // the harder contact counts
    f.scorer.consumeNews();
    f.fly(0.2, 50);  // and a softer one changes nothing
    f.roll(1);
    CHECK_FALSE(f.scorer.consumeNews());
}

TEST_CASE("app: a hop on a takeoff roll is ignored, also after a touch-and-go") {
    Flight f(false);
    f.roll(10);
    f.fly(1, 400);
    f.roll(3);
    CHECK_FALSE(f.scorer.last());

    f.fly(10, 200);
    f.roll(5);  // a touch-and-go ...
    REQUIRE(f.scorer.last());
    f.scorer.consumeNews();
    f.fly(1, 500);  // ... with a hop on its takeoff roll
    f.roll(3);
    CHECK(f.last().contact.sinkFpm == doctest::Approx(200));
    CHECK_FALSE(f.last().bounced);
    CHECK_FALSE(f.scorer.consumeNews());
}

TEST_CASE("app: the landing after a touch-and-go gives the second score") {
    Flight f;
    f.fly(5, 500);
    f.roll(5);
    CHECK(f.last().contact.sinkFpm == doctest::Approx(500));
    f.scorer.consumeNews();
    f.fly(30, 120);
    f.roll(2);
    CHECK(f.last().contact.sinkFpm == doctest::Approx(120));
    CHECK(f.scorer.consumeNews());
}

TEST_CASE("app: paused time is not time in the air") {
    Flight f;
    for (int i = 0; i < 100; ++i) f.step(0.0);
    f.setGround(60);
    f.step();
    CHECK_FALSE(f.scorer.last());  // no time flown since the start
}

TEST_CASE("app: a crash is an F with no points") {
    const auto checkF = [](const LandingScore& l) {
        CHECK(l.crashed);
        CHECK(l.grade == 'F');
        CHECK(l.total == 0);
        for (int p : l.points) CHECK(p == 0);
    };
    SUBCASE("at touchdown") {
        Flight f;
        f.fly(5, 900);
        f.setGround(60);
        f.crash();
        checkF(f.last());
        CHECK(f.last().measured);
        CHECK(f.last().contact.sinkFpm == doctest::Approx(900));
        CHECK(f.last().contact.onRunway);
        CHECK(f.scorer.consumeNews());
        f.step(0.0);  // once
        CHECK_FALSE(f.scorer.consumeNews());
    }
    SUBCASE("gear up on a runway") {
        Flight f;
        f.fly(5, 300);
        f.crash();  // no wheel touches
        checkF(f.last());
        CHECK(f.last().measured);
        CHECK(f.last().contact.sinkFpm == doctest::Approx(300));
    }
    SUBCASE("in the air over a runway: nothing was measured") {
        Flight f;
        f.s.altAglFt = 3000;  // a midair collision
        f.fly(5, 300);
        f.crash();
        checkF(f.last());
        CHECK_FALSE(f.last().measured);
        CHECK_FALSE(f.last().contact.onRunway);
        CHECK(f.last().contact.runwayIdent.empty());
    }
    SUBCASE("belly down on a runway") {
        Flight f;
        f.s.altAglFt = 11;  // where the flight model calls a B747's gear-up landing
        f.fly(5, 300);
        f.crash();
        checkF(f.last());
        CHECK(f.last().measured);
        CHECK(f.last().contact.runwayIdent == "27");
    }
    SUBCASE("into terrain") {
        Flight f;
        f.s.latDeg += 0.1;
        f.fly(5, 1500);
        f.crash();
        checkF(f.last());
        CHECK_FALSE(f.last().measured);
    }
    SUBCASE("on the roll after a landing: the contact stays") {
        Flight f;
        f.fly(5, 200);
        f.place(1100);
        f.roll(5);
        f.place(5000, 40);
        f.crash();
        checkF(f.last());
        CHECK(f.last().measured);
        CHECK(f.last().contact.distFt == doctest::Approx(1100).epsilon(0.001));
    }
    SUBCASE("after a landing and another takeoff") {
        Flight f;
        f.fly(5, 200);
        f.roll(5);
        f.s.latDeg += 0.1;
        f.fly(20, 2000);
        f.crash();
        checkF(f.last());
        CHECK_FALSE(f.last().measured);
    }
    SUBCASE("on the ground without a landing") {
        Flight f(false);
        f.roll(5);
        f.crash();
        checkF(f.last());
        CHECK_FALSE(f.last().measured);
    }
}

// ---- when the debrief opens -----------------------------------------------------------------------

TEST_CASE("app: the debrief is due 2 s after stopping, once") {
    Flight f;
    f.fly(5, 200);
    f.roll(3, 30);
    CHECK(f.debriefs(10) == 0);  // still rolling
    f.setGround(0.5f);
    CHECK(f.debriefs(1.5) == 0);
    f.setGround(5);
    CHECK(f.debriefs(0.1) == 0);  // not 2 s in a row
    f.setGround(0);
    CHECK(f.debriefs(1.8) == 0);
    CHECK(f.debriefs(5, 0.0) == 0);  // paused or in a menu
    CHECK(f.debriefs(0.4) == 1);
    CHECK(f.debriefs(10) == 0);
}

TEST_CASE("app: no debrief for a touch-and-go") {
    Flight f;
    f.fly(5, 200);
    f.roll(3, 60);
    f.fly(10, 100);
    f.setGround(0);  // before the scorer has seen a contact
    CHECK(f.debriefs(5) == 0);
}

TEST_CASE("app: the debrief is due 3 s after a crash, with the sim clock frozen") {
    Flight f;
    f.fly(5, 900);
    f.setGround(60);
    f.crash();
    CHECK(f.debriefs(2.8) == 0);
    CHECK(f.debriefs(1, 0.0) == 0);
    CHECK(f.debriefs(0.4) == 1);
    CHECK(f.debriefs(10) == 0);
}

// ---- the runway under the wheels ------------------------------------------------------------------

TEST_CASE("app: the runway under the wheels is found in the landing direction") {
    const SyntheticNavDb db;
    const LatLon p = onXtst("27", 1000, 5);
    LandingContact c;
    REQUIRE(findRunwayUnder(db, p.latDeg, p.lonDeg, degToRad(270), c));
    CHECK(c.runwayIdent == "27");
    CHECK(c.distFt == doctest::Approx(1000).epsilon(0.001));
    CHECK(c.offsetM == doctest::Approx(5).epsilon(0.05));
    CHECK(c.runwayFt == doctest::Approx(10000).epsilon(0.001));
    CHECK(c.widthM == doctest::Approx(ftToM(150)));
    // The same spot landing the other way: left of the centerline, past the half.
    REQUIRE(findRunwayUnder(db, p.latDeg, p.lonDeg, degToRad(92), c));
    CHECK(c.runwayIdent == "09");
    CHECK(c.distFt == doctest::Approx(9000).epsilon(0.001));
    CHECK(c.offsetM == doctest::Approx(-5).epsilon(0.05));

    const LatLon far = onXtst("27", 7000);
    REQUIRE(findRunwayUnder(db, far.latDeg, far.lonDeg, degToRad(270), c));
    CHECK(c.runwayIdent == "27");
    CHECK(c.distFt == doctest::Approx(7000).epsilon(0.001));

    const LatLon beside = onXtst("27", 1000, 40);
    CHECK_FALSE(findRunwayUnder(db, beside.latDeg, beside.lonDeg, degToRad(270), c));
    CHECK_FALSE(c.onRunway);
    CHECK(c.runwayIdent.empty());
}

TEST_CASE("app: the runway under the wheels, displaced threshold and crossing runways") {
    ListDb db;
    const LatLon cross{40.0, -100.0};
    db.a.ident = "XDSP";
    db.a.runways = {
        testRunway("36", 0, offsetFrom(cross, 180, 3000), 6000, 1000, 100),
        testRunway("09", 90, offsetFrom(cross, 270, 2000), 4000, 0, 0),
    };
    LandingContact c;
    const LatLon short36 = offsetFrom(cross, 180, 2500);  // 500 ft past the pavement's start
    REQUIRE(findRunwayUnder(db, short36.latDeg, short36.lonDeg, 0.0, c));
    CHECK(c.runwayIdent == "36");
    CHECK(c.distFt == doctest::Approx(-500).epsilon(0.001));
    CHECK(c.runwayFt == doctest::Approx(5000).epsilon(0.001));

    REQUIRE(findRunwayUnder(db, cross.latDeg, cross.lonDeg, degToRad(10), c));
    CHECK(c.runwayIdent == "36");
    REQUIRE(findRunwayUnder(db, cross.latDeg, cross.lonDeg, degToRad(80), c));
    CHECK(c.runwayIdent == "09");
    CHECK(c.widthM == doctest::Approx(ftToM(75)));  // unknown width, hard
    db.a.runways[1].hard = false;
    REQUIRE(findRunwayUnder(db, cross.latDeg, cross.lonDeg, degToRad(80), c));
    CHECK(c.widthM == doctest::Approx(ftToM(100)));
    // Without the pavement's start (some test databases) the threshold is used.
    db.a.runways[0].startLatDeg = db.a.runways[0].startLonDeg = 0;
    CHECK_FALSE(findRunwayUnder(db, short36.latDeg, short36.lonDeg, 0.0, c));
}

// ---- screen text ----------------------------------------------------------------------------------

namespace {
std::string message(const LandingScore& l) {
    char b[32];
    landingMessage(l, b, sizeof b);
    return b;
}
}  // namespace

TEST_CASE("app: the landing message") {
    LandingScore l = scoreLanding(perfect(), false);
    l.grade = 'B';
    l.total = 84;
    l.contact.sinkFpm = 180;
    l.contact.offsetM = -4.2f;
    CHECK(message(l) == "B 84  -180 FPM  4 M LEFT");
    l.contact.offsetM = 0.4f;
    CHECK(message(l) == "B 84  -180 FPM  CENTERLINE");
    l.bounced = true;
    CHECK(message(l) == "B 84  -180 FPM  BOUNCED");
    l.contact.onRunway = false;
    CHECK(message(l) == "B 84  -180 FPM  OFF RUNWAY");
    l.contact.sinkFpm = 0.3f;
    CHECK(message(l) == "B 84  0 FPM  OFF RUNWAY");
}

TEST_CASE("app: landing text stays short for any numbers") {
    const float values[] = {0, -1e9f, 1e9f, std::numeric_limits<float>::quiet_NaN(),
                            std::numeric_limits<float>::infinity()};
    for (const float v : values) {
        for (const bool onRunway : {true, false}) {
            LandingContact c = perfect();
            c.onRunway = onRunway;
            c.sinkFpm = c.offsetM = c.distFt = c.iasKt = c.vrefKt = c.bankDeg = c.crabDeg = v;
            LandingScore l = scoreLanding(c, false);
            l.total = 100;
            char b[64];
            landingMessage(l, b, sizeof b);
            CHECK(std::strlen(b) <= 31);
            for (const bool bounced : {false, true}) {
                l.bounced = bounced;
                // Every part as the worst one.
                for (int worst = 0; worst < kLandingPartCount; ++worst) {
                    for (int i = 0; i < kLandingPartCount; ++i)
                        l.points[i] =
                            i == worst ? 0 : landingMaxPoints(static_cast<LandingPart>(i));
                    CHECK(landingHint(l).size() <= 46);
                    CHECK(landingPartValue(l, static_cast<LandingPart>(worst)).size() <= 24);
                }
            }
        }
    }
    LandingContact c = perfect();
    c.offsetM = 1e9f;
    c.sinkFpm = 1e9f;
    LandingScore l = scoreLanding(c, false);
    l.total = 100;
    char b[64];
    landingMessage(l, b, sizeof b);
    CHECK(std::string(b) == "E 100  -99999 FPM  9999 M RIGHT");
}

TEST_CASE("app: each worst part gives its own hint") {
    const auto hint = [](float LandingContact::*field, float value) {
        LandingContact c = perfect();
        c.*field = value;
        return landingHint(scoreLanding(c, false));
    };
    CHECK(landingHint(scoreLanding(perfect(), false)) == "TEXTBOOK LANDING");
    CHECK(hint(&LandingContact::sinkFpm, 420) == "FLARE MORE: YOU CAME DOWN AT 420 FPM");
    CHECK(hint(&LandingContact::offsetM, 12) == "LINE UP EARLIER: 12 M RIGHT OF THE CENTERLINE");
    CHECK(hint(&LandingContact::offsetM, -12) == "LINE UP EARLIER: 12 M LEFT OF THE CENTERLINE");
    CHECK(hint(&LandingContact::distFt, 3100) == "FLARE LATER: YOU FLOATED 3,100 FT");
    CHECK(hint(&LandingContact::distFt, 120) == "AIM FURTHER IN: 120 FT PAST THE THRESHOLD");
    CHECK(hint(&LandingContact::distFt, -80) == "TOO SHORT: 80 FT BEFORE THE THRESHOLD");
    CHECK(hint(&LandingContact::iasKt, 83) == "SLOW DOWN: 18 KT ABOVE VREF 65");
    CHECK(hint(&LandingContact::iasKt, 53) == "KEEP YOUR SPEED: 12 KT BELOW VREF 65");
    CHECK(hint(&LandingContact::bankDeg, -8) == "LEVEL THE WINGS: 8 DEG OF BANK");
    CHECK(hint(&LandingContact::crabDeg, 9) == "LINE UP THE NOSE: 9 DEG OFF THE TRACK");

    LandingContact off = perfect();
    off.onRunway = false;
    CHECK(landingHint(scoreLanding(off, false)) == "YOU MISSED THE RUNWAY");

    LandingContact bounce = perfect();
    bounce.sinkFpm = 480;
    CHECK(landingHint(scoreLanding(bounce, true)) == "YOU BOUNCED: 480 FPM ON THE HARDEST CONTACT");
    bounce.sinkFpm = 100;
    CHECK(landingHint(scoreLanding(bounce, true)) == "YOU BOUNCED: 100 FPM ON THE HARDEST CONTACT");
    bounce.distFt = 3100;  // something else lost more
    CHECK(landingHint(scoreLanding(bounce, true)) == "FLARE LATER: YOU FLOATED 3,100 FT");
}

TEST_CASE("app: landing part labels and values") {
    CHECK(std::string(landingPartLabel(kSink)) == "SINK RATE");
    CHECK(std::string(landingPartLabel(kCenter)) == "CENTERLINE");
    CHECK(std::string(landingPartLabel(kZone)) == "TOUCHDOWN");
    CHECK(std::string(landingPartLabel(kSpeed)) == "SPEED");
    CHECK(std::string(landingPartLabel(kBankCrab)) == "BANK / CRAB");
    LandingContact c = perfect();
    c.sinkFpm = 180;
    c.offsetM = -4;
    c.distFt = 1240;
    c.iasKt = 68;
    c.bankDeg = -2;
    c.crabDeg = 4;
    LandingScore l = scoreLanding(c, false);
    CHECK(landingPartValue(l, kSink) == "180 FPM");
    CHECK(landingPartValue(l, kCenter) == "4 M LEFT");
    CHECK(landingPartValue(l, kZone) == "1,240 FT IN");
    CHECK(landingPartValue(l, kSpeed) == "68 KT, REF 65");
    CHECK(landingPartValue(l, kBankCrab) == "2 / 4 DEG");
    l.contact.offsetM = 0;
    l.contact.distFt = -80;
    CHECK(landingPartValue(l, kCenter) == "ON IT");
    CHECK(landingPartValue(l, kZone) == "80 FT SHORT");
    l.contact.onRunway = false;
    CHECK(landingPartValue(l, kCenter) == "OFF THE RUNWAY");
    CHECK(landingPartValue(l, kZone) == "-");
}

// ---- a real flight --------------------------------------------------------------------------------

namespace {
// Flies the loaded scenario through a session, as a headless run does.
void flyThrough(test::SimFixture& f, FlightSession& session, double seconds) {
    const long steps = static_cast<long>(seconds * kSimHz + 0.5);
    for (long i = 0; i < steps; ++i) {
        f.sim.stepOnce();
        session.frame(false, false);
    }
}
}  // namespace

TEST_CASE("sim: with only a log path the session writes one scored row") {
    const std::string dir = "landing_test/log_only";
    std::filesystem::remove_all(dir);
    std::filesystem::create_directories(dir);
    const std::string log = dir + "/flightlog.csv";
    test::SimFixture f;
    REQUIRE_MESSAGE(f.initFile("c172_short_final_xtst.ini"), f.error);
    FlightSession session(f.sim, f.nav, {log, "", "", ""});
    session.started();
    flyThrough(f, session, 60);
    REQUIRE(session.landing().last());
    CHECK(session.landing().last()->bounced);
    session.quit();

    const std::vector<FlightLogEntry> rows = readFlightLog(log);
    REQUIRE(rows.size() == 1);
    CHECK(rows[0].score >= 0);
    CHECK(rows[0].grade != '-');
    CHECK(rows[0].arrAirport == "XTST");
    CHECK(rows[0].arrRunway == "27");
    CHECK(rows[0].tdDistFt);
    int files = 0;
    for (const auto& entry : std::filesystem::directory_iterator(dir)) {
        (void)entry;
        ++files;
    }
    CHECK(files == 1);
    std::filesystem::remove_all(dir);
}

TEST_CASE("sim: with every path empty the session writes nothing") {
    test::SimFixture f;
    REQUIRE_MESSAGE(f.initText("[scenario]\naircraft = c172p\nairport = XTST\nrunway = 27\n"
                               "start = cruise\naltitude_ft = 4500\n"
                               "plan = assets/plans/XTST-lnav.fms\n"
                               "[autopilot]\nengage = ap nav alt\nalt_bug_ft = 4500\n"),
                    f.error);
    FlightSession session(f.sim, f.nav, {});
    session.recover();
    session.started();
    flyThrough(f, session, 2);
    session.frame(true, false);  // a pause saves the resume files and the open log
    flyThrough(f, session, 61);  // and so does every minute
    session.quit();
    CHECK(session.entry().flightS > 60);
    CHECK_FALSE(fileExists("2"));  // ResumeFile's second plan name from an empty path
    CHECK_FALSE(fileExists(".tmp"));
}

// A5: the runways of a field in a flat frame, and what the player is seen doing (TRAFFIC.md 7).
#include "traffic/PlayerIntent.h"
#include "traffic/trafficFixture.h"

using namespace fsim;
using namespace fsim::traffic;

namespace {

using D = PlayerDoing;

// Runway 9 (index 0) and 27 (1), and their parallels 2 and 3 to the north.
Airport field(double apartM) {
    Airport a;
    a.latDeg = 45;
    a.lonDeg = -122;
    a.elevFt = 100;
    test::addRunway(a, 90, 8000, true);
    test::addRunway(a, 90, 8000, true);
    const double dLatDeg = apartM / (kEarthRadiusM * kRadPerDeg);
    for (std::size_t i = 2; i < 4; ++i) {
        Runway& r = a.runways[i];
        r.thrLatDeg += dLatDeg;
        r.startLatDeg += dLatDeg;
        r.endLatDeg += dLatDeg;
    }
    return a;
}

// A player moved about in the frame of runway 9: metres along it and to its right, feet above it.
struct Sim {
    Airport airport;
    FieldRunways rw;
    PlayerIntent intent;
    double alongM = 0, rightM = 0, heightFt = 0, offDeg = 0, gsKt = 0, vsFpm = 0;
    long tick = 0;

    explicit Sim(double apartM = 900) : airport(field(apartM)) { rw.build(airport); }
    void set(double along, double right, double height, double off, double gs, double vs = 0) {
        alongM = along, rightM = right, heightFt = height, offDeg = off, gsKt = gs, vsFpm = vs;
    }
    double nowS() const { return static_cast<double>(tick) * 0.1; }
    const PlayerSeen& seen() const { return intent.seen(); }
    void step(double accelKtPerS = 0) {
        ++tick;
        gsKt = std::max(0.0, gsKt + accelKtPerS * 0.1);
        alongM += ktToMps(gsKt) * std::cos(degToRad(offDeg)) * 0.1;
        rightM += ktToMps(gsKt) * std::sin(degToRad(offDeg)) * 0.1;
        heightFt = std::max(0.0, heightFt + vsFpm / 600.0);
        PlayerView v;
        const LatLon p = rw.at(0, alongM, rightM);
        v.latDeg = p.latDeg;
        v.lonDeg = p.lonDeg;
        v.altMslFt = 100 + heightFt;
        v.gsKt = static_cast<float>(gsKt);
        v.vsFpm = static_cast<float>(vsFpm);
        v.onGround = heightFt <= 0;
        v.trackTrueRad = v.headingTrueRad = static_cast<float>(wrap2Pi(degToRad(90 + offDeg)));
        intent.update(rw, v, nowS());
    }
    void run(double durS, double accelKtPerS = 0) {
        for (long i = std::lround(durS * 10); i > 0; --i) step(accelKtPerS);
    }
};

}  // namespace

TEST_CASE("player intent: the frame of a field") {
    Sim s(2400 * 0.3048);
    CHECK(s.rw.count() == 4);
    CHECK(s.rw[0].opposite == 1);
    CHECK(s.rw[3].opposite == 2);
    CHECK(s.rw.conflict(0, 2));  // 2,400 ft apart is one runway
    CHECK_FALSE(Sim(2600 * 0.3048).rw.conflict(0, 2));
    const RunwayPos p = s.rw.position(1, s.rw.at(1, 500, 40).latDeg, s.rw.at(1, 500, 40).lonDeg);
    CHECK(p.alongM == doctest::Approx(500));
    CHECK(p.rightM == doctest::Approx(40));
    CHECK(s.rw.surfaceFt(0, 4000) == doctest::Approx(100));
}

TEST_CASE("player intent: every row of the table") {
    constexpr double nm = 1852, half = 22.86;
    struct Case {
        const char* what;
        double alongM, rightM, heightFt, offDeg, gsKt, vsFpm;
        D doing;
        int runway;
    };
    const Case cases[] = {
        {"on the runway", 1200, 0, 0, 0, 0, 0, D::OnRunway, 0},
        {"turned round", 1200, 0, 0, 180, 5, 0, D::OnRunway, 1},
        {"9 m off the edge", 1200, half + 9, 0, 0, 0, 0, D::OnRunway, 0},
        {"8 m before the start", -8, 0, 0, 0, 0, 0, D::OnRunway, 0},
        {"12 m off the edge", 200, half + 12, 0, 90, 0, 0, D::Holding, 0},
        {"beside the far end", 2300, half + 80, 0, 90, 8, 0, D::Holding, 1},
        {"on the apron", 1200, -half - 100, 0, 0, 8, 0, D::Holding, -1},
        {"on final", -5 * nm, 0, 1500, 0, 120, -600, D::Arriving, 0},
        {"9.9 NM out", -9.9 * nm, 0, 3000, 0, 120, -600, D::Arriving, 0},
        {"10.2 NM out", -10.2 * nm, 0, 3000, 0, 120, -600, D::Passing, -1},
        {"14 deg off the line", -5 * nm, 2308, 1500, 0, 120, -600, D::Arriving, 0},
        {"16 deg off the line", -5 * nm, 2655, 1500, 0, 120, -600, D::Passing, -1},
        {"track 29 deg off", -5 * nm, 0, 1500, 29, 120, -600, D::Arriving, 0},
        {"track 31 deg off", -5 * nm, 0, 1500, -31, 120, -600, D::Passing, -1},
        {"across the final at 90 deg", -2 * nm, 0, 800, 90, 120, 0, D::InPattern, -1},
        {"and further out", -5 * nm, 0, 1500, 90, 120, 0, D::Passing, -1},
        {"3,600 ft above", -5 * nm, 0, 3600, 0, 120, -600, D::Passing, -1},
        {"climbing", -5 * nm, 0, 1500, 0, 120, 300, D::Passing, -1},
        {"level over the pavement", 500, 0, 100, 0, 100, 0, D::Arriving, 0},
        {"downwind", 1200, -nm, 1000, 180, 90, 0, D::InPattern, -1},
        {"downwind, too high", 1200, -nm, 2100, 180, 90, 0, D::Passing, -1},
        {"4 NM abeam", 1200, -4 * nm, 1000, 180, 90, 0, D::Passing, -1},
        {"landing on the other end", 2438 + 3 * nm, 0, 900, 180, 90, -500, D::Arriving, 1},
        {"landing on the parallel", -3 * nm, -900, 900, 0, 90, -500, D::Arriving, 2},
    };
    for (const Case& c : cases) {
        INFO(std::string(c.what));
        Sim s;
        s.set(c.alongM, c.rightM, c.heightFt, c.offDeg, c.gsKt, c.vsFpm);
        s.step();
        CHECK(s.seen().doing == c.doing);
        CHECK(s.seen().runway == c.runway);
        if (c.doing == D::Arriving) {
            const double toGoM = c.heightFt == 100 ? 0
                                 : c.runway == 1
                                     ? 3 * nm
                                     : std::hypot(c.alongM, c.runway == 2 ? 0 : c.rightM);
            CHECK(s.seen().etaS ==
                  doctest::Approx(s.nowS() + toGoM / ktToMps(c.gsKt)).epsilon(0.01));
        }
    }
}

TEST_CASE("player intent: a new reading counts after 3 s without a break") {
    Sim s;
    s.set(-9000, 0, 1200, 0, 90, -400);
    s.run(1);
    for (int wobble = 0; wobble < 2; ++wobble) {
        s.offDeg = 40;
        s.run(2.9);
        CHECK(s.seen().doing == D::Arriving);
        CHECK(s.seen().sinceS == doctest::Approx(0.1));
        s.offDeg = 0;
        s.run(0.5);
    }
    s.offDeg = 40;
    const double fromS = s.nowS() + 0.1;
    s.run(3.0);
    CHECK(s.seen().doing == D::Arriving);
    s.run(0.1);
    CHECK(s.seen().doing != D::Arriving);
    CHECK(s.seen().sinceS == doctest::Approx(fromS));
}

TEST_CASE("player intent: the present runway is kept for 300 m of cross-track") {
    Sim s(500);
    s.set(-9000, -100, 1500, 0, 90, -400);
    s.run(1);
    s.rightM = -380;  // 120 m from the parallel, 380 m from its own: 260 m nearer
    s.run(5);
    CHECK(s.seen().runway == 0);
    s.rightM = -420;
    s.run(5);
    CHECK(s.seen().runway == 2);
}

TEST_CASE("player intent: takeoff, and 60 s after it") {
    Sim s;
    s.set(10, 0, 0, 0, 0);
    s.run(2);
    s.run(20, 2);  // 40 kt at 22 s
    CHECK(s.seen().doing == D::OnRunway);
    s.run(10, 2);
    CHECK(s.seen().doing == D::Departing);
    CHECK(s.seen().runway == 0);
    s.heightFt = 30;  // level over the runway for a while, gaining speed
    s.run(8, 2);
    CHECK(s.seen().doing == D::Departing);
    s.vsFpm = 700;
    const double offS = s.nowS();
    s.run(30);
    CHECK(s.seen().doing == D::Departing);
    CHECK(s.intent.lastRunway() == 0);
    CHECK(s.intent.leftRunwayS() > offS);  // low along it for a while yet
    s.run(60);
    CHECK(s.seen().doing != D::Departing);
    CHECK(s.intent.lastRunway() == 0);
    s.intent.reset();
    CHECK(s.intent.lastRunway() == -1);
}

TEST_CASE("player intent: a landing, braking and taxiing off are not departing") {
    Sim s;
    s.set(-1500, 0, 340, 0, 80, -500);
    for (int i = 0; i < 1200; ++i) {
        if (s.heightFt <= 0) s.vsFpm = 0;
        s.step(s.heightFt <= 0 && s.gsKt > 10 ? -3 : 0);
        CHECK((s.seen().doing == D::Arriving || s.seen().doing == D::OnRunway));
        if (s.alongM > 1500) break;
    }
    CHECK(s.seen().doing == D::OnRunway);
    s.offDeg = 90;
    s.run(30);
    CHECK(s.seen().doing == D::Holding);
    s.heightFt = 500;  // whatever got it into the air there, nothing was left
    s.run(5);
    CHECK(s.seen().doing != D::Departing);
    CHECK(s.intent.lastRunway() == -1);
}

TEST_CASE("player intent: a low pass and a go-around") {
    Sim low;
    low.set(-1000, 0, 80, 0, 100);
    low.run(20);
    CHECK(low.seen().doing == D::Arriving);
    low.vsFpm = 1000;
    low.run(5);
    CHECK(low.seen().doing == D::Departing);

    Sim early;  // goes around before reaching the pavement
    early.set(-4000, 0, 600, 0, 90, -500);
    early.run(5);
    CHECK(early.seen().doing == D::Arriving);
    early.vsFpm = 900;
    early.run(5);
    CHECK(early.seen().doing == D::InPattern);
    CHECK(early.intent.lastRunway() == -1);
}

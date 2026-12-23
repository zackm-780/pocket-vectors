// A3: the prediction, the TRAFFIC alert and traffic that gives way (TRAFFIC.md section 9).

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "traffic/Collision.h"
#include "traffic/allocCounter.h"
#include "traffic/trafficFixture.h"

using namespace fsim;
using namespace fsim::traffic;
using namespace fsim::traffic::test;

namespace {

constexpr double kFtPerM = 3.280839895;

// Placed aircraft, and whatever add() puts there, over a country without airports.
struct World {
    VectorNavDb db;
    FlatTerrain flat;
    std::unique_ptr<TrafficSystem> system = std::make_unique<TrafficSystem>();
    double tS = 0;
    long ticks = 0;

    void start(const std::vector<TrafficPlacement>& placed, const PlayerView& player,
               const TerrainQuery* terrain = nullptr) {
        TrafficOptions o = normalOptions();
        o.placed = placed;
        system->configure(o, db, terrain ? *terrain : flat, shippedTypes());
        system->reset(player, 1);
        tS = 0;
        ticks = 0;
    }
    void step(const PlayerView& player) {
        tS = static_cast<double>(++ticks) * kTrafficTickS;
        system->tick(player, tS);
    }
    const TrafficAircraft& ac(int i = 0) const {
        return system->aircraft()[static_cast<size_t>(i)];
    }
};

TrafficPlacement placement(const char* type, const LatLon& from, double altFt, double trackDeg,
                           double gsKt, bool hold = false) {
    TrafficPlacement p;
    p.typeId = type;
    p.latDeg = from.latDeg;
    p.lonDeg = from.lonDeg;
    p.altMslFt = altFt;
    p.trackTrueDeg = trackDeg;
    p.gsKt = gsKt;
    p.durationS = 3600;
    p.hold = hold;
    return p;
}

LatLon away(const LatLon& from, double bearingDeg, double distM) {
    LatLon to;
    destinationPoint(from.latDeg, from.lonDeg, degToRad(bearingDeg), distM, to.latDeg, to.lonDeg);
    return to;
}

double flatM(const TrafficPose& a, const PlayerView& p) {
    return greatCircleDistM(a.latDeg, a.lonDeg, p.latDeg, p.lonDeg);
}

bool samePose(const TrafficPose& a, const TrafficPose& b) {
    return a.latDeg == b.latDeg && a.lonDeg == b.lonDeg && a.altMslFt == b.altMslFt &&
           a.headingTrueRad == b.headingTrueRad && a.pitchRad == b.pitchRad &&
           a.rollRad == b.rollRad && a.trackTrueRad == b.trackTrueRad && a.gsKt == b.gsKt &&
           a.vsFpm == b.vsFpm && a.gearDown == b.gearDown && a.onGround == b.onGround;
}

// The rules an aircraft keeps whatever it is doing (the bounds of Rules::checkMoved, and more).
struct Watch {
    int broken = 0;
    std::string first;
    TrafficPose was;
    bool started = false;

    void tick(const TrafficAircraft& a, const TrafficType& t) {
        if (started) {
            const double movedM =
                greatCircleDistM(was.latDeg, was.lonDeg, a.cur.latDeg, a.cur.lonDeg);
            const double gsKt = std::max(was.gsKt, a.cur.gsKt);
            check(movedM <= ktToMps(gsKt) * kTrafficTickS + 1.0, "position jumped", movedM);
            check(std::fabs(movedM - ktToMps(a.cur.gsKt) * kTrafficTickS) <= 1.0,
                  "ground speed is not the movement", movedM);
            if (movedM > 3) {
                const double brgRad =
                    initialBearingTrueRad(was.latDeg, was.lonDeg, a.cur.latDeg, a.cur.lonDeg);
                const double offDeg = radToDeg(std::fabs(wrapPi(brgRad - a.cur.trackTrueRad)));
                check(offDeg < 2.5, "track is not the movement", offDeg);
            }
            const double riseFt = a.cur.altMslFt - was.altMslFt;
            check(riseFt <= t.climbFpm / 600.0 + 0.01 && riseFt >= -t.descentFpm / 600.0 - 0.01,
                  "height changed too fast", riseFt);
            check(samePose(a.prev, was), "prev is not the last pose", 0);
        }
        check(std::fabs(a.cur.rollRad) <= degToRad(25) + 1e-6, "bank", radToDeg(a.cur.rollRad));
        was = a.cur;
        started = true;
    }
    void check(bool ok, const char* what, double value) {
        if (!ok && broken++ == 0) {
            char text[100];
            std::snprintf(text, sizeof text, "%s: %g", what, value);
            first = text;
        }
    }
};

// ---- the encounters -----------------------------------------------------------------------------

struct Meeting {
    const char* type;
    TrafficPlacement ac;
    Player player;
    double meetS;
};

// An aircraft and a player who holds course, meeting after meetS within missM and missFt.
Meeting meeting(const char* type, double acAltFt, double acTrackDeg, double acGsKt,
                double playerTrackDeg, double playerGsKt, double playerVsFpm, double meetS,
                double missEastM = 0, double missNorthM = 0, double missFt = 0) {
    Meeting m;
    m.type = type;
    m.meetS = meetS;
    const LatLon meet = at(0, 0);
    const LatLon start = away(meet, acTrackDeg + 180, ktToMps(acGsKt) * meetS);
    const double trackDeg =
        meetS > 0
            ? radToDeg(initialBearingTrueRad(start.latDeg, start.lonDeg, meet.latDeg, meet.lonDeg))
            : acTrackDeg;
    m.ac = placement(type, start, acAltFt, trackDeg, acGsKt);
    LatLon p = away(away(meet, 90, missEastM), 0, missNorthM);
    // Backwards the way Player::step goes forwards.
    for (long i = std::lround(meetS / kTrafficTickS); i > 0; --i)
        p = away(p, playerTrackDeg + 180, ktToMps(playerGsKt) * kTrafficTickS);
    m.player = flying(p, acAltFt + missFt - playerVsFpm / 60.0 * meetS, playerGsKt, playerTrackDeg,
                      playerVsFpm);
    return m;
}

struct Outcome {
    bool hit = false;
    double ratio = 1e9;    // the closest, as max(sideways / 0.1 NM, height / 200 ft): >= 1 is kept
    double slantM = 1e9;   // the closest distance
    double nearest = 1e9;  // as max(sideways / 0.3 NM, height / 500 ft): >= 1 never too close
    bool reallyClose = false;  // within 60 m and 100 ft
    double asideM = 0;         // the most it left its line
    double asideMeetM = 0;     // and how far off it was at the meeting time
    double upFt = 0;           // the height off its path at the closest point
    bool gaveWay = false;
    bool alerted = false;
    Watch watch;
};

const AircraftShape& b747() {
    return shippedTypes()[static_cast<size_t>(typeIndex("B747"))].shape;
}

Outcome fly(World& world, Meeting m, bool hold, double afterS = 40) {
    m.ac.hold = hold;
    Player player = m.player;
    world.start({m.ac}, player.view);
    const TrafficType& type = world.system->type(world.ac().typeIndex);
    Outcome out;
    TrafficAlert alert;
    out.watch.tick(world.ac(), type);
    const auto relative = [&](const TrafficPose& a, const PlayerView& p, double& e, double& n,
                              double& ft) {
        e = nmToM(nmBetween(p.latDeg, p.lonDeg, p.latDeg, a.lonDeg)) *
            (a.lonDeg < p.lonDeg ? -1 : 1);
        n = nmToM(nmBetween(p.latDeg, p.lonDeg, a.latDeg, p.lonDeg)) *
            (a.latDeg < p.latDeg ? -1 : 1);
        ft = a.altMslFt - p.altMslFt;
    };
    double e0 = 0, n0 = 0, z0 = 0;
    relative(world.ac().cur, player.view, e0, n0, z0);
    while (world.tS < m.meetS + afterS) {
        const PlayerView last = player.view;
        player.step();
        world.step(player.view);
        const TrafficAircraft& a = world.ac();
        out.watch.tick(a, type);
        alert.update(world.system->aircraft(), player.view, false, world.tS);
        out.alerted = out.alerted || alert.count() > 0;
        out.gaveWay = out.gaveWay || world.system->givingWay(0);
        out.hit = out.hit ||
                  sweptHit(poseOf(last), poseOf(player.view), a.prev, a.cur, b747(), type.shape);
        double e = 0, n = 0, z = 0;
        relative(a.cur, player.view, e, n, z);
        const LatLon onPath =
            away({m.ac.latDeg, m.ac.lonDeg}, m.ac.trackTrueDeg, ktToMps(m.ac.gsKt) * world.tS);
        const double asideM =
            greatCircleDistM(onPath.latDeg, onPath.lonDeg, a.cur.latDeg, a.cur.lonDeg);
        out.asideM = std::max(out.asideM, asideM);
        if (std::fabs(world.tS - m.meetS) <= 0.5 * kTrafficTickS) out.asideMeetM = asideM;
        for (int k = 1; k <= 10; ++k) {
            const double f = k / 10.0;
            const double h = std::hypot(e0 + (e - e0) * f, n0 + (n - n0) * f);
            const double v = std::fabs(z0 + (z - z0) * f);
            out.ratio = std::min(out.ratio, std::max(h / nmToM(0.1), v / 200));
            out.nearest = std::min(out.nearest, std::max(h / nmToM(kNearNm), v / kNearFt));
            if (std::hypot(h, v / kFtPerM) < out.slantM) {
                out.slantM = std::hypot(h, v / kFtPerM);
                out.upFt = a.cur.altMslFt - m.ac.altMslFt;
            }
            out.reallyClose = out.reallyClose || (h < 60 && v < 100);
        }
        e0 = e;
        n0 = n;
        z0 = z;
    }
    return out;
}

// Encounter i of the random set.
Meeting randomMeeting(int i, TrafficRng& rng) {
    const TrafficType& t = shippedTypes()[static_cast<size_t>(i) % shippedTypes().size()];
    const double altFt = rng.uniform(2500, t.jet() ? 35000 : 12000);
    const double acGsKt = tasKtFromIas(rng.uniform(t.minKt, t.cruiseKt), altFt);
    const double acTrackDeg = rng.uniform(0, 360);
    double trackDeg = 0, gsKt = 0, closingKt = 0;
    while (closingKt < 40) {
        trackDeg = rng.uniform(0, 360);
        gsKt = rng.uniform(60, 480);
        const double off = degToRad(trackDeg - acTrackDeg);
        closingKt = std::hypot(gsKt * std::cos(off) - acGsKt, gsKt * std::sin(off));
    }
    const double meetS = rng.uniform(60, 110);
    double vsFpm = i % 2 == 0 ? 0 : rng.uniform(-2000, 2000);
    if (altFt - vsFpm / 60.0 * meetS < 500) vsFpm = -vsFpm;
    const double missM = rng.uniform(0, 30), missRad = rng.uniform(0, kTwoPi);
    return meeting(t.id.c_str(), altFt, acTrackDeg, acGsKt, trackDeg, gsKt, vsFpm, meetS,
                   missM * std::sin(missRad), missM * std::cos(missRad), rng.uniform(-50, 50));
}

double stepUntilCrossing(const RelativeMotion& m, double radiusNm, double heightFt, double horizonS,
                         double& durS) {
    double firstS = -1;
    durS = 0;
    for (double t = 0; t <= horizonS; t += 0.005) {
        const bool in =
            std::hypot(m.eastM + m.eastMps * t, m.northM + m.northMps * t) < nmToM(radiusNm) &&
            std::fabs(m.upFt + m.upFps * t) < heightFt;
        if (!in) continue;
        if (firstS < 0) firstS = t;
        durS += 0.005;
    }
    return firstS;
}

}  // namespace

TEST_CASE("traffic: the prediction, case by case") {
    const auto at60 = [](const RelativeMotion& m) { return predict(m, 0.3, 500, 60); };
    // Head-on, 2 NM apart at 100 kt each.
    const double closing = 2 * ktToMps(100);
    Encounter e = at60({0, nmToM(2), 0, 0, -closing, 0});
    CHECK(e.conflict);
    CHECK(e.startS == doctest::Approx(nmToM(1.7) / closing));
    CHECK(e.endS == doctest::Approx(nmToM(2.3) / closing));
    // Crossing from the right.
    e = at60({nmToM(1), 0, 100, -ktToMps(120), 0, 0});
    CHECK(e.conflict);
    CHECK(e.startS == doctest::Approx(nmToM(0.7) / ktToMps(120)));
    // Overtaking from behind.
    CHECK(at60({0, -nmToM(0.8), 0, 0, ktToMps(60), 0}).conflict);
    // Parallel: well apart never, close all the time.
    CHECK_FALSE(at60({nmToM(1), 0, 0, 0, 0, 0}).conflict);
    e = at60({nmToM(0.1), 0, 0, 0, 0, 0});
    CHECK(e.conflict);
    CHECK(e.startS == 0);
    CHECK(e.endS == 60);
    // Climbing through from below, right beside.
    e = at60({nmToM(0.1), 0, -1500, 0, 0, 50});
    CHECK(e.conflict);
    CHECK(e.startS == doctest::Approx(20));
    CHECK(e.endS == doctest::Approx(40));
    // Already inside; moving away; beyond the horizon; above.
    CHECK(at60({100, 100, 100, 50, 0, 0}).startS == 0);
    CHECK_FALSE(at60({0, nmToM(0.5), 0, 0, 50, 0}).conflict);
    CHECK_FALSE(at60({0, nmToM(5), 0, 0, -ktToMps(100), 0}).conflict);
    CHECK_FALSE(at60({0, 0, 600, 0, 0, 0}).conflict);
}

TEST_CASE("traffic: the prediction against small time steps") {
    TrafficRng rng(11);
    int conflicts = 0;
    for (int i = 0; i < 400; ++i) {
        const RelativeMotion m{rng.uniform(-2000, 2000), rng.uniform(-2000, 2000),
                               rng.uniform(-800, 800),   rng.uniform(-100, 100),
                               rng.uniform(-100, 100),   rng.uniform(-30, 30)};
        const Encounter e = predict(m, 0.3, 500, 45);
        double durS = 0;
        const double firstS = stepUntilCrossing(m, 0.3, 500, 45, durS);
        if (e.conflict && e.endS - e.startS < 0.02) continue;  // a graze between two steps
        CAPTURE(i);
        CHECK(e.conflict == (firstS >= 0));
        if (e.conflict && firstS >= 0) {
            ++conflicts;
            CHECK(std::fabs(e.startS - firstS) < 0.02);
            CHECK(std::fabs(e.endS - e.startS - durS) < 0.03);
        }
    }
    CHECK(conflicts > 30);
}

TEST_CASE("traffic: clock position and the alert's text") {
    for (int hour = 0; hour < 12; ++hour) {
        CAPTURE(hour);
        CHECK(clockPosition(degToRad(30.0 * hour)) == (hour == 0 ? 12 : hour));
    }
    CHECK(clockPosition(degToRad(14)) == 12);
    CHECK(clockPosition(degToRad(-14)) == 12);
    CHECK(clockPosition(degToRad(346)) == 12);
    CHECK(clockPosition(degToRad(16)) == 1);
    CHECK(clockPosition(degToRad(-16)) == 11);
    CHECK(clockPosition(degToRad(166)) == 6);
    CHECK(clockPosition(degToRad(194)) == 6);
    CHECK(clockPosition(degToRad(164)) == 5);
    CHECK(clockPosition(degToRad(196)) == 7);

    // The player points east and drifts 20 degrees left of that.
    Player player = flying(at(0, 0), 5000, 100, 70);
    player.view.headingTrueRad = static_cast<float>(degToRad(90));
    const auto text = [&](double bearingDeg, double distNm, double upFt) {
        const LatLon p = away({player.view.latDeg, player.view.lonDeg}, bearingDeg, nmToM(distNm));
        TrafficPose pose;
        pose.latDeg = p.latDeg;
        pose.lonDeg = p.lonDeg;
        pose.altMslFt = player.view.altMslFt + upFt;
        char out[40];
        formatTraffic(out, sizeof out, pose, player.view);
        return std::string(out);
    };
    CHECK(text(150, 0.8, -400) == "TRAFFIC 2 O'CLOCK LOW 0.8 NM");
    CHECK(text(90, 1.2, 299) == "TRAFFIC 12 O'CLOCK LEVEL 1.2 NM");
    CHECK(text(90, 1.2, -299) == "TRAFFIC 12 O'CLOCK LEVEL 1.2 NM");
    CHECK(text(90, 1.2, 301) == "TRAFFIC 12 O'CLOCK HIGH 1.2 NM");
    CHECK(text(90, 1.2, -301) == "TRAFFIC 12 O'CLOCK LOW 1.2 NM");
    CHECK(text(60, 14.9, 0) == "TRAFFIC 11 O'CLOCK LEVEL 14.9 NM");  // the longest
    CHECK(text(60, 14.9, 0).size() < 39);
}

// ---- the alert ----------------------------------------------------------------------------------

namespace {

// Aircraft placed by hand in a pool, around a player who flies north at 3,000 ft.
struct AlertRig {
    std::array<TrafficAircraft, kMaxTraffic> pool{};
    Player player = flying(at(0, 0), 3000, 100, 0);
    TrafficAlert alert;
    double tS = 0;
    long ticks = 0;
    bool onFinal = false;

    // Aircraft i flying south at 100 kt, northM ahead of the player.
    void headOn(int i, double northM, double upFt = 0) {
        put(i, away({player.view.latDeg, player.view.lonDeg}, 0, northM), 3000 + upFt, 180);
    }
    // Aircraft i going along with the player, northM ahead: in the volume or not, for good.
    void beside(int i, double northM) {
        put(i, away({player.view.latDeg, player.view.lonDeg}, 0, northM), 3000, 0);
    }
    void put(int i, const LatLon& p, double altFt, double trackDeg) {
        TrafficAircraft& a = pool[static_cast<size_t>(i)];
        a.id = static_cast<std::uint32_t>(i + 1);
        a.cur.latDeg = p.latDeg;
        a.cur.lonDeg = p.lonDeg;
        a.cur.altMslFt = altFt;
        a.cur.trackTrueRad = static_cast<float>(degToRad(trackDeg));
        a.cur.gsKt = 100;
    }
    void step() {
        player.step();
        for (TrafficAircraft& a : pool)
            if (a.active())
                destinationPoint(a.cur.latDeg, a.cur.lonDeg, a.cur.trackTrueRad,
                                 ktToMps(a.cur.gsKt) * kTrafficTickS, a.cur.latDeg, a.cur.lonDeg);
        tS = static_cast<double>(++ticks) * kTrafficTickS;
        alert.update(pool, player.view, onFinal, tS);
    }
    void run(double durS) {
        for (long i = std::lround(durS / kTrafficTickS); i > 0; --i) step();
    }
};

}  // namespace

TEST_CASE("traffic: the alert comes 30 seconds ahead, once for each threat") {
    AlertRig rig;
    rig.headOn(0, 8000);
    const double entersS = (8000 - nmToM(0.3)) / (2 * ktToMps(100));
    double alertS = -1;
    for (int i = 0; i < 1200; ++i) {
        rig.step();
        if (alertS < 0 && rig.alert.count() == 1) alertS = rig.tS;
        CHECK(rig.alert.active() == (rig.alert.count() == 1 && rig.alert.text()[0] != '\0'));
    }
    CHECK(std::fabs(alertS - (entersS - 30)) < 1.5);
    CHECK(rig.alert.count() == 1);
    CHECK_FALSE(rig.alert.active());

    // Another aircraft, another alert.
    rig.headOn(1, 8000);
    rig.run(60);
    CHECK(rig.alert.count() == 2);
    CHECK(rig.alert.aircraftId() == 2);
}

TEST_CASE("traffic: two threats give two alerts, not more") {
    AlertRig rig;
    rig.headOn(0, 6000, 100);
    rig.headOn(1, 7600, -100);
    rig.run(120);
    CHECK(rig.alert.count() == 2);

    // Two that take turns as the most urgent.
    AlertRig turns;
    for (int s = 0; s < 40; ++s) {
        turns.beside(0, s % 2 ? 100 : 200);
        turns.beside(1, s % 2 ? 200 : 100);
        turns.run(1);
    }
    CHECK(turns.alert.count() == 2);
}

TEST_CASE("traffic: the same aircraft again only after 30 seconds without a threat") {
    AlertRig rig;
    const auto episode = [&](double gapS) {
        rig.beside(0, 20000);
        rig.run(gapS);
        rig.beside(0, 300);
        rig.run(5);
    };
    episode(1);
    CHECK(rig.alert.count() == 1);
    episode(29);
    CHECK(rig.alert.count() == 1);
    CHECK(rig.alert.active());
    episode(31);
    CHECK(rig.alert.count() == 2);
}

TEST_CASE("traffic: a flicker is no alert, reset clears, the text goes after 5 seconds") {
    AlertRig rig;
    // A threat 20 s or so out, for half a second.
    rig.headOn(0, nmToM(0.3) + 25 * 2 * ktToMps(100));
    rig.run(0.5);
    rig.beside(0, 20000);
    rig.run(10);
    CHECK(rig.alert.count() == 0);
    CHECK_FALSE(rig.alert.active());
    // The same for more than a second is one.
    rig.headOn(0, nmToM(0.3) + 25 * 2 * ktToMps(100));
    rig.run(1.5);
    CHECK(rig.alert.count() == 1);

    rig.beside(0, 20000);
    rig.run(4.8);
    CHECK(rig.alert.active());
    CHECK(std::strncmp(rig.alert.text(), "TRAFFIC 12 O'CLOCK", 18) == 0);
    rig.run(0.5);
    CHECK_FALSE(rig.alert.active());
    CHECK(rig.alert.text()[0] == '\0');

    rig.beside(0, 300);
    rig.run(2);
    CHECK(rig.alert.active());
    rig.alert.reset();
    CHECK_FALSE(rig.alert.active());
    CHECK(rig.alert.text()[0] == '\0');
    const unsigned before = rig.alert.count();
    CHECK(before == 1);
    rig.run(2);  // a new flight: said again
    CHECK(rig.alert.count() == before + 1);
}

TEST_CASE("traffic: the alert is quiet on the ground and low on final") {
    AlertRig rig;
    rig.beside(0, 300);
    rig.player.view.onGround = true;
    rig.run(3);
    CHECK(rig.alert.count() == 0);
    rig.player.view.onGround = false;
    rig.pool[0].cur.onGround = true;
    rig.run(3);
    CHECK(rig.alert.count() == 0);
    rig.pool[0].cur.onGround = false;
    rig.run(3);
    CHECK(rig.alert.count() == 1);

    // Lined up 1.5 NM out, descending: the system knows the runway, also with placed aircraft only.
    const VectorNavDb db = gridNavDb();
    const FlatTerrain terrain;
    const Airport& field = db.airports[40];
    const Runway& r = field.runways.front();
    const LatLon out = away({r.thrLatDeg, r.thrLonDeg}, r.headingTrueDeg + 180, nmToM(1.5));
    for (TrafficDensity density : {TrafficDensity::Off, TrafficDensity::Normal}) {
        TrafficOptions o = normalOptions(density);
        o.placed = {placement("c172p", at(90, 90), 9000, 0, 100)};
        auto system = std::make_unique<TrafficSystem>();
        system->configure(o, db, terrain, shippedTypes());
        for (float aglFt : {300.0f, 500.0f}) {
            CAPTURE(aglFt);
            AlertRig final;
            final.player = flying(out, r.thrElevFt + aglFt, 80, r.headingTrueDeg, -400);
            final.player.view.altAglFt = aglFt;
            CHECK(system->playerOnFinal(final.player.view));
            final.put(0, out, r.thrElevFt + aglFt, r.headingTrueDeg);
            final.pool[0].cur.gsKt = 80;
            final.onFinal = system->playerOnFinal(final.player.view);
            final.run(3);
            CHECK(final.alert.count() == (aglFt < 400 ? 0u : 1u));
        }
        Player elsewhere =
            flying(away(out, r.headingTrueDeg + 90, nmToM(3)), 2000, 80, r.headingTrueDeg);
        CHECK_FALSE(system->playerOnFinal(elsewhere.view));
    }
}

// ---- giving way ---------------------------------------------------------------------------------

TEST_CASE("traffic: 500 converging encounters with a player who holds course") {
    World world;
    TrafficRng rng(2024);
    std::vector<double> slants;
    int close = 0, hits = 0, inside = 0, never = 0, turned = 0, gaveWay = 0, alerted = 0;
    int broken = 0;
    double worst = 1e9;
    std::string first;
    for (int i = 0; i < 500; ++i) {
        const Meeting m = randomMeeting(i, rng);
        const Outcome held = fly(world, m, true);
        close += held.reallyClose ? 1 : 0;
        CHECK(held.asideM < 1);
        CHECK(held.alerted);
        const Outcome o = fly(world, m, false);
        hits += o.hit ? 1 : 0;
        inside += o.ratio < 1 ? 1 : 0;
        never += o.nearest >= 1 ? 1 : 0;
        turned += o.asideM > 20 ? 1 : 0;
        gaveWay += o.gaveWay ? 1 : 0;
        alerted += o.alerted ? 1 : 0;
        worst = std::min(worst, o.ratio);
        slants.push_back(o.slantM);
        if (o.watch.broken && broken++ == 0) first = o.watch.first;
    }
    std::sort(slants.begin(), slants.end());
    char line[240];
    std::snprintf(line, sizeof line,
                  "500 encounters: control %d within 60 m and 100 ft; giving way %d, hits %d, "
                  "smallest %.0f m, 5th percentile %.0f m, smallest share of 200 ft / 0.1 NM %.2f, "
                  "%d never within 500 ft and 0.3 NM, %d also turned, %d alerted",
                  close, gaveWay, hits, slants[0], slants[25], worst, never, turned, alerted);
    MESSAGE(line);
    CHECK(close >= 475);
    CHECK(hits == 0);
    CHECK(inside == 0);
    CHECK_MESSAGE(broken == 0, first);
}

TEST_CASE("traffic: up or down, away from the player") {
    World world;
    const auto upFt = [&](double missFt) {
        const Outcome o =
            fly(world, meeting("c310", 6000, 270, 150, 90, 150, 0, 75, 0, 0, missFt), false);
        CHECK_MESSAGE(o.watch.broken == 0, o.watch.first);
        return o.upFt;
    };
    CHECK(upFt(100) < -200);  // the player slightly above: down
    CHECK(upFt(-100) > 200);  // slightly below: up
}

TEST_CASE("traffic: too late for height alone, it also turns away") {
    constexpr double kMeetS = 15, kReactS = 2, kTrackDeg = 90;
    const double accel = kStdGravityMps2 * std::tan(degToRad(20));
    struct Case {
        const char* name;
        double playerDeg, extraKt;
    };
    const Case cases[] = {{"head-on", 270, 0},
                          {"from the left", 180, 0},
                          {"from the right", 0, 0},
                          {"overtaken", 90, 60}};
    World world;
    for (const char* id : {"c172p", "737"}) {
        CAPTURE(id);
        const TrafficType& t = shippedTypes()[static_cast<size_t>(typeIndex(id))];
        const double gsKt = t.jet() ? 250 : 100, altFt = t.jet() ? 8000 : 3000;
        // What the height change alone could make of it, and the step aside that there is time for:
        // speeding up at g tan 20 deg to 0.4 of the ground speed or 60 m/s.
        const double heightM =
            ftToM(std::max(t.climbFpm, t.descentFpm) / 60.0 * (kMeetS - kReactS));
        const double sideMps = std::min(0.4 * ktToMps(gsKt), 60.0);
        const double rampS = std::min(sideMps / accel, kMeetS - kReactS);
        const double asideM =
            0.5 * accel * rampS * rampS + accel * rampS * (kMeetS - kReactS - rampS);
        for (const Case& c : cases) {
            CAPTURE(c.name);
            const Meeting m =
                meeting(id, altFt, kTrackDeg, gsKt, c.playerDeg, gsKt + c.extraKt, 0, kMeetS);
            CHECK(fly(world, m, true).reallyClose);
            const Outcome o = fly(world, m, false);
            CHECK_FALSE(o.hit);
            CHECK_MESSAGE(o.watch.broken == 0, o.watch.first);
            CHECK(o.asideMeetM > asideM);
            // Crossing, a step to the side counts for about 0.7 of itself.
            CHECK(o.slantM > 1.5 * heightM);
            char line[160];
            std::snprintf(line, sizeof line,
                          "%s %s: closest %.0f m (height alone %.0f m), aside %.0f m (over %.0f m)",
                          id, c.name, o.slantM, heightM, o.asideMeetM, asideM);
            MESSAGE(line);
        }
        // Head-on, the player 30 m to one side: away to the other, banked into the turn.
        for (double side : {1.0, -1.0}) {  // of the aircraft, 1 = it goes to its right
            CAPTURE(side);
            // Heading east, a player 30 m north is on the left.
            const Meeting m =
                meeting(id, altFt, kTrackDeg, gsKt, 270, gsKt, 0, kMeetS, 0, 30 * side);
            Player player = m.player;
            world.start({m.ac}, player.view);
            const LatLon from{m.ac.latDeg, m.ac.lonDeg};
            const LatLon to = away(from, m.ac.trackTrueDeg, 20000);
            double rollRad = 0;
            while (world.tS < kMeetS) {
                player.step();
                world.step(player.view);
                if (world.ticks == 10) rollRad = world.ac().cur.rollRad;
            }
            CHECK(rollRad * side > degToRad(5));
            CHECK(side * crossTrackM({world.ac().cur.latDeg, world.ac().cur.lonDeg}, from, to) >
                  asideM);
        }
    }
}

namespace {

class Ground : public FlatTerrain {
public:
    explicit Ground(double ft) : FlatTerrain(static_cast<float>(ftToM(ft))) {}
};

}  // namespace

TEST_CASE("traffic: giving way never goes down into the terrain") {
    for (double groundFt : {2300.0, 1500.0}) {
        CAPTURE(groundFt);
        const Ground terrain(groundFt);
        Meeting m = meeting("c310", 3000, 270, 150, 90, 150, 0, 75, 0, 0, 100);
        World world;
        world.start({m.ac}, m.player.view, &terrain);
        Player player = m.player;
        Watch watch;
        double lowestFt = 1e9, highestFt = -1e9, asideM = 0;
        while (world.tS < 100) {
            player.step();
            world.step(player.view);
            watch.tick(world.ac(), world.system->type(world.ac().typeIndex));
            lowestFt = std::min(lowestFt, world.ac().cur.altMslFt);
            highestFt = std::max(highestFt, world.ac().cur.altMslFt);
            const LatLon onPath =
                away({m.ac.latDeg, m.ac.lonDeg}, m.ac.trackTrueDeg, ktToMps(m.ac.gsKt) * world.tS);
            asideM =
                std::max(asideM, greatCircleDistM(onPath.latDeg, onPath.lonDeg,
                                                  world.ac().cur.latDeg, world.ac().cur.lonDeg));
        }
        CHECK_MESSAGE(watch.broken == 0, watch.first);
        // 1,000 ft over the ground is the floor, and never above the path only because of it.
        CHECK(lowestFt >= std::min(3000.0, groundFt + 1000) - 0.1);
        if (groundFt > 2000)
            CHECK((highestFt > 3200 || asideM > 100));
        else
            CHECK(lowestFt < 2900);
    }
}

TEST_CASE("traffic: back on the path once it is clear") {
    // The player comes head-on slightly above, then stays 550 ft above the path for two minutes.
    const Meeting m = meeting("c172p", 3000, 90, 100, 270, 100, 0, 60, 0, 0, 100);
    World world, reference;
    world.start({m.ac}, m.player.view);
    TrafficPlacement held = m.ac;
    held.hold = true;
    reference.start({held}, m.player.view);
    Player player = m.player;
    Watch watch;
    double nearestFt = 1e9, leftS = 0, backS = -1, offFt = 0, shallowestFt = -1e9;
    while (world.tS < 420) {
        player.step();
        reference.step(player.view);
        const TrafficPose& path = reference.ac().cur;
        if (world.tS >= 70 && world.tS < 190) {
            player = flying({path.latDeg, path.lonDeg}, path.altMslFt + 550, path.gsKt,
                            radToDeg(path.trackTrueRad));
        } else if (world.tS >= 190 && leftS == 0) {
            leftS = world.tS;
            player = flying(at(80, 80), 3000, 100, 0);
        }
        world.step(player.view);
        watch.tick(world.ac(), world.system->type(world.ac().typeIndex));
        if (world.tS > 71 && leftS == 0) {
            const double upFt = player.view.altMslFt - world.ac().cur.altMslFt;
            if (flatM(world.ac().cur, player.view) < nmToM(0.3))
                nearestFt = std::min(nearestFt, upFt);
            offFt = std::min(offFt, world.ac().cur.altMslFt - path.altMslFt);
            shallowestFt = std::max(shallowestFt, world.ac().cur.altMslFt - path.altMslFt);
        }
        if (backS < 0 && leftS > 0 && !world.system->givingWay(0)) backS = world.tS - leftS;
    }
    CHECK_MESSAGE(watch.broken == 0, watch.first);
    CHECK(offFt < -200);        // it was below its path ...
    CHECK(shallowestFt < -50);  // ... and did not come back up while that was under 600 ft
    CHECK(nearestFt >= 549);
    CHECK(backS >= 0);
    CHECK(backS < 180);
    CHECK(samePose(world.ac().cur, reference.ac().cur));
}

TEST_CASE("traffic: the way back is not taken through the player") {
    const TrafficType& type = shippedTypes()[static_cast<size_t>(typeIndex("c182"))];
    const FlatTerrain terrain;
    TrafficPose path;
    path.latDeg = kLat0Deg;
    path.lonDeg = kLon0Deg;
    path.altMslFt = 3000;
    path.trackTrueRad = static_cast<float>(degToRad(90));
    path.gsKt = 120;
    // 1,050 ft above its path, and the player between the two: clear of both, so only the way
    // down is not.
    GiveWay g;
    g.active = true;
    g.upFt = g.wantUpFt = 1050;
    const auto run = [&](double durS, bool there) {
        for (long i = std::lround(durS / kTrafficTickS); i > 0; --i) {
            destinationPoint(path.latDeg, path.lonDeg, path.trackTrueRad,
                             ktToMps(path.gsKt) * kTrafficTickS, path.latDeg, path.lonDeg);
            const Player player = there ? flying({path.latDeg, path.lonDeg}, 3520, 120, 90)
                                        : flying(at(90, 90), 3000, 120, 90);
            stepGiveWay(g, path, 0, type, player.view, true, terrain);
        }
    };
    run(120, true);
    CHECK(g.upFt == 1050);
    run(180, false);
    CHECK_FALSE(g.active);
    CHECK(g.upFt == 0);
}

TEST_CASE("traffic: without a conflict, or held, an aircraft keeps its path to the bit") {
    const Meeting m = meeting("c172p", 3000, 90, 100, 200, 120, 0, 60);
    TrafficPlacement held = m.ac;
    held.hold = true;
    // The same aircraft again, 3 NM to the north: never a conflict.
    TrafficPlacement other = m.ac;
    other.latDeg += 3.0 / 60.0;
    World world, alone;
    world.start({held, other}, m.player.view);
    alone.start({held, other}, flying(at(90, 90), 3000, 0, 0).view);
    Player player = m.player;
    const Player far = flying(at(90, 90), 3000, 0, 0);
    bool met = false;
    while (world.tS < 100) {
        player.step();
        world.step(player.view);
        alone.step(far.view);
        met = met || flatM(world.ac().cur, player.view) < 200;
        REQUIRE(samePose(world.ac(0).cur, alone.ac(0).cur));
        REQUIRE(samePose(world.ac(1).cur, alone.ac(1).cur));
        REQUIRE_FALSE(world.system->givingWay(0));
    }
    CHECK(met);
}

TEST_CASE("traffic: nobody gives way to a player on the ground") {
    // Just over the player's head.
    const Meeting m = meeting("c172p", 300, 90, 100, 0, 0, 0, 50);
    Player player = m.player;
    player.view.altMslFt = 0;
    player.view.onGround = true;
    World world;
    world.start({m.ac}, player.view);
    while (world.tS < 70) {
        world.step(player.view);
        REQUIRE_FALSE(world.system->givingWay(0));
    }
}

namespace {

// Steers at where the aircraft will be: 6 deg/s of turn, up to 3,000 fpm up or down.
void steerAt(Player& player, const TrafficPose& a) {
    const RelativeMotion m = relativeMotion(a, player.view);
    const double ve = ktToMps(a.gsKt) * std::sin(a.trackTrueRad);
    const double vn = ktToMps(a.gsKt) * std::cos(a.trackTrueRad);
    double tS = 0;
    for (int k = 0; k < 6; ++k)
        tS = std::hypot(m.eastM + ve * tS, m.northM + vn * tS) / ktToMps(player.view.gsKt);
    const double turn = degToRad(6) * kTrafficTickS;
    const double wantRad = std::atan2(m.eastM + ve * tS, m.northM + vn * tS);
    player.view.trackTrueRad = static_cast<float>(
        wrap2Pi(player.view.trackTrueRad +
                std::clamp(wrapPi(wantRad - player.view.trackTrueRad), -turn, turn)));
    player.view.vsFpm = static_cast<float>(std::clamp(
        (m.upFt + a.vsFpm / 60.0 * tS) / std::max(tS, kTrafficTickS) * 60, -3000.0, 3000.0));
}

// One run of an attacker, with the alert beside it as the game has it: what was on the HUD when it
// hit is what the last tick left there.
struct Attack {
    bool hit = false, earlyAlert = false;  // earlyAlert: before the attack began
    double atS = 0;
    double warnS = 0;   // shown without a break until the hit, 0 = not shown at the hit
    double firstS = 0;  // since it was first shown
    std::string story;  // the last 15 s, one line a second
};

Attack attack(World& world, const TrafficPlacement& ac, Player player, double fromS) {
    Attack out;
    TrafficAlert alert;
    world.start({ac}, player.view);
    const AircraftShape shape = shippedTypes()[static_cast<size_t>(typeIndex("c172p"))].shape;
    double sinceS = -1, shownS = -1;
    std::vector<std::string> lines;
    while (world.tS < 300) {
        if (world.tS >= fromS) steerAt(player, world.ac().cur);
        const PlayerView last = player.view;
        player.step();
        world.step(player.view);
        const bool hit = sweptHit(poseOf(last), poseOf(player.view), world.ac().prev,
                                  world.ac().cur, shape, shape);
        if (hit || world.ticks % 10 == 0) {
            const RelativeMotion m = relativeMotion(world.ac().cur, player.view);
            const Encounter e = predict(m, kNearNm, kNearFt, kAlertS);
            const double distM = std::hypot(m.eastM, m.northM);
            const double closingMps =
                -(m.eastM * m.eastMps + m.northM * m.northMps) / std::max(distM, 1.0);
            char text[120];
            std::snprintf(text, sizeof text,
                          "\n  t=%.1f %.0f m %+.0f ft closing %.0f kt predicts %.0f s shown %d",
                          world.tS, distM, m.upFt, mpsToKt(closingMps),
                          e.conflict ? e.startS : -1.0, alert.active());
            lines.push_back(text);
        }
        if (hit) {
            out.hit = true;
            out.atS = world.tS;
            out.warnS = sinceS < 0 ? 0 : world.tS - sinceS;
            out.firstS = shownS < 0 ? 0 : world.tS - shownS;
            break;
        }
        alert.update(world.system->aircraft(), player.view, false, world.tS);
        if (!alert.active())
            sinceS = -1;
        else if (sinceS < 0)
            sinceS = world.tS;
        if (alert.active() && shownS < 0) shownS = world.tS;
        out.earlyAlert = out.earlyAlert || (alert.active() && world.tS < fromS);
    }
    for (size_t i = lines.size() > 16 ? lines.size() - 16 : 0; i < lines.size(); ++i)
        out.story += lines[i];
    return out;
}

// The hits of a kind of attacker, and how long each was warned.
struct Warnings {
    std::vector<double> warnS, firstS;
    int unwarned = 0;
    std::string worst;  // the story of the shortest warning
    double worstS = 1e9;

    void add(const Attack& a, std::uint32_t seed, double gsKt) {
        if (!a.hit) return;
        warnS.push_back(a.warnS);
        firstS.push_back(a.firstS);
        unwarned += a.warnS > 0 ? 0 : 1;
        if (a.warnS >= worstS) return;
        worstS = a.warnS;
        char head[100];
        std::snprintf(head, sizeof head, "seed %u at %.0f kt, hit at %.1f s, warned %.1f s", seed,
                      gsKt, a.atS, a.warnS);
        worst = head + a.story;
    }
    std::string summary(const char* who) {
        std::sort(warnS.begin(), warnS.end());
        std::sort(firstS.begin(), firstS.end());
        const size_t n = warnS.size(), mid = n / 2;
        char line[200];
        std::snprintf(line, sizeof line,
                      "%s: %zu of 60 hit, %d with no alert; alert unbroken to the hit: smallest "
                      "%.1f s, median %.1f s; first alert: smallest %.1f s, median %.1f s",
                      who, n, unwarned, n ? warnS[0] : 0.0, n ? warnS[mid] : 0.0,
                      n ? firstS[0] : 0.0, n ? firstS[mid] : 0.0);
        return line;
    }
};

constexpr double kAttackerKt[3] = {120, 200, 300};

}  // namespace

TEST_CASE("traffic: a player who sets out to hit an aircraft can, and is warned first") {
    World world;
    Warnings chase;
    int heldHits = 0;
    for (std::uint32_t run = 0; run < 70; ++run) {
        const bool hold = run >= 60;  // the control: the same against one that stays
        const std::uint32_t seed = run % 60 + 1;
        const double gsKt = hold ? 200 : kAttackerKt[seed % 3];
        TrafficRng rng(seed);
        const TrafficPlacement ac =
            placement("c172p", at(0, 0), 3000, rng.uniform(0, 360), 100, hold);
        const Player player = flying(away(at(0, 0), rng.uniform(0, 360), nmToM(rng.uniform(2, 4))),
                                     3000 + rng.uniform(-1000, 1000), gsKt, rng.uniform(0, 360));
        const Attack a = attack(world, ac, player, 0);
        if (hold)
            heldHits += a.hit ? 1 : 0;
        else
            chase.add(a, seed, gsKt);
    }
    MESSAGE(chase.summary("chasing"));
    MESSAGE("held control: " << heldHits << " of 10 hit");
    CHECK(chase.warnS.size() >= 48);
    CHECK_MESSAGE(chase.unwarned == 0, chase.worst);
    CHECK_MESSAGE(chase.worstS >= 5, chase.worst);
}

TEST_CASE("traffic: a player who passes clear and then turns in is warned before the hit") {
    World world;
    Warnings turnIn;
    int early = 0;
    for (std::uint32_t seed = 1; seed <= 60; ++seed) {
        TrafficRng rng(1000 + seed);
        const double gsKt = kAttackerKt[seed % 3], trackDeg = rng.uniform(0, 360);
        const double playerDeg = trackDeg + 180 * rng.index(2);
        const bool aside = rng.index(2) == 0;  // else above or below
        const double fromS = rng.uniform(30, 60), side = rng.index(2) ? 1 : -1;
        const double crossNm = aside ? rng.uniform(0.5, 1.0) : rng.uniform(0, 0.1);
        const double upFt = aside ? rng.uniform(-200, 200) : side * rng.uniform(600, 1000);
        // Where the player is, abeam or nearly, when it turns in.
        LatLon p = away(at(0, 0), trackDeg, ktToMps(100) * fromS + nmToM(rng.uniform(-0.3, 0.3)));
        p = away(p, trackDeg + 90 * side, nmToM(crossNm));
        p = away(p, playerDeg + 180, ktToMps(gsKt) * fromS);
        const Attack a = attack(world, placement("c172p", at(0, 0), 3000, trackDeg, 100),
                                flying(p, 3000 + upFt, gsKt, playerDeg), fromS);
        early += a.earlyAlert ? 1 : 0;
        turnIn.add(a, seed, gsKt);
    }
    MESSAGE(turnIn.summary("turning in"));
    CHECK(early == 0);  // the pass itself is harmless
    CHECK(turnIn.warnS.size() >= 30);
    CHECK_MESSAGE(turnIn.unwarned == 0, turnIn.worst);
}

namespace {

// Flat at sea level until told otherwise; then high ground inside a circle.
class Mountain : public FlatTerrain {
public:
    bool there = false;
    LatLon middle;
    float highM = 0;
    float elevationM(double latDeg, double lonDeg) const override {
        const bool in =
            there && greatCircleDistM(latDeg, lonDeg, middle.latDeg, middle.lonDeg) < nmToM(5);
        return in ? highM : 0.0f;
    }
};

}  // namespace

TEST_CASE("traffic: giving way while the path climbs over terrain and is extended") {
    const VectorNavDb db = gridNavDb();
    Mountain terrain;
    auto system = std::make_unique<TrafficSystem>();
    auto reference = std::make_unique<TrafficSystem>();
    Player player = flying(at(0, 0), 3500, 0, 0);
    for (TrafficSystem* s : {system.get(), reference.get()}) {
        s->configure(normalOptions(), db, terrain, shippedTypes());
        s->reset(player.view, 3);
    }
    int slot = -1;
    for (int i = 0; i < kMaxTraffic && slot < 0; ++i)
        if (system->aircraft()[static_cast<size_t>(i)].active()) slot = i;
    REQUIRE(slot >= 0);
    const TrafficAircraft& a = system->aircraft()[static_cast<size_t>(slot)];
    const TrafficAircraft& ref = reference->aircraft()[static_cast<size_t>(slot)];
    const std::uint32_t id = a.id;
    system->pinUntil(id, 1e9);
    reference->pinUntil(id, 1e9);
    const TrafficType& type = system->type(a.typeIndex);
    const double startAltFt = a.cur.altMslFt;
    terrain.there = true;
    terrain.middle = away({a.cur.latDeg, a.cur.lonDeg}, radToDeg(a.cur.trackTrueRad), nmToM(30));
    terrain.highM = static_cast<float>(ftToM(startAltFt + 500));

    // Every 100 s for 25 minutes the player comes at it head-on, then leaves it alone.
    Player grounded = player;
    grounded.view.onGround = true;
    Watch watch;
    int encounters = 0;
    bool gave = false, gaveClimbing = false;
    double distNm = 0, offM = 0;
    constexpr long kTicks = 24000;
    for (long tick = 1; tick <= kTicks; ++tick) {
        const double tS = static_cast<double>(tick) * kTrafficTickS;
        if (tick % 1000 == 100 && tick < 15000) {
            const LatLon ahead =
                away({ref.cur.latDeg, ref.cur.lonDeg}, radToDeg(ref.cur.trackTrueRad), nmToM(2.5));
            player = flying(ahead, ref.cur.altMslFt + (encounters % 2 ? 100 : -100), ref.cur.gsKt,
                            radToDeg(ref.cur.trackTrueRad) + 180, ref.cur.vsFpm);
            ++encounters;
        } else if (tick % 1000 == 700) {
            player = flying(at(200, 200), 3500, 0, 0);
        }
        player.step();
        system->tick(player.view, tS);
        reference->tick(grounded.view, tS);
        REQUIRE(a.id == id);
        REQUIRE(ref.id == id);
        watch.tick(a, type);
        const bool giving = system->givingWay(slot);
        gave = gave || giving;
        gaveClimbing = gaveClimbing || (giving && ref.cur.vsFpm > 200);
        offM = std::max(
            offM, greatCircleDistM(a.cur.latDeg, a.cur.lonDeg, ref.cur.latDeg, ref.cur.lonDeg));
        distNm += mToNm(ktToMps(ref.cur.gsKt) * kTrafficTickS);
    }
    CHECK_MESSAGE(watch.broken == 0, watch.first);
    CHECK(encounters > 10);
    CHECK(gave);
    CHECK(gaveClimbing);
    CHECK(offM < 1100);
    CHECK(ref.cur.altMslFt > startAltFt + 1500);
    CHECK(distNm > 60);  // further than one path goes
    CHECK_FALSE(system->givingWay(slot));
    CHECK(samePose(a.cur, ref.cur));
}

TEST_CASE("traffic: giving way and the alert allocate nothing and repeat exactly") {
    const Meeting m = meeting("c172p", 3000, 90, 100, 270, 150, 0, 60);
    TrafficPlacement held = m.ac;
    held.hold = true;
    held.latDeg += 0.1 / 60.0;
    World a, b;
    a.start({m.ac, held}, m.player.view);
    b.start({m.ac, held}, m.player.view);
    TrafficAlert alert;
    Player player = m.player;
    bool gave = false;
    std::size_t allocations = 0;
    while (a.tS < 120) {
        player.step();
        const std::size_t before = fsim::test::allocationCount();
        a.step(player.view);
        alert.update(a.system->aircraft(), player.view, false, a.tS);
        allocations += fsim::test::allocationCount() - before;
        b.step(player.view);
        gave = gave || a.system->givingWay(0);
        REQUIRE(samePose(a.ac().cur, b.ac().cur));
    }
    CHECK(gave);
    CHECK(alert.count() == 1);
    CHECK(allocations == 0);
}

// ---- A5: enroute traffic gives way to other traffic ----------------------------------------------

namespace {

// Level flight through (0, 0) at time meetS.
struct Line {
    LatLon from;
    double altFt = 0, trackDeg = 0, gsKt = 0;

    Line(double atAltFt, double track, double iasKt, double meetS)
        : altFt(atAltFt), trackDeg(track), gsKt(tasKtFromIas(iasKt, atAltFt)) {
        from = away(at(0, 0), trackDeg + 180, ktToMps(gsKt) * meetS);
        trackDeg = radToDeg(initialBearingTrueRad(from.latDeg, from.lonDeg, kLat0Deg, kLon0Deg));
    }
    TrafficPose pose(double tS) const {
        TrafficPose p;
        const LatLon at = away(from, trackDeg, ktToMps(gsKt) * tS);
        p.latDeg = at.latDeg;
        p.lonDeg = at.lonDeg;
        p.altMslFt = altFt;
        p.trackTrueRad = p.headingTrueRad = static_cast<float>(degToRad(trackDeg));
        p.gsKt = static_cast<float>(gsKt);
        return p;
    }
    // The same as a path, for add().
    TrafficPath path(const TrafficType& t, double iasKt, double durS) const {
        const LatLon to = away(from, trackDeg, ktToMps(gsKt) * durS);
        std::array<TrafficPathPoint, 2> pts{};
        pts[0] = {from.latDeg, from.lonDeg, altFt, static_cast<float>(iasKt)};
        pts[1] = {to.latDeg, to.lonDeg, altFt, static_cast<float>(iasKt)};
        TrafficPath path;
        REQUIRE(path.build(pts.data(), 2, t, {}));
        return path;
    }
};

// As max(sideways / radiusNm, height / heightFt): >= 1 is kept apart.
double apart(const TrafficPose& a, const TrafficPose& b, double radiusNm, double heightFt) {
    return std::max(nmBetween(a.latDeg, a.lonDeg, b.latDeg, b.lonDeg) / radiusNm,
                    std::fabs(a.altMslFt - b.altMslFt) / heightFt);
}

}  // namespace

TEST_CASE("traffic: an enroute aircraft gives way to an airport one, which stays where driven") {
    World world;
    TrafficRng rng(5);
    const Player player = flying(at(0, -8), 20000, 0, 0);  // near enough to keep them
    int near = 0, close = 0, gaveWay = 0;
    double worst = 1e9;
    constexpr int kRuns = 200;
    for (int i = 0; i < kRuns; ++i) {
        const int ti = i % static_cast<int>(shippedTypes().size());
        const TrafficType& t = shippedTypes()[static_cast<size_t>(ti)];
        const double altFt = rng.uniform(3000, 9000), meetS = rng.uniform(70, 110);
        const double trackDeg = rng.uniform(0, 360);
        const double iasKt = rng.uniform(t.minKt, t.cruiseKt);
        const Line mine(altFt, trackDeg, iasKt, meetS);
        const Line theirs(altFt + rng.uniform(-200, 200), trackDeg + rng.uniform(40, 320),
                          rng.uniform(80, 210), meetS);
        world.start({}, player.view);
        const std::uint32_t id =
            world.system->add(TrafficState::Enroute, ti, mine.path(t, iasKt, meetS + 60), 0, 0);
        const std::uint32_t other =
            world.system->addDriven(TrafficState::Arrival, typeIndex("737"), theirs.pose(0), 0);
        REQUIRE(id != 0);
        REQUIRE(other != 0);
        double closest = 1e9, tight = 1e9;
        bool moved = false;
        while (world.tS < meetS + 30) {
            const TrafficPose next = theirs.pose(world.tS + kTrafficTickS);
            world.system->drive(other, next, true);
            world.step(player.view);
            REQUIRE(samePose(world.ac(1).cur, next));
            moved = moved || world.system->givingWay(0);
            closest = std::min(closest, apart(world.ac(0).cur, world.ac(1).cur, 0.5, 500));
            tight = std::min(tight, apart(world.ac(0).cur, world.ac(1).cur, 0.25, 300));
        }
        gaveWay += moved ? 1 : 0;
        near += closest < 1 ? 1 : 0;
        close += tight < 1 ? 1 : 0;
        worst = std::min(worst, closest);
    }
    char line[160];
    std::snprintf(line, sizeof line,
                  "%d encounters: gave way %d, inside 0.5 NM and 500 ft %d, inside 0.25 NM and "
                  "300 ft %d, smallest share %.2f",
                  kRuns, gaveWay, near, close, worst);
    MESSAGE(line);
    CHECK(gaveWay >= kRuns * 9 / 10);
    CHECK(near <= kRuns / 10);  // as with the player: 45 s is short for a light aircraft
    CHECK(close == 0);
}

TEST_CASE("traffic: of two enroute aircraft the one in the higher slot moves, near an airport") {
    World world;
    const Player player = flying(at(0, -8), 20000, 0, 0);
    const int ti = typeIndex("c182");
    const TrafficType& t = shippedTypes()[static_cast<size_t>(ti)];
    const Line east(5500, 90, 130, 90), west(5500, 270, 130, 90);
    const TrafficPath first = east.path(t, 130, 300);
    for (const bool airport : {true, false}) {
        CAPTURE(airport);
        world.start({}, player.view);
        world.tS = 0;
        REQUIRE(world.system->add(TrafficState::Enroute, ti, first, 0, 0) != 0);
        REQUIRE(world.system->add(TrafficState::Enroute, ti, west.path(t, 130, 300), 0, 0) != 0);
        // Any airport aircraft, far from both.
        TrafficPose other;
        other.latDeg = at(0, 7).latDeg;
        other.lonDeg = at(0, 7).lonDeg;
        other.altMslFt = 1000;
        if (airport) REQUIRE(world.system->addDriven(TrafficState::Departure, ti, other, 0) != 0);
        bool moved = false;
        double closest = 1e9, alongM = 0;
        std::size_t allocations = 0;
        while (world.tS < 180) {
            const double gsKt = world.ac(0).cur.gsKt;
            const std::size_t before = fsim::test::allocationCount();
            world.step(player.view);
            allocations += fsim::test::allocationCount() - before;
            alongM += ktToMps(gsKt) * kTrafficTickS;
            const TrafficPose onPath = first.sample(alongM);
            REQUIRE(world.ac(0).cur.latDeg == onPath.latDeg);
            REQUIRE(world.ac(0).cur.lonDeg == onPath.lonDeg);
            REQUIRE(world.ac(0).cur.altMslFt == onPath.altMslFt);
            moved = moved || world.system->givingWay(1);
            closest = std::min(closest, apart(world.ac(0).cur, world.ac(1).cur, 0.5, 500));
        }
        CHECK(moved == airport);
        CHECK_FALSE(world.system->givingWay(0));
        CHECK_FALSE(world.system->givingWay(1));  // back on its path
        CHECK((closest >= 1) == airport);
        CHECK(allocations == 0);
    }
}

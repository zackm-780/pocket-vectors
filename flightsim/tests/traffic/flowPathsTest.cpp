// A5: the paths and motions of airport traffic, for every shipped type, and the clear-of-each-other
// test of their future positions.

#include <doctest/doctest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "traffic/AirportOps.h"
#include "traffic/FlowPaths.h"
#include "traffic/allocCounter.h"
#include "traffic/trafficFixture.h"

using namespace fsim;
using namespace fsim::traffic;
using namespace fsim::traffic::test;

namespace {

constexpr double kHdgDeg = 70;
constexpr double kTan3 = 0.0524077793;

class Ground : public FlatTerrain {  // flat, but for one hill
public:
    float levelM = 0, hillM = 0;
    LatLon hill;
    float elevationM(double latDeg, double lonDeg) const override {
        if (hillM > 0 && nmBetween(latDeg, lonDeg, hill.latDeg, hill.lonDeg) < 0.6) return hillM;
        return levelM;
    }
};

struct Wind {
    const char* name;
    double offDeg, kt;  // from, off the landing direction
};
constexpr Wind kWinds[] = {{"calm", 0, 0}, {"head", 0, 15}, {"tail", 180, 10}, {"cross", 90, 12}};

// One runway, with its frame and a type on it.
struct Field {
    Airport airport;
    FieldRunways runways;
    Ground ground;
    FlowSite site;

    Field(const TrafficType& type, double lengthFt, const Wind& wind, double elevFt = 0,
          bool right = false) {
        airport.ident = "KAAA";
        airport.latDeg = kLat0Deg;
        airport.lonDeg = kLon0Deg;
        airport.elevFt = static_cast<float>(elevFt);
        addRunway(airport, kHdgDeg, static_cast<float>(lengthFt), type.hardRunwayOnly);
        if (right) airport.ops.rightTraffic = {airport.runways[0].ident};
        runways.build(airport);
        ground.levelM = static_cast<float>(ftToM(elevFt));
        site = {&runways,
                0,
                &type,
                &ground,
                {static_cast<float>(wrap360(kHdgDeg + wind.offDeg)), static_cast<float>(wind.kt)}};
    }
    RunwayPos where(const TrafficPose& p) const { return runways.position(0, p.latDeg, p.lonDeg); }
    double aglFt(const TrafficPose& p) const {
        return p.altMslFt - mToFt(ground.elevationM(p.latDeg, p.lonDeg));
    }
};

// Follows one aircraft from motion to motion, and notes the first jump.
struct Follow {
    const Field& f;
    TrafficPose pose;
    std::string broken;
    bool started = false;

    void next(const TrafficPose& p, const char* what) {
        const TrafficType& t = *f.site.type;
        if (started) {
            const double movedM = greatCircleDistM(pose.latDeg, pose.lonDeg, p.latDeg, p.lonDeg);
            const double gsKt = std::max(pose.gsKt, p.gsKt);
            check(movedM <= ktToMps(gsKt) * kTrafficTickS + 0.6, what, "position", movedM);
            const double riseFt = p.altMslFt - pose.altMslFt;
            const double rateFpm = std::max(t.climbFpm, t.descentFpm);
            check(std::fabs(riseFt) <= rateFpm / 600 + 1, what, "height", riseFt);
            const double turnDeg = radToDeg(wrapPi(double(p.headingTrueRad) - pose.headingTrueRad));
            check(std::fabs(turnDeg) <= 4, what, "heading", turnDeg);
            check(std::fabs(p.gsKt - pose.gsKt) <= 1, what, "speed", p.gsKt - pose.gsKt);
            const double pitchDeg = radToDeg(p.pitchRad - pose.pitchRad);
            check(std::fabs(pitchDeg) <= 1, what, "pitch", pitchDeg);
        }
        check(f.aglFt(p) >= -0.01, what, "below the surface", f.aglFt(p));
        pose = p;
        started = true;
    }
    void check(bool ok, const char* what, const char* which, double value) {
        if (!ok && broken.empty())
            broken = std::string(what) + ": " + which + " " + std::to_string(value);
    }
    void fly(const AirPath& a, const char* what, double fromM = 0, double toM = 1e9) {
        double distM = fromM;
        if (!started) next(a.path.sample(distM), what);
        while (distM < std::min(toM, a.path.lengthM()))
            next(flyPath(f.site, a.path, distM, pose), what);
    }
    void run(const SurfaceMove& m, const char* what) {
        for (double t = kTrafficTickS; t < m.durationS; t += kTrafficTickS)
            next(m.pose(f.site, t), what);
        next(m.pose(f.site, m.durationS), what);
    }
};

std::unique_ptr<AirPath> newPath() {
    return std::make_unique<AirPath>();
}

// Where the air path at `a` ends, as it is flown there.
TrafficPose atEnd(const AirPath& a) {
    return a.path.sample(a.path.lengthM());
}

}  // namespace

TEST_CASE("flow paths: every kind for every type, on every runway it takes, in every wind") {
    int built = 0;
    std::string failed;
    for (const TrafficType& t : shippedTypes())
        for (const double lengthFt : {double(t.minRunwayFt), 11000.0})
            for (const double elevFt : {0.0, 4000.0})
                for (const Wind& wind : kWinds) {
                    const auto field = std::make_unique<Field>(t, lengthFt, wind, elevFt);
                    const FlowSite& s = field->site;
                    const auto note = [&](bool ok, const char* kind) {
                        built += ok ? 1 : 0;
                        if (!ok)
                            failed += t.id + " " + std::to_string(int(lengthFt)) + " ft at " +
                                      std::to_string(int(elevFt)) + " " + wind.name + ": " + kind +
                                      "\n";
                        return ok;
                    };
                    auto path = newPath(), other = newPath();
                    note(finalPath(s, 12, -1, *other), "join left");
                    note(finalPath(s, 14, 1, *other), "join right");
                    if (!note(finalPath(s, 12, 0, *path), "final")) continue;
                    SurfaceMove landing, takeoff;
                    note(landingMove(s, atEnd(*path), landing), "landing");
                    const double startM = s.runways->operator[](0).startM + 25;
                    const SurfaceMove lineUp = lineUpMove(s, startM, 1);
                    const double fromM = lineUp.alongM(lineUp.durationS);
                    if (!note(takeoffMove(s, fromM, lineUp.endMps, takeoff), "takeoff")) continue;
                    const double liftM = takeoff.alongM(takeoff.durationS);
                    note(liftM <= 0.8 * (*s.runways)[0].endM, "airborne by 80 %");
                    for (const double turnDeg : {0.0, 90.0, -135.0, 180.0})
                        note(departurePath(s, liftM, turnDeg, 15, *other), "departure");
                    note(entryPath(s, 8, *other), "entry");
                    const TrafficPose onFinal = path->path.sample(path->path.lengthM() - 3000);
                    note(goAroundPath(s, onFinal, 1, *other), "go-around right");
                    note(goAroundPath(s, onFinal, -1, *other), "go-around left");
                    note(breakOffPath(s, onFinal, 1, *other), "break off");
                    if (!note(patternPath(s, liftM, 0, 0, *path), "pattern")) continue;
                    note(patternPath(s, liftM, 3, 1, *other), "long pattern");
                    const TrafficPose downwind = path->path.sample(path->baseM - 800);
                    note(extendPath(s, downwind, 3, *other), "extend");
                }
    CHECK_MESSAGE(failed.empty(), failed);
    CHECK(built > 1000);
}

TEST_CASE("flow paths: the final is on the centerline and on 3 degrees") {
    for (const TrafficType& t : shippedTypes())
        for (const Wind& wind : kWinds) {
            CAPTURE(t.id);
            CAPTURE(wind.name);
            const auto field = std::make_unique<Field>(t, 11000, wind);
            const double aimM = 300;
            auto path = newPath();
            for (const int kind : {0, 1, 2}) {
                CAPTURE(kind);
                if (kind < 2)
                    REQUIRE(finalPath(field->site, 12, kind, *path));
                else
                    REQUIRE(patternPath(field->site, 900, 0, 0, *path));
                const double levelFt =
                    kind < 2 ? (t.jet() ? 3000 : 1500) : patternAltMslFt(field->airport, t.jet());
                double offM = 0, offFt = 0;
                for (double d = path->finalM + 50; d < path->path.lengthM(); d += 100) {
                    const TrafficPose p = path->path.sample(d);
                    const RunwayPos at = field->where(p);
                    const double glideFt = mToFt((aimM - at.alongM) * kTan3);
                    offM = std::max(offM, std::fabs(at.rightM));
                    offFt = std::max(offFt, std::fabs(p.altMslFt - std::min(levelFt, glideFt)));
                }
                CHECK(offM < 1);
                CHECK(offFt < 5);
                const TrafficPose end = atEnd(*path);
                CHECK(field->aglFt(end) == doctest::Approx(t.jet() ? 25 : 12).epsilon(0.05));
                CHECK(path->thrM < path->path.lengthM());
                CHECK(field->where(path->path.sample(path->thrM)).alongM ==
                      doctest::Approx(0).epsilon(1));
            }
        }
}

TEST_CASE("flow paths: landing, takeoff and the way off, on long runways and the shortest") {
    for (const TrafficType& t : shippedTypes())
        for (const double lengthFt : {double(t.minRunwayFt), 11000.0})
            for (const Wind& wind : kWinds) {
                CAPTURE(t.id);
                CAPTURE(lengthFt);
                CAPTURE(wind.name);
                const auto field = std::make_unique<Field>(t, lengthFt, wind);
                const FlowSite& s = field->site;
                const RunwayEnd& r = field->runways[0];
                auto path = newPath();
                REQUIRE(finalPath(s, 12, 0, *path));
                SurfaceMove landing;
                REQUIRE(landingMove(s, atEnd(*path), landing));
                const double touchM = landing.alongM(landing.touchdownS);
                CHECK(touchM > 0);
                CHECK(touchM <= std::min(r.endM / 3, ftToM(3000)));
                CHECK_FALSE(landing.pose(s, landing.touchdownS - 0.2).onGround);
                CHECK(landing.pose(s, landing.touchdownS + 0.01).onGround);
                for (double tS = 0; tS <= landing.durationS; tS += 0.5)
                    REQUIRE(std::fabs(field->where(landing.pose(s, tS)).rightM) < 1);
                CHECK(mpsToKt(landing.endMps) == doctest::Approx(8).epsilon(0.01));
                const double offM = landing.alongM(landing.durationS);
                const ExitPlan exit = chooseExit(s, offM, nullptr, 0);
                const SurfaceMove vacate = vacateMove(s, offM, exit.rollOnM, exit.side);
                // Off the pavement before its end, and standing 60 m clear of it.
                const RunwayPos stop = field->where(vacate.pose(s, vacate.durationS));
                CHECK(stop.alongM < r.endM);
                CHECK(std::fabs(stop.rightM) == doctest::Approx(r.halfWidthM + 60).epsilon(0.01));
                CHECK(vacate.pose(s, vacate.durationS).gsKt < 0.1);

                SurfaceMove takeoff;
                const SurfaceMove lineUp = lineUpMove(s, r.startM + 25, exit.side);
                REQUIRE(takeoffMove(s, lineUp.alongM(lineUp.durationS), lineUp.endMps, takeoff));
                CHECK(takeoff.alongM(takeoff.durationS) <= 0.8 * r.endM);
                // A takeoff given up stops on the runway.
                const SurfaceMove brake = brakeMove(s, takeoff.alongM(3), takeoff.at(3).vMps);
                CHECK(brake.alongM(brake.durationS) < r.endM);
            }
}

TEST_CASE("flow paths: no jump from the arrival round to the next landing") {
    for (const TrafficType& t : shippedTypes())
        for (const Wind& wind : kWinds) {
            CAPTURE(t.id);
            CAPTURE(wind.name);
            const auto field = std::make_unique<Field>(t, 11000, wind);
            const FlowSite& s = field->site;
            Follow flight{*field, {}, {}, false};
            auto path = newPath();
            REQUIRE(finalPath(s, 12, 1, *path));
            flight.fly(*path, "arrival");
            SurfaceMove move;
            REQUIRE(landingMove(s, flight.pose, move));
            flight.run(move, "landing");
            double alongM = move.alongM(move.durationS);
            const ExitPlan exit = chooseExit(s, alongM, nullptr, 0);
            move = vacateMove(s, alongM, exit.rollOnM, exit.side);
            flight.run(move, "vacating");
            const double holdM = field->runways[0].startM + 25;
            SurfaceMove back = taxiBackMove(s, move.alongM(move.durationS), exit.side, holdM);
            flight.run(back, "taxiing back");
            CHECK(back.pose(s, back.durationS).gsKt < 0.1);
            const SurfaceMove lineUp = lineUpMove(s, holdM, exit.side);
            const RunwayPos at = field->where(back.pose(s, back.durationS));
            const RunwayPos hold = field->where(lineUp.pose(s, 0));
            CHECK(at.alongM == doctest::Approx(hold.alongM).epsilon(0.001));
            CHECK(at.rightM == doctest::Approx(hold.rightM).epsilon(0.001));
            CHECK(back.pose(s, back.durationS).headingTrueRad ==
                  doctest::Approx(lineUp.pose(s, 0).headingTrueRad));
            flight.run(lineUp, "lining up");
            alongM = lineUp.alongM(lineUp.durationS);
            REQUIRE(takeoffMove(s, alongM, lineUp.endMps, move));
            flight.run(move, "roll");
            REQUIRE(patternPath(s, move.alongM(move.durationS), 0, 0, *path));
            flight.fly(*path, "pattern");
            REQUIRE(landingMove(s, flight.pose, move));
            flight.run(move, "second landing");
            // Touch and go: off again from where the roll would begin to brake.
            SurfaceMove touch;
            REQUIRE(takeoffMove(s, move.alongM(move.brakeS), move.at(move.brakeS).vMps, touch));
            flight.pose = move.pose(s, move.brakeS);
            flight.run(touch, "touch and go");
            REQUIRE(departurePath(s, touch.alongM(touch.durationS), -120, 0, *path));
            flight.fly(*path, "departure");
            CHECK_MESSAGE(flight.broken.empty(), flight.broken);
            CHECK(flight.pose.altMslFt == doctest::Approx(path->path.sample(1e9).altMslFt));
        }
}

TEST_CASE("flow paths: a go-around from a turn starts along the track flown") {
    const auto field = std::make_unique<Field>(shippedTypes().front(), 11000, kWinds[0]);
    const FlowSite& s = field->site;
    auto path = newPath(), other = newPath();
    REQUIRE(finalPath(s, 12, 0, *path));
    for (const double offDeg : {-9.0, 9.0}) {
        TrafficPose from = path->path.sample(path->path.lengthM() - 5000);
        from.trackTrueRad += static_cast<float>(degToRad(offDeg));
        REQUIRE(goAroundPath(s, from, 1, *other));
        const TrafficPose start = other->path.sample(1);
        CHECK(std::fabs(wrapPi(static_cast<double>(start.trackTrueRad) - from.trackTrueRad)) <
              degToRad(3));
    }
}

TEST_CASE("flow paths: no jump into a go-around, an extension or a break-off") {
    for (const TrafficType& t : shippedTypes())
        for (const Wind& wind : kWinds) {
            CAPTURE(t.id);
            CAPTURE(wind.name);
            const auto field = std::make_unique<Field>(t, 11000, wind);
            const FlowSite& s = field->site;
            auto path = newPath(), other = newPath();
            REQUIRE(finalPath(s, 12, 0, *path));
            for (const double leftM : {4000.0, 0.0}) {
                for (const int side : {-1, 1}) {
                    Follow flight{*field, {}, {}, false};
                    flight.fly(*path, "final", path->path.lengthM() - 6000,
                               path->path.lengthM() - leftM);
                    REQUIRE(goAroundPath(s, flight.pose, side, *other));
                    flight.fly(*other, "go-around");
                    CHECK_MESSAGE(flight.broken.empty(), flight.broken);
                }
                Follow flight{*field, {}, {}, false};
                flight.fly(*path, "final", path->path.lengthM() - 6000,
                           path->path.lengthM() - leftM);
                REQUIRE(breakOffPath(s, flight.pose, 1, *other));
                flight.fly(*other, "break-off");
                CHECK_MESSAGE(flight.broken.empty(), flight.broken);
                CHECK(nmBetween(flight.pose.latDeg, flight.pose.lonDeg, kLat0Deg, kLon0Deg) > 8);
            }
            REQUIRE(patternPath(s, 900, 0, 0, *path));
            Follow flight{*field, {}, {}, false};
            flight.fly(*path, "downwind", path->baseM - 2000, path->baseM - 900);
            REQUIRE(extendPath(s, flight.pose, 3, *other));
            flight.fly(*other, "extended");
            CHECK_MESSAGE(flight.broken.empty(), flight.broken);
            CHECK(field->where(flight.pose).alongM < 250);
            CHECK_FALSE(extendPath(s, path->path.sample(path->path.lengthM()), 3, *other));
        }
}

TEST_CASE("flow paths: the pattern is on the right side at the right height") {
    for (const TrafficType& t : shippedTypes())
        for (const bool right : {false, true})
            for (const double lengthFt : {double(t.minRunwayFt), 11000.0}) {
                CAPTURE(t.id);
                CAPTURE(right);
                CAPTURE(lengthFt);
                const auto field = std::make_unique<Field>(t, lengthFt, kWinds[1], 1000, right);
                auto path = newPath();
                REQUIRE(patternPath(field->site, 300, 0, 0, *path));
                const double topFt = patternAltMslFt(field->airport, t.jet());
                const double side = right ? 1 : -1;
                double highestFt = 0, wideM = 0, wrongM = 0, midFt = 0;
                for (double d = 0; d < path->path.lengthM(); d += 100) {
                    const TrafficPose p = path->path.sample(d);
                    const RunwayPos at = field->where(p);
                    highestFt = std::max(highestFt, p.altMslFt);
                    wideM = std::max(wideM, side * at.rightM);
                    wrongM = std::max(wrongM, -side * at.rightM);
                    // Abeam the middle of the runway, on the way back.
                    if (side * at.rightM > 1000 &&
                        std::fabs(at.alongM - 0.5 * field->runways[0].endM) < 60)
                        midFt = p.altMslFt;
                }
                CHECK(highestFt == doctest::Approx(topFt).epsilon(0.001));
                CHECK(midFt > topFt - 100);
                CHECK(wideM >= nmToM(0.8) - 5);
                CHECK(wrongM < 5);
            }
}

TEST_CASE("flow paths: none through high ground") {
    const TrafficType& t = shippedTypes()[static_cast<size_t>(typeIndex("c172p"))];
    const auto field = std::make_unique<Field>(t, 5000, kWinds[0]);
    auto path = newPath();
    REQUIRE(finalPath(field->site, 12, 0, *path));
    field->ground.hill = field->runways.at(0, -nmToM(6), 0);
    field->ground.hillM = 500;
    CHECK_FALSE(finalPath(field->site, 12, 0, *path));
    REQUIRE(patternPath(field->site, 600, 0, 0, *path));
    field->ground.hill = field->runways.at(0, 500, -nmToM(0.8));
    CHECK_FALSE(patternPath(field->site, 600, 0, 0, *path));
}

TEST_CASE("flow paths: the way off keeps clear of people, aircraft and other runways") {
    const TrafficType& t = shippedTypes()[static_cast<size_t>(typeIndex("c172p"))];
    const auto field = std::make_unique<Field>(t, 8000, kWinds[0]);
    CHECK(apronSide(field->runways, 0) == 1);  // the reference point: on the centerline
    Apron apron;
    for (const double alongM : {300.0, 400.0, 500.0})
        apron.points.push_back(field->runways.at(0, alongM, -200));
    field->airport.aprons = {apron};
    REQUIRE(apronSide(field->runways, 0) == -1);
    const ExitPlan plain = chooseExit(field->site, 600, nullptr, 0);
    CHECK(plain.side == -1);
    CHECK(plain.rollOnM == 0);
    const double wM = stopOffsetM(field->runways, 0);
    Spot spots[2] = {{field->runways.at(0, 615, -wM), 100}, {field->runways.at(0, 615, wM), 60}};
    CHECK(chooseExit(field->site, 600, spots, 1).side == 1);
    const ExitPlan on = chooseExit(field->site, 600, spots, 2);
    CHECK(on.rollOnM > 0);
    CHECK(on.free);
    const Spot everywhere[1] = {{field->runways.at(0, 600, 0), 1e6}};
    const ExitPlan none = chooseExit(field->site, 600, everywhere, 1);
    CHECK_FALSE(none.free);
    CHECK(none.rollOnM == 0);
    // A second runway square across, where the roll would end.
    Airport crossed = field->airport;
    crossed.aprons.clear();
    Runway r = crossed.runways[0];
    r.ident = "34";
    r.oppositeIdent.clear();
    r.headingTrueDeg = static_cast<float>(wrap360(kHdgDeg - 90));
    const LatLon from = field->runways.at(0, 650, -600), to = field->runways.at(0, 650, 600);
    r.thrLatDeg = r.startLatDeg = from.latDeg;
    r.thrLonDeg = r.startLonDeg = from.lonDeg;
    r.endLatDeg = to.latDeg;
    r.endLonDeg = to.lonDeg;
    crossed.runways.push_back(r);
    FieldRunways both;
    both.build(crossed);
    FlowSite site = field->site;
    site.runways = &both;
    const ExitPlan past = chooseExit(site, 600, nullptr, 0);
    CHECK(600 + past.rollOnM > 650);
}

TEST_CASE("flow paths: the track is where the aircraft will be") {
    for (const TrafficType& t : shippedTypes())
        for (const Wind& wind : kWinds) {
            CAPTURE(t.id);
            CAPTURE(wind.name);
            const auto field = std::make_unique<Field>(t, 11000, wind);
            auto path = newPath();
            const auto track = std::make_unique<FlightTrack>();
            const double nowS = 1002.3, atS = 1032.3;
            const std::size_t before = fsim::test::allocationCount();
            REQUIRE(patternPath(field->site, 900, 0, 0, *path));
            REQUIRE(finalPath(field->site, 14, 1, *path));
            track->followPath(path->path, 0, atS, nowS);
            chooseExit(field->site, 900, nullptr, 0);
            CHECK(fsim::test::allocationCount() == before);
            REQUIRE(track->first == 200);
            CHECK_FALSE(track->fixes[1].airborne);
            double distM = 0, tS = atS, worstM = 0;
            TrafficPose pose = path->path.sample(0);
            for (int i = 0; i < track->count; ++i) {
                const double fixS = (track->first + i) * FlightTrack::kStepS;
                for (; tS < fixS - 0.05; tS += kTrafficTickS)
                    pose = flyPath(field->site, path->path, distM, pose);
                const FlightTrack::Fix& f = track->fixes[static_cast<size_t>(i)];
                worstM = std::max(worstM,
                                  greatCircleDistM(pose.latDeg, pose.lonDeg, f.latDeg, f.lonDeg));
            }
            CHECK(worstM < 120);
            CHECK(distM > path->path.lengthM() - 500);
        }
}

TEST_CASE("flow paths: a speed limit, flown as the track and the time to go say") {
    for (const char* id : {"A320", "c172p"})
        for (const double offDeg : {30.0, 210.0})
            for (const int side : {0, 1}) {
                CAPTURE(id);
                CAPTURE(offDeg);
                CAPTURE(side);
                const TrafficType& t = shippedTypes()[static_cast<size_t>(typeIndex(id))];
                const auto field = std::make_unique<Field>(t, 11000, Wind{"", offDeg, 20});
                auto path = newPath();
                REQUIRE(finalPath(field->site, 14, side, *path));
                const double thrM = path->thrM, limitKt = 1.2 * t.vrefKt;
                const auto track = std::make_unique<FlightTrack>();
                double distM = 0, nowS = 1000;
                TrafficPose pose = path->path.sample(0);
                double slowestKt = 1e9;
                // To 8 NM, limited to 4 NM, then free again to the threshold.
                const struct {
                    double toM, limitKt;
                } legs[3] = {{thrM - nmToM(8), 0}, {thrM - nmToM(4), limitKt}, {thrM, 0}};
                for (const auto& leg : legs) {
                    CAPTURE(leg.limitKt);
                    track->followPath(path->path, distM, nowS, nowS, leg.limitKt, pose.gsKt);
                    const double etaS =
                        secondsToGo(path->path, distM, leg.toM, leg.limitKt, pose.gsKt);
                    const double fromS = nowS;
                    double worstM = 0, stepKt = 0, offFt = pose.altMslFt, pathOffFt = 0;
                    int compared = 0;
                    while (distM < leg.toM) {
                        const TrafficPose next =
                            flyPath(field->site, path->path, distM, pose, leg.limitKt);
                        nowS += kTrafficTickS;
                        stepKt = std::max(stepKt, std::fabs(double(next.gsKt) - pose.gsKt));
                        offFt += next.vsFpm / 600.0;
                        pathOffFt = std::max(pathOffFt, std::fabs(offFt - next.altMslFt));
                        pose = next;
                        if (leg.limitKt > 0) slowestKt = std::min<double>(slowestKt, pose.gsKt);
                        // At the fixes of the track.
                        const double k = nowS / FlightTrack::kStepS - double(track->first);
                        const long i = std::lround(k);
                        if (std::fabs(k - double(i)) > 0.009 || i >= track->count) continue;
                        const FlightTrack::Fix& f = track->fixes[static_cast<size_t>(i)];
                        ++compared;
                        worstM = std::max(
                            worstM, greatCircleDistM(pose.latDeg, pose.lonDeg, f.latDeg, f.lonDeg));
                    }
                    CHECK(compared > 5);
                    // Where the path is faster, it makes the limit's ground speed by now.
                    if (leg.limitKt > 0 && path->path.iasKtAt(distM) > leg.limitKt + 1) {
                        const double tasKt = tasKtFromIas(limitKt, pose.altMslFt);
                        const double toRad =
                            degToRad(kHdgDeg + offDeg + 180) - double(pose.trackTrueRad);
                        const double crossKt = 20 * std::sin(toRad);
                        const double gsKt =
                            20 * std::cos(toRad) + std::sqrt(tasKt * tasKt - crossKt * crossKt);
                        CHECK(pose.gsKt == doctest::Approx(gsKt).epsilon(0.01));
                    }
                    CHECK(std::fabs(nowS - fromS - etaS) < 2);
                    CHECK(worstM < 100);
                    CHECK(stepKt <= kMaxSpeedChangeKtps * kTrafficTickS + 1e-4);
                    CHECK(pathOffFt < 40);  // the vertical speed keeps it on the path
                }
                // It did slow down, and by enough to matter.
                CHECK(slowestKt < path->path.sample(thrM - nmToM(6)).gsKt - 4);
                CHECK(secondsToGo(path->path, 0, thrM, limitKt) >
                      secondsToGo(path->path, 0, thrM) + 5);
                // The whole arrival is in the track: past its end everything reads as clear.
                track->followPath(path->path, 0, 1000, 1000, limitKt);
                CHECK(track->count < FlightTrack::kFixes);
            }
}

TEST_CASE("flow paths: clear of each other, against small time steps") {
    TrafficRng rng(11);
    const auto a = std::make_unique<FlightTrack>(), b = std::make_unique<FlightTrack>();
    const auto pose = [&](const LatLon& from) {
        Player p = flying(from, rng.uniform(1500, 2500), rng.uniform(60, 250), rng.uniform(0, 360),
                          rng.uniform(-600, 600));
        TrafficPose out;
        out.latDeg = from.latDeg;
        out.lonDeg = from.lonDeg;
        out.altMslFt = p.view.altMslFt;
        out.trackTrueRad = p.view.trackTrueRad;
        out.gsKt = p.view.gsKt;
        out.vsFpm = p.view.vsFpm;
        return out;
    };
    int met = 0;
    for (int run = 0; run < 1000; ++run) {
        a->straight(pose(at(rng.uniform(-2, 2), rng.uniform(-2, 2))), 100, 200);
        b->straight(pose(at(rng.uniform(-2, 2), rng.uniform(-2, 2))), rng.uniform(80, 140), 200);
        const double fromS = rng.uniform(100, 180);
        // In straight lines between the fixes, every 0.05 s.
        bool close = false, nearly = false;
        const auto where = [](const FlightTrack& t, double s, double& lat, double& lon,
                              double& ft) {
            const double k = s / FlightTrack::kStepS - static_cast<double>(t.first);
            const int i = static_cast<int>(std::floor(k));
            if (i < 0 || i + 1 >= t.count) return false;
            const FlightTrack::Fix &p = t.fixes[static_cast<size_t>(i)],
                                   &q = t.fixes[static_cast<size_t>(i + 1)];
            lat = p.latDeg + (k - i) * (double(q.latDeg) - p.latDeg);
            lon = p.lonDeg + (k - i) * (double(q.lonDeg) - p.lonDeg);
            ft = p.altFt + (k - i) * (double(q.altFt) - p.altFt);
            return true;
        };
        for (double s = fromS; s < 400 && !close; s += 0.05) {
            double lat1 = 0, lon1 = 0, ft1 = 0, lat2 = 0, lon2 = 0, ft2 = 0;
            if (!where(*a, s, lat1, lon1, ft1) || !where(*b, s, lat2, lon2, ft2)) continue;
            const double nm = nmBetween(lat1, lon1, lat2, lon2), ft = std::fabs(ft1 - ft2);
            close = nm < 0.645 && ft < 645;
            nearly = nearly || (nm < 0.655 && ft < 655);
        }
        const std::size_t before = fsim::test::allocationCount();
        const bool clear = tracksClear(*a, *b, fromS, kPlanSepNm, kPlanSepFt);
        CHECK(fsim::test::allocationCount() == before);
        met += clear ? 0 : 1;
        if (close) CHECK_FALSE(clear);
        if (!nearly) CHECK(clear);
    }
    CHECK(met > 40);
    CHECK(met < 900);
    // On the ground it doesn't count.
    TrafficPose still = pose(at(0, 0));
    still.onGround = true;
    a->straight(still, 0, 60);
    b->straight(still, 0, 60);
    CHECK(tracksClear(*a, *b, 0, 1, 1000));
}

// U6: the scripted challenge pilot (ChallengePilot.h). Without a data pack it lands a c172p in a
// crosswind at the synthetic XTST. With FSIM_REAL_DATA_DIR=<data root> (nav/, terrain/) it also
// flies every file of assets/challenges, checks that each one passes with gold and prints the
// scores; CI has no pack and skips that part.
#include <doctest/doctest.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <string>
#include <vector>

#include "ChallengePilot.h"
#include "app/FlightSession.h"
#include "core/FlatTerrain.h"
#include "core/SyntheticNavDb.h"
#include "nav/NavDb.h"
#include "world/AirportGeometry.h"
#include "world/terrain/TerrainService.h"

using namespace fsim;
using namespace fsim::test;

namespace {

constexpr double kGiveUpS = 12 * 60;
constexpr double kNearFieldNm = 15;  // a start is no farther from its airport

struct Flown {
    LandingScore score;  // total 0 and no contact when it never landed
    bool landed = false, stopped = false, stoppedOnRunway = false;
    bool debriefDue = false;  // the app would open the debrief now
    double stopS = 0;         // flight time
};

// The pilot flies the started flight until the debrief is due, as the app ends one.
Flown fly(Simulation& sim, FlightSession& session, ChallengePilot& pilot, const Runway& rwy,
          const std::function<void()>& pump) {
    Flown f;
    bool touched = false;
    for (long i = 0; i < static_cast<long>(kGiveUpS * kSimHz) && !f.debriefDue; ++i) {
        pilot.update(sim);
        if (pump && i % (kSimHz / 4) == 0) pump();
        sim.stepOnce();
        session.frame(false, false);
        const AircraftState& s = sim.aircraft();
        touched = touched || s.wowAny;
        if (!f.stopped && touched && s.gsKt < 1.0f) {
            f.stopped = true;
            f.stopS = s.simTimeS;
        }
        f.debriefDue = session.landing().debriefDue(s, 1.0 / kSimHz);
    }
    const AircraftState& s = sim.aircraft();
    if (session.landing().last()) {
        f.score = *session.landing().last();
        f.landed = f.score.measured;
    }
    const double alongFt = pilot.alongFt(s);
    const double lengthFt =
        mToFt(greatCircleDistM(rwy.thrLatDeg, rwy.thrLonDeg, rwy.endLatDeg, rwy.endLonDeg));
    f.stoppedOnRunway = alongFt > -rwy.displacedFt && alongFt < lengthFt &&
                        std::fabs(pilot.crossFt(s)) < 0.5 * rwy.widthFt;
    return f;
}

}  // namespace

TEST_CASE("sim: challenge pilot lands a c172p at XTST 27 in a 10 kt crosswind") {
    const Paths paths = Paths::resolve({});
    SyntheticNavDb nav;
    FlatTerrain terrain;
    terrain.setElevationM(static_cast<float>(ftToM(nav.airport().elevFt)));
    Simulation sim(paths, nav, terrain);
    Scenario sc;
    std::string err;
    REQUIRE_MESSAGE(parseScenario("[scenario]\nairport = XTST\nrunway = 27\nstart = final\n"
                                  "distance_nm = 3\n[weather]\nmetar = off\n"
                                  "wind_from_true_deg = 180\nwind_kt = 10\n",
                                  sc, err),
                    err);
    FlightSession session(sim, nav, {});
    session.beforeStart();
    REQUIRE_MESSAGE(sim.init(sc, "", err), err);
    session.started();
    const Runway* rwy = findRunway(nav.airport(), "27");
    ChallengePilot pilot(sim, *rwy, *fleetSpecFor("c172p"), false);
    const Flown f = fly(sim, session, pilot, *rwy, {});
    CHECK(f.debriefDue);
    REQUIRE(f.landed);
    INFO("score " << f.score.total << ", sink " << f.score.contact.sinkFpm << " fpm, offset "
                  << f.score.contact.offsetM << " m, " << f.score.contact.distFt << " ft, "
                  << f.score.contact.iasKt << " kt, crab " << f.score.contact.crabDeg);
    CHECK_FALSE(f.score.crashed);
    CHECK(f.score.contact.runwayIdent == "27");
    CHECK(f.score.total >= 70);
    CHECK(f.stopped);
    CHECK(f.stoppedOnRunway);
}

TEST_CASE("sim: real data: every challenge can be flown") {
    const char* root = std::getenv("FSIM_REAL_DATA_DIR");
    if (!root || !*root) return;
    const Paths paths = Paths::resolve({});
    CsvNavDatabase nav;
    std::string err;
    REQUIRE_MESSAGE(nav.load(Paths::join(root, "nav"), err), err);
    PathOverrides overrides;
    overrides.dataDir = root;  // approaches (nav/procedures) come from the pack too
    const Paths packPaths = Paths::resolve(overrides);

    const std::vector<Challenge> challenges = loadChallenges(paths.asset("assets/challenges"));
    REQUIRE(challenges.size() == 10);

    for (const Challenge& challenge : challenges) {
        const std::string& id = challenge.id;
        CAPTURE(id);
        const Scenario& sc = challenge.scenario;
        const Airport* airport = nav.findAirport(sc.airportIdent);
        REQUIRE(airport);
        REQUIRE(challenge.landAirport == sc.airportIdent);
        const Runway* rwy = findRunway(
            *airport, challenge.landRunway.empty() ? sc.runwayIdent : challenge.landRunway);
        REQUIRE(rwy);

        // As App's prepareGround: the airport's pads are on the terrain before the start.
        terrain::TerrainService svc(Paths::join(root, "terrain"));
        REQUIRE(svc.isOpen());
        world::registerAirportFlatten(*airport, svc);
        Simulation sim(packPaths, nav, svc);
        sim.setTerrainPump([&svc](double lat, double lon) { svc.update(lat, lon); });
        FlightSession session(sim, nav, {});
        session.setChallenges(
            [&challenge](const std::string& wanted, Challenge& out) {
                if (wanted != challenge.id) return false;
                out = challenge;
                return true;
            },
            "");  // no results file
        session.beforeStart();
        REQUIRE_MESSAGE(sim.init(sc, "", err), err);
        session.started();
        REQUIRE(session.challenge().active());
        const AircraftState& s = sim.aircraft();
        const bool glide = s.fuelTotalLbs < 1.0f;  // dry tanks: the engine runs down and stops
        CHECK(glide == (id == "dead_stick"));
        CHECK_FALSE(s.wowAny);
        CHECK_FALSE(s.crashed);
        CHECK(s.altAglFt > 300.0f);
        CHECK(svc.pack().finestLevelAt(s.latDeg, s.lonDeg) >= 0);
        CHECK(greatCircleDistM(s.latDeg, s.lonDeg, airport->latDeg, airport->lonDeg) <
              nmToM(kNearFieldNm));
        CHECK(std::fabs(s.iasKt - sim.startCondition().iasKt) < 10.0);

        const fleet::FleetSpec* spec = fleetSpecFor(sc.aircraftId);
        REQUIRE(spec);
        ChallengePilot pilot(sim, *rwy, *spec, glide);
        const Flown f = fly(sim, session, pilot, *rwy, [&] { svc.update(s.latDeg, s.lonDeg); });
        REQUIRE(f.debriefDue);
        const ChallengeResult result = session.finishChallenge().result;
        const LandingContact& c = f.score.contact;
        std::printf("CHALLENGE %s %s %d, landing %d grade %c sink %.0f offset %.1f dist %.0f "
                    "ias %.0f/%.0f bank %.1f crab %.1f time %.0f airport %s %s\n",
                    id.c_str(), medalLabel(result.medal), challengeScore(challenge, f.score),
                    f.score.total, f.score.grade, c.sinkFpm, c.offsetM, c.distFt, c.iasKt, c.vrefKt,
                    c.bankDeg, c.crabDeg, f.stopS, c.airportIdent.c_str(), c.runwayIdent.c_str());
        CHECK(result.outcome == ChallengeOutcome::Passed);
        CHECK(result.medal == Medal::Gold);
        CHECK(f.landed);
        CHECK_FALSE(sim.aircraft().crashed);
        CHECK(sim.aircraft().engines[0].running != glide);
        CHECK(f.stopped);
        CHECK(f.stoppedOnRunway);
    }
}

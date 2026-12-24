// A6: AirportFlow driving the ground traffic: departures from a spot to the runway, arrivals from
// the runway to a spot, the parked ones, and a field whose taxiways serve no runway end. The checker
// of flowChecker.h works its rules out on its own; the flow's own check() runs after every tick.
// An hour at each of four real airports, local only (the pack's data directory), with what came of
// it; the rules are reported there, not required:
//   FSIM_PACK=<dir> ./flightsim_tests -tc="ground traffic: the real pack" -ns

#include <doctest/doctest.h>

#include <chrono>
#include <map>
#include <memory>
#include <set>
#include <string>

#include "core/FlatTerrain.h"
#include "nav/NavDb.h"
#include "traffic/allocCounter.h"
#include "traffic/flowChecker.h"
#include "traffic/taxiFixture.h"
#include "traffic/trafficFixture.h"
#include "world/AirportGeometry.h"
#include "world/terrain/TerrainService.h"

using namespace fsim;
using namespace fsim::traffic;
using namespace fsim::traffic::accept;
using namespace fsim::traffic::test;

namespace {

constexpr float kKothElevM = 30, kKpdxElevM = 8;

// The airport as the only one, with a tower open all day.
VectorNavDb only(Airport a) {
    a.ops.towerCall = "ALPHA";
    a.ops.towerHours = "24";
    VectorNavDb db;
    db.airports.push_back(std::move(a));
    return db;
}

// Standing in the middle of the airport's largest apron, or so far south of the airport, looking at
// the middle of its first runway.
PlayerView standing(const Airport& a, double southNm = 0) {
    double mostM = -1;
    LatLon where{a.latDeg, a.lonDeg};
    for (const Apron& apron : a.aprons) {
        double north = 0, south = 90, east = -180, west = 180;
        for (const LatLon& p : apron.points) {
            north = std::max(north, p.latDeg);
            south = std::min(south, p.latDeg);
            east = std::max(east, p.lonDeg);
            west = std::min(west, p.lonDeg);
        }
        const double sizeM = greatCircleDistM(south, west, north, east);
        if (sizeM > mostM) {
            mostM = sizeM;
            where = {0.5 * (north + south), 0.5 * (east + west)};
        }
    }
    if (southNm > 0) where = {a.latDeg - southNm / 60.0, a.lonDeg};
    const Runway& r = a.runways.front();
    const LatLon middle{0.5 * (r.thrLatDeg + r.endLatDeg), 0.5 * (r.thrLonDeg + r.endLonDeg)};
    PlayerView v = flying(where, a.elevFt, 0, 0).view;
    v.trackTrueRad = v.headingTrueRad = static_cast<float>(
        wrap2Pi(initialBearingTrueRad(where.latDeg, where.lonDeg, middle.latDeg, middle.lonDeg)));
    v.onGround = true;
    v.altAglFt = 0;
    return v;
}

// Whether a player standing there would see something on the ground (the checker's rule).
bool sees(const PlayerView& p, const TrafficPose& q) {
    const double offRad =
        wrapPi(initialBearingTrueRad(p.latDeg, p.lonDeg, q.latDeg, q.lonDeg) - p.headingTrueRad);
    return greatCircleDistM(p.latDeg, p.lonDeg, q.latDeg, q.lonDeg) <= nmToM(1.5) &&
           std::fabs(offRad) <= kPi / 2;
}

// What has been seen of the traffic of one run, from outside.
struct Count {
    std::map<std::string, int> turns;     // "from > to" of the phases, "new > to" and "from > gone"
    double outS = 0, inS = 0, holdS = 0;  // sums of times taxiing out and in, the longest hold
    int outs = 0, ins = 0, mostParked = 0;
    int of(const std::string& turn) const {
        const auto it = turns.find(turn);
        return it == turns.end() ? 0 : it->second;
    }
};

struct Scene {
    VectorNavDb db;
    FlatTerrain terrain;
    std::unique_ptr<Harness> h;
    PlayerView player;
    Count count;
    std::string broken;  // the first that check() said
    struct Seen {
        std::uint32_t id = 0;
        FlowPhase phase = FlowPhase::Approach;
        double sinceS = 0, offS = -1;  // offS: it has turned off since then
    };
    std::array<Seen, kMaxTraffic> was{};

    double windDeg = 100;  // at 8 kt; the 09 ends are in use

    Scene(Airport a, float elevM) : db(only(std::move(a))), terrain(elevM) { make(terrain); }
    Scene(Airport a, const TerrainQuery& ground) : db(only(std::move(a))) { make(ground); }
    void make(const TerrainQuery& ground) {
        h = std::make_unique<Harness>(db, ground,
                                      std::vector<const Airport*>{&db.airports.front()});
    }
    const Airport& airport() const { return db.airports.front(); }
    void start(const PlayerView& v, std::uint32_t seed = 1,
               TrafficDensity density = TrafficDensity::Normal) {
        player = v;
        FlowConditions conditions;
        conditions.surface = {static_cast<float>(windDeg), 8};
        h->configure(density, conditions);
        h->reset(player, seed);
        was = {};
        look();
    }
    void tick() {
        h->tick(player);
        look();
    }
    void run(double seconds) {
        for (long i = std::lround(seconds / kTrafficTickS); i > 0; --i) tick();
    }
    void look() {
        if (const char* e = h->flow().check(h->system()); e && broken.empty())
            broken = "t " + std::to_string(h->simTimeS()) + ": " + e;
        count.mostParked = std::max(count.mostParked, h->system().parked(0).count);
        for (int i = 0; i < kMaxTraffic; ++i) {
            Seen& s = was[static_cast<std::size_t>(i)];
            const FlowAircraft& f = h->flow().aircraft(i);
            if (f.id == s.id && f.phase == s.phase) continue;
            const double t = h->simTimeS();
            if (s.id != 0 && f.id != s.id) ++count.turns[name(s.phase) + " > gone"];
            if (f.id != 0) {
                const bool same = f.id == s.id;
                ++count.turns[(same ? name(s.phase) : "new") + " > " + name(f.phase)];
                if (same) left(s, f.phase, t);
                if (!same) s.offS = -1;
                s.phase = f.phase;
                s.sinceS = t;
            }
            s.id = f.id;
        }
    }
    void left(Seen& s, FlowPhase to, double t) {
        const double tookS = t - s.sinceS;
        if (s.phase == FlowPhase::HoldShort) count.holdS = std::max(count.holdS, tookS);
        if (s.phase == FlowPhase::TaxiingOut && to == FlowPhase::HoldShort) {
            count.outS += tookS;
            ++count.outs;
        }
        if (to == FlowPhase::Vacating) s.offS = t;
        if (to == FlowPhase::AtSpot && s.offS >= 0) {
            count.inS += t - s.offS;
            ++count.ins;
        }
    }
    static std::string name(FlowPhase p) { return flowPhaseName(p); }

    std::string summary() const {
        const FlowTotals& t = h->flow().totals();
        char line[240];
        std::snprintf(
            line, sizeof line,
            "%u landings, %u takeoffs, %u touch-and-goes, %d off by a taxiway, %u without an exit; "
            "taxi out %.0f s (%d), in %.0f s (%d), longest hold %.0f s, %d parked at most",
            t.landings, t.takeoffs, t.touchAndGoes, count.of("vacating > taxiing in"), t.noExit,
            count.outs ? count.outS / count.outs : 0, count.outs,
            count.ins ? count.inS / count.ins : 0, count.ins, count.holdS, count.mostParked);
        std::string out = line;
        for (const auto& [turn, n] : count.turns) out += "\n  " + turn + ": " + std::to_string(n);
        return out;
    }
    void checkRules() const {
        CHECK_MESSAGE(broken.empty(), broken);
        for (int i = 0; i < kRules; ++i) {
            const Finding& f = h->checker().finding(static_cast<Rule>(i));
            const std::string text = std::string(ruleName(static_cast<Rule>(i))) + ": " + f.first;
            CHECK_MESSAGE(f.episodes == 0, text);
        }
    }
};

// Where the parked aircraft stand, to the metre or so.
std::set<std::pair<long, long>> parkedAt(const TrafficSystem& system) {
    std::set<std::pair<long, long>> out;
    const ParkedGroup& g = system.parked(0);
    for (int i = 0; i < g.count; ++i)
        out.insert({std::lround(g.aircraft[static_cast<std::size_t>(i)].pose.latDeg * 1e5),
                    std::lround(g.aircraft[static_cast<std::size_t>(i)].pose.lonDeg * 1e5)});
    return out;
}
TrafficPose at5(const std::pair<long, long>& p) {
    TrafficPose q;
    q.latDeg = static_cast<double>(p.first) * 1e-5;
    q.lonDeg = static_cast<double>(p.second) * 1e-5;
    return q;
}

}  // namespace

TEST_CASE("ground traffic: from a spot to the runway and from the runway to a spot") {
    Scene w(kothLikeField(), kKothElevM);
    w.start(standing(w.airport(), 0.7));  // south of the field, all of it in view
    CHECK(w.h->flow().served(0, 0));
    w.run(1800);
    INFO(w.summary());
    w.checkRules();
    // A departure's life, and one that stood on its spot goes again while it is watched.
    CHECK(w.count.of("taxiing out > hold short") > 0);
    CHECK(w.count.of("hold short > lining up") > 0);
    CHECK(w.count.of("lining up > rolling") > 0);
    CHECK(w.count.of("at its spot > taxiing out") > 0);
    // An arrival's: off by a taxiway and to a spot.
    CHECK(w.count.of("landing > vacating") > 0);
    CHECK(w.count.of("vacating > taxiing in") > 0);
    CHECK(w.count.of("taxiing in > at its spot") > 0);
    CHECK(w.h->flow().totals().noExit == 0);

    // With the player looking the other way, one on its spot is parked there at once.
    Scene back(kothLikeField(), kKothElevM);
    PlayerView v = standing(back.airport(), 0.7);
    v.trackTrueRad = v.headingTrueRad = static_cast<float>(kPi);
    back.start(v);
    int parked = 0, grew = 0;
    for (int i = 0; i < 18000; ++i) {
        const int spots = back.count.of("taxiing in > at its spot");
        back.tick();
        if (back.count.of("taxiing in > at its spot") > spots)
            parked = back.h->system().parked(0).count;
        if (back.count.of("at its spot > gone") > grew) {
            grew = back.count.of("at its spot > gone");
            CHECK(back.h->system().parked(0).count > parked);
        }
    }
    INFO(back.summary());
    back.checkRules();
    CHECK(grew > 0);
    CHECK(back.count.of("at its spot > taxiing out") == 0);
}

TEST_CASE("ground traffic: the parked ones change only out of sight") {
    Scene w(kothLikeField(), kKothElevM);
    w.start(standing(w.airport()), 3);  // on the apron, some of it behind the player
    auto was = parkedAt(w.h->system());
    REQUIRE(was.size() > 5);
    int changes = 0, seen = 0;
    for (int i = 0; i < 18000; ++i) {
        w.tick();
        if (i % 10 != 9) continue;
        const auto now = parkedAt(w.h->system());
        const auto look = [&](const auto& from, const auto& to) {
            for (const auto& p : from)
                if (to.count(p) == 0) {
                    ++changes;
                    seen += sees(w.player, at5(p));
                }
        };
        look(was, now);
        look(now, was);
        was = now;
        if (i % 3000 == 2999) {  // the player turns to look another way
            const float turned = static_cast<float>(wrap2Pi(w.player.headingTrueRad + kPi / 2));
            w.player.trackTrueRad = w.player.headingTrueRad = turned;
        }
    }
    CHECK(changes > 0);
    CHECK(seen == 0);

    // Where the player starts stays free, for the whole flight.
    PlayerView onOne = standing(w.airport());
    const TrafficPose taken = at5(*was.begin());
    onOne.latDeg = taken.latDeg;
    onOne.lonDeg = taken.lonDeg;
    w.start(onOne, 3);
    const auto clear = [&] {
        for (const auto& p : parkedAt(w.h->system()))
            if (greatCircleDistM(onOne.latDeg, onOne.lonDeg, at5(p).latDeg, at5(p).lonDeg) < 11)
                return false;
        return true;
    };
    CHECK(clear());
    w.player = standing(w.airport(), 3);  // gone from there
    w.run(900);
    CHECK(clear());

    w.start(standing(w.airport()), 3, TrafficDensity::Off);
    w.run(10);
    CHECK(w.h->system().parked(0).count == 0);
}

TEST_CASE("ground traffic: a field whose taxiways serve no runway end has the traffic it had") {
    Airport without = kothLikeField();
    without.taxiways.clear();
    without.aprons.clear();
    Airport apart = without;  // one taxiway far from the runway
    const Airport with = kothLikeField();
    apart.taxiways = {with.taxiways.front()};
    for (LatLon& p : apart.taxiways.front().points) p.latDeg += 0.01;
    Scene a(without, kKothElevM), b(apart, kKothElevM);
    const PlayerView v = standing(a.airport(), 0.7);
    a.start(v, 5);
    b.start(v, 5);
    CHECK_FALSE(b.h->flow().served(0, 0));
    CHECK_FALSE(b.h->flow().served(0, 1));
    int differ = 0, most = 0;
    for (int i = 0; i < 18000 && differ == 0; ++i) {
        a.tick();
        b.tick();
        most = std::max(most, a.h->system().count());
        for (int k = 0; k < kMaxTraffic; ++k) {
            const TrafficAircraft& x = a.h->system().aircraft()[static_cast<std::size_t>(k)];
            const TrafficAircraft& y = b.h->system().aircraft()[static_cast<std::size_t>(k)];
            differ += x.id != y.id || x.cur.latDeg != y.cur.latDeg ||
                      x.cur.lonDeg != y.cur.lonDeg || x.cur.altMslFt != y.cur.altMslFt;
        }
    }
    CHECK(differ == 0);
    CHECK(most > 2);
    CHECK(a.h->flow().totals().takeoffs > 0);
}

TEST_CASE("ground traffic: an airport that comes into use in flight") {
    Scene w(kothLikeField(), kKothElevM);
    PlayerView v = flying(at(0, 0), 3000, 120, 0).view;
    v.latDeg = w.airport().latDeg - 30.0 / 60;  // 30 NM south, northbound
    v.lonDeg = w.airport().lonDeg;
    w.start(v);
    CHECK_FALSE(w.h->flow().served(0, 0));
    const auto fly = [&](double seconds) {
        for (long i = std::lround(seconds / kTrafficTickS); i > 0; --i) {
            destinationPoint(w.player.latDeg, w.player.lonDeg, w.player.trackTrueRad,
                             ktToMps(w.player.gsKt) * kTrafficTickS, w.player.latDeg,
                             w.player.lonDeg);
            w.tick();
        }
    };
    fly(900);  // overhead
    CHECK(w.h->flow().served(0, 0));
    CHECK(w.h->system().parked(0).count > 0);
    CHECK(w.count.of("new > approach") + w.count.of("new > taxiing out") > 0);
    INFO(w.summary());
    w.checkRules();
    fly(1800);  // far beyond: the field is closed
    CHECK(w.h->system().parked(0).count == 0);
    CHECK(w.broken.empty());
}

TEST_CASE("ground traffic: what a tick costs, and nothing is allocated") {
    const VectorNavDb db = only(fsim::testing::kpdxSizedAirport());
    const FlatTerrain terrain(kKpdxElevM);
    const PlayerView player = standing(db.airports.front());
    auto system = std::make_unique<TrafficSystem>();
    auto flow = std::make_unique<AirportFlow>();
    system->configure({TrafficDensity::Normal, {}, {}}, db, terrain, shippedTypes());
    FlowConditions conditions;
    conditions.surface = {100, 8};
    flow->configure(TrafficDensity::Normal, conditions, nullptr, db, terrain);
    system->reset(player, 1);
    flow->reset(*system, {player, 0.0, 1, nullptr}, 1);
    constexpr long kTicks = 36000;
    double totalUs = 0, mostUs = 0;
    const std::size_t before = fsim::test::allocationCount();
    for (long tick = 1; tick <= kTicks; ++tick) {
        const double t = static_cast<double>(tick) * kTrafficTickS;
        const auto start = std::chrono::steady_clock::now();
        flow->tick(*system, {player, t, 1, nullptr});
        system->tick(player, t);
        const double us =
            std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start)
                .count();
        totalUs += us;
        mostUs = std::max(mostUs, us);
    }
    CHECK(fsim::test::allocationCount() == before);
    CHECK(flow->totals().takeoffs > 10);
    char line[100];
    std::snprintf(line, sizeof line, "mean tick %.1f us, longest %.0f us, %d parked",
                  totalUs / kTicks, mostUs, system->parked(0).count);
    MESSAGE(line);
#ifdef NDEBUG
    CHECK(totalUs / kTicks < 60);
    CHECK(mostUs < 3000);
#endif
}

TEST_CASE("ground traffic: an hour at a KOTH-like and at a KPDX-sized field") {
    struct Site {
        std::string name;
        Airport airport;
        float elevM;
        unsigned landings;  // at least
    };
    for (const Site& site :
         {Site{"KOTH-like", kothLikeField(), kKothElevM, 5},
          Site{"KPDX-sized", fsim::testing::kpdxSizedAirport(), kKpdxElevM, 10}}) {
        Scene w(site.airport, site.elevM);
        w.start(standing(w.airport(), 0.7), 2);
        w.run(3600);
        MESSAGE(site.name << ": " << w.summary());
        CAPTURE(site.name);
        w.checkRules();
        const FlowTotals& t = w.h->flow().totals();
        CHECK(t.landings >= site.landings);
        CHECK(t.takeoffs >= site.landings);
        CHECK(t.noExit == 0);
    }
}

TEST_CASE("ground traffic: the real pack" * doctest::skip()) {
    const char* dir = std::getenv("FSIM_PACK");
    REQUIRE_MESSAGE(dir != nullptr, "set FSIM_PACK to the pack's data directory");
    CsvNavDatabase nav;
    std::string error;
    REQUIRE_MESSAGE(nav.load(std::string(dir) + "/nav", error), error);
    terrain::TerrainConfig config;
    config.cacheMaxBytes = 768u << 20;
    terrain::TerrainService ground(std::string(dir) + "/terrain", config);
    REQUIRE_MESSAGE(ground.isOpen(), ground.error());
    struct Site {
        const char* ident;
        double windDeg;
    };
    for (const Site site :
         {Site{"KPDX", 280}, Site{"KOTH", 150}, Site{"KEUG", 340}, Site{"KHIO", 310}}) {
        const Airport* ap = nav.findAirport(site.ident);
        REQUIRE(ap != nullptr);
        ground.prefetch(ap->latDeg, ap->lonDeg, 40000);
        ground.update(ap->latDeg, ap->lonDeg);
        REQUIRE(ground.waitForIdle(300));
        world::registerAirportFlatten(*ap, ground);
        Scene w(*ap, ground);
        w.windDeg = site.windDeg;
        w.start(standing(w.airport()));
        std::string served;
        for (std::size_t r = 0; r < ap->runways.size(); ++r)
            if (w.h->flow().served(0, static_cast<int>(r))) served += " " + ap->runways[r].ident;
        w.run(3600);
        std::string rules;
        for (int i = 0; i < kRules; ++i) {
            const Finding& f = w.h->checker().finding(static_cast<Rule>(i));
            if (f.episodes)
                rules += "\n  " + std::to_string(f.episodes) + " x " +
                         ruleName(static_cast<Rule>(i)) + ": " + f.first;
        }
        CHECK_MESSAGE(w.broken.empty(), w.broken);
        MESSAGE(std::string(site.ident) << " served:" << served << "\n  " << w.summary() << rules);

        // The same hour without the checker, for what it costs.
        auto system = std::make_unique<TrafficSystem>();
        auto flow = std::make_unique<AirportFlow>();
        system->configure({TrafficDensity::Normal, {}, {}}, w.db, ground, shippedTypes());
        FlowConditions conditions;
        conditions.surface = {static_cast<float>(site.windDeg), 8};
        flow->configure(TrafficDensity::Normal, conditions, nullptr, w.db, ground);
        system->reset(w.player, 1);
        flow->reset(*system, {w.player, 0.0, 1, nullptr}, 1);
        double totalUs = 0, mostUs = 0;
        for (long tick = 1; tick <= 36000; ++tick) {
            const double t = static_cast<double>(tick) * kTrafficTickS;
            const auto start = std::chrono::steady_clock::now();
            flow->tick(*system, {w.player, t, 1, nullptr});
            system->tick(w.player, t);
            const double us =
                std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start)
                    .count();
            totalUs += us;
            mostUs = std::max(mostUs, us);
        }
        MESSAGE(std::string(site.ident)
                << " tick: mean " << totalUs / 36000 << " us, longest " << mostUs << " us");
    }
}

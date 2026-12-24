// A6 acceptance: airport traffic that taxies, judged from outside. Two checkers that share nothing
// with the code under test (flowChecker.h: the rules of the airport's traffic; groundChecker.h:
// shapes, gaps and deadlocks on the ground) watch soaks and made-up situations, with two rules of
// their own here: nobody crosses a runway that is in use, and the parked ones change out of sight.
// Short in CI; all of it with FSIM_LONG_TESTS=1, a part of that with FSIM_GROUND_SITE, _SEED (from
// 1) and FSIM_GROUND_PART. The real pack (local only, never in CI), which it reports:
//   FSIM_PACK=<dir> ./flightsim_tests -tc="ground acceptance: the real pack" -ns

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "core/FlatTerrain.h"
#include "nav/NavDb.h"
#include "traffic/GroundFlow.h"
#include "traffic/flowChecker.h"
#include "traffic/groundChecker.h"
#include "traffic/taxiFixture.h"
#include "traffic/trafficFixture.h"
#include "world/AirportGeometry.h"
#include "world/terrain/TerrainService.h"

using namespace fsim;
using namespace fsim::traffic;
using namespace fsim::traffic::accept;
using namespace fsim::traffic::test;
using fsim::testing::AirportBuilder;
using world::Pt2;

namespace {

constexpr double kDriveKt = 10;          // the driving player
constexpr double kShortFinalS = 20;      // an arrival this close to its threshold has the runway
constexpr double kBesideM = 90;          // of a pavement: holding short of it (PlayerIntent)
constexpr double kInFrontM = 60;         // of a standing player
constexpr double kPlayerSettlesS = 20;   // standing
constexpr double kInFrontAllowedS = 40;  // for one that stands there after that

// ---- the airports -------------------------------------------------------------------------------

// The KOTH-like field with a second runway that crosses the first and its parallel taxiway.
Airport kothCrossedField() {
    AirportBuilder b("XKOC", 45.0, -122.0, 100.0f, AirportType::Medium);
    b.runway("09", "27", {0, 0}, {2000, 0}, 30, 30);
    b.runway("16", "34", {1000, 700}, {1280, -780}, 30, 30);
    b.taxiway({{0, 150}, {600, 150}}, 15);
    b.taxiway({{600, 150}, {700, 150}}, 15);
    b.taxiway({{700, 150}, {800, 150}}, 15);
    b.taxiway({{800, 150}, {1400, 150}}, 15);
    b.taxiway({{1400, 150}, {2000, 150}}, 15);
    for (const double e : {0.0, 2000.0}) b.taxiway({{e, 150}, {e, 12}}, 15);
    for (const double e : {600.0, 700.0, 800.0}) b.taxiway({{e, 150}, {e, 250}}, 12);
    b.apron({{520, 250}, {880, 250}, {880, 420}, {520, 420}});
    b.taxiway({{1400, 150}, {1400, 240}, {1700, 240}}, 8, TaxiwayKind::Taxilane);
    b.apron({{1450, 250}, {1700, 250}, {1700, 320}, {1450, 320}});
    // To the north end of 16.
    b.taxiway({{1400, 240}, {1400, 690}, {1014, 700}}, 15);
    return b.airport;
}

// Two parallel runways 300 m apart, the shorter one between the apron and the longer one, which is
// the one in use: every departure and every arrival crosses the other.
Airport crossingField() {
    AirportBuilder b("XCRS", 45.0, -122.0, 100.0f, AirportType::Large);
    b.runway("09R", "27L", {0, 0}, {2400, 0}, 30, 30);
    b.runway("09L", "27R", {300, 300}, {2100, 300}, 30, 30);
    for (const double e : {0.0, 700.0, 1700.0, 2400.0}) b.taxiway({{e, 150}, {e, 12}}, 18);
    b.taxiway({{0, 150}, {700, 150}}, 18);
    b.taxiway({{700, 150}, {1000, 150}}, 18);
    b.taxiway({{1000, 150}, {1400, 150}}, 18);
    b.taxiway({{1400, 150}, {1700, 150}}, 18);
    b.taxiway({{1700, 150}, {2400, 150}}, 18);
    for (const double e : {700.0, 1000.0, 1400.0, 1700.0}) b.taxiway({{e, 150}, {e, 450}}, 18);
    b.taxiway({{700, 450}, {1000, 450}}, 18);
    b.taxiway({{1000, 450}, {1400, 450}}, 18);
    b.taxiway({{1400, 450}, {1700, 450}}, 18);
    for (const double e : {700.0, 1000.0, 1400.0, 1700.0}) b.taxiway({{e, 450}, {e, 520}}, 12);
    b.apron({{600, 500}, {1800, 500}, {1800, 640}, {600, 640}});
    return b.airport;
}

enum class Mode { Apron, Overview, Driving, Airborne };
const char* modeName(Mode m) {
    constexpr const char* kNames[] = {"on the apron", "watching from the south", "driving",
                                      "airborne"};
    return kNames[static_cast<int>(m)];
}

struct Site {
    const char* name;
    Airport (*make)();
    float elevM;  // of the flat ground
    Mode ci;      // the one kind of player CI runs it with
};
const std::array<Site, 4> kSites{
    {{"KPDX-sized", &fsim::testing::kpdxSizedAirport, 8, Mode::Driving},
     {"KOTH crossed", &kothCrossedField, 30, Mode::Apron},
     {"heavy", &heavyField, 30, Mode::Airborne},
     {"crossing", &crossingField, 30, Mode::Overview}}};

// The airport as the only one, with a tower open all day.
Airport towered(Airport a) {
    a.ops.towerCall = "ALPHA";
    a.ops.towerHours = "24";
    return a;
}

// ---- the player ---------------------------------------------------------------------------------

// The airport's taxiways as the data has them, points within a metre joined: where a player drives,
// and what is left of the way to a runway with somebody standing on it. Not TaxiGraph.
struct Roads {
    std::vector<Pt2> nodes;
    std::vector<std::vector<int>> next;
    world::LocalFrame frame;

    explicit Roads(const Airport& a) : frame(a.latDeg, a.lonDeg) {
        for (const Taxiway& t : a.taxiways) {
            int last = -1;
            for (const LatLon& p : t.points) {
                const int i = node(frame.toLocal(p));
                if (last >= 0 && last != i) {
                    next[static_cast<std::size_t>(last)].push_back(i);
                    next[static_cast<std::size_t>(i)].push_back(last);
                }
                last = i;
            }
        }
    }
    int node(const Pt2& p) {
        for (std::size_t i = 0; i < nodes.size(); ++i)
            if (std::hypot(nodes[i].eM - p.eM, nodes[i].nM - p.nM) < 1) return static_cast<int>(i);
        nodes.push_back(p);
        next.emplace_back();
        return static_cast<int>(nodes.size()) - 1;
    }
    const Pt2& at(int i) const { return nodes[static_cast<std::size_t>(i)]; }
    const std::vector<int>& from(int i) const { return next[static_cast<std::size_t>(i)]; }
    std::vector<int> junctions() const {
        std::vector<int> out;
        for (std::size_t i = 0; i < nodes.size(); ++i)
            if (next[i].size() >= 3) out.push_back(static_cast<int>(i));
        return out;
    }
};

PlayerView onGround(const Airport& a, const Pt2& at, double headingRad) {
    const world::LocalFrame frame(a.latDeg, a.lonDeg);
    const LatLon where = frame.toLatLon(at);
    PlayerView v = flying(where, a.elevFt, 0, radToDeg(headingRad)).view;
    v.onGround = true;
    v.altAglFt = 0;
    return v;
}

// In the middle of the largest apron, or so far south of the airport, looking at the middle of the
// first runway.
PlayerView standing(const Airport& a, double southNm = 0) {
    const world::LocalFrame frame(a.latDeg, a.lonDeg);
    double mostM = -1;
    Pt2 where{0, 0};
    for (const Apron& apron : a.aprons) {
        double north = -1e9, south = 1e9, east = -1e9, west = 1e9;
        for (const LatLon& p : apron.points) {
            const Pt2 q = frame.toLocal(p);
            north = std::max(north, q.nM);
            south = std::min(south, q.nM);
            east = std::max(east, q.eM);
            west = std::min(west, q.eM);
        }
        const double sizeM = std::hypot(north - south, east - west);
        if (sizeM > mostM) {
            mostM = sizeM;
            where = {0.5 * (east + west), 0.5 * (north + south)};
        }
    }
    if (southNm > 0) where = {0, -nmToM(southNm)};
    const Runway& r = a.runways.front();
    const Pt2 one = frame.toLocal({r.thrLatDeg, r.thrLonDeg}),
              other = frame.toLocal({r.endLatDeg, r.endLonDeg});
    return onGround(
        a, where,
        std::atan2(0.5 * (one.eM + other.eM) - where.eM, 0.5 * (one.nM + other.nM) - where.nM));
}

// Within marginM of a runway's pavement.
bool nearPavement(const accept::Field& rw, const LatLon& p, double marginM) {
    for (int i = 0; i < rw.rw.count(); ++i)
        if (onPavement(rw.rw[i], rw.rw.position(i, p.latDeg, p.lonDeg), marginM)) return true;
    return false;
}

// ---- a run, watched -----------------------------------------------------------------------------

struct Watch {
    VectorNavDb db;
    std::unique_ptr<FlatTerrain> flat;
    const TerrainQuery* terrain = nullptr;
    std::unique_ptr<Harness> h;
    std::unique_ptr<GroundChecker> ground;
    accept::Field rw;
    world::LocalFrame frame;
    PlayerView player;
    TrafficRng rng{1};

    // Findings of the rules kept here, and check().
    std::string broken, crossedInUse, parkedChanged;
    int crossedInUseCount = 0, parkedChangedCount = 0;
    // What happened.
    int crossings = 0;
    std::array<double, 5> longestStandS{};  // by GroundWait
    double longestAtCrossingS = 0;
    int heldForArrival = 0;  // held at a crossing with one close on final, and across later
    int stoodInFront = 0;    // episodes of the 40 s rule
    std::string firstInFront;
    // Ways on the ground driven to their end, out to the runway [0] and in to a spot [1].
    std::array<double, 2> taxiSumS{}, taxiMostS{};
    std::array<int, 2> taxis{};
    int reroutes = 0;

    struct Seen {
        std::uint32_t id = 0;
        std::uint16_t on = 0;  // pavements it is on
        double inFrontSinceS = -1;
        bool counted = false;
        bool held = false;  // at a crossing while one was close on final
        FlowPhase phase = FlowPhase::Approach;
        double fromS = -1, alongM = 0;  // of its taxi
    };
    std::array<Seen, kMaxTraffic> was{};
    std::set<std::pair<long, long>> parked;
    std::set<std::uint32_t> were;  // on the ground a tick ago
    double stillSinceS = -1;

    // Driving.
    std::unique_ptr<Roads> roads;
    int fromNode = 0, toNode = 0;
    double alongM = 0, waitS = 0;

    Watch(const Airport& a, float elevM) : frame(a.latDeg, a.lonDeg) {
        flat = std::make_unique<FlatTerrain>(elevM);
        terrain = flat.get();
        make(a);
    }
    Watch(const Airport& a, const TerrainQuery& t) : terrain(&t), frame(a.latDeg, a.lonDeg) {
        make(a);
    }
    void make(const Airport& a) {
        db.airports.push_back(towered(a));
        h = std::make_unique<Harness>(db, *terrain,
                                      std::vector<const Airport*>{&db.airports.front()});
        ground = std::make_unique<GroundChecker>(db.airports.front());
        rw.build(db.airports.front());
    }
    const Airport& airport() const { return db.airports.front(); }

    void start(const PlayerView& v, std::uint32_t seed, double windDeg, double windKt = 8,
               const FlowRequest* request = nullptr) {
        player = v;
        // One on the ground stands on it (the runways lie a little off the airport's elevation).
        if (player.onGround)
            player.altMslFt = mToFt(terrain->elevationM(player.latDeg, player.lonDeg));
        rng = TrafficRng(seed * 977u + 5);
        FlowConditions conditions;
        conditions.surface = {static_cast<float>(windDeg), static_cast<float>(windKt)};
        h->configure(TrafficDensity::Normal, conditions, nullptr, request);
        h->reset(player, seed);
        parked = parkedNow();
        look();
    }
    void startDriving(std::uint32_t seed, double windDeg, double windKt) {
        roads = std::make_unique<Roads>(airport());
        TrafficRng r(seed * 31u + 7);
        const std::vector<int> junctions = roads->junctions();
        do {
            fromNode = junctions[static_cast<std::size_t>(r.index(int(junctions.size())))];
        } while (nearPavement(rw, frame.toLatLon(roads->at(fromNode)), 40));
        toNode = fromNode;
        waitS = 60;
        start(onGround(airport(), roads->at(fromNode), r.uniform(0, 2 * kPi)), seed, windDeg,
              windKt);
    }

    // From junction to junction, stopping on some of them for a minute or three. Keeps off the
    // runways but for driving across.
    void drive() {
        if (fromNode == toNode) {
            player.gsKt = 0;
            waitS -= kTrafficTickS;
            if (waitS > 0) return;
            const std::vector<int>& out = roads->from(fromNode);
            for (int k = 0; k < 8 && toNode == fromNode; ++k) {
                const int i = out[static_cast<std::size_t>(rng.index(int(out.size())))];
                if (!nearPavement(rw, frame.toLatLon(roads->at(i)), 5) || k == 7) toNode = i;
            }
            alongM = 0;
            return;
        }
        const Pt2 a = roads->at(fromNode), b = roads->at(toNode);
        const double lenM = std::hypot(b.eM - a.eM, b.nM - a.nM);
        alongM = std::min(lenM, alongM + ktToMps(kDriveKt) * kTrafficTickS);
        const double u = alongM / std::max(0.1, lenM);
        const LatLon p = frame.toLatLon({a.eM + u * (b.eM - a.eM), a.nM + u * (b.nM - a.nM)});
        player.latDeg = p.latDeg;
        player.lonDeg = p.lonDeg;
        player.gsKt = static_cast<float>(kDriveKt);
        player.headingTrueRad = player.trackTrueRad =
            static_cast<float>(wrap2Pi(std::atan2(b.eM - a.eM, b.nM - a.nM)));
        if (alongM < lenM) return;
        fromNode = toNode;
        const bool junction = roads->from(fromNode).size() >= 3;
        waitS = nearPavement(rw, p, 40)           ? 0
                : junction && rng.uniform() < 0.4 ? rng.uniform(30, 180)
                                                  : 0;
    }

    // 100 kt at 1,500 ft on a 2 NM circle that passes half a mile north of the field and goes out
    // to 4.5: in its pattern half of the time, which holds the departures.
    void circle() {
        Player p;
        p.view = player;
        p.turnDegPerS = radToDeg(ktToMps(100) / nmToM(2));
        p.step();
        p.view.altAglFt = static_cast<float>(p.view.altMslFt - airport().elevFt);
        player = p.view;
    }
    PlayerView circling() const {
        LatLon p;
        destinationPoint(airport().latDeg, airport().lonDeg, 0, nmToM(4.5), p.latDeg, p.lonDeg);
        return flying(p, airport().elevFt + 1500, 100, 90).view;
    }

    void tick() {
        h->tick(player);
        look();
    }
    void run(double seconds) {
        for (long i = std::lround(seconds / kTrafficTickS); i > 0; --i) tick();
    }
    void runAs(Mode mode, double seconds) {
        for (long i = std::lround(seconds / kTrafficTickS); i > 0; --i) {
            if (mode == Mode::Driving) drive();
            if (mode == Mode::Airborne) circle();
            tick();
        }
    }
    void startAs(Mode mode, std::uint32_t seed, double windDeg, double windKt) {
        switch (mode) {
        case Mode::Apron: start(standing(airport()), seed, windDeg, windKt); break;
        case Mode::Overview: start(standing(airport(), 0.7), seed, windDeg, windKt); break;
        case Mode::Driving: startDriving(seed, windDeg, windKt); break;
        case Mode::Airborne: start(circling(), seed, windDeg, windKt); break;
        }
    }

    bool sees(double latDeg, double lonDeg) const {
        const double offRad =
            wrapPi(initialBearingTrueRad(player.latDeg, player.lonDeg, latDeg, lonDeg) -
                   player.headingTrueRad);
        return greatCircleDistM(player.latDeg, player.lonDeg, latDeg, lonDeg) <= nmToM(1.5) &&
               std::fabs(offRad) <= kPi / 2;
    }
    std::set<std::pair<long, long>> parkedNow() const {
        std::set<std::pair<long, long>> out;
        for (int group = 0; group < kMaxParkedGroups; ++group) {
            const ParkedGroup& g = h->system().parked(group);
            for (int i = 0; i < g.count; ++i) {
                const TrafficPose& p = g.aircraft[static_cast<std::size_t>(i)].pose;
                out.insert({std::lround(p.latDeg * 1e6), std::lround(p.lonDeg * 1e6)});
            }
        }
        return out;
    }

    void look() {
        const double t = h->simTimeS();
        if (const char* e = h->flow().check(h->system()); e && broken.empty())
            broken = "t " + std::to_string(t) + ": " + e;
        if (!player.onGround || player.gsKt > 0.5f)
            stillSinceS = -1;
        else if (stillSinceS < 0)
            stillSinceS = t;
        std::vector<GroundCraft> craft;
        for (int i = 0; i < kMaxTraffic; ++i) lookAt(i, t, craft);
        for (int group = 0; group < kMaxParkedGroups; ++group) {
            const ParkedGroup& g = h->system().parked(group);
            for (int i = 0; i < g.count; ++i) {
                const ParkedAircraft& a = g.aircraft[static_cast<std::size_t>(i)];
                GroundCraft c;
                c.id = 1000000u + static_cast<std::uint32_t>(group * 1000 + a.paint);
                c.pose = a.pose;
                c.shape = h->system().type(a.typeIndex).shape;
                c.spanM = h->system().type(a.typeIndex).wingspanM;
                craft.push_back(c);
            }
        }
        // One that left in this very tick (parked, removed) is waited for until the next.
        std::set<std::uint32_t> here;
        for (const GroundCraft& c : craft) here.insert(c.id);
        for (GroundCraft& c : craft)
            if (c.waitsFor != 0 && here.count(c.waitsFor) == 0 && were.count(c.waitsFor) != 0)
                c.wait = GroundWait::Released;
        were = here;
        ground->tick(craft, &player, shippedTypes()[std::size_t(typeIndex("c172p"))].shape);
        const auto now = parkedNow();
        const auto changed = [&](const auto& from, const auto& to, const char* what) {
            for (const auto& p : from) {
                const double latDeg = double(p.first) * 1e-6, lonDeg = double(p.second) * 1e-6;
                if (to.count(p) != 0 || !sees(latDeg, lonDeg)) continue;
                if (parkedChangedCount++ == 0)
                    parkedChanged = std::string(what) + " in view at " + std::to_string(t) + " s";
            }
        };
        changed(parked, now, "a parked one vanished");
        changed(now, parked, "a parked one appeared");
        parked = now;
    }

    void lookAt(int i, double t, std::vector<GroundCraft>& out) {
        const TrafficAircraft& a = h->system().aircraft()[static_cast<std::size_t>(i)];
        Seen& s = was[static_cast<std::size_t>(i)];
        if (!a.active() || !a.cur.onGround) {
            s = {};
            return;
        }
        if (s.id != a.id) s = {a.id, 0, -1, false};
        const FlowAircraft& f = h->flow().aircraft(i);
        const GroundMover& m = h->flow().mover(i);
        const TrafficType& type = h->system().type(a.typeIndex);
        GroundCraft c;
        c.id = a.id;
        c.pose = a.cur;
        c.shape = type.shape;
        c.spanM = type.wingspanM;
        c.moving = true;
        c.wait = m.wait;
        // A way given in this tick (a new runway, round somebody) hasn't been driven yet.
        if (m.wait == GroundWait::None && m.standsS == 0 && m.mps == 0)
            c.wait = GroundWait::Released;
        c.waitsFor = m.waitsFor;
        c.standsS = m.id != 0 ? m.standsS : 0;
        c.done = f.phase == FlowPhase::AtSpot;
        const bool flows = f.id == a.id;
        const bool taxiing =
            flows && (f.phase == FlowPhase::TaxiingOut || f.phase == FlowPhase::TaxiingIn);
        const bool onRunway =
            flows && (f.phase == FlowPhase::Approach || f.phase == FlowPhase::Landing ||
                      f.phase == FlowPhase::Rolling || f.phase == FlowPhase::LiningUp ||
                      f.phase == FlowPhase::Vacating || f.phase == FlowPhase::Outbound);
        if (onRunway) c.mayBeOn = rw.conflicts[static_cast<std::size_t>(f.runway)];
        if (taxiing)  // across a runway: the book's word for it
            for (const std::uint32_t key : {f.id, f.id | kLapBit})
                if (const BookEntry* e = h->flow().book(f.field).find(key))
                    c.mayBeOn |= rw.conflicts[static_cast<std::size_t>(e->runway)];
        out.push_back(c);
        if (m.id != 0) {
            double& longest = longestStandS[static_cast<std::size_t>(m.wait)];
            longest = std::max(longest, m.standsS);
            if (taxiing && m.wait == GroundWait::Released)
                longestAtCrossingS = std::max(longestAtCrossingS, m.standsS);
        }
        if (flows) timeTaxi(s, f.phase, m.alongM, t);
        if (taxiing && m.wait == GroundWait::Released && arrivalClose()) s.held = true;
        if (taxiing) crossing(s, a, type, t);
        inFront(s, a, type, t);
    }

    // How long its way on the ground takes, and whether it was given another.
    void timeTaxi(Seen& s, FlowPhase phase, double alongM, double t) {
        const auto taxiing = [](FlowPhase p) {
            return p == FlowPhase::TaxiingOut || p == FlowPhase::TaxiingIn;
        };
        // A way that starts again (round somebody, to another runway, back to a spot).
        if (taxiing(s.phase) && taxiing(phase) && (alongM < s.alongM - 1 || phase != s.phase))
            ++reroutes;
        const std::size_t way = s.phase == FlowPhase::TaxiingIn ? 1u : 0u;
        const bool there = way == 0 ? phase == FlowPhase::HoldShort : phase == FlowPhase::AtSpot;
        if (taxiing(s.phase) && there && s.fromS >= 0) {
            taxiSumS[way] += t - s.fromS;
            taxiMostS[way] = std::max(taxiMostS[way], t - s.fromS);
            ++taxis[way];
        }
        // One already under way at the reset doesn't count.
        if (phase != s.phase) s.fromS = taxiing(phase) && t > 1 ? t : -1;
        s.phase = phase;
        s.alongM = alongM;
    }

    // Whether somebody is within 2 NM of landing.
    bool arrivalClose() const {
        for (int i = 0; i < kMaxTraffic; ++i) {
            const TrafficAircraft& a = h->system().aircraft()[static_cast<std::size_t>(i)];
            const FlowAircraft& f = h->flow().aircraft(i);
            if (!a.active() || a.cur.onGround || f.id != a.id || f.phase != FlowPhase::Approach)
                continue;
            const RunwayPos at = rw.rw.position(f.runway, a.cur.latDeg, a.cur.lonDeg);
            if (at.alongM < 0 && at.alongM > -nmToM(2) && std::fabs(at.rightM) < 100) return true;
        }
        return false;
    }
    // Nose, tail, wingtips and middle on a pavement: nobody may then be about to land on it, or
    // roll toward where it is.
    void crossing(Seen& s, const TrafficAircraft& a, const TrafficType& type, double t) {
        const double hdg = a.cur.headingTrueRad;
        const std::array<std::pair<double, double>, 5> points{
            {{0, 0},
             {hdg, 0.5 * type.shape.lengthM},
             {hdg + kPi, 0.5 * type.shape.lengthM},
             {hdg + kPi / 2, 0.5 * type.wingspanM},
             {hdg - kPi / 2, 0.5 * type.wingspanM}}};
        std::uint16_t on = 0;
        for (const auto& [bearing, distM] : points) {
            double latDeg = a.cur.latDeg, lonDeg = a.cur.lonDeg;
            if (distM > 0)
                destinationPoint(latDeg, lonDeg, wrap2Pi(bearing), distM, latDeg, lonDeg);
            for (int r = 0; r < rw.rw.count(); ++r)
                if (onPavement(rw.rw[r], rw.rw.position(r, latDeg, lonDeg)))
                    on |= static_cast<std::uint16_t>(1u << r);
        }
        if (on != 0 && s.on == 0) {
            ++crossings;
            heldForArrival += s.held;
            s.held = false;
        }
        s.on = on;
        for (int r = 0; r < rw.rw.count(); ++r)
            if ((on >> r & 1u) != 0) inUse(r, a, t);
    }
    void inUse(int r, const TrafficAircraft& crosser, double t) {
        for (int i = 0; i < kMaxTraffic; ++i) {
            const TrafficAircraft& a = h->system().aircraft()[static_cast<std::size_t>(i)];
            const FlowAircraft& f = h->flow().aircraft(i);
            if (!a.active() || a.id == crosser.id || f.id != a.id || f.runway < 0) continue;
            const int q = f.runway;
            if (!rw.conflict(r, q)) continue;
            const RunwayEnd& e = rw.rw[q];
            const RunwayPos at = rw.rw.position(q, a.cur.latDeg, a.cur.lonDeg);
            const RunwayPos his = rw.rw.position(q, crosser.cur.latDeg, crosser.cur.lonDeg);
            const double offRad = std::fabs(wrapPi(a.cur.headingTrueRad - e.courseTrueRad));
            const double mps = ktToMps(a.cur.gsKt);
            const bool airborne = !a.cur.onGround;
            // One going around climbs over the threshold: it isn't landing.
            const bool coming = f.phase == FlowPhase::Approach && airborne && offRad < 0.5 &&
                                a.cur.vsFpm < 100 && at.alongM < 0 && std::fabs(at.rightM) < 100 &&
                                -at.alongM < mps * kShortFinalS;
            // On its own pavement or one that crosses it: rolling, with the crosser ahead.
            const bool samePavement =
                std::fabs(wrapPi(rw.rw[r].courseTrueRad - e.courseTrueRad)) < 0.1 ||
                rw.rw[r].opposite == q;
            const bool crosses =
                std::fabs(std::sin(wrapPi(rw.rw[r].courseTrueRad - e.courseTrueRad))) > 0.25;
            const bool rolls = (f.phase == FlowPhase::Rolling || f.phase == FlowPhase::Landing) &&
                               mps > 1 && at.alongM < his.alongM + 20 &&
                               (samePavement || (crosses && mps > ktToMps(35)));
            if (!coming && !rolls) continue;
            if (crossedInUseCount++ == 0) {
                char text[200];
                std::snprintf(text, sizeof text,
                              "t=%.1f id %u on %s while id %u (%s %s, %.0f m short of it, %.0f kt)",
                              t, crosser.id, airport().runways[std::size_t(r)].ident.c_str(), a.id,
                              flowPhaseName(f.phase),
                              airport().runways[std::size_t(q)].ident.c_str(),
                              his.alongM - at.alongM, static_cast<double>(a.cur.gsKt));
                crossedInUse = text;
            }
        }
    }

    // It stands within 60 m in front of a player who has stood for 20 s, and stays for 40 s.
    void inFront(Seen& s, const TrafficAircraft& a, const TrafficType& type, double t) {
        const double distM =
            greatCircleDistM(player.latDeg, player.lonDeg, a.cur.latDeg, a.cur.lonDeg);
        const double offRad = std::fabs(
            wrapPi(initialBearingTrueRad(player.latDeg, player.lonDeg, a.cur.latDeg, a.cur.lonDeg) -
                   player.headingTrueRad));
        const bool there = stillSinceS >= 0 && t - stillSinceS >= kPlayerSettlesS &&
                           a.cur.gsKt < 0.1f && distM < kInFrontM && offRad < kPi / 3 &&
                           h->flow().aircraft(h->system().slotOf(a.id)).phase != FlowPhase::AtSpot;
        if (!there) {
            s.inFrontSinceS = -1;
            s.counted = false;
            return;
        }
        if (s.inFrontSinceS < 0) s.inFrontSinceS = t;
        if (s.counted || t - s.inFrontSinceS <= kInFrontAllowedS) return;
        s.counted = true;
        if (stoodInFront++ == 0) {
            char text[160];
            const FlowAircraft& f = h->flow().aircraft(h->system().slotOf(a.id));
            std::snprintf(text, sizeof text, "t=%.1f id %u %s %s, %.0f m, wait %d", t, a.id,
                          type.id.c_str(), flowPhaseName(f.phase), distM,
                          static_cast<int>(h->flow().mover(h->system().slotOf(a.id)).wait));
            firstInFront = text;
        }
    }

    // All that was found, a line each; empty: nothing.
    std::string findings() const {
        std::string out;
        if (!broken.empty()) out += "\n  check(): " + broken;
        for (int i = 0; i < kRules; ++i) {
            const Finding& f = h->checker().finding(static_cast<Rule>(i));
            if (f.episodes)
                out += "\n  " + std::to_string(f.episodes) + " x " +
                       ruleName(static_cast<Rule>(i)) + ": " + f.first;
        }
        if (ground->total() > 0) out += "\n  " + ground->report();
        if (crossedInUseCount)
            out += "\n  " + std::to_string(crossedInUseCount) +
                   " ticks crossing a runway in use: " + crossedInUse;
        if (parkedChangedCount)
            out += "\n  " + std::to_string(parkedChangedCount) + " x " + parkedChanged;
        return out;
    }
    std::string summary() const {
        const FlowTotals& t = h->flow().totals();
        const Stats& s = h->checker().stats();
        char line[320];
        std::snprintf(
            line, sizeof line,
            "%u down %u up (%u noExit, %u go-arounds, %u rejected), %d onto runways; longest "
            "stand: "
            "traffic %.0f, player %.0f, obstacle %.0f, told %.0f s (crossing %.0f); too close "
            "beside the runway %u; stood in front %d",
            s.touchdowns, s.liftoffs, t.noExit, t.goAroundCount(), t.rejected, crossings,
            longestStandS[2], longestStandS[3], longestStandS[4], longestStandS[1],
            longestAtCrossingS, s.besideRunway.episodes, stoodInFront);
        return line;
    }
};

// Sim seconds as a part of the whole: FSIM_GROUND_SITE and _SEED narrow a long run down.
bool chosen(const char* name, int value) {
    const int only = envInt(name, 0);
    return only == 0 || only == value;
}

}  // namespace

TEST_CASE("ground acceptance: soak") {
    const bool all = longTests();
    const int seeds = all ? 5 : 1;
    const double partS = all ? 2700 : 900;  // four parts: 3 h
    for (std::size_t site = 0; site < kSites.size(); ++site) {
        if (!chosen("FSIM_GROUND_SITE", static_cast<int>(site) + 1)) continue;
        for (int seed = 1; seed <= seeds; ++seed) {
            if (!chosen("FSIM_GROUND_SEED", seed)) continue;
            unsigned down = 0, up = 0;
            double hours = 0;
            int crossings = 0;
            TrafficRng rng(700 + static_cast<unsigned>(seed) * 13 + site);
            for (int part = 0; part < 4; ++part) {
                // In CI each site has one kind of player.
                const Mode mode = all ? static_cast<Mode>(part) : kSites[site].ci;
                const double windDeg = rng.uniform(0, 360), windKt = rng.uniform(0, 15);
                const std::uint32_t runSeed = static_cast<std::uint32_t>(seed * 100 + part);
                if (!chosen("FSIM_GROUND_PART", part + 1)) continue;
                Watch w(kSites[site].make(), kSites[site].elevM);
                w.startAs(mode, runSeed, windDeg, windKt);
                w.runAs(mode, partS);
                const std::string found = w.findings();
                const std::string head =
                    std::string(kSites[site].name) + " seed " + std::to_string(seed) + " part " +
                    std::to_string(part + 1) + " (" + modeName(mode) + ", wind " +
                    std::to_string(static_cast<int>(windDeg)) + "/" +
                    std::to_string(static_cast<int>(windKt)) + "): " + w.summary();
                if (all || !found.empty()) MESSAGE(head << found);
                if (w.stoodInFront) MESSAGE(head << "\n  stood in front: " << w.firstInFront);
                CHECK_MESSAGE(found.empty(), head);
                down += w.h->checker().stats().touchdowns;
                up += w.h->checker().stats().liftoffs;
                crossings += w.crossings;
                hours += partS / 3600;
                if (!all) break;
            }
            if (envInt("FSIM_GROUND_PART", 0) != 0) continue;
            CAPTURE(kSites[site].name);
            CAPTURE(seed);
            MESSAGE(std::string(kSites[site].name)
                    << " seed " << seed << ": " << down / hours << " landings and " << up / hours
                    << " takeoffs an hour, " << crossings << " times onto a runway by taxiway");
            if (all) {
                CHECK(down >= 6 * hours);
                CHECK(up >= 6 * hours);
            }
            CHECK(down > 0);
            CHECK(up > 0);
            if (site == 3) CHECK(crossings >= (all ? 40 : 3));
        }
    }
}

// The card: a player parked on a taxiway junction for 10 minutes.
TEST_CASE("ground acceptance: a player parked on a junction") {
    const bool all = longTests();
    for (std::size_t site = 0; site < 2; ++site) {
        if (!chosen("FSIM_GROUND_SITE", static_cast<int>(site) + 1)) continue;
        const Airport a = kSites[site].make();
        const Roads roads(a);
        const std::vector<int> junctions = roads.junctions();
        int runs = 0, stood = 0, atRunway = 0;
        unsigned up = 0;
        for (std::size_t j = 0; j < junctions.size(); j += all ? 3 : junctions.size() / 2 + 1) {
            for (int seed = 1; seed <= (all ? 3 : 1); ++seed) {
                if (!chosen("FSIM_GROUND_SEED", seed)) continue;
                Watch w(a, kSites[site].elevM);
                TrafficRng rng(j * 7u + static_cast<unsigned>(seed));
                const Pt2 at = roads.at(junctions[j]);
                // Facing along one of the ways in.
                const std::vector<int>& out = roads.from(junctions[j]);
                const Pt2 to = roads.at(out[static_cast<std::size_t>(rng.index(int(out.size())))]);
                w.start(onGround(w.airport(), at, std::atan2(to.eM - at.eM, to.nM - at.nM)),
                        static_cast<std::uint32_t>(seed), rng.uniform(0, 360), 8);
                w.run(600);
                const std::string found = w.findings();
                const std::string head = std::string(kSites[site].name) + " junction " +
                                         std::to_string(j) + " (" + std::to_string(at.eM) + ", " +
                                         std::to_string(at.nM) + ") seed " + std::to_string(seed) +
                                         ": " + w.summary();
                if (!found.empty()) MESSAGE(head << found);
                if (w.stoodInFront) MESSAGE(head << "\n  stood in front: " << w.firstInFront);
                CHECK_MESSAGE(found.empty(), head);
                // Takeoffs go on, round the player, unless it is taken as on a runway or holding
                // short of one: then the runway is its own, or a slot is kept for it.
                if (!nearPavement(w.rw, w.frame.toLatLon(at), kBesideM))
                    CHECK_MESSAGE(w.h->checker().stats().liftoffs > 0, head);
                else
                    ++atRunway;
                ++runs;
                stood += w.stoodInFront;
                up += w.h->checker().stats().liftoffs;
            }
        }
        MESSAGE(std::string(kSites[site].name)
                << ": " << runs << " runs (" << atRunway << " with the junction at a runway), "
                << up << " takeoffs, " << stood << " stood in front for over 40 s");
        CHECK(up > 0);
        CHECK(stood == 0);
    }
}

// The runway in use changes under one that taxis out: it goes to the new one.
TEST_CASE("ground acceptance: a runway change with one taxiing out") {
    Watch w(fsim::testing::kpdxSizedAirport(), 8);
    // Asked for 10L; the wind is for the other direction, which it gets after ten minutes.
    const FlowRequest request{"XKPX", "10L", 0};
    w.start(standing(w.airport(), 0.7), 3, 270, 8, &request);
    const AirportFlow& flow = w.h->flow();
    const int asked = flow.field(0).runway;
    std::set<std::uint32_t> taxiing;
    while (flow.field(0).runway == asked && w.h->simTimeS() < 1200) {
        w.tick();
        taxiing.clear();
        for (int i = 0; i < kMaxTraffic; ++i)
            if (flow.aircraft(i).phase == FlowPhase::TaxiingOut && flow.aircraft(i).runway == asked)
                taxiing.insert(flow.aircraft(i).id);
    }
    REQUIRE(flow.field(0).runway != asked);
    REQUIRE(!taxiing.empty());
    std::set<std::uint32_t> went;
    for (int k = 0; k < 3000; ++k) {
        w.tick();
        for (int i = 0; i < kMaxTraffic; ++i) {
            const FlowAircraft& f = flow.aircraft(i);
            if (taxiing.count(f.id) != 0 && f.runway != asked) went.insert(f.id);
        }
    }
    CHECK(went == taxiing);
    CHECK_MESSAGE(w.findings().empty(), w.findings());
}

// The player stands in front of one that taxis out, with no way round: it turns back.
TEST_CASE("ground acceptance: one turns back in front of a standing player") {
    Watch w(oneWayInField(), 30);
    w.start(standing(w.airport(), 0.7), 2, 90);
    const AirportFlow& flow = w.h->flow();
    // Until one is on its way out and still north of the one connector.
    int slot = -1;
    while (slot < 0 && w.h->simTimeS() < 3600) {
        w.tick();
        for (int i = 0; i < kMaxTraffic; ++i) {
            const TrafficAircraft& a = w.h->system().aircraft()[static_cast<std::size_t>(i)];
            if (a.active() && flow.aircraft(i).phase == FlowPhase::TaxiingOut &&
                w.frame.toLocal({a.cur.latDeg, a.cur.lonDeg}).nM > 265)
                slot = i;
        }
    }
    REQUIRE(slot >= 0);
    const std::uint32_t id = flow.aircraft(slot).id;
    w.player = onGround(w.airport(), {1000, 175}, 0);
    bool back = false, atSpot = false;
    for (int k = 0; k < 6000 && !atSpot; ++k) {
        w.tick();
        if (flow.aircraft(slot).id != id) break;
        back = back || flow.aircraft(slot).phase == FlowPhase::TaxiingIn;
        atSpot = flow.aircraft(slot).phase == FlowPhase::AtSpot;
    }
    CHECK(back);
    CHECK(atSpot);
    CHECK_MESSAGE(w.findings().empty(), w.findings());
}

// Arrivals in a row on the far runway of two: who crosses the near one waits for them, and gets
// across all the same. (A ring is made by hand in "ground flow: a ring made by hand ...".)
TEST_CASE("ground acceptance: a crossing waits for the arrival, and is not starved") {
    Watch w(crossingField(), 30);
    const FlowRequest request{"XCRS", "09R", 4};
    w.start(standing(w.airport(), 0.7), 1, 90, 8, &request);
    w.run(3600);
    CHECK_MESSAGE(w.findings().empty(), w.findings());
    CAPTURE(w.summary());
    CHECK(w.crossings >= 10);
    CHECK(w.heldForArrival > 0);
    CHECK(w.longestAtCrossingS < 600);
}

// The junction nearest to where(a) that is clear of the runways, facing along one of its ways.
PlayerView junctionPlayer(const Airport& a, const accept::Field& rw) {
    const world::LocalFrame frame(a.latDeg, a.lonDeg);
    const PlayerView apron = standing(a);
    const Pt2 middle = frame.toLocal({apron.latDeg, apron.lonDeg});
    const Roads roads(a);
    int best = -1;
    double bestM = 1e9;
    for (const int j : roads.junctions()) {
        const Pt2 q = roads.at(j);
        const double awayM = std::hypot(q.eM - middle.eM, q.nM - middle.nM);
        if (awayM < bestM && !nearPavement(rw, frame.toLatLon(q), kBesideM)) {
            best = j;
            bestM = awayM;
        }
    }
    if (best < 0) return apron;
    const Pt2 at = roads.at(best), to = roads.at(roads.from(best).front());
    return onGround(a, at, std::atan2(to.eM - at.eM, to.nM - at.nM));
}

// With FSIM_PACK: an hour at each of the airports with taxiways, in two winds from the apron and
// once from a junction.
TEST_CASE("ground acceptance: the real pack" * doctest::skip()) {
    const char* dir = std::getenv("FSIM_PACK");
    REQUIRE_MESSAGE(dir != nullptr, "set FSIM_PACK to the pack's data directory");
    CsvNavDatabase nav;
    std::string error;
    REQUIRE_MESSAGE(nav.load(std::string(dir) + "/nav", error), error);
    terrain::TerrainConfig config;
    config.cacheMaxBytes = 768u << 20;
    terrain::TerrainService ground(std::string(dir) + "/terrain", config);
    REQUIRE_MESSAGE(ground.isOpen(), ground.error());
    struct Field {
        const char* ident;
        double windDeg;
    };
    int n = 0;
    for (const Field field : {Field{"KPDX", 280}, Field{"KOTH", 150}, Field{"KEUG", 340},
                              Field{"KHIO", 310}, Field{"KSEA", 180}, Field{"KSFO", 290}}) {
        if (!chosen("FSIM_GROUND_SITE", ++n)) continue;
        const Airport* ap = nav.findAirport(field.ident);
        REQUIRE(ap != nullptr);
        ground.prefetch(ap->latDeg, ap->lonDeg, 40000);
        ground.update(ap->latDeg, ap->lonDeg);
        REQUIRE(ground.waitForIdle(300));
        world::registerAirportFlatten(*ap, ground);
        for (int run = 0; run < 3; ++run) {
            if (!chosen("FSIM_GROUND_PART", run + 1)) continue;
            Watch w(*ap, ground);
            const double windDeg = std::fmod(field.windDeg + (run == 1 ? 180 : 0), 360);
            w.start(run == 2 ? junctionPlayer(w.airport(), w.rw) : standing(w.airport()),
                    static_cast<std::uint32_t>(run + 1), windDeg);
            std::string served;
            for (std::size_t r = 0; r < ap->runways.size(); ++r)
                if (w.h->flow().served(0, static_cast<int>(r)))
                    served += " " + ap->runways[r].ident;
            w.run(3600);
            const auto mean = [&](std::size_t i) {
                return w.taxis[i] > 0 ? w.taxiSumS[i] / w.taxis[i] : 0.0;
            };
            char line[200];
            std::snprintf(line, sizeof line,
                          "taxi out %d x %.0f s (most %.0f), in %d x %.0f s (most %.0f), "
                          "%d new ways",
                          w.taxis[0], mean(0), w.taxiMostS[0], w.taxis[1], mean(1), w.taxiMostS[1],
                          w.reroutes);
            const std::string head = std::string(field.ident) +
                                     (run == 2 ? " on a junction" : " on the apron") + ", wind " +
                                     std::to_string(static_cast<int>(windDeg));
            const std::string found = w.findings();
            MESSAGE(head << ", served:" << served << "\n  " << w.summary() << "\n  " << line
                         << found);
            CHECK_MESSAGE(found.empty(), head);
        }
    }
}

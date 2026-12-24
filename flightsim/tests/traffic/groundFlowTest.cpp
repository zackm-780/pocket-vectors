// A6: the driving on taxiways and aprons, on made-up airports, through the public face only. The
// soak plays the runway itself: see Traffic. The last test reads a real data pack and prints what
// it finds (local only, never in CI):
//   FSIM_PACK=<dir> ./flightsim_tests -tc="ground flow: the real pack" -ns

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "core/FlatTerrain.h"
#include "core/Units.h"
#include "nav/NavDb.h"
#include "traffic/GroundFlow.h"
#include "traffic/TrafficSystem.h"
#include "traffic/allocCounter.h"
#include "traffic/flowChecker.h"
#include "traffic/groundChecker.h"
#include "traffic/taxiFixture.h"
#include "traffic/trafficFixture.h"
#include "world/SyntheticAirport.h"

using namespace fsim;
using namespace fsim::traffic;
using namespace fsim::traffic::test;
using fsim::testing::AirportBuilder;
using fsim::traffic::accept::envInt;
using fsim::traffic::accept::longTests;
using world::Pt2;

namespace {

double distM(const Pt2& a, const Pt2& b) {
    return std::hypot(a.eM - b.eM, a.nM - b.nM);
}
int typeCount() {
    return static_cast<int>(shippedTypes().size());
}
const TrafficType& typeAt(int i) {
    return shippedTypes()[static_cast<std::size_t>(i)];
}

// One airport open in a GroundFlow, as field 0.
struct World {
    Airport airport;
    FieldRunways runways;
    FlatTerrain terrain{30};
    world::LocalFrame frame;
    std::unique_ptr<GroundFlow> ground = std::make_unique<GroundFlow>();
    PlayerView me;
    GroundView view;

    explicit World(const Airport& a) : airport(a), frame(a.latDeg, a.lonDeg) {
        runways.build(airport);
        ground->open(0, airport, runways, shippedTypes().data(), typeCount(), terrain, nullptr);
    }
    void player(const Pt2& at, double headingRad = 0, double mps = 0) {
        const LatLon p = frame.toLatLon(at);
        me.latDeg = p.latDeg;
        me.lonDeg = p.lonDeg;
        me.headingTrueRad = me.trackTrueRad = static_cast<float>(headingRad);
        me.gsKt = static_cast<float>(mpsToKt(mps));
        me.onGround = true;
        me.wingspanM = 11;
        view.player = &me;
    }
    Pt2 at(int slot) const {
        const TrafficPose p = ground->pose(slot);
        return frame.toLocal({p.latDeg, p.lonDeg});
    }

    // Everybody on the field, moving and parked. mayBeOn: by slot, the runways it has been let on.
    void craft(const std::array<std::uint16_t, kMaxTraffic>& mayBeOn,
               std::vector<GroundCraft>& out) const {
        out.clear();
        for (int slot = 0; slot < kMaxTraffic; ++slot) {
            const GroundMover& m = ground->mover(slot);
            if (m.id == 0 || m.field != 0) continue;
            GroundCraft c;
            c.id = m.id;
            c.pose = ground->pose(slot);
            c.shape = typeAt(m.typeIndex).shape;
            c.spanM = typeAt(m.typeIndex).wingspanM;
            c.moving = true;
            c.wait = m.wait;
            c.waitsFor = m.waitsFor;
            c.standsS = m.standsS;
            c.done = ground->arrived(slot);
            c.mayBeOn = mayBeOn[static_cast<std::size_t>(slot)];
            out.push_back(c);
        }
        const Parking& parking = ground->parking(0);
        for (int i = 0; i < parking.spotCount(); ++i) {
            const int t = parking.parkedType(i);
            if (t < 0) continue;
            GroundCraft c;
            c.id = 1000000u + static_cast<std::uint32_t>(i);
            c.pose = parkedPose(parking.spot(i), runways, terrain);
            c.shape = typeAt(t).shape;
            c.spanM = typeAt(t).wingspanM;
            out.push_back(c);
        }
    }
};

// ---- one scenario -------------------------------------------------------------------------------

// A world with a few aircraft that the test starts by hand, and the checker watching.
struct Scene : World {
    GroundChecker checker{airport};
    std::unique_ptr<GroundPlan> plan = std::make_unique<GroundPlan>();
    std::array<std::uint16_t, kMaxTraffic> mayBeOn{};
    std::vector<GroundCraft> seen;
    std::vector<GroundObstacle> obstacles;
    int light = typeIndex("c172p");

    explicit Scene(const Airport& a) : World(a) {}

    void tick() {
        view.nowS += kTrafficTickS;
        view.obstacles = obstacles.data();
        view.obstacleCount = static_cast<int>(obstacles.size());
        ground->tick(0, view);
        craft(mayBeOn, seen);
        checker.tick(seen, view.player, typeAt(light).shape);
        REQUIRE(ground->check() == nullptr);
    }
    template <class Done> bool runUntil(double seconds, const Done& done) {
        for (long k = std::lround(seconds / kTrafficTickS); k > 0; --k) {
            if (done()) return true;
            tick();
        }
        return done();
    }
    void run(double seconds) {
        runUntil(seconds, [] { return false; });
    }

    // The reachable spot for a light one nearest to a place, emptied.
    int spotNear(const Pt2& p) {
        Parking& parking = ground->parking(0);
        int best = -1;
        for (int i = 0; i < parking.spotCount(); ++i) {
            const ParkingSpot& s = parking.spot(i);
            if (!s.reachable || s.size != SpotSize::Light || parking.heldBy(i) != 0) continue;
            if (best < 0 || distM(s.at, p) < distM(parking.spot(best).at, p)) best = i;
        }
        REQUIRE(best >= 0);
        parking.unpark(best);
        return best;
    }
    int gateNear(int runway, double alongM) const {
        const GroundFlow::Gates g = ground->gates(0, runway);
        REQUIRE(g.count > 0);
        int best = g.first;
        for (int i = g.first; i < g.first + g.count; ++i)
            if (std::fabs(ground->graph(0).gate(i).alongM - alongM) <
                std::fabs(ground->graph(0).gate(best).alongM - alongM))
                best = i;
        return best;
    }
    void depart(int slot, const Pt2& from, double gateAlongM, int runway = 0) {
        const int spot = spotNear(from), gate = gateNear(runway, gateAlongM);
        REQUIRE(ground->planDeparture(spot, gate, light, view, 0, *plan));
        REQUIRE(ground->fits(*plan, view));
        ground->start(slot, static_cast<std::uint32_t>(slot + 1), *plan, 0, view);
    }
    void land(int slot, double alongM, double mps, int runway = 0) {
        REQUIRE(ground->findArrival(0, runway, light, alongM, mps, view, *plan));
        mayBeOn[static_cast<std::size_t>(slot)] = plan->runways;
        ground->start(slot, static_cast<std::uint32_t>(slot + 1), *plan, mps, view);
    }
    void release(int slot) {
        mayBeOn[static_cast<std::size_t>(slot)] = ground->mover(slot).holdRunways;
        ground->release(slot);
    }
    const GroundMover& mover(int slot) const { return ground->mover(slot); }
    bool stands(int slot, GroundWait why) const {
        return mover(slot).wait == why && mover(slot).standsS > 1;
    }
    bool atHoldShort(int slot) const {
        return stands(slot, GroundWait::Released) && ground->nextCrossing(slot) < 0;
    }
    // Between the circles of two movers, or of a mover and a point.
    double gapM(int a, int b) const {
        return distM(at(a), at(b)) - mover(a).radiusM - mover(b).radiusM;
    }
};

// Where aircraft start on the made-up fields.
const Pt2 kSpurApron{750, 320};  // smallTaxiField

// ---- the traffic of a soak ----------------------------------------------------------------------

struct Tally {
    int departures = 0, arrivals = 0, rings = 0, reroutes = 0, wentBack = 0;
    // Times none was planned: no gate takes the type, no way to one, no room now; no arrival.
    int noGate = 0, noWay = 0, noRoom = 0, noArrival = 0;
    double taxiS = 0, aloneS = 0;      // of those that got through
    std::array<double, 5> longestS{};  // standing, by GroundWait
    std::string broken;                // the first that check() said
};

struct Timing {  // of the calls into GroundFlow
    std::vector<float> us;
    template <class Call> auto of(const Call& call) {
        const auto t0 = std::chrono::steady_clock::now();
        const auto result = call();
        us.push_back(std::chrono::duration<float, std::micro>(std::chrono::steady_clock::now() - t0)
                         .count());
        return result;
    }
    std::string text() {
        if (us.empty()) return "-";
        std::sort(us.begin(), us.end());
        double sum = 0;
        for (const float v : us) sum += v;
        char out[96];
        std::snprintf(out, sizeof out, "mean %.1f, 99.9%% %.0f, worst %.0f us", sum / us.size(),
                      us[us.size() - 1 - us.size() / 1000], us.back());
        return out;
    }
};

// Stands in for AirportFlow: departures from random spots, arrivals at random places on the
// runway, holds let go after random waits and crossings when a pretend runway is free. One
// direction for each runway.
class Traffic {
public:
    Traffic(World& w, std::uint64_t seed, bool withPlayer)
        : w_(w), ground_(*w.ground), rng_(seed), withPlayer_(withPlayer), checker_(w.airport),
          playerShape_(typeAt(typeIndex("c172p")).shape) {
        for (int r = 0; r < w_.runways.count(); ++r) {
            const int other = w_.runways[r].opposite;
            if (other >= 0 && other < r) continue;
            const int use = other >= 0 && rng_.index(2) == 1 ? other : r;
            if (ground_.gates(0, use).count > 0) inUse_.push_back(use);
        }
        if (withPlayer_) startPlayer();
    }

    // Departures and arrivals, this many seconds apart on average.
    void run(double seconds, double departEveryS = 45, double arriveEveryS = 60) {
        for (long k = 0; k < std::lround(seconds / kTrafficTickS); ++k) {
            now_ += kTrafficTickS;
            w_.view.nowS = now_;
            if (withPlayer_) drivePlayer();
            if (now_ >= departS_) {
                depart();
                departS_ = now_ + rng_.uniform(0.3, 1.7) * departEveryS;
            }
            if (now_ >= arriveS_) {
                arrive();
                arriveS_ = now_ + rng_.uniform(0.3, 1.7) * arriveEveryS;
            }
            for (int slot = 0; slot < kMaxTraffic; ++slot)
                if (ones_[static_cast<std::size_t>(slot)].id != 0) mind(slot);
            ticks.of([this] {
                ground_.tick(0, w_.view);
                return 0;
            });
            movers_ += count(GroundKind::Departure) + count(GroundKind::Arrival);
            const int ring = ground_.ring(0);
            if (ring >= 0) {
                ++tally_.rings;
                ground_.pushOn(ring);
            }
            if (++ticks_ % 20 == 0 && tally_.broken.empty())
                if (const char* what = ground_.check())
                    tally_.broken = std::string(what) + " at " + std::to_string(now_) + " s";
            check();
        }
    }

    const Tally& tally() const { return tally_; }
    const GroundChecker& checker() const { return checker_; }
    double hours() const { return now_ / 3600; }
    double movers() const { return ticks_ ? movers_ / static_cast<double>(ticks_) : 0; }

    int mostDepartures = 5, mostArrivals = 4;  // at a time
    Timing ticks, plans;

private:
    struct One {
        std::uint32_t id = 0;
        int runway = -1;
        double startS = 0, aloneS = 0, releaseS = -1, againS = 0, clearM = 0;
        double taxiS = -1;       // a departure's, to the hold short point
        std::uint16_t bits = 0;  // runways it has been let onto
        std::array<std::pair<double, std::uint16_t>, GroundPath::kMaxCrossings> crossed{};
    };

    int freeSlot() const {
        for (int i = 0; i < kMaxTraffic; ++i)
            if (ones_[static_cast<std::size_t>(i)].id == 0) return i;
        return -1;
    }
    int count(GroundKind kind) const {
        int n = 0;
        for (int i = 0; i < kMaxTraffic; ++i)
            n += ones_[static_cast<std::size_t>(i)].id != 0 && ground_.kind(i) == kind;
        return n;
    }
    // A type that goes on a spot of this size, by weight; -1 none.
    int typeFor(SpotSize size, const RunwayEnd& r) {
        double total = 0;
        const auto fitting = [&](int t) {
            return spotSizeFor(typeAt(t)) == size && typeAt(t).minRunwayFt <= r.lengthFt;
        };
        for (int t = 0; t < typeCount(); ++t)
            if (fitting(t)) total += typeAt(t).weight;
        double pick = rng_.uniform() * total;
        for (int t = 0; t < typeCount(); ++t)
            if (fitting(t) && (pick -= typeAt(t).weight) < 0) return t;
        return -1;
    }
    One& take(int slot, const GroundPlan& plan, double mps) {
        One& one = ones_[static_cast<std::size_t>(slot)];
        one = {};
        one.id = ++lastId_;
        one.runway = plan.runway;
        one.startS = now_;
        ground_.start(slot, one.id, plan, mps, w_.view);
        return one;
    }

    void depart() {
        const int slot = freeSlot();
        if (slot < 0 || inUse_.empty() || count(GroundKind::Departure) >= mostDepartures) return;
        Parking& parking = ground_.parking(0);
        const int runway =
            inUse_[static_cast<std::size_t>(rng_.index(static_cast<int>(inUse_.size())))];
        const int first = rng_.index(std::max(1, parking.spotCount()));
        bool tried = false, takes = false, way = false;
        for (int k = 0; k < parking.spotCount(); ++k) {
            const int spot = (first + k) % parking.spotCount();
            const ParkingSpot& s = parking.spot(spot);
            if (!s.reachable || s.blocked || parking.heldBy(spot) != 0) continue;
            int type = parking.parkedType(spot);
            if (type < 0) type = typeFor(s.size, w_.runways[runway]);
            if (type < 0 || typeAt(type).minRunwayFt > w_.runways[runway].lengthFt) continue;
            const GroundFlow::Gates gates = ground_.gates(0, runway);
            tried = true;
            for (int g = gates.first; g < gates.first + gates.count; ++g) {
                if (!ground_.gateFits(0, g, type, GroundKind::Departure)) continue;
                takes = true;
                if (!plans.of(
                        [&] { return ground_.planDeparture(spot, g, type, w_.view, 0, *plan_); }))
                    continue;
                way = true;
                if (!ground_.fits(*plan_, w_.view)) continue;
                parking.unpark(spot);
                One& one = take(slot, *plan_, 0);
                one.aloneS = ground_.path(slot).secondsTo(plan_->holdM, 0, 0);
                return;
            }
            break;
        }
        if (tried) ++(way ? tally_.noRoom : takes ? tally_.noWay : tally_.noGate);
    }

    void arrive() {
        const int slot = freeSlot();
        if (slot < 0 || inUse_.empty() || count(GroundKind::Arrival) >= mostArrivals) return;
        const int runway =
            inUse_[static_cast<std::size_t>(rng_.index(static_cast<int>(inUse_.size())))];
        const SpotSize size = static_cast<SpotSize>(rng_.index(10) < 6 ? 0 : rng_.index(5) ? 1 : 2);
        const int type = typeFor(size, w_.runways[runway]);
        if (type < 0) return;
        const double alongM = rng_.uniform(150, 600), mps = ktToMps(rng_.uniform(20, 40));
        if (!plans.of([&] {
                return ground_.findArrival(0, runway, type, alongM, mps, w_.view, *plan_);
            })) {
            ++tally_.noArrival;
            return;
        }
        One& one = take(slot, *plan_, mps);
        one.aloneS = ground_.path(slot).secondsTo(ground_.path(slot).lengthM, 0, mps);
        one.clearM = plan_->clearM;
        // Its roll also goes over the runways that cross this one.
        one.bits = static_cast<std::uint16_t>(plan_->runways | w_.runways[runway].conflicts);
    }

    void mind(int slot) {
        One& one = ones_[static_cast<std::size_t>(slot)];
        const GroundMover& m = ground_.mover(slot);
        REQUIRE(m.id == one.id);
        const std::size_t why = static_cast<std::size_t>(m.wait);
        tally_.longestS[why] = std::max(tally_.longestS[why], m.standsS);
        if (ground_.arrived(slot)) {
            finish(slot);
            return;
        }
        const GroundPath& path = ground_.path(slot);
        const int next = ground_.nextCrossing(slot);
        if (next >= 0) {
            const GroundPath::Crossing& c = path.crossings[static_cast<std::size_t>(next)];
            if (c.holdM - m.alongM <= 5 * m.mps + 1 && free(c.runways) &&
                ground_.clearTo(slot, c.clearM, w_.view)) {
                ground_.release(slot);
                one.crossed[static_cast<std::size_t>(next)] = {c.clearM, c.runways};
            }
        } else if (ground_.kind(slot) == GroundKind::Departure && m.wait == GroundWait::Released &&
                   m.standsS > 0) {
            if (one.releaseS < 0) {
                one.releaseS = now_ + rng_.uniform(0, 40);
                one.taxiS = now_ - one.startS;
            } else if (now_ >= one.releaseS && free(m.holdRunways) &&
                       ground_.clearTo(slot, path.lengthM, w_.view)) {
                ground_.release(slot);
                one.bits = m.holdRunways;
            }
        }
        // Standing for the player: another way.
        if ((m.wait == GroundWait::Player || m.wait == GroundWait::Obstacle) && m.standsS > 8 &&
            now_ >= one.againS) {
            one.againS = now_ + 10;
            const bool turn = ground_.playerStillS() >= 20 && ground_.facesPlayer(slot, w_.view);
            const GroundKind was = ground_.kind(slot);
            if (ground_.reroute(slot, one.runway, turn, w_.view, nullptr, nullptr)) {
                ++tally_.reroutes;
                one.releaseS = -1;
                one.crossed = {};
                if (was != ground_.kind(slot)) ++tally_.wentBack;
            }
        }
    }

    void finish(int slot) {
        One& one = ones_[static_cast<std::size_t>(slot)];
        const GroundMover m = ground_.mover(slot);
        const GroundKind kind = ground_.kind(slot);
        ground_.stop(slot);
        if (kind == GroundKind::Departure) {
            ++tally_.departures;
            if (one.taxiS >= 0) {
                tally_.taxiS += one.taxiS;
                tally_.aloneS += one.aloneS;
            }
        } else {
            ++tally_.arrivals;
            if (one.aloneS > 0) {
                tally_.taxiS += now_ - one.startS;
                tally_.aloneS += one.aloneS;
            }
            ground_.parking(0).park(m.spot, m.typeIndex, shippedTypes().data());
        }
        one = {};
    }

    // ---- the pretend runways ----------------------------------------------------------------

    // Busy for 20 s out of every 90, each runway at its own time.
    bool free(std::uint16_t bits) const {
        for (int r = 0; r < w_.runways.count(); ++r) {
            if ((bits >> r & 1u) == 0) continue;
            const int pair = std::min(r, w_.runways[r].opposite < 0 ? r : w_.runways[r].opposite);
            if (std::fmod(now_ + 31 * pair, 90) < 20) return false;
        }
        return true;
    }

    // ---- the player ---------------------------------------------------------------------------

    void startPlayer() {
        const TaxiGraph& graph = ground_.graph(0);
        const TaxiLink& l = graph.link(rng_.index(graph.linkCount()));
        playerAt_ = {static_cast<int>(&l - &graph.link(0)), 0};
        way_.assign(1, graph.at(playerAt_));
        playerGoesS_ = 60;
        w_.player(way_[0]);
    }
    // Taxis from junction to junction and stops there for a while.
    void drivePlayer() {
        const TaxiGraph& graph = ground_.graph(0);
        constexpr double kMps = 5;
        if (leg_ + 1 >= way_.size()) {
            if (now_ < playerGoesS_) {
                w_.me.gsKt = 0;
                return;
            }
            TaxiRoute route;
            search_->from(graph, playerAt_, 0, 5.5);
            for (int k = 0; k < 20; ++k) {
                const int link = rng_.index(graph.linkCount());
                const TaxiPlace to{link, rng_.index(2) ? graph.link(link).lenM : 0.0};
                if (graph.link(link).crosses != 0 || !search_->route(to, 0, route)) continue;
                way_.clear();
                way_.push_back(graph.at(playerAt_));
                for (int i = 0; i < route.count; ++i) {
                    const int step = route.steps[static_cast<std::size_t>(i)];
                    const TaxiLink& l = graph.link(step / 2);
                    const bool toB = step % 2 == 0;
                    const double from = i == 0 ? route.from.alongM : toB ? 0 : l.lenM;
                    const double end = i + 1 == route.count ? to.alongM : toB ? l.lenM : 0;
                    for (double s = from; std::fabs(s - end) > 4; s += toB ? 4 : -4)
                        way_.push_back(graph.at({step / 2, s}));
                    way_.push_back(graph.at({step / 2, end}));
                }
                playerAt_ = to;
                leg_ = 0;
                into_ = 0;
                break;
            }
            playerGoesS_ = now_ + 30;
            return;
        }
        into_ += kMps * kTrafficTickS;
        while (leg_ + 1 < way_.size() && into_ > distM(way_[leg_], way_[leg_ + 1])) {
            into_ -= distM(way_[leg_], way_[leg_ + 1]);
            ++leg_;
        }
        if (leg_ + 1 >= way_.size()) {
            w_.player(way_.back(), w_.me.headingTrueRad);
            playerGoesS_ = now_ + rng_.uniform(10, 90);
            return;
        }
        const Pt2 a = way_[leg_], b = way_[leg_ + 1];
        const double lenM = distM(a, b), t = into_ / lenM;
        w_.player({a.eM + t * (b.eM - a.eM), a.nM + t * (b.nM - a.nM)},
                  std::atan2(b.eM - a.eM, b.nM - a.nM), kMps);
    }

    // ---- the independent checker ----------------------------------------------------------------

    void check() {
        std::array<std::uint16_t, kMaxTraffic> mayBeOn{};
        for (int slot = 0; slot < kMaxTraffic; ++slot) {
            const One& one = ones_[static_cast<std::size_t>(slot)];
            const GroundMover& m = ground_.mover(slot);
            if (m.id == 0) continue;
            std::uint16_t& on = mayBeOn[static_cast<std::size_t>(slot)];
            const bool departure = ground_.kind(slot) == GroundKind::Departure;
            if (departure || m.alongM < one.clearM + 1) on = one.bits;
            for (const auto& [clearM, bits] : one.crossed)
                if (m.alongM < clearM + 1) on = static_cast<std::uint16_t>(on | bits);
        }
        w_.craft(mayBeOn, craft_);
        checker_.tick(craft_, w_.view.player, playerShape_);
    }

    World& w_;
    GroundFlow& ground_;
    TrafficRng rng_;
    bool withPlayer_;
    GroundChecker checker_;
    AircraftShape playerShape_;
    std::unique_ptr<GroundPlan> plan_ = std::make_unique<GroundPlan>();
    std::unique_ptr<TaxiSearch> search_ = std::make_unique<TaxiSearch>();
    std::array<One, kMaxTraffic> ones_{};
    std::vector<int> inUse_;
    std::vector<GroundCraft> craft_;
    Tally tally_;
    double now_ = 0, departS_ = 0, arriveS_ = 10, movers_ = 0;
    long ticks_ = 0;
    std::uint32_t lastId_ = 0;
    // The player's way.
    TaxiPlace playerAt_;
    std::vector<Pt2> way_;
    std::size_t leg_ = 0;
    double into_ = 0, playerGoesS_ = 0;
};

std::string describe(const Traffic& t) {
    const Tally& a = t.tally();
    char text[320];
    std::snprintf(text, sizeof text,
                  "%.1f h: departures %d, arrivals %d (%.0f/h), taxi %.2f x alone, rings %d, "
                  "reroutes %d (back %d), not planned D %d/%d/%d A %d, longest standing: released "
                  "%.0f, traffic %.0f, player %.0f s",
                  t.hours(), a.departures, a.arrivals, (a.departures + a.arrivals) / t.hours(),
                  a.aloneS > 0 ? a.taxiS / a.aloneS : 0.0, a.rings, a.reroutes, a.wentBack,
                  a.noGate, a.noWay, a.noRoom, a.noArrival, a.longestS[1], a.longestS[2],
                  a.longestS[3]);
    return text;
}

}  // namespace

// ---- the checker --------------------------------------------------------------------------------

namespace {

struct Staged {  // a made-up aircraft for the checker, placed in east/north
    Airport airport = smallTaxiField();
    world::LocalFrame frame{airport.latDeg, airport.lonDeg};
    GroundChecker checker{airport};
    AircraftShape shape = typeAt(typeIndex("c172p")).shape;

    GroundCraft craft(std::uint32_t id, const Pt2& p, double headingRad, double mps) const {
        GroundCraft c;
        c.id = id;
        const LatLon where = frame.toLatLon(p);
        c.pose.latDeg = where.latDeg;
        c.pose.lonDeg = where.lonDeg;
        c.pose.headingTrueRad = c.pose.trackTrueRad = static_cast<float>(headingRad);
        c.pose.gsKt = static_cast<float>(mpsToKt(mps));
        c.pose.onGround = c.pose.gearDown = true;
        c.shape = shape;
        c.spanM = 11;
        c.moving = true;
        return c;
    }
    void tick(const std::vector<GroundCraft>& now, const PlayerView* player = nullptr) {
        checker.tick(now, player, shape);
    }
    // Only this rule, and it once at least.
    bool only(GroundRule r) const {
        return checker.count(r) > 0 && checker.total() == checker.count(r);
    }
};

}  // namespace

TEST_CASE("ground flow: the checker sees what it is there for") {
    const Pt2 p{300, 150};
    SUBCASE("nothing in order") {
        Staged s;
        for (int k = 0; k < 100; ++k)
            s.tick({s.craft(1, {300 + 0.5 * k, 150}, kPi / 2, 5), s.craft(2, {300, 250}, 0, 0)});
        CHECK(s.checker.total() == 0);
    }
    SUBCASE("overlap") {
        Staged s;
        s.tick({s.craft(1, p, 0, 0), s.craft(2, {303, 152}, 0, 0)});
        CHECK(s.only(GroundRule::Overlap));
    }
    SUBCASE("stopping too near a player who stands") {
        Staged s;
        World w(s.airport);
        w.player({360, 150});
        for (int k = 0; k <= 50; ++k) s.tick({s.craft(1, {310 + 0.2 * k, 150}, kPi / 2, 2)}, &w.me);
        CHECK(s.checker.total() == 0);
        s.tick({s.craft(1, {320, 150}, kPi / 2, 0)}, &w.me);
        CHECK(s.only(GroundRule::TooNearPlayer));
        // One the player finds standing there is not at fault, nor one that stops at once.
        Staged found, late;
        for (int k = 0; k < 100; ++k) found.tick({found.craft(1, {320, 150}, kPi / 2, 0)}, &w.me);
        CHECK(found.checker.total() == 0);
        w.player({360, 150}, 0, 3);
        late.tick({late.craft(1, {318, 150}, kPi / 2, 2)}, &w.me);
        w.player({360, 150});
        late.tick({late.craft(1, {318.2, 150}, kPi / 2, 2)}, &w.me);
        for (int k = 0; k < 100; ++k) late.tick({late.craft(1, {318.4, 150}, kPi / 2, 0)}, &w.me);
        CHECK(late.checker.total() == 0);
    }
    SUBCASE("driving on at a player who stands") {
        Staged s;
        World w(s.airport);
        w.player({360, 150});
        for (int k = 0; k <= 80; ++k) s.tick({s.craft(1, {330 + 0.2 * k, 150}, kPi / 2, 2)}, &w.me);
        CHECK(s.only(GroundRule::TooNearPlayer));
    }
    SUBCASE("turning off short of a player who stands") {
        Staged s;
        World w(s.airport);
        w.player({360, 150});
        for (int k = 0; k <= 80; ++k) s.tick({s.craft(1, {310 + 0.2 * k, 150}, kPi / 2, 2)}, &w.me);
        // 34 m short of them it turns left, on 8 m, and stops further on.
        for (double turnRad = 0; turnRad < kPi / 2; turnRad += 0.2 / 8)
            s.tick({s.craft(1, {326 + 8 * std::sin(turnRad), 158 - 8 * std::cos(turnRad)},
                            kPi / 2 - turnRad, 2)},
                   &w.me);
        for (int k = 0; k < 50; ++k) s.tick({s.craft(1, {334, 158 + 0.2 * k}, 0, 2)}, &w.me);
        s.tick({s.craft(1, {334, 168}, 0, 0)}, &w.me);
        CHECK_MESSAGE(s.checker.total() == 0, s.checker.report());
    }
    SUBCASE("jump") {
        Staged s;
        s.tick({s.craft(1, p, 0, 1)});
        s.tick({s.craft(1, {300, 160}, 0, 1)});
        CHECK(s.only(GroundRule::Jump));
    }
    SUBCASE("too fast off the runway") {
        Staged s;
        s.tick({s.craft(1, p, 0, ktToMps(20))});
        CHECK(s.only(GroundRule::TooFast));
    }
    SUBCASE("heading jump") {
        Staged s;
        s.tick({s.craft(1, p, 0, 0)});
        s.tick({s.craft(1, p, degToRad(10), 0)});
        CHECK(s.only(GroundRule::Spin));
    }
    SUBCASE("deadlock") {
        Staged s;
        GroundCraft a = s.craft(1, p, kPi / 2, 0), b = s.craft(2, {340, 150}, -kPi / 2, 0);
        a.wait = b.wait = GroundWait::Traffic;
        a.waitsFor = 2;
        b.waitsFor = 1;
        a.standsS = b.standsS = 31;
        s.tick({a, b});
        CHECK(s.only(GroundRule::Deadlock));
        // One that waits for one that is waiting to be released is in a queue, not stuck.
        Staged queue;
        b.wait = GroundWait::Released;
        queue.tick({a, b});
        CHECK(queue.checker.total() == 0);
    }
    SUBCASE("on a runway strip") {
        Staged s;
        GroundCraft a = s.craft(1, {300, 30}, 0, 0);
        s.tick({a});
        CHECK(s.only(GroundRule::OnStrip));
        Staged released;
        a.mayBeOn = 3;  // both ends
        released.tick({a});
        CHECK(released.checker.total() == 0);
    }
}

// ---- plans --------------------------------------------------------------------------------------

namespace {

// How far a place is off the pavement of the runways in bits.
double offPavementM(const World& w, const Pt2& p, std::uint16_t bits) {
    double leastM = 1e9;
    for (int r = 0; r < w.runways.count(); ++r) {
        if ((bits >> r & 1u) == 0) continue;
        const RunwayEnd& end = w.runways[r];
        const LatLon at = w.frame.toLatLon(p);
        const RunwayPos q = w.runways.position(r, at.latDeg, at.lonDeg);
        const double pastM = std::max({0.0, end.startM - q.alongM, q.alongM - end.endM});
        const double besideM = std::max(0.0, std::fabs(q.rightM) - end.halfWidthM);
        leastM = std::min(leastM, std::hypot(pastM, besideM));
    }
    return leastM;
}

// "" when the departure's way is as it should be.
std::string wrongWithDeparture(const World& w, const GroundPlan& plan) {
    const GroundPath& path = plan.path;
    const ParkingSpot& spot = w.ground->parking(0).spot(plan.spot);
    if (distM(path.at(0).at, spot.at) > 0.5) return "does not start on its spot";
    const LatLon last = w.frame.toLatLon(path.at(path.lengthM).at);
    if (std::fabs(w.runways.position(plan.runway, last.latDeg, last.lonDeg).rightM) > 0.5)
        return "does not end on the centerline";
    const double radiusM =
        0.5 * std::max(typeAt(plan.typeIndex).wingspanM, typeAt(plan.typeIndex).shape.lengthM);
    const double offM = offPavementM(w, path.at(plan.holdM).at, plan.runways);
    if (offM < radiusM + 4.9) return "holds short on the pavement";
    if (offM < kHoldShortM - 1) {
        for (double s = std::max(0.0, plan.holdM - 100); s < plan.holdM; s += 2)
            if (offPavementM(w, path.at(s).at, plan.runways) > offM + 1.5)
                return "holds short nearer than it had to";
    }
    for (double s = 0; s < plan.holdM; s += 2) {
        const Pt2 p = path.at(s).at;
        bool crossing = false;
        for (int i = 0; i < path.crossingCount; ++i) {
            const GroundPath::Crossing& c = path.crossings[static_cast<std::size_t>(i)];
            crossing = crossing || (s >= c.holdM && s <= c.clearM);
        }
        for (int r = 0; r < w.runways.count() && !crossing; ++r) {
            const RunwayEnd& end = w.runways[r];
            const LatLon at = w.frame.toLatLon(p);
            const RunwayPos q = w.runways.position(r, at.latDeg, at.lonDeg);
            if (q.alongM > end.startM - 59 && q.alongM < end.endM + 59 &&
                std::fabs(q.rightM) < end.halfWidthM + 14)
                return "is on a strip before its hold short point";
        }
    }
    return "";
}

}  // namespace

TEST_CASE("ground flow: departures start on a spot and hold short of the runway") {
    for (const Airport& airport : {smallTaxiField(), kothLikeField(), oneWayInField(), heavyField(),
                                   fsim::testing::kpdxSizedAirport()}) {
        Scene w(airport);
        const Parking& parking = w.ground->parking(0);
        int planned = 0, crossing = 0;
        for (const char* id : {"c172p", "737", "B747"}) {
            const int type = typeIndex(id);
            for (int spot = 0; spot < parking.spotCount(); spot += 3) {
                if (!parking.spot(spot).reachable ||
                    parking.spot(spot).size != spotSizeFor(typeAt(type)))
                    continue;
                for (int gate = 0; gate < w.ground->graph(0).gateCount(); ++gate) {
                    if (!w.ground->gateFits(0, gate, type, GroundKind::Departure) ||
                        !w.ground->planDeparture(spot, gate, type, w.view, 0, *w.plan))
                        continue;
                    ++planned;
                    crossing += w.plan->path.crossingCount > 0;
                    const std::string wrong = wrongWithDeparture(w, *w.plan);
                    REQUIRE_MESSAGE(wrong.empty(), airport.ident << " " << id << " spot " << spot
                                                                 << " gate " << gate << ": "
                                                                 << wrong);
                }
            }
        }
        CHECK_MESSAGE(planned > 0, airport.ident);
        if (airport.ident == "XKPX") CHECK(crossing > 0);
    }
}

TEST_CASE("ground flow: an arrival takes the first exit it can make") {
    Scene w(smallTaxiField());  // exits at 0, 550 and 1,500 m
    const auto exitM = [&w](double alongM) {
        REQUIRE(w.ground->findArrival(0, 0, w.light, alongM, ktToMps(40), w.view, *w.plan));
        return w.ground->graph(0).gate(w.plan->gate).alongM;
    };
    CHECK(exitM(150) == doctest::Approx(550).epsilon(0.05));
    CHECK(exitM(500) == doctest::Approx(1500).epsilon(0.05));
    // It rolls on at 40 kt and stops on its spot, nose in.
    w.land(0, 150, ktToMps(40));
    const int spot = w.plan->spot;
    CHECK(w.ground->parking(0).heldBy(spot) == 1);
    REQUIRE(w.runUntil(400, [&w] { return w.ground->arrived(0); }));
    CHECK(w.mover(0).mps == 0);
    CHECK(distM(w.at(0), w.ground->parking(0).spot(spot).at) < 0.5);
    w.ground->stop(0);
    CHECK(w.mover(0).id == 0);
    CHECK(w.ground->parking(0).heldBy(spot) == 0);
    CHECK_MESSAGE(w.checker.total() == 0, w.checker.report());
}

TEST_CASE("ground flow: one that has taxied in turns round and leaves again") {
    for (const Airport& airport : {kothLikeField(), fsim::testing::kpdxSizedAirport()}) {
        Scene w(airport);
        Parking& parking = w.ground->parking(0);
        int left = 0;
        for (int spot = 0; spot < parking.spotCount(); ++spot) {
            const ParkingSpot& s = parking.spot(spot);
            if (!s.reachable || s.size != SpotSize::Light) continue;
            // Every other spot taken: it goes to this one.
            parking.unpark(spot);
            for (int i = 0; i < parking.spotCount(); ++i) parking.hold(i, i == spot ? 0 : 999);
            if (!w.ground->findArrival(0, 0, w.light, 150, 20, w.view, *w.plan)) continue;
            w.ground->start(0, 1, *w.plan, 20, w.view);
            REQUIRE(w.ground->mover(0).spot == spot);
            while (!w.ground->arrived(0)) w.ground->tick(0, w.view);
            const double inRad = w.ground->pose(0).headingTrueRad;
            w.ground->stop(0);
            for (int i = 0; i < parking.spotCount(); ++i) parking.hold(i, 0);
            bool out = false;
            for (int g = 0; g < w.ground->graph(0).gateCount() && !out; ++g)
                out = w.ground->planDeparture(spot, g, w.light, w.view, 0, *w.plan);
            REQUIRE_MESSAGE(out, airport.ident << " spot " << spot);
            CHECK(std::fabs(wrapPi(w.plan->path.at(0).headingRad - inRad)) < degToRad(1));
            ++left;
        }
        CHECK_MESSAGE(left > 3, airport.ident);
    }
}

// ---- among each other ---------------------------------------------------------------------------

TEST_CASE("ground flow: a queue at the hold short point, 30 m apart") {
    Scene w(smallTaxiField());
    w.depart(0, kSpurApron, 0);
    const int spot = w.mover(0).spot;
    CHECK(w.ground->parking(0).heldBy(spot) == 1);
    w.run(40);
    CHECK(w.ground->parking(0).heldBy(spot) == 0);  // it has left it behind
    w.depart(1, kSpurApron, 0);
    REQUIRE(w.runUntil(600, [&w] { return w.atHoldShort(0) && w.stands(1, GroundWait::Traffic); }));
    CHECK(w.mover(1).waitsFor == 1);
    // Measured along the way: round a corner the straight line between them is a little shorter.
    CHECK(w.gapM(0, 1) > kGroundGapM - 6);
    CHECK(w.gapM(0, 1) < kGroundGapM + 6);
    CHECK(w.mover(0).alongM == doctest::Approx(w.mover(0).holdM).epsilon(0.001));
    CHECK_FALSE(w.ground->clearTo(1, w.ground->path(1).lengthM, w.view));
    // Released, the first one goes onto the runway and the second moves up.
    REQUIRE(w.ground->clearTo(0, w.ground->path(0).lengthM, w.view));
    w.release(0);
    REQUIRE(w.runUntil(200, [&w] { return w.ground->arrived(0); }));
    CHECK(w.mover(0).mps <= doctest::Approx(ktToMps(8)).epsilon(0.01));
    w.ground->stop(0);
    REQUIRE(w.runUntil(200, [&w] { return w.atHoldShort(1); }));
    CHECK_MESSAGE(w.checker.total() == 0, w.checker.report());
}

TEST_CASE("ground flow: the one that gets to a junction first goes first") {
    Scene w(kothLikeField());
    w.depart(0, {1700, 320}, 0);  // from the far apron: a long way to the junction at (600, 150)
    w.depart(1, {600, 330}, 0);   // next to it
    bool stoodForTheFar = false;
    REQUIRE(w.runUntil(600, [&w, &stoodForTheFar] {
        stoodForTheFar = stoodForTheFar || (w.mover(1).waitsFor == 1 && w.mover(1).standsS > 1);
        return w.atHoldShort(1);
    }));
    CHECK_FALSE(stoodForTheFar);
    REQUIRE(w.runUntil(600, [&w] { return w.stands(0, GroundWait::Traffic); }));
    CHECK(w.mover(0).waitsFor == 2);
    CHECK_MESSAGE(w.checker.total() == 0, w.checker.report());
}

TEST_CASE("ground flow: head on on one taxiway, one waits outside") {
    Scene w(kothLikeField());
    // The far apron is taken: the arrival has to come west along the parallel taxiway.
    Parking& parking = w.ground->parking(0);
    for (int i = 0; i < parking.spotCount(); ++i)
        if (parking.spot(i).at.eM > 1000) parking.hold(i, 999);
    w.land(0, 1500, 15);
    w.depart(1, {700, 330}, 0, 1);  // to the runway end at the other side of the field
    bool waited = false;
    REQUIRE(w.runUntil(900, [&w, &waited] {
        waited = waited || w.stands(1, GroundWait::Traffic);
        return w.ground->arrived(0) && w.atHoldShort(1);
    }));
    CHECK(waited);
    CHECK_MESSAGE(w.checker.total() == 0, w.checker.report());
}

TEST_CASE("ground flow: a runway in the way waits for its release") {
    Scene w(fsim::testing::kpdxSizedAirport());
    const Parking& parking = w.ground->parking(0);
    bool found = false;
    for (int spot = 0; spot < parking.spotCount() && !found; ++spot) {
        if (!parking.spot(spot).reachable || parking.spot(spot).size != SpotSize::Light) continue;
        for (int gate = 0; gate < w.ground->graph(0).gateCount() && !found; ++gate) {
            found = w.ground->gateFits(0, gate, w.light, GroundKind::Departure) &&
                    w.ground->planDeparture(spot, gate, w.light, w.view, 0, *w.plan) &&
                    w.plan->path.crossingCount > 0;
            if (found) w.ground->parking(0).unpark(spot);
        }
    }
    REQUIRE(found);
    REQUIRE(w.ground->fits(*w.plan, w.view));
    w.ground->start(0, 1, *w.plan, 0, w.view);
    const GroundPath::Crossing crossing = w.plan->path.crossings[0];
    REQUIRE(w.runUntil(1500, [&w] { return w.stands(0, GroundWait::Released); }));
    CHECK(w.ground->nextCrossing(0) == 0);
    CHECK(w.mover(0).alongM == doctest::Approx(crossing.holdM).epsilon(0.001));
    w.run(30);
    CHECK(w.mover(0).alongM == doctest::Approx(crossing.holdM).epsilon(0.001));
    w.mayBeOn[0] = crossing.runways;
    w.ground->release(0);
    CHECK(w.ground->nextCrossing(0) != 0);
    REQUIRE(w.runUntil(300, [&w, &crossing] { return w.mover(0).alongM > crossing.clearM + 1; }));
    w.mayBeOn[0] = 0;
    REQUIRE(w.runUntil(1500, [&w] { return w.stands(0, GroundWait::Released); }));
    CHECK_MESSAGE(w.checker.total() == 0, w.checker.report());
}

TEST_CASE("ground flow: halt stops it and lets it go on") {
    Scene w(smallTaxiField());
    w.depart(0, kSpurApron, 0);
    w.run(40);
    w.ground->halt(0, true);
    w.run(5);
    CHECK(w.mover(0).mps == 0);
    const double stoodM = w.mover(0).alongM;
    w.run(20);
    CHECK(w.mover(0).alongM == stoodM);
    w.ground->halt(0, false);
    w.run(10);
    CHECK(w.mover(0).alongM > stoodM + 10);
    // And what it says it takes is what it takes.
    const double toM = w.mover(0).holdM - 60, fromS = w.view.nowS;  // before it brakes
    const double saidS = w.ground->secondsTo(0, toM);
    REQUIRE(w.runUntil(600, [&w, toM] { return w.mover(0).alongM > toM; }));
    CHECK(w.view.nowS - fromS == doctest::Approx(saidS).epsilon(0.05));
}

// ---- the player and obstacles -------------------------------------------------------------------

TEST_CASE("ground flow: stops 60 m from the player and goes round when there is a way") {
    Scene w(smallTaxiField());  // entries at 0 and 550 m, the taxiway from the apron at 750 m
    w.depart(0, kSpurApron, 0);
    const Pt2 me{500, 150};  // the mover stops before it has passed the entry at 550 m
    w.player(me);
    REQUIRE(w.runUntil(300, [&w] { return w.stands(0, GroundWait::Player); }));
    CHECK(distM(w.at(0), me) > kPlayerGapM - 2);
    CHECK(distM(w.at(0), me) < kPlayerGapM + 8);
    CHECK(w.ground->facesPlayer(0, w.view));
    // No way but by the gate asked for: nothing changes.
    const int gate0 = w.gateNear(0, 0);
    CHECK_FALSE(w.ground->reroute(
        0, 0, false, w.view,
        [](const void* wanted, int gate) { return gate == *static_cast<const int*>(wanted); },
        &gate0));
    REQUIRE(w.ground->reroute(0, 0, false, w.view, nullptr, nullptr));
    CHECK(w.ground->kind(0) == GroundKind::Departure);
    REQUIRE(w.runUntil(300, [&w] { return w.atHoldShort(0); }));
    CHECK(w.at(0).eM == doctest::Approx(550).epsilon(0.05));
    CHECK_MESSAGE(w.checker.total() == 0, w.checker.report());
}

TEST_CASE("ground flow: waits, and after 20 s turns round and goes back") {
    Scene w(oneWayInField());
    w.depart(0, {900, 330}, 0);
    const int spot = w.mover(0).spot;
    w.player({1000, 170});
    REQUIRE(w.runUntil(300, [&w] { return w.stands(0, GroundWait::Player); }));
    CHECK(distM(w.at(0), {1000, 170}) > kPlayerGapM - 2);
    CHECK_FALSE(w.ground->reroute(0, 0, false, w.view, nullptr, nullptr));
    w.run(20);
    CHECK(w.ground->playerStillS() >= 20);
    REQUIRE(w.ground->facesPlayer(0, w.view));
    REQUIRE(w.ground->reroute(0, 0, true, w.view, nullptr, nullptr));
    CHECK(w.ground->kind(0) == GroundKind::Arrival);
    const int back = w.mover(0).spot;
    CHECK(w.ground->parking(0).heldBy(back) == 1);
    if (back != spot) CHECK(w.ground->parking(0).heldBy(spot) == 0);
    REQUIRE(w.runUntil(600, [&w] { return w.ground->arrived(0); }));
    CHECK(distM(w.at(0), w.ground->parking(0).spot(back).at) < 0.5);
    CHECK_MESSAGE(w.checker.total() == 0, w.checker.report());
}

TEST_CASE("ground flow: a player beside the taxiway holds nobody up") {
    Scene alone(smallTaxiField()), beside(smallTaxiField());
    beside.player({300, 170});  // 20 m off the line: wing tips 9 m clear
    for (Scene* w : {&alone, &beside}) {
        w->depart(0, kSpurApron, 0);
        REQUIRE(w->runUntil(600, [w] { return w->atHoldShort(0); }));
    }
    CHECK(beside.view.nowS == alone.view.nowS);
    CHECK_MESSAGE(beside.checker.total() == 0, beside.checker.report());
}

TEST_CASE("ground flow: an obstacle is kept 30 m off, and planned round") {
    Scene w(smallTaxiField());
    w.depart(0, kSpurApron, 0);
    w.obstacles.push_back({{300, 150}, 8});
    REQUIRE(w.runUntil(300, [&w] { return w.stands(0, GroundWait::Obstacle); }));
    const double gapM = distM(w.at(0), {300, 150}) - 8 - w.mover(0).radiusM;
    CHECK(gapM > kGroundGapM - 1);
    CHECK(gapM < kGroundGapM + 6);
    w.obstacles.clear();
    REQUIRE(w.runUntil(600, [&w] { return w.atHoldShort(0); }));
    // With something on the exit at 550 m an arrival goes on to the next.
    w.obstacles.push_back({{550, 100}, 8});
    w.view.obstacles = w.obstacles.data();
    w.view.obstacleCount = 1;
    REQUIRE(w.ground->findArrival(0, 0, w.light, 150, ktToMps(40), w.view, *w.plan));
    CHECK(w.ground->graph(0).gate(w.plan->gate).alongM == doctest::Approx(1500).epsilon(0.05));
    CHECK_MESSAGE(w.checker.total() == 0, w.checker.report());
}

// ---- the net below the rule ---------------------------------------------------------------------

TEST_CASE("ground flow: a ring made by hand is found and pushed through") {
    Scene w(smallTaxiField());
    // An arrival that will go east along the taxiway, planned while nothing is on it.
    auto arrival = std::make_unique<GroundPlan>();
    REQUIRE(w.ground->findArrival(0, 0, w.light, 150, 15, w.view, *arrival));
    const int spot = w.spotNear({850, 390});
    REQUIRE(spot != arrival->spot);
    REQUIRE(w.ground->planDeparture(spot, w.gateNear(0, 0), w.light, w.view, 0, *w.plan));
    w.ground->start(0, 1, *w.plan, 0, w.view);
    w.run(20);
    CHECK(w.ground->ring(0) < 0);
    // Put on the taxiway head on, without asking whether it fits.
    arrival->startM = arrival->path.nearestM({650, 150}, 0, arrival->path.lengthM);
    w.ground->start(1, 2, *arrival, 0, w.view);
    const auto tick = [&w](int times) {
        for (int k = 0; k < times; ++k) w.ground->tick(0, w.view);
    };
    for (int k = 0; k < 600 && w.ground->ring(0) < 0; ++k) tick(10);
    const int stuck = w.ground->ring(0);
    REQUIRE(stuck >= 0);
    CHECK(w.ground->check() != nullptr);
    w.ground->pushOn(stuck);
    tick(12000);
    CHECK(w.ground->ring(0) < 0);
    CHECK(w.ground->check() == nullptr);
    CHECK(w.mover(0).alongM == doctest::Approx(w.mover(0).holdM).epsilon(0.001));
    CHECK(w.ground->arrived(1));
}

// ---- airports -----------------------------------------------------------------------------------

TEST_CASE("ground flow: opening in steps gives the same airport") {
    const Airport airport = fsim::testing::kpdxSizedAirport();
    Scene whole(airport);
    World steps(airport);
    steps.ground->beginOpen(0, steps.airport, steps.runways, shippedTypes().data(), typeCount(),
                            steps.terrain, nullptr);
    int taken = 1;
    while (!steps.ground->openStep(0)) {
        CHECK(steps.ground->parking(0).spotCount() == 0);
        CHECK(steps.ground->gates(0, 0).count == 0);
        steps.ground->tick(0, steps.view);
        REQUIRE(++taken < 20);
    }
    CHECK(taken >= 3);
    const Parking &a = whole.ground->parking(0), &b = steps.ground->parking(0);
    REQUIRE(a.spotCount() == b.spotCount());
    for (int i = 0; i < a.spotCount(); ++i) {
        CHECK(a.spot(i).at.eM == b.spot(i).at.eM);
        CHECK(a.parkedType(i) == b.parkedType(i));
    }
    REQUIRE(whole.ground->graph(0).gateCount() == steps.ground->graph(0).gateCount());
    for (int g = 0; g < whole.ground->graph(0).gateCount(); ++g)
        CHECK(whole.ground->gateFits(0, g, whole.light, GroundKind::Departure) ==
              steps.ground->gateFits(0, g, whole.light, GroundKind::Departure));
    CHECK(steps.ground->openStep(0));
}

TEST_CASE("ground flow: the fields are independent, and closing one forgets it") {
    Scene w(smallTaxiField());
    w.depart(0, kSpurApron, 0);
    w.ground->open(1, w.airport, w.runways, shippedTypes().data(), typeCount(), w.terrain, nullptr);
    w.ground->tick(1, w.view);
    CHECK(w.mover(0).alongM == 0);
    w.run(20);
    CHECK(w.mover(0).alongM > 10);
    w.ground->close(1);
    CHECK(w.mover(0).id == 1);
    w.ground->close(0);
    CHECK(w.mover(0).id == 0);
    CHECK(w.ground->parking(0).spotCount() == 0);
    CHECK(w.ground->check() == nullptr);
}

TEST_CASE("ground flow: nothing is allocated once an airport is open") {
    Scene w(fsim::testing::kpdxSizedAirport());
    const Parking& parking = w.ground->parking(0);
    std::vector<int> spots;
    for (int i = 0; i < parking.spotCount() && spots.size() < 40; ++i)
        if (parking.spot(i).reachable && parking.spot(i).size == SpotSize::Light)
            spots.push_back(i);
    w.player({0, 0});
    const std::size_t before = fsim::test::allocationCount();
    int started = 0;
    for (std::size_t k = 0; k < spots.size() && started < 6; ++k) {
        const GroundFlow::Gates gates = w.ground->gates(0, static_cast<int>(k % 4));
        if (gates.count == 0 ||
            !w.ground->planDeparture(spots[k], gates.first, w.light, w.view, 0, *w.plan) ||
            !w.ground->fits(*w.plan, w.view))
            continue;
        w.ground->parking(0).unpark(spots[k]);
        w.ground->start(started, static_cast<std::uint32_t>(started + 1), *w.plan, 0, w.view);
        ++started;
    }
    if (w.ground->findArrival(0, 0, w.light, 200, 15, w.view, *w.plan))
        w.ground->start(7, 8, *w.plan, 15, w.view);
    for (int k = 0; k < 3000; ++k) {
        w.view.nowS += kTrafficTickS;
        w.ground->tick(0, w.view);
    }
    for (int slot = 0; slot < 8; ++slot) {
        w.ground->pose(slot);
        w.ground->release(slot);
        w.ground->clearTo(slot, 500, w.view);
        w.ground->secondsTo(slot, 500);
        w.ground->reroute(slot, 0, true, w.view, nullptr, nullptr);
    }
    w.ground->ring(0);
    w.ground->check();
    w.ground->stop(0);
    CHECK(started >= 4);
    CHECK(fsim::test::allocationCount() == before);
}

TEST_CASE("ground flow: the same seed gives the same run") {
    World a(fsim::testing::kpdxSizedAirport()), b(fsim::testing::kpdxSizedAirport());
    Traffic first(a, 7, true), second(b, 7, true);
    first.run(300);
    second.run(300);
    CHECK(describe(first) == describe(second));
    for (int slot = 0; slot < kMaxTraffic; ++slot) {
        CHECK(a.ground->mover(slot).id == b.ground->mover(slot).id);
        CHECK(a.ground->mover(slot).alongM == b.ground->mover(slot).alongM);
    }
}

// ---- soak ---------------------------------------------------------------------------------------

TEST_CASE("ground flow: soak") {
    struct Site {
        const char* name;
        Airport airport;
        double leastPerHour;
    };
    const Site sites[] = {{"KPDX-sized", fsim::testing::kpdxSizedAirport(), 30},
                          {"KOTH-like", kothLikeField(), 20},
                          {"one way in", oneWayInField(), 20},
                          {"heavy", heavyField(), 20}};
    const double seconds = longTests() ? 4 * 3600.0 : 900.0;
    const std::uint64_t seeds = static_cast<std::uint64_t>(envInt("FSIM_GROUND_SEEDS", 1));
    const int only = envInt("FSIM_GROUND_SITE", -1);
    for (std::size_t i = 0; i < std::size(sites); ++i) {
        if (only >= 0 && static_cast<int>(i) != only) continue;
        for (const bool player : {false, true}) {
            for (std::uint64_t seed = 1; seed <= seeds; ++seed) {
                World w(sites[i].airport);
                Traffic t(w, 100 * seed + i, player);
                t.run(seconds);
                const std::string line = std::string(sites[i].name) +
                                         (player ? ", a player" : ", alone") + ", seed " +
                                         std::to_string(seed) + ": " + describe(t);
                MESSAGE(line);
                CHECK_MESSAGE(t.checker().total() == 0, line << " " << t.checker().report());
                CHECK_MESSAGE(t.tally().broken == "", line << " " << t.tally().broken);
                CHECK_MESSAGE(t.tally().rings == 0, line);
                const double rate = (t.tally().departures + t.tally().arrivals) / t.hours();
                CHECK_MESSAGE(rate >= (player ? 0.5 : 1) * sites[i].leastPerHour, line);
                if (!player) CHECK_MESSAGE(t.tally().taxiS < 2.0 * t.tally().aloneS, line);
            }
        }
    }
}

// ---- the real pack ------------------------------------------------------------------------------

TEST_CASE("ground flow: the real pack" * doctest::skip()) {
    const char* dir = std::getenv("FSIM_PACK");
    REQUIRE(dir);
    CsvNavDatabase nav;
    std::string error;
    REQUIRE_MESSAGE(nav.load(std::string(dir) + "/nav", error), error);
    const double seconds = 3600.0 * envInt("FSIM_GROUND_HOURS", 2);
    for (const char* ident : {"KPDX", "KOTH", "KEUG", "KHIO"}) {
        const Airport* airport = nav.findAirport(ident);
        REQUIRE(airport);
        {
            World w(*airport);
            std::printf("%s: %d spots, %d links, %d gates\n", ident,
                        w.ground->parking(0).spotCount(), w.ground->graph(0).linkCount(),
                        w.ground->graph(0).gateCount());
            double stepMs[3] = {1e9, 1e9, 1e9};
            for (int i = 0; i < 5; ++i) {
                w.ground->beginOpen(0, w.airport, w.runways, shippedTypes().data(), typeCount(),
                                    w.terrain, nullptr);
                bool done = false;
                for (int k = 0; !done; ++k) {
                    const auto t0 = std::chrono::steady_clock::now();
                    done = w.ground->openStep(0);
                    const std::chrono::duration<double, std::milli> ms =
                        std::chrono::steady_clock::now() - t0;
                    stepMs[k] = std::min(stepMs[k], ms.count());
                }
            }
            std::printf("  opening, ms: graph %.2f, spots %.2f, rest %.2f\n", stepMs[0], stepMs[1],
                        stepMs[2]);
            std::printf("  departure gates that take a Light/Airliner/Heavy (arrival):");
            for (int r = 0; r < w.runways.count(); ++r) {
                const GroundFlow::Gates g = w.ground->gates(0, r);
                std::printf(" %s", airport->runways[static_cast<std::size_t>(r)].ident.c_str());
                for (const GroundKind kind : {GroundKind::Departure, GroundKind::Arrival}) {
                    const char* sep = kind == GroundKind::Departure ? " " : " (";
                    for (const char* id : {"c172p", "A320", "B747"}) {
                        int n = 0;
                        for (int i = g.first; i < g.first + g.count; ++i)
                            n += w.ground->gateFits(0, i, typeIndex(id), kind);
                        std::printf("%s%d", sep, n);
                        sep = "/";
                    }
                }
                std::printf(")");
            }
            std::printf("\n");
        }
        for (const bool player : {false, true}) {
            World w(*airport);
            Traffic t(w, 11, player);
            t.run(seconds);
            std::printf("  %s: %s\n    changes %d; findings %ld %s; broken '%s'\n",
                        player ? "a player" : "alone", describe(t).c_str(),
                        w.ground->placeChanges(0), t.checker().total(),
                        t.checker().report().c_str(), t.tally().broken.c_str());
            std::printf("    %.1f movers; tick %s\n    plan %s\n", t.movers(),
                        t.ticks.text().c_str(), t.plans.text().c_str());
            CHECK(t.checker().total() == 0);
            CHECK(t.tally().broken == "");
        }
        {  // as busy as it gets
            World w(*airport);
            Traffic t(w, 12, false);
            t.mostDepartures = t.mostArrivals = 6;
            t.run(seconds, 12, 15);
            std::printf("  busy: %s\n    %.1f movers, changes %d, findings %ld; tick %s\n",
                        describe(t).c_str(), t.movers(), w.ground->placeChanges(0),
                        t.checker().total(), t.ticks.text().c_str());
            CHECK(t.checker().total() == 0);
        }
    }
}

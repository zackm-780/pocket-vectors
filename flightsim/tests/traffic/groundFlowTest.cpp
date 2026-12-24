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
};

// ---- the traffic of a soak ----------------------------------------------------------------------

struct Tally {
    int departures = 0, arrivals = 0, rings = 0, reroutes = 0, wentBack = 0;
    int noDeparture = 0, noArrival = 0;  // times none could be planned
    double taxiS = 0, aloneS = 0;        // of those that got through
    std::array<double, 5> longestS{};    // standing, by GroundWait
    std::string broken;                  // the first that check() said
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
            ground_.tick(0, w_.view);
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
        if (slot < 0 || inUse_.empty() || count(GroundKind::Departure) >= 5) return;
        Parking& parking = ground_.parking(0);
        const int runway =
            inUse_[static_cast<std::size_t>(rng_.index(static_cast<int>(inUse_.size())))];
        const int first = rng_.index(std::max(1, parking.spotCount()));
        for (int k = 0; k < parking.spotCount(); ++k) {
            const int spot = (first + k) % parking.spotCount();
            const ParkingSpot& s = parking.spot(spot);
            if (!s.reachable || s.blocked || parking.heldBy(spot) != 0) continue;
            int type = parking.parkedType(spot);
            if (type < 0) type = typeFor(s.size, w_.runways[runway]);
            if (type < 0 || typeAt(type).minRunwayFt > w_.runways[runway].lengthFt) continue;
            const GroundFlow::Gates gates = ground_.gates(0, runway);
            for (int g = gates.first; g < gates.first + gates.count; ++g) {
                if (!ground_.gateFits(0, g, type, GroundKind::Departure) ||
                    !ground_.planDeparture(spot, g, type, w_.view, 0, *plan_) ||
                    !ground_.fits(*plan_, w_.view))
                    continue;
                parking.unpark(spot);
                One& one = take(slot, *plan_, 0);
                one.aloneS = ground_.path(slot).secondsTo(plan_->holdM, 0, 0);
                return;
            }
            break;
        }
        ++tally_.noDeparture;
    }

    void arrive() {
        const int slot = freeSlot();
        if (slot < 0 || inUse_.empty() || count(GroundKind::Arrival) >= 4) return;
        const int runway =
            inUse_[static_cast<std::size_t>(rng_.index(static_cast<int>(inUse_.size())))];
        const SpotSize size = static_cast<SpotSize>(rng_.index(10) < 6 ? 0 : rng_.index(5) ? 1 : 2);
        const int type = typeFor(size, w_.runways[runway]);
        if (type < 0) return;
        const double alongM = rng_.uniform(150, 600), mps = ktToMps(rng_.uniform(20, 40));
        if (!ground_.findArrival(0, runway, type, alongM, mps, w_.view, *plan_)) {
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
        craft_.clear();
        for (int slot = 0; slot < kMaxTraffic; ++slot) {
            const One& one = ones_[static_cast<std::size_t>(slot)];
            const GroundMover& m = ground_.mover(slot);
            if (m.id == 0) continue;
            GroundCraft c;
            c.id = m.id;
            c.pose = ground_.pose(slot);
            c.shape = typeAt(m.typeIndex).shape;
            c.spanM = typeAt(m.typeIndex).wingspanM;
            c.moving = true;
            c.wait = m.wait;
            c.waitsFor = m.waitsFor;
            c.standsS = m.standsS;
            c.done = ground_.arrived(slot);
            const bool departure = ground_.kind(slot) == GroundKind::Departure;
            if (departure || m.alongM < one.clearM + 1) c.mayBeOn = one.bits;
            for (const auto& [clearM, bits] : one.crossed)
                if (m.alongM < clearM + 1) c.mayBeOn = static_cast<std::uint16_t>(c.mayBeOn | bits);
            craft_.push_back(c);
        }
        const Parking& parking = ground_.parking(0);
        for (int i = 0; i < parking.spotCount(); ++i) {
            const int t = parking.parkedType(i);
            if (t < 0) continue;
            GroundCraft c;
            c.id = 1000000u + static_cast<std::uint32_t>(i);
            c.pose = parkedPose(parking.spot(i), w_.runways, w_.terrain);
            c.shape = typeAt(t).shape;
            c.spanM = typeAt(t).wingspanM;
            craft_.push_back(c);
        }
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
    double now_ = 0, departS_ = 0, arriveS_ = 10;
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
                  "reroutes %d (back %d), not planned D %d A %d, longest standing: released %.0f, "
                  "traffic %.0f, player %.0f s",
                  t.hours(), a.departures, a.arrivals, (a.departures + a.arrivals) / t.hours(),
                  a.aloneS > 0 ? a.taxiS / a.aloneS : 0.0, a.rings, a.reroutes, a.wentBack,
                  a.noDeparture, a.noArrival, a.longestS[1], a.longestS[2], a.longestS[3]);
    return text;
}

}  // namespace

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

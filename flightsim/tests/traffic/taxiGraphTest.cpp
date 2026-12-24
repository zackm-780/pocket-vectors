// A6: the taxiway graph and the searches on it, on made-up airports. The last test reads a real data
// pack and prints what it finds (local only, never in CI):
//   FSIM_PACK=<dir> ./flightsim_tests -tc="taxi graph: the real pack" -ns

#include <doctest/doctest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "core/Units.h"
#include "nav/NavDb.h"
#include "traffic/TaxiGraph.h"
#include "traffic/TrafficSystem.h"
#include "traffic/allocCounter.h"
#include "traffic/taxiFixture.h"

using namespace fsim;
using namespace fsim::traffic;
using fsim::testing::AirportBuilder;
using fsim::traffic::test::kTaxiRunwayM;
using fsim::traffic::test::kTaxiStripM;
using fsim::traffic::test::smallTaxiField;
using fsim::traffic::test::taxiBuilder;
using fsim::traffic::test::TaxiField;
using world::Pt2;

namespace {

double distM(const Pt2& a, const Pt2& b) {
    return std::hypot(a.eM - b.eM, a.nM - b.nM);
}

// The cost from one place to another, and the route when there is one.
double costOf(const TaxiField& f, const TaxiPlace& from, const TaxiPlace& to, int toward = 0,
              int arrive = 0, const TaxiClosed* closed = nullptr, double halfSpanM = 5) {
    const auto search = std::make_unique<TaxiSearch>();
    search->from(*f.graph, from, toward, halfSpanM, closed);
    return search->cost(to, arrive);
}

std::vector<RunwayGate> gatesOf(const TaxiGraph& g, int runway) {
    std::vector<RunwayGate> out;
    for (int i = 0; i < g.gateCount(); ++i)
        if (g.gate(i).runway == runway) out.push_back(g.gate(i));
    return out;
}

int crossingCount(const TaxiGraph& g) {
    int n = 0;
    for (int i = 0; i < g.linkCount(); ++i) n += g.link(i).crosses != 0;
    return n;
}

int networkCount(const TaxiGraph& g) {
    int n = 0;
    for (int i = 0; i < g.nodeCount(); ++i) n = std::max(n, g.node(i).network + 1);
    return n;
}

// Metres inside the nearest strip, from the runways' own geometry; <= 0 outside all of them.
double depthOnStripM(const TaxiField& f, const Pt2& p) {
    const LatLon at = world::LocalFrame(f.airport.latDeg, f.airport.lonDeg).toLatLon(p);
    double deepest = 0;
    for (int r = 0; r < f.runways.count(); ++r) {
        const RunwayPos q = f.runways.position(r, at.latDeg, at.lonDeg);
        const RunwayEnd& e = f.runways[r];
        const double depthM = std::min({q.alongM - (e.startM - 60), e.endM + 60 - q.alongM,
                                        e.halfWidthM + kRunwayStripM - std::fabs(q.rightM)});
        deepest = std::max(deepest, depthM);
    }
    return deepest;
}

// What is wrong with any link: its ends are its nodes, its length is its line's.
void checkLinks(const TaxiGraph& g) {
    int apart = 0, wrongLength = 0, listed = 0;
    for (int i = 0; i < g.linkCount(); ++i) {
        const TaxiLink& l = g.link(i);
        REQUIRE(l.count >= 2);
        apart += distM(g.points(l)[0], g.node(l.a).at) > 1e-9;
        apart += distM(g.points(l)[l.count - 1], g.node(l.b).at) > 1e-9;
        double lenM = 0;
        for (int k = 1; k < l.count; ++k) lenM += distM(g.points(l)[k - 1], g.points(l)[k]);
        wrongLength += std::fabs(lenM - l.lenM) > 1e-6;
    }
    for (int n = 0; n < g.nodeCount(); ++n)
        for (int i = 0; i < g.node(n).endCount; ++i, ++listed) {
            const int end = g.linkEnd(g.node(n).firstEnd + i);
            const TaxiLink& l = g.link(end / 2);
            CHECK((end % 2 == 1 ? l.b : l.a) == n);
            CHECK(g.node(l.a).network == g.node(l.b).network);
        }
    CHECK(apart == 0);
    CHECK(wrongLength == 0);
    CHECK(listed == 2 * g.linkCount());
}

// The cost of going from one link end on, worked out from the public geometry; < 0: not allowed.
double turnCostM(const TaxiGraph& g, int step, int next) {
    const Pt2 back = g.leaving(step ^ 1), on = g.leaving(next);
    const double turnRad = std::acos(std::clamp(-(back.eM * on.eM + back.nM * on.nM), -1.0, 1.0));
    if (turnRad > degToRad(135)) return -1;
    double cost = turnRad > degToRad(30) ? 40 * turnRad / degToRad(90) : 0;
    return cost + (g.link(next / 2).crosses != 0 ? 200 : 0);
}

// The cost of a route added up again, checking that its steps are joined.
double addedUp(const TaxiGraph& g, const TaxiRoute& r, double& lengthM) {
    double cost = 0;
    lengthM = 0;
    CHECK(r.steps[0] / 2 == r.from.link);
    CHECK(r.steps[static_cast<std::size_t>(r.count - 1)] / 2 == r.to.link);
    for (int i = 0; i < r.count; ++i) {
        const int step = r.steps[static_cast<std::size_t>(i)];
        const TaxiLink& l = g.link(step / 2);
        const bool back = step % 2 == 1;
        const double startM = i == 0 ? r.from.alongM : back ? l.lenM : 0;
        const double endM = i == r.count - 1 ? r.to.alongM : back ? 0 : l.lenM;
        CHECK((back ? startM - endM : endM - startM) >= -1e-9);
        lengthM += std::fabs(endM - startM);
        if (i == 0) continue;
        const int before = r.steps[static_cast<std::size_t>(i - 1)];
        const TaxiLink& p = g.link(before / 2);
        CHECK((before % 2 == 1 ? p.a : p.b) == (back ? l.b : l.a));
        const double turn = turnCostM(g, before, step);
        CHECK(turn >= 0);
        cost += turn;
    }
    return cost + lengthM;
}

// The same costs by going over all steps until nothing changes: a slow second opinion.
std::vector<double> relaxedEntries(const TaxiGraph& g, const TaxiPlace& from) {
    const int states = 2 * g.linkCount();
    std::vector<double> entry(static_cast<std::size_t>(states), 1e18);
    const auto offer = [&](int state, double atEnd) {
        const TaxiLink& l = g.link(state / 2);
        const TaxiNode& n = g.node(state % 2 == 0 ? l.b : l.a);
        bool changed = false;
        for (int i = 0; i < n.endCount; ++i) {
            const int next = g.linkEnd(n.firstEnd + i);
            const double turn = turnCostM(g, state, next);
            double& e = entry[static_cast<std::size_t>(next)];
            if (turn < 0 || atEnd + turn >= e - 1e-9) continue;
            e = atEnd + turn;
            changed = true;
        }
        return changed;
    };
    offer(2 * from.link, g.link(from.link).lenM - from.alongM);
    offer(2 * from.link + 1, from.alongM);
    for (bool changed = true; changed;) {
        changed = false;
        for (int s = 0; s < states; ++s)
            if (entry[static_cast<std::size_t>(s)] < 1e18)
                changed =
                    offer(s, entry[static_cast<std::size_t>(s)] + g.link(s / 2).lenM) || changed;
    }
    return entry;
}

template <class F> double bestMs(const F& run) {
    double best = 1e9;
    for (int i = 0; i < 5; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        run();
        const std::chrono::duration<double, std::milli> ms = std::chrono::steady_clock::now() - t0;
        best = std::min(best, ms.count());
    }
    return best;
}

}  // namespace

// ---- building ----------------------------------------------------------------------------------

TEST_CASE("taxi graph: ends within 1 m are one, further apart they are not") {
    for (const double gapM : {0.0, 0.5, 3.0}) {
        CAPTURE(gapM);
        AirportBuilder b = taxiBuilder();
        b.taxiway({{0, 200}, {100, 200}}, 15);
        b.taxiway({{100 + gapM, 200}, {200, 200}}, 15);
        const TaxiField f(b.airport);
        const TaxiGraph& g = *f.graph;
        const bool joined = gapM < 1;
        CHECK(g.linkCount() == (joined ? 1 : 2));
        CHECK(g.nodeCount() == (joined ? 2 : 4));
        CHECK(g.pointCount() == (joined ? 2 : 4));  // the middle point is on a straight line
        CHECK(networkCount(g) == (joined ? 1 : 2));
        const double cost = costOf(f, f.place(10, 200), f.place(190, 200));
        CHECK(cost == doctest::Approx(joined ? 180 : -1).epsilon(0.001));
        checkLinks(g);
    }
}

TEST_CASE("taxi graph: a line's end on another line's middle joins them") {
    AirportBuilder b = taxiBuilder();
    b.taxiway({{0, 200}, {300, 200}}, 15);
    b.taxiway({{100, 200.8}, {100, 300}}, 15);
    b.taxiway({{220, 202}, {220, 300}}, 15);  // 2 m short of it
    const TaxiField f(b.airport);
    CHECK(f.graph->linkCount() == 4);
    CHECK(networkCount(*f.graph) == 2);
    CHECK(costOf(f, f.place(0, 200), f.place(100, 300)) > 0);
    CHECK(costOf(f, f.place(0, 200), f.place(220, 300)) < 0);
}

TEST_CASE("taxi graph: chains become one link, thinned, with their kind") {
    AirportBuilder b = taxiBuilder();
    b.taxiway({{0, 200}, {50, 200.3}, {100, 200}, {150, 210}, {200, 200}}, 8,
              TaxiwayKind::Taxilane);
    b.taxiway({{0, 300}, {100, 300}}, 8, TaxiwayKind::Taxilane);
    b.taxiway({{100, 300}, {200, 300}}, 15);
    b.taxiway({{0, 400}, {100, 400}, {100, 500}, {0, 500}, {0, 400}}, 15);  // a loop
    const TaxiField f(b.airport);
    const TaxiGraph& g = *f.graph;
    REQUIRE(g.linkCount() == 3);
    const TaxiPlace lane = f.place(100, 200), mixed = f.place(150, 300), loop = f.place(50, 500);
    CHECK(g.link(lane.link).lane);
    CHECK(g.link(lane.link).count == 4);  // the 0.3 m bend is gone, the 10 m one stays
    CHECK_FALSE(g.link(mixed.link).lane);
    CHECK(g.link(loop.link).a == g.link(loop.link).b);
    CHECK(g.link(loop.link).lenM == doctest::Approx(400));
    CHECK(g.pointCount() == 4 + 2 + 4);
    checkLinks(g);
    // at() and direction() follow the line toward node b.
    const TaxiPlace top = f.place(150, 210);
    const Pt2 d = g.direction({top.link, top.alongM - 5});
    CHECK(distM(g.at(top), {150, 210}) < 0.01);
    CHECK(std::fabs(d.eM) > 0.9);
    const Pt2 ahead = g.at({top.link, top.alongM - 4});
    const Pt2 here = g.at({top.link, top.alongM - 5});
    CHECK(ahead.eM - here.eM == doctest::Approx(d.eM));
    CHECK(ahead.nM - here.nM == doctest::Approx(d.nM));
}

TEST_CASE("taxi graph: a dead end of under 2 m is left out") {
    AirportBuilder b = taxiBuilder();
    b.taxiway({{0, 200}, {100, 200}}, 15);
    b.taxiway({{100, 200}, {200, 200}}, 15);
    b.taxiway({{100, 200}, {100, 201.5}}, 15);
    const TaxiField f(b.airport);
    CHECK(f.graph->linkCount() == 2);
    CHECK(f.graph->nodeCount() == 3);
}

TEST_CASE("taxi graph: an apron 44 m from the nearest taxiway point is reached") {
    const TaxiField f(smallTaxiField());
    TaxiPlace p;
    double offM = 0;
    REQUIRE(f.graph->nearest({750, 294}, kSpotReachM, p, offM));
    CHECK(offM == doctest::Approx(44).epsilon(0.01));
    CHECK(distM(f.graph->at(p), {750, 250}) < 0.1);
    CHECK(f.graph->link(p.link).lane);
    CHECK_FALSE(f.graph->nearest({750, 294}, 43, p, offM));
    // Without that link, the parallel is the nearest.
    const int spur = f.place(750, 200).link;
    REQUIRE(f.graph->nearest({750, 294}, 1e9, p, offM, spur));
    CHECK(offM == doctest::Approx(144).epsilon(0.01));

    int found[8];
    CHECK(f.graph->near({750, 200}, 1, found, 8) == 1);
    CHECK(found[0] == spur);
    CHECK(f.graph->near({750, 150}, 1, found, 8) == 3);
    CHECK(f.graph->near({750, 150}, 1, found, 2) == 2);
    CHECK(f.graph->near({750, 600}, 10, found, 8) == 0);
    CHECK(f.graph->near({-3000, 4000}, 10, found, 8) == 0);
    REQUIRE(f.graph->nearest({-3000, 150}, 1e9, p, offM));
    CHECK(offM == doctest::Approx(3000).epsilon(0.001));
}

// ---- runways -----------------------------------------------------------------------------------

TEST_CASE("taxi graph: an entry 550 m along, for both ends") {
    const TaxiField f(smallTaxiField());
    const TaxiGraph& g = *f.graph;
    CHECK(g.gateCount() == 6);
    for (int end = 0; end < 2; ++end) {
        const std::vector<RunwayGate> gates = gatesOf(g, end);
        REQUIRE(gates.size() == 3);  // sorted by alongM
        const double alongM[3] = {10, end == 0 ? 550.0 : 950.0, 1490};
        for (int i = 0; i < 3; ++i) {
            const RunwayGate& gate = gates[static_cast<std::size_t>(i)];
            CHECK(gate.alongM == doctest::Approx(alongM[i]).epsilon(0.001));
            CHECK(gate.turnRad == doctest::Approx(kPi / 2).epsilon(0.001));
            // The last point outside the strip, at the end of its link.
            CHECK(g.at(gate.place).nM == doctest::Approx(kTaxiStripM).epsilon(0.001));
            const TaxiLink& l = g.link(gate.place.link);
            CHECK(gate.place.alongM == (gate.toward > 0 ? l.lenM : 0));
        }
    }
    CHECK(g.gate(0).runway == 0);
    CHECK(g.gate(5).runway == 1);
}

TEST_CASE("taxi graph: an angled exit can be used one way and not the other") {
    const double tan30 = std::tan(degToRad(30)), tan10 = std::tan(degToRad(10));
    struct Case {
        double angleTan, along09M, along27M, turn09Deg;
    };
    // The flat one meets the centerline as if it came at 25 degrees from the strip's edge.
    const double flatM = 800 + kTaxiStripM / tan10 - kTaxiStripM / std::tan(degToRad(25));
    for (const Case c :
         {Case{tan30, 800, 700, 150}, Case{tan10, flatM, kTaxiRunwayM - flatM, 170}}) {
        AirportBuilder b = taxiBuilder();
        b.taxiway({{800, 0}, {800 + 150 / c.angleTan, 150}}, 15);
        const TaxiField f(b.airport);
        const std::vector<RunwayGate> g09 = gatesOf(*f.graph, 0), g27 = gatesOf(*f.graph, 1);
        REQUIRE(g09.size() == 1);
        REQUIRE(g27.size() == 1);
        CHECK(g09[0].alongM == doctest::Approx(c.along09M).epsilon(0.001));
        CHECK(g27[0].alongM == doctest::Approx(c.along27M).epsilon(0.001));
        CHECK(radToDeg(g09[0].turnRad) == doctest::Approx(c.turn09Deg).epsilon(0.001));
        CHECK(radToDeg(g27[0].turnRad) == doctest::Approx(180 - c.turn09Deg).epsilon(0.001));
    }
}

TEST_CASE("taxi graph: what makes a gate") {
    struct Case {
        const char* what;
        std::vector<Pt2> line;
        int gates;
        double along09M;
    };
    for (const Case& c : {
             Case{"stops 12 m from the centerline", {{600, 150}, {600, 12}}, 2, 600},
             Case{"stops short of the pavement", {{600, 150}, {600, 30}}, 2, 600},
             Case{"stops short of the strip", {{600, 150}, {600, 45}}, 0, 0},
             Case{"beyond the start, within 80 m", {{-50, 150}, {-50, 0}}, 2, 10},
             // Inside the strip only past its edge's 150 m: along it, then in.
             Case{"170 m to the pavement", {{600, 150}, {600, 36}, {770, 36}, {770, 0}}, 0, 0},
             Case{"130 m to the pavement", {{600, 150}, {600, 36}, {720, 36}, {720, 0}}, 2, 600},
             // A kink just before the strip does not turn the line: it still comes in square.
             Case{"a short kink", {{600, 150}, {600, 40}, {601.5, 37.86}, {601.5, 12}}, 2, 605},
         }) {
        CAPTURE(c.what);
        AirportBuilder b = taxiBuilder();
        b.taxiway(c.line, 15);
        const TaxiField f(b.airport);
        CHECK(f.graph->gateCount() == c.gates);
        if (c.gates == 0 || f.graph->gateCount() != c.gates) continue;
        CHECK(f.graph->gate(0).alongM == doctest::Approx(c.along09M).epsilon(0.01));
        CHECK(radToDeg(f.graph->gate(0).turnRad) == doctest::Approx(90).epsilon(0.11));
    }
}

TEST_CASE("taxi graph: a runway crossing") {
    AirportBuilder b = taxiBuilder();
    b.runway("09R", "27L", {0, -400}, {kTaxiRunwayM, -400}, 30, 30);
    b.taxiway({{700, 150}, {700, -550}}, 15);
    const TaxiField f(b.airport);
    const TaxiGraph& g = *f.graph;
    CHECK(g.linkCount() == 5);
    CHECK(crossingCount(g) == 2);
    CHECK(g.gateCount() == 8);
    const TaxiPlace north = f.place(700, 120), middle = f.place(700, -200);
    const auto search = std::make_unique<TaxiSearch>();
    search->from(g, north, 0, 5);
    TaxiRoute route;
    REQUIRE(search->route(middle, 0, route));
    CHECK(search->cost(middle) == doctest::Approx(320 + 200));
    CHECK(route.lengthM == doctest::Approx(320));
    REQUIRE(route.count == 3);
    const TaxiLink& across = g.link(route.steps[1] / 2);
    CHECK(across.crosses == 0b0011);  // 09 and 27, not the other runway
    CHECK(across.lenM == doctest::Approx(2 * kTaxiStripM).epsilon(0.001));
    REQUIRE(search->route(f.place(700, -520), 0, route));
    CHECK(search->cost(f.place(700, -520)) == doctest::Approx(640 + 400));
    CHECK(g.link(route.steps[3] / 2).crosses == 0b1100);
    CHECK(networkCount(g) == 1);
    // Nothing on a strip can be stood on.
    TaxiPlace p;
    double offM = 0;
    REQUIRE(g.nearest({700, 0}, 1e9, p, offM));
    CHECK(offM == doctest::Approx(kTaxiStripM).epsilon(0.001));
    CHECK(g.onStrip({700, 0}));
    CHECK(g.onStrip({-59, -37}));
    CHECK_FALSE(g.onStrip({-61, 0}));
    CHECK_FALSE(g.onStrip({700, 39}));
    checkLinks(g);
}

TEST_CASE("taxi graph: a crossing may lead up to 120 m along the runway, no further") {
    for (const double alongPerAcross : {1.2, 2.0}) {
        CAPTURE(alongPerAcross);
        AirportBuilder b = taxiBuilder();
        b.taxiway({{600, 100}, {600 + 200 * alongPerAcross, -100}}, 15);
        const TaxiField f(b.airport);
        const bool crossing = alongPerAcross < 1.5;  // 91 m, not 151 m
        CHECK(crossingCount(*f.graph) == (crossing ? 1 : 0));
        CHECK(networkCount(*f.graph) == (crossing ? 1 : 2));
    }
    // Behind the runway's end is its strip too: a way there is a crossing, and no gate.
    AirportBuilder b = taxiBuilder();
    b.taxiway({{-30, 150}, {-30, -150}}, 15);
    const TaxiField f(b.airport);
    REQUIRE(crossingCount(*f.graph) == 1);
    CHECK(f.graph->gateCount() == 0);
    for (int i = 0; i < f.graph->linkCount(); ++i)
        CHECK((f.graph->link(i).crosses == 0 || f.graph->link(i).crosses == 0b11));
}

TEST_CASE("taxi graph: a runway that starts on another's strip has its gate too") {
    AirportBuilder b = taxiBuilder();
    b.runway("36", "18", {-20, -600}, {-20, 600}, 30, 30);  // across 09's start
    b.taxiway({{-200, 12}, {30, 12}}, 15);                  // over 36 to the start of 09
    const TaxiField f(b.airport);
    for (int end = 0; end < 4; ++end) {
        CAPTURE(end);
        CHECK(gatesOf(*f.graph, end).size() == 1);
    }
    REQUIRE(f.graph->gateCount() == 4);
    CHECK(f.graph->gate(0).alongM == doctest::Approx(10));
    CHECK(f.graph->gate(0).turnRad == doctest::Approx(0));
}

TEST_CASE("taxi graph: no way leads along a runway") {
    AirportBuilder b = taxiBuilder();
    b.taxiway({{200, 150}, {200, 0}}, 15);
    b.taxiway({{1000, -150}, {1000, 0}}, 15);
    b.taxiway({{1300, 150}, {1300, 0}}, 15);
    b.taxiway({{200, 0}, {1000, 0}}, 15);  // the only ways between them: the runway itself
    b.taxiway({{1000, 0}, {1300, 0}}, 15);
    const TaxiField f(b.airport);
    CHECK(f.graph->linkCount() == 3);
    CHECK(crossingCount(*f.graph) == 0);
    CHECK(networkCount(*f.graph) == 3);
    CHECK(f.graph->gateCount() == 6);
    CHECK(costOf(f, f.place(200, 100), f.place(1300, 100)) < 0);
    CHECK(costOf(f, f.place(200, 100), f.place(1000, -100)) < 0);
}

// ---- searching ---------------------------------------------------------------------------------

TEST_CASE("taxi graph: sharp turns cost, and a hairpin is refused") {
    AirportBuilder b = taxiBuilder();
    b.taxiway({{0, 200}, {300, 200}}, 15);
    b.taxiway({{300, 200}, {600, 200}}, 15);
    b.taxiway({{300, 200}, {300, 400}}, 15);                                       // 90 deg
    b.taxiway({{300, 200}, {400, 300}}, 15);                                       // 45
    b.taxiway({{300, 200}, {300 + 100, 200 - 100 * std::tan(degToRad(20))}}, 15);  // 20
    b.taxiway({{300, 200}, {300 - 188, 200 + 68}}, 15);                            // 160
    const TaxiField f(b.airport);
    const TaxiPlace west = f.place(100, 200), east = f.place(500, 200);
    CHECK(costOf(f, west, east) == doctest::Approx(400));
    CHECK(costOf(f, west, f.place(300, 300)) == doctest::Approx(300 + 40));
    CHECK(costOf(f, west, f.place(350, 250)) == doctest::Approx(200 + 50 * std::sqrt(2.0) + 20));
    const Pt2 slight{350, 200 - 50 * std::tan(degToRad(20))};
    CHECK(costOf(f, west, f.place(slight.eM, slight.nM)) ==
          doctest::Approx(200 + distM({300, 200}, slight)));
    const TaxiPlace sharp = f.place(206, 234);
    CHECK(costOf(f, west, sharp) < 0);  // and no turning round at the dead ends
    CHECK(costOf(f, east, sharp) == doctest::Approx(200 + distM({300, 200}, {206, 234})));
    TaxiRoute route;
    const auto search = std::make_unique<TaxiSearch>();
    search->from(*f.graph, west, 0, 5);
    CHECK_FALSE(search->route(sharp, 0, route));
}

TEST_CASE("taxi graph: closed parts and links without room are gone round") {
    AirportBuilder b = taxiBuilder();
    b.taxiway({{0, 200}, {100, 200}}, 15);
    b.taxiway({{100, 200}, {400, 200}}, 15);
    b.taxiway({{100, 200}, {100, 350}, {400, 350}, {400, 200}}, 15);
    b.taxiway({{400, 200}, {500, 200}}, 15);
    const TaxiField f(b.airport);
    const TaxiPlace west = f.place(50, 200), east = f.place(450, 200);
    const TaxiPlace middle = f.place(250, 200), top = f.place(250, 350);
    const double roundM = 50 + 600 + 50 + 2 * 40;
    CHECK(costOf(f, west, east) == doctest::Approx(400));

    TaxiClosed closed;
    closed.parts[0] = {middle.link, 140, 160};
    closed.count = 1;
    CHECK(costOf(f, west, east, 0, 0, &closed) == doctest::Approx(roundM));
    // Up to the closed part from either side, not into it.
    CHECK(costOf(f, west, {middle.link, 100}, 0, 0, &closed) == doctest::Approx(150));
    CHECK(costOf(f, west, {middle.link, 200}, 0, 0, &closed) > 300);
    closed.parts[1] = {top.link, 0, 20};
    closed.count = 2;
    CHECK(costOf(f, west, east, 0, 0, &closed) < 0);
    // Behind the start it is of no matter; between a node and the place it is.
    closed.parts[0] = {west.link, 0, 10};
    closed.count = 1;
    CHECK(costOf(f, west, east, 0, 0, &closed) == doctest::Approx(400));
    closed.parts[0] = {east.link, 10, 20};
    CHECK(costOf(f, west, east, 0, 0, &closed) < 0);
    // Ahead on the first link: nothing is left that way.
    closed.parts[0] = {west.link, 60, 70};
    CHECK(costOf(f, west, east, 0, 0, &closed) < 0);

    f.graph->setRoom(middle.link, 5);
    CHECK(costOf(f, west, east, 0, 0, nullptr, 1.5) == doctest::Approx(400));
    CHECK(costOf(f, west, east, 0, 0, nullptr, 5.5) == doctest::Approx(roundM));
    CHECK(costOf(f, west, {middle.link, 10}, 0, 0, nullptr, 5.5) < 0);
}

TEST_CASE("taxi graph: from and to on the same link") {
    AirportBuilder b = taxiBuilder();
    b.taxiway({{0, 200}, {500, 200}}, 15);
    b.taxiway({{0, 400}, {100, 400}, {100, 500}, {0, 500}, {0, 400}}, 15);  // a loop
    const TaxiField f(b.airport);
    const TaxiPlace here = f.place(100, 200), ahead = f.place(300, 200), back = f.place(50, 200);
    // Which way node b lies.
    const int east = f.graph->direction(here).eM > 0 ? 1 : -1;
    CHECK(costOf(f, here, ahead) == doctest::Approx(200));
    CHECK(costOf(f, here, back) == doctest::Approx(50));
    CHECK(costOf(f, here, ahead, east) == doctest::Approx(200));
    CHECK(costOf(f, here, back, east) < 0);
    CHECK(costOf(f, here, ahead, -east) < 0);
    CHECK(costOf(f, here, ahead, 0, -east) < 0);
    CHECK(costOf(f, here, here, east) == doctest::Approx(0));

    // On the loop one way round is straight back, the other goes on round, past its node.
    const TaxiPlace p = f.place(100, 400);
    const TaxiPlace q = {p.link, p.alongM < 200 ? p.alongM - 50 : p.alongM + 50};
    const int on = q.alongM < p.alongM ? 1 : -1;
    CHECK(costOf(f, p, q) == doctest::Approx(50));
    CHECK(costOf(f, p, q, on) == doctest::Approx(350 + 40));
    const auto search = std::make_unique<TaxiSearch>();
    search->from(*f.graph, p, on, 5);
    TaxiRoute route;
    REQUIRE(search->route(q, 0, route));
    CHECK(route.count == 2);
    CHECK(route.lengthM == doctest::Approx(350));
}

TEST_CASE("taxi graph: a route longer than its steps is none") {
    AirportBuilder b = taxiBuilder();
    for (int i = 0; i < 300; ++i) {
        const double e = 10.0 * i;
        b.taxiway({{e, 200}, {e + 10, 200}}, 15);
        b.taxiway({{e + 10, 200}, {e + 10, 205}}, 15);  // makes every joint a junction
    }
    const TaxiField f(b.airport);
    const auto search = std::make_unique<TaxiSearch>();
    search->from(*f.graph, f.place(5, 200), 0, 5);
    TaxiRoute route;
    REQUIRE(search->route(f.place(2555, 200), 0, route));
    CHECK(route.count == TaxiRoute::kMaxSteps);
    CHECK(search->cost(f.place(2565, 200)) < 0);
    CHECK_FALSE(search->route(f.place(2565, 200), 0, route));
}

// ---- size --------------------------------------------------------------------------------------

TEST_CASE("taxi graph: an empty airport, and clear") {
    const TaxiField f(taxiBuilder().airport);
    CHECK(f.graph->empty());
    CHECK(f.graph->gateCount() == 0);
    TaxiPlace p;
    double offM = 0;
    int out[4];
    CHECK_FALSE(f.graph->nearest({0, 0}, 1e9, p, offM));
    CHECK(f.graph->near({0, 0}, 1e9, out, 4) == 0);
    CHECK(costOf(f, {}, {}) < 0);

    const TaxiField g(smallTaxiField());
    CHECK_FALSE(g.graph->empty());
    g.graph->clear();
    CHECK(g.graph->empty());
    CHECK(g.graph->pointCount() + g.graph->nodeCount() + g.graph->gateCount() == 0);
    CHECK_FALSE(g.graph->nearest({750, 200}, 1e9, p, offM));
    CHECK_FALSE(g.graph->onStrip({700, 0}));
}

TEST_CASE("taxi graph: what does not fit is left out") {
    AirportBuilder links = taxiBuilder();
    for (int i = 0; i < 1300; ++i) {
        const double e = 60.0 * (i % 40), n = 200.0 + 20.0 * (i / 40);
        links.taxiway({{e, n}, {e + 50, n}}, 15);
    }
    const TaxiField f(links.airport);
    CHECK(f.graph->linkCount() == kMaxTaxiLinks);
    checkLinks(*f.graph);

    AirportBuilder gates = taxiBuilder();
    for (int i = 0; i < 250; ++i)  // two gates each
        gates.taxiway({{5.0 * i, -100}, {5.0 * i, -10}}, 15);
    CHECK(TaxiField(gates.airport).graph->gateCount() == kMaxTaxiGates);

    AirportBuilder points = taxiBuilder();
    for (int i = 0; i < 500; ++i) {  // zigzags that thinning cannot shorten: 10,000 points
        std::vector<Pt2> line;
        for (int k = 0; k < 20; ++k)
            line.push_back({10.0 * k, 200.0 + 20.0 * i + (k % 2 == 0 ? 0.0 : 5.0)});
        points.taxiway(line, 15);
    }
    const TaxiField g(points.airport);
    CHECK(g.graph->linkCount() > 100);
    CHECK(g.graph->pointCount() <= kMaxTaxiPoints);
    CHECK(g.graph->pointCount() > kMaxTaxiPoints - 20);
    checkLinks(*g.graph);
}

TEST_CASE("taxi graph: a KPDX-sized airport holds together") {
    // Its stubs end on the runways; two more ways across join its three parts.
    Airport airport = fsim::testing::kpdxSizedAirport();
    const world::LocalFrame frame(airport.latDeg, airport.lonDeg);
    for (const auto& [eM, toM] : {std::pair{-450.0, 780.0}, std::pair{450.0, -680.0}}) {
        const auto northM = [eM = eM](double nM) {
            return nM + 12.0 * std::sin(kTwoPi * eM / 700.0);  // on the parallel's S-bends
        };
        Taxiway t;
        t.points = {frame.toLatLon({eM, northM(50)}), frame.toLatLon({eM, northM(toM)})};
        airport.taxiways.push_back(t);
    }
    const TaxiField f(airport);
    const TaxiGraph& g = *f.graph;
    REQUIRE(g.linkCount() > 300);
    CHECK(g.linkCount() < kMaxTaxiLinks);
    CHECK(g.pointCount() < kMaxTaxiPoints);
    CHECK(crossingCount(g) >= 8);
    CHECK(g.gateCount() >= 40);
    checkLinks(g);
    double deepestM = 0;
    for (int i = 0; i < g.linkCount(); ++i)
        for (int k = 0; g.link(i).crosses == 0 && k < g.link(i).count; ++k)
            deepestM = std::max(deepestM, depthOnStripM(f, g.points(g.link(i))[k]));
    CHECK(deepestM < 0.1);
    for (int r = 0; r < f.runways.count(); ++r) CHECK_FALSE(gatesOf(g, r).empty());

    TrafficRng rng(6);
    const auto anywhere = [&] {
        for (;;) {
            const int l = rng.index(g.linkCount());
            if (g.link(l).crosses == 0) return TaxiPlace{l, rng.uniform() * g.link(l).lenM};
        }
    };
    const auto search = std::make_unique<TaxiSearch>();
    int reached = 0, crossed = 0;
    for (int i = 0; i < 50; ++i) {
        CAPTURE(i);
        const TaxiPlace from = anywhere(), to = anywhere();
        search->from(g, from, 0, 5);
        const double cost = search->cost(to);
        TaxiRoute route;
        REQUIRE(search->route(to, 0, route) == (cost >= 0));
        if (i < 5) {  // no cheaper way than the one found, for any step of the network
            const std::vector<double> entry = relaxedEntries(g, from);
            for (int s = 0; s < 2 * g.linkCount(); ++s) {
                if (s / 2 == from.link) continue;
                const double expected = entry[static_cast<std::size_t>(s)];
                const double found =
                    search->cost({s / 2, s % 2 == 0 ? 0 : g.link(s / 2).lenM}, s % 2 == 0 ? 1 : -1);
                CHECK(found == doctest::Approx(expected < 1e18 ? expected : -1));
            }
        }
        if (cost < 0) continue;
        ++reached;
        double lengthM = 0;
        CHECK(addedUp(g, route, lengthM) == doctest::Approx(cost));
        CHECK(route.lengthM == doctest::Approx(lengthM));
        for (int k = 1; k < route.count; ++k)
            crossed += g.link(route.steps[static_cast<std::size_t>(k)] / 2).crosses != 0;
    }
    CHECK(reached > 40);
    CHECK(crossed > 0);
}

TEST_CASE("taxi graph: nothing is allocated, and it is quick") {
    const Airport airport = fsim::testing::kpdxSizedAirport();
    FieldRunways runways;
    runways.build(airport);
    const auto graph = std::make_unique<TaxiGraph>();
    const auto search = std::make_unique<TaxiSearch>();
    TaxiRoute route;
    TaxiClosed closed;
    closed.parts[0] = {3, 0, 5};
    closed.count = 1;

    const std::size_t before = fsim::test::allocationCount();
    graph->build(airport, runways);
    search->from(*graph, {0, 0}, 0, 5, &closed);
    int reached = 0;
    for (int l = 0; l < graph->linkCount(); ++l) reached += search->route({l, 0}, 0, route);
    TaxiPlace p;
    double offM = 0;
    int out[16];
    graph->nearest({100, 100}, 500, p, offM);
    graph->near({100, 100}, 500, out, 16);
    CHECK(fsim::test::allocationCount() == before);
    CHECK(reached > 100);

    // Under 5 ms and 0.3 ms in RelWithDebInfo on a desktop; wide bounds for a busy CI machine.
    const double buildMs = bestMs([&] { graph->build(airport, runways); });
    const double searchMs = bestMs([&] { search->from(*graph, {0, 0}, 0, 5); });
    MESSAGE("build " << buildMs << " ms, search " << searchMs << " ms");
    CHECK(buildMs < 40);
    CHECK(searchMs < 10);
}

// ---- a real pack, local only -------------------------------------------------------------------

TEST_CASE("taxi graph: the real pack" * doctest::skip()) {
    const char* dir = std::getenv("FSIM_PACK");
    REQUIRE(dir);
    CsvNavDatabase nav;
    std::string error;
    REQUIRE_MESSAGE(nav.load(std::string(dir) + "/nav", error), error);
    const auto graph = std::make_unique<TaxiGraph>();
    const auto search = std::make_unique<TaxiSearch>();
    for (const char* ident : {"KPDX", "KOTH", "KEUG", "KHIO", "KSEA", "KSFO"}) {
        const Airport* airport = nav.findAirport(ident);
        REQUIRE(airport);
        FieldRunways runways;
        runways.build(*airport);
        const double buildMs = bestMs([&] { graph->build(*airport, runways); });
        const TaxiGraph& g = *graph;
        std::vector<int> sizes(static_cast<std::size_t>(networkCount(g)), 0);
        for (int i = 0; i < g.linkCount(); ++i)
            ++sizes[static_cast<std::size_t>(g.node(g.link(i).a).network)];
        std::sort(sizes.rbegin(), sizes.rend());
        std::size_t raw = 0;
        for (const Taxiway& t : airport->taxiways) raw += t.points.size();
        double searchMs = 0;
        if (!g.empty()) searchMs = bestMs([&] { search->from(g, {0, 0}, 0, 18); });
        char line[240];
        std::snprintf(line, sizeof line,
                      "%s: %zu raw points -> %d points, %d nodes, %d links (%d across), %d gates, "
                      "build %.2f ms, search %.3f ms, %zu networks (links:",
                      ident, raw, g.pointCount(), g.nodeCount(), g.linkCount(), crossingCount(g),
                      g.gateCount(), buildMs, searchMs, sizes.size());
        std::string text = line;
        // nearest() over a 3 km square around the field, microseconds each.
        const double nearestUs = bestMs([&] {
            TaxiPlace p;
            double offM = 0;
            for (int i = 0; i < 1000; ++i)
                g.nearest({100.0 * (i % 31 - 15), 90.0 * (i / 31 - 16)}, 200, p, offM);
        });
        for (std::size_t i = 0; i < std::min<std::size_t>(sizes.size(), 8); ++i)
            text += " " + std::to_string(sizes[i]);
        std::snprintf(line, sizeof line, "), nearest %.2f us", nearestUs);
        text += line;
        for (int r = 0; r < runways.count(); ++r) {
            const std::vector<RunwayGate> gates = gatesOf(g, r);
            int square = 0;
            for (const RunwayGate& gate : gates)
                square += radToDeg(gate.turnRad) >= 80 && radToDeg(gate.turnRad) <= 100;
            const std::string& name = airport->runways[static_cast<std::size_t>(r)].ident;
            std::snprintf(line, sizeof line,
                          "\n  %s: %zu gates, %d square, first %.0f (pavement from %.0f);",
                          name.c_str(), gates.size(), square,
                          gates.empty() ? -1.0 : gates.front().alongM, runways[r].startM);
            text += line;
            for (const RunwayGate& gate : gates) {
                std::snprintf(line, sizeof line, " %.0f/%.0f", gate.alongM, radToDeg(gate.turnRad));
                text += line;
            }
        }
        MESSAGE(text);
    }
}

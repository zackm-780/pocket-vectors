// A9: the tower that talks to the player: the ten rules of TRAFFIC.md section 12, the contact, the
// button's calls, the takeoff clearance the runway book keeps, and what it costs. The words are
// another file's: everything here looks at kinds and facts.

#include <doctest/doctest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <optional>
#include <string>
#include <vector>

#include "SimFixture.h"
#include "app/Scenario.h"
#include "app/Simulation.h"
#include "core/FlatTerrain.h"
#include "traffic/Legs.h"
#include "traffic/RadioQueue.h"
#include "traffic/TowerWords.h"
#include "traffic/allocCounter.h"
#include "traffic/trafficFixture.h"

using namespace fsim;
using namespace fsim::traffic;
using namespace fsim::traffic::test;

namespace {

using K = RadioCallKind;
using P = PlayerCall;
using Pl = RadioPlace;

// The landing directions of the made-up airport, by index: two parallels 3,500 ft apart, and a
// short runway across the northern one only.
constexpr int k9L = 0, k27R = 1, k9R = 2, k36 = 5;
constexpr double kTan3 = 0.0524077793;

void shift(Airport& a, std::size_t from, double eastM, double northM) {
    const double latDeg = northM / (kEarthRadiusM * kRadPerDeg);
    const double lonDeg = eastM / (kEarthRadiusM * kRadPerDeg * std::cos(degToRad(a.latDeg)));
    for (std::size_t i = from; i < a.runways.size(); ++i) {
        Runway& r = a.runways[i];
        r.thrLatDeg += latDeg, r.startLatDeg += latDeg, r.endLatDeg += latDeg;
        r.thrLonDeg += lonDeg, r.startLonDeg += lonDeg, r.endLonDeg += lonDeg;
    }
}

void addAirport(VectorNavDb& db, const char* ident, const LatLon& where, const char* call,
                const char* hours) {
    db.add(ident, where, AirportType::Large);
    Airport& a = db.airports.back();
    addRunway(a, 90, 10000, true);
    addRunway(a, 90, 10000, true);
    shift(a, 2, 0, -ftToM(3500));
    addRunway(a, 180, 3000, true);
    shift(a, 4, 1000, 0);
    const char* idents[] = {"9L", "27R", "9R", "27L", "18", "36"};
    for (std::size_t i = 0; i < a.runways.size(); ++i) a.runways[i].ident = idents[i];
    a.ops = {call, hours, "", 0, 0, 0, 0, 0, {"9R", "27R"}};
}

VectorNavDb towerDb(const char* hours = "24", bool other = false) {
    VectorNavDb db;
    addAirport(db, "KAAA", at(0, 0), "ALPHA", hours);
    if (other) addAirport(db, "KBBB", at(8, 0), "BRAVO", "24");
    return db;
}

// Flat, but for a ridge that can be raised west of the airport, under the final of runway 9L.
class Ridge : public FlatTerrain {
public:
    double ridgeFt = 0;
    float elevationM(double latDeg, double lonDeg) const override {
        const double eastNm =
            (lonDeg - kLon0Deg) * kRadPerDeg * kEarthRadiusM * std::cos(degToRad(kLat0Deg)) / 1852;
        const double northNm = (latDeg - kLat0Deg) * kRadPerDeg * kEarthRadiusM / 1852;
        const bool there = eastNm < -2.2 && eastNm > -2.8 && std::fabs(northNm) < 0.5;
        return there ? static_cast<float>(ftToM(ridgeFt)) : 0.0f;
    }
};

struct Line {
    double t = 0, talkS = 0;
    RadioCall call;
    RadioFacts facts;
    K kind() const { return call.kind; }
};

// An aircraft that stands where a test wants it, booked as the test says.
struct Ghost {
    std::uint32_t id = 0;
    BookEntry entry;
    TrafficPose pose;
    double etaInS = 0;  // Final: this long to go
    double offInS = 0;  // ... and off the runway in this long
    double offAtS = 0;  // ... or at this time, when set
};

struct Options {
    RadioChatter chatter = RadioChatter::Full;
    const char* profile = "c172p";
    bool traffic = false;  // the flow adds aircraft of its own
    int arrivals = 0;      // waiting on final at the start
    std::uint32_t seed = 1;
    std::optional<world::UtcTime> utc;
};

void noVectors(const Line& l);

struct Tw {
    VectorNavDb db;
    Ridge terrain;
    TrafficSystem system;
    AirportFlow flow;
    Radio radio;
    FieldRunways rw;  // of the first airport
    Player me;
    FlowConditions conditions;
    const Airport* destination = nullptr;
    const TrafficType* type = nullptr;
    double t = 0, brakeToKt = -1;
    int timeScale = 1, flowScale = 4;  // at 4x and faster the flow adds nobody
    bool gpws = false;
    std::vector<Line> said;
    std::vector<Ghost> ghosts;

    explicit Tw(VectorNavDb airports = towerDb()) : db(std::move(airports)) {
        rw.build(db.airports[0]);
        conditions.surface = {100, 8};  // runway 9L is in use
    }
    void start(const Options& o = {}) {
        type = &shippedTypes()[static_cast<std::size_t>(typeIndex(o.profile))];
        conditions.startUtc = o.utc;
        // The flow fills an airport it starts beside; one it comes to at this time scale stays
        // empty, for the tests that want nobody.
        const bool near = o.arrivals > 0 || o.traffic;
        me = flying(near ? at(0, -8) : at(0, -80), near ? 3000 : 5000, 100, 90);
        flowScale = o.traffic ? 1 : 4;
        const FlowRequest request{"KAAA", "9L", o.arrivals};
        system.configure({TrafficDensity::Normal, {}, {}}, db, terrain, shippedTypes());
        system.reset(me.view, o.seed, t);
        flow.configure(TrafficDensity::Normal, conditions, o.arrivals > 0 ? &request : nullptr, db,
                       terrain);
        flow.reset(system, inputs(), o.seed);
        radio.setChatter(o.chatter);
        radio.setPlayerCallSign("SKYHAWK 52B");
        radio.reset({conditions.surface, o.utc, &db, o.profile, &terrain, type});
        if (!near) me = flying(at(0, -8), 5000, 100, 90);
        for (int i = 0; i < 1200 && (fieldIndex() < 0 || i < 10); ++i) tick();
        REQUIRE(fieldIndex() >= 0);
        said.clear();
    }
    FlowInputs inputs() { return {me.view, t, flowScale, destination, radio.tower().promise()}; }

    // ---- the player -----------------------------------------------------------------------------

    void place(int runway, double alongM, double rightM, double aglFt, double offDeg, double gsKt,
               double vsFpm = 0) {
        const LatLon p = rw.at(runway, alongM, rightM);
        const double track = radToDeg(rw[runway].courseTrueRad) + offDeg;
        me = flying(p, aglFt, gsKt, wrap360(track), vsFpm);
        me.view.onGround = aglFt <= 0;
        brakeToKt = -1;
    }
    // On the 3 degree path.
    void onFinal(int runway, double nm, double gsKt = 90) {
        const double m = nmToM(nm);
        place(runway, -m, 0, mToFt((m + 300) * kTan3), 0, gsKt, -gsKt * 101.3 * kTan3);
    }
    void holdShort(int runway) { place(runway, 40, rw[runway].halfWidthM + 40, 0, -90, 0); }
    void lineUp(int runway) { place(runway, 40, 0, 0, 0, 0); }
    void downwind(int runway, int side, double offNm = 1, double alongM = 500) {
        place(runway, alongM, side * nmToM(offNm), 1000, 180, 90);
    }
    void climb(double fpm = 700) {
        me.view.vsFpm = static_cast<float>(fpm);
        me.view.onGround = false;
    }
    void stop() { brakeToKt = 0; }

    // ---- ghosts ---------------------------------------------------------------------------------

    int fieldIndex() const {
        for (int i = 0; i < kMaxFlowFields; ++i)
            if (flow.field(i).airport == &db.airports[0]) return i;
        return -1;
    }
    void turnRunway(int runway) {
        REQUIRE(fieldIndex() >= 0);
        const_cast<FlowField&>(flow.field(fieldIndex())).runway = runway;
    }
    RunwayBook& book() {
        REQUIRE(fieldIndex() >= 0);
        return const_cast<RunwayBook&>(flow.book(fieldIndex()));
    }
    std::uint32_t ghost(int runway, RunwayRole role, double alongM, double rightM, double aglFt,
                        double offDeg = 0) {
        Ghost g;
        const LatLon p = rw.at(runway, alongM, rightM);
        g.pose.latDeg = p.latDeg;
        g.pose.lonDeg = p.lonDeg;
        g.pose.altMslFt = aglFt;
        g.pose.trackTrueRad = g.pose.headingTrueRad =
            static_cast<float>(wrap2Pi(rw[runway].courseTrueRad + degToRad(offDeg)));
        g.pose.onGround = aglFt <= 0;
        g.pose.gsKt = g.pose.onGround ? 0 : 75;
        g.id = system.addDriven(TrafficState::Arrival, typeIndex("c172p"), g.pose, t);
        REQUIRE(g.id != 0);
        g.entry.id = g.id;
        g.entry.runway = runway;
        g.entry.role = role;
        g.entry.sinceS = t;
        g.etaInS = role == RunwayRole::Final ? -alongM / 40 : 0;
        // One on the runway does not get off it unless the test says so.
        g.offInS = role == RunwayRole::Final ? g.etaInS + 40 : 600;
        g.entry.distNm = role == RunwayRole::Final ? mToNm(-alongM) : 0;
        g.entry.airborne = !g.pose.onGround;
        ghosts.push_back(g);
        return g.id;
    }
    std::uint32_t ghostOnRunway(int runway, double alongM = 1500) {
        return ghost(runway, RunwayRole::OnRunway, alongM, 0, 0);
    }
    std::uint32_t ghostOnFinal(int runway, double nm) {
        return ghost(runway, RunwayRole::Final, -nmToM(nm), 0, mToFt((nmToM(nm) + 300) * kTan3));
    }
    void remove(std::uint32_t id) {
        book().remove(id);
        system.removeDriven(id, t);
        ghosts.erase(std::remove_if(ghosts.begin(), ghosts.end(),
                                    [id](const Ghost& g) { return g.id == id; }),
                     ghosts.end());
    }

    // ---- time -----------------------------------------------------------------------------------

    void fly() {
        PlayerView& v = me.view;
        if (v.onGround) {
            v.vsFpm = 0;
            v.altMslFt = 0;
            if (brakeToKt >= 0) v.gsKt = std::max(static_cast<float>(brakeToKt), v.gsKt - 0.5f);
        }
        me.step();
        if (!v.onGround && v.altMslFt <= 0) {
            v.onGround = true;
            v.altMslFt = 0;
            v.vsFpm = 0;
        }
        v.altAglFt = static_cast<float>(v.altMslFt);
    }
    void world() {
        fly();
        t += kTrafficTickS;
        flow.tick(system, inputs());
        for (const Ghost& g : ghosts) system.drive(g.id, g.pose, false);
        system.tick(me.view, t);
        for (const Ghost& g : ghosts) {
            BookEntry e = g.entry;
            if (e.role == RunwayRole::Final) e.etaS = t + g.etaInS;
            e.clearS = g.offAtS > 0 ? g.offAtS : t + g.offInS;
            REQUIRE(book().observe(e));
        }
    }
    RadioInputs radioInputs() const {
        const bool low = me.view.altAglFt < kRadioQuietAglFt;
        return {me.view, t, timeScale, gpws, low && system.playerOnFinal(me.view)};
    }
    void tick() {
        world();
        const unsigned was = radio.count();
        radio.tick(system, flow, radioInputs());
        if (radio.count() == was) return;
        const RadioExchange& e = radio.log(0);
        said.push_back({e.startS, e.talkS, e.call, e.facts});
        noVectors(said.back());
    }
    void run(double seconds) {
        for (long i = std::lround(seconds / kTrafficTickS); i > 0; --i) tick();
    }
    void press(P call) { radio.call(call); }
    const PlayerCalls& calls() const { return radio.playerCalls(); }

    // ---- what was said --------------------------------------------------------------------------

    int count(K kind) const {
        return static_cast<int>(std::count_if(said.begin(), said.end(),
                                              [kind](const Line& l) { return l.kind() == kind; }));
    }
    std::vector<Line> tower(std::size_t from = 0) const {
        std::vector<Line> out;
        for (std::size_t i = from; i < said.size(); ++i)
            if (towerToPlayer(said[i].kind())) out.push_back(said[i]);
        return out;
    }
    // Runs until the tower or the player says something of this kind.
    Line until(K kind, double maxS = 30) {
        const std::size_t from = said.size();
        for (long i = std::lround(maxS / kTrafficTickS); i > 0; --i) {
            tick();
            for (std::size_t j = from; j < said.size(); ++j)
                if (said[j].kind() == kind) return said[j];
        }
        std::string heard;
        for (std::size_t j = from; j < said.size(); ++j)
            heard += std::string(radioCallKindName(said[j].kind())) + "; ";
        FAIL("never said: " << radioCallKindName(kind) << " at " << t << ", heard: " << heard);
        return {};
    }
    // The press and the answer to it.
    Line ask(P call, double maxS = 30) {
        press(call);
        const std::size_t from = said.size();
        for (long i = std::lround(maxS / kTrafficTickS); i > 0; --i) {
            tick();
            for (std::size_t j = from; j < said.size(); ++j)
                if (towerToPlayer(said[j].kind())) return said[j];
        }
        FAIL("no answer to " << playerCallName(call) << " at " << t);
        return {};
    }
    // Nothing from the tower or the player for this long.
    bool quietFor(double seconds) {
        const std::size_t from = said.size();
        run(seconds);
        for (std::size_t j = from; j < said.size(); ++j)
            if (towerToPlayer(said[j].kind()) || playerSays(said[j].kind())) return false;
        return true;
    }
    bool contact() const { return radio.tower().field() >= 0; }
    bool promised(int runway) const {
        const TakeoffPromise& p = radio.tower().promise();
        return p.airport == &db.airports[0] && p.runway == runway;
    }

    // Cleared to land on the final of runway 9L, 3 NM out.
    void cleared(int runway = k9L, double nm = 3) {
        onFinal(runway, nm);
        run(5);
        REQUIRE(ask(P::Inbound).kind() == K::TowerLand);
    }
    // Holding short of a runway, ready, and the first answer.
    Line ready(int runway = k9L) {
        holdShort(runway);
        run(5);
        return ask(P::Ready);
    }
};

std::string str(const char* s) {
    return s;
}

// Rule 10, of every line of every test: the facts of the tower's are what the card's words are made
// of, and there is no heading, altitude or vector among them. Only the player gives a direction,
// its own position.
void noVectors(const Line& l) {
    const RadioFacts& f = l.facts;
    CHECK(f.kind == l.kind());
    if (f.kind != K::PlayerInbound) {
        CHECK(f.placeCompass8 == 0);
        CHECK(f.place != Pl::MilesOut);
    }
    const bool windy = f.kind == K::TowerLand || f.kind == K::TowerTakeoff ||
                       f.kind == K::TowerInUse || f.kind == K::ClearedToLand;
    if (!windy) {
        CHECK(f.windFromMagDeg == 0);
        CHECK(f.windKt == 0);
    }
    if (f.kind != K::TowerPattern && towerToPlayer(f.kind)) CHECK(f.side == 0);
}

}  // namespace

// ---- the ten rules ------------------------------------------------------------------------------

TEST_CASE("tower rule 1: every sentence is true when it is spoken") {
    Tw w;
    w.start();
    // Southeast of the field by the magnetic compass (variation 15), 8 NM.
    const double brgRad = degToRad(135 + 15);
    w.me = flying(at(8 * std::sin(brgRad), 8 * std::cos(brgRad)), 2500, 100, 330);
    w.run(5);
    const Line inUse = w.ask(P::Inbound);
    const Line report = w.said[w.said.size() - 2];
    CHECK(report.kind() == K::PlayerInbound);
    CHECK(str(report.facts.callSign) == "SKYHAWK 52B");
    CHECK(str(report.facts.station) == "ALPHA");
    CHECK(report.facts.place == Pl::MilesOut);
    CHECK(report.facts.placeMiles == std::lround(nmBetween(w.me.view.latDeg, w.me.view.lonDeg,
                                                           at(0, 0).latDeg, at(0, 0).lonDeg)));
    CHECK(report.facts.placeCompass8 == 3);
    CHECK(inUse.kind() == K::TowerInUse);
    CHECK(str(inUse.facts.runway) == "9L");
    CHECK(inUse.facts.windFromMagDeg == 90);  // 100 true at 8 kt
    CHECK(inUse.facts.windKt == 8);
    CHECK(inUse.t >= report.t + report.talkS + kTowerReplyS - 0.01);

    // Lined up: the miles are those of the moment, and the sequence is the true one.
    w.ghostOnFinal(k9L, 3.2);
    w.onFinal(k9L, 4.4);
    w.run(5);
    const Line number = w.ask(P::Inbound);
    const Line at4 = w.said[w.said.size() - 2];
    CHECK(at4.facts.place == Pl::Final);
    CHECK(at4.facts.placeMiles == 4);
    CHECK(str(at4.facts.runway) == "9L");
    CHECK(number.kind() == K::TowerNumber);
    CHECK(number.facts.number == 2);
    CHECK(str(number.facts.followType) == "SKYHAWK");
    CHECK(number.facts.place == Pl::Final);
    CHECK(number.facts.placeMiles == 3);
    CHECK(str(number.facts.placeRunway).empty());

    // On downwind with somebody on the runway, and without.
    Tw d;
    d.start();
    const std::uint32_t on = d.ghostOnRunway(k9L);
    d.downwind(k9L, -1);
    d.run(5);
    const Line wait = d.ask(P::Inbound);
    CHECK(d.said[d.said.size() - 2].facts.place == Pl::LeftDownwind);
    CHECK(wait.kind() == K::TowerContinue);
    CHECK(wait.facts.place == Pl::OnRunway);
    d.remove(on);
    d.run(5);
    d.downwind(k9L, -1);
    d.run(5);
    const Line again = d.ask(P::SayAgain);
    CHECK(again.kind() == K::TowerContinue);
    CHECK(again.facts.place == Pl::NotSaid);  // the reason has gone, so it is not said

    // Base, overhead, and the other runway's own words.
    Tw b;
    b.start();
    b.place(k9R, -1500, 1300, 800, -90, 80);
    b.run(5);
    b.ask(P::Inbound);
    CHECK(b.said[0].facts.place == Pl::RightBase);
    CHECK(str(b.said[0].facts.runway) == "9R");
    CHECK(str(b.said[1].facts.runway) == "9R");
    b.me = flying(at(0.3, 0.2), 2500, 100, 20);
    b.run(5);
    b.ask(P::Inbound);
    CHECK(b.said[b.said.size() - 2].facts.place == Pl::Overhead);
}

TEST_CASE("tower rule 2: the tower works with the runway the player lines up with") {
    Tw w;
    w.start();
    w.cleared(k9L, 5);
    CHECK(str(w.tower().back().facts.runway) == "9L");
    // A side-step to the other parallel: its own clearance, without a word from the player.
    w.onFinal(k9R, 3.5);
    const Line other = w.until(K::TowerLand);
    CHECK(str(other.facts.runway) == "9R");
    // Back on the first: that one ended with the other, so it is given anew, once.
    w.onFinal(k9L, 3);
    CHECK(str(w.until(K::TowerLand).facts.runway) == "9L");
    CHECK(w.quietFor(20));

    // Cleared to take off, then lined up with the other runway.
    Tw g;
    g.start();
    CHECK(g.ready(k9L).kind() == K::TowerTakeoff);
    CHECK(g.promised(k9L));
    g.lineUp(k9R);
    const Line moved = g.until(K::TowerTakeoff);
    CHECK(str(moved.facts.runway) == "9R");
    CHECK(g.promised(k9R));
    // Back on the first: cleared anew, and the runway is kept there again.
    g.lineUp(k9L);
    CHECK(str(g.until(K::TowerTakeoff).facts.runway) == "9L");
    CHECK(g.promised(k9L));
    CHECK_FALSE(g.promised(k9R));
    CHECK(g.quietFor(20));
    // Turning round on the runway to taxi back is not lining up with the other end.
    g.place(k9L, 800, 0, 0, 180, 5);
    CHECK(g.quietFor(15));
    CHECK(g.promised(k9L));
}

TEST_CASE("tower: a takeoff clearance that lapsed is given anew at its runway") {
    for (const bool lapses : {false, true}) {
        CAPTURE(lapses);
        Tw w;
        w.start();
        w.ghostOnRunway(k9R);  // no clearance over there
        CHECK(w.ready(k9L).kind() == K::TowerTakeoff);
        w.holdShort(k9R);
        CHECK(w.quietFor(lapses ? 20 : 6));
        CHECK(w.promised(k9L) == !lapses);
        w.holdShort(k9L);
        if (lapses) CHECK(str(w.until(K::TowerTakeoff, 10).facts.runway) == "9L");
        CHECK(w.quietFor(15));
        CHECK(w.promised(k9L));
    }
    // Stopped away from every runway, nothing is given.
    Tw off;
    off.start();
    CHECK(off.ready(k9L).kind() == K::TowerTakeoff);
    off.place(k9L, 800, 600, 0, -90, 0);
    CHECK(off.quietFor(30));
    CHECK_FALSE(off.radio.tower().promise().airport != nullptr);
}

TEST_CASE("tower rule 3: nothing about what the player is doing or has done") {
    // Rolling: no takeoff clearance, however free the runway has become.
    Tw w;
    w.start();
    const std::uint32_t on = w.ghostOnRunway(k9L);
    CHECK(w.ready(k9L).kind() == K::TowerHold);
    w.lineUp(k9L);
    w.me.view.gsKt = 20;
    w.run(3);
    w.remove(on);
    CHECK(w.quietFor(10));
    CHECK_FALSE(w.radio.tower().promise().airport != nullptr);

    // Down to 200 ft without a clearance: it is not given any more; after touchdown, nothing.
    Tw l;
    l.start();
    const std::uint32_t late = l.ghostOnRunway(k9L);
    l.onFinal(k9L, 3);
    l.run(5);
    CHECK(l.ask(P::Inbound).kind() == K::TowerContinue);
    l.onFinal(k9L, 0.3);  // about 250 ft
    l.remove(late);
    l.run(2);
    CHECK(l.me.view.altAglFt < 260);
    while (l.me.view.altAglFt > 190) l.tick();
    const std::size_t heard = l.said.size();
    l.run(60);
    CHECK(l.me.view.onGround);
    CHECK(l.tower(heard).empty());

    // Climbing away on its own: no clearance after it.
    Tw c;
    c.start();
    const std::uint32_t there = c.ghostOnRunway(k9L);
    c.onFinal(k9L, 2);
    c.run(5);
    CHECK(c.ask(P::Inbound).kind() == K::TowerContinue);
    c.climb();
    c.remove(there);
    CHECK(c.quietFor(60));
}

TEST_CASE("tower rule 4: every instruction can be flown from where the player is") {
    // Too high: 3 NM out at 2,500 ft is far steeper than a light aircraft comes down.
    Tw w;
    w.start();
    w.place(k9L, -nmToM(3), 0, 2500, 0, 90);
    w.run(5);
    CHECK(w.ask(P::Inbound).kind() == K::TowerInUse);
    CHECK(w.quietFor(10));
    // A jet may come down less steeply than a light aircraft: 1,700 ft at 3 NM.
    for (const char* profile : {"c172p", "737"}) {
        CAPTURE(profile);
        Tw j;
        Options o;
        o.profile = profile;
        j.start(o);
        j.place(k9L, -nmToM(3), 0, 1700, 0, 130);
        j.run(5);
        CHECK(j.ask(P::Inbound).kind() == (str(profile) == "737" ? K::TowerInUse : K::TowerLand));
    }
    // Terrain in the straight line to the threshold.
    Tw r;
    r.terrain.ridgeFt = 700;
    r.start();
    r.onFinal(k9L, 3.5);
    r.run(5);
    CHECK(r.ask(P::Inbound).kind() == K::TowerInUse);
    CHECK(r.quietFor(10));
    r.terrain.ridgeFt = 0;
    CHECK(r.until(K::TowerLand).kind() == K::TowerLand);

    // The runway is too short or unpaved for the type.
    Tw s;
    Options o;
    o.profile = "737";
    s.start(o);
    s.place(k36, 40, 40, 0, -90, 0);
    s.run(5);
    const Line no = s.ask(P::Ready);
    CHECK(no.kind() == K::TowerUnable);
    CHECK_FALSE(no.facts.notPaved);
    CHECK(str(no.facts.runway) == "36");
    CHECK(s.quietFor(20));
    // Enough from the start, too little from where the player holds.
    s.place(k9L, ftToM(5000), 80, 0, -90, 0);
    s.run(8);
    CHECK(s.ask(P::SayAgain).kind() == K::TowerUnable);

    VectorNavDb grass = towerDb();
    for (int i : {4, 5}) grass.airports[0].runways[static_cast<std::size_t>(i)].hard = false;
    Tw u(grass);
    u.start(o);
    u.place(k36, 40, 40, 0, -90, 0);
    u.run(5);
    const Line unpaved = u.ask(P::Ready);
    CHECK(unpaved.kind() == K::TowerUnable);
    CHECK(unpaved.facts.notPaved);

    // No pattern is given with terrain under it.
    for (const double ridgeFt : {0.0, 900.0}) {
        CAPTURE(ridgeFt);
        Tw p;
        p.start();
        p.cleared(k9L, 1.5);
        p.climb();
        p.run(5);
        p.terrain.ridgeFt = ridgeFt;
        if (ridgeFt > 0) {
            // Across the upwind leg: a wall around the whole circuit.
            class Wall : public FlatTerrain {
            } wall;
            wall.setElevationM(300);
            p.radio.reset({p.conditions.surface, {}, &p.db, "c172p", &wall, p.type});
            p.run(1);
            p.onFinal(k9L, 1.5);
            p.run(5);
            p.climb();
            p.run(5);
            REQUIRE(p.calls().fits == P::GoingAround);
            CHECK(p.ask(P::GoingAround).kind() == K::TowerRoger);
        } else {
            const Line pattern = p.ask(P::GoingAround);
            CHECK(pattern.kind() == K::TowerPattern);
            CHECK(str(pattern.facts.runway) == "9L");
            CHECK(pattern.facts.side == -1);
        }
    }
}

TEST_CASE("tower rule 5: the reason has been true for 2 s before the call") {
    Tw w;
    w.start();
    w.cleared(k9L, 2);
    while (-w.rw.position(k9L, w.me.view.latDeg, w.me.view.lonDeg).alongM > 40 * 46) w.tick();
    // Somebody is on the runway for a second and a half: nothing.
    const std::uint32_t blink = w.ghostOnRunway(k9L);
    w.run(1.5);
    w.remove(blink);
    w.run(1);
    CHECK(w.count(K::TowerGoAround) == 0);
    const double fromS = w.t;
    w.ghostOnRunway(k9L);
    const Line go = w.until(K::TowerGoAround, 10);
    CHECK(go.t - fromS >= kTowerSureS - 0.01);

    // And the other way round: the clearance comes 2 s after the runway is free, not before.
    Tw c;
    c.start();
    const std::uint32_t on = c.ghostOnRunway(k9L);
    c.onFinal(k9L, 4);
    c.run(5);
    CHECK(c.ask(P::Inbound).kind() == K::TowerContinue);
    c.run(10);
    const double freeS = c.t;
    c.remove(on);
    const Line land = c.until(K::TowerLand, 10);
    CHECK(land.t - freeS >= kTowerSureS - 0.01);
}

TEST_CASE("tower rule 6: nothing is said twice unless the player asks") {
    Tw w;
    w.start();
    w.cleared(k9L, 6);
    // An orbit on final, wobbles and all: the clearance stands and nothing is repeated.
    w.me.turnDegPerS = 3;
    w.me.view.vsFpm = 0;
    CHECK(w.quietFor(120));
    w.me.turnDegPerS = 0;
    w.onFinal(k9L, 4);
    CHECK(w.quietFor(30));
    const Line again = w.ask(P::SayAgain);
    CHECK(again.kind() == K::TowerLand);
    CHECK(w.count(K::TowerLand) == 2);
    CHECK(w.quietFor(20));
    // The flow turns the runway in use round: the clearance stands.
    w.turnRunway(k27R);
    CHECK(w.quietFor(15));
    CHECK(w.flow.field(w.fieldIndex()).runway == k27R);

    Tw g;
    g.start();
    CHECK(g.ready().kind() == K::TowerTakeoff);
    CHECK(g.quietFor(60));
    CHECK(g.ask(P::SayAgain).kind() == K::TowerTakeoff);
    // ... and midway along the runway, where the one in use decides which way it goes.
    Tw m;
    m.start();
    const double midM = 0.5 * (m.rw[k9L].startM + m.rw[k9L].endM);
    m.place(k9L, midM, m.rw[k9L].halfWidthM + 40, 0, -90, 0);
    m.run(4);
    CHECK(str(m.ask(P::Ready).facts.runway) == "9L");
    m.turnRunway(k27R);
    CHECK(m.quietFor(15));
    CHECK(m.flow.field(m.fieldIndex()).runway == k27R);
    CHECK(str(m.ask(P::SayAgain).facts.runway) == "9L");

    // What "number 2" has told is not told again with the clearance.
    Tw n;
    n.start();
    n.ghostOnFinal(k9L, 4);
    n.onFinal(k9L, 5);
    n.run(5);
    const Line number = n.ask(P::Inbound);
    REQUIRE(number.kind() == K::TowerNumber);
    CHECK(str(number.facts.followType) == "SKYHAWK");
    // The one ahead is so far in front now that the player may be cleared behind it.
    n.ghosts[0].etaInS = n.ghosts[0].offInS = 1;
    n.run(1);
    Line land = n.until(K::TowerLand, 60);
    CHECK(land.facts.number == 0);
    CHECK(str(land.facts.followType).empty());
    // Asked, it is said with both.
    land = n.ask(P::SayAgain);
    CHECK(land.facts.number == 2);
    CHECK(str(land.facts.followType) == "SKYHAWK");
}

TEST_CASE("tower rule 7: a clearance is only taken back by go around, for a blocked runway") {
    Tw w;
    w.start();
    w.cleared(k9L, 5);
    const std::size_t heard = w.said.size();
    // Another one is booked ahead on final, then one is lining up: neither takes it back.
    const std::uint32_t ahead = w.ghostOnFinal(k9L, 1);
    w.run(20);
    CHECK(w.tower(heard).empty());
    w.remove(ahead);
    const std::uint32_t lining =
        w.ghost(k9L, RunwayRole::OnRunway, 40, 80, 0, -90);  // not on it yet
    while (-w.rw.position(k9L, w.me.view.latDeg, w.me.view.lonDeg).alongM > 30 * 46) w.tick();
    w.run(5);
    CHECK(w.tower(heard).empty());
    w.remove(lining);
    // Now it is on the pavement.
    w.ghostOnRunway(k9L);
    const Line go = w.until(K::TowerGoAround, 10);
    CHECK(go.facts.place == Pl::OnRunway);
    CHECK(str(go.facts.runway) == "9L");
    CHECK(w.radio.tower().follows() == 0);
    w.climb();
    CHECK(w.quietFor(30));
    CHECK(w.calls().fits != P::GoingAround);  // it was read back
    CHECK(w.tower(heard).size() == 1);

    // The runway that is blocked is not the player's: nothing.
    Tw o;
    o.start();
    o.cleared(k9L, 2);
    o.ghostOnRunway(k9R);
    CHECK(o.quietFor(60));
}

TEST_CASE("tower rule 8: if the player says nothing, the tower says nothing") {
    Tw w;
    Options o;
    o.arrivals = 3;
    o.traffic = true;
    w.start(o);
    const auto never = [&] {
        CHECK(w.radio.tower().field() == -1);
        CHECK(w.radio.tower().promise().airport == nullptr);
        CHECK_FALSE(w.radio.tower().busy());
        CHECK(w.radio.tower().follows() == 0);
    };
    // A circuit: final, landing, takeoff, downwind, and away, then waiting at the runway.
    w.onFinal(k9L, 4);
    w.run(150);
    w.stop();
    w.run(30);
    w.holdShort(k9L);
    w.run(120);
    never();
    w.lineUp(k9L);
    w.me.view.gsKt = 70;
    w.run(5);
    w.climb();
    w.run(60);
    w.downwind(k9L, -1);
    w.run(60);
    w.onFinal(k9L, 2);
    w.run(40);
    w.climb();  // goes around
    w.run(60);
    never();
    CHECK_FALSE(w.said.empty());  // the traffic was heard
    for (const Line& l : w.said) {
        CHECK_FALSE(towerToPlayer(l.kind()));
        CHECK_FALSE(playerSays(l.kind()));
    }
}

TEST_CASE("tower rule 9: one button, and the calls it has for every state of the player") {
    const auto check = [](const PlayerCalls& c, P fits, P up, P right, P down, P left) {
        CHECK(c.fits == fits);
        CHECK(c.no == RadioNo::None);
        CHECK(c.others[0] == up);
        CHECK(c.others[1] == right);
        CHECK(c.others[2] == down);
        CHECK(c.others[3] == left);
        CHECK(str(c.station) == "ALPHA");
    };
    const auto nothing = [](const PlayerCalls& c, RadioNo no) {
        CHECK(c.fits == P::None);
        CHECK(c.no == no);
        for (const P other : c.others) CHECK(other == P::None);
    };
    {
        Tw w(towerDb("24", true));
        w.destination = &w.db.airports[1];
        w.start();
        // On or beside a runway, below 10 kt.
        w.holdShort(k9L);
        w.run(5);
        check(w.calls(), P::Ready, P::None, P::None, P::None, P::None);
        const std::uint32_t on = w.ghostOnRunway(k9L);
        CHECK(w.ask(P::Ready).kind() == K::TowerHold);
        check(w.calls(), P::Ready, P::SayAgain, P::None, P::None, P::None);
        w.remove(on);
        w.until(K::TowerTakeoff);
        check(w.calls(), P::SayAgain, P::None, P::None, P::None, P::None);
        w.lineUp(k9L);
        w.me.view.gsKt = 8;
        w.run(4);
        CHECK(w.calls().no == RadioNo::None);
        w.me.view.gsKt = 20;
        w.run(1);
        nothing(w.calls(), RadioNo::AtTheRunway);
        // In the air otherwise, with the other tower in reach.
        w.me = flying(at(3, -3), 2000, 100, 270);
        w.run(5);
        check(w.calls(), P::Inbound, P::None, P::Option, P::None, P::OtherTower);
        CHECK(str(w.calls().other) == "BRAVO");
        w.ask(P::Inbound);
        check(w.calls(), P::Inbound, P::SayAgain, P::Option, P::Leaving, P::OtherTower);
        // It has its clearance.
        w.onFinal(k9L, 2);
        w.until(K::TowerLand);
        check(w.calls(), P::SayAgain, P::None, P::Option, P::Leaving, P::None);
        // It broke off and climbs.
        w.climb();
        w.run(6);
        check(w.calls(), P::GoingAround, P::SayAgain, P::Option, P::Leaving, P::None);
        w.run(43);
        CHECK(w.calls().fits != P::GoingAround);  // 45 s
    }
    {
        // On the apron, at an open tower, away from the runways.
        Tw w;
        w.start();
        w.place(k9L, 1500, -400, 0, 0, 0);
        w.run(5);
        nothing(w.calls(), RadioNo::AtTheRunway);
        CHECK(str(w.calls().station) == "ALPHA");
        // Too far, and nowhere.
        w.me = flying(at(0, -13), 3000, 100, 180);
        w.run(8);
        nothing(w.calls(), RadioNo::TooFar);
        CHECK(str(w.calls().station).empty());
        w.me = flying(at(0, -80), 3000, 100, 180);
        w.run(8);
        nothing(w.calls(), RadioNo::NoTower);
    }
    {
        VectorNavDb db = towerDb();
        db.airports[0].ops.towerCall.clear();
        Tw w(db);
        w.start();
        w.holdShort(k9L);
        w.run(8);
        nothing(w.calls(), RadioNo::NoTower);
        w.me = flying(at(3, -3), 2000, 100, 270);
        w.run(8);
        nothing(w.calls(), RadioNo::NoTower);
    }
    {
        Tw w(towerDb("0700-2100"));
        Options o;
        o.utc = world::UtcTime{2026, 6, 15, 12, 0, 0};  // 05:00 there
        w.start(o);
        w.holdShort(k9L);
        w.run(8);
        nothing(w.calls(), RadioNo::TowerClosed);
        w.me = flying(at(3, -3), 2000, 100, 270);
        w.run(8);
        nothing(w.calls(), RadioNo::TowerClosed);
    }
    {
        // TRAFFIC OFF: nothing runs.
        Tw w;
        w.start();
        w.system.configure({TrafficDensity::Off, {}, {}}, w.db, w.terrain, shippedTypes());
        w.flow.configure(TrafficDensity::Off, w.conditions, nullptr, w.db, w.terrain);
        w.radio.reset({w.conditions.surface, {}, &w.db, "c172p", &w.terrain, w.type});
        w.holdShort(k9L);
        w.run(5);
        nothing(w.calls(), RadioNo::TrafficOff);
        CHECK(str(radioNoText(w.calls().no)) == "TRAFFIC IS OFF");
    }
}

TEST_CASE("tower rule 10: no vectors and no enroute control") {
    // A flight with every call; noVectors() looks at each line, as in every other test.
    Tw w(towerDb("24", true));
    w.destination = &w.db.airports[1];
    Options o;
    o.arrivals = 2;
    o.traffic = true;
    w.start(o);
    w.holdShort(k9L);
    w.run(5);
    w.ask(P::Ready, 40);
    w.me = flying(at(3, -5), 2500, 100, 250);
    w.run(10);
    for (const P call : {P::Inbound, P::SayAgain, P::Option}) {
        w.ask(call, 40);
        w.run(8);
    }
    w.onFinal(k9L, 2.5);
    w.run(20);
    w.climb();
    w.run(8);
    w.press(P::GoingAround);
    w.run(30);
    w.ask(P::Leaving, 40);
    w.me = flying(at(3, -5), 2500, 100, 70);
    w.run(10);
    w.ask(P::OtherTower, 40);
    CHECK(w.tower().size() >= 6);
    for (const Line& l : w.tower()) {
        CHECK(l.kind() >= K::TowerInUse);
        CHECK(l.facts.place != Pl::MilesOut);
    }
}

// ---- the contact --------------------------------------------------------------------------------

TEST_CASE("tower: the contact ends without a word, and the next call begins a new one") {
    const auto silentEnd = [](Tw& w) {
        CHECK_FALSE(w.contact());
        CHECK_FALSE(w.radio.tower().busy());
    };
    {  // on the ground for 3 s after a landing
        Tw w;
        w.start();
        w.cleared(k9L, 1);
        while (!w.me.view.onGround) w.tick();
        w.stop();
        const std::size_t heard = w.said.size();
        w.run(2.5);
        CHECK(w.contact());
        w.run(1);
        silentEnd(w);
        CHECK(w.said.size() == heard);
        while (w.me.view.gsKt >= 10) w.tick();
        CHECK(w.ask(P::Ready).kind() == K::TowerTakeoff);
    }
    {  // with the option: at a full stop
        Tw w;
        w.start();
        w.onFinal(k9L, 1.5);
        w.run(5);
        CHECK(w.ask(P::Option).facts.option);
        while (!w.me.view.onGround) w.tick();
        w.run(10);  // still rolling at 90 kt
        CHECK(w.contact());
        w.stop();
        while (w.me.view.gsKt >= 10) w.tick();
        w.run(2.5);
        CHECK(w.contact());
        w.run(1);
        silentEnd(w);
    }
    {  // with the option: off the runway
        Tw w;
        w.start();
        w.onFinal(k9L, 1.5);
        w.run(5);
        w.ask(P::Option);
        while (!w.me.view.onGround) w.tick();
        w.run(2);
        w.place(k9L, 1500, 100, 0, 90, 20);
        w.run(1);
        silentEnd(w);
    }
    {  // airborne after ready
        Tw w;
        w.start();
        w.ready(k9L);
        w.lineUp(k9L);
        w.me.view.gsKt = 70;
        w.run(3);
        CHECK(w.contact());
        CHECK(w.promised(k9L));
        w.climb();
        w.run(0.5);
        silentEnd(w);
        CHECK(w.radio.tower().promise().airport == nullptr);
    }
    {  // taxied away from the runway
        Tw w;
        w.start();
        w.ready(k9L);
        w.place(k9L, 500, 300, 0, 90, 12);
        w.run(12);
        CHECK(w.contact());
        CHECK(w.promised(k9L));
        w.run(3);
        silentEnd(w);
        CHECK(w.radio.tower().promise().airport == nullptr);
    }
    {  // beyond 11 NM
        Tw w;
        w.start();
        w.me = flying(at(0, -9), 3000, 100, 180);
        w.run(5);
        w.ask(P::Inbound);
        w.me = flying(at(0, -10.9), 3000, 0, 180);
        w.run(5);
        CHECK(w.contact());
        CHECK(w.calls().fits == P::Inbound);  // still in contact, though beyond 10
        w.me = flying(at(0, -11.1), 3000, 0, 180);
        w.run(1);
        silentEnd(w);
    }
    {  // after leaving
        Tw w;
        w.start();
        w.me = flying(at(0, -5), 3000, 100, 180);
        w.run(5);
        w.ask(P::Inbound);
        w.run(5);
        CHECK(w.ask(P::Leaving).kind() == K::TowerRoger);
        silentEnd(w);
        CHECK(w.calls().others[2] == P::None);
        CHECK(w.ask(P::Inbound).kind() == K::TowerInUse);
        CHECK(w.contact());
    }
    {  // the tower closes
        Tw w(towerDb("0700-2100"));
        Options o;
        o.utc = world::UtcTime{2026, 6, 16, 3, 59, 0};  // 20:59 there
        w.start(o);
        w.me = flying(at(0, -5), 3000, 60, 180);
        w.run(5);
        w.ask(P::Inbound);
        CHECK(w.contact());
        w.run(60);
        silentEnd(w);
        CHECK(w.calls().no == RadioNo::TowerClosed);
    }
    {  // the flow drops the field
        Tw w(towerDb("24", true));
        w.destination = &w.db.airports[1];
        w.start();
        w.me = flying(at(1, -3), 2500, 0, 90);
        w.run(5);
        w.ask(P::Inbound);
        CHECK(w.contact());
        w.me = flying(at(6, -3), 2500, 0, 90);  // the other is nearer, and the destination
        w.run(20);
        silentEnd(w);
        CHECK(w.calls().fits == P::Inbound);
        CHECK(str(w.calls().station) == "BRAVO");
    }
}

TEST_CASE("tower: the option through two touch and goes") {
    Tw w;
    w.start();
    w.onFinal(k9L, 2);
    w.run(5);
    Line land = w.ask(P::Option);
    CHECK(land.kind() == K::TowerLand);
    CHECK(land.facts.option);
    CHECK(w.said[w.said.size() - 2].facts.option);
    for (int lap = 1; lap <= 2; ++lap) {
        CAPTURE(lap);
        while (!w.me.view.onGround) w.tick();
        w.run(5);
        w.climb();
        w.run(40);
        CHECK(w.contact());
        const std::size_t heard = w.said.size();
        w.downwind(k9L, -1);
        CHECK(w.quietFor(30));
        CHECK(w.tower(heard).empty());
        w.onFinal(k9L, 2);
        land = w.until(K::TowerLand);
        CHECK(land.facts.option);
    }
    CHECK(w.count(K::TowerLand) == 3);
    // After a plain clearance, the option is given when asked for.
    Tw p;
    p.start();
    p.cleared(k9L, 3);
    CHECK_FALSE(p.tower().back().facts.option);
    const Line option = p.ask(P::Option);
    CHECK(option.kind() == K::TowerLand);
    CHECK(option.facts.option);
}

TEST_CASE("tower: INBOUND takes the option back") {
    Tw w;
    w.start();
    w.onFinal(k9L, 3);
    w.run(5);
    CHECK(w.ask(P::Option).facts.option);
    w.run(5);
    const Line plain = w.ask(P::Inbound);
    CHECK_FALSE(w.said[w.said.size() - 2].facts.option);
    CHECK(plain.kind() == K::TowerLand);
    CHECK_FALSE(plain.facts.option);
    // ... and the contact ends as after a plain landing: 3 s on the ground, still rolling.
    while (!w.me.view.onGround) w.tick();
    w.run(4);
    CHECK(w.me.view.gsKt > 10);
    CHECK_FALSE(w.contact());
}

// Two parallels this far apart, 9L the northern one, the southern thresholds staggered.
VectorNavDb closeDb(double apartM, double staggerM) {
    VectorNavDb db;
    db.add("KAAA", at(0, 0), AirportType::Large);
    Airport& a = db.airports.back();
    addRunway(a, 90, 10000, true);
    addRunway(a, 90, 10000, true);
    shift(a, 2, staggerM, -apartM);
    const char* idents[] = {"9L", "27R", "9R", "27L"};
    for (std::size_t i = 0; i < a.runways.size(); ++i) a.runways[i].ident = idents[i];
    a.ops = {"ALPHA", "24", "", 0, 0, 0, 0, 0, {"9R", "27R"}};
    return db;
}

TEST_CASE("tower: of close parallels the player is lined up with the nearest") {
    for (const double apartM : {230.0, 300.0}) {
        for (const int first : {k9L, k9R}) {
            const int second = first == k9L ? k9R : k9L;
            const char* names[] = {first == k9L ? "9L" : "9R", first == k9L ? "9R" : "9L"};
            CAPTURE(apartM);
            CAPTURE(names[0]);
            Tw w(closeDb(apartM, 0));
            w.start();
            REQUIRE(w.rw.conflict(k9L, k9R));
            w.cleared(first, 3);
            CHECK(str(w.tower().back().facts.runway) == names[0]);
            // Side-step: its own clearance, though the watch still has the first one.
            w.onFinal(second, 2.6);
            const Line other = w.until(K::TowerLand, 10);
            CHECK(str(other.facts.runway) == names[1]);
            CHECK(str(w.ask(P::Inbound).facts.runway) == names[1]);
            CHECK(str(w.said[w.said.size() - 2].facts.runway) == names[1]);
            // And back: the first one is given anew.
            w.onFinal(first, 2.2);
            CHECK(str(w.until(K::TowerLand, 10).facts.runway) == names[0]);
            CHECK(w.quietFor(8));
        }
    }
}

TEST_CASE("tower: between close parallels the runway does not flicker") {
    Tw w(closeDb(230, 0));
    w.start();
    w.cleared(k9L, 4);
    const auto offset = [&](double rightM) {
        w.onFinal(k9L, 3);
        const LatLon p = w.rw.at(k9L, -nmToM(3), rightM);
        w.me.view.latDeg = p.latDeg;
        w.me.view.lonDeg = p.lonDeg;
        w.run(1);
    };
    offset(125);  // 20 m nearer the other: not enough
    CHECK(w.quietFor(6));
    offset(140);  // 50 m nearer
    CHECK(str(w.until(K::TowerLand, 10).facts.runway) == "9R");
    offset(105);  // 20 m nearer the first again: stays
    CHECK(w.quietFor(6));
    CHECK(str(w.ask(P::SayAgain).facts.runway) == "9R");
}

TEST_CASE("tower: an oblique join across one centerline says nothing about that runway") {
    for (const double apartM : {230.0, 300.0}) {
        CAPTURE(apartM);
        Tw w(closeDb(apartM, 0));
        w.start();
        w.me = flying(at(-4, 0.6), 1200, 100, 90);
        w.run(5);
        w.ask(P::Inbound);
        const std::size_t heard = w.said.size();
        // From north of 9L, turning in at 25 degrees, through its centerline to 9R's.
        const double m = nmToM(3);
        w.place(k9L, -m, -500, mToFt((m + 300) * kTan3), 25, 90, -90 * 101.3 * kTan3);
        while (w.rw.position(k9R, w.me.view.latDeg, w.me.view.lonDeg).rightM < -20) w.tick();
        const double outNm = mToNm(-w.rw.position(k9R, w.me.view.latDeg, w.me.view.lonDeg).alongM);
        w.onFinal(k9R, outNm);
        const Line land = w.until(K::TowerLand, 10);
        CHECK(str(land.facts.runway) == "9R");
        CHECK(w.tower(heard).size() == 1);
    }
}

TEST_CASE("tower: on the other close parallel, the time to its own threshold counts") {
    // The southern thresholds 600 m farther on, or nearer: 13 s at this speed.
    for (const double staggerM : {600.0, -600.0}) {
        CAPTURE(staggerM);
        for (const bool inTime : {true, false}) {
            CAPTURE(inTime);
            Tw w(closeDb(230, staggerM));
            w.start();
            w.cleared(k9L, 4);
            w.onFinal(k9R, 2.5);
            const double outM = -w.rw.position(k9R, w.me.view.latDeg, w.me.view.lonDeg).alongM;
            const double etaS = w.t + outM / ktToMps(90);
            // Off the runway 14 s before the player is over this threshold, or 6 s.
            w.ghostOnRunway(k9R, 1500);
            w.ghosts.back().offAtS = etaS - (inTime ? 14 : 6);
            w.run(8);
            const Line answer = w.ask(P::SayAgain);
            CHECK(answer.kind() == (inTime ? K::TowerLand : K::TowerContinue));
            CHECK(str(answer.facts.runway) == "9R");
        }
    }
    // Somebody ahead on that final: a number and who to follow, together.
    Tw w(closeDb(300, 0));
    w.start();
    w.cleared(k9L, 5);
    w.ghostOnFinal(k9R, 1.5);
    w.onFinal(k9R, 4.5);
    w.run(8);
    const Line number = w.ask(P::SayAgain);
    CHECK(str(number.facts.runway) == "9R");
    CHECK(number.facts.number == 2);
    CHECK(str(number.facts.followType) == "SKYHAWK");
}

TEST_CASE("tower: two go-arounds") {
    Tw w;
    w.start();
    w.cleared(k9L, 2);
    for (int i = 0; i < 2; ++i) {
        CAPTURE(i);
        w.climb();
        w.run(8);
        REQUIRE(w.calls().fits == P::GoingAround);
        const Line pattern = w.ask(P::GoingAround);
        CHECK(pattern.kind() == K::TowerPattern);
        CHECK(w.said[w.said.size() - 2].kind() == K::PlayerGoingAround);
        w.run(5);
        CHECK(w.calls().fits != P::GoingAround);  // said
        w.run(30);
        w.downwind(k9L, -1);
        w.run(30);
        const std::size_t heard = w.said.size();
        w.onFinal(k9L, 2);
        w.until(K::TowerLand);
        CHECK(w.tower(heard).size() == 1);
    }
    CHECK(w.count(K::TowerLand) == 3);
    // The tower sends the player round, twice.
    Tw g;
    g.start();
    g.cleared(k9L, 2);
    for (int i = 0; i < 2; ++i) {
        CAPTURE(i);
        const std::uint32_t on = g.ghostOnRunway(k9L);
        g.until(K::TowerGoAround, 90);
        g.climb();
        g.run(8);
        CHECK(g.ask(P::SayAgain).kind() == K::TowerPattern);
        g.remove(on);
        g.run(40);
        g.downwind(k9L, -1);
        g.run(20);
        g.onFinal(k9L, 2);
        g.until(K::TowerLand);
    }
    CHECK(g.count(K::TowerGoAround) == 2);
}

TEST_CASE("tower: the player's going around ends the clearance, and the next approach is new") {
    Tw w;
    w.start();
    w.cleared(k9L, 2);
    w.climb();
    w.run(4);
    REQUIRE(w.calls().fits == P::GoingAround);
    w.press(P::GoingAround);
    w.until(K::PlayerGoingAround);
    // Level again on the final, a little above where it broke off.
    w.me.view.vsFpm = 0;
    CHECK(w.calls().fits != P::SayAgain);
    w.until(K::TowerPattern, 10);
    const Line again = w.ask(P::SayAgain);
    CHECK(again.kind() != K::TowerLand);
    CHECK(w.count(K::TowerLand) == 1);
    // Coming down after all: it may be told again.
    w.onFinal(k9L, 1.5);
    CHECK(str(w.until(K::TowerLand, 10).facts.runway) == "9L");
    CHECK(w.count(K::TowerLand) == 2);
}

TEST_CASE("tower: unsolicited calls need the contact, and a landing without one is silent") {
    Tw w;
    w.start();
    w.ghostOnRunway(k9L);
    w.onFinal(k9L, 2);
    w.run(100);
    CHECK(w.said.empty());
}

// ---- the button and the frequency ---------------------------------------------------------------

TEST_CASE("tower: a press waits for its turn, is dropped, and is replaced by a newer one") {
    Tw w;
    w.start();
    w.me = flying(at(0, -5), 3000, 60, 180);
    w.run(5);
    w.gpws = true;
    w.press(P::Inbound);
    w.run(18);  // longer than the longest exchange
    CHECK(w.radio.tower().waiting());
    CHECK(w.radio.tower().busy());
    CHECK(w.said.empty());
    w.run(3);  // 20 s without a turn
    CHECK_FALSE(w.radio.tower().waiting());
    w.gpws = false;
    CHECK(w.quietFor(10));

    w.gpws = true;
    w.press(P::Inbound);
    w.run(2);
    w.press(P::Option);  // the newest counts
    w.run(2);
    w.gpws = false;
    w.until(K::PlayerInbound, 2);
    CHECK(w.said.back().facts.option);
    CHECK(w.count(K::PlayerInbound) == 1);
    w.until(K::TowerInUse);

    // It no longer makes sense: ready, once in the air.
    Tw g;
    g.start();
    g.holdShort(k9L);
    g.run(5);
    g.gpws = true;
    g.press(P::Ready);
    g.run(2);
    g.lineUp(k9L);
    g.climb();
    g.run(0.5);
    CHECK_FALSE(g.radio.tower().waiting());
    g.gpws = false;
    CHECK(g.quietFor(10));
    // ... and a press that does not fit at all is gone at once.
    g.press(P::Ready);
    g.run(0.1);
    CHECK_FALSE(g.radio.tower().waiting());

    // One of the player's at a time: the next waits for the answer.
    Tw o;
    o.start();
    o.me = flying(at(0, -5), 3000, 60, 180);
    o.run(5);
    o.press(P::Inbound);
    o.run(0.5);
    o.press(P::SayAgain);
    o.run(1);
    CHECK_FALSE(o.radio.tower().waiting());  // nothing was said to be repeated
    o.press(P::Inbound);
    o.run(15);
    REQUIRE(o.said.size() == 4);
    CHECK(o.said[1].kind() == K::TowerInUse);
    CHECK(o.said[2].t >= o.said[1].t + o.said[1].talkS + kTowerReplyS - 0.01);
}

TEST_CASE("tower: no decision that stands within 8 s is answered with roger") {
    Tw w;
    w.start();
    w.me = flying(at(0, -5), 3000, 0, 90);
    w.run(5);
    w.press(P::Inbound);
    const Line report = w.until(K::PlayerInbound, 2);
    // Somebody appears and goes again on the runway, too quickly for anything to stand.
    std::uint32_t on = 0;
    for (int i = 0; i < 100 && w.tower().empty(); ++i) {
        if (i == 0) w.downwind(k9L, -1, 1, 500);
        w.me.view.gsKt = 0;
        if (on) {
            w.remove(on);
            on = 0;
        } else {
            on = w.ghostOnRunway(k9L);
        }
        w.run(1.5);
    }
    REQUIRE(w.tower().size() == 1);
    const Line roger = w.tower()[0];
    CHECK(roger.kind() == K::TowerRoger);
    CHECK(roger.t >= report.t + report.talkS + kTowerAnswerS - 0.01);
    CHECK(roger.t <= report.t + report.talkS + kTowerAnswerS + 1.6);
}

TEST_CASE("tower: the traffic waits for the player, and the player for the traffic") {
    Tw w;
    Options o;
    o.arrivals = 3;
    o.traffic = true;
    w.start(o);
    w.me = flying(at(0, -5), 3000, 0, 90);
    // Until the traffic is talking.
    for (int i = 0; i < 3000 && w.said.empty(); ++i) w.tick();
    REQUIRE_FALSE(w.said.empty());
    const Line talk = w.said.back();
    w.press(P::Inbound);
    const Line mine = w.until(K::PlayerInbound, 20);
    CHECK(mine.t >= talk.t + talk.talkS + kTowerReplyS - 0.01);
    CHECK(mine.t <= talk.t + talk.talkS + kTowerReplyS + 0.2);
    const Line answer = w.until(K::TowerInUse, 20);
    for (const Line& l : w.said)
        if (l.t > mine.t && l.t < answer.t) FAIL("the traffic spoke in between");
    // The gap after the tower's holds for the traffic.
    const std::size_t heard = w.said.size();
    w.run(60);
    for (std::size_t i = heard; i < w.said.size(); ++i) {
        CHECK(w.said[i].t >= answer.t + answer.talkS + kRadioGapS - 0.01);
        break;
    }
}

TEST_CASE("tower: silent during GPWS and above 1x, and low on the landing but for go around") {
    Tw w;
    w.start();
    const std::uint32_t on = w.ghostOnRunway(k9L);
    w.onFinal(k9L, 5);
    w.run(5);
    CHECK(w.ask(P::Inbound).kind() == K::TowerContinue);
    w.remove(on);
    w.timeScale = 4;
    CHECK(w.quietFor(20));
    w.timeScale = 1;
    w.gpws = true;
    CHECK(w.quietFor(20));
    w.gpws = false;
    CHECK(w.until(K::TowerLand, 3).kind() == K::TowerLand);

    // Below 200 ft GO AROUND is still said, down to 100 ft.
    for (const bool low : {false, true}) {
        CAPTURE(low);
        Tw g;
        g.start();
        g.cleared(k9L, 2);
        while (g.me.view.altAglFt > (low ? 115 : 185)) g.tick();
        g.ghostOnRunway(k9L);
        const std::size_t heard = g.said.size();
        g.run(20);
        if (low)
            CHECK(g.tower(heard).empty());
        else {
            REQUIRE(g.tower(heard).size() == 1);
            CHECK(g.tower(heard)[0].kind() == K::TowerGoAround);
        }
    }
}

TEST_CASE("tower: the other tower is called, and the frequency moves with the contact") {
    Tw w(towerDb("24", true));
    w.destination = &w.db.airports[1];
    w.start();
    w.me = flying(at(2, -4), 2500, 0, 90);
    w.run(5);
    w.ask(P::Inbound);
    CHECK(str(w.radio.watch().field(w.radio.station()).name) == "ALPHA");
    w.run(5);
    REQUIRE(w.calls().others[3] == P::OtherTower);
    w.press(P::OtherTower);
    const Line call = w.until(K::PlayerInbound);
    CHECK(str(call.facts.station) == "BRAVO");
    // In that very tick: the one just called is not offered as another tower.
    CHECK(str(w.calls().station) == "BRAVO");
    CHECK(w.calls().others[3] == P::None);
    CHECK(str(w.calls().other).empty());
    w.tick();
    CHECK(w.calls().others[3] == P::OtherTower);
    CHECK(str(w.calls().other) == "ALPHA");
    CHECK(str(w.radio.watch().field(w.radio.station()).name) == "BRAVO");
    const Line answer = w.until(K::TowerInUse);
    CHECK(str(answer.facts.station) == "BRAVO");
    w.run(60);
    CHECK(str(w.radio.watch().field(w.radio.station()).name) == "BRAVO");
    CHECK(w.radio.tower().field() == w.radio.station());
}

TEST_CASE("tower: the wind is written the same for the traffic and the player") {
    for (const auto& [fromDeg, kt] : {std::pair{0, 0}, {5, 3}, {280, 8}, {360, 45}}) {
        char words[kRadioWindChars];
        radioWindWords(fromDeg, kt, words);
        for (const K kind : {K::ClearedToLand, K::TowerLand, K::TowerTakeoff}) {
            RadioFacts f;
            f.kind = kind;
            std::snprintf(f.station, sizeof f.station, "ALPHA");
            std::snprintf(f.callSign, sizeof f.callSign, "N1");
            std::snprintf(f.runway, sizeof f.runway, "9L");
            f.windFromMagDeg = fromDeg;
            f.windKt = kt;
            RadioText text;
            radioText(f, text);
            const std::string all = str(text.rows[0].text) + " | " + text.rows[1].text;
            CAPTURE(all);
            CHECK(all.find(words) != std::string::npos);
        }
    }
}

TEST_CASE("tower: with the chatter off no call fits, and on again there is no contact") {
    Radio unused;
    CHECK(unused.playerCalls().no == RadioNo::ChatterOff);

    Tw w;
    Options o;
    o.chatter = RadioChatter::Off;
    w.start(o);
    w.holdShort(k9L);
    CHECK(w.calls().no == RadioNo::ChatterOff);
    CHECK(w.radio.tower().calls().no == RadioNo::ChatterOff);
    w.run(5);
    CHECK(w.calls().no == RadioNo::ChatterOff);
    w.press(P::Ready);
    w.radio.setChatter(RadioChatter::Key);
    CHECK(w.quietFor(10));  // a press while it was off is not kept
    CHECK(w.calls().fits == P::Ready);

    CHECK(w.ask(P::Ready).kind() == K::TowerTakeoff);
    CHECK(w.contact());
    w.radio.setChatter(RadioChatter::Off);
    CHECK(w.calls().no == RadioNo::ChatterOff);
    CHECK(w.calls().fits == P::None);
    CHECK(str(w.calls().station).empty());
    CHECK_FALSE(w.contact());
    CHECK(w.radio.tower().promise().airport == nullptr);
    w.run(5);
    CHECK(w.calls().no == RadioNo::ChatterOff);
    w.radio.setChatter(RadioChatter::Full);
    CHECK(w.quietFor(10));
    CHECK_FALSE(w.contact());
    CHECK(w.calls().fits == P::Ready);
}

// ---- the traffic's GO AROUND -------------------------------------------------------------------

// Nothing the player and the tower say to each other begins while a go-around of the traffic
// waits, but the tower's own to the player.
void goesFirst(const std::vector<Line>& said) {
    for (const Line& go : said) {
        if (go.kind() != K::GoAround) continue;
        CHECK(go.t <= go.call.eventS + kRadioMaxAgeS + 1e-6);
        for (const Line& l : said) {
            if (!(towerToPlayer(l.kind()) || playerSays(l.kind())) || l.kind() == K::TowerGoAround)
                continue;
            const bool jumped = l.t >= go.call.eventS - 1e-6 && l.t < go.t;
            CHECK_FALSE(jumped);
        }
    }
}
const Line* firstOf(const std::vector<Line>& said, K kind, std::size_t from = 0) {
    for (std::size_t i = from; i < said.size(); ++i)
        if (said[i].kind() == kind) return &said[i];
    return nullptr;
}

// One arrival, and the player standing on its runway: it is sent round.
struct Sent {
    double askedS = -1;  // when the player pressed
    Line goAround;
    std::vector<Line> said;
};
Sent sendRound(double pressAtS) {
    Tw w;
    Options o;
    o.arrivals = 1;
    w.start(o);
    w.lineUp(k9L);
    Sent out;
    for (int i = 0; i < 12000; ++i) {
        if (out.askedS < 0 && pressAtS > 0 && w.t >= pressAtS - 1e-6) {
            w.press(P::Ready);
            out.askedS = w.t;
        }
        w.tick();
        if (w.count(K::GoAround) > 0 && w.t > w.said.back().t + 30) break;
    }
    REQUIRE(w.count(K::GoAround) == 1);
    out.goAround = *firstOf(w.said, K::GoAround);
    out.said = w.said;
    return out;
}

TEST_CASE("tower: a go-around of the traffic goes before what the player and the tower say") {
    const Sent quiet = sendRound(-1);
    const double eventS = quiet.goAround.call.eventS;
    int callWaited = 0, answerWaited = 0, both = 0;
    // Pressed at every second before and just after the moment.
    for (int before = 16; before >= -2; --before) {
        CAPTURE(before);
        const Sent run = sendRound(eventS - before);
        const Line& go = run.goAround;
        CHECK(go.call.eventS == doctest::Approx(eventS));
        goesFirst(run.said);
        const Line* mine = firstOf(run.said, K::PlayerReady);
        REQUIRE(mine != nullptr);
        const Line* answer = nullptr;
        for (const Line* l = mine + 1; l < run.said.data() + run.said.size() && !answer; ++l)
            if (towerToPlayer(l->kind())) answer = l;
        REQUIRE(answer != nullptr);
        if (before >= 0 && mine->t > go.t) ++callWaited;
        if (mine->t < go.t && answer->t > go.t) {
            ++answerWaited;
            // Right after the player's call, without the gap.
            CHECK(go.t <= std::max(go.call.eventS, mine->t + mine->talkS) + 0.15);
        }
        if (before == 0) both = mine->t > go.t ? 1 : 0;
    }
    CHECK(callWaited > 0);
    CHECK(answerWaited > 0);
    CHECK(both == 1);  // ready in the same tick with the frequency free
}

// An arrival this far out, and the player, in contact, turning up on final behind it: the
// arrival breaks off for the player. onRunway: after this long somebody stands there.
std::vector<Line> breakOff(double arrivalNm, double playerNm, double onRunwayS = -1) {
    Tw w;
    Options o;
    o.arrivals = 1;
    w.start(o);
    w.me = flying(at(-9, 1), 2000, 100, 90);
    w.run(3);
    w.ask(P::Inbound);
    bool there = false;
    for (int i = 0; i < 12000 && !there; ++i) {
        w.me = flying(at(-9, 1), 2000, 100, 90);
        w.tick();
        for (const TrafficAircraft& x : w.system.aircraft()) {
            if (!x.active() || x.cur.onGround || !w.flow.find(x.id)) continue;
            const RunwayPos p = w.rw.position(k9L, x.cur.latDeg, x.cur.lonDeg);
            there = there ||
                    (std::fabs(p.rightM) < 50 && p.alongM < 0 && -p.alongM < nmToM(arrivalNm) &&
                     w.flow.find(x.id)->phase == FlowPhase::Approach);
        }
    }
    REQUIRE(there);
    const std::size_t from = w.said.size();
    w.onFinal(k9L, playerNm);
    if (onRunwayS >= 0) {
        w.run(onRunwayS);
        w.ghostOnRunway(k9L);
    }
    w.run(30);
    return w.tower(from).empty()
               ? std::vector<Line>{}
               : std::vector<Line>(w.said.begin() + static_cast<long>(from), w.said.end());
}

TEST_CASE("tower: a go-around of the traffic goes before an unasked clearance") {
    for (const double arrivalNm : {1.9, 1.5}) {
        CAPTURE(arrivalNm);
        const std::vector<Line> said = breakOff(arrivalNm, 3);
        const Line* go = firstOf(said, K::GoAround);
        const Line* land = firstOf(said, K::TowerLand);
        REQUIRE(go != nullptr);
        REQUIRE(land != nullptr);
        CHECK(go->t < land->t);
        goesFirst(said);
    }
}

// The arrival was talked about a moment ago, so its go-around has to wait for that too.
TEST_CASE("tower: a go-around waiting for its aircraft's turn goes before an unasked clearance") {
    const std::vector<Line> said = breakOff(3.9, 3);
    const Line* go = firstOf(said, K::GoAround);
    const Line* land = firstOf(said, K::TowerLand);
    REQUIRE(go != nullptr);
    REQUIRE(land != nullptr);
    CHECK(go->t > go->call.eventS + 3);  // it did wait
    CHECK(go->t < land->t);
    goesFirst(said);
}

TEST_CASE("tower: its own GO AROUND to the player goes before the traffic's") {
    for (const double arrivalNm : {1.9, 1.5}) {
        for (const double onRunwayS : {0.0, 1.0, 2.0}) {
            CAPTURE(arrivalNm);
            CAPTURE(onRunwayS);
            const std::vector<Line> said = breakOff(arrivalNm, 1, onRunwayS);
            const Line* mine = firstOf(said, K::TowerGoAround);
            const Line* other = firstOf(said, K::GoAround);
            REQUIRE(mine != nullptr);
            REQUIRE(other != nullptr);
            CHECK(mine->t == doctest::Approx(mine->call.eventS));  // never held back
            CHECK(mine->t < other->t);
            // ... and the other one follows it at once.
            CHECK(other->t <= mine->t + mine->talkS + 0.15);
            goesFirst(said);
        }
    }
}

TEST_CASE("tower: only a go-around that could be said holds anything back") {
    const auto yes = [](const RadioCall&) { return true; };
    const auto no = [](const RadioCall&) { return false; };
    const auto call = [](K kind, std::uint32_t id) {
        RadioCall c;
        c.kind = kind;
        c.aircraftId = id;
        return c;
    };
    RadioQueue q;
    q.begin(call(K::Final, 1), 100, 3);  // the gap runs until 107
    CHECK_FALSE(q.holds(K::GoAround, 101, yes));
    q.add(call(K::GoAround, 2), 0, 101);
    CHECK(q.holds(K::GoAround, 101, yes));  // only the gap still runs
    CHECK_FALSE(q.holds(K::GoAround, 101, no));
    CHECK(q.holds(K::GoAround, 111, yes));
    CHECK_FALSE(q.holds(K::GoAround, 111.1, yes));  // never longer than the call may live
    RadioCall out;
    CHECK_FALSE(q.next(106, false, yes, out));  // after a traffic call the gap holds for it too
    CHECK(q.next(107, false, yes, out));
    // Its aircraft was talked about lately, or the minute is full, until it is too old.
    q.begin(out, 107, 3);
    q.add(call(K::GoAround, 2), 0, 110);
    CHECK_FALSE(q.holds(K::GoAround, 111, yes));
    for (std::uint32_t id = 3; id < 6; ++id) q.begin(call(K::Final, id), 111, 1);
    q.add(call(K::GoAround, 9), 0, 112);
    CHECK_FALSE(q.holds(K::GoAround, 113, yes));
}

TEST_CASE("tower: a go-around waiting for a limit holds when the limit ends in time") {
    const auto yes = [](const RadioCall&) { return true; };
    const auto call = [](K kind, std::uint32_t id) {
        RadioCall c;
        c.kind = kind;
        c.aircraftId = id;
        return c;
    };
    // Cleared at 33.5, breaking off at 47.6: it may be talked about again from 53.5.
    for (const double clearedS : {33.5, 38.0}) {
        CAPTURE(clearedS);
        const bool inTime = clearedS < 37;
        RadioQueue q;
        q.begin(call(K::ClearedToLand, 2), clearedS, 3);
        q.add(call(K::GoAround, 2), 0, 47.6);
        CHECK(q.holds(K::GoAround, 47.6, yes) == inTime);
        CHECK(q.holds(K::GoAround, 52.4, yes) == inTime);
        RadioCall out;
        CHECK_FALSE(q.next(53.4, false, yes, out));
        CHECK(q.next(53.5, false, yes, out) == inTime);
    }
    // The limit for a minute in the same way: it ends at 60.
    for (const double aroundS : {52.0, 45.0}) {
        CAPTURE(aroundS);
        RadioQueue q;
        for (std::uint32_t id = 1; id <= kRadioPerMinute; ++id)
            q.begin(call(K::Final, id), 10.0 * (id - 1), 1);
        q.add(call(K::GoAround, 9), 0, aroundS);
        CHECK(q.holds(K::GoAround, aroundS, yes) == (aroundS > 50));
    }
}

// ---- inside the simulation ----------------------------------------------------------------------

TEST_CASE("tower: in the simulation, traffic off is what the button says") {
    const Paths paths = Paths::resolve({});
    const VectorNavDb db = towerDb();
    FlatTerrain terrain;
    FieldRunways rw;
    rw.build(db.airports[0]);
    // Holding short of runway 9L, brakes on.
    const LatLon hold = rw.at(k9L, 40, rw[k9L].halfWidthM + 40);
    char text[400];
    std::snprintf(text, sizeof text,
                  "[scenario]\naircraft = c172p\nairport = KAAA\nrunway = 9L\nstart = runway\n"
                  "lat_deg = %.7f\nlon_deg = %.7f\nheading_true_deg = 0\n"
                  "[inputs]\n0 = parkingbrake 1\n",
                  hold.latDeg, hold.lonDeg);
    const auto init = [&](Simulation& sim, const std::string& extra = "") {
        Scenario s;
        std::string error;
        REQUIRE_MESSAGE(parseScenario(text + extra, s, error), error);
        REQUIRE_MESSAGE(sim.init(s, "", error), error);
    };
    const auto run = [](Simulation& sim, double seconds) {
        for (long i = std::lround(seconds * kSimHz); i > 0; --i) sim.stepOnce();
    };
    const auto off = [](const Simulation& sim) {
        const PlayerCalls& c = sim.radio().playerCalls();
        CHECK(c.no == RadioNo::TrafficOff);
        CHECK(c.fits == P::None);
        CHECK(str(c.station).empty());
        CHECK(sim.radio().tower().field() == -1);
        CHECK(sim.radio().tower().promise().airport == nullptr);
        CHECK_FALSE(sim.radio().tower().waiting());
    };

    for (const RadioChatter chatter : {RadioChatter::Full, RadioChatter::Off}) {
        CAPTURE(static_cast<int>(chatter));
        Simulation sim{paths, db, terrain};
        sim.setTrafficDefaults(TrafficDensity::Off, 3);
        sim.setRadioChatter(chatter);
        init(sim);
        off(sim);  // before the first step
        run(sim, 5);
        sim.callTower(P::Ready);
        run(sim, 1);
        off(sim);
    }

    Simulation sim{paths, db, terrain};
    sim.setTrafficDefaults(TrafficDensity::Off, 3);
    sim.setRadioChatter(RadioChatter::Key);
    init(sim);
    off(sim);
    REQUIRE(sim.setTrafficDensity(TrafficDensity::Normal));
    run(sim, 5);
    CHECK(sim.radio().playerCalls().fits == P::Ready);
    sim.callTower(P::Ready);
    for (int i = 0; i < 600 && sim.radio().tower().promise().airport == nullptr; ++i) run(sim, 1);
    REQUIRE(sim.radio().tower().promise().airport != nullptr);
    REQUIRE(sim.radio().tower().field() >= 0);

    // Switched off in the middle of the contact, with the chatter going off and on as well.
    REQUIRE(sim.setTrafficDensity(TrafficDensity::Off));
    off(sim);
    run(sim, 5);
    off(sim);
    sim.setRadioChatter(RadioChatter::Off);
    off(sim);
    sim.setRadioChatter(RadioChatter::Full);
    off(sim);
    run(sim, 1);
    off(sim);

    REQUIRE(sim.setTrafficDensity(TrafficDensity::Light));
    run(sim, 5);
    CHECK(sim.radio().playerCalls().fits == P::Ready);
    CHECK(sim.radio().tower().field() == -1);

    // The setting is off with an aircraft the scenario places: the traffic ticks, and still says so.
    Simulation placed{paths, db, terrain};
    placed.setTrafficDefaults(TrafficDensity::Off, 3);
    placed.setRadioChatter(RadioChatter::Full);
    init(placed, "[traffic]\nac1 = c172p, 45.2, -122, 4000, 90, 100, 600\n");
    REQUIRE(placed.traffic().enabled());
    run(placed, 5);
    off(placed);
}

// ---- the takeoff clearance ----------------------------------------------------------------------

TEST_CASE("tower: a cleared player who holds never has anybody start or land in front") {
    for (const std::uint32_t seed : {1u, 2u, 3u}) {
        CAPTURE(seed);
        Tw w;
        Options o;
        o.arrivals = 3;
        o.traffic = true;
        o.seed = seed;
        w.start(o);
        w.holdShort(k9L);
        w.run(5);
        w.press(P::Ready);
        // Until the runway is the player's: arrivals land first and departures go.
        for (int i = 0; i < 9000 && w.radio.tower().promise().airport == nullptr; ++i) {
            w.tick();
            if (i % 600 == 599 && !w.contact()) w.press(P::Ready);
        }
        REQUIRE(w.promised(k9L));
        const unsigned goArounds = w.flow.totals().goAroundCount();
        const unsigned givenUp = w.flow.totals().brokenOffCount();
        std::size_t onIt = 0, airborne = 0;
        for (int i = 0; i < 3000; ++i) {
            w.tick();
            for (const TrafficAircraft& a : w.system.aircraft()) {
                if (!a.active()) continue;
                const bool on =
                    a.cur.onGround && onConflictingPavement(w.rw, k9L, a.cur.latDeg, a.cur.lonDeg);
                onIt += on ? 1u : 0u;
                airborne += !a.cur.onGround ? 1u : 0u;
            }
        }
        CHECK(onIt == 0);
        CHECK(airborne > 0);
        CHECK(w.promised(k9L));
        CHECK(w.flow.check(w.system) == nullptr);
        MESSAGE("seed ", seed, ": ", w.flow.totals().goAroundCount() - goArounds,
                " go-arounds and ", w.flow.totals().brokenOffCount() - givenUp,
                " approaches given up while the runway was the player's");
    }
}

TEST_CASE("tower: nobody lines up and an arrival gives way while the clearance stands") {
    Tw w;
    w.start();
    CHECK(w.ready(k9L).kind() == K::TowerTakeoff);
    w.run(1);  // the flow has given it to the book
    const RunwayBook& book = w.book();
    BookEntry e;
    e.id = 77;
    e.runway = k9L;
    e.role = RunwayRole::HoldShort;
    CHECK(book.mayTakeOff(e, w.t, 40).why == BookReason::PlayerWaiting);
    e.runway = k36;  // it crosses
    CHECK(book.mayTakeOff(e, w.t, 40).why == BookReason::PlayerWaiting);
    e.runway = k9R;  // it does not
    CHECK(book.mayTakeOff(e, w.t, 40).yes);
    e.runway = k9L;
    e.role = RunwayRole::Final;
    e.etaS = w.t + 70;
    e.clearS = e.etaS + 40;
    e.distNm = 1.5;
    CHECK(book.slotFree(e, w.t).why == BookReason::PlayerWaiting);
}

TEST_CASE("tower: never pressed, the flight is the same, tick for tick") {
    const auto flight = [](bool promises, int& said) {
        std::uint64_t h = 1469598103934665603ull;
        const auto mix = [&h](const void* p, std::size_t n) {
            const auto* c = static_cast<const unsigned char*>(p);
            for (std::size_t i = 0; i < n; ++i) h = (h ^ c[i]) * 1099511628211ull;
        };
        Tw w;
        Options o;
        o.arrivals = 3;
        o.traffic = true;
        w.start(o);
        for (int i = 0; i < 12000; ++i) {
            if (i % 3000 == 0) w.onFinal(k9L, 4);
            if (i % 3000 == 1500) w.climb();
            if (i % 3000 == 2000) w.holdShort(k9L);
            w.fly();
            w.t += kTrafficTickS;
            FlowInputs in = w.inputs();
            if (!promises) in.promise = {};
            w.flow.tick(w.system, in);
            w.system.tick(w.me.view, w.t);
            const unsigned was = w.radio.count();
            w.radio.tick(w.system, w.flow, w.radioInputs());
            if (w.radio.count() != was) {
                ++said;
                CHECK_FALSE(towerToPlayer(w.radio.log(0).call.kind));
                for (const auto& r : w.radio.log(0).text.rows) mix(r.text, std::strlen(r.text));
            }
            for (const TrafficAircraft& a : w.system.aircraft()) {
                mix(&a.id, sizeof a.id);
                mix(&a.cur.latDeg, sizeof a.cur.latDeg);
                mix(&a.cur.lonDeg, sizeof a.cur.lonDeg);
                mix(&a.cur.altMslFt, sizeof a.cur.altMslFt);
            }
        }
        return h;
    };
    int a = 0, b = 0;
    CHECK(flight(true, a) == flight(false, b));
    CHECK(a == b);
    CHECK(a > 10);
}

// ---- the cost -----------------------------------------------------------------------------------

TEST_CASE("tower: a tick allocates nothing, and its cost") {
    Tw w(towerDb("24", true));
    w.destination = &w.db.airports[1];
    Options o;
    o.arrivals = 4;
    o.traffic = true;
    w.start(o);
    Tower tower;  // one of its own, to be timed by itself
    tower.configure({w.conditions.surface, {}, &w.db, "c172p", &w.terrain, w.type});
    tower.setPlayerCallSign("SKYHAWK 52B");
    w.holdShort(k9L);
    w.run(120);
    std::size_t allocations = 0;
    double totalUs = 0, worstUs = 0, freeS = -1e9;
    int ticks = 0, inContact = 0, spoken = 0, most = 0;
    for (int i = 0; i < 12000; ++i) {
        // Final, a go-around, the pattern, the ground: with every call of the button.
        if (i % 3000 == 0) w.onFinal(k9L, 4);
        if (i % 3000 == 1400) w.climb();
        if (i % 3000 == 1800) w.downwind(k9L, -1);
        if (i % 3000 == 2200) w.holdShort(k9L);
        if (i % 200 == 100) tower.call(static_cast<P>(1 + i / 200 % 7));
        w.world();
        w.radio.tick(w.system, w.flow, w.radioInputs());
        const RadioScene scene{w.system, w.flow, w.me.view, w.t};
        RadioCall call;
        RadioFacts facts;
        const std::size_t before = fsim::test::allocationCount();
        const auto from = std::chrono::steady_clock::now();
        tower.update(scene, w.radio.watch(), w.radio.station());
        const bool said = tower.next(scene, w.radio.watch(), {freeS, false, false}, call, facts);
        const std::chrono::duration<double, std::micro> took =
            std::chrono::steady_clock::now() - from;
        allocations += fsim::test::allocationCount() - before;
        if (said) freeS = w.t + 3, ++spoken;
        totalUs += took.count();
        worstUs = std::max(worstUs, took.count());
        inContact += tower.field() >= 0 ? 1 : 0;
        most = std::max(most, w.system.count());
        ++ticks;
    }
    CHECK(allocations == 0);
    CHECK(spoken > 20);
    CHECK(inContact > ticks / 2);
    MESSAGE("Tower::update and next: ", totalUs / ticks, " us on average, ", worstUs,
            " us at most; ", spoken, " sentences, ", most, " aircraft in the pool");
}

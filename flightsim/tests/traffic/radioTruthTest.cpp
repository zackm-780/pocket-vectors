// A7 acceptance: is every radio call true? The checker reads the WORDS of an exchange, nothing else
// of it, and compares them with the pool, the flow's read-only view, the player, the airport data
// and what happens in the following seconds. A scripted player flies at made-up airports.
//
// Seeds 1 to 5 (six hours) in CI; 6 to 45 as well with FSIM_LONG_TESTS=1. FSIM_RADIO_SEED=n runs
// that seed alone, FSIM_RADIO_TRACE=1 prints every exchange. The real pack (local only, never in
// CI), which it reports:
//   FSIM_PACK=<dir> ./flightsim_tests -tc="radio truth: the real pack" -ns

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <memory>
#include <regex>
#include <set>
#include <string>
#include <vector>

#include "core/Paths.h"
#include "nav/NavDb.h"
#include "traffic/AirportOps.h"
#include "traffic/RadioQueue.h"
#include "traffic/radioTruth.h"
#include "world/terrain/TerrainService.h"

using namespace fsim;
using namespace fsim::traffic;
using fsim::traffic::accept::envInt;
using fsim::traffic::accept::longTests;
using namespace fsim::traffic::truth;
using fsim::traffic::test::at;
using fsim::traffic::test::kMagVarDeg;
using fsim::traffic::test::VectorNavDb;

namespace {

// ---- the scripted player ------------------------------------------------------------------------

constexpr double kTurnDegPerS = 3, kAimM = 300;

// Sorties one after another at one field or two, from the seed.
class Pilot {
public:
    PlayerView view;

    Pilot(const std::vector<const Airport*>& fields, const TrafficWind& wind, std::uint64_t seed,
          Totals& totals)
        : rng_(seed), wind_(wind), totals_(totals) {
        for (const Airport* a : fields) {
            rw_.emplace_back();
            rw_.back().build(*a);
            airports_.push_back(a);
        }
        view.wingspanM = 11;
        choose();
        if (rng_.uniform() < 0.5) {
            side_ = rng_.uniform() < 0.5 ? -1 : 1;
            const RunwayEnd& e = rw()[r_];
            place(20, side_ * (e.halfWidthM + 70), 0, 0, side_ > 0 ? -90 : 90);
            fromBeside();
        } else {
            const double fromM = -rng_.uniform(5, 10) * kNm;
            place(fromM, 0, pathFt(fromM), 100, 0);
            arrive(false);
        }
    }

    void tick() {
        constexpr double dtS = kTrafficTickS;
        if (plan_.empty()) fromBeside();
        const double was = up();
        run(plan_.front(), dtS);
        if (view.gsKt > 0)
            destinationPoint(view.latDeg, view.lonDeg, view.trackTrueRad, ktToMps(view.gsKt) * dtS,
                             view.latDeg, view.lonDeg);
        view.headingTrueRad = view.trackTrueRad;
        view.vsFpm = view.onGround ? 0.0f : static_cast<float>((up() - was) / dtS * 60);
        view.altAglFt = static_cast<float>(up());
    }

private:
    enum class Do { Goto, Land, GoAroundAt, Roll, Wait, TurnOff, Enter, Takeoff, Depart, Arrive };
    struct Step {
        Do what;
        LatLon to;
        double upFt, value;  // value: seconds, knots or metres off the edge
    };

    const FieldRunways& rw() const { return rw_[static_cast<size_t>(field_)]; }
    double groundFt() const { return rw()[r_].thrElevFt; }
    double up() const { return view.altMslFt - groundFt(); }
    void setUp(double ft) { view.altMslFt = groundFt() + ft; }
    static double pathFt(double alongM) {
        return std::min(3000.0, mToFt(std::max(0.0, kAimM - alongM) * std::tan(degToRad(3))));
    }
    void place(double alongM, double rightM, double upFt, double gsKt, double offDeg) {
        const LatLon p = rw().at(r_, alongM, rightM);
        view.latDeg = p.latDeg;
        view.lonDeg = p.lonDeg;
        setUp(upFt);
        view.altAglFt = static_cast<float>(upFt);
        view.gsKt = static_cast<float>(gsKt);
        view.onGround = upFt <= 0;
        view.trackTrueRad = view.headingTrueRad =
            static_cast<float>(wrap2Pi(rw()[r_].courseTrueRad + degToRad(offDeg)));
    }

    // Into the wind mostly, now and then any end: the parallel or the other way round.
    void choose() {
        double bestKt = -1e9;
        for (int r = 0; r < rw().count(); ++r) {
            const double kt =
                wind_.kt * std::cos(degToRad(wind_.fromTrueDeg) - rw()[r].courseTrueRad) +
                rw()[r].lengthFt * 1e-4 + rng_.uniform(0, 2);
            if (kt > bestKt) {
                r_ = r;
                bestKt = kt;
            }
        }
        if (rng_.uniform() < 0.15) r_ = rng_.index(rw().count());
    }

    void go(double alongM, double rightM, double upFt) {
        plan_.push_back({Do::Goto, rw().at(r_, alongM, rightM), upFt, 0});
    }
    void step(Do what, double upFt = 0, double value = 0) {
        plan_.push_back({what, {}, upFt, value});
    }
    int patternSide() const {
        const Airport& a = *airports_[static_cast<size_t>(field_)];
        return rightTraffic(a, a.runways[static_cast<size_t>(r_)].ident) ? 1 : -1;
    }
    // Upwind, crosswind, downwind, base: ends on final, a mile or so out.
    void circuit() {
        const double side = patternSide() * kNm, endM = rw()[r_].endM;
        const double finalM = rng_.uniform(1.0, 1.6) * kNm;
        go(endM + 0.6 * kNm, 0, 700);
        go(endM + 0.6 * kNm, 0.9 * side, 1000);
        go(-finalM, 0.9 * side, 900);
        go(-finalM, 0.4 * side, 550);
    }
    void landing() {
        if (rng_.uniform() < 0.3) {
            step(Do::GoAroundAt, rng_.uniform(80, 180));
            circuit();
        }
        step(Do::Land);
    }
    // After the touchdown: stay a while and go again, or off to the side and wait there. What
    // comes after a takeoff or a long way out is chosen only then (Depart, Arrive).
    void arrive(bool circuits) {
        if (circuits) circuit();
        landing();
        if (rng_.uniform() < 0.4) {
            step(Do::Roll, 0, 0);
            step(Do::Wait, 0, rng_.uniform(5, 60));
            step(Do::Takeoff);
            step(Do::Depart);
        } else {
            step(Do::Roll, 0, 10);
            step(Do::TurnOff, 0, rng_.uniform(60, 120));
        }
    }
    void fromBeside() {
        if (plan_.empty()) step(Do::Wait, 0, rng_.uniform(10, 60));
        step(Do::Enter);
        step(Do::Wait, 0, rng_.uniform(5, 90));
        step(Do::Takeoff);
        step(Do::Depart);
    }
    // After a takeoff: the pattern, or away and back on a long final; with two fields to the other.
    void depart() {
        if (rw_.size() == 1 && rng_.uniform() < 0.65) {
            arrive(true);
            return;
        }
        const double endM = rw()[r_].endM, side = patternSide() * kNm;
        go(endM + 2 * kNm, 0, 1500);
        if (rw_.size() > 1)
            field_ = 1 - field_;
        else
            go(endM + 3 * kNm, 3 * side, 2000);
        choose();
        if (rng_.uniform() < 0.2 && rw()[r_].opposite >= 0) r_ = rw()[r_].opposite;
        const double fromM = -rng_.uniform(7, 10) * kNm;
        go(fromM - 2 * kNm, patternSide() * 2 * kNm, pathFt(fromM));
        go(fromM, 0, pathFt(fromM));
        step(Do::Arrive);
    }

    void next() { plan_.pop_front(); }
    void steer(double trackRad, double dtS) {
        const double most = degToRad(kTurnDegPerS) * dtS;
        view.trackTrueRad = static_cast<float>(wrap2Pi(
            view.trackTrueRad + std::clamp(wrapPi(trackRad - view.trackTrueRad), -most, most)));
    }
    void speed(double kt, double ktPerS, double dtS) {
        view.gsKt =
            static_cast<float>(view.gsKt + std::clamp(kt - view.gsKt, -ktPerS * dtS, ktPerS * dtS));
    }
    void climbTo(double ft, double fpm, double dtS) {
        setUp(up() + std::clamp(ft - up(), -fpm / 60 * dtS, fpm / 60 * dtS));
    }
    void follow(double lookM, double dtS) {
        const RunwayPos p = rw().position(r_, view.latDeg, view.lonDeg);
        steer(rw()[r_].courseTrueRad - std::atan2(p.rightM, lookM), dtS);
    }

    void run(const Step& s, double dtS) {
        const RunwayEnd e = rw()[r_];
        const RunwayPos p = rw().position(r_, view.latDeg, view.lonDeg);
        switch (s.what) {
        case Do::Goto: {
            const double farM =
                greatCircleDistM(view.latDeg, view.lonDeg, s.to.latDeg, s.to.lonDeg);
            const double to =
                initialBearingTrueRad(view.latDeg, view.lonDeg, s.to.latDeg, s.to.lonDeg);
            const double turnM = ktToMps(std::max(30.0f, view.gsKt)) / degToRad(kTurnDegPerS);
            steer(to, dtS);
            speed(100, 2, dtS);
            climbTo(s.upFt, 800, dtS);
            if (farM < std::max(250.0, 0.5 * turnM) ||
                (farM < 2 * turnM + 500 && std::fabs(wrapPi(to - view.trackTrueRad)) > kPi / 2))
                next();
            break;
        }
        case Do::Land:
        case Do::GoAroundAt:
            follow(std::max(500.0, ktToMps(view.gsKt) * 9), dtS);
            speed(p.alongM < -2 * kNm ? 110 : 75, 1.5, dtS);
            if (s.what == Do::GoAroundAt && up() <= s.upFt) {
                ++totals_.lowPasses;
                next();
            } else if (up() <= 30 && p.alongM > 0) {
                setUp(up() - 200.0 / 60 * dtS);  // the flare
                if (up() <= 0) {
                    setUp(0);
                    view.onGround = true;
                    ++totals_.landings;
                    next();
                }
            } else {
                climbTo(std::min(up(), std::max(pathFt(p.alongM), 29.0)), 1500, dtS);
            }
            break;
        case Do::Roll:
            follow(150, dtS);
            speed(s.value, p.alongM > e.endM - 400 ? 12.0 : 3.5, dtS);
            if (view.gsKt <= s.value + 0.01) next();
            break;
        case Do::Wait:
            speed(0, 4, dtS);
            waitedS_ += dtS;
            if (waitedS_ >= s.value) {
                waitedS_ = 0;
                next();
            }
            break;
        case Do::TurnOff:
            speed(8, 2, dtS);
            steer(e.courseTrueRad + side_ * kPi / 2, dtS);
            if (std::fabs(p.rightM) >= e.halfWidthM + s.value) next();
            break;
        case Do::Enter: {
            speed(8, 2, dtS);
            const double side = p.rightM > 0 ? 1 : -1;
            if (std::fabs(p.rightM) > 60)
                steer(e.courseTrueRad - side * kPi / 2, dtS);
            else
                follow(60, dtS);
            if (std::fabs(p.rightM) < 5 &&
                std::fabs(wrapPi(view.trackTrueRad - e.courseTrueRad)) < degToRad(6))
                next();
            break;
        }
        case Do::Depart:
            next();
            depart();
            break;
        case Do::Arrive:
            next();
            arrive(false);
            break;
        case Do::Takeoff:
            if (view.onGround) {
                follow(150, dtS);
                speed(90, 4, dtS);
                if (view.gsKt >= 60) {
                    view.onGround = false;
                    setUp(0.5);
                    ++totals_.takeoffs;
                }
            } else {
                follow(500, dtS);
                speed(90, 2, dtS);
                setUp(up() + 700.0 / 60 * dtS);
                if (up() >= 500 && p.alongM > 0.6 * e.endM) next();
            }
            break;
        }
    }

    std::vector<FieldRunways> rw_;
    std::vector<const Airport*> airports_;
    TrafficRng rng_;
    TrafficWind wind_;
    Totals& totals_;
    std::deque<Step> plan_;
    int field_ = 0, r_ = 0;
    double waitedS_ = 0, side_ = 1;
};

// ---- a run --------------------------------------------------------------------------------------

struct Flight {
    const NavDatabase& nav;
    const TerrainQuery& terrain;
    std::vector<Place> places;
    std::vector<const Airport*> flown;
    std::string name;
    TrafficWind wind;
    float magVarDeg = kMagVarDeg;
    std::uint32_t seed = 1;
    double minutes = 0;
    RadioChatter chatter = RadioChatter::Full;
};

void add(Totals& to, const Totals& from) {
    const auto sum = [](auto& a, const auto& b) {
        for (size_t i = 0; i < a.size(); ++i) a[i] += b[i];
    };
    sum(to.phrases, from.phrases);
    sum(to.dropped, from.dropped);
    sum(to.kinds, from.kinds);
    for (const auto& [phase, n] : from.gone) to.gone[phase] += n;
    for (const auto& [how, n] : from.cleared) to.cleared[how] += n;
    for (const auto& [how, n] : from.uncleared) to.uncleared[how] += n;
    to.exchanges += from.exchanges;
    to.fromGround += from.fromGround;
    to.unresolved += from.unresolved;
    to.kept += from.kept;
    to.takeoffs += from.takeoffs;
    to.landings += from.landings;
    to.lowPasses += from.lowPasses;
    to.objections.insert(to.objections.end(), from.objections.begin(), from.objections.end());
}

void fly(const Flight& flight, Totals& totals) {
    static const Callsigns callsigns = [] {
        Callsigns c;
        std::string error;
        REQUIRE_MESSAGE(c.loadFile(Paths::resolve({}).asset("assets/traffic/callsigns.ini"), error),
                        error);
        return c;
    }();
    auto system = std::make_unique<TrafficSystem>();
    auto flow = std::make_unique<AirportFlow>();
    auto radio = std::make_unique<Radio>();
    TrafficOptions options;
    options.density = TrafficDensity::Normal;
    options.wind = flight.wind;
    system->configure(options, flight.nav, flight.terrain, test::shippedTypes(), callsigns);
    FlowConditions conditions;
    conditions.surface = flight.wind;
    world::UtcTime noon;
    noon.hour = 19;  // 12:00 local
    conditions.startUtc = noon;
    flow->configure(TrafficDensity::Normal, conditions, nullptr, flight.nav, flight.terrain);

    Pilot pilot(flight.flown, flight.wind, 977ull * flight.seed + 13, totals);
    system->reset(pilot.view, flight.seed);
    flow->reset(*system, {pilot.view, 0.0, 1, nullptr}, flight.seed);
    RadioConditions radioConditions;
    radioConditions.surface = flight.wind;
    radioConditions.startUtc = noon;
    radioConditions.nav = &flight.nav;
    radioConditions.playerProfileId = "c172p";
    radio->setChatter(flight.chatter);
    radio->reset(radioConditions);

    TruthChecker checker(flight.places, "SKYHAWK", flight.wind, flight.magVarDeg, kNoon);
    checker.key = flight.chatter == RadioChatter::Key;
    TrafficRng rng(31ull * flight.seed + 7);
    const bool trace = envInt("FSIM_RADIO_TRACE", 0) != 0;
    long gpwsTicks = 0, fastTicks = 0;
    unsigned seen = 0;
    double startS = 0, endS = -1;
    unsigned wrongShown = 0;
    const long ticks = std::lround(flight.minutes * 60 / kTrafficTickS);
    for (long tick = 1; tick <= ticks; ++tick) {
        const double t = static_cast<double>(tick) * kTrafficTickS;
        pilot.tick();
        if (rng.uniform() < kTrafficTickS / 90) gpwsTicks = 30;
        if (rng.uniform() < kTrafficTickS / 600) fastTicks = 600;
        const bool gpws = gpwsTicks > 0;
        const int timeScale = fastTicks > 0 ? 4 : 1;
        --gpwsTicks;
        --fastTicks;
        flow->tick(*system, {pilot.view, t, timeScale, nullptr});
        system->tick(pilot.view, t);
        const bool onFinal = pilot.view.altAglFt < 200 && system->playerOnFinal(pilot.view);
        radio->tick(*system, *flow, {pilot.view, t, timeScale, gpws, onFinal});

        State s;
        s.simTimeS = t;
        s.player = pilot.view;
        s.gpws = gpws;
        s.timeScale = timeScale;
        const auto placeOf = [&](const Airport* a) {
            for (size_t i = 0; i < flight.places.size(); ++i)
                if (flight.places[i].airport == a) return static_cast<int>(i);
            return -1;
        };
        for (int i = 0; i < kMaxFlowFields; ++i)
            if (flow->field(i).airport != nullptr && flow->field(i).active)
                s.active.push_back(placeOf(flow->field(i).airport));
        for (int i = 0; i < kMaxTraffic; ++i) {
            const TrafficAircraft& a = system->aircraft()[static_cast<size_t>(i)];
            if (!a.active()) continue;
            Craft& c = s.craft[static_cast<size_t>(i)];
            c.id = a.id;
            c.callSign = a.callSign;
            c.jet = system->type(a.typeIndex).jet();
            c.pose = a.cur;
            const FlowAircraft& f = flow->aircraft(i);
            if (f.id != a.id || f.field < 0) continue;
            c.place = placeOf(flow->field(f.field).airport);
            c.runway = f.runway;
            c.phase = f.phase;
            c.goArounds = f.goArounds;
            if (const BookEntry* e = flow->book(f.field).find(f.bookId)) c.bookNm = e->distNm;
        }
        const size_t objections = checker.found.size();
        checker.observe(s);
        if (radio->count() != seen) {
            REQUIRE(radio->count() == seen + 1);
            seen = radio->count();
            const RadioExchange& ex = radio->log(0);
            const std::array<std::string, 2> rows = {ex.text.rows[0].text, ex.text.rows[1].text};
            startS = t;
            endS = t + std::max(2.5, static_cast<double>(rows[0].size() + rows[1].size()) / 14) + 3;
            checker.say(rows, s);
            ++totals.kinds[static_cast<size_t>(ex.call.kind)];
            if (trace)
                std::printf("seed %u %s t=%.1f  %s  |  %s\n", flight.seed, flight.name.c_str(), t,
                            rows[0].c_str(), rows[1].c_str());
        }
        // On the screen from the start until 3 s after it was said.
        const bool edge = std::fabs(t - endS) < 0.15 || std::fabs(t - startS) < 0.05;
        if (!edge && (radio->shown() != nullptr) != (t < endS) && ++wrongShown == 1)
            checker.found.push_back("t=" + std::to_string(t) + " shown() is " +
                                    (radio->shown() ? "set" : "not set") + ", last start " +
                                    std::to_string(startS) + " end " + std::to_string(endS));
        for (size_t i = objections; i < checker.found.size(); ++i)
            checker.found[i] =
                "seed " + std::to_string(flight.seed) + " " + flight.name + " wind " +
                std::to_string(static_cast<int>(flight.wind.fromTrueDeg)) + "/" +
                std::to_string(static_cast<int>(flight.wind.kt)) + " " + checker.found[i];
    }
    checker.finish();
    checker.totals.objections = checker.found;
    add(totals, checker.totals);
    for (int i = 0; i < kRadioDrops; ++i)
        totals.dropped[static_cast<size_t>(i)] += radio->counts().dropped[static_cast<size_t>(i)];
}

// Calls by kind, drops by reason, and who was gone soon after being called.
std::string figures(const Totals& t, double hours) {
    char head[96];
    std::snprintf(head, sizeof head, "%u exchanges, %.1f an hour; by kind:", t.exchanges,
                  t.exchanges / hours);
    std::string out = head;
    for (int i = 0; i < kRadioCallKinds; ++i)
        out += std::string(" ") + radioCallKindName(static_cast<RadioCallKind>(i)) + " " +
               std::to_string(t.kinds[static_cast<size_t>(i)]) + ",";
    out += " dropped:";
    for (int i = 0; i < kRadioDrops; ++i)
        out += std::string(" ") + radioDropName(static_cast<RadioDrop>(i)) + " " +
               std::to_string(t.dropped[static_cast<size_t>(i)]) + ",";
    out += " gone within 60 s:";
    for (const auto& [phase, n] : t.gone) out += " " + phase + " " + std::to_string(n) + ",";
    out += " cleared:";
    for (const auto& [how, n] : t.cleared) out += " " + how + " " + std::to_string(n) + ";";
    out += " not cleared, owed a GO AROUND:";
    for (const auto& [how, n] : t.uncleared) out += " " + how + " " + std::to_string(n) + ";";
    return out;
}

std::string summary(const Totals& t, double hours) {
    std::string out = figures(t, hours) + "\nby phrase:";
    for (int i = 0; i < kPhrases; ++i)
        out += std::string(" ") + kPhraseNames[i] + " " +
               std::to_string(t.phrases[static_cast<size_t>(i)]) + ",";
    out += "\npromises settled " + std::to_string(t.kept) + ", unresolved at a reset " +
           std::to_string(t.unresolved) + ", gone from the ground within 60 s " +
           std::to_string(t.fromGround) + "; the player: takeoffs " + std::to_string(t.takeoffs) +
           ", landings " + std::to_string(t.landings) + ", low passes " +
           std::to_string(t.lowPasses);
    return out;
}

void report(const Totals& t, double hours) {
    MESSAGE(summary(t, hours));
    std::string first;
    for (size_t i = 0; i < std::min<size_t>(t.objections.size(), 8); ++i)
        first += "\n" + t.objections[i];
    if (envInt("FSIM_RADIO_TRACE", 0) != 0)
        for (const std::string& o : t.objections) std::printf("OBJECTION %s\n", o.c_str());
    CHECK_MESSAGE(t.objections.empty(), t.objections.size(), " objections", first);
}

// ---- the checker, proven on a made-up moment ----------------------------------------------------

// The large field with its tower open, ALASKA 452 on a 3 NM final to 28R, a Skyhawk on the left
// downwind for 28L, the player far south. Wind 290 true at 10: 280 magnetic (variation 15: 275,
// which rounds to 280).
struct Moment {
    std::unique_ptr<Site> site = makeSite(SiteKind::Large, 1);
    accept::Field f;
    TrafficWind wind{290, 10};
    State s;

    Moment() {
        f.build(*site->places[0].airport);
        s.simTimeS = 100;
        s.active = {0};
        s.player.latDeg = at(0, -3).latDeg;
        s.player.lonDeg = at(0, -3).lonDeg;
        s.player.altMslFt = kElevFt;
        s.player.onGround = true;
        put(0, "ALASKA 452", "28R", -3 * kNm, 0, 900, 140, 0, true);
        put(1, "SKYHAWK 52B", "28L", 500, -1 * kNm, 1000, 90, 180, false);
    }
    int runway(const char* ident) const {
        const auto& all = f.airport->runways;
        for (size_t i = 0; i < all.size(); ++i)
            if (all[i].ident == ident) return static_cast<int>(i);
        FAIL("no runway " << ident);
        return 0;
    }
    Craft& put(int slot, const char* callSign, const char* ident, double x, double y, double upFt,
               double gsKt, double offDeg, bool jet) {
        Craft& c = s.craft[static_cast<size_t>(slot)];
        c.id = static_cast<std::uint32_t>(slot + 1);
        c.callSign = callSign;
        c.jet = jet;
        c.place = 0;
        c.runway = runway(ident);
        const LatLon p = f.rw.at(c.runway, x, y);
        c.pose = {};
        c.pose.latDeg = p.latDeg;
        c.pose.lonDeg = p.lonDeg;
        c.pose.altMslFt = kElevFt + upFt;
        c.pose.onGround = upFt <= 0;
        c.pose.gsKt = static_cast<float>(gsKt);
        c.pose.trackTrueRad = c.pose.headingTrueRad =
            static_cast<float>(wrap2Pi(f.rw[c.runway].courseTrueRad + degToRad(offDeg)));
        return c;
    }
    void playerAt(const char* ident, double x, double upFt, double gsKt) {
        const int r = runway(ident);
        const LatLon p = f.rw.at(r, x, 0);
        s.player.latDeg = p.latDeg;
        s.player.lonDeg = p.lonDeg;
        s.player.altMslFt = kElevFt + upFt;
        s.player.altAglFt = static_cast<float>(upFt);
        s.player.onGround = upFt <= 0;
        s.player.gsKt = static_cast<float>(gsKt);
        s.player.trackTrueRad = s.player.headingTrueRad = static_cast<float>(f.rw[r].courseTrueRad);
    }
    // Objections to the rows, after 20 s of the moment as it is.
    std::vector<std::string> ask(const std::string& row0, const std::string& row1 = "") const {
        TruthChecker checker(site->places, "SKYHAWK", wind, kMagVarDeg, kNoon);
        State now = s;
        for (now.simTimeS = s.simTimeS - 20; now.simTimeS < s.simTimeS; now.simTimeS += 1)
            checker.observe(now);
        checker.observe(s);
        checker.say({row0, row1}, s);
        return checker.found;
    }
};

std::string joined(const std::vector<std::string>& lines) {
    std::string out;
    for (const std::string& l : lines) out += "\n" + l;
    return out;
}

}  // namespace

TEST_CASE("radio truth: the checker accepts true rows") {
    Moment m;
    const std::array<std::array<const char*, 2>, 5> right = {{
        {"PORTLAND TOWER, ALASKA 452, ILS 28R", ""},
        {"ALASKA 452, TOWER: WIND 280 AT 10, NUMBER 2", "RUNWAY 28R CLEARED TO LAND, ALASKA 452"},
        {"ALASKA 452, PORTLAND TOWER, 28R CLEARED TO LAND", "CLEARED TO LAND 28R, ALASKA 452"},
        {"PORTLAND TOWER, ALASKA 452, 3 MILE FINAL 28R", ""},
        {"PORTLAND TOWER, SKYHAWK 52B, LEFT DOWNWIND 28L", "PORTLAND"},
    }};
    for (size_t i = 0; i < right.size(); ++i) {
        Moment here;
        if (i == 1) here.playerAt("28R", -1 * kNm, 350, 80);  // NUMBER 2: behind the player
        const auto found = here.ask(right[i][0], right[i][1]);
        CHECK_MESSAGE(found.empty(), right[i][0], joined(found));
    }
}

TEST_CASE("radio truth: the checker objects to wrong rows") {
    struct Wrong {
        const char *row0, *row1, *why;
    };
    // Whether the moment's rows raise the objection meant, not just any.
    const auto objects = [](const Moment& m, const Wrong& w) {
        const auto found = m.ask(w.row0, w.row1);
        bool is = false;
        for (const std::string& o : found)
            is = is || o.substr(0, o.find('\n')).find(w.why) != std::string::npos;
        CHECK_MESSAGE(is, w.row0, " / ", w.why, joined(found));
    };
    const Moment m;
    const char* cleared = "ALASKA 452, TOWER: 28R CLEARED TO LAND";
    CHECK(m.ask(cleared).empty());
    for (const Wrong& w : std::initializer_list<Wrong>{
             {"PORTLAND TOWER, SKYHAWK 52B, RIGHT DOWNWIND 28L", "", "not on that downwind"},
             {"PORTLAND TOWER, SKYHAWK 52B, LEFT BASE 28L", "", "not on that base"},
             {"PORTLAND TOWER, ALASKA 452, 3 MILE FINAL 28L", "", "not on final"},
             {"PORTLAND TOWER, ALASKA 452, 5 MILE FINAL 28R", "", "wrong miles"},
             {"PORTLAND TOWER, ALASKA 452, FINAL 28R", "", "and no miles"},
             {"PORTLAND TRAFFIC, ALASKA 452, 3 MILE FINAL 28R", "", "while the tower is open"},
             {"ALASKA 452, TOWER: WIND 100 AT 10", "28R CLEARED TO LAND", "wrong direction"},
             {"ALASKA 452, TOWER: WIND 280 AT 14", "28R CLEARED TO LAND", "wrong speed"},
             {"ALASKA 452, TOWER: NUMBER 3, 28R CLEARED TO LAND", "", "not that many"},
             {cleared, "CLEARED TO LAND 28L, ALASKA 452", "two runways"},
             {cleared, "CLEARED TO LAND 28R, SKYHAWK 52B", "not one call sign"},
             {"PORTLAND TOWER, UNITED 17, 3 MILE FINAL 28R", "", "0 aircraft have"},
             {"PORTLAND TOWER, ALASKA 452, 3 MILE FINAL 36", "", "no runway 36"},
             {"NORTH BEND TOWER, ALASKA 452, FINAL 28R", "", "not NORTH BEND"},
             {"PORTLAND TOWER, SKYHAWK 52B, ILS 28L", "", "not a jet"},
             {"ALASKA 452, TOWER: 28R CLEARED FOR TAKEOFF", "", "not on the ground"},
             {"ALASKA 452, TOWER: 28R LINE UP AND WAIT", "", "not on the runway"},
             {"ALASKA 452, TOWER: EXIT 28R WHEN ABLE", "", "not on the runway"},
             {"PORTLAND TRAFFIC, ALASKA 452, CLEAR OF 28R", "", "not off the runway"},
             {"PORTLAND TOWER, ALASKA 452, 3 MILE FINAL 28R", "SKYHAWK ON FINAL",
              "the player is not on final"},
             {"PORTLAND TOWER, ALASKA 452, 3 MILE FINAL 28R", "SKYHAWK ON RUNWAY",
              "the player is not on the runway"},
             {"PORTLAND TOWER, ALASKA 452, FINAL 28R, GOOD DAY", "", "not understood"},
             {"PORTLAND TOWER, ALASKA 452,             3 MILE FINAL 28R", "", "characters"},
             {"PORTLAND TOWER, ALASKA 452, 3 MILE FINAL 28R!", "", "the HUD doesn't have"}})
        objects(m, w);

    // A runway that is not free: the player on it, or one standing on it for 10 s.
    Moment onIt;
    onIt.put(2, "SKYHAWK 7QD", "28R", 600, 0, 0, 0, 0, false);
    objects(onIt, {cleared, "", "stood on the runway"});
    Moment player;
    player.playerAt("28R", 600, 0, 0);
    objects(player, {cleared, "", "the player is on the runway"});
    // Somebody ahead and no number: the player on a 1 NM final.
    Moment first;
    first.playerAt("28R", -1 * kNm, 350, 80);
    objects(first, {cleared, "", "no number"});
    CHECK(first.ask("ALASKA 452, TOWER: NUMBER 2, 28R CLEARED TO LAND").empty());
    // Three arrivals in line on final: the last is number 3, not 2, not 4, and not unnumbered.
    Moment line;
    line.put(0, "ALASKA 452", "28R", -4.9 * kNm, 0, 1500, 140, 0, true);
    line.put(2, "UNITED 301", "28R", -2.8 * kNm, 0, 900, 140, 0, true);
    line.put(3, "DELTA 1500", "28R", -0.8 * kNm, 0, 250, 140, 0, true);
    CHECK(line.ask("ALASKA 452, TOWER: NUMBER 3, 28R CLEARED TO LAND").empty());
    objects(line, {"ALASKA 452, TOWER: NUMBER 2, 28R CLEARED TO LAND", "", "not that many"});
    objects(line, {"ALASKA 452, TOWER: NUMBER 4, 28R CLEARED TO LAND", "", "not that many"});
    objects(line, {cleared, "", "no number"});
    // A closed tower.
    Moment shut;
    shut.site->places[0].openMin = 18 * 60;
    shut.site->places[0].closeMin = 19 * 60;
    objects(shut, {cleared, "", "while it is closed"});
    CHECK(shut.ask("PORTLAND TRAFFIC, ALASKA 452, 3 MILE FINAL 28R").empty());
}

TEST_CASE("radio truth: the checker sees broken promises and bad manners") {
    Moment m;
    m.put(0, "ALASKA 452", "28R", 100, 0, 0, 0, 0, true);
    const std::array<std::string, 2> takeoff = {"ALASKA 452, TOWER: 28R CLEARED FOR TAKEOFF", ""};
    for (const bool flies : {false, true}) {
        TruthChecker checker(m.site->places, "SKYHAWK", m.wind, kMagVarDeg, kNoon);
        State s = m.s;
        checker.observe(s);
        CHECK(checker.say(takeoff, s) == 0);
        for (int i = 0; i < 200; ++i) {
            s.simTimeS += 1;
            if (flies && i > 30) s.craft[0].pose.onGround = false;
            checker.observe(s);
        }
        CHECK(checker.found.empty() == flies);
    }
    TruthChecker checker(m.site->places, "SKYHAWK", m.wind, kMagVarDeg, kNoon);
    State s = m.s;
    checker.observe(s);
    CHECK(checker.say(takeoff, s) == 0);
    s.simTimeS += 5;
    checker.observe(s);
    // Within 4 s of the end, the same aircraft within 20 s, and said twice.
    CHECK(checker.say(takeoff, s) == 3);
}

TEST_CASE("radio truth: the checker watches a landing clearance and a go-around come true") {
    const Moment m;
    // What the checker finds when ALASKA 452, told so, then flies on: x and the height for each of
    // 90 seconds from its 3 NM final.
    const auto flown = [&](const char* row, double (*upFt)(int), double stepM = 80) {
        TruthChecker checker(m.site->places, "SKYHAWK", m.wind, kMagVarDeg, kNoon);
        State s = m.s;
        checker.observe(s);
        CHECK(checker.say({row, ""}, s) == 0);
        for (int i = 1; i <= 90; ++i) {
            s.simTimeS += 1;
            const LatLon p = m.f.rw.at(m.runway("28R"), -3 * kNm + stepM * i, 0);
            TrafficPose& pose = s.craft[0].pose;
            pose.latDeg = p.latDeg;
            pose.lonDeg = p.lonDeg;
            pose.altMslFt = kElevFt + std::max(0.0, upFt(i));
            pose.onGround = upFt(i) <= 0;
            pose.vsFpm = static_cast<float>(60 * (upFt(i) - upFt(i - 1)));
            checker.observe(s);
        }
        return joined(checker.found);
    };
    // Over the threshold after 70 s, on the runway for a few, and off again.
    double (*const touchAndGo)(int) = [](int i) {
        return i < 72 ? 900.0 - 12.5 * i : i < 80 ? 0.0 : 30.0 * (i - 79);
    };
    CHECK(flown("ALASKA 452, TOWER: 28R CLEARED FOR THE OPTION", touchAndGo).empty());
    CHECK(flown("ALASKA 452, TOWER: 28R CLEARED TO LAND", touchAndGo).find("took off again") !=
          std::string::npos);
    const char* around = "ALASKA 452, TOWER: GO AROUND";
    CHECK(flown(around, [](int i) { return 900.0 + 12.0 * i; }).empty());
    double (*const sinking)(int) = [](int i) { return 900.0 - 5.0 * i; };
    CHECK(flown(around, sinking).find("neither climbs nor turns") != std::string::npos);
    CHECK(flown(around, sinking, 120).find("over the threshold") != std::string::npos);
    CHECK(flown(around, [](int i) {
              return i < 30 ? 900.0 + 12.0 * i : 1248.0 - 60.0 * (i - 29);
          }).find("landed from the approach") != std::string::npos);
}

TEST_CASE("radio truth: the checker asks for the word one sent another way is owed") {
    const Moment m;
    // ALASKA 452 on its 3 NM final, cleared or not; half a minute on the flow sends it the long
    // way, in silence for the first quietS of what follows. Nothing is said of it.
    const auto after = [&](bool cleared, double quietS) {
        TruthChecker checker(m.site->places, "SKYHAWK", m.wind, kMagVarDeg, kNoon);
        State s = m.s;
        s.craft[0].bookNm = 3;
        checker.observe(s);
        if (cleared) CHECK(checker.say({"ALASKA 452, TOWER: 28R CLEARED TO LAND", ""}, s) == 0);
        for (int i = 1; i <= 450; ++i) {
            s.simTimeS = m.s.simTimeS + i * kTrafficTickS;
            if (i >= 300) s.craft[0].bookNm = 8;
            s.gpws = i >= 300 && (i - 300) * kTrafficTickS < quietS;
            checker.observe(s);
        }
        return std::make_pair(joined(checker.found),
                              cleared ? checker.totals.cleared : checker.totals.uncleared);
    };
    const auto lasting = after(true, 12);
    CHECK(lasting.first.empty());
    CHECK(lasting.second.count("no word, silence") == 1);
    for (const auto& missed : {after(true, 3), after(false, 0)}) {
        CHECK(missed.first.find("no GO AROUND") != std::string::npos);
        CHECK(missed.second.count("no word") == 1);
    }
}

// ---- the runs -----------------------------------------------------------------------------------

// One seed's time at one site; returns the minutes. The wind is the seed's for that site.
double flySite(std::uint32_t seed, SiteKind wanted, Totals& totals) {
    TrafficRng rng(4241ull * seed);
    rng.next();
    for (const SiteKind kind : kSites) {
        const float fromDeg = static_cast<float>(rng.uniform(0, 360));
        const float kt = static_cast<float>(rng.uniform(8, 15));
        if (kind != wanted) continue;
        const auto site = makeSite(kind, seed);
        const FlatTerrain terrain{static_cast<float>(ftToM(site->db.airports.front().elevFt))};
        Flight flight{site->db, terrain, site->places, site->flown, site->name, {}};
        flight.wind = {fromDeg, kt};
        flight.seed = seed;
        flight.minutes = site->minutes;
        if (seed == 5) flight.chatter = RadioChatter::Key;
        fly(flight, totals);
        return site->minutes;
    }
    return 0;
}

TEST_CASE("radio truth: soak") {
    const auto start = std::chrono::steady_clock::now();
    const int only = envInt("FSIM_RADIO_SEED", 0);
    const int first = only != 0 ? only : 1, last = only != 0 ? only : longTests() ? 45 : 5;
    Totals totals, five;  // five: what CI flies
    double hours = 0;
    for (int seed = first; seed <= last; ++seed) {
        Totals mine;
        double minutes = 0;
        for (const SiteKind kind : kSites)
            minutes += flySite(static_cast<std::uint32_t>(seed), kind, mine);
        MESSAGE("seed " << seed << ": " << figures(mine, minutes / 60));
        add(totals, mine);
        if (seed <= 5) add(five, mine);
        hours += minutes / 60;
    }
    report(totals, hours);
    MESSAGE(std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count()
            << " s of wall time");
    if (only != 0) return;
    // About half of what seeds 1 to 5 give, so that the test can't pass by silence.
    CHECK(five.takeoffs >= 20);
    CHECK(five.landings >= 15);
    CHECK(five.lowPasses >= 3);
    CHECK(five.exchanges >= 130);
    // In Phrase's order. No LINE UP (nobody waits on a runway long enough); the OPTION has its own
    // flight below, seeds 1 to 5 never get a circuit that far.
    constexpr unsigned kAtLeast[kPhrases] = {1, 30, 1, 3, 2, 2, 19, 0, 5, 14,
                                             0, 12, 1, 7, 4, 8, 5,  8, 9};
    for (int i = 0; i < kPhrases; ++i)
        CHECK_MESSAGE(five.phrases[static_cast<size_t>(i)] >= kAtLeast[i], kPhraseNames[i]);
}

TEST_CASE("radio truth: a circuit is cleared for the option") {
    Totals totals;
    flySite(9, SiteKind::Taxi, totals);
    report(totals, 0.2);
    CHECK(totals.phrases[static_cast<size_t>(Phrase::Option)] >= 1);
}

// ---- a real pack (local) ------------------------------------------------------------------------

TEST_CASE("radio truth: the real pack" * doctest::skip()) {
    const char* dir = std::getenv("FSIM_PACK");
    REQUIRE_MESSAGE(dir != nullptr, "set FSIM_PACK to the pack's data directory");
    CsvNavDatabase nav;
    std::string error;
    REQUIRE_MESSAGE(nav.load(std::string(dir) + "/nav", error), error);
    terrain::TerrainConfig config;
    config.cacheMaxBytes = 768u << 20;
    terrain::TerrainService terrain(std::string(dir) + "/terrain", config);
    REQUIRE_MESSAGE(terrain.isOpen(), terrain.error());
    Totals totals;
    for (const char* ident : {"KOTH", "KPDX", "KHIO", "KEUG"}) {
        const Airport* ap = nav.findAirport(ident);
        REQUIRE(ap != nullptr);
        terrain.prefetch(ap->latDeg, ap->lonDeg, 40000);
        terrain.update(ap->latDeg, ap->lonDeg);
        REQUIRE(terrain.waitForIdle(300));
        world::registerAirportFlatten(*ap, terrain);
        Flight flight{nav, terrain, {}, {ap}, ident, {}};
        for (const Airport* a : nav.airportsInBox(ap->latDeg - 0.4, ap->lonDeg - 0.6,
                                                  ap->latDeg + 0.4, ap->lonDeg + 0.6)) {
            Place p;
            p.airport = a;
            p.tower = !a->ops.towerCall.empty();
            // Whole words go from the front until it fits.
            p.name = radioName(*a);
            while (p.name.size() > 16 && p.name.find(' ') != std::string::npos)
                p.name.erase(0, p.name.find(' ') + 1);
            p.name = p.name.substr(0, 16);
            int oh = 0, om = 0, ch = 0, cm = 0;
            if (std::sscanf(a->ops.towerHours.c_str(), "%2d%2d-%2d%2d", &oh, &om, &ch, &cm) == 4) {
                p.openMin = oh * 60 + om;
                p.closeMin = (ch * 60 + cm) % 1440;
            }
            flight.places.push_back(p);
        }
        flight.wind = {280, 10};
        flight.magVarDeg = nav.magVarDeg(ap->latDeg, ap->lonDeg);
        flight.minutes = 60;
        fly(flight, totals);
    }
    report(totals, 4);
    CHECK(totals.exchanges > 0);
}

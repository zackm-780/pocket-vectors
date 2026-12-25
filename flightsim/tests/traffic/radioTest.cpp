// A7: the radio: the words, the queue, and both on a working airport (RadioWatch and Radio over a
// real AirportFlow) and inside the simulation.

#include <doctest/doctest.h>

#include <chrono>
#include <cstring>
#include <filesystem>
#include <map>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "SimFixture.h"
#include "core/FlatTerrain.h"
#include "hud/StrokeFont.h"
#include "traffic/AirportOps.h"
#include "traffic/RadioQueue.h"
#include "traffic/allocCounter.h"
#include "traffic/trafficFixture.h"

using namespace fsim;
using namespace fsim::traffic;
using namespace fsim::traffic::test;

namespace {

// ---- the words ----------------------------------------------------------------------------------

constexpr RadioCallKind kind(int i) {
    return static_cast<RadioCallKind>(i);
}

RadioFacts facts(RadioCallKind k, const char* station, const char* callSign, const char* runway) {
    RadioFacts f;
    f.kind = k;
    std::snprintf(f.station, sizeof f.station, "%s", station);
    std::snprintf(f.callSign, sizeof f.callSign, "%s", callSign);
    std::snprintf(f.runway, sizeof f.runway, "%s", runway);
    f.side = -1;
    return f;
}
void say(RadioFacts& f, RadioPlayer player, const char* type) {
    f.player = player;
    std::snprintf(f.playerType, sizeof f.playerType, "%s", type);
}
std::pair<std::string, std::string> rows(const RadioFacts& f) {
    RadioText t;
    radioText(f, t);
    return {t.rows[0].text, t.rows[1].text};
}

// ---- an airport at work -------------------------------------------------------------------------

VectorNavDb oneAirport(bool tower, const char* hours = "24") {
    VectorNavDb db;
    db.add("KAAA", at(0, 0), tower ? AirportType::Large : AirportType::Medium);
    addRunway(db.airports.back(), 90, tower ? 10000.f : 3500.f, true);  // "9" and "27"
    if (tower) db.airports.back().ops = {"ALPHA", hours, "", 0, 0, 0, 0, 0, {}};
    return db;
}

struct Air {
    VectorNavDb db;
    FlatTerrain terrain;
    TrafficSystem system;
    AirportFlow flow;
    Radio radio;
    FieldRunways runways;  // of the first airport
    PlayerView me;
    FlowConditions conditions;
    const Airport* destination = nullptr;
    double t = 0;
    int timeScale = 1;
    bool gpws = false, onFinal = false;
    std::vector<RadioExchange> said;

    explicit Air(VectorNavDb airports) : db(std::move(airports)) {
        runways.build(db.airports[0]);
        conditions.surface = {100, 8};  // runway 9 is in use
        standAt(0, -10);
    }
    // Standing on the ground, looking east.
    void standAt(double eastNm, double northNm) {
        me = flying(at(eastNm, northNm), 0, 0, 90).view;
        me.onGround = true;
        me.altAglFt = 0;
    }
    void standOnRunway(double alongM, double rightM) {
        const LatLon p = runways.at(0, alongM, rightM);
        me.latDeg = p.latDeg;
        me.lonDeg = p.lonDeg;
    }
    RadioConditions radioConditions() const {
        return {conditions.surface, conditions.startUtc, &db, "c172p"};
    }
    void start(RadioChatter chatter, std::uint32_t seed = 1, int arrivals = 3) {
        const FlowRequest request{"KAAA", "9", arrivals};
        system.configure({TrafficDensity::Normal, {}, {}}, db, terrain, shippedTypes());
        system.reset(me, seed, t);
        flow.configure(TrafficDensity::Normal, conditions, arrivals > 0 ? &request : nullptr, db,
                       terrain);
        flow.reset(system, {me, t, 1, destination}, seed);
        radio.setChatter(chatter);
        radio.reset(radioConditions());
    }
    void flowTick() {
        t += kTrafficTickS;
        flow.tick(system, {me, t, 1, destination});
        system.tick(me, t);
    }
    void tick() {
        flowTick();
        const unsigned was = radio.count();
        radio.tick(system, flow, {me, t, timeScale, gpws, onFinal});
        if (radio.count() != was) said.push_back(radio.log(0));
    }
    void run(double seconds) {
        for (long i = std::lround(seconds / kTrafficTickS); i > 0; --i) tick();
    }
    const TrafficAircraft* aircraft(std::uint32_t id) const {
        const int slot = system.slotOf(id);
        return slot < 0 ? nullptr : &system.aircraft()[static_cast<std::size_t>(slot)];
    }
    double nmFromMe(const TrafficPose& p) const {
        return nmBetween(me.latDeg, me.lonDeg, p.latDeg, p.lonDeg);
    }
};

std::set<RadioCallKind> kindsOf(const std::vector<RadioExchange>& said) {
    std::set<RadioCallKind> out;
    for (const RadioExchange& e : said) out.insert(e.call.kind);
    return out;
}

// What one look from outside can tell about a call at the moment it is shown.
void checkShown(const Air& air, const RadioExchange& e) {
    const TrafficAircraft* a = air.aircraft(e.call.aircraftId);
    REQUIRE(a != nullptr);
    const RunwayPos p = air.runways.position(e.call.runway, a->cur.latDeg, a->cur.lonDeg);
    CAPTURE(e.text.rows[0].text);
    CAPTURE(e.text.rows[1].text);
    CAPTURE(e.startS);
    CAPTURE(p.alongM);
    CAPTURE(p.rightM);
    switch (e.call.kind) {
    case RadioCallKind::OnFinal:
    case RadioCallKind::Final:
        CHECK_FALSE(a->cur.onGround);
        CHECK(p.alongM < 0);
        CHECK(std::fabs(p.rightM) < 0.1 * -p.alongM + 60);
        break;
    case RadioCallKind::ClearOfRunway:
        CHECK(a->cur.onGround);
        CHECK(std::fabs(p.rightM) > air.runways[e.call.runway].halfWidthM);
        break;
    case RadioCallKind::TakingRunway:
    case RadioCallKind::ClearedForTakeoff: CHECK(a->cur.onGround); break;
    case RadioCallKind::Downwind:
    case RadioCallKind::Base:
    case RadioCallKind::EnteringPattern:
        CHECK_FALSE(a->cur.onGround);
        CHECK(e.facts.side == (p.rightM < 0 ? -1 : 1));
        break;
    default: break;
    }
}

// The approaches of one aircraft, counted from outside: a new one begins when it touches down,
// leaves the ground, climbs away, goes around, breaks off or lines up.
struct Approaches {
    int number = 0;
    bool started = false, onGround = false, climbing = false;
    FlowPhase phase = FlowPhase::Approach;
    int goArounds = 0;

    void look(const FlowAircraft& f, const TrafficPose& p) {
        const bool up = !p.onGround && p.vsFpm > 300;
        const bool turned =
            f.phase != phase && (f.phase == FlowPhase::Outbound || f.phase == FlowPhase::LiningUp ||
                                 f.phase == FlowPhase::Approach);
        if (started &&
            (p.onGround != onGround || (up && !climbing) || turned || f.goArounds != goArounds))
            ++number;
        started = true;
        onGround = p.onGround;
        climbing = up;
        phase = f.phase;
        goArounds = f.goArounds;
    }
};

// What was said kept to the limits.
void checkLimits(const std::vector<RadioExchange>& said) {
    for (std::size_t i = 0; i < said.size(); ++i) {
        const RadioExchange& e = said[i];
        CHECK(e.startS - e.call.eventS <= kRadioMaxAgeS + 0.01);
        if (i > 0) CHECK(e.startS - said[i - 1].startS >= said[i - 1].talkS + 3.99);
        if (i >= kRadioPerMinute) CHECK(e.startS - said[i - kRadioPerMinute].startS >= 59.99);
        for (std::size_t j = 0; j < i; ++j)
            if (said[j].call.aircraftId == e.call.aircraftId)
                CHECK(e.startS - said[j].startS >= kRadioAircraftGapS - 0.01);
    }
}

// The way the book has for an aircraft still to fly to the threshold.
double bookedNm(const Air& air, std::uint32_t id) {
    const FlowAircraft* f = air.flow.find(id);
    const BookEntry* e = f ? air.flow.book(f->field).find(f->bookId) : nullptr;
    return e ? e->distNm : 0;
}

// On the centerline before the threshold of runway 9 and flying along it.
bool onFinalOf9(const Air& air, const TrafficPose& p) {
    const RunwayPos at = air.runways.position(0, p.latDeg, p.lonDeg);
    return at.alongM < 0 && std::fabs(at.rightM) < 200 &&
           std::fabs(wrapPi(p.trackTrueRad - air.runways[0].courseTrueRad)) < degToRad(10);
}

bool saysFinal(RadioCallKind k) {
    return k == RadioCallKind::OnFinal || k == RadioCallKind::Final ||
           k == RadioCallKind::ClearedToLand;
}

// ---- the queue ----------------------------------------------------------------------------------

RadioCall callOf(std::uint32_t aircraft, std::uint32_t serial = 0) {
    RadioCall c;
    c.aircraftId = aircraft;
    c.serial = serial ? serial : aircraft;
    return c;
}
const auto yes = [](const RadioCall&) { return true; };

unsigned dropped(const RadioQueue& q, RadioDrop why) {
    return q.counts().dropped[static_cast<std::size_t>(why)];
}

}  // namespace

// ---- the words ----------------------------------------------------------------------------------

TEST_CASE("radio: runway idents, call signs and winds in the text") {
    for (const char* runway : {"28R", "9", "31", "13L", "36"}) {
        const RadioFacts f = facts(RadioCallKind::Base, "NORTH BEND", "N415BX", runway);
        CHECK(rows(f).second == "LEFT BASE " + std::string(runway) + ", NORTH BEND");
    }
    for (const char* sign : {"ALASKA 452", "SKYHAWK 52B", "N415BX", "FRONTIER FLIGHT 4999"}) {
        const RadioFacts f = facts(RadioCallKind::Downwind, "NORTH BEND", sign, "31");
        CHECK(rows(f).first == "NORTH BEND TRAFFIC, " + std::string(sign));
    }
    struct Wind {
        float fromTrueDeg, kt, magVarDeg;
        const char* text;
    };
    for (const Wind w :
         {Wind{270, 0, 0, "CALM"}, Wind{270, 0.4f, 0, "CALM"}, Wind{3, 8, 0, "360/8"},
          Wind{354, 8, 0, "350/8"}, Wind{355, 8, 0, "360/8"}, Wind{100, 7.4f, 15, "090/7"},
          Wind{99, 7.5f, 15, "080/8"}, Wind{350, 12, -15, "010/12"}}) {
        CAPTURE(w.fromTrueDeg);
        CAPTURE(w.kt);
        RadioFacts f = facts(RadioCallKind::ClearedToLand, "EUG", "N1", "9");
        radioWind({w.fromTrueDeg, w.kt}, w.magVarDeg, f.windFromMagDeg, f.windKt);
        CHECK(rows(f).first == "EUG TOWER: N1, 9 CLEARED TO LAND, WIND " + std::string(w.text));
    }
}

TEST_CASE("radio: the words of every call") {
    const auto tower = [](RadioCallKind k) { return facts(k, "PORTLAND", "ALASKA 452", "28R"); };
    const auto self = [](RadioCallKind k) { return facts(k, "NORTH BEND", "SKYHAWK 52B", "31"); };
    const auto check = [](const RadioFacts& f, const char* first, const char* second) {
        const auto r = rows(f);
        CHECK(r.first == first);
        CHECK(r.second == second);
    };
    RadioFacts f = tower(RadioCallKind::OnFinal);
    check(f, "PORTLAND TOWER, ALASKA 452, FINAL 28R", "");
    f.miles = 6;
    check(f, "PORTLAND TOWER, ALASKA 452, 6 MILE FINAL 28R", "");
    f.ils = true;
    check(f, "PORTLAND TOWER, ALASKA 452, ILS 28R", "");
    check(facts(RadioCallKind::OnFinal, "SOUTHWEST OREGON", "FRONTIER FLIGHT 4999", "28R"),
          "SOUTHWEST OREGON TOWER, FRONTIER FLIGHT 4999", "FINAL 28R");

    f = tower(RadioCallKind::ClearedToLand);
    f.number = 1;
    f.windFromMagDeg = 280;
    f.windKt = 8;
    check(f, "TOWER: ALASKA 452, 28R CLEARED TO LAND, WIND 280/8",
          "CLEARED TO LAND 28R, ALASKA 452");
    f.number = 2;  // the runway goes before the wind: the read back has it
    check(f, "ALASKA 452, NUMBER 2, CLEARED TO LAND, WIND 280/8",
          "CLEARED TO LAND 28R, ALASKA 452");
    f.number = 0;
    f.option = true;
    check(f, "ALASKA 452, 28R CLEARED FOR THE OPTION, WIND 280/8",
          "CLEARED OPTION 28R, ALASKA 452");
    f.number = 2;  // no room for the wind
    check(f, "ALASKA 452, NUMBER 2, 28R CLEARED FOR THE OPTION", "CLEARED OPTION 28R, ALASKA 452");
    f.callSign[2] = 0;  // "AL"
    check(f, "AL, NUMBER 2, CLEARED FOR THE OPTION, WIND 280/8", "CLEARED OPTION 28R, AL");

    for (const char* station : {"EUG", "PORTLAND", "NORTH BEND", "SOUTHWEST OREGON"}) {
        CAPTURE(station);
        RadioFacts land = facts(RadioCallKind::ClearedToLand, station, "ALASKA 452", "28R");
        land.number = 2;
        land.windFromMagDeg = 360;
        land.windKt = 45;
        CHECK(rows(land).first == "ALASKA 452, NUMBER 2, CLEARED TO LAND, WIND 360/45");
    }

    f = tower(RadioCallKind::LineUpAndWait);
    check(f, "PORTLAND TOWER: ALASKA 452, 28R LINE UP AND WAIT",
          "LINE UP AND WAIT 28R, ALASKA 452");
    say(f, RadioPlayer::OnFinal, "SKYHAWK");
    check(f, "ALASKA 452, 28R LINE UP AND WAIT, SKYHAWK ON FINAL",
          "LINE UP AND WAIT 28R, ALASKA 452");
    check(tower(RadioCallKind::ClearedForTakeoff), "TOWER: ALASKA 452, 28R CLEARED FOR TAKEOFF",
          "CLEARED FOR TAKEOFF 28R, ALASKA 452");
    f = tower(RadioCallKind::GoAround);
    check(f, "PORTLAND TOWER: ALASKA 452, GO AROUND", "GOING AROUND, ALASKA 452");
    say(f, RadioPlayer::OnRunway, "SKYHAWK");
    check(f, "TOWER: ALASKA 452, GO AROUND, SKYHAWK ON RUNWAY", "GOING AROUND, ALASKA 452");
    check(tower(RadioCallKind::ExitRunway), "PORTLAND TOWER: ALASKA 452, EXIT 28R WHEN ABLE",
          "EXITING 28R, ALASKA 452");

    const char* who = "NORTH BEND TRAFFIC, SKYHAWK 52B";
    check(self(RadioCallKind::EnteringPattern), who, "ENTERING LEFT DOWNWIND 31, NORTH BEND");
    f = self(RadioCallKind::Downwind);
    f.side = 1;
    check(f, who, "RIGHT DOWNWIND 31, NORTH BEND");
    check(self(RadioCallKind::Base), who, "LEFT BASE 31, NORTH BEND");
    f = self(RadioCallKind::Final);
    check(f, who, "FINAL 31, NORTH BEND");
    f.miles = 8;
    check(f, who, "8 MILE FINAL 31, NORTH BEND");
    check(self(RadioCallKind::ClearOfRunway), who, "CLEAR OF 31, NORTH BEND");
    check(self(RadioCallKind::TakingRunway), who, "TAKING RUNWAY 31, NORTH BEND");
    f = self(RadioCallKind::GoingAround);
    say(f, RadioPlayer::OnRunway, "SKYHAWK");
    check(f, who, "GOING AROUND 31, SKYHAWK ON RUNWAY, NORTH BEND");
}

TEST_CASE("radio: every call fits with the longest names") {
    const char* station = "SOUTHWEST OREGON";
    for (const char* sign : {"SOUTHERN AIRWAYS 999999", "FRONTIER FLIGHT 4999"}) {
        for (int k = 0; k < kRadioCallKinds; ++k) {
            // A9's kinds have the player's call sign and fewer rows: towerWordsTest.cpp.
            if (playerSays(kind(k)) || towerToPlayer(kind(k))) continue;
            for (const RadioPlayer player :
                 {RadioPlayer::NotSaid, RadioPlayer::OnFinal, RadioPlayer::OnRunway}) {
                for (const bool option : {false, true}) {
                    RadioFacts f = facts(kind(k), station, sign, "28R");
                    f.side = 1;
                    f.miles = 8;
                    f.number = 12;
                    f.option = option;
                    f.windFromMagDeg = 360;
                    f.windKt = 45;
                    say(f, player, "TWIN CESSNA");
                    RadioText t;
                    radioText(f, t);
                    CAPTURE(radioCallKindName(f.kind));
                    CAPTURE(t.rows[0].text);
                    CAPTURE(t.rows[1].text);
                    std::string all;
                    for (const RadioText::Row& row : t.rows) {
                        const std::string text = row.text;
                        CHECK(text.size() <= kRadioRowChars);
                        all += text + " | ";
                        for (const char* c = row.text; *c != 0;)
                            CHECK(StrokeFont::hasGlyph(StrokeFont::decodeUtf8(c)));
                        if (row.stationLen == 0) continue;
                        const std::string marked =
                            text.substr(static_cast<std::size_t>(row.stationAt),
                                        static_cast<std::size_t>(row.stationLen));
                        const bool named = marked == "TOWER" || marked == station ||
                                           marked == std::string(station) + " TOWER" ||
                                           marked == std::string(station) + " TRAFFIC";
                        CHECK_MESSAGE(named, marked);
                    }
                    CHECK(t.rows[0].text[0] != 0);
                    CHECK((t.rows[1].text[0] != 0) ==
                          (f.kind != RadioCallKind::OnFinal || std::string(sign).size() > 18));
                    CHECK(all.find(sign) != std::string::npos);
                    // "GO AROUND" names no runway.
                    if (f.kind != RadioCallKind::GoAround)
                        CHECK(all.find("28R") != std::string::npos);
                }
            }
        }
    }
}

TEST_CASE("radio: a station name is cut to sixteen letters") {
    const auto cut = [](std::string_view name) {
        char out[kRadioNameLen];
        radioStationName(name, out);
        return std::string(out);
    };
    Airport a;
    a.name = "Portland-Hillsboro Airport";
    CHECK(cut(radioName(a)) == "HILLSBORO");
    CHECK(cut("Portland/Hillsboro") == "HILLSBORO");
    CHECK(cut("SOUTHWEST OREGON") == "SOUTHWEST OREGON");
    CHECK(cut("  North - Bend ") == "NORTH BEND");
    CHECK(cut("ABCDEFGHIJKLMNOPQRSTUVWXYZABCD") == "ABCDEFGHIJKLMNOP");
    CHECK(cut("FIELD ABCDEFGHIJKLMNOPQRSTUVWXYZ") == "ABCDEFGHIJKLMNOP");
    CHECK(cut("") == "");
}

TEST_CASE("radio: every aircraft of the game has a name others call it") {
    const Paths paths = Paths::resolve({});
    int profiles = 0;
    for (const auto& entry : std::filesystem::directory_iterator(paths.asset("assets/aircraft"))) {
        if (entry.path().extension() != ".ini") continue;
        ++profiles;
        const std::string id = entry.path().stem().string();
        std::string upper = id;
        for (char& c : upper) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
        char name[kRadioTypeLen];
        radioTypeName(id, name);
        CAPTURE(id);
        CHECK(std::string(name) != upper.substr(0, kRadioTypeLen - 1));
    }
    CHECK(profiles >= 10);
    char name[kRadioTypeLen];
    radioTypeName("C172P", name);
    CHECK(std::string(name) == "SKYHAWK");
    radioTypeName("some-new-glider", name);
    CHECK(std::string(name) == "SOME-NEW-GLI");
}

TEST_CASE("radio: the setting's names") {
    for (const RadioChatter c : {RadioChatter::Full, RadioChatter::Key, RadioChatter::Off}) {
        RadioChatter out = RadioChatter::Full;
        CHECK(parseRadioChatter(radioChatterName(c), out));
        CHECK(out == c);
    }
    RadioChatter out = RadioChatter::Key;
    CHECK_FALSE(parseRadioChatter("loud", out));
    CHECK(out == RadioChatter::Key);
}

// ---- the queue ----------------------------------------------------------------------------------

TEST_CASE("radio: the queue says the most important first, then the oldest") {
    RadioQueue q;
    q.add(callOf(1), 2, 0.0);
    q.add(callOf(2), 1, 0.1);
    q.add(callOf(3), 1, 0.2);
    std::vector<std::uint32_t> order;
    RadioCall out;
    for (double t = 0.3; t < 9; t += 0.1) {
        if (!q.next(t, false, yes, out)) continue;
        order.push_back(out.aircraftId);
        q.begin(out, t, 0);
    }
    CHECK(order == std::vector<std::uint32_t>{2, 3, 1});
}

TEST_CASE("radio: three calls wait, and the least important goes") {
    RadioQueue q;
    q.add(callOf(1), 1, 0);
    q.add(callOf(2), 2, 1);
    q.add(callOf(3), 2, 2);
    q.add(callOf(4), 2, 3);  // among equals the oldest goes: 2
    CHECK(q.waiting() == 3);
    CHECK(dropped(q, RadioDrop::Full) == 1);
    q.add(callOf(5), 0, 4);  // 3 goes
    q.add(callOf(6), 2, 5);  // 4 goes: it is as unimportant, and older
    q.add(callOf(7), 1, 6);  // 6 goes
    q.add(callOf(8), 2, 7);  // the new one is the least important
    CHECK(dropped(q, RadioDrop::Full) == 5);
    std::vector<std::uint32_t> left;
    RadioCall out;
    while (q.next(8, false, yes, out)) left.push_back(out.aircraftId);
    CHECK(left == std::vector<std::uint32_t>{5, 1, 7});
}

TEST_CASE("radio: the queue's limits") {
    RadioQueue q;
    RadioCall out;
    SUBCASE("a call is too old after 10 s") {
        q.add(callOf(1), 0, 0);
        CHECK(q.next(10.0, false, yes, out));
        q.add(callOf(2), 0, 10);
        CHECK_FALSE(q.next(20.1, false, yes, out));
        CHECK(dropped(q, RadioDrop::Old) == 1);
    }
    SUBCASE("4 s after the talk has ended") {
        q.add(callOf(1), 0, 0);
        REQUIRE(q.next(0, false, yes, out));
        q.begin(out, 0, 3);
        q.add(callOf(2), 0, 0);
        CHECK_FALSE(q.next(6.9, false, yes, out));
        CHECK(q.next(7.0, false, yes, out));
    }
    SUBCASE("5 in any 60 s") {
        for (std::uint32_t i = 1; i <= 5; ++i) {
            q.add(callOf(i), 0, 8.0 * i);
            REQUIRE(q.next(8.0 * i, false, yes, out));
            q.begin(out, 8.0 * i, 1);
        }
        q.add(callOf(6), 0, 60);
        CHECK_FALSE(q.next(67.9, false, yes, out));
        CHECK(q.next(68.0, false, yes, out));
    }
    SUBCASE("20 s between two about one aircraft") {
        q.add(callOf(1, 1), 0, 0);
        REQUIRE(q.next(0, false, yes, out));
        q.begin(out, 0, 1);
        q.add(callOf(1, 2), 0, 12);
        q.add(callOf(2, 3), 2, 12);
        REQUIRE(q.next(12, false, yes, out));
        CHECK(out.aircraftId == 2);
        q.begin(out, 12, 1);
        CHECK_FALSE(q.next(19.9, false, yes, out));
        REQUIRE(q.next(20, false, yes, out));
        CHECK(out.serial == 2);
    }
    SUBCASE("newer of the same aircraft replaces older") {
        q.add(callOf(1, 1), 0, 0);
        q.add(callOf(1, 2), 0, 1);
        CHECK(q.waiting() == 1);
        CHECK(dropped(q, RadioDrop::Newer) == 1);
        REQUIRE(q.next(1, false, yes, out));
        CHECK(out.serial == 2);
    }
    SUBCASE("silence keeps a call waiting, and it is counted when that was too long") {
        q.add(callOf(1), 0, 0);
        CHECK_FALSE(q.next(5, true, yes, out));
        CHECK(q.waiting() == 1);
        CHECK_FALSE(q.next(10.1, true, yes, out));
        CHECK(dropped(q, RadioDrop::Silenced) == 1);
        CHECK(dropped(q, RadioDrop::Old) == 0);
    }
    SUBCASE("what is no longer true at its turn is dropped, and the next one asked") {
        q.add(callOf(1), 0, 0);
        q.add(callOf(2), 1, 0);
        REQUIRE(q.next(1, false, [](const RadioCall& c) { return c.aircraftId != 1; }, out));
        CHECK(out.aircraftId == 2);
        CHECK(dropped(q, RadioDrop::Untrue) == 1);
        CHECK(q.waiting() == 0);
    }
    SUBCASE("drop all") {
        q.add(callOf(1), 0, 0);
        q.add(callOf(2), 0, 0);
        q.dropAll(RadioDrop::OtherField);
        CHECK(q.waiting() == 0);
        CHECK(dropped(q, RadioDrop::OtherField) == 2);
        CHECK(q.counts().droppedCount() == 2);
        CHECK(std::string(radioDropName(RadioDrop::OtherField)) == "other field");
        q.clear();
        CHECK(q.counts().droppedCount() == 0);
    }
}

// ---- on a working airport -----------------------------------------------------------------------

TEST_CASE("radio: pilots at an untowered field announce themselves") {
    std::set<RadioCallKind> all;
    int inOrder = 0;
    unsigned said = 0;
    for (std::uint32_t seed = 1; seed <= 3; ++seed) {
        Air air(oneAirport(false));
        air.standAt(0, -5);  // near enough for arrivals by the 45 to the downwind to appear
        air.start(RadioChatter::Full, seed);
        std::map<std::uint32_t, std::vector<RadioCallKind>> of;
        for (int i = 0; i < 18000; ++i) {
            const unsigned was = air.radio.count();
            air.tick();
            if (air.radio.count() == was) continue;
            checkShown(air, air.radio.log(0));
            of[air.radio.log(0).call.aircraftId].push_back(air.radio.log(0).call.kind);
        }
        for (const auto& [id, kinds] : of) {
            for (std::size_t i = 2; i < kinds.size(); ++i)
                inOrder += kinds[i - 2] == RadioCallKind::Downwind &&
                           kinds[i - 1] == RadioCallKind::Base && kinds[i] == RadioCallKind::Final;
        }
        for (const RadioExchange& e : air.said) CHECK_FALSE(withTower(e.call.kind));
        const std::set<RadioCallKind> kinds = kindsOf(air.said);
        all.insert(kinds.begin(), kinds.end());
        said += air.radio.count();
        MESSAGE("seed ", seed, ": ", air.radio.count(), " said, ",
                air.radio.counts().droppedCount(), " dropped");
    }
    for (const RadioCallKind k :
         {RadioCallKind::EnteringPattern, RadioCallKind::Downwind, RadioCallKind::Base,
          RadioCallKind::Final, RadioCallKind::ClearOfRunway, RadioCallKind::TakingRunway}) {
        CAPTURE(std::string(radioCallKindName(k)));
        CHECK(all.count(k) == 1);
    }
    CHECK(inOrder > 0);
    CHECK(said > 30);
}

TEST_CASE("radio: an open tower is called and clears") {
    std::set<RadioCallKind> all;
    for (std::uint32_t seed = 1; seed <= 3; ++seed) {
        Air air(oneAirport(true));
        air.start(RadioChatter::Full, seed);
        for (int i = 0; i < 18000; ++i) {
            const unsigned was = air.radio.count();
            air.tick();
            if (air.radio.count() != was) checkShown(air, air.radio.log(0));
        }
        for (const RadioExchange& e : air.said) CHECK(withTower(e.call.kind));
        const std::set<RadioCallKind> kinds = kindsOf(air.said);
        all.insert(kinds.begin(), kinds.end());
        MESSAGE("seed ", seed, ": ", air.radio.count(), " said, ",
                air.radio.counts().droppedCount(), " dropped");
    }
    for (const RadioCallKind k : {RadioCallKind::OnFinal, RadioCallKind::ClearedToLand,
                                  RadioCallKind::ClearedForTakeoff, RadioCallKind::ExitRunway}) {
        CAPTURE(radioCallKindName(k));
        CHECK(all.count(k) == 1);
    }
}

TEST_CASE("radio: never more often than the limits, and never one event twice") {
    for (const bool tower : {false, true}) {
        for (std::uint32_t seed = 1; seed <= 3; ++seed) {
            CAPTURE(tower);
            CAPTURE(seed);
            Air air(oneAirport(tower));
            air.standAt(0, -5);
            air.start(RadioChatter::Full, seed);
            RadioWatch watch;  // every call that is made, not only those there is time for
            watch.configure(air.radioConditions());
            RadioWatch::Calls calls;
            std::map<std::uint32_t, Approaches> of;
            std::map<std::tuple<std::uint32_t, int, RadioCallKind>, std::vector<double>> made;
            for (int i = 0; i < 18000; ++i) {
                air.tick();
                for (int k = 0; k < kMaxTraffic; ++k) {
                    const FlowAircraft& f = air.flow.aircraft(k);
                    const TrafficAircraft& a = air.system.aircraft()[static_cast<std::size_t>(k)];
                    if (f.id != 0) of[f.id].look(f, a.cur);
                }
                const int n = watch.update({air.system, air.flow, air.me, air.t}, calls);
                for (int k = 0; k < n; ++k) {
                    const RadioCall& c = calls[static_cast<std::size_t>(k)];
                    const TrafficPose& p = air.aircraft(c.aircraftId)->cur;
                    const double alongM = air.runways.position(c.runway, p.latDeg, p.lonDeg).alongM;
                    made[{c.aircraftId, of[c.aircraftId].number, c.kind}].push_back(mToNm(-alongM));
                }
            }
            REQUIRE(made.size() > 20);
            for (const auto& [event, toGoNm] : made) {
                const auto& [id, approach, k] = event;
                CAPTURE(id);
                CAPTURE(approach);
                CAPTURE(std::string(radioCallKindName(k)));
                // A straight-in at an untowered field: once far out, once close in.
                if (k == RadioCallKind::Final && toGoNm.size() == 2) {
                    CHECK(toGoNm[0] > 3.5);
                    CHECK(toGoNm[1] <= 3.0);
                } else {
                    CHECK(toGoNm.size() == 1);
                }
            }

            REQUIRE(air.said.size() > 20);
            CHECK(air.radio.counts().said == air.said.size());
            checkLimits(air.said);
        }
    }
}

// An arrival that breaks off high up goes round in the same phase and is not counted. Seen from
// outside: a straight-in that was on final is on the downwind, without ever having left Approach.
TEST_CASE("radio: an arrival found already on final is cleared, and only once") {
    Air air(oneAirport(true));
    air.start(RadioChatter::Full);  // the first of the arrivals is 4 NM out
    RadioWatch watch;
    watch.configure(air.radioConditions());
    RadioWatch::Calls calls;
    std::vector<std::pair<std::uint32_t, RadioCall>> made;
    for (int i = 0; i < 3000; ++i) {
        air.tick();
        const int n = watch.update({air.system, air.flow, air.me, air.t}, calls);
        for (int k = 0; k < n; ++k) {
            const RadioCall& c = calls[static_cast<std::size_t>(k)];
            made.push_back({c.aircraftId, c});
        }
    }
    REQUIRE_FALSE(made.empty());
    const RadioCall first = made.front().second;
    CHECK(first.kind == RadioCallKind::ClearedToLand);
    CHECK(first.eventS < 1.5);
    CHECK(std::count_if(made.begin(), made.end(), [&](const auto& m) {
              return m.first == first.aircraftId && m.second.kind == RadioCallKind::ClearedToLand;
          }) == 1);
    CHECK(std::count_if(air.said.begin(), air.said.end(), [&](const RadioExchange& e) {
              return e.call.aircraftId == first.aircraftId &&
                     e.call.kind == RadioCallKind::ClearedToLand;
          }) == 1);
}

// A clearance comes 5 NM from the threshold, more than that from a player beside the field.
TEST_CASE("radio: key says the clearance once the aircraft is near") {
    Air air(oneAirport(true));
    air.standAt(0, 0.3);
    air.start(RadioChatter::Key);
    std::map<std::uint32_t, int> cleared;
    double farthestNm = 0;
    for (int i = 0; i < 4000; ++i) {
        const std::size_t was = air.said.size();
        air.tick();
        if (air.said.size() == was || air.said.back().call.kind != RadioCallKind::ClearedToLand)
            continue;
        const std::uint32_t id = air.said.back().call.aircraftId;
        ++cleared[id];
        farthestNm = std::max(farthestNm, air.nmFromMe(air.aircraft(id)->cur));
    }
    CHECK(cleared.size() == 3);
    for (const auto& [id, times] : cleared) CHECK(times == 1);
    CHECK(farthestNm <= kRadioNearNm);
    CHECK(farthestNm > kRadioNearNm - 0.5);  // as soon as it was near
    checkLimits(air.said);
}

// The player arrives under an arrival that is cleared, and leaves again. Sent another way high up, that one
// keeps its phase and its count of go-arounds, and for a while its line.
TEST_CASE("radio: an arrival turned away high up is told to go around, and no more of that final") {
    for (std::uint32_t seed = 1; seed <= 2; ++seed) {
        CAPTURE(seed);
        Air air(oneAirport(true));
        air.start(RadioChatter::Off, seed, 3);
        RadioWatch watch, late;  // late: one that first looks when it has just been turned away
        watch.configure(air.radioConditions());
        late.configure(air.radioConditions());
        RadioWatch::Calls calls;
        const PlayerView away = air.me;
        RadioCall cleared;
        double wasNm = 0, turnedS = -1;
        std::vector<RadioCallKind> after;
        int clearedAgain = 0;
        bool leftIt = false;  // the final it was turned away from
        for (int i = 0; i < 6000; ++i) {
            if (i == 200) air.me = flying(air.runways.at(0, -nmToM(3.5), 0), 900, 0, 90).view;
            if (i == 260) air.me = away;
            air.flowTick();
            const RadioScene scene{air.system, air.flow, air.me, air.t};
            int n = watch.update(scene, calls);
            for (int k = 0; k < n; ++k) {
                const RadioCall& c = calls[static_cast<std::size_t>(k)];
                if (c.kind == RadioCallKind::ClearedToLand && !cleared.aircraftId) cleared = c;
            }
            if (!cleared.aircraftId) continue;
            const std::uint32_t id = cleared.aircraftId;
            const bool jumped = turnedS < 0 && i > 200 && bookedNm(air, id) > wasNm + 2;
            wasNm = bookedNm(air, id);
            if (jumped) {
                turnedS = air.t;
                REQUIRE(onFinalOf9(air, air.aircraft(id)->cur));  // nothing to see yet
                CHECK(air.flow.find(id)->phase == FlowPhase::Approach);
                CHECK(air.flow.find(id)->goArounds == 0);
                CHECK_FALSE(watch.stillTrue(cleared, scene));
            }
            if (turnedS < 0 || !air.aircraft(id)) continue;
            leftIt = leftIt || !onFinalOf9(air, air.aircraft(id)->cur);
            if (leftIt) {
                for (int k = 0; k < n; ++k)
                    clearedAgain +=
                        calls[static_cast<std::size_t>(k)].aircraftId == id &&
                        calls[static_cast<std::size_t>(k)].kind == RadioCallKind::ClearedToLand;
                continue;
            }
            for (int k = 0; k < n; ++k)
                if (calls[static_cast<std::size_t>(k)].aircraftId == id)
                    after.push_back(calls[static_cast<std::size_t>(k)].kind);
            n = late.update(scene, calls);
            for (int k = 0; k < n; ++k)
                if (calls[static_cast<std::size_t>(k)].aircraftId == id)
                    CHECK_FALSE(saysFinal(calls[static_cast<std::size_t>(k)].kind));
        }
        REQUIRE(turnedS > 0);
        CHECK(after == std::vector<RadioCallKind>{RadioCallKind::GoAround});
        CHECK(clearedAgain == 1);  // on the next circuit
    }
}

// Low down it first gives way to the player, turns off the final, and only then is sent away.
TEST_CASE("radio: a cleared aircraft that gave way off the final is told to go around") {
    for (const bool told : {false, true}) {
        CAPTURE(told);
        Air air(oneAirport(true));
        air.start(RadioChatter::Off, 1, 1);
        RadioWatch watch;
        watch.configure(air.radioConditions());
        RadioWatch::Calls calls;
        std::uint32_t id = 0;
        bool arrived = false, outbound = false;
        int goArounds = 0;
        for (int i = 0; i < 1500; ++i) {
            air.flowTick();
            const int n = watch.update({air.system, air.flow, air.me, air.t}, calls);
            for (int k = 0; k < n; ++k) {
                const RadioCall& c = calls[static_cast<std::size_t>(k)];
                if (c.kind == RadioCallKind::ClearedToLand && !id) {
                    id = c.aircraftId;
                    if (told) watch.said(c);
                }
                goArounds += c.aircraftId == id && c.kind == RadioCallKind::GoAround;
            }
            if (!id || outbound) continue;
            const TrafficPose& p = air.aircraft(id)->cur;
            if (!arrived && air.runways.position(0, p.latDeg, p.lonDeg).alongM > -nmToM(1.6)) {
                arrived = true;  // the player, low in front of it
                air.me = flying(air.runways.at(0, -nmToM(0.8), 0), 300, 0, 90).view;
            }
            outbound = air.flow.find(id)->phase == FlowPhase::Outbound;
            if (outbound)  // by now it points well off the runway
                REQUIRE(std::fabs(wrapPi(p.trackTrueRad - air.runways[0].courseTrueRad)) >
                        degToRad(18));
        }
        REQUIRE(outbound);
        CHECK(goArounds == 1);
    }
}

// Turned away, one may step aside and fly along beside the final: still the same break-off.
TEST_CASE("radio: a side-step after a break-off is not another") {
    Air air(oneAirport(false));
    air.start(RadioChatter::Off, 1, 3);
    air.me = flying(air.runways.at(0, -nmToM(1), 0), 900, 0, 90).view;
    RadioWatch watch;
    watch.configure(air.radioConditions());
    RadioWatch::Calls calls;
    std::map<std::uint32_t, int> goingAround;
    for (int i = 0; i < 2700; ++i) {
        air.flowTick();
        const int n = watch.update({air.system, air.flow, air.me, air.t}, calls);
        for (int k = 0; k < n; ++k)
            if (calls[static_cast<std::size_t>(k)].kind == RadioCallKind::GoingAround)
                ++goingAround[calls[static_cast<std::size_t>(k)].aircraftId];
    }
    REQUIRE(goingAround.size() >= 2);
    for (const auto& [id, times] : goingAround) {
        CAPTURE(id);
        CHECK(times == 1);
    }
}

TEST_CASE("radio: no clearance while one turned away is still on the final ahead") {
    for (std::uint32_t seed = 1; seed <= 2; ++seed) {
        CAPTURE(seed);
        Air air(oneAirport(true));
        air.start(RadioChatter::Off, seed, 3);
        const PlayerView away = air.me;
        air.me = flying(air.runways.at(0, -nmToM(3.5), 0), 900, 0, 90).view;
        RadioWatch watch;
        watch.configure(air.radioConditions());
        RadioWatch::Calls calls;
        std::map<std::uint32_t, double> booked;
        std::set<std::uint32_t> turned;
        int waited = 0, clearedAfter = 0;
        bool watching = false;  // from when one turned away is near in on final
        for (int i = 0; i < 3000; ++i) {
            air.flowTick();
            // The player leaves once the first has been turned away.
            for (const TrafficAircraft& a : air.system.aircraft()) {
                if (!a.id) continue;
                const double nm = bookedNm(air, a.id);
                if (booked.count(a.id) && nm > booked[a.id] + 2) turned.insert(a.id);
                booked[a.id] = nm;
            }
            if (!turned.empty()) air.me = away;
            // The turned one over the final nearest to the threshold, turning off it or not.
            double aheadM = -1e9;
            for (const std::uint32_t id : turned) {
                if (!air.aircraft(id)) continue;
                const TrafficPose& p = air.aircraft(id)->cur;
                const RunwayPos at = air.runways.position(0, p.latDeg, p.lonDeg);
                if (at.alongM < 0 && std::fabs(at.rightM) < 60 - 0.1 * at.alongM)
                    aheadM = std::max(aheadM, at.alongM);
            }
            watching = watching || aheadM > -nmToM(5);
            if (!watching) continue;  // one that was cleared before does not show the wait
            const int n = watch.update({air.system, air.flow, air.me, air.t}, calls);
            for (const TrafficAircraft& a : air.system.aircraft()) {
                const FlowAircraft* f = a.id ? air.flow.find(a.id) : nullptr;
                if (!f || turned.count(a.id) || f->phase != FlowPhase::Approach) continue;
                const double alongM = air.runways.position(0, a.cur.latDeg, a.cur.lonDeg).alongM;
                if (alongM < aheadM && alongM > -nmToM(5) && onFinalOf9(air, a.cur) &&
                    air.flow.book(f->field).mayLand(f->bookId, air.t).yes)
                    ++waited;
            }
            for (int k = 0; k < n; ++k) {
                const RadioCall& c = calls[static_cast<std::size_t>(k)];
                if (c.kind != RadioCallKind::ClearedToLand) continue;
                const TrafficPose& p = air.aircraft(c.aircraftId)->cur;
                CHECK(air.runways.position(0, p.latDeg, p.lonDeg).alongM > aheadM);
                if (!turned.count(c.aircraftId)) ++clearedAfter;
            }
        }
        CHECK(waited > 100);  // ticks the book would have let one behind land
        CHECK(clearedAfter > 0);
    }
}

TEST_CASE("radio: the circuit after a high break-off is called like any other") {
    for (std::uint32_t seed = 1; seed <= 3; ++seed) {
        CAPTURE(seed);
        Air air(oneAirport(false));
        air.start(RadioChatter::Off, seed, 3);  // three on final, straight in
        RadioWatch watch;
        watch.configure(air.radioConditions());
        RadioWatch::Calls calls;
        // The player is on their final, 2.5 NM out, for a minute.
        const PlayerView away = air.me;
        air.me = flying(air.runways.at(0, -nmToM(2.5), 0), 800, 0, 90).view;
        std::set<std::uint32_t> wasOnFinal, wentRound;
        std::map<std::uint32_t, std::vector<RadioCallKind>> round;  // from the downwind call on
        for (int i = 0; i < 9000; ++i) {
            if (i == 600) air.me = away;
            air.flowTick();
            for (int k = 0; k < kMaxTraffic; ++k) {
                const FlowAircraft& f = air.flow.aircraft(k);
                if (f.id == 0 || f.phase != FlowPhase::Approach || f.goArounds > 0) continue;
                const TrafficPose& p = air.system.aircraft()[static_cast<std::size_t>(k)].cur;
                const RunwayPos at = air.runways.position(0, p.latDeg, p.lonDeg);
                const double offRad = wrapPi(p.trackTrueRad - air.runways[0].courseTrueRad);
                if (at.alongM < 0 && std::fabs(at.rightM) < 100 && std::fabs(offRad) < degToRad(10))
                    wasOnFinal.insert(f.id);
                if (wasOnFinal.count(f.id) && std::fabs(at.rightM) > nmToM(0.3) &&
                    std::fabs(wrapPi(offRad - kPi)) < degToRad(20))
                    wentRound.insert(f.id);
            }
            const int n = watch.update({air.system, air.flow, air.me, air.t}, calls);
            for (int k = 0; k < n; ++k) {
                const RadioCall& c = calls[static_cast<std::size_t>(k)];
                if (c.kind == RadioCallKind::Downwind || round.count(c.aircraftId))
                    round[c.aircraftId].push_back(c.kind);
            }
        }
        REQUIRE_FALSE(wentRound.empty());
        for (const std::uint32_t id : wentRound) {
            CAPTURE(id);
            std::vector<RadioCallKind>& said = round[id];
            if (!said.empty() && said.back() == RadioCallKind::ClearOfRunway) said.pop_back();
            CHECK(said == std::vector<RadioCallKind>{RadioCallKind::Downwind, RadioCallKind::Base,
                                                     RadioCallKind::Final});
        }
    }
}

TEST_CASE("radio: a go-around before its turn drops the old call") {
    for (const bool tower : {false, true}) {
        CAPTURE(tower);
        Air air(oneAirport(tower));
        air.start(RadioChatter::Off);
        RadioWatch watch;
        watch.configure(air.radioConditions());
        RadioWatch::Calls calls;
        const RadioCallKind landing = tower ? RadioCallKind::ClearedToLand : RadioCallKind::Final;
        const RadioCallKind away = tower ? RadioCallKind::GoAround : RadioCallKind::GoingAround;
        RadioCall old;
        const auto scene = [&] { return RadioScene{air.system, air.flow, air.me, air.t}; };
        const auto step = [&] {
            air.flowTick();
            return watch.update(scene(), calls);
        };
        for (int i = 0; i < 20000 && old.serial == 0; ++i) {
            const int n = step();
            for (int k = 0; k < n; ++k)
                if (calls[static_cast<std::size_t>(k)].kind == landing)
                    old = calls[static_cast<std::size_t>(k)];
        }
        REQUIRE(old.serial != 0);
        CHECK(watch.stillTrue(old, scene()));
        const int slot = air.system.slotOf(old.aircraftId);
        const int before = air.flow.aircraft(slot).goArounds;
        air.standOnRunway(600, 0);  // the player rolls onto the runway and stays
        bool called = false;
        for (int i = 0; i < 6000 && !called; ++i) {
            const int n = step();
            for (int k = 0; k < n; ++k) {
                const RadioCall& c = calls[static_cast<std::size_t>(k)];
                if (c.aircraftId != old.aircraftId || c.kind != away) continue;
                called = true;
                CHECK(watch.stillTrue(c, scene()));
                RadioFacts f;
                watch.facts(c, scene(), f);
                CHECK(f.player == RadioPlayer::OnRunway);
                CHECK(std::string(f.playerType) == "SKYHAWK");
            }
        }
        CHECK(called);
        // High up it is breaking off, which the flow does not count.
        CHECK(air.flow.aircraft(slot).goArounds >= before);
        RadioQueue q;
        q.add(old, 0, air.t);
        RadioCall out;
        CHECK_FALSE(q.next(
            air.t, false, [&](const RadioCall& c) { return watch.stillTrue(c, scene()); }, out));
        CHECK(dropped(q, RadioDrop::Untrue) == 1);
    }
}

TEST_CASE("radio: the style changes when the tower closes and when it opens") {
    // Local time at 122 W in June is UTC - 7: the tower's hours end and begin at sim time 600 s.
    for (const bool closing : {true, false}) {
        CAPTURE(closing);
        Air air(oneAirport(true, "0700-2100"));
        air.conditions.startUtc = world::UtcTime{2026, 6, 21, closing ? 3 : 13, 50, 0};
        air.start(RadioChatter::Full);
        air.run(1500);
        int before = 0, after = 0;
        for (const RadioExchange& e : air.said) {
            if (std::fabs(e.startS - 600) < 2) continue;
            const bool open = closing == (e.startS < 600);
            CAPTURE(e.startS);
            CAPTURE(e.text.rows[0].text);
            CHECK(withTower(e.call.kind) == open);
            (e.startS < 600 ? before : after) += 1;
        }
        CHECK(before > 0);
        CHECK(after > 0);
    }
}

TEST_CASE("radio: key is the player's runway and the aircraft near by") {
    unsigned full = 0, key = 0;
    for (const RadioChatter chatter : {RadioChatter::Full, RadioChatter::Key}) {
        Air air(oneAirport(false));
        air.standAt(0, -6);
        air.start(chatter);
        for (int i = 0; i < 12000; ++i) {
            const unsigned was = air.radio.count();
            air.tick();
            if (air.radio.count() == was || chatter != RadioChatter::Key) continue;
            const TrafficAircraft* a = air.aircraft(air.radio.log(0).call.aircraftId);
            REQUIRE(a != nullptr);
            CHECK(air.nmFromMe(a->cur) < kRadioNearNm + 0.5);  // it waits up to 10 s
        }
        (chatter == RadioChatter::Full ? full : key) = air.radio.count();
    }
    CHECK(key < full);
    // Beside the runway, holding short of it: its calls come from as far as they are made.
    Air air(oneAirport(false));
    air.standOnRunway(0, 60);
    air.start(RadioChatter::Key);
    double farthestNm = 0;
    for (int i = 0; i < 12000; ++i) {
        const unsigned was = air.radio.count();
        air.tick();
        if (air.radio.count() == was) continue;
        farthestNm =
            std::max(farthestNm, air.nmFromMe(air.aircraft(air.radio.log(0).call.aircraftId)->cur));
    }
    CHECK(farthestNm > kRadioNearNm);
}

TEST_CASE("radio: off does nothing, and keeps the log") {
    Air air(oneAirport(true));
    air.start(RadioChatter::Off);
    air.run(600);
    CHECK(air.radio.count() == 0);
    CHECK(air.radio.counts().said == 0);
    CHECK(air.radio.counts().droppedCount() == 0);
    CHECK(air.radio.shown() == nullptr);
    CHECK(air.radio.station() == -1);

    air.radio.setChatter(RadioChatter::Full);
    while (!air.radio.shown() && air.t < 1800) air.tick();
    REQUIRE(air.radio.shown());
    const unsigned count = air.radio.count();
    air.radio.setChatter(RadioChatter::Off);
    CHECK(air.radio.shown() == nullptr);
    air.run(300);
    CHECK(air.radio.count() == count);
    CHECK(air.radio.logCount() > 0);
}

TEST_CASE("radio: what is shown stays for as long as it takes to say and 3 s more") {
    Air air(oneAirport(true));
    air.start(RadioChatter::Full);
    while (air.radio.count() == 0 && air.t < 600) air.tick();
    REQUIRE(air.radio.shown());
    const RadioExchange e = *air.radio.shown();
    CHECK(e.talkS == doctest::Approx(std::max(2.5, e.text.chars() / 14.0)));
    while (air.radio.shown() && air.radio.count() == 1) air.tick();
    CHECK(air.t >= e.endS());  // the first tick from then on
    CHECK(air.t < e.endS() + kTrafficTickS);
}

TEST_CASE("radio: the aircraft of a call shown stays for 60 s") {
    Air air(oneAirport(true));
    air.start(RadioChatter::Full);
    for (int i = 0; i < 6000; ++i) {
        const unsigned was = air.radio.count();
        air.tick();
        if (air.radio.count() == was) continue;
        const TrafficAircraft* a = air.aircraft(air.radio.log(0).call.aircraftId);
        REQUIRE(a != nullptr);
        CHECK(a->pinnedUntilS >= air.t + kRadioPinS - 0.01);
    }
    CHECK(air.radio.count() > 0);
}

TEST_CASE("radio: the log has the last ten, the newest first") {
    Air air(oneAirport(true));
    air.start(RadioChatter::Full);
    while (air.radio.count() < 14 && air.t < 3600) air.tick();
    REQUIRE(air.radio.count() == 14);
    CHECK(air.radio.logCount() == kRadioLog);
    for (int i = 0; i < kRadioLog; ++i)
        CHECK(air.radio.log(i).call.serial ==
              air.said[static_cast<std::size_t>(13 - i)].call.serial);
    air.radio.reset(air.radioConditions());
    CHECK(air.radio.logCount() == 0);
    CHECK(air.radio.count() == 14);
    CHECK(air.radio.shown() == nullptr);
}

TEST_CASE("radio: silent while the GPWS talks and above 1x") {
    for (const bool warp : {false, true}) {
        CAPTURE(warp);
        Air air(oneAirport(true));
        air.gpws = !warp;
        air.timeScale = warp ? 2 : 1;
        air.start(RadioChatter::Full);
        air.run(900);
        CHECK(air.radio.count() == 0);
        CHECK(air.radio.counts().dropped[static_cast<std::size_t>(RadioDrop::Silenced)] > 0);
        air.gpws = false;
        air.timeScale = 1;
        air.run(300);
        CHECK(air.radio.count() > 0);
    }
}

// The player put here and there above its own place: low down it says only where it is.
void flyAt(Air& air, float aglFt, float vsFpm, bool onFinal) {
    air.me.onGround = false;
    air.me.altMslFt = air.me.altAglFt = aglFt;
    air.me.vsFpm = vsFpm;
    air.me.gsKt = 0;
    air.onFinal = onFinal;
}
void rollAt(Air& air, float gsKt) {
    air.me.onGround = true;
    air.me.altMslFt = air.me.altAglFt = 0;
    air.me.vsFpm = 0;
    air.me.gsKt = gsKt;
    air.onFinal = false;
}
bool quietFor(Air& air, double seconds) {
    const unsigned was = air.radio.count();
    air.run(seconds);
    return air.radio.count() == was;
}

TEST_CASE("radio: silent from 200 ft on the player's landing until it has rolled out") {
    Air air(oneAirport(true));
    air.start(RadioChatter::Full);
    CHECK_FALSE(quietFor(air, 300));
    flyAt(air, 400, -500, true);
    air.run(1);
    flyAt(air, 150, -500, true);
    CHECK(quietFor(air, 200));
    flyAt(air, 100, -500, false);  // over the threshold
    CHECK(quietFor(air, 200));
    rollAt(air, 60);
    CHECK(quietFor(air, 200));
    rollAt(air, 30);
    CHECK_FALSE(quietFor(air, 300));
    flyAt(air, 400, -500, true);
    air.run(1);
    flyAt(air, 150, -500, true);
    CHECK(quietFor(air, 100));
    flyAt(air, 150, 700, false);  // away again
    CHECK_FALSE(quietFor(air, 300));
    flyAt(air, 150, -500, true);  // and back to it
    CHECK(quietFor(air, 100));
    flyAt(air, 400, 0, false);
    CHECK_FALSE(quietFor(air, 300));
}

// The player is "on final" over the runway on the way up too.
TEST_CASE("radio: a takeoff and its climb-out are not silent") {
    Air air(oneAirport(true));
    air.start(RadioChatter::Full);
    rollAt(air, 60);
    CHECK_FALSE(quietFor(air, 300));
    flyAt(air, 20, 700, true);
    CHECK_FALSE(quietFor(air, 300));
    flyAt(air, 150, 700, true);
    CHECK_FALSE(quietFor(air, 300));
}

TEST_CASE("radio: a flight that starts low on final is landing") {
    Air air(oneAirport(true));
    flyAt(air, 150, -500, true);
    air.start(RadioChatter::Full);
    CHECK(quietFor(air, 300));
}

TEST_CASE("radio: a touch and go is silent until the player is off again, not for a bounce") {
    Air air(oneAirport(true));
    flyAt(air, 150, -500, true);
    air.start(RadioChatter::Full);
    CHECK(quietFor(air, 100));
    rollAt(air, 60);
    CHECK(quietFor(air, 200));
    flyAt(air, 15, 400, false);  // a bounce
    CHECK(quietFor(air, 200));
    rollAt(air, 60);
    CHECK(quietFor(air, 100));
    flyAt(air, 40, 700, true);
    CHECK(quietFor(air, 100));
    flyAt(air, 60, 700, true);
    CHECK_FALSE(quietFor(air, 300));
}

TEST_CASE("radio: silent with no airport in use") {
    Air air(oneAirport(true));
    air.start(RadioChatter::Full, 1, 0);  // no runway_flow: that airport would stay in use
    air.run(300);
    const unsigned count = air.radio.count();
    REQUIRE(count > 0);
    air.standAt(0, -80);
    air.run(60);  // the flow looks around every few seconds
    CHECK(air.radio.station() == -1);
    const unsigned away = air.radio.count();
    air.run(600);
    CHECK(air.radio.count() == away);
}

TEST_CASE("radio: the frequency is the nearest field's, and a change drops what waits") {
    VectorNavDb db = oneAirport(true);
    db.add("KBBB", at(10, 0), AirportType::Large);
    addRunway(db.airports.back(), 90, 10000, true);
    db.airports.back().ops = {"BRAVO", "24", "", 0, 0, 0, 0, 0, {}};
    Air air(std::move(db));
    air.destination = &air.db.airports[1];
    air.standAt(2, -5);
    air.start(RadioChatter::Full);
    const auto station = [&] {
        const int i = air.radio.station();
        return i < 0 ? std::string() : std::string(air.radio.watch().field(i).name);
    };
    air.gpws = true;  // calls wait
    air.run(120);
    CHECK(station() == "ALPHA");
    air.standAt(5.5, -5);  // 1 NM nearer to the other one is not enough
    air.run(30);
    CHECK(station() == "ALPHA");
    const auto other = [&] {
        return air.radio.counts().dropped[static_cast<std::size_t>(RadioDrop::OtherField)];
    };
    CHECK(other() == 0);
    bool changed = false;
    for (int i = 0; i < 6000 && !changed; ++i) {
        // Over and back until a call was waiting at a change.
        air.standAt(i / 100 % 2 ? 9 : 1, -5);
        air.tick();
        changed = other() > 0;
    }
    CHECK(changed);
    air.standAt(9, -5);
    air.gpws = false;
    air.run(600);
    CHECK(station() == "BRAVO");
    CHECK(air.radio.count() > 0);
    CHECK(std::string(air.radio.log(0).facts.station) == "BRAVO");
}

// A small field beside the final of a larger one: the player passes it in its pattern's reach.
TEST_CASE("radio: the frequency is of the field the player flies to, not of one it passes") {
    VectorNavDb db = oneAirport(true);
    db.add("KBBB", at(-6.8, -2), AirportType::Medium);
    addRunway(db.airports.back(), 0, 3500, true);
    db.airports.back().ops = {"BRAVO", "24", "", 0, 0, 0, 0, 0, {}};
    Air air(std::move(db));
    air.destination = &air.db.airports[1];
    Player in = flying(air.runways.at(0, -nmToM(6), 0), 1940, 90, 90);
    air.me = in.view;
    air.start(RadioChatter::Full);
    const auto station = [&] {
        const int i = air.radio.station();
        return i < 0 ? std::string() : std::string(air.radio.watch().field(i).name);
    };
    air.tick();
    bool passed = false;  // seen in the pattern of the nearer one
    for (int i = 0; i < kMaxFlowFields; ++i) {
        const RadioField& f = air.radio.watch().field(i);
        if (f.airport && f.airport->ident == "KBBB")
            passed = f.player.seen().doing == PlayerDoing::InPattern;
    }
    REQUIRE(passed);
    REQUIRE(nmBetween(air.me.latDeg, air.me.lonDeg, at(-6.8, -2).latDeg, at(-6.8, -2).lonDeg) <
            nmBetween(air.me.latDeg, air.me.lonDeg, at(0, 0).latDeg, at(0, 0).lonDeg) - 2);
    for (int i = 0; i < 900; ++i) {
        in.step();
        air.me = in.view;
        air.tick();
        REQUIRE(station() == "ALPHA");
    }
    // Standing at the same place it has to do with neither, and the nearer one is heard.
    air.standAt(-6.8, 0);
    air.run(10);
    CHECK(station() == "BRAVO");
}

TEST_CASE("radio: a tick allocates nothing once the airports are known") {
    for (const bool tower : {false, true}) {
        Air air(oneAirport(tower));
        air.start(RadioChatter::Full);
        air.run(1);
        std::size_t allocations = 0;
        double totalUs = 0, worstUs = 0;
        constexpr int kTicks = 12000;
        for (int i = 0; i < kTicks; ++i) {
            air.flowTick();
            const RadioInputs in{air.me, air.t, 1, false, false};
            const std::size_t before = fsim::test::allocationCount();
            const auto from = std::chrono::steady_clock::now();
            air.radio.tick(air.system, air.flow, in);
            const std::chrono::duration<double, std::micro> took =
                std::chrono::steady_clock::now() - from;
            allocations += fsim::test::allocationCount() - before;
            totalUs += took.count();
            worstUs = std::max(worstUs, took.count());
        }
        CHECK(allocations == 0);
        CHECK(air.radio.count() > 0);
        MESSAGE("Radio::tick: ", totalUs / kTicks, " us on average, ", worstUs, " us at most");
    }
}

// ---- inside the simulation ----------------------------------------------------------------------

TEST_CASE("radio: the simulation has none until it is set") {
    fsim::test::SimFixture f;
    REQUIRE_MESSAGE(f.initFile("traffic_flow_xtst.ini"), f.error);
    CHECK(f.sim.radio().chatter() == RadioChatter::Off);
    f.run(300);
    CHECK(f.sim.radio().count() == 0);
    CHECK(f.sim.radioCall() == nullptr);
}

TEST_CASE("radio: the simulation's calls, and none after a crash") {
    fsim::test::SimFixture f;
    f.sim.setRadioChatter(RadioChatter::Key);
    REQUIRE_MESSAGE(f.initFile("traffic_flow_xtst.ini"), f.error);
    int steps = 0;
    for (; steps < 600 * kSimHz && !f.sim.radioCall(); ++steps) f.sim.stepOnce();
    REQUIRE(f.sim.radioCall() != nullptr);
    CHECK(f.sim.radioCall()->text.rows[0].text[0] != 0);
    CHECK(f.sim.radio().count() == 1);
    f.run(120);
    CHECK(f.sim.radio().count() > 1);

    // The GPWS keeps it quiet for as long as the app says so.
    f.sim.setRadioQuiet(true);
    const unsigned count = f.sim.radio().count();
    f.run(120);
    CHECK(f.sim.radio().count() == count);
    f.sim.setRadioQuiet(false);

    for (; steps < 3600 * kSimHz && !f.sim.radioCall(); ++steps) f.sim.stepOnce();
    REQUIRE(f.sim.radioCall() != nullptr);
    f.sim.flightModel().crash("test");
    REQUIRE(f.sim.aircraft().crashed);
    CHECK(f.sim.radioCall() == nullptr);
}

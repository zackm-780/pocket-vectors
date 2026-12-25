// A9: the rows of what the player and the tower say to each other: every sentence of the card, and
// that the longest ones fit the two rows.
#include <doctest/doctest.h>

#include <cstdio>
#include <string>
#include <vector>

#include "hud/StrokeFont.h"
#include "traffic/RadioCalls.h"
#include "traffic/TowerWords.h"

using namespace fsim::traffic;
using fsim::StrokeFont;
using Kind = RadioCallKind;
using Place = RadioPlace;

namespace {

template <std::size_t N> void put(char (&to)[N], const char* text) {
    std::snprintf(to, N, "%s", text);
}

RadioFacts facts(Kind kind, const char* station = "NORTH BEND",
                 const char* callSign = "SKYHAWK 52B") {
    RadioFacts f;
    f.kind = kind;
    put(f.station, station);
    put(f.callSign, callSign);
    put(f.runway, "28R");
    f.side = -1;
    f.windFromMagDeg = 280;
    f.windKt = 8;
    return f;
}

RadioFacts at(RadioFacts f, Place place, int miles = 0, int compass8 = 0) {
    f.place = place;
    f.placeMiles = miles;
    f.placeCompass8 = compass8;
    return f;
}

RadioFacts behind(RadioFacts f, int number, const char* type, Place place, int miles = 0) {
    f.number = number;
    put(f.followType, type);
    return at(f, place, miles);
}

// A row as the test reads it: "|" before one the player says back.
std::string row(const RadioText& t, int i) {
    const RadioText::Row& r = t.rows[static_cast<std::size_t>(i)];
    return (r.readBack ? "| " : "") + std::string(r.text);
}

std::string marked(const RadioText::Row& r) {
    return std::string(r.text).substr(static_cast<std::size_t>(r.stationAt),
                                      static_cast<std::size_t>(r.stationLen));
}

struct Case {
    RadioFacts facts;
    const char* first;
    const char* second;
};

void check(const std::vector<Case>& cases) {
    for (const Case& c : cases) {
        RadioText t;
        radioText(c.facts, t);
        CAPTURE(std::string(radioCallKindName(c.facts.kind)));
        CAPTURE(row(t, 0));
        CAPTURE(row(t, 1));
        CHECK(row(t, 0) == c.first);
        CHECK(row(t, 1) == c.second);
    }
}

}  // namespace

TEST_CASE("tower words: the player's calls") {
    const RadioFacts in = facts(Kind::PlayerInbound);
    RadioFacts option = at(in, Place::MilesOut, 8, 3);
    option.option = true;
    RadioFacts again = facts(Kind::PlayerSayAgain, "SOUTHWEST OREGON", "TWIN CESSNA 52B");
    check({
        {at(in, Place::MilesOut, 8, 3), "NORTH BEND TOWER, SKYHAWK 52B,",
         "8 MILES SOUTHEAST, INBOUND"},
        {at(facts(Kind::PlayerInbound, "EXEC", "N1"), Place::MilesOut, 1, 4),
         "EXEC TOWER, N1, 1 MILE SOUTH, INBOUND", ""},
        {option, "NORTH BEND TOWER, SKYHAWK 52B,", "8 MILES SOUTHEAST, INBOUND, FOR THE OPTION"},
        {at(in, Place::Overhead), "NORTH BEND TOWER, SKYHAWK 52B, OVERHEAD, INBOUND", ""},
        {at(in, Place::Final, 4), "NORTH BEND TOWER, SKYHAWK 52B, 4 MILE FINAL 28R", ""},
        {at(in, Place::Final, 2), "NORTH BEND TOWER, SKYHAWK 52B, 2 MILE FINAL 28R", ""},
        {at(in, Place::Final, 1), "NORTH BEND TOWER, SKYHAWK 52B, FINAL 28R", ""},
        {at(in, Place::LeftBase), "NORTH BEND TOWER, SKYHAWK 52B, LEFT BASE 28R", ""},
        {at(in, Place::RightBase), "NORTH BEND TOWER, SKYHAWK 52B, RIGHT BASE 28R", ""},
        {at(in, Place::LeftDownwind), "NORTH BEND TOWER, SKYHAWK 52B, LEFT DOWNWIND 28R", ""},
        {at(in, Place::RightDownwind), "NORTH BEND TOWER, SKYHAWK 52B, RIGHT DOWNWIND 28R", ""},
        {facts(Kind::PlayerReady), "NORTH BEND TOWER, SKYHAWK 52B,", "READY FOR DEPARTURE 28R"},
        {facts(Kind::PlayerGoingAround), "NORTH BEND TOWER, SKYHAWK 52B, GOING AROUND", ""},
        {facts(Kind::PlayerSayAgain), "NORTH BEND TOWER, SAY AGAIN, SKYHAWK 52B", ""},
        {again, "SOUTHWEST OREGON TOWER, SAY AGAIN, TWIN CESSNA 52B", ""},
        {facts(Kind::PlayerLeaving), "NORTH BEND TOWER, SKYHAWK 52B, LEAVING THE AREA", ""},
    });
}

TEST_CASE("tower words: the tower's sentences and what is read back") {
    RadioFacts calm = facts(Kind::TowerTakeoff);
    calm.windKt = calm.windFromMagDeg = 0;
    RadioFacts wait = facts(Kind::TowerContinue);
    RadioFacts number = behind(facts(Kind::TowerNumber), 2, "SKYHAWK", Place::Final, 2);
    RadioFacts land = facts(Kind::TowerLand);
    land.number = 1;
    RadioFacts option = land;
    option.option = true;
    RadioFacts second = behind(facts(Kind::TowerLand, "EXEC", "N1"), 2, "SKYHAWK", Place::Final);
    RadioFacts hold = at(facts(Kind::TowerHold), Place::Departing);
    RadioFacts position = at(facts(Kind::TowerHold), Place::OnRunway);
    position.onRunway = true;
    RadioFacts other = at(facts(Kind::TowerHold), Place::Final, 2);
    put(other.placeRunway, "28L");
    RadioFacts right = facts(Kind::TowerPattern);
    right.side = 1;
    RadioFacts noPattern = facts(Kind::TowerPattern);
    noPattern.side = 0;
    RadioFacts rough = facts(Kind::TowerUnable);
    rough.notPaved = true;
    check({
        // Without the airport's name it is one row, and the read back fits under it.
        {facts(Kind::TowerInUse), "TOWER: SKYHAWK 52B, 28R IN USE, WIND 280/8",
         "| 28R, SKYHAWK 52B"},
        {facts(Kind::TowerInUse, "EXEC", "N1"), "EXEC TOWER: N1, 28R IN USE, WIND 280/8",
         "| 28R, N1"},
        {wait, "NORTH BEND TOWER: SKYHAWK 52B, 28R, CONTINUE", "| CONTINUING 28R, SKYHAWK 52B"},
        // Else both rows are the tower's.
        {at(wait, Place::OnRunway), "NORTH BEND TOWER: SKYHAWK 52B, 28R, CONTINUE,",
         "TRAFFIC ON RUNWAY"},
        {at(facts(Kind::TowerContinue, "EXEC", "N1"), Place::Departing),
         "EXEC TOWER: N1, 28R, CONTINUE, TRAFFIC DEPARTING", "| CONTINUING 28R, N1"},
        {at(wait, Place::Final, 2), "NORTH BEND TOWER: SKYHAWK 52B, 28R, CONTINUE,",
         "TRAFFIC ON 2 MILE FINAL"},
        {number, "NORTH BEND TOWER: SKYHAWK 52B, 28R, NUMBER 2,", "FOLLOW SKYHAWK ON 2 MILE FINAL"},
        {behind(facts(Kind::TowerNumber, "EXEC", "N1"), 3, "", Place::NotSaid),
         "EXEC TOWER: N1, 28R, NUMBER 3", "| 28R, NUMBER 3, N1"},
        {behind(facts(Kind::TowerNumber, "EXEC", "N1"), 2, "BOEING 737", Place::NotSaid),
         "EXEC TOWER: N1, 28R, NUMBER 2, FOLLOW BOEING 737", "| 28R, NUMBER 2, N1"},
        {land, "NORTH BEND TOWER: SKYHAWK 52B,", "28R CLEARED TO LAND, WIND 280/8"},
        {option, "NORTH BEND TOWER: SKYHAWK 52B,", "28R CLEARED FOR THE OPTION, WIND 280/8"},
        {second, "EXEC TOWER: N1, NUMBER 2, FOLLOW SKYHAWK ON FINAL,",
         "28R CLEARED TO LAND, WIND 280/8"},
        {facts(Kind::TowerTakeoff), "NORTH BEND TOWER: SKYHAWK 52B,",
         "28R CLEARED FOR TAKEOFF, WIND 280/8"},
        {calm, "NORTH BEND TOWER: SKYHAWK 52B,", "28R CLEARED FOR TAKEOFF, WIND CALM"},
        {facts(Kind::TowerTakeoff, "EXEC", "N1"), "TOWER: N1, 28R CLEARED FOR TAKEOFF, WIND 280/8",
         "| CLEARED FOR TAKEOFF 28R, N1"},
        {facts(Kind::TowerHold), "NORTH BEND TOWER: SKYHAWK 52B, HOLD SHORT 28R",
         "| HOLDING SHORT 28R, SKYHAWK 52B"},
        {hold, "NORTH BEND TOWER: SKYHAWK 52B, HOLD SHORT 28R,", "TRAFFIC DEPARTING"},
        {position, "NORTH BEND TOWER: SKYHAWK 52B, HOLD POSITION,", "TRAFFIC ON RUNWAY"},
        {other, "NORTH BEND TOWER: SKYHAWK 52B, HOLD SHORT 28R,", "TRAFFIC ON 2 MILE FINAL 28L"},
        {at(facts(Kind::TowerGoAround), Place::OnRunway),
         "TOWER: SKYHAWK 52B, GO AROUND, TRAFFIC ON RUNWAY", "| GOING AROUND, SKYHAWK 52B"},
        {facts(Kind::TowerPattern), "TOWER: SKYHAWK 52B, ROGER, MAKE LEFT TRAFFIC 28R",
         "| LEFT TRAFFIC 28R, SKYHAWK 52B"},
        {right, "TOWER: SKYHAWK 52B, ROGER, MAKE RIGHT TRAFFIC 28R",
         "| RIGHT TRAFFIC 28R, SKYHAWK 52B"},
        {noPattern, "NORTH BEND TOWER: SKYHAWK 52B, ROGER", ""},
        {facts(Kind::TowerRoger), "NORTH BEND TOWER: SKYHAWK 52B, ROGER", ""},
        {facts(Kind::TowerUnable), "TOWER: SKYHAWK 52B, UNABLE 28R, TOO SHORT",
         "| ROGER, SKYHAWK 52B"},
        {rough, "TOWER: SKYHAWK 52B, UNABLE 28R, NOT PAVED", "| ROGER, SKYHAWK 52B"},
        {facts(Kind::TowerUnable, "EXEC", "N1"), "EXEC TOWER: N1, UNABLE 28R, TOO SHORT",
         "| ROGER, N1"},
    });
}

TEST_CASE("tower words: the station, or the word TOWER, is in the accent color") {
    RadioText t;
    radioText(facts(Kind::PlayerGoingAround), t);
    CHECK(marked(t.rows[0]) == "NORTH BEND TOWER");
    radioText(facts(Kind::TowerRoger), t);
    CHECK(marked(t.rows[0]) == "NORTH BEND TOWER");
    CHECK(t.rows[1].stationLen == 0);
    radioText(facts(Kind::TowerPattern), t);
    CHECK(marked(t.rows[0]) == "TOWER");
    CHECK(t.rows[1].stationLen == 0);
    CHECK(t.chars() == static_cast<int>(std::string(t.rows[0].text).size() +
                                        std::string(t.rows[1].text).size()));
}

TEST_CASE("tower words: the wind is written as the traffic's clearances have it") {
    for (const auto& [deg, kt] : {std::pair{0, 0}, {40, 7}, {360, 45}, {280, 8}}) {
        RadioFacts f = facts(Kind::ClearedToLand, "EXEC", "N1");
        f.windFromMagDeg = deg;
        f.windKt = kt;
        RadioText traffic;
        radioText(f, traffic);
        char words[kRadioWindChars];
        radioWindWords(deg, kt, words);
        const std::string row0 = traffic.rows[0].text, wind = std::string(", ") + words;
        REQUIRE(row0.size() > wind.size());
        CHECK(row0.substr(row0.size() - wind.size()) == wind);
    }
}

// The longest names there are: a station and call signs of the most letters, the longest type to
// follow, ten miles, number nine, a wind of two digits and every place.
TEST_CASE("tower words: every sentence fits the two rows with the longest names") {
    const Place places[] = {Place::NotSaid,      Place::MilesOut,      Place::Overhead,
                            Place::Final,        Place::LeftBase,      Place::RightBase,
                            Place::LeftDownwind, Place::RightDownwind, Place::OnRunway,
                            Place::Departing};
    const auto leg = [](Place p) {
        switch (p) {
        case Place::Final: return "ON 10 MILE FINAL";
        case Place::LeftBase: return "ON LEFT BASE";
        case Place::RightBase: return "ON RIGHT BASE";
        case Place::LeftDownwind: return "ON LEFT DOWNWIND";
        case Place::RightDownwind: return "ON RIGHT DOWNWIND";
        default: return "";
        }
    };
    int all = 0, noWind = 0, neither = 0;
    for (const char* sign : {"BOEING 737 52B", "TWIN CESSNA 52B", "ABCDEFGHIJKL 52B"}) {
        for (const char* type : {"", "SKYHAWK", "BOEING 737", "TWIN CESSNA", "ABCDEFGHIJKL"}) {
            for (int k = static_cast<int>(Kind::PlayerInbound); k < kRadioCallKinds; ++k) {
                for (const Place place : places) {
                    for (int variant = 0; variant < 16; ++variant) {
                        RadioFacts f = facts(static_cast<Kind>(k), "SOUTHWEST OREGON", sign);
                        put(f.followType, type);
                        f = at(f, place, 10, variant % 8);
                        f.number = 9;
                        f.windFromMagDeg = 360;
                        f.windKt = 45;
                        f.option = f.onRunway = f.notPaved = (variant & 1) != 0;
                        f.side = (variant & 2) != 0 ? 1 : ((variant & 4) != 0 ? 0 : -1);
                        if (variant & 8) put(f.placeRunway, "28L");
                        RadioText t;
                        radioText(f, t);
                        const std::string first = t.rows[0].text, second = t.rows[1].text;
                        CAPTURE(radioCallKindName(f.kind));
                        CAPTURE(first);
                        CAPTURE(second);
                        CHECK(first.size() <= kRadioRowChars);
                        CHECK(second.size() <= kRadioRowChars);
                        CHECK_FALSE(first.empty());
                        for (const RadioText::Row& r : t.rows)
                            for (const char* c = r.text; *c != 0;)
                                CHECK(StrokeFont::hasGlyph(StrokeFont::decodeUtf8(c)));
                        const std::string name = marked(t.rows[0]);
                        const bool named = name == "SOUTHWEST OREGON TOWER" || name == "TOWER";
                        CHECK(named);

                        // Everything that is to be said, read over both rows.
                        const std::string text = first + " " + second;
                        const auto has = [&](const std::string& s) {
                            return text.find(s) != std::string::npos;
                        };
                        CHECK(has(sign));
                        const bool land = f.kind == Kind::TowerLand;
                        const bool following =
                            (land || f.kind == Kind::TowerNumber) && f.followType[0] != 0;
                        const std::string where = leg(place);
                        if (land || f.kind == Kind::TowerNumber) CHECK(has("NUMBER 9"));
                        if (following) CHECK(has(std::string("FOLLOW ") + type));
                        const bool wind = has("WIND 360/45");
                        const bool placed = where.empty() || has(where);
                        if (f.kind == Kind::TowerInUse || f.kind == Kind::TowerTakeoff) CHECK(wind);
                        if (f.kind == Kind::TowerNumber && following) CHECK(placed);
                        if (land) {
                            CHECK(has(f.option ? "28R CLEARED FOR THE OPTION"
                                               : "28R CLEARED TO LAND"));
                            // Only behind somebody may something not fit.
                            if (!following) CHECK(wind);
                            // Where the other one is goes only after the wind.
                            if (following && !placed) CHECK_FALSE(wind);
                            if (following) ++(wind ? all : (placed ? noWind : neither));
                        }
                        const bool reason = f.kind == Kind::TowerContinue ||
                                            f.kind == Kind::TowerHold ||
                                            f.kind == Kind::TowerGoAround;
                        if (reason && !where.empty()) CHECK(has("TRAFFIC " + where));
                        if (reason && place == Place::OnRunway) CHECK(has("TRAFFIC ON RUNWAY"));
                        if (reason && place == Place::Departing) CHECK(has("TRAFFIC DEPARTING"));
                        const bool traffic =
                            !where.empty() || place == Place::OnRunway || place == Place::Departing;
                        if (reason && traffic && (variant & 8)) CHECK(has("28L"));
                        if (f.kind == Kind::TowerHold)
                            CHECK(has(f.onRunway ? "HOLD POSITION" : "HOLD SHORT 28R"));
                        if (f.kind == Kind::TowerUnable)
                            CHECK(has(f.notPaved ? "NOT PAVED" : "TOO SHORT"));
                        if (f.kind == Kind::TowerPattern && f.side != 0) CHECK(has("TRAFFIC 28R"));
                        if (f.kind == Kind::PlayerInbound) {
                            if (place == Place::MilesOut) CHECK(has("10 MILES"));
                            if (f.option) CHECK(has("FOR THE OPTION"));
                        }
                        // A read back is whole or not there at all.
                        if (t.rows[1].readBack) {
                            CHECK(second.size() > std::string(sign).size());
                            CHECK(second.substr(second.size() - std::string(sign).size()) == sign);
                        }
                    }
                }
            }
        }
    }
    MESSAGE("landing clearances behind somebody with the longest names: ", all, " whole, ", noWind,
            " without the wind, ", neither, " without it and where the other is");
    CHECK(all > 0);
}

// What two rows cannot hold: 100 letters are fewer than the sentence has.
TEST_CASE("tower words: a long landing clearance leaves out the wind, then where the other is") {
    RadioFacts f = behind(facts(Kind::TowerLand), 2, "SKYHAWK", Place::Final, 2);
    check({{f, "TOWER: SKYHAWK 52B, NUMBER 2, FOLLOW SKYHAWK",
            "ON 2 MILE FINAL, 28R CLEARED TO LAND, WIND 280/8"}});
    f.option = true;  // the wind goes
    check({{f, "TOWER: SKYHAWK 52B, NUMBER 2, FOLLOW SKYHAWK",
            "ON 2 MILE FINAL, 28R CLEARED FOR THE OPTION"}});
    f = behind(f, 9, "TWIN CESSNA", Place::RightDownwind);
    put(f.callSign, "TWIN CESSNA 52B");
    check({{f, "NORTH BEND TOWER: TWIN CESSNA 52B, NUMBER 9,",
            "FOLLOW TWIN CESSNA, 28R CLEARED FOR THE OPTION"}});
}

TEST_CASE("tower words: the eight directions") {
    const char* names[] = {"NORTH", "NORTHEAST", "EAST", "SOUTHEAST",
                           "SOUTH", "SOUTHWEST", "WEST", "NORTHWEST"};
    for (int i = 0; i < 8; ++i) CHECK(std::string(compassName(i)) == names[i]);
}

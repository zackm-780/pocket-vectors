#include "traffic/TowerWords.h"

#include <algorithm>
#include <cstdio>
#include <cstring>

namespace fsim::traffic {
namespace {

// Room for more than a row, so that what is too long is seen to be and is never cut short.
constexpr int kLongChars = 4 * kRadioRowChars;

struct Text {
    char text[kLongChars + 1] = {0};
    int len = 0;

    Text& add(const char* s) {
        for (; *s != 0 && len < kLongChars; ++s) text[len++] = *s;
        text[len] = 0;
        return *this;
    }
    Text& add(int n) {
        char digits[12];
        std::snprintf(digits, sizeof digits, "%d", n);
        return add(digits);
    }
};

// A sentence in the parts a row may end after.
struct Sentence {
    static constexpr int kParts = 6;
    std::array<Text, kParts> part;
    std::array<const char*, kParts> joint{};  // before each part but the first: ", " or " "
    int count = 0;

    Text& next(const char* before = ", ") {
        joint[static_cast<std::size_t>(count)] = before;
        return part[static_cast<std::size_t>(count++)];
    }
    Text joined(const char* head, int from, int to) const {
        Text out;
        out.add(head);
        for (int i = from; i < to; ++i) {
            const std::size_t k = static_cast<std::size_t>(i);
            if (i > from) out.add(joint[k]);
            out.add(part[k].text);
        }
        return out;
    }
};

// Who speaks or is spoken to, at the head of the first row.
struct Head {
    Text text;
    int stationLen = 0;  // of its start, in the accent color
};
Head head(const char* station, const char* after) {
    Head h;
    h.text.add(station);
    if (*station != 0) h.text.add(" ");
    h.text.add("TOWER");
    h.stationLen = h.text.len;
    h.text.add(after);
    return h;
}

void write(RadioText::Row& row, const Text& text, int stationLen) {
    // Both callers have seen that it fits; GCC 10 can't tell that from a "%s".
    const std::size_t n = std::min(static_cast<std::size_t>(text.len), sizeof row.text - 1);
    std::memcpy(row.text, text.text, n);
    row.text[n] = 0;
    row.stationLen = stationLen;
}

bool oneRow(const Head& h, const Sentence& s, RadioText& out) {
    const Text all = s.joined(h.text.text, 0, s.count);
    if (all.len > kRadioRowChars) return false;
    write(out.rows[0], all, h.stationLen);
    return true;
}

// The first row takes as many parts as it can, so that the second has the least.
bool twoRows(const Head& h, const Sentence& s, RadioText& out) {
    for (int k = s.count - 1; k > 0; --k) {
        Text first = s.joined(h.text.text, 0, k);
        if (std::strcmp(s.joint[static_cast<std::size_t>(k)], ", ") == 0) first.add(",");
        const Text second = s.joined("", k, s.count);
        if (first.len > kRadioRowChars || second.len > kRadioRowChars) continue;
        write(out.rows[0], first, h.stationLen);
        write(out.rows[1], second, 0);
        return true;
    }
    return false;
}

// ---- where somebody is --------------------------------------------------------------------------

// "LEFT BASE"; nullptr: no leg of the circuit.
const char* legName(RadioPlace place) {
    switch (place) {
    case RadioPlace::LeftBase: return "LEFT BASE";
    case RadioPlace::RightBase: return "RIGHT BASE";
    case RadioPlace::LeftDownwind: return "LEFT DOWNWIND";
    case RadioPlace::RightDownwind: return "RIGHT DOWNWIND";
    default: return nullptr;
    }
}

// "2 MILE FINAL", "FINAL" or the leg.
void addLeg(Text& t, const RadioFacts& f) {
    if (f.place != RadioPlace::Final) {
        t.add(legName(f.place));
        return;
    }
    if (f.placeMiles >= 2) t.add(f.placeMiles).add(" MILE ");
    t.add("FINAL");
}
bool onLeg(RadioPlace place) {
    return place == RadioPlace::Final || legName(place) != nullptr;
}

// ---- the player ---------------------------------------------------------------------------------

void inbound(Text& t, const RadioFacts& f) {
    if (f.place == RadioPlace::MilesOut) {
        t.add(f.placeMiles).add(f.placeMiles == 1 ? " MILE " : " MILES ");
        t.add(compassName(f.placeCompass8)).add(", INBOUND");
    } else if (onLeg(f.place)) {
        addLeg(t, f);
        t.add(" ").add(f.runway);
    } else {
        t.add(f.place == RadioPlace::Overhead ? "OVERHEAD, INBOUND" : "INBOUND");
    }
    if (f.option) t.add(", FOR THE OPTION");
}

void playerRows(const RadioFacts& f, RadioText& out) {
    Sentence s;
    if (f.kind == RadioCallKind::PlayerSayAgain) {
        s.next().add("SAY AGAIN");
        s.next().add(f.callSign);
    } else {
        s.next().add(f.callSign);
        Text& rest = s.next();
        switch (f.kind) {
        case RadioCallKind::PlayerInbound: inbound(rest, f); break;
        case RadioCallKind::PlayerReady: rest.add("READY FOR DEPARTURE ").add(f.runway); break;
        case RadioCallKind::PlayerGoingAround: rest.add("GOING AROUND"); break;
        default: rest.add("LEAVING THE AREA");  // PlayerLeaving
        }
    }
    const Head h = head(f.station, ", ");
    if (!oneRow(h, s, out)) twoRows(h, s, out);
}

// ---- the tower ----------------------------------------------------------------------------------

void reason(Sentence& s, const RadioFacts& f) {
    const bool runway = f.place == RadioPlace::OnRunway;
    const bool departing = f.place == RadioPlace::Departing;
    if (!runway && !departing && !onLeg(f.place)) return;
    Text& t = s.next();
    t.add("TRAFFIC ");
    if (runway) {
        t.add("ON RUNWAY");
    } else if (departing) {
        t.add("DEPARTING");
    } else {
        t.add("ON ");
        addLeg(t, f);
    }
    if (f.placeRunway[0] != 0) t.add(" ").add(f.placeRunway);
}

// "FOLLOW SKYHAWK" and, a part of its own, "ON 2 MILE FINAL".
void follow(Sentence& s, const RadioFacts& f, bool withPlace) {
    if (f.followType[0] == 0) return;
    s.next().add("FOLLOW ").add(f.followType);
    if (!withPlace || !onLeg(f.place)) return;
    Text& t = s.next(" ");
    t.add("ON ");
    addLeg(t, f);
}

void wind(Sentence& s, const RadioFacts& f) {
    char words[kRadioWindChars];
    radioWindWords(f.windFromMagDeg, f.windKt, words);
    s.next().add(words);
}

void number(Sentence& s, const RadioFacts& f, bool withPlace) {
    s.next().add("NUMBER ").add(f.number);
    follow(s, f, withPlace);
}

Sentence towerSentence(const RadioFacts& f, bool withWind, bool withPlace) {
    Sentence s;
    s.next().add(f.callSign);
    switch (f.kind) {
    case RadioCallKind::TowerInUse:
        s.next().add(f.runway).add(" IN USE");
        wind(s, f);
        break;
    case RadioCallKind::TowerContinue:
        s.next().add(f.runway);
        s.next().add("CONTINUE");
        reason(s, f);
        break;
    case RadioCallKind::TowerNumber:
        s.next().add(f.runway);
        number(s, f, withPlace);
        break;
    case RadioCallKind::TowerLand:
        if (f.number >= 2) number(s, f, withPlace);
        s.next().add(f.runway).add(f.option ? " CLEARED FOR THE OPTION" : " CLEARED TO LAND");
        if (withWind) wind(s, f);
        break;
    case RadioCallKind::TowerTakeoff:
        s.next().add(f.runway).add(" CLEARED FOR TAKEOFF");
        wind(s, f);
        break;
    case RadioCallKind::TowerHold: {
        Text& t = s.next();
        if (f.onRunway)
            t.add("HOLD POSITION");
        else
            t.add("HOLD SHORT ").add(f.runway);
        reason(s, f);
        break;
    }
    case RadioCallKind::TowerGoAround:
        s.next().add("GO AROUND");
        reason(s, f);
        break;
    case RadioCallKind::TowerPattern:
        s.next().add("ROGER");
        if (f.side != 0)
            s.next().add(f.side < 0 ? "MAKE LEFT TRAFFIC " : "MAKE RIGHT TRAFFIC ").add(f.runway);
        break;
    case RadioCallKind::TowerUnable:
        s.next().add("UNABLE ").add(f.runway);
        s.next().add(f.notPaved ? "NOT PAVED" : "TOO SHORT");
        break;
    default: s.next().add("ROGER");  // TowerRoger
    }
    return s;
}

// What the player says back; empty: nothing.
Text readBack(const RadioFacts& f) {
    Text t;
    switch (f.kind) {
    case RadioCallKind::TowerInUse: t.add(f.runway); break;
    case RadioCallKind::TowerContinue: t.add("CONTINUING ").add(f.runway); break;
    case RadioCallKind::TowerNumber: t.add(f.runway).add(", NUMBER ").add(f.number); break;
    case RadioCallKind::TowerLand:
        t.add(f.option ? "CLEARED OPTION " : "CLEARED TO LAND ").add(f.runway);
        break;
    case RadioCallKind::TowerTakeoff: t.add("CLEARED FOR TAKEOFF ").add(f.runway); break;
    case RadioCallKind::TowerHold:
        if (f.onRunway)
            t.add("HOLDING POSITION");
        else
            t.add("HOLDING SHORT ").add(f.runway);
        break;
    case RadioCallKind::TowerGoAround: t.add("GOING AROUND"); break;
    case RadioCallKind::TowerPattern:
        if (f.side != 0) t.add(f.side < 0 ? "LEFT TRAFFIC " : "RIGHT TRAFFIC ").add(f.runway);
        break;
    case RadioCallKind::TowerUnable: t.add("ROGER"); break;
    default: break;  // TowerRoger
    }
    if (t.len > 0) t.add(", ").add(f.callSign);
    return t;
}

// The tower's row with its airport's name or without, and the read back under it; else both rows.
bool towerLayout(const RadioFacts& f, const Sentence& s, RadioText& out) {
    const Head heads[] = {head(f.station, ": "), head("", ": ")};
    for (const Head& h : heads) {
        if (!oneRow(h, s, out)) continue;
        const Text back = readBack(f);
        write(out.rows[1], back, 0);
        out.rows[1].readBack = back.len > 0;
        return true;
    }
    for (const Head& h : heads)
        if (twoRows(h, s, out)) return true;
    return false;
}

}  // namespace

void towerRadioText(const RadioFacts& facts, RadioText& out) {
    out = RadioText{};
    if (playerSays(facts.kind)) {
        playerRows(facts, out);
        return;
    }
    // Everything, if two rows can hold it. A landing clearance with someone to follow can be more
    // than that: it does without the wind, and then also without where the other one is. The voice
    // says both all the same.
    for (const auto& [withWind, withPlace] :
         {std::pair{true, true}, std::pair{false, true}, std::pair{false, false}})
        if (towerLayout(facts, towerSentence(facts, withWind, withPlace), out)) return;
}

void radioWindWords(int fromMagDeg, int kt, char (&out)[kRadioWindChars]) {
    if (kt == 0)
        std::snprintf(out, sizeof out, "WIND CALM");
    else
        std::snprintf(out, sizeof out, "WIND %03d/%d", fromMagDeg, kt);
}

const char* compassName(int compass8) {
    static constexpr const char* kNames[] = {"NORTH", "NORTHEAST", "EAST", "SOUTHEAST",
                                             "SOUTH", "SOUTHWEST", "WEST", "NORTHWEST"};
    return kNames[static_cast<unsigned>(compass8) % 8];
}

}  // namespace fsim::traffic

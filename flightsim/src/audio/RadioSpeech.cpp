#include "audio/RadioSpeech.h"

#include <algorithm>

#include "core/Log.h"
#include "traffic/TowerWords.h"

namespace fsim::audio {
namespace {

using traffic::RadioCallKind;
using traffic::RadioFacts;
using traffic::RadioPlace;
using traffic::RadioPlayer;

constexpr const char* kDigits[] = {"ZERO", "ONE", "TWO",   "THREE", "FOUR",
                                   "FIVE", "SIX", "SEVEN", "EIGHT", "NINER"};
// Numbers said in groups use the everyday words: NINE, not NINER.
constexpr const char* kUnits[] = {"ZERO", "ONE", "TWO",   "THREE", "FOUR",
                                  "FIVE", "SIX", "SEVEN", "EIGHT", "NINE"};
constexpr const char* kTeens[] = {"TEN",     "ELEVEN",  "TWELVE",    "THIRTEEN", "FOURTEEN",
                                  "FIFTEEN", "SIXTEEN", "SEVENTEEN", "EIGHTEEN", "NINETEEN"};
constexpr const char* kTens[] = {"",      "",      "TWENTY",  "THIRTY", "FORTY",
                                 "FIFTY", "SIXTY", "SEVENTY", "EIGHTY", "NINETY"};
constexpr const char* kLetters[] = {
    "ALFA",    "BRAVO", "CHARLIE", "DELTA",  "ECHO",     "FOXTROT", "GOLF",   "HOTEL",  "INDIA",
    "JULIETT", "KILO",  "LIMA",    "MIKE",   "NOVEMBER", "OSCAR",   "PAPA",   "QUEBEC", "ROMEO",
    "SIERRA",  "TANGO", "UNIFORM", "VICTOR", "WHISKEY",  "X-RAY",   "YANKEE", "ZULU"};

bool digit(char c) {
    return c >= '0' && c <= '9';
}
bool allDigits(std::string_view text) {
    return !text.empty() && std::all_of(text.begin(), text.end(), digit);
}

// Adds words to a speech. A missing one is noted and the rest goes on, so that every missing word
// of a call is logged.
class Words {
public:
    Words(const RadioBank& bank, RadioSpeech& out, RadioMissing& missing, int voice)
        : bank_(bank), out_(out), missing_(missing), voice_(voice) {}
    bool complete() const { return complete_; }

    void word(std::string_view w) {
        const int clip = bank_.find(voice_, w);
        if (clip < 0) {
            missing_.note(w, voice_);
            complete_ = false;
        } else if (out_.count >= kMaxRadioWords) {
            complete_ = false;
        } else {
            out_.words[static_cast<std::size_t>(out_.count++)] = {
                static_cast<std::uint16_t>(clip), static_cast<std::uint8_t>(voice_), gap_};
        }
        gap_ = RadioGap::Word;
    }
    void comma() { gap_ = RadioGap::Phrase; }
    // The other side's transmission.
    void over(int voice) {
        voice_ = voice;
        gap_ = RadioGap::Over;
    }

    // ---- letters and numbers
    void spell(std::string_view text) {
        for (std::size_t i = 0; i < text.size(); ++i) {
            const char c = text[i];
            if (digit(c))
                word(kDigits[c - '0']);
            else if (c >= 'A' && c <= 'Z')
                word(kLetters[c - 'A']);
            else
                word(text.substr(i, 1));  // no voice has it
        }
    }
    void number(int n) {  // one digit at a time
        if (n >= 10) number(n / 10);
        word(kDigits[std::max(n, 0) % 10]);
    }
    // A flight number as an airline says it. 0 and more than four digits are spelled.
    void groups(std::string_view digits) {
        int n = 0, significant = 0;
        for (const char c : digits) {
            if (significant > 0 || c != '0') ++significant;
            if (significant <= 4) n = 10 * n + (c - '0');
        }
        if (significant == 0 || significant > 4) {
            spell(digits);
        } else if (n < 100) {
            pair(n);
        } else if (n < 1000) {
            word(kUnits[n / 100]);
            rest(n % 100);
        } else if (n % 1000 == 0) {
            word(kUnits[n / 1000]);
            word("THOUSAND");
        } else {
            pair(n / 100);
            rest(n % 100);
        }
    }

    void runway(std::string_view ident) {
        while (ident.size() > 1 && ident[0] == '0' && digit(ident[1])) ident.remove_prefix(1);
        if (ident.empty()) complete_ = false;  // no runway has no name: text only
        for (std::size_t i = 0; i < ident.size(); ++i) {
            switch (ident[i]) {
            case 'L': word("LEFT"); break;
            case 'R': word("RIGHT"); break;
            case 'C': word("CENTER"); break;
            default:
                if (digit(ident[i]))
                    word(kDigits[ident[i] - '0']);
                else
                    word(ident.substr(i, 1));
            }
        }
    }
    void namedRunway(std::string_view ident) {  // "RUNWAY TWO EIGHT RIGHT"
        word("RUNWAY");
        runway(ident);
    }

    // "ALASKA 452", "SKYHAWK 52B" or "N415BX".
    void callSign(std::string_view text) {
        const std::size_t space = text.rfind(' ');
        if (space == std::string_view::npos) {
            if (text.size() >= 2 && text[0] == 'N' && digit(text[1])) {
                word("NOVEMBER");
                spell(text.substr(1));
            } else {
                word(text);
            }
            return;
        }
        const std::string_view name = text.substr(0, space), id = text.substr(space + 1);
        const bool airline = bank_.clip(voice_, bank_.find(voice_, name)).groups;
        word(name);
        if (airline && allDigits(id))
            groups(id);
        else
            spell(id);
    }

private:
    // 1 .. 99; "FIFTY TWO" holds together.
    void pair(int n) {
        if (n < 10) {
            word(kUnits[n]);
        } else if (n < 20) {
            word(kTeens[n - 10]);
        } else {
            word(kTens[n / 10]);
            if (n % 10 != 0) {
                gap_ = RadioGap::Tight;
                word(kUnits[n % 10]);
            }
        }
    }
    // The last two digits of a longer number: HUNDRED, ZERO FIVE, or as a number.
    void rest(int n) {
        if (n == 0) {
            word("HUNDRED");
            return;
        }
        if (n < 10) word("ZERO");
        pair(n);
    }

    const RadioBank& bank_;
    RadioSpeech& out_;
    RadioMissing& missing_;
    int voice_;
    RadioGap gap_ = RadioGap::Word;
    bool complete_ = true;
};

// "ILS 28R", "4 MILE FINAL, RUNWAY 28R" or "FINAL, RUNWAY 28R".
void finalPart(Words& w, const RadioFacts& f) {
    if (f.ils) {
        w.word("ILS");
        w.runway(f.runway);
        return;
    }
    if (f.miles > 0) {
        w.number(f.miles);
        w.word("MILE FINAL");
    } else {
        w.word("FINAL");
    }
    w.comma();
    w.namedRunway(f.runway);
}

// ", SKYHAWK ON FINAL".
void playerPart(Words& w, const RadioFacts& f) {
    if (f.player == RadioPlayer::NotSaid) return;
    w.comma();
    w.word(f.playerType);
    w.word(f.player == RadioPlayer::OnFinal ? "ON FINAL" : "ON THE RUNWAY");
}

void windPart(Words& w, const RadioFacts& f) {
    w.comma();
    if (f.windKt == 0) {
        w.word("WIND CALM");
        return;
    }
    w.word("WIND");
    const int deg = std::max(f.windFromMagDeg, 0);
    for (const int place : {100, 10, 1}) w.word(kDigits[deg / place % 10]);
    w.word("AT");
    w.number(f.windKt);
}

// The tower's instruction and, after "over", the read back.
void towerCall(Words& w, const RadioFacts& f, int pilot) {
    const char* cleared = f.option ? "CLEARED FOR THE OPTION" : "CLEARED TO LAND";
    w.callSign(f.callSign);
    w.comma();
    switch (f.kind) {
    case RadioCallKind::ClearedToLand:
        if (f.number >= 2) {
            w.word("NUMBER");
            w.number(f.number);
            w.comma();
        }
        w.namedRunway(f.runway);
        w.comma();
        w.word(cleared);
        windPart(w, f);
        break;
    case RadioCallKind::LineUpAndWait:
        w.namedRunway(f.runway);
        w.comma();
        w.word("LINE UP AND WAIT");
        playerPart(w, f);
        break;
    case RadioCallKind::ClearedForTakeoff:
        w.namedRunway(f.runway);
        w.comma();
        w.word("CLEARED FOR TAKEOFF");
        break;
    case RadioCallKind::GoAround:
        w.word("GO AROUND");
        playerPart(w, f);
        break;
    default:  // ExitRunway
        w.word("EXIT");
        w.namedRunway(f.runway);
        w.comma();
        w.word("WHEN ABLE");
    }

    w.over(pilot);
    switch (f.kind) {
    case RadioCallKind::GoAround: w.word("GOING AROUND"); break;
    case RadioCallKind::ExitRunway:
        w.word("EXITING");
        w.runway(f.runway);
        break;
    default:
        w.word(f.kind == RadioCallKind::ClearedToLand
                   ? cleared
                   : (f.kind == RadioCallKind::LineUpAndWait ? "LINE UP AND WAIT"
                                                             : "CLEARED FOR TAKEOFF"));
        w.comma();
        w.runway(f.runway);
    }
    w.comma();
    w.callSign(f.callSign);
}

// The pilot's report to an open tower.
void report(Words& w, const RadioFacts& f) {
    w.word(f.station);
    w.word("TOWER");
    w.comma();
    w.callSign(f.callSign);
    w.comma();
    finalPart(w, f);
}

// No tower: the pilot says to the field what it is doing.
void selfCall(Words& w, const RadioFacts& f) {
    const bool right = f.side > 0;
    w.word(f.station);
    w.word("TRAFFIC");
    w.comma();
    w.callSign(f.callSign);
    w.comma();
    const auto leg = [&](const char* words) {
        w.word(words);
        w.comma();
        w.namedRunway(f.runway);
    };
    switch (f.kind) {
    case RadioCallKind::EnteringPattern:
        w.word("ENTERING");
        leg(right ? "RIGHT DOWNWIND" : "LEFT DOWNWIND");
        break;
    case RadioCallKind::Downwind: leg(right ? "RIGHT DOWNWIND" : "LEFT DOWNWIND"); break;
    case RadioCallKind::Base: leg(right ? "RIGHT BASE" : "LEFT BASE"); break;
    case RadioCallKind::ClearOfRunway:
        w.word("CLEAR OF");
        w.namedRunway(f.runway);
        break;
    case RadioCallKind::TakingRunway:
        w.word("TAKING");
        w.namedRunway(f.runway);
        break;
    case RadioCallKind::GoingAround: leg("GOING AROUND"); break;
    default: finalPart(w, f);  // Final
    }
    playerPart(w, f);
    w.comma();
    w.word(f.station);
}

// ---- A9: the player and the tower ---------------------------------------------------------------

// The leg of the circuit, nullptr: none.
const char* legWords(RadioPlace place) {
    switch (place) {
    case RadioPlace::LeftBase: return "LEFT BASE";
    case RadioPlace::RightBase: return "RIGHT BASE";
    case RadioPlace::LeftDownwind: return "LEFT DOWNWIND";
    case RadioPlace::RightDownwind: return "RIGHT DOWNWIND";
    default: return nullptr;
    }
}
bool onLeg(RadioPlace place) {
    return place == RadioPlace::Final || legWords(place) != nullptr;
}

// Where another one is: "ON TWO MILE FINAL", "ON FINAL" or "ON LEFT BASE".
void onLegPart(Words& w, const RadioFacts& f) {
    if (f.place == RadioPlace::Final && f.placeMiles < 2) {
        w.word("ON FINAL");
        return;
    }
    w.word("ON");
    if (f.place == RadioPlace::Final) {
        w.number(f.placeMiles);
        w.word("MILE FINAL");
    } else {
        w.word(legWords(f.place));
    }
}

// Where the player is.
void inboundPart(Words& w, const RadioFacts& f) {
    if (f.place == RadioPlace::MilesOut) {
        w.number(f.placeMiles);
        w.word(f.placeMiles == 1 ? "MILE" : "MILES");
        w.word(traffic::compassName(f.placeCompass8));
        w.comma();
        w.word("INBOUND");
    } else if (onLeg(f.place)) {
        if (const char* leg = legWords(f.place)) {
            w.word(leg);
        } else if (f.placeMiles >= 2) {
            w.number(f.placeMiles);
            w.word("MILE FINAL");
        } else {
            w.word("FINAL");
        }
        w.comma();
        w.namedRunway(f.runway);
    } else {
        if (f.place == RadioPlace::Overhead) {
            w.word("OVERHEAD");
            w.comma();
        }
        w.word("INBOUND");
    }
    if (f.option) {
        w.comma();
        w.word("FOR THE OPTION");
    }
}

// The player to the tower.
void playerCall(Words& w, const RadioFacts& f) {
    w.word(f.station);
    w.word("TOWER");
    w.comma();
    if (f.kind == RadioCallKind::PlayerSayAgain) {
        w.word("SAY AGAIN");
        w.comma();
        w.callSign(f.callSign);
        return;
    }
    w.callSign(f.callSign);
    w.comma();
    switch (f.kind) {
    case RadioCallKind::PlayerInbound: inboundPart(w, f); break;
    case RadioCallKind::PlayerReady:
        w.word("READY FOR DEPARTURE");
        w.namedRunway(f.runway);
        break;
    case RadioCallKind::PlayerGoingAround: w.word("GOING AROUND"); break;
    default: w.word("LEAVING THE AREA");  // PlayerLeaving
    }
}

void reasonPart(Words& w, const RadioFacts& f) {
    const bool runway = f.place == RadioPlace::OnRunway;
    const bool departing = f.place == RadioPlace::Departing;
    if (!runway && !departing && !onLeg(f.place)) return;
    w.comma();
    w.word("TRAFFIC");
    if (runway)
        w.word("ON THE RUNWAY");
    else if (departing)
        w.word("DEPARTING");
    else
        onLegPart(w, f);
    if (f.placeRunway[0] == 0) return;
    if (runway)
        w.runway(f.placeRunway);  // "runway" has been said
    else
        w.namedRunway(f.placeRunway);
}

// "NUMBER TWO, FOLLOW SKYHAWK ON TWO MILE FINAL".
void numberPart(Words& w, const RadioFacts& f) {
    w.word("NUMBER");
    w.number(f.number);
    w.comma();
    if (f.followType[0] == 0) return;
    w.word("FOLLOW");
    w.word(f.followType);
    if (onLeg(f.place)) onLegPart(w, f);
    w.comma();
}

// The tower to the player.
void towerAnswer(Words& w, const RadioFacts& f) {
    w.callSign(f.callSign);
    w.comma();
    switch (f.kind) {
    case RadioCallKind::TowerInUse:
        w.namedRunway(f.runway);
        w.comma();
        w.word("IN USE");
        windPart(w, f);
        break;
    case RadioCallKind::TowerContinue:
        w.namedRunway(f.runway);
        w.comma();
        w.word("CONTINUE");
        reasonPart(w, f);
        break;
    case RadioCallKind::TowerNumber:
        w.namedRunway(f.runway);
        w.comma();
        numberPart(w, f);
        break;
    case RadioCallKind::TowerLand:
        if (f.number >= 2) numberPart(w, f);
        w.namedRunway(f.runway);
        w.comma();
        w.word(f.option ? "CLEARED FOR THE OPTION" : "CLEARED TO LAND");
        windPart(w, f);
        break;
    case RadioCallKind::TowerTakeoff:
        w.namedRunway(f.runway);
        w.comma();
        w.word("CLEARED FOR TAKEOFF");
        windPart(w, f);
        break;
    case RadioCallKind::TowerHold:
        if (f.onRunway) {
            w.word("HOLD POSITION");
        } else {
            w.word("HOLD SHORT");
            w.namedRunway(f.runway);
        }
        reasonPart(w, f);
        break;
    case RadioCallKind::TowerGoAround:
        w.word("GO AROUND");
        reasonPart(w, f);
        break;
    case RadioCallKind::TowerPattern:
        w.word("ROGER");
        if (f.side == 0) break;
        w.comma();
        w.word(f.side < 0 ? "MAKE LEFT TRAFFIC" : "MAKE RIGHT TRAFFIC");
        w.namedRunway(f.runway);
        break;
    case RadioCallKind::TowerUnable:
        w.word("UNABLE");
        w.namedRunway(f.runway);
        w.comma();
        w.word(f.notPaved ? "NOT PAVED" : "TOO SHORT");
        break;
    default: w.word("ROGER");  // TowerRoger
    }
}

// Whether the player has something to say back.
bool answered(const RadioFacts& f) {
    return f.kind != RadioCallKind::TowerRoger &&
           (f.kind != RadioCallKind::TowerPattern || f.side != 0);
}

void playerReadBack(Words& w, const RadioFacts& f) {
    switch (f.kind) {
    case RadioCallKind::TowerInUse: w.runway(f.runway); break;
    case RadioCallKind::TowerContinue:
        w.word("CONTINUING");
        w.runway(f.runway);
        break;
    case RadioCallKind::TowerNumber:
        w.runway(f.runway);
        w.comma();
        w.word("NUMBER");
        w.number(f.number);
        break;
    case RadioCallKind::TowerLand:
        w.word(f.option ? "CLEARED FOR THE OPTION" : "CLEARED TO LAND");
        w.comma();
        w.runway(f.runway);
        break;
    case RadioCallKind::TowerTakeoff:
        w.word("CLEARED FOR TAKEOFF");
        w.comma();
        w.runway(f.runway);
        break;
    case RadioCallKind::TowerHold:
        if (f.onRunway) {
            w.word("HOLDING POSITION");
        } else {
            w.word("HOLDING SHORT");
            w.runway(f.runway);
        }
        break;
    case RadioCallKind::TowerGoAround: w.word("GOING AROUND"); break;
    case RadioCallKind::TowerPattern:
        w.word(f.side < 0 ? "LEFT TRAFFIC" : "RIGHT TRAFFIC");
        w.runway(f.runway);
        break;
    default: w.word("ROGER");  // TowerUnable
    }
    w.comma();
    w.callSign(f.callSign);
}

}  // namespace

void RadioMissing::note(std::string_view word, int voice) {
    if (std::find(words.begin(), words.end(), word) != words.end()) return;
    words.emplace_back(word);
    LOG_WARN("radio: no word \"%s\" in %s; calls with it stay text", words.back().c_str(),
             radioVoiceFile(voice));
}

bool radioSpeech(const RadioFacts& facts, std::uint32_t aircraftId, const RadioBank& bank,
                 RadioSpeech& out, RadioMissing& missing, bool ownVoice) {
    out.count = 0;
    out.durS = 0;
    const bool mine = traffic::playerSays(facts.kind);
    const bool toPlayer = traffic::towerToPlayer(facts.kind);
    const bool tower = toPlayer || (!mine && traffic::withTower(facts.kind) &&
                                    facts.kind != RadioCallKind::OnFinal);
    const bool readBack = toPlayer && ownVoice && answered(facts);
    const int pilot = bank.pilotVoice(aircraftId);
    if (mine) {
        if (!ownVoice || !bank.has(kRadioPlayerVoice)) return false;
    } else if (toPlayer) {
        if (!bank.has(0) || (readBack && !bank.has(kRadioPlayerVoice))) return false;
    } else if (pilot < 0 || (tower && !bank.has(0))) {
        return false;
    }
    Words w(bank, out, missing, tower ? 0 : (mine ? kRadioPlayerVoice : pilot));
    if (mine) {
        playerCall(w, facts);
    } else if (toPlayer) {
        towerAnswer(w, facts);
        if (readBack) {
            w.over(kRadioPlayerVoice);
            playerReadBack(w, facts);
        }
    } else if (tower) {
        towerCall(w, facts, pilot);
    } else if (facts.kind == RadioCallKind::OnFinal) {
        report(w, facts);
    } else {
        selfCall(w, facts);
    }
    if (!w.complete()) {
        out.count = 0;
        return false;
    }
    out.durS = static_cast<float>(radioSpeechSamples(out, bank)) / kSampleRateHz;
    return out.durS > 0;
}

double RadioTalker::talkS(const traffic::RadioCall& call, const traffic::RadioFacts& facts) {
    built_ = 0;
    if (!bank_ || !radioSpeech(facts, call.aircraftId, *bank_, speech_, missing_, ownVoice_))
        return 0;
    built_ = call.serial;
    return speech_.durS;
}

RadioTalker::Action RadioTalker::update(const traffic::RadioExchange* shown, int timeScale) {
    const std::uint32_t serial = shown ? shown->call.serial : 0;
    const bool off = !bank_ || timeScale > 1;
    const std::uint32_t built = built_;
    built_ = 0;  // now or never
    if (built != 0 && built == serial && !off) {
        saying_ = serial;
        return Action::Say;
    }
    if (saying_ != 0 && (off || serial != saying_)) {
        saying_ = 0;
        return Action::Stop;
    }
    return Action::None;
}

}  // namespace fsim::audio

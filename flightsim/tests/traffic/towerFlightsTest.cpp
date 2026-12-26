// A9 acceptance: 100 flights that do the unexpected, watched by a checker that believes nothing.
// TowerChecker reads the ROWS of every exchange between the player and the tower, as a player
// would, and compares them with the pool, the flow's read-only view, the player, the airports and
// the wind, and with what happens in the following seconds. It knows the card (docs/wp/A9.md), not
// the tower: nothing of RadioFacts and nothing of Tower is asked. A5's rules (flowChecker.h) and
// the truth of the traffic's own calls (radioTruth.h) are checked in every flight too. An
// objection to the traffic's calls is A7's own, and counts apart, when the flight's silent twin
// (the same script and seed, nobody presses) has it too.
//
// Set 0 of the 100 scripts in CI; FSIM_LONG_TESTS=1 flies sets 0 to 5, the same scripts with other
// seeds, and FSIM_TOWER_SET=k set k alone. FSIM_TOWER_FLIGHT=n runs flight n (1..100) alone,
// FSIM_TOWER_TRACE=1 prints every exchange.

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <regex>
#include <string>
#include <vector>

#include "core/FlatTerrain.h"
#include "core/Paths.h"
#include "traffic/RadioQueue.h"
#include "traffic/radioTruth.h"

using namespace fsim;
using namespace fsim::traffic;
using fsim::traffic::accept::envInt;
using fsim::traffic::accept::longTests;
using fsim::traffic::accept::onPavement;
using fsim::traffic::test::at;
using fsim::traffic::test::kMagVarDeg;
using fsim::traffic::test::shippedTypes;

namespace truth = fsim::traffic::truth;

namespace {

constexpr double kNm = 1852;

// ---- what the rows say --------------------------------------------------------------------------

enum class Said : std::uint8_t {
    Unread,
    // the player
    Inbound,
    Option,
    Ready,
    GoingAround,
    SayAgain,
    Leaving,
    // the tower
    InUse,
    Continue,
    Number,
    Land,
    LandOption,
    Takeoff,
    Hold,
    GoAround,
    Pattern,
    Roger,
    Unable,
    Count
};
constexpr int kSaid = static_cast<int>(Said::Count);
constexpr const char* kSaidNames[kSaid] = {
    "unread",          "inbound",        "for the option",  "ready",    "going around",
    "say again",       "leaving",        "in use",          "continue", "number",
    "cleared to land", "cleared option", "cleared takeoff", "hold",     "go around",
    "make traffic",    "roger",          "unable"};

enum class Where : std::uint8_t {
    None,
    Miles,
    Overhead,
    Final,
    LeftBase,
    RightBase,
    LeftDownwind,
    RightDownwind,
    OnRunway,
    Departing
};

struct Spot {
    Where where = Where::None;
    int miles = 0;    // Miles: from the airport. Final: to go, 0: not said
    int compass = 0;  // Miles: 0 north .. 7 northwest
    std::string runway;
};

struct Sentence {
    Said said = Said::Unread;
    bool tower = false;  // the tower speaks
    std::string station, runway;
    Spot at;      // the player's own place
    Spot reason;  // the traffic that is the reason
    std::string follow;
    Spot followAt;
    int number = 0, side = 0;
    bool position = false;  // HOLD POSITION
    bool wind = false, notPaved = false;
    int windFromMagDeg = 0, windKt = 0;
    std::string unread;               // what could not be understood; empty: all of it was
    bool continued = false;           // the tower's takes both rows
    std::vector<std::string> layout;  // what the rows lack or have too much
};

#define RWY "(\\d{1,2}[LCR]?)"

// "2 MILE FINAL", "LEFT BASE 28R", "TRAFFIC ..." without its first word.
bool readSpot(const std::string& text, Spot& out) {
    static const std::regex final("(?:(\\d+) MILE )?FINAL(?: " RWY ")?"),
        leg("(LEFT|RIGHT) (BASE|DOWNWIND)(?: " RWY ")?"), runway("RUNWAY(?: " RWY ")?"),
        departing("DEPARTING(?: " RWY ")?");
    std::smatch m;
    if (std::regex_match(text, m, final)) {
        out.where = Where::Final;
        out.miles = m[1].matched ? std::stoi(m[1]) : 0;
        out.runway = m[2];
    } else if (std::regex_match(text, m, leg)) {
        const bool left = m[1] == "LEFT", base = m[2] == "BASE";
        out.where = base ? (left ? Where::LeftBase : Where::RightBase)
                         : (left ? Where::LeftDownwind : Where::RightDownwind);
        out.runway = m[3];
    } else if (std::regex_match(text, m, runway)) {
        out.where = Where::OnRunway;
        out.runway = m[1];
    } else if (std::regex_match(text, m, departing)) {
        out.where = Where::Departing;
        out.runway = m[1];
    } else {
        return false;
    }
    return true;
}

std::vector<std::string> parts(const std::string& text) {
    std::vector<std::string> out;
    size_t from = 0;
    while (from < text.size()) {
        const size_t end = std::min(text.find(',', from), text.size());
        std::string part = text.substr(from, end - from);
        from = end + 1;
        while (!part.empty() && part.front() == ' ') part.erase(0, 1);
        while (!part.empty() && part.back() == ' ') part.pop_back();
        if (!part.empty()) out.push_back(part);
    }
    return out;
}

// The words after the header of a tower's sentence. Exactly one instruction, and every part known.
Sentence readInstruction(const std::string& body) {
    static const std::regex number("(?:" RWY " )?NUMBER (\\d+)"),
        follow("FOLLOW ([A-Z0-9][A-Z0-9 -]*?)(?: ON (.+))?"), alone(RWY),
        verb("(?:" RWY
             " )?(IN USE|CONTINUE|CLEARED TO LAND|CLEARED FOR THE OPTION|CLEARED FOR TAKEOFF)"),
        hold("HOLD (SHORT|POSITION)(?: " RWY ")?"), make("MAKE (LEFT|RIGHT) TRAFFIC(?: " RWY ")?"),
        unable("UNABLE(?: " RWY ")?"), wind("WIND (?:CALM|(\\d{3})/(\\d{1,3}))"),
        traffic("TRAFFIC (?:ON )?(.+)");
    Sentence s;
    s.tower = true;
    std::vector<Said> verbs;
    bool roger = false, unfit = false, numbered = false;
    const auto runway = [&](const std::ssub_match& m) {
        if (!m.matched) return;
        if (!s.runway.empty() && s.runway != m.str()) s.unread += " two runways";
        s.runway = m.str();
    };
    for (const std::string& part : parts(body)) {
        std::smatch m;
        if (std::regex_match(part, m, number)) {
            runway(m[1]);
            s.number = std::stoi(m[2]);
            numbered = true;
        } else if (std::regex_match(part, m, follow) &&
                   (!m[2].matched || readSpot(m[2], s.followAt))) {
            s.follow = m[1];
        } else if (std::regex_match(part, m, verb)) {
            runway(m[1]);
            const std::string v = m[2];
            verbs.push_back(v == "IN USE"                   ? Said::InUse
                            : v == "CONTINUE"               ? Said::Continue
                            : v == "CLEARED TO LAND"        ? Said::Land
                            : v == "CLEARED FOR THE OPTION" ? Said::LandOption
                                                            : Said::Takeoff);
        } else if (std::regex_match(part, m, hold)) {
            verbs.push_back(Said::Hold);
            s.position = m[1] == "POSITION";
            runway(m[2]);
        } else if (part == "GO AROUND") {
            verbs.push_back(Said::GoAround);
        } else if (part == "ROGER") {
            roger = true;
        } else if (std::regex_match(part, m, make)) {
            verbs.push_back(Said::Pattern);
            s.side = m[1] == "LEFT" ? -1 : 1;
            runway(m[2]);
        } else if (std::regex_match(part, m, unable)) {
            verbs.push_back(Said::Unable);
            runway(m[1]);
        } else if (part == "TOO SHORT" || part == "NOT PAVED") {
            s.notPaved = part == "NOT PAVED";
            unfit = true;
        } else if (std::regex_match(part, m, wind)) {
            s.wind = true;
            if (m[1].matched) {
                s.windFromMagDeg = std::stoi(m[1]);
                s.windKt = std::stoi(m[2]);
            }
        } else if (std::regex_match(part, m, traffic) && readSpot(m[1], s.reason)) {
            // the reason
        } else if (std::regex_match(part, m, alone)) {
            runway(m[1]);
        } else {
            s.unread += " '" + part + "'";
        }
    }
    if (verbs.empty() && numbered) verbs.push_back(Said::Number);
    if (verbs.empty() && roger) verbs.push_back(Said::Roger);
    if (verbs.size() != 1) {
        s.unread += verbs.empty() ? " no instruction" : " two instructions";
        return s;
    }
    s.said = verbs[0];
    const bool clearance = s.said == Said::Land || s.said == Said::LandOption;
    if (numbered && !clearance && s.said != Said::Number) s.unread += " a number with it";
    if (roger && s.said != Said::Roger && s.said != Said::Pattern) s.unread += " ROGER with it";
    if (unfit != (s.said == Said::Unable)) s.unread += " UNABLE and its reason do not go together";
    if (!s.follow.empty() && !numbered) s.unread += " FOLLOW without a number";
    if (s.reason.where != Where::None && s.said != Said::Continue && s.said != Said::Hold &&
        s.said != Said::GoAround)
        s.unread += " a reason with it";
    return s;
}

// Whether that is how this instruction is read back. A runway only the read back has is taken.
bool readBack(Sentence& s, const std::string& text) {
    const std::string r = "(?: " RWY ")?";
    std::string form;
    switch (s.said) {
    case Said::InUse: form = RWY; break;
    case Said::Continue: form = "CONTINUING " RWY; break;
    case Said::Number: form = RWY ", NUMBER " + std::to_string(s.number); break;
    case Said::Land: form = "(?:" RWY " )?CLEARED TO LAND" + r; break;
    case Said::LandOption: form = "(?:" RWY " )?CLEARED FOR THE OPTION" + r; break;
    case Said::Takeoff: form = "(?:" RWY " )?CLEARED FOR TAKEOFF" + r; break;
    case Said::Hold: form = s.position ? "HOLDING POSITION" + r : "HOLDING SHORT " RWY; break;
    case Said::GoAround: form = "GOING AROUND" + r; break;
    case Said::Pattern: form = std::string(s.side < 0 ? "LEFT" : "RIGHT") + " TRAFFIC " RWY; break;
    case Said::Unable: form = "ROGER"; break;
    default: return false;
    }
    std::smatch m;
    if (!std::regex_match(text, m, std::regex(form))) return false;
    for (size_t i = 1; i < m.size(); ++i) {
        if (!m[i].matched) continue;
        if (!s.runway.empty() && s.runway != m[i].str()) return false;
        s.runway = m[i].str();
    }
    return true;
}

Sentence readPlayer(const std::string& station, const std::string& body, const std::string& me) {
    static const std::regex miles("(\\d+) MILES? (NORTH|NORTHEAST|EAST|SOUTHEAST|SOUTH|SOUTHWEST|"
                                  "WEST|NORTHWEST), INBOUND"),
        ready("READY FOR DEPARTURE " RWY);
    static constexpr const char* kCompass[8] = {"NORTH", "NORTHEAST", "EAST", "SOUTHEAST",
                                                "SOUTH", "SOUTHWEST", "WEST", "NORTHWEST"};
    Sentence s;
    s.station = station;
    if (body == "SAY AGAIN, " + me) {
        s.said = Said::SayAgain;
        return s;
    }
    if (body.rfind(me + ", ", 0) != 0) {
        s.unread = " not the player's call sign: " + body;
        return s;
    }
    std::string rest = body.substr(me.size() + 2);
    static const std::string option = ", FOR THE OPTION";
    bool wantsOption = false;
    if (rest.size() > option.size() &&
        rest.compare(rest.size() - option.size(), option.size(), option) == 0) {
        rest.resize(rest.size() - option.size());
        wantsOption = true;
    }
    const Said inbound = wantsOption ? Said::Option : Said::Inbound;
    std::smatch m;
    std::string leg = rest;
    if (leg.size() > 9 && leg.compare(leg.size() - 9, 9, ", INBOUND") == 0)
        leg.resize(leg.size() - 9);
    if (std::regex_match(rest, m, miles)) {
        s.said = inbound;
        s.at.where = Where::Miles;
        s.at.miles = std::stoi(m[1]);
        for (int i = 0; i < 8; ++i)
            if (m[2] == kCompass[i]) s.at.compass = i;
    } else if (rest == "OVERHEAD, INBOUND") {
        s.said = inbound;
        s.at.where = Where::Overhead;
    } else if (readSpot(leg, s.at) && s.at.where != Where::OnRunway &&
               s.at.where != Where::Departing && !s.at.runway.empty()) {
        s.said = inbound;
        s.runway = s.at.runway;
    } else if (!wantsOption && std::regex_match(rest, m, ready)) {
        s.said = Said::Ready;
        s.runway = m[1];
    } else if (!wantsOption && rest == "GOING AROUND") {
        s.said = Said::GoingAround;
    } else if (!wantsOption && rest == "LEAVING THE AREA") {
        s.said = Said::Leaving;
    } else {
        s.unread = " '" + rest + "'";
    }
    return s;
}

// Both rows of an exchange with the player. "{ST} TOWER, {ME}, ..." is the player, in one row or
// two. "{ST} TOWER: {ME}, ..." or "TOWER: {ME}, ..." is the tower: one row and the read back, which
// ends with the call sign, or two rows of its own. ROGER alone has no read back.
Sentence readRows(const std::array<std::string, 2>& rows, const std::string& me) {
    static const std::regex player("(.+?) TOWER, (.+)"), tower("(?:(.+?) TOWER|TOWER): (.+)");
    const auto trimmed = [](std::string s) {
        while (!s.empty() && s.back() == ' ') s.pop_back();
        return s;
    };
    const std::string row0 = trimmed(rows[0]), row1 = trimmed(rows[1]);
    const std::string whole = row1.empty() ? row0 : row0 + " " + row1;
    std::smatch m;
    if (std::regex_match(whole, m, player)) return readPlayer(m[1], m[2], me);
    const std::string mine = ", " + me;
    const bool back = row1.size() > mine.size() &&
                      row1.compare(row1.size() - mine.size(), mine.size(), mine) == 0;
    const std::string line = back ? row0 : whole;
    Sentence bad;
    bad.tower = true;
    if (!std::regex_match(line, m, tower)) return bad.unread = " no header", bad;
    const std::string station = m[1], after = m[2];
    if (after.rfind(me + ", ", 0) != 0) return bad.unread = " not to " + me, bad;
    Sentence s = readInstruction(after.substr(me.size() + 2));
    s.station = station;
    s.continued = !back && !row1.empty();
    if (!s.unread.empty()) return s;
    if (back) {
        if (!readBack(s, row1.substr(0, row1.size() - mine.size())))
            s.layout.push_back("not the read back of that: " + row1);
    } else if (row1.empty() && s.said != Said::Roger) {
        s.layout.push_back("no read back");
    }
    // The wind: only a landing clearance behind somebody may leave it out, when it takes both
    // rows, and then also where that one is.
    const bool clearance = s.said == Said::Land || s.said == Said::LandOption;
    const bool behind = clearance && s.number > 0 && !s.follow.empty() && s.continued;
    const bool has = clearance || s.said == Said::Takeoff || s.said == Said::InUse;
    if (has && !s.wind && !behind) s.layout.push_back("no wind");
    if (!has && s.wind) s.layout.push_back("a wind with it");
    if (!s.follow.empty() && s.followAt.where == Where::None && !(behind && !s.wind))
        s.layout.push_back("FOLLOW without where");
    return s;
}

#undef RWY

// ---- the checker --------------------------------------------------------------------------------

struct Figures {
    std::array<unsigned, kSaid> said{};
    unsigned presses = 0, superseded = 0, pressesExcused = 0;
    unsigned takeoffPromises = 0, takeoffKept = 0, takeoffVoid = 0;
    unsigned landPromises = 0, landKept = 0, landVoid = 0, tooLate = 0;
    unsigned numberAllowed = 0;  // NUMBER one off, with two arriving within 20 s of each other
    unsigned answers = 0;
    unsigned rogers = 0;  // ROGER alone because nothing stood within 8 s
    std::vector<std::string> objections;

    void add(const Figures& f) {
        for (size_t i = 0; i < said.size(); ++i) said[i] += f.said[i];
        presses += f.presses;
        superseded += f.superseded;
        pressesExcused += f.pressesExcused;
        takeoffPromises += f.takeoffPromises;
        takeoffKept += f.takeoffKept;
        takeoffVoid += f.takeoffVoid;
        landPromises += f.landPromises;
        landKept += f.landKept;
        landVoid += f.landVoid;
        tooLate += f.tooLate;
        numberAllowed += f.numberAllowed;
        answers += f.answers;
        rogers += f.rogers;
        objections.insert(objections.end(), f.objections.begin(), f.objections.end());
    }
};

// The player or an aircraft as seen from one runway.
struct Rel {
    double x = 0, y = 0;  // metres from the threshold along the landing direction, right of it
    double offDeg = 0;    // track from the landing direction
    double upFt = 0;      // above the threshold
    bool air = false;
    double vsFpm = 0, gsKt = 0;

    double dNm() const { return -x / kNm; }
    // Roughly lined up, as generously as somebody would say "final" of it.
    bool final() const {
        return air && x < 100 && std::fabs(offDeg) < 30 && std::fabs(y) < 0.2 * -x + 250;
    }
    bool base(int side) const {
        return air && x < 800 && side * y > 0 && std::fabs(y) < 4 * kNm &&
               std::fabs(wrap180(offDeg + side * 90)) < 60;
    }
    bool downwind(int side) const {
        return air && side * y > 0 && std::fabs(y) > 0.1 * kNm && std::fabs(y) < 3.5 * kNm &&
               std::fabs(wrap180(offDeg - 180)) < 45;
    }
    bool on(Where w) const {
        return w == Where::LeftBase        ? base(-1)
               : w == Where::RightBase     ? base(1)
               : w == Where::LeftDownwind  ? downwind(-1)
               : w == Where::RightDownwind ? downwind(1)
                                           : false;
    }
};

class TowerChecker {
public:
    TowerChecker(const std::vector<truth::Place>& places, std::string me, const TrafficType& type,
                 const TrafficWind& wind)
        : places_(places), me_(std::move(me)), type_(type), wind_(wind) {
        fields_.resize(places_.size());
        for (size_t i = 0; i < places_.size(); ++i) fields_[i].build(*places_[i].airport);
    }

    Figures figures;

    int contact() const { return contact_; }
    bool contactSure() const {
        return contact_ >= 0 && endingS_ < 0 &&
               airportNm(contact_, state_.player.latDeg, state_.player.lonDeg) <= 10.9;
    }

    // Card A9, for two of the traffic: "Somebody who rolls along a runway that does not conflict
    // is in nobody's way where it crosses one that does." Whether two are on pavements that
    // conflict only so: each moving along its own runway, and those two don't conflict.
    bool onlyCrossing() const {
        bool crossing = false;
        // On it, or still low over it (about to touch down, or just lifted off).
        const auto takes = [&](const truth::Craft& c, int k, double marginM) {
            return onRunway(c.place, k, c.pose, marginM) &&
                   (c.pose.onGround || c.pose.altMslFt - field(c.place).rw[k].thrElevFt < 500);
        };
        for (const truth::Craft& a : state_.craft)
            for (const truth::Craft& b : state_.craft) {
                if (a.id == 0 || b.id <= a.id || a.place != b.place || a.place < 0) continue;
                const accept::Field& f = field(a.place);
                bool touch = false;
                for (int k = 0; k < f.rw.count(); ++k)
                    for (int m = 0; m < f.rw.count(); ++m)
                        touch = touch || (f.conflict(k, m) && takes(a, k, 10) && takes(b, m, 10));
                if (!touch) continue;
                const auto rolls = [&](const truth::Craft& c) {
                    return c.runway >= 0 && takes(c, c.runway, 30) &&
                           (c.pose.gsKt > 1 || c.phase == FlowPhase::Landing);
                };
                if (f.conflict(a.runway, b.runway) || !rolls(a) || !rolls(b)) return false;
                crossing = true;
            }
        return crossing;
    }
    // The same sentence for the player: everybody on a pavement that conflicts with the one the
    // player is on is moving along a runway of its own that does not.
    bool onlyCrossingMe() const {
        bool crossing = false;
        for (const truth::Craft& c : state_.craft) {
            if (c.id == 0 || c.place < 0) continue;
            const accept::Field& f = field(c.place);
            for (int j = 0; j < f.rw.count(); ++j) {
                if (!onRunway(c.place, j, me(), 5)) continue;
                for (int k = 0; k < f.rw.count(); ++k) {
                    if (!f.conflict(j, k) || !onRunway(c.place, k, c.pose, 10) || !c.pose.onGround)
                        continue;
                    if (c.runway < 0 || f.conflict(c.runway, j) ||
                        !onRunway(c.place, c.runway, c.pose, 30) ||
                        (c.pose.gsKt <= 1 && c.phase != FlowPhase::Landing))
                        return false;
                    crossing = true;
                }
            }
        }
        return crossing;
    }
    // The player's press, at the tick it is made.
    void press(PlayerCall call, double nowS) {
        if (pending_.call != PlayerCall::None) ++figures.superseded;
        // The answer to the one before may still be on its way.
        if (pending_.call != PlayerCall::None && pending_.lineS >= 0)
            staleS_ = pending_.callEndS + 15, staleAtS_ = pending_.atS;
        pending_ = {call, nowS, -1, -1, events_};
        ++figures.presses;
    }
    // Somebody else has the frequency.
    // A traffic's GO AROUND goes before the player's call and its answer: that time is not theirs.
    void traffic(double startS, double talkS, bool goAround = false) {
        if (goAround && pending_.call != PlayerCall::None) pending_.takenS += talkS + 1;
        if (startS < busyS_ - 0.05) object(startS, "traffic call", "two exchanges overlap");
        busyS_ = std::max(busyS_, startS + talkS);
    }

    // Every tick, before say().
    void observe(const truth::State& s) {
        state_ = s;
        const double t = s.simTimeS;
        const PlayerView& p = s.player;
        noteNearest(t);
        lookAtLanding(s);
        if (s.gpws || s.timeScale > 1) noisyS_ = t;
        if (s.gpws || s.timeScale > 1 || landing_) quietS_ = t;
        if (started_) {
            lookAtFlight(s);
            lookAtContact(s);
            lookAtPromises(s);
            lookAtPress(s);
            lookForMissing(s);
        } else {
            lowFt_ = peakFt_ = p.altMslFt;
            started_ = true;
        }
        onGround_ = p.onGround;
        for (size_t i = 0; i < s.craft.size(); ++i) before_[i] = s.craft[i];
        inUseBefore_ = s.inUse;
    }

    // The exchange that begins now; returns what was read.
    Sentence say(const std::array<std::string, 2>& rows, const truth::State& s) {
        const double t = s.simTimeS;
        const double talkS =
            std::max(2.5, static_cast<double>(rows[0].size() + rows[1].size()) / 14.0);
        const Sentence w = readRows(rows, me_);
        text_ = "\"" + rows[0] + "\" / \"" + rows[1] + "\"";
        state_ = s;
        ++figures.said[static_cast<size_t>(w.said)];
        for (const std::string& row : rows) {
            if (row.size() > 50) no("row of " + std::to_string(row.size()) + " characters");
            if (row.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789 ,:/-.") !=
                std::string::npos)
                no("characters the HUD doesn't have");
        }
        if (t < busyS_ - 0.05) no("two exchanges overlap");
        if (w.said != Said::GoAround) {
            if (s.gpws) no("begins while GPWS talks");
            if (s.timeScale > 1) no("begins above 1x");
            if (landing_) no("begins below 200 ft on the landing");
        }
        for (const std::string& what : w.layout) no(what);
        if (!w.unread.empty())
            no("not understood:" + w.unread);
        else if (w.tower)
            tower(w, t);
        else
            player(w, t, talkS);
        busyS_ = std::max(busyS_, t + talkS);
        return w;
    }

    void finish() {
        figures.takeoffVoid += takeoff_.on ? 1 : 0;
        figures.landVoid += land_.on ? 1 : 0;
    }

private:
    struct Press {
        PlayerCall call = PlayerCall::None;
        double atS = 0, lineS = -1, callEndS = -1;
        unsigned events = 0;
        double takenS = 0;  // of the frequency since, by GO AROUND calls of the traffic
    };
    struct Promise {
        bool on = false;
        int place = -1, runway = -1;
        double sinceS = 0;
        double awayS = -1;      // takeoff: away from the runway since
        double occupiedS = -1;  // landing: the runway has been occupied since
        double below100S = -1;  // landing: the player is below 100 ft since
        double lastX = -1e9;    // landing: along the runway a tick ago
    };
    struct Cleared {
        bool on = false;
        std::string runway;
    };

    void object(double t, const std::string& rows, const std::string& why) {
        char head[200];
        const PlayerView& p = state_.player;
        double nm = -1;
        if (contact_ >= 0) nm = airportNm(contact_, p.latDeg, p.lonDeg);
        std::snprintf(head, sizeof head, "t=%.1f ", t);
        char tail[200];
        std::snprintf(tail, sizeof tail, " [contact %s %.1f NM, %.0f ft %s, %.0f kt, track %.0f]",
                      contact_ >= 0 ? name(contact_).c_str() : "none", nm, p.altMslFt,
                      p.onGround ? "ground" : "air", static_cast<double>(p.gsKt),
                      wrap360(radToDeg(static_cast<double>(p.trackTrueRad))));
        figures.objections.push_back(head + rows + ": " + why + tail);
    }
    void no(const std::string& why) { object(state_.simTimeS, text_, why); }
    void need(bool ok, const char* why) {
        if (!ok) no(why);
    }

    // ---- geometry -------------------------------------------------------------------------------

    const std::string& name(int place) const { return places_[static_cast<size_t>(place)].name; }
    const accept::Field& field(int place) const { return fields_[static_cast<size_t>(place)]; }
    const Airport& airport(int place) const { return *field(place).airport; }
    double airportNm(int place, double latDeg, double lonDeg) const {
        return accept::distNm(airport(place).latDeg, airport(place).lonDeg, latDeg, lonDeg);
    }
    int runwayOf(int place, const std::string& ident) const {
        const auto& all = airport(place).runways;
        for (size_t i = 0; i < all.size(); ++i)
            if (all[i].ident == ident) return static_cast<int>(i);
        return -1;
    }
    bool open(int place, double t) const {
        const truth::Place& p = places_[static_cast<size_t>(place)];
        if (!p.tower) return false;
        if (p.openMin == p.closeMin) return true;
        const int now = (truth::kNoon + static_cast<int>(std::floor(t / 60))) % 1440;
        return p.openMin < p.closeMin ? now >= p.openMin && now < p.closeMin
                                      : now >= p.openMin || now < p.closeMin;
    }
    Rel rel(int place, int r, const TrafficPose& p) const {
        const accept::Field& f = field(place);
        const RunwayPos q = f.rw.position(r, p.latDeg, p.lonDeg);
        Rel o;
        o.x = q.alongM;
        o.y = q.rightM;
        o.offDeg = wrap180(radToDeg(static_cast<double>(p.trackTrueRad) - f.rw[r].courseTrueRad));
        o.upFt = p.altMslFt - f.rw[r].thrElevFt;
        o.air = !p.onGround;
        o.vsFpm = p.vsFpm;
        o.gsKt = p.gsKt;
        return o;
    }
    TrafficPose me() const { return truth::poseOf(state_.player); }
    bool onRunway(int place, int r, const TrafficPose& p, double marginM) const {
        const accept::Field& f = field(place);
        return onPavement(f.rw[r], f.rw.position(r, p.latDeg, p.lonDeg), marginM);
    }
    bool onConflicting(int place, int r, const TrafficPose& p, double marginM) const {
        for (int j = 0; j < field(place).rw.count(); ++j)
            if (field(place).conflict(r, j) && onRunway(place, j, p, marginM)) return true;
        return false;
    }
    // On a pavement that conflicts with this runway, and not merely crossing it on the way along a
    // runway that doesn't (card: "nobody's way").
    bool inTheWay(int place, int r) const {
        for (const truth::Craft& c : state_.craft) {
            if (c.id == 0 || !c.pose.onGround || !onConflicting(place, r, c.pose, 0)) continue;
            bool along = false;
            for (int k = 0; k < field(place).rw.count(); ++k) {
                const double off = std::fabs(
                    wrap180(radToDeg(c.pose.trackTrueRad - field(place).rw[k].courseTrueRad)));
                along = along || (!field(place).conflict(r, k) && onRunway(place, k, c.pose, 0) &&
                                  (off < 20 || off > 160) &&
                                  (c.pose.gsKt > 5 || c.phase == FlowPhase::Landing));
            }
            if (!along) return true;
        }
        return false;
    }
    // How far outside the pavement, 0 on it.
    double outsideM(int place, int r, const TrafficPose& p) const {
        const RunwayEnd& e = field(place).rw[r];
        const RunwayPos q = field(place).rw.position(r, p.latDeg, p.lonDeg);
        return std::hypot(std::max({e.startM - q.alongM, q.alongM - e.endM, 0.0}),
                          std::max(std::fabs(q.rightM) - e.halfWidthM, 0.0));
    }
    // Card: "Of parallel runways the player is lined up with the one whose centerline is nearest,
    // and that changes when another is nearer by 30 m, or by 300 m when they are more than 2,500
    // ft apart". kept_ is the one it is, of each place.
    bool parallels(int place, int a, int b) const {
        const double off =
            wrapPi(field(place).rw[a].courseTrueRad - field(place).rw[b].courseTrueRad);
        return std::fabs(off) <= degToRad(15);
    }
    double changeM(int place, int a, int b) const {
        return field(place).conflict(a, b) ? 30 : 300;  // conflicting: 2,500 ft apart or less
    }
    // Lined up with this runway, and it is the one of the parallels.
    bool linedUp(int place, int r) const {
        const Rel o = rel(place, r, me());
        if (!o.air || o.x > 300 || std::fabs(o.offDeg) > 15.5 ||
            std::fabs(o.y) > 150 + 0.05 * std::max(0.0, -o.x))
            return false;
        const int kept = kept_[static_cast<size_t>(place)];
        if (kept >= 0) return kept == r || !parallels(place, r, kept);
        for (int j = 0; j < field(place).rw.count(); ++j) {
            const Rel q = rel(place, j, me());
            if (j != r && std::fabs(q.offDeg) <= 15.5 &&
                std::fabs(q.y) + changeM(place, r, j) < std::fabs(o.y))
                return false;
        }
        return true;
    }
    // Enough to be given a clearance: the final the radio and the tower share (card: Legs.h), of
    // parallel runways the kept one, or the one that was within the 3 s of the intent and the 2 s
    // of certainty. linedUp is the narrower one, under which a clearance is owed.
    bool onFinalOf(const Rel& o) const {
        return o.air && o.x <= 300 && std::fabs(o.offDeg) <= 15.5 &&
               std::fabs(o.y) <= 61 + 0.1 * std::max(0.0, -o.x);
    }
    // Still arriving there: in the wider cone the book goes by, and not climbing.
    bool arriving(const Rel& o) const {
        return o.air && o.x <= 300 && o.dNm() <= 10 && std::fabs(o.offDeg) <= 30 &&
               std::fabs(o.y) <= 61 + 0.27 * std::max(0.0, -o.x) && state_.player.vsFpm <= 200;
    }
    void noteNearest(double t) {
        nearestS_.resize(places_.size());
        kept_.resize(places_.size(), -1);
        for (size_t place = 0; place < places_.size(); ++place) {
            const int at = static_cast<int>(place);
            int best = -1;
            double bestM = 0;
            for (int j = 0; j < field(at).rw.count(); ++j) {
                const Rel o = rel(at, j, me());
                if (onFinalOf(o) && (best < 0 || std::fabs(o.y) < bestM)) {
                    best = j;
                    bestM = std::fabs(o.y);
                }
            }
            int& kept = kept_[place];
            if (kept >= 0 && !arriving(rel(at, kept, me()))) kept = -1;
            if (best >= 0 && (kept < 0 || !parallels(at, kept, best) ||
                              bestM + changeM(at, kept, best) <= std::fabs(rel(at, kept, me()).y)))
                kept = best;
            if (kept >= 0 && onFinalOf(rel(at, kept, me())))
                nearestS_[place][static_cast<size_t>(kept)] = t + 1;
        }
    }
    bool onItsFinal(int place, int r) const {
        const double atS = nearestS_[static_cast<size_t>(place)][static_cast<size_t>(r)];
        return onFinalOf(rel(place, r, me())) && atS > 0 && state_.simTimeS + 1 - atS <= 5.05;
    }
    int linedRunway(int place) const {
        for (int r = 0; r < field(place).rw.count(); ++r)
            if (linedUp(place, r) && rel(place, r, me()).dNm() < 8) return r;
        return -1;
    }
    bool suits(int place, int r) const {
        const Runway& way = airport(place).runways[static_cast<size_t>(r)];
        return way.lengthFt >= type_.minRunwayFt && (way.hard || !type_.hardRunwayOnly);
    }
    // Feet of runway ahead of the player, for a takeoff from where it stands.
    double aheadFt(int place, int r) const {
        const RunwayEnd& way = field(place).rw[r];
        const double alongM = rel(place, r, me()).x;
        return std::min<double>(airport(place).runways[static_cast<size_t>(r)].lengthFt,
                                mToFt(std::max(0.0, way.endM - alongM)));
    }
    double steepDeg(const Rel& o) const {
        return radToDeg(std::atan2(ftToM(o.upFt), std::max(1.0, -o.x)));
    }
    double limitDeg() const { return type_.jet() ? 4.5 : 6.5; }

    // ---- the others -----------------------------------------------------------------------------

    template <class Fits> bool anyCraft(int place, const Fits& fits) const {
        for (const truth::Craft& c : state_.craft)
            if (c.id != 0 && c.place == place && c.runway >= 0 && fits(c)) return true;
        return false;
    }
    bool occupied(int place, int r, double marginM) const {
        for (const truth::Craft& c : state_.craft)
            if (c.id != 0 && c.pose.onGround && onConflicting(place, r, c.pose, marginM))
                return true;
        return false;
    }
    bool starting(int place, int r) const {
        return anyCraft(place, [&](const truth::Craft& c) {
            return c.pose.onGround && field(place).conflict(r, c.runway) &&
                   (c.phase == FlowPhase::Rolling || c.phase == FlowPhase::LiningUp);
        });
    }
    bool departing(int place, int r) const {
        for (const truth::Craft& c : state_.craft) {
            if (c.id == 0 || c.place != place) continue;
            if (c.pose.onGround) {
                if (onConflicting(place, r, c.pose, 15) &&
                    (c.pose.gsKt > 5 || c.phase == FlowPhase::Rolling ||
                     c.phase == FlowPhase::LiningUp))
                    return true;
                continue;
            }
            for (int j = 0; j < field(place).rw.count(); ++j) {
                const auto it = leftS_.find({c.id, j});
                if (field(place).conflict(r, j) && it != leftS_.end() &&
                    state_.simTimeS - it->second < 90 && c.pose.vsFpm > 0)
                    return true;
            }
        }
        return false;
    }
    // Somebody airborne to that runway or a conflicting one within so far or so soon. A jet that is
    // still slowing takes longer than its speed now says: byBook asks for the book's time too.
    bool onFinalWithin(int place, int r, double nm, double secs, bool byBook = false) const {
        return anyCraft(place, [&](const truth::Craft& c) {
            if (!field(place).conflict(r, c.runway) || c.phase != FlowPhase::Approach) return false;
            const Rel o = rel(place, c.runway, c.pose);
            // TRAFFIC.md: "more than 1 NM over what is left of the final means turned away".
            const double nowS = o.dNm() * 3600 / std::max(o.gsKt, 40.0);
            return o.final() && o.vsFpm < 300 && c.bookNm <= o.dNm() + 1 &&
                   (o.dNm() < nm || std::max(nowS, byBook ? c.bookS : -1.0) < secs);
        });
    }
    // ... or still turning onto one, with that much left to fly by the book.
    bool bookedWithin(int place, int r, double nm, double secs) const {
        return anyCraft(place, [&](const truth::Craft& c) {
            return field(place).conflict(r, c.runway) && c.phase == FlowPhase::Approach &&
                   !c.pose.onGround && c.bookNm > 0 &&
                   (c.bookNm < nm || c.bookNm * 3600 / std::max(c.pose.gsKt * 1.0, 40.0) < secs);
        });
    }
    // Traffic ahead of the player to the threshold, on runways that conflict: surely, at most, and
    // by the nearest estimate.
    struct Ahead {
        int sure = 0, most = 0, likely = 0;
    };
    Ahead ahead(int place, int r, double myNm, double myKt) const {
        Ahead n;
        const double mineS = myNm * 3600 / std::max(myKt, 40.0);
        for (const truth::Craft& c : state_.craft) {
            if (c.id == 0 || c.place != place || c.runway < 0 ||
                !field(place).conflict(r, c.runway))
                continue;
            const Rel o = rel(place, c.runway, c.pose);
            if (!o.air) {
                n.most += c.phase == FlowPhase::Landing ? 1 : 0;
                continue;
            }
            if (c.phase != FlowPhase::Approach && c.phase != FlowPhase::Landing) continue;
            if (c.phase == FlowPhase::Landing && o.x > 0) {  // over the runway: in no sequence
                ++n.most;
                continue;
            }
            const bool lined = o.final();
            const double toGoNm = lined ? std::max(0.0, o.dNm()) : c.bookNm;
            if (toGoNm < 0) {
                ++n.most;
                continue;
            }
            if (lined && o.vsFpm > 300) continue;  // climbing away
            if (lined && c.bookNm > toGoNm + 1) {  // sent another way
                ++n.most;
                continue;
            }
            const double theirsS = toGoNm * 3600 / std::max(o.gsKt, 40.0);
            n.sure += theirsS < mineS - 20 ? 1 : 0;
            n.most += theirsS < mineS + 20 ? 1 : 0;
            n.likely += theirsS < mineS ? 1 : 0;
        }
        return n;
    }
    // A place of the traffic is true of some aircraft (of that type, if one is named).
    bool somebodyAt(int place, int r, const Spot& spot, const std::string& type, double nearerNm) {
        if (spot.where == Where::OnRunway) return occupied(place, r, 15);
        if (spot.where == Where::Departing) return departing(place, r);
        return anyCraft(place, [&](const truth::Craft& c) {
            if (!(type.empty() ? field(place).conflict(r, c.runway) : c.runway == r)) return false;
            if (!type.empty() && c.type != type) return false;
            const Rel o = rel(place, c.runway, c.pose);
            const double toGo = o.final() ? o.dNm() : c.bookNm;
            if (nearerNm >= 0 && !(c.pose.onGround && c.phase == FlowPhase::Landing) &&
                !(toGo >= 0 && toGo < nearerNm + 0.3))
                return false;
            if (spot.where == Where::None) return true;  // left out for room
            if (spot.where == Where::Final)
                return o.final() &&
                       (spot.miles > 0 ? std::fabs(o.dNm() - spot.miles) <= 0.7 : o.dNm() < 2.4);
            return o.on(spot.where);
        });
    }

    // ---- the player's line ----------------------------------------------------------------------

    static Said saidFor(PlayerCall call) {
        switch (call) {
        case PlayerCall::Inbound:
        case PlayerCall::OtherTower: return Said::Inbound;
        case PlayerCall::Option: return Said::Option;
        case PlayerCall::Ready: return Said::Ready;
        case PlayerCall::GoingAround: return Said::GoingAround;
        case PlayerCall::SayAgain: return Said::SayAgain;
        case PlayerCall::Leaving: return Said::Leaving;
        case PlayerCall::None: break;
        }
        return Said::Unread;
    }

    void player(const Sentence& w, double t, double talkS) {
        if (pending_.call == PlayerCall::None) return no("the player speaks without a press");
        if (pending_.lineS >= 0) return no("two sentences for one press");
        need(w.said == saidFor(pending_.call), "not what was pressed");
        need(t >= busyS_ + 1 - 0.05, "less than 1 s after the exchange before");
        pending_.lineS = t;
        pending_.callEndS = t + talkS;
        ++calls_;
        int place = -1;
        for (size_t i = 0; i < places_.size(); ++i)
            if (places_[i].name == w.station && places_[i].tower) place = static_cast<int>(i);
        if (place < 0) return no("no tower of that name");
        need(open(place, t) || open(place, t - 1.5), "that tower is closed");
        const PlayerView& p = state_.player;
        const double nm = airportNm(place, p.latDeg, p.lonDeg);
        if (w.said != Said::Leaving && w.said != Said::SayAgain) need(nm <= 10.2, "beyond 10 NM");
        // A call after the contact's end, a takeoff or a stop, begins a new one.
        const bool over = endingS_ >= 0 || (tookOff_ && !p.onGround) ||
                          (landedS_ >= 0 && p.onGround && (!option_ || p.gsKt < 1));
        if (contact_ != place || over) {
            endContact();
            contact_ = place;
            newApproach();
        }
        endingS_ = -1;
        int r = -1;
        if (!w.runway.empty() && (r = runwayOf(place, w.runway)) < 0)
            return no("no runway " + w.runway + " there");
        if (w.said == Said::Ready) {
            need(p.onGround && outsideM(place, r, me()) <= 100, "not at that runway");
            readyRunway_ = r;
            landedS_ = -1;  // this call begins a departure: a stop no longer ends the contact
        }
        if (w.said == Said::GoingAround) newApproach();  // ends the clearance and what was told
        if (w.said == Said::Option) option_ = true;
        if (w.said == Said::Leaving) leavingS_ = t;
        if (w.at.where == Where::Miles) {
            need(std::fabs(nm - w.at.miles) <= 0.6, "wrong miles");
            const double magDeg =
                radToDeg(initialBearingTrueRad(airport(place).latDeg, airport(place).lonDeg,
                                               p.latDeg, p.lonDeg)) -
                kMagVarDeg;
            need(nm <= 2 || std::fabs(wrap180(w.at.compass * 45 - magDeg)) <= 30,
                 "wrong direction");
        } else if (w.at.where == Where::Overhead) {
            need(nm <= 2.1, "not overhead");
        } else if (w.at.where == Where::Final) {
            const Rel o = rel(place, r, me());
            need(o.final(), "not on that final");
            need(w.at.miles > 0 ? std::fabs(o.dNm() - w.at.miles) <= 0.6 : o.dNm() < 2.1,
                 "wrong miles on final");
        } else if (w.at.where != Where::None) {
            need(rel(place, r, me()).on(w.at.where), "not on that leg");
        }
    }

    // ---- the tower's sentence -------------------------------------------------------------------

    void tower(const Sentence& w, double t) {
        if (contact_ < 0) return no("the tower speaks without contact");
        const int place = contact_;
        if (!w.station.empty()) need(w.station == name(place), "another station");
        need(open(place, t) || open(place, t - 1.5), "the tower is closed");

        const bool clearance =
            w.said == Said::Land || w.said == Said::LandOption || w.said == Said::Takeoff;
        const bool mayUnasked = clearance || w.said == Said::GoAround;
        bool answer = false;
        if (pending_.call != PlayerCall::None && pending_.lineS >= 0) {
            answer = true;
            ++figures.answers;
            // Nothing else stood within 8 s of these calls; LEAVING and GOING AROUND are
            // answered so anyway.
            if (w.said == Said::Roger && pending_.call != PlayerCall::GoingAround &&
                pending_.call != PlayerCall::Leaving)
                ++figures.rogers;
            need(t >= pending_.callEndS + 1 - 0.05, "answers within 1 s of the call");
            need(t <= pending_.callEndS + 15 + pending_.takenS,
                 "answers more than 15 s after the call");
            pending_ = {};
            answeredS_ = t;
        } else if (staleS_ > -1e9 &&
                   (t <= staleS_ || (quietS_ >= staleAtS_ && t <= quietS_ + 15))) {
            // (Or quiet has held it back.)
            answer = true;
            staleS_ = -1e9;
            answeredS_ = t;
        } else if (!mayUnasked) {
            no(t - answeredS_ < 30 ? "two sentences for one press" : "said without being asked");
        }

        int r = -1;
        if (!w.runway.empty()) {
            r = runwayOf(place, w.runway);
            if (r < 0) return no("no runway " + w.runway + " there");
        } else if (w.said == Said::Hold && w.position) {
            for (int j = 0; j < field(place).rw.count(); ++j)
                if (r < 0 && onRunway(place, j, me(), 15)) r = j;
            if (r < 0) return no("HOLD POSITION, and not on a runway");
        } else if (w.said != Said::Roger && w.said != Said::GoAround) {
            return no("names no runway");
        } else {
            r = land_.on ? land_.runway : linedRunway(place);
        }
        const std::string ident = r < 0 ? "" : airport(place).runways[static_cast<size_t>(r)].ident;

        // Nothing twice, nothing taken back, one go around.
        if (w.said == Said::GoAround) {
            need(!wentAround_, "GO AROUND twice in one approach");
            wentAround_ = true;
            cleared_ = {};
        }
        const std::string key = std::to_string(static_cast<int>(w.said)) + " " + ident;
        const auto told = told_.find(key);
        need(told == told_.end() || (answer && told->second != calls_),
             "the same again, and not asked for");
        told_[key] = calls_;
        if (clearance) otherEnded(w.said, r, ident);
        if (cleared_.on && cleared_.runway == ident && !mayUnasked && !answer &&
            w.said != Said::Pattern && w.said != Said::Roger)
            no("takes the clearance back");

        if (w.wind) {
            const double magDeg = wrap360(wind_.fromTrueDeg - kMagVarDeg);
            if (w.windKt == 0 && w.windFromMagDeg == 0) {
                need(wind_.kt < 0.5f, "not calm");
            } else {
                need(w.windFromMagDeg % 10 == 0 &&
                         std::fabs(wrap180(w.windFromMagDeg - magDeg)) <= 5.001,
                     "wrong wind direction");
                need(std::fabs(w.windKt - wind_.kt) <= 0.501, "wrong wind speed");
            }
        }
        int reasonRunway = r;
        if (!w.reason.runway.empty()) {
            reasonRunway = runwayOf(place, w.reason.runway);
            if (reasonRunway < 0) return no("no runway " + w.reason.runway + " there");
        }
        if (w.reason.where != Where::None && reasonRunway >= 0)
            need(somebodyAt(place, reasonRunway, w.reason, "", -1),
                 w.reason.where == Where::OnRunway    ? "nobody is on the runway"
                 : w.reason.where == Where::Departing ? "nobody is departing"
                                                      : "no traffic there");

        switch (w.said) {
        case Said::InUse: {
            const size_t i = static_cast<size_t>(place);
            need((i < state_.inUse.size() && state_.inUse[i] == r) ||
                     (i < inUseBefore_.size() && inUseBefore_[i] == r),
                 "not the runway in use");
            break;
        }
        case Said::Number: sequence(w, place, r); break;
        case Said::Land:
        case Said::LandOption: {
            const Rel o = rel(place, r, me());
            need(onItsFinal(place, r), "cleared, and not lined up with it");
            need(-o.x < 500 || steepDeg(o) <= limitDeg() + 0.2, "cleared, and too steep");
            need(suits(place, r), "cleared to a runway the type cannot use");
            if (w.number > 0)
                sequence(w, place, r);
            else
                need(ahead(place, r, std::max(0.0, o.dNm()), o.gsKt).sure == 0,
                     "no number, but somebody is ahead");
            cleared_ = {true, ident};
            option_ = w.said == Said::LandOption;
            land_ = {};
            land_.on = true;
            land_.place = place;
            land_.runway = r;
            land_.sinceS = t;
            land_.lastX = o.x;
            ++figures.landPromises;
            break;
        }
        case Said::Takeoff:
            need(state_.player.onGround && outsideM(place, r, me()) <= 100,
                 "cleared for takeoff, and not at the runway");
            need(state_.player.gsKt < 10, "cleared for takeoff while moving");
            need(!inTheWay(place, r), "cleared for takeoff, somebody is on the runway");
            need(!starting(place, r), "cleared for takeoff, somebody is rolling");
            // Asked when it is given; said again, the runway is already the player's, and the
            // promise watches who lands.
            if (!(takeoff_.on && takeoff_.place == place && takeoff_.runway == r))
                need(!onFinalWithin(place, r, 2.5, 80, true),
                     "cleared for takeoff, somebody on final");
            need(suits(place, r), "cleared from a runway the type cannot use");
            need(aheadFt(place, r) >= type_.minRunwayFt - 10,
                 "cleared with too little runway ahead");
            cleared_ = {true, ident};
            takeoff_ = {};
            takeoff_.on = true;
            takeoff_.place = place;
            takeoff_.runway = r;
            takeoff_.sinceS = t;
            ++figures.takeoffPromises;
            break;
        case Said::Hold:
            need(state_.player.onGround, "HOLD in the air");
            if (w.position)
                need(onRunway(place, r, me(), 15), "HOLD POSITION, and not on the runway");
            else
                need(!onRunway(place, r, me(), 0) && outsideM(place, r, me()) <= 150,
                     "HOLD SHORT, and on it or not at it");
            break;
        case Said::GoAround: {
            if (r < 0) return no("GO AROUND, and not on final");
            need(occupied(place, r, 15), "GO AROUND, and nobody is on the runway");
            const Rel o = rel(place, r, me());
            need(o.air && o.final() && o.dNm() < 3, "GO AROUND, and not on final");
            need(o.upFt >= 95, "GO AROUND below 100 ft");
            break;
        }
        case Said::Pattern:
            need(w.side == (rightTraffic(airport(place), ident) ? 1 : -1),
                 "the wrong side of the pattern");
            break;
        case Said::Unable: {
            const Runway& way = airport(place).runways[static_cast<size_t>(r)];
            const double leftFt = state_.player.onGround ? aheadFt(place, r) : way.lengthFt;
            need(w.notPaved ? type_.hardRunwayOnly && !way.hard : leftFt < type_.minRunwayFt,
                 w.notPaved ? "NOT PAVED is not so" : "TOO SHORT is not so");
            break;
        }
        default: break;
        }
    }

    // NUMBER n and whom to follow.
    void sequence(const Sentence& w, int place, int r) {
        const Rel o = rel(place, r, me());
        const double myNm = o.final()
                                ? std::max(0.0, o.dNm())
                                : (std::fabs(o.x) + 2 * std::fabs(o.y) + std::max(0.0, o.x)) / kNm;
        const Ahead n = ahead(place, r, myNm, o.gsKt);
        const int said = w.number - 1;
        need(w.number >= 2, "a number below 2");
        need(said >= n.sure && said <= n.most, "not that many are ahead");
        figures.numberAllowed += said != n.likely && said >= n.sure && said <= n.most ? 1 : 0;
        if (w.follow.empty()) return;
        need(somebodyAt(place, r, w.followAt, w.follow, myNm), "nobody to follow like that");
    }

    // ---- what happens --------------------------------------------------------------------------

    // Below 200 ft on the landing, until slow on the ground.
    void lookAtLanding(const truth::State& s) {
        const PlayerView& p = s.player;
        if (p.onGround) {
            landing_ = landing_ && p.gsKt > 30;
            return;
        }
        landing_ = false;
        if (p.altAglFt >= 200 || p.vsFpm > -50) return;
        for (size_t i = 0; i < places_.size() && !landing_; ++i)
            for (int r = 0; r < fields_[i].rw.count(); ++r) {
                const Rel o = rel(static_cast<int>(i), r, truth::poseOf(p));
                if (std::fabs(o.offDeg) < 20 &&
                    ((o.final() && o.dNm() < 1) ||
                     onRunway(static_cast<int>(i), r, truth::poseOf(p), 30)))
                    landing_ = true;
            }
    }

    // Card: "A clearance for another runway ends the one before: back on the first, the player is
    // given it anew, without asking." So saying that one again is no repeat.
    void otherEnded(Said said, int r, const std::string& ident) {
        for (auto it = told_.begin(); it != told_.end();) {
            const auto kind = static_cast<Said>(std::stoi(it->first));
            const bool clearance =
                kind == Said::Land || kind == Said::LandOption || kind == Said::Takeoff;
            if (clearance && it->first.substr(it->first.find(' ') + 1) != ident)
                it = told_.erase(it);
            else
                ++it;
        }
        if (takeoffFor_ >= 0 && takeoffFor_ != r) {
            endedTakeoff_ |= 1u << takeoffFor_;
            takeoffFor_ = -1;
        }
        endedTakeoff_ &= ~(1u << r);
        if (said == Said::Takeoff) takeoffFor_ = r;
    }
    void newApproach() {
        told_.clear();
        cleared_ = {};
        wentAround_ = false;
        lined_ = -1;
        takeoffFor_ = -1;
        endedTakeoff_ = 0;
        freeLandS_ = freeTakeoffS_ = 0;
        owedLand_ = owedTakeoff_ = sideStep_ = false;
        if (land_.on) ++figures.landVoid;
        land_.on = false;
    }
    void endContact() {
        contact_ = -1;
        endingS_ = -1;
        leavingS_ = -1;
        landedS_ = airborneS_ = -1;
        option_ = false;
        readyRunway_ = -1;
        staleS_ = -1e9;
        tookOff_ = false;
        newApproach();
    }

    // Takeoffs, landings, climbing away, another runway: what ends an approach or a departure.
    void lookAtFlight(const truth::State& s) {
        const double t = s.simTimeS;
        const PlayerView& p = s.player;
        if (onGround_ && !p.onGround) {
            ++events_;
            newApproach();
            lowFt_ = peakFt_ = p.altMslFt;
            airborneS_ = t;
            readyRunway_ = -1;
        }
        if (!onGround_ && p.onGround) {
            ++events_;
            landedS_ = t;
            newApproach();
        }
        if (!p.onGround) {
            if (peakFt_ - lowFt_ >= 200 && p.altMslFt > lowFt_ + 300) {
                newApproach();
                peakFt_ = lowFt_ = p.altMslFt;
            } else if (p.altMslFt > peakFt_ && peakFt_ - lowFt_ < 200) {
                peakFt_ = lowFt_ = p.altMslFt;
            } else {
                lowFt_ = std::min(lowFt_, p.altMslFt);
            }
        }
        if (contact_ < 0) return;
        const int r = linedRunway(contact_);
        if (r < 0 || r != lining_) {
            lining_ = r;
            liningS_ = t;
        } else if (t - liningS_ >= 2 && r != lined_) {
            // A side-step of a cleared player: the other clearance is owed at once.
            const bool stepped = lined_ >= 0 && cleared_.on && r >= 0;
            if (lined_ >= 0) newApproach();
            sideStep_ = stepped;
            lined_ = r;
        }
        bool near = !p.onGround;
        for (int j = 0; j < field(contact_).rw.count(); ++j)
            near = near || outsideM(contact_, j, me()) <= 150;
        if (!near && !away_) {
            ++events_;
            newApproach();
            readyRunway_ = -1;
        }
        away_ = !near;
    }

    // Contact ends without a word.
    void lookAtContact(const truth::State& s) {
        const double t = s.simTimeS;
        const PlayerView& p = s.player;
        if (contact_ < 0) return;
        bool ends = airportNm(contact_, p.latDeg, p.lonDeg) > 11.3;
        ends = ends || (!open(contact_, t) && !open(contact_, t - 2));
        // After a landing; with the option at a full stop.
        const bool down = landedS_ >= 0 && p.onGround && (option_ ? p.gsKt < 1 : t - landedS_ >= 2);
        // Airborne after a takeoff clearance.
        const bool gone = !p.onGround && airborneS_ >= 0 && t - airborneS_ >= 3 && tookOff_;
        // After LEAVING, once answered.
        const bool left = leavingS_ >= 0 && (answeredS_ > leavingS_ || t - leavingS_ > 25);
        if (down || gone || left) endingS_ = endingS_ < 0 ? t : endingS_;
        if (ends || (endingS_ >= 0 && t - endingS_ >= 0.5)) {
            ++events_;
            endContact();
        }
    }

    void lookAtPromises(const truth::State& s) {
        const double t = s.simTimeS;
        const PlayerView& p = s.player;
        for (size_t i = 0; i < s.craft.size(); ++i) {
            const truth::Craft& c = s.craft[i];
            const truth::Craft& was = before_[i];
            if (c.id == 0 || was.id != c.id || c.place < 0) continue;
            if (was.pose.onGround && !c.pose.onGround)
                for (int r = 0; r < field(c.place).rw.count(); ++r)
                    if (onRunway(c.place, r, was.pose, 15)) leftS_[{c.id, r}] = t;
            // Nobody starts or lands in front of a player cleared for takeoff.
            if (!takeoff_.on || c.place != takeoff_.place) continue;
            const bool there =
                c.pose.onGround && onConflicting(takeoff_.place, takeoff_.runway, c.pose, 0);
            const bool lands = there && !was.pose.onGround;
            const bool starts =
                there && ((c.phase == FlowPhase::Rolling && was.phase != FlowPhase::Rolling) ||
                          (was.pose.gsKt < 20 && c.pose.gsKt >= 20));
            if (lands || starts) {
                object(t, "cleared for takeoff",
                       std::string(c.callSign) + (lands ? " lands" : " starts") +
                           " in front of the player");
                takeoff_.on = false;
            }
        }
        if (takeoff_.on) {
            if (!p.onGround) {
                takeoff_.on = false;
                tookOff_ = true;
                ++figures.takeoffKept;
            } else if (outsideM(takeoff_.place, takeoff_.runway, me()) <= 120) {
                takeoff_.awayS = -1;
            } else if (takeoff_.awayS < 0) {
                takeoff_.awayS = t;
            } else if (t - takeoff_.awayS > 3) {
                takeoff_.on = false;
                ++figures.takeoffVoid;
            }
        }
        if (!land_.on) return;
        const Rel o = rel(land_.place, land_.runway, me());
        if (!occupied(land_.place, land_.runway, 0))
            land_.occupiedS = -1;
        else if (land_.occupiedS < 0)
            land_.occupiedS = t;
        if (o.upFt < 100 && land_.below100S < 0) land_.below100S = t;
        if (o.upFt >= 100) land_.below100S = -1;
        const bool crosses =
            land_.lastX < 0 && o.x >= 0 && o.air && std::fabs(o.y) < 60 && std::fabs(o.offDeg) < 15;
        land_.lastX = o.x;
        if (!crosses) return;
        land_.on = false;
        if (land_.occupiedS < 0 || wentAround_) {
            ++figures.landKept;
            return;
        }
        // Too late for a word: the runway was taken when the player was already all but there.
        const double lastS = land_.below100S < 0 ? t : land_.below100S;
        if (land_.occupiedS > lastS - 8 || noisyS_ >= land_.occupiedS) {
            ++figures.tooLate;
            return;
        }
        object(t, "cleared to land", "somebody is on the runway at the threshold, no GO AROUND");
    }

    // A press that fits is said within 10 s and answered within 25.
    void lookAtPress(const truth::State& s) {
        const double t = s.simTimeS;
        if (pending_.call == PlayerCall::None) return;
        // A press waits 20 s for its turn, and is rightly dropped when the frequency had none.
        const bool unsaid = pending_.lineS < 0 && t - pending_.atS > 21 + pending_.takenS;
        if (!unsaid && !(pending_.lineS >= 0 && t - pending_.callEndS > 20 + pending_.takenS))
            return;
        if (quietS_ >= pending_.atS || events_ != pending_.events ||
            (unsaid && busyS_ + 1 >= pending_.atS + 20))
            ++figures.pressesExcused;
        else
            object(t, "press at t=" + std::to_string(pending_.atS),
                   unsaid ? "the call was never made" : "no answer within 20 s");
        pending_ = {};
    }

    // A clearance that is owed: the runway and the frequency free for 15 s.
    void lookForMissing(const truth::State& s) {
        const PlayerView& p = s.player;
        const double t = s.simTimeS;
        if (!contactSure() || !open(contact_, t + 2) || pending_.call != PlayerCall::None ||
            s.gpws || s.timeScale > 1) {
            freeLandS_ = freeTakeoffS_ = 0;
            return;
        }
        const bool talk = t < busyS_ + 1;
        const int place = contact_;
        // To land.
        const int r = linedRunway(place);
        bool free = r >= 0 && !cleared_.on && !wentAround_ && suits(place, r);
        if (free) {
            const Rel o = rel(place, r, me());
            free = o.dNm() >= 2 && o.dNm() <= 6 && std::fabs(o.offDeg) < 6 &&
                   std::fabs(o.y) < 60 + 0.02 * -o.x && p.vsFpm <= 50 && o.upFt >= 200 &&
                   steepDeg(o) <= limitDeg() - 1 && !occupied(place, r, 15) &&
                   !starting(place, r) && ahead(place, r, o.dNm(), o.gsKt).most == 0 &&
                   !onFinalWithin(place, r, o.dNm() + 1, 0);
        }
        freeLandS_ = !free ? 0 : talk ? freeLandS_ : freeLandS_ + kTrafficTickS;
        // 3 s of the intent and 2 of certainty, 2 of which the side-step has had.
        if (freeLandS_ >= (sideStep_ ? 3.5 : 15) && !owedLand_) {
            owedLand_ = true;
            object(t, "lined up and the runway free", "the clearance to land is owed");
        }
        // For takeoff, after READY; or back on a runway whose clearance another has ended.
        int w = readyRunway_;
        for (int j = 0; j < field(place).rw.count(); ++j)
            if ((endedTakeoff_ >> j & 1u) != 0 && outsideM(place, j, me()) <= 90) w = j;
        const bool has = w >= 0 && cleared_.on &&
                         cleared_.runway == airport(place).runways[static_cast<size_t>(w)].ident;
        free = w >= 0 && !has && p.onGround && p.gsKt < 1 && suits(place, w) &&
               aheadFt(place, w) >= type_.minRunwayFt + 50 && outsideM(place, w, me()) <= 90 &&
               !occupied(place, w, 15) && !starting(place, w) && !onFinalWithin(place, w, 4, 150) &&
               !bookedWithin(place, w, 4, 150) && !departing(place, w);
        freeTakeoffS_ = !free ? 0 : talk ? freeTakeoffS_ : freeTakeoffS_ + kTrafficTickS;
        if (freeTakeoffS_ >= 15 && !owedTakeoff_) {
            owedTakeoff_ = true;
            object(t, "ready and the runway free", "the takeoff clearance is owed");
        }
    }

    const std::vector<truth::Place>& places_;
    std::vector<accept::Field> fields_;
    std::string me_, text_;
    TrafficType type_;
    TrafficWind wind_;
    truth::State state_;
    std::array<truth::Craft, kMaxTraffic> before_{};
    std::vector<int> inUseBefore_;
    std::map<std::pair<std::uint32_t, int>, double> leftS_;  // an aircraft off a runway, when
    // By place and runway: when it was last the nearest of the finals, plus 1; 0: never.
    std::vector<std::array<double, kMaxRunwayEnds>> nearestS_;
    std::vector<int> kept_;  // per place, -1: none
    bool sideStep_ = false;
    std::map<std::string, unsigned> told_;  // what was said in this approach: calls by then

    Press pending_;
    Promise takeoff_, land_;
    Cleared cleared_;
    int takeoffFor_ = -1;        // the runway of the takeoff clearance that stands
    unsigned endedTakeoff_ = 0;  // those another clearance has ended, a bit each
    unsigned calls_ = 0, events_ = 0;
    int contact_ = -1, readyRunway_ = -1, lined_ = -1, lining_ = -1;
    double endingS_ = -1, landedS_ = -1, airborneS_ = -1, leavingS_ = -1;
    double staleS_ = -1e9, answeredS_ = -1e9, busyS_ = -1e9, quietS_ = -1e9, noisyS_ = -1e9,
           liningS_ = 0;
    double staleAtS_ = 0;  // the press whose answer staleS_ waits for
    double lowFt_ = 0, peakFt_ = 0, freeLandS_ = 0, freeTakeoffS_ = 0;
    bool started_ = false, onGround_ = false, landing_ = false, away_ = false, option_ = false;
    bool wentAround_ = false, owedLand_ = false, owedTakeoff_ = false, tookOff_ = false;
};

// ---- the scripted player ------------------------------------------------------------------------

constexpr double kAimM = 300, kTurnDegPerS = 3;

// What the player has heard from the tower, and the button.
struct Cockpit {
    const truth::State* state = nullptr;    // of the last tick
    std::function<bool(PlayerCall)> press;  // false: the button does not offer it
    std::function<PlayerCalls()> offered;
    double nowS = 0, takeoffS = -1e9, holdS = -1e9, goAroundS = -1e9;
    unsigned wanted = 0;  // presses the script meant to make

    void heard(Said said) {
        if (said == Said::Takeoff) takeoffS = nowS;
        if (said == Said::Hold) holdS = nowS;
        if (said == Said::GoAround) goAroundS = nowS;
    }
};

// A script of steps, each run every tick until it says it is done.
class Pilot {
public:
    using Step = std::function<bool()>;

    PlayerView view;
    std::function<void()> idle;  // more to do when the script runs out
    int field = 0, runway = 0;   // the one the steps are about
    double side = 1;             // of the runway the player waits beside: +1 right
    TrafficRng rng;
    Cockpit& cockpit;

    Pilot(const std::vector<const Airport*>& airports, const TrafficWind& wind, std::uint64_t seed,
          bool jet, Cockpit& c)
        : rng(seed), cockpit(c), wind_(wind), jet_(jet) {
        for (const Airport* a : airports) {
            rw_.emplace_back();
            rw_.back().build(*a);
            airports_.push_back(a);
        }
        view.wingspanM = jet ? 34.0f : 11.0f;
        side = rng.uniform() < 0.5 ? -1 : 1;
        runway = intoWind();
    }

    void tick() {
        constexpr double dtS = kTrafficTickS;
        if (plan_.empty() && idle) idle();
        const double was = view.altMslFt;
        if (!plan_.empty()) {
            Step step = std::move(plan_.front());
            plan_.pop_front();
            if (!step()) plan_.push_front(std::move(step));
        }
        if (view.gsKt > 0)
            destinationPoint(view.latDeg, view.lonDeg, view.trackTrueRad, ktToMps(view.gsKt) * dtS,
                             view.latDeg, view.lonDeg);
        view.headingTrueRad = view.trackTrueRad;
        view.vsFpm = view.onGround ? 0.0f : static_cast<float>((view.altMslFt - was) / dtS * 60);
        view.altAglFt = static_cast<float>(view.altMslFt - rw()[runway].thrElevFt);
    }

    const FieldRunways& rw() const { return rw_[static_cast<size_t>(field)]; }
    const Airport& airport() const { return *airports_[static_cast<size_t>(field)]; }
    bool jet() const { return jet_; }

    // Mostly the longest into the wind.
    int intoWind() {
        int best = 0;
        double bestKt = -1e9;
        for (int r = 0; r < rw().count(); ++r) {
            const double kt =
                wind_.kt * std::cos(degToRad(wind_.fromTrueDeg) - rw()[r].courseTrueRad) +
                rw()[r].lengthFt * 1e-4 + rng.uniform(0, 1);
            if (kt > bestKt) {
                best = r;
                bestKt = kt;
            }
        }
        return best;
    }
    // One with a parallel beside it, the most into the wind.
    int withParallel() {
        int best = intoWind();
        double bestCos = -2;
        for (int r = 0; r < rw().count(); ++r) {
            const double c = std::cos(degToRad(wind_.fromTrueDeg) - rw()[r].courseTrueRad);
            if (other(r, 0) != r && c > bestCos) {
                best = r;
                bestCos = c;
            }
        }
        return best;
    }
    int runwayNamed(const char* ident) const {
        for (int r = 0; r < rw().count(); ++r)
            if (airport().runways[static_cast<size_t>(r)].ident == ident) return r;
        return -1;
    }
    // Another way to land than the one given: 0 the parallel, 1 one that crosses, 2 the other end.
    int other(int from, int how) const {
        for (int r = 0; r < rw().count(); ++r) {
            const double apartDeg =
                std::fabs(wrap180(radToDeg(rw()[r].courseTrueRad - rw()[from].courseTrueRad)));
            if (how == 0 && r != from && apartDeg < 10) return r;
            if (how == 1 && apartDeg > 40 && apartDeg < 140) return r;
            if (how == 2 && rw()[from].opposite == r) return r;
        }
        return from;
    }

    // ---- where ----------------------------------------------------------------------------------

    double pathFt(double alongM) const {
        return std::min(jet_ ? 4000.0 : 3000.0,
                        mToFt(std::max(0.0, kAimM - alongM) * std::tan(degToRad(3))));
    }
    RunwayPos pos() const { return rw().position(runway, view.latDeg, view.lonDeg); }
    double up() const { return view.altMslFt - rw()[runway].thrElevFt; }
    void place(double alongM, double rightM, double upFt, double gsKt, double offDeg) {
        const LatLon p = rw().at(runway, alongM, rightM);
        view.latDeg = p.latDeg;
        view.lonDeg = p.lonDeg;
        view.altMslFt = rw()[runway].thrElevFt + upFt;
        view.altAglFt = static_cast<float>(upFt);
        view.gsKt = static_cast<float>(gsKt);
        view.onGround = upFt <= 0;
        view.trackTrueRad = view.headingTrueRad =
            static_cast<float>(wrap2Pi(rw()[runway].courseTrueRad + degToRad(offDeg)));
    }
    void startAir(double outNm, double asideNm, double upFt) {
        const double offDeg = radToDeg(std::atan2(-asideNm, std::max(2.0, outNm - 4.5)));
        place(-outNm * kNm, asideNm * kNm, upFt, cruiseKt(), offDeg);
    }
    void startHold() {
        place(60, side * (rw()[runway].halfWidthM + 50), 0, 0, side > 0 ? -90 : 90);
    }

    // What the player can see: the next aircraft on final to this runway or one across it, and
    // whether something is on the pavement.
    double arrivalNm() const {
        double nm = 99;
        for (const truth::Craft& c : cockpit.state->craft) {
            if (c.id == 0 || c.place != field || c.pose.onGround) continue;
            const RunwayPos q = rw().position(runway, c.pose.latDeg, c.pose.lonDeg);
            const double offDeg = std::fabs(wrap180(
                radToDeg(static_cast<double>(c.pose.trackTrueRad) - rw()[runway].courseTrueRad)));
            if (q.alongM < 100 && offDeg < 30 && std::fabs(q.rightM) < 0.2 * -q.alongM + 250)
                nm = std::min(nm, -q.alongM / kNm);
        }
        return nm;
    }
    bool taken() const {
        for (const truth::Craft& c : cockpit.state->craft) {
            if (c.id == 0 || c.place != field || !c.pose.onGround) continue;
            for (int j = 0; j < rw().count(); ++j)
                if (rw().conflict(runway, j) &&
                    onPavement(rw()[j], rw().position(j, c.pose.latDeg, c.pose.lonDeg), 5))
                    return true;
        }
        return false;
    }

    // ---- the steps ------------------------------------------------------------------------------

    void add(Step step) { plan_.push_back(std::move(step)); }
    void now(std::function<void()> what) {
        add([what = std::move(what)] {
            what();
            return true;
        });
    }
    // Before all that is planned.
    void first(const std::function<void()>& build) {
        std::deque<Step> rest;
        rest.swap(plan_);
        build();
        for (Step& s : rest) plan_.push_back(std::move(s));
    }

    void press(PlayerCall call) {
        now([this, call] {
            ++cockpit.wanted;
            cockpit.press(call);
        });
    }
    // To a point beside this runway, climbing or descending on the way.
    void go(double alongNm, double asideNm, double upFt, double kt = 0) {
        add([this, alongNm, asideNm, upFt, kt, to = LatLon{}, set = false]() mutable {
            if (view.onGround) return true;
            if (!set) {
                to = rw().at(runway, alongNm * kNm, asideNm * kNm);
                set = true;
            }
            const double farM = greatCircleDistM(view.latDeg, view.lonDeg, to.latDeg, to.lonDeg);
            const double bearing =
                initialBearingTrueRad(view.latDeg, view.lonDeg, to.latDeg, to.lonDeg);
            const double turnM = ktToMps(std::max(30.0f, view.gsKt)) / degToRad(kTurnDegPerS);
            steer(bearing);
            speed(kt > 0 ? kt : cruiseKt(), 2);
            climbTo(upFt, climbFpm());
            return farM < std::max(250.0, 0.5 * turnM) ||
                   (farM < 2 * turnM + 500 &&
                    std::fabs(wrapPi(bearing - view.trackTrueRad)) > kPi / 2);
        });
    }
    // Down the final until so far out. A GO AROUND that is heard is obeyed.
    void approach(double untilNm, double kt = 0) {
        add([this, untilNm, kt, fromS = -1.0]() mutable {
            if (view.onGround) return true;
            if (fromS < 0) fromS = cockpit.nowS;
            if (cockpit.goAroundS > fromS) return goAround(true);
            final(kt);
            return -pos().alongM <= untilNm * kNm;
        });
    }
    // To a touchdown, or down to a height and away again.
    void land(double goAroundFt = 0) {
        add([this, goAroundFt, fromS = -1.0]() mutable {
            if (view.onGround) return true;
            if (fromS < 0) fromS = cockpit.nowS;
            if (cockpit.goAroundS > fromS) return goAround(true);
            const double x = pos().alongM;
            if (goAroundFt > 0 && up() <= goAroundFt) return true;
            if (up() <= 30 && x > 0) {
                speed(appKt(), 1.5);
                view.altMslFt -= 200.0 / 60 * kTrafficTickS;  // the flare
                if (up() > 0) return false;
                view.altMslFt = rw()[runway].thrElevFt;
                view.onGround = true;
                return true;
            }
            // Past the far end without getting down: away again.
            if (x > rw()[runway].endM - 200) return goAround(false);
            final(0);
            return false;
        });
    }
    // Break off: climb ahead, maybe say so, fly the circuit and land after all.
    bool goAround(bool told) {
        first([this, told] {
            const bool say = rng.uniform() < 0.5;
            if (told) go(std::min(rw()[runway].endM / kNm, 1.0), 0.1, 800);
            if (say) climbAndSay();
            circuit();
            approach(0.4);
            land();
        });
        return true;
    }
    // Upwind, crosswind, downwind, base: ends on final, a mile or more out.
    void circuit(std::function<void()> downwind = nullptr) {
        now([this, downwind] {
            first([this, &downwind] {
                const double wide =
                    (jet_ ? 1.6 : 0.9) *
                    (rightTraffic(airport(), airport().runways[static_cast<size_t>(runway)].ident)
                         ? 1
                         : -1);
                const double endNm = rw()[runway].endM / kNm;
                const double finalNm = jet_ ? rng.uniform(2.5, 3.0) : rng.uniform(0.9, 1.3);
                const double high = jet_ ? 1500 : 1000;
                const double turnNm = std::min(endNm, 0.7) + 0.3;  // to crosswind
                go(turnNm, 0, 700);
                go(turnNm, wide, high);
                go(0.5 * turnNm, wide, high);
                if (downwind) downwind();
                go(-finalNm, wide, high - 100);
                go(-finalNm, 0.4 * wide, jet_ ? 900 : 550);
            });
        });
    }
    void orbit(double way) {
        add([this, way, turned = 0.0]() mutable {
            if (view.onGround) return true;
            const double step = kTurnDegPerS * kTrafficTickS;
            view.trackTrueRad =
                static_cast<float>(wrap2Pi(view.trackTrueRad + degToRad(way * step)));
            speed(appKt() + 10, 1.5);
            turned += step;
            return turned >= 360;
        });
    }
    // Has broken off: climbs ahead a few seconds, as a pilot would, before saying so.
    void climbAndSay() {
        add([this, fromS = -1.0]() mutable {
            if (view.onGround) return true;
            if (fromS < 0) fromS = cockpit.nowS;
            follow(600);
            speed(appKt(), 1.5);
            climbTo(800, 700);
            return cockpit.nowS - fromS >= 8;
        });
        press(PlayerCall::GoingAround);
    }
    // Turns circles until an arrival at this field is about to touch down, then is 0.3 NM behind it: it is too
    // late to send that one away, and it will not be off the runway in time.
    void joinBehind(double mostS = 420) {
        add([this, mostS, fromS = -1.0]() mutable {
            if (fromS < 0) fromS = cockpit.nowS;
            for (const truth::Craft& c : cockpit.state->craft) {
                if (c.id == 0 || c.place != field || c.runway < 0 || c.pose.onGround ||
                    (c.phase != FlowPhase::Approach && c.phase != FlowPhase::Landing))
                    continue;
                const RunwayPos q = rw().position(c.runway, c.pose.latDeg, c.pose.lonDeg);
                const double outNm = -q.alongM / kNm;
                if (outNm < 0.1 || outNm > 1.3 || std::fabs(q.rightM) > 100) continue;
                runway = c.runway;
                const double mineM = q.alongM - 0.3 * kNm;
                place(mineM, 0, pathFt(mineM), c.pose.gsKt, 0);
                return true;
            }
            view.trackTrueRad = static_cast<float>(
                wrap2Pi(view.trackTrueRad + degToRad(side * kTurnDegPerS * kTrafficTickS)));
            return cockpit.nowS - fromS > mostS;
        });
    }
    void roll(double kt) {
        add([this, kt] {
            if (!view.onGround) return true;
            follow(150);
            speed(kt, pos().alongM > rw()[runway].endM - 400 ? 12.0 : jet_ ? 5.0 : 3.5);
            return std::fabs(view.gsKt - kt) <= 0.01;
        });
    }
    // Off to the side, and stop where one would ask for departure.
    void turnOff(double asideM = 45) {
        add([this, asideM] {
            if (!view.onGround) return true;
            speed(8, 2);
            steer(rw()[runway].courseTrueRad + side * kPi / 2);
            return std::fabs(pos().rightM) >= rw()[runway].halfWidthM + asideM &&
                   pos().rightM * side > 0;
        });
        stop();
    }
    void stop() {
        add([this] {
            if (view.onGround) speed(0, 4);
            return !view.onGround || view.gsKt == 0;
        });
    }
    void wait(double seconds) { until(nullptr, seconds); }
    // Standing, or flying on, until it is so or the time is up.
    void until(std::function<bool()> so, double mostS) {
        add([this, so = std::move(so), mostS, fromS = -1.0]() mutable {
            if (fromS < 0) fromS = cockpit.nowS;
            if (view.onGround) speed(0, 4);
            return (so && so()) || cockpit.nowS - fromS >= mostS;
        });
    }
    // For the takeoff clearance, but not for ever.
    void untilCleared(double mostS) {
        add([this, mostS, fromS = -1.0]() mutable {
            if (fromS < 0) fromS = cockpit.nowS;
            speed(0, 4);
            return cockpit.takeoffS > fromS - 30 || cockpit.nowS - fromS >= mostS;
        });
    }
    // Looks both ways first.
    void untilFree(double mostS = 200) {
        until([this] { return arrivalNm() > 1.8 && !taken(); }, mostS);
    }
    void enter() {
        add([this] {
            if (!view.onGround) return true;
            speed(8, 2);
            const double right = pos().rightM, to = right > 0 ? 1 : -1;
            if (std::fabs(right) > 30)
                steer(rw()[runway].courseTrueRad - to * kPi / 2);
            else
                follow(60);
            return std::fabs(right) < 5 &&
                   std::fabs(wrapPi(view.trackTrueRad - rw()[runway].courseTrueRad)) < degToRad(6);
        });
    }
    void takeoff() {
        add([this] {
            follow(view.onGround ? 150 : 500);
            speed(cruiseKt(), view.onGround ? 4 : 2);
            if (view.onGround) {
                if (view.gsKt >= (jet_ ? 130 : 60)) {
                    view.onGround = false;
                    view.altMslFt += 0.5;
                }
                return false;
            }
            view.altMslFt += climbFpm() / 60 * kTrafficTickS;
            return up() >= 500 && pos().alongM > 0.6 * rw()[runway].endM;
        });
    }

    // ---- what one sortie is made of -------------------------------------------------------------

    void arrive(PlayerCall call, double landFt = 0) {
        if (call != PlayerCall::None) press(call);
        go(-4.5, 0, pathFt(-4.5 * kNm));
        approach(0.4);
        land(landFt);
    }
    void vacate() {
        roll(10);
        turnOff();
    }
    // From beside the runway.
    void depart(bool ready = true) {
        if (ready) {
            press(PlayerCall::Ready);
            untilCleared(60);
        }
        untilFree();
        enter();
        takeoff();
    }
    void pattern(PlayerCall call, double landFt = 0) {
        circuit(call == PlayerCall::None ? std::function<void()>() : [this, call] { press(call); });
        approach(0.4);
        land(landFt);
    }

private:
    double appKt() const { return jet_ ? 140 : 75; }
    double cruiseKt() const { return jet_ ? 190 : 100; }
    double climbFpm() const { return jet_ ? 2000 : 800; }
    void steer(double trackRad) {
        // A taxiing aircraft turns on the spot, near enough.
        const double most =
            degToRad(view.onGround && view.gsKt < 20 ? 15 : kTurnDegPerS) * kTrafficTickS;
        view.trackTrueRad = static_cast<float>(wrap2Pi(
            view.trackTrueRad + std::clamp(wrapPi(trackRad - view.trackTrueRad), -most, most)));
    }
    void speed(double kt, double ktPerS) {
        const double most = ktPerS * kTrafficTickS;
        view.gsKt = static_cast<float>(view.gsKt + std::clamp(kt - view.gsKt, -most, most));
    }
    void climbTo(double ft, double fpm) {
        const double most = fpm / 60 * kTrafficTickS;
        view.altMslFt += std::clamp(ft - up(), -most, most);
    }
    void follow(double lookM) {
        steer(rw()[runway].courseTrueRad - std::atan2(pos().rightM, lookM));
    }
    void final(double kt) {
        const double x = pos().alongM;
        follow(std::max(500.0, ktToMps(view.gsKt) * 9));
        speed(kt > 0 ? kt : x < -2 * kNm ? appKt() + 25 : appKt(), 1.5);
        // Never up again, and steeper the higher it is.
        climbTo(std::min(up(), std::max(pathFt(x), 29.0)), up() > pathFt(x) + 300 ? 2000 : 1500);
    }

    std::deque<Step> plan_;
    std::vector<FieldRunways> rw_;
    std::vector<const Airport*> airports_;
    TrafficWind wind_;
    bool jet_;
};

// ---- the hundred flights ------------------------------------------------------------------------

enum class Ground { Strip, Large, PartTime, Two, Taxi };

struct Spec {
    int number = 0, category = 0, variant = 0;
    truth::SiteKind kind = truth::SiteKind::Large;
    double minutes = 10;
    float windFromDeg = 0, windKt = 10;
    std::uint32_t seed = 1;
    const char* type = "c172p";
    bool stripTower = false, unpaved = false, partOpen = false;
    int closesMin = 0, opensMin = 0;  // of PART, minutes after the start; 0: as the site has it
    bool noise = false;               // GPWS and time at 4x now and then
    RadioChatter chatter = RadioChatter::Full;
};

constexpr const char* kCategories[10] = {
    "the normal thing", "another runway", "orbits",     "two go-arounds", "no calls",
    "leaves",           "ready",          "the button", "towers",         "jets and cut-ins"};

// Set k flies the same scripts with the seeds, and so the winds, of number + 100 k.
Spec specOf(int number, int set) {
    using truth::SiteKind;
    Spec s;
    s.number = number;
    s.category = (number - 1) / 10 + 1;
    const int v = s.variant = (number - 1) % 10;
    s.seed = static_cast<std::uint32_t>(number + 100 * set);
    TrafficRng rng(7919ull * s.seed);
    rng.next();
    s.windFromDeg = static_cast<float>(rng.uniform(0, 360));
    s.windKt = static_cast<float>(rng.uniform(8, 15));
    const SiteKind three[3] = {SiteKind::Large, SiteKind::PartTime, SiteKind::Taxi};
    s.partOpen = true;
    switch (s.category) {
    case 1:
        s.kind = three[v % 3];
        s.minutes = 12;
        if (v == 3 || v == 6) s.windFromDeg = 30;  // the crossing runway in use
        break;
    case 2:
        s.kind = v >= 5 || v % 2 == 0 ? SiteKind::Large : SiteKind::PartTime;
        s.minutes = v >= 7 ? 12 : 9;
        if (v == 6) s.windFromDeg = 30;
        break;
    case 3:
        s.kind = three[v % 3];
        s.minutes = 12;
        break;
    case 4:
        s.kind = three[v % 3];
        s.minutes = 17;  // the tower's own go-arounds cost a circuit each
        break;
    case 5:
        s.kind = truth::kSites[v % 5];
        s.minutes = 8;
        s.partOpen = v < 5;
        break;
    case 6:
        s.kind = v % 2 == 0 ? SiteKind::Large : SiteKind::PartTime;
        s.minutes = 12;
        break;
    case 7:
        s.kind = three[v % 3];
        s.minutes = v >= 7 ? 12 : 8;
        break;
    case 8:
        s.kind = v == 3 ? SiteKind::Strip : v == 4 ? SiteKind::Two : three[v % 3];
        s.stripTower = v == 4;
        s.minutes = 8;
        s.noise = true;
        break;
    case 9:
        s.minutes = 10;
        if (v < 4) {
            s.kind = SiteKind::PartTime;
            if (v < 2)
                s.closesMin = v == 0 ? 3 : 4;
            else
                s.opensMin = v == 2 ? 2 : 4;
        } else if (v < 8) {
            s.kind = SiteKind::Two;
            s.stripTower = v < 7;
        } else {
            s.kind = SiteKind::Taxi;
            s.seed |= 1u;  // odd: its tower is there
        }
        break;
    default:
        s.kind = v == 6 || v == 9 ? SiteKind::PartTime : v == 7 ? SiteKind::Strip : SiteKind::Large;
        s.stripTower = v == 7;
        s.unpaved = v == 7;
        s.minutes = 10;
        if (v >= 6) s.type = "737";
        break;
    }
    if (s.category != 8) s.noise = number % 7 == 0;
    if (number % 10 == 6) s.chatter = RadioChatter::Key;
    if (s.kind == SiteKind::Taxi && s.category != 5) s.seed |= 1u;
    return s;
}

std::unique_ptr<truth::Site> siteOf(const Spec& s) {
    auto site = truth::makeSite(s.kind, s.seed);
    for (size_t i = 0; i < site->places.size(); ++i) {
        truth::Place& p = site->places[i];
        Airport& a = site->db.airports[i];
        if (a.ident == "STRP" && s.stripTower) {
            a.ops.towerCall = "NORTH BEND";
            p.tower = true;
            truth::setHours(p, a, 0, 0);
        }
        if (a.ident == "STRP" && s.unpaved)
            for (Runway& r : a.runways) r.hard = false;
        if (a.ident != "PART") continue;
        if (s.partOpen) truth::setHours(p, a, 0, 0);
        if (s.closesMin > 0) truth::setHours(p, a, truth::kNoon - 120, truth::kNoon + s.closesMin);
        if (s.opensMin > 0) truth::setHours(p, a, truth::kNoon + s.opensMin, truth::kNoon + 120);
    }
    return site;
}

// ---- the scripts --------------------------------------------------------------------------------

// Everything the button offers, pressed every few seconds.
struct Masher {
    bool on = false;
    double nextS = 5;

    void tick(Pilot& p) {
        if (!on || p.cockpit.nowS < nextS) return;
        nextS = p.cockpit.nowS + p.rng.uniform(5, 20);
        const PlayerCalls calls = p.cockpit.offered();
        PlayerCall call = calls.fits;
        const double u = p.rng.uniform();
        if (u > 0.5 && u < 0.7) call = PlayerCall::SayAgain;
        if (u >= 0.7) call = calls.others[static_cast<size_t>(p.rng.index(4))];
        ++p.cockpit.wanted;
        if (call != PlayerCall::None) p.cockpit.press(call);
    }
};

// The flight starts in the air, so far out and so far off the line.
void arriving(Pilot& p, double minNm = 5, double maxNm = 7) {
    const double out = p.rng.uniform(minNm, maxNm);
    p.startAir(out, p.rng.uniform(-2, 2), std::min(2000.0, p.pathFt(-out * kNm)));
    p.wait(p.rng.uniform(2, 8));
}

// Down, off the runway, away again and once round.
void andBack(Pilot& p) {
    p.vacate();
    p.wait(p.rng.uniform(5, 25));
    p.depart();
    p.pattern(PlayerCall::Option);
}

void script(const Spec& s, Pilot& p, Masher& mash) {
    const int v = s.variant;
    // What goes on after the script: circuits to a touch and go.
    const PlayerCall idleCall = s.category == 5 ? PlayerCall::None : PlayerCall::Inbound;
    p.idle = [&p, idleCall] {
        if (p.view.onGround) {
            p.takeoff();
        } else {
            p.pattern(idleCall);
        }
        if (p.rng.uniform() < 0.5)
            p.roll(40);
        else
            p.vacate(), p.wait(10), p.depart(idleCall != PlayerCall::None);
    };
    switch (s.category) {
    case 1:
        arriving(p);
        p.arrive(PlayerCall::Inbound);
        p.vacate();
        p.wait(p.rng.uniform(5, 30));
        p.depart();
        p.pattern(PlayerCall::Option);
        if (v % 2 == 0) {
            p.roll(40);
            p.takeoff();
        } else {
            andBack(p);
        }
        p.pattern(PlayerCall::Inbound);
        p.vacate();
        p.wait(600);
        break;
    case 2: {
        if (v < 5) p.runway = p.withParallel();
        if (v == 5 || v == 6) p.runway = p.runwayNamed(v == 5 ? "28R" : "28L");
        const double out = p.rng.uniform(6, 7);
        p.startAir(out, 0, p.pathFt(-out * kNm));
        p.wait(3);
        p.press(PlayerCall::Inbound);
        const int how = v < 5 ? 0 : v < 7 ? 1 : 2;
        const int to = p.other(p.runway, how), back = p.runway;
        if (how == 0) {  // a side-step on a 3 NM final, and sometimes back
            p.approach(3.2);
            p.now([&p, to] { p.runway = to; });
            if (v >= 3) {
                p.approach(1.8);
                p.now([&p, back] { p.runway = back; });
            }
        } else if (how == 1) {  // over to the runway across
            p.approach(4.2);
            p.now([&p, to] { p.runway = to; });
            p.go(-4.5, 0, p.pathFt(-4.5 * kNm));
        } else {  // round to the other end
            p.approach(4.2);
            p.now([&p, to] { p.runway = to; });
            p.go(-5, p.side * 2, 1500);
            p.go(-4.5, 0, p.pathFt(-4.5 * kNm));
        }
        p.approach(0.4);
        p.land();
        andBack(p);
        p.vacate();
        p.wait(600);
        break;
    }
    case 3:
        arriving(p, 4.6, 5.5);
        p.press(PlayerCall::Inbound);
        p.go(-4.5, 0, p.pathFt(-4.5 * kNm));
        if (v < 4) {  // on the final, after the clearance
            p.approach(3);
            p.orbit(v % 2 == 0 ? 1 : -1);
        } else if (v >= 7) {  // one that crosses the final
            p.approach(4);
            p.go(-3.5, 0.45, 1100);
            p.orbit(-1);
        }
        p.approach(0.4);
        p.land();
        p.vacate();
        p.wait(10);
        p.depart();
        p.circuit([&p, v] {
            p.press(PlayerCall::Option);
            if (v >= 4 && v < 7) p.orbit(p.rng.uniform() < 0.5 ? 1 : -1);
        });
        p.approach(1);
        if (v < 4) p.orbit(1);
        p.approach(0.4);
        p.land();
        p.vacate();
        p.wait(600);
        break;
    case 4:  // from close in, so that the three circuits fit
        arriving(p, 3.0, 3.5);
        p.press(PlayerCall::Inbound);
        p.approach(0.6);
        p.land(150);
        if (v < 5) p.climbAndSay();
        p.circuit();
        p.approach(0.5);
        p.land(120);
        if (v >= 5) p.climbAndSay();
        p.pattern(PlayerCall::None);
        p.vacate();
        p.wait(600);
        break;
    case 5:
        if (v % 2 == 0) {
            p.startHold();
            p.depart(false);
        } else {
            arriving(p);
            p.arrive(PlayerCall::None);
            p.roll(40);
            p.takeoff();
        }
        break;
    case 6:
        if (v >= 7) {  // from the ground: takes off and leaves
            p.startHold();
            p.depart();
        } else {
            arriving(p, 5.5, 6);
            p.press(PlayerCall::Inbound);
            p.approach(5);
        }
        if (v % 2 == 0) p.press(PlayerCall::Leaving);
        p.go(-3, p.side * 11.7, 2500, 170);
        p.wait(10);
        p.go(-5, p.side * 3, 2000, 170);
        p.arrive(PlayerCall::Inbound);
        p.vacate();
        p.wait(600);
        break;
    case 7:
        p.startHold();
        p.wait(p.rng.uniform(3, 40));
        p.press(PlayerCall::Ready);
        if (v <= 2) {  // waits as long as it takes
            p.untilCleared(300);
            p.depart(false);
        } else if (v <= 4) {  // lines up after HOLD SHORT, and stands there
            p.until([&p] { return p.cockpit.holdS > 0; }, 15);
            p.untilFree();
            p.enter();
            p.stop();
            p.wait(40);
            p.takeoff();
        } else if (v <= 6) {  // takes off without a clearance
            p.wait(1);
            p.depart(false);
        } else if (v <= 8) {  // cleared, and stays for five minutes
            p.untilCleared(150);
            if (v == 8) {
                p.untilFree();
                p.enter();
                p.stop();
            }
            p.wait(300);
            p.depart(false);
        } else {  // cleared, and taxis away
            p.untilCleared(150);
            p.turnOff(260);
            p.wait(60);
            p.add([&p] {
                p.side = -p.side;
                return true;
            });
            p.turnOff(45);
            p.depart();
        }
        p.pattern(PlayerCall::Inbound);
        p.vacate();
        p.wait(600);
        break;
    case 8:
        mash.on = true;
        arriving(p, 8, 9);
        p.press(PlayerCall::Inbound);
        p.go(-4.5, 0, p.pathFt(-4.5 * kNm));
        p.approach(0.8);
        p.press(PlayerCall::Option);
        p.press(PlayerCall::SayAgain);
        p.approach(0.4);
        p.land();
        p.vacate();
        p.wait(20);
        p.depart();
        p.pattern(PlayerCall::Option);
        p.vacate();
        p.depart();
        break;
    case 9:
        if (v < 4) {
            arriving(p, 6, 8);
            p.press(PlayerCall::Inbound);
            p.go(-4.5, 0, p.pathFt(-4.5 * kNm));
            p.press(PlayerCall::Inbound);
            p.approach(0.4);
            p.land();
            p.vacate();
            p.wait(30);
            p.depart();
            p.pattern(PlayerCall::Inbound);
        } else if (v < 8) {  // from one field to the other
            p.startHold();
            p.wait(5);
            p.depart(v < 7);
            p.press(PlayerCall::Option);
            p.add([&p] {
                p.field = 1;
                p.runway = p.intoWind();
                return true;
            });
            p.go(-6, p.side * 3, 1800);
            p.press(PlayerCall::OtherTower);
            p.press(PlayerCall::Inbound);
            p.arrive(PlayerCall::None);
            p.vacate();
            p.wait(10);
            p.depart();
            p.pattern(PlayerCall::Option);
        } else {  // taxiways
            p.startHold();
            p.wait(10);
            p.depart();
            p.pattern(PlayerCall::Option);
            p.roll(40);
            p.takeoff();
            p.pattern(PlayerCall::Inbound);
        }
        p.vacate();
        p.wait(600);
        break;
    default:
        if (v <= 3 || v == 9) {
            // Cuts in: right behind one that is landing, or from beside the final just in front
            // of one.
            if (v == 9) p.runway = p.runwayNamed("13R") >= 0 ? p.runwayNamed("13R") : p.runway;
            if (v >= 1 && v <= 3) {
                p.place(-2 * kNm, p.side * 2.5 * kNm, 2000, 100, 180);  // well out of the way
                p.joinBehind();
                p.press(PlayerCall::Inbound);  // close behind one: a number, and no clearance
            } else {
                const double aside = p.side * 1.3;
                p.place(-3 * kNm, aside * kNm, 700, p.jet() ? 160 : 90, 0);
                p.press(PlayerCall::Inbound);
                p.go(-1.4, aside, 600);
                p.add([&p, v, fromS = -1.0]() mutable {
                    if (fromS < 0) fromS = p.cockpit.nowS;
                    p.view.trackTrueRad = static_cast<float>(wrap2Pi(
                        p.view.trackTrueRad + degToRad(p.side * kTurnDegPerS * kTrafficTickS)));
                    const double nm = p.arrivalNm();
                    const bool behind = nm > -0.2 && nm < 0.6;
                    return behind || p.taken() || p.cockpit.nowS - fromS > 240;
                });
                p.go(-1.0, 0, 350, p.jet() ? 140 : 75);
                p.press(PlayerCall::Inbound);  // turned in: behind one, or in front of it
            }
            p.approach(0.5);
            p.land();
            p.vacate();
            p.wait(10);
            p.depart();
            p.pattern(PlayerCall::Inbound);
            p.vacate();
            p.wait(600);
        } else if (v <= 5) {  // high and steep: 3,000 ft at 2 NM
            p.startAir(7, 0, 3000);
            p.wait(3);
            p.press(PlayerCall::Inbound);
            p.go(-2.2, 0, 3000, 90);
            p.approach(0.4);
            p.land();
            andBack(p);
            p.vacate();
            p.wait(600);
        } else if (v == 6) {  // a jet at a runway too short for it
            const int too = p.runwayNamed("13L");
            p.runway = too < 0 ? p.runway : too;
            const int longer = p.runwayNamed("13R");
            p.startAir(8, 0, p.pathFt(-8 * kNm));
            p.wait(3);
            p.press(PlayerCall::Inbound);
            p.approach(2.5);
            p.now([&p, longer] { p.runway = longer < 0 ? p.runway : longer; });
            p.approach(0.4);
            p.land();
            p.vacate();
            p.wait(10);
            p.depart();
            p.pattern(PlayerCall::Inbound);
            p.vacate();
            p.wait(600);
        } else if (v == 7) {  // and at a strip
            p.startAir(8, 0, p.pathFt(-8 * kNm));
            p.wait(3);
            p.press(PlayerCall::Inbound);
            p.approach(0.6);
            p.land(200);
            p.climbAndSay();
            p.pattern(PlayerCall::Option);
            p.vacate();
            p.wait(10);
            p.depart();
            p.pattern(PlayerCall::Inbound);
            p.vacate();
            p.wait(600);
        } else {  // a jet on a long final behind light traffic
            p.startAir(10, 0, p.pathFt(-10 * kNm));
            p.wait(3);
            p.press(PlayerCall::Inbound);
            p.approach(0.4);
            p.land();
            andBack(p);
            p.vacate();
            p.wait(600);
        }
        break;
    }
}

// ---- a flight -----------------------------------------------------------------------------------

// What the flight did, measured from outside the script.
struct Done {
    unsigned landings = 0, takeoffs = 0, goArounds = 0, orbits = 0, otherRunway = 0;
    unsigned left = 0, returned = 0, blocked = 0;  // blocked: short final, the runway taken
    unsigned close = 0;  // lined up inside 1.5 NM with somebody for that runway within a mile
    unsigned wanted = 0;
    unsigned flewInto = 0;  // too close by the player's own manoeuvre
    unsigned crossed = 0;   // two on parallels that both cross a third

    void add(const Done& d) {
        flewInto += d.flewInto;
        crossed += d.crossed;
        landings += d.landings;
        takeoffs += d.takeoffs;
        goArounds += d.goArounds;
        orbits += d.orbits;
        otherRunway += d.otherRunway;
        left += d.left;
        returned += d.returned;
        blocked += d.blocked;
        close += d.close;
        wanted += d.wanted;
    }
};

class Watcher {
public:
    Done done;

    Watcher(const std::vector<const Airport*>& airports) {
        for (const Airport* a : airports) {
            rw_.emplace_back();
            rw_.back().build(*a);
        }
        airports_ = airports;
    }

    void tick(const PlayerView& p, const truth::State& s) {
        if (ticks_++ == 0) {
            was_ = p;
            low_ = high_ = p.altMslFt;
        }
        done.landings += p.onGround && !was_.onGround ? 1 : 0;
        done.takeoffs += !p.onGround && was_.onGround ? 1 : 0;
        if (p.onGround) {
            turned_ = 0;
            lined_ = {-1, -1};
            low_ = high_ = p.altMslFt;
        } else {
            // Flying straight, or turning the other way, starts the count again.
            const double turnDeg =
                wrap180(radToDeg(static_cast<double>(p.trackTrueRad - was_.trackTrueRad)));
            if (std::fabs(turnDeg) < 0.05)
                turned_ = 0;
            else
                turned_ = turnDeg * turned_ < 0 ? turnDeg : turned_ + turnDeg;
            if (std::fabs(turned_) >= 359) {
                ++done.orbits;
                turned_ = 0;
            }
            low_ = std::min(low_, p.altMslFt);
            if (high_ - low_ >= 150 && p.altMslFt > low_ + 300 && low_ < 500 + 600) {
                ++done.goArounds;
                high_ = low_ = p.altMslFt;
                lined_ = {-1, -1};
            } else if (p.altMslFt > high_) {
                high_ = p.altMslFt;
                if (high_ - low_ < 150) low_ = high_;
            }
        }
        double nearNm = 1e9;
        bool blocked = false, close = false;
        for (size_t i = 0; i < airports_.size(); ++i) {
            nearNm = std::min(nearNm, accept::distNm(airports_[i]->latDeg, airports_[i]->lonDeg,
                                                     p.latDeg, p.lonDeg));
            for (int r = 0; r < rw_[i].count() && !p.onGround; ++r) {
                const RunwayPos q = rw_[i].position(r, p.latDeg, p.lonDeg);
                const double offDeg = std::fabs(wrap180(
                    radToDeg(static_cast<double>(p.trackTrueRad) - rw_[i][r].courseTrueRad)));
                if (q.alongM > 0 || q.alongM < -5 * kNm || offDeg > 10 || std::fabs(q.rightM) > 80)
                    continue;
                const std::pair<int, int> here{static_cast<int>(i), r};
                if (lined_.first >= 0 && lined_ != here) ++done.otherRunway;
                lined_ = here;
                if (q.alongM < -1.5 * kNm) continue;
                for (const truth::Craft& c : s.craft) {
                    if (c.id == 0 || c.place != static_cast<int>(i) || c.runway != r) continue;
                    const RunwayPos o = rw_[i].position(r, c.pose.latDeg, c.pose.lonDeg);
                    close = close || (std::fabs(o.rightM) < 300 && o.alongM < rw_[i][r].endM &&
                                      std::fabs(o.alongM - q.alongM) < kNm);
                }
                if (q.alongM < -0.5 * kNm) continue;
                for (const truth::Craft& c : s.craft)
                    for (int j = 0; c.id != 0 && c.pose.onGround &&
                                    c.place == static_cast<int>(i) && j < rw_[i].count();
                         ++j)
                        blocked = blocked ||
                                  (rw_[i].conflict(r, j) &&
                                   onPavement(rw_[i][j],
                                              rw_[i].position(j, c.pose.latDeg, c.pose.lonDeg), 0));
            }
        }
        done.blocked += blocked && !blocked_ ? 1 : 0;
        blocked_ = blocked;
        done.close += close && !close_ ? 1 : 0;
        close_ = close;
        if (!away_ && nearNm > 11) {
            away_ = true;
            ++done.left;
        } else if (away_ && nearNm < 8) {
            away_ = false;
            ++done.returned;
        }
        was_ = p;
    }

private:
    std::vector<const Airport*> airports_;
    std::vector<FieldRunways> rw_;
    PlayerView was_;
    std::pair<int, int> lined_{-1, -1};
    double turned_ = 0, low_ = 0, high_ = 0;
    long ticks_ = 0;
    bool away_ = false, blocked_ = false, close_ = false;
};

// The flow checker's view of a tick (as flowChecker.h's Harness makes it).
accept::Snapshot snapshot(const TrafficSystem& system, const AirportFlow& flow,
                          const std::vector<const Airport*>& airports, const TrafficWind& wind,
                          const PlayerView& player, double simTimeS) {
    accept::Snapshot s;
    s.simTimeS = simTimeS;
    s.player = player;
    const auto taxis = [](FlowPhase p) {
        return p == FlowPhase::TaxiingOut || p == FlowPhase::TaxiingIn;
    };
    for (int i = 0; i < kMaxTraffic; ++i) {
        const TrafficAircraft& a = system.aircraft()[static_cast<size_t>(i)];
        if (!a.active()) continue;
        accept::Craft& c = s.craft[static_cast<size_t>(i)];
        c.id = a.id;
        c.pose = a.cur;
        const TrafficType& type = system.type(a.typeIndex);
        c.wingspanM = type.wingspanM;
        const FlowAircraft& f = flow.aircraft(i);
        if (f.id != a.id) continue;
        c.flow = true;
        c.phase = f.phase;
        c.runway = f.runway;
        c.goArounds = f.goArounds;
        if (f.field >= 0 && f.field < kMaxFlowFields)
            for (size_t j = 0; j < airports.size(); ++j)
                if (airports[j] == flow.field(f.field).airport) c.airport = static_cast<int>(j);
        if (c.airport < 0 || c.runway < 0) continue;
        const Airport& ap = *airports[static_cast<size_t>(c.airport)];
        c.finalGsKt = static_cast<float>(
            type.vrefKt -
            wind.kt * std::cos(degToRad(wind.fromTrueDeg) -
                               degToRad(ap.runways[static_cast<size_t>(c.runway)].headingTrueDeg)));
        // What one that stands on its way is waiting for: a runway across it, or somebody who is.
        const GroundMover& m = flow.mover(i);
        if (!taxis(c.phase) || m.id != c.id) continue;
        if (m.wait == GroundWait::Released) {
            accept::Field rw;
            rw.build(ap);
            for (double aheadM = 10; aheadM <= 150 && c.crosses < 0; aheadM += 10) {
                double latDeg = 0, lonDeg = 0;
                destinationPoint(c.pose.latDeg, c.pose.lonDeg, c.pose.headingTrueRad, aheadM,
                                 latDeg, lonDeg);
                for (int r = 0; r < rw.rw.count() && c.crosses < 0; ++r)
                    if (onPavement(rw.rw[r], rw.rw.position(r, latDeg, lonDeg))) c.crosses = r;
            }
            continue;
        }
        const GroundMover* at = &m;
        for (int k = 0; k < kMaxTraffic && at->wait == GroundWait::Traffic; ++k) {
            const int next = system.slotOf(at->waitsFor);
            if (next < 0) break;
            const FlowPhase phase = flow.aircraft(next).phase;
            at = &flow.mover(next);
            if (phase == FlowPhase::HoldShort || (taxis(phase) && at->wait == GroundWait::Released))
                c.queued = true;
        }
        c.queued = c.queued || at->wait == GroundWait::Player;
    }
    s.goArounds = flow.totals().goArounds;
    s.brokenOff = flow.totals().brokenOff;
    return s;
}

struct Result {
    Figures tower;
    Done done;
    std::vector<std::string> truth, rules;  // A7's and A5's objections
    std::vector<truth::About> about;        // what each of truth is about
    std::vector<truth::About> rulesAbout;   // and each of rules
    double minutes = 0;
};

// alone: the silent twin, in which nobody presses, so the flow and the traffic's calls are as
// without a tower.
Result fly(const Spec& spec, bool alone = false) {
    static const Callsigns callsigns = [] {
        Callsigns c;
        std::string error;
        REQUIRE_MESSAGE(c.loadFile(Paths::resolve({}).asset("assets/traffic/callsigns.ini"), error),
                        error);
        return c;
    }();
    const auto site = siteOf(spec);
    // The taxiway field's runways lie 30 m up, a little under the elevation the airport says.
    const float groundM = spec.kind == truth::SiteKind::Taxi
                              ? 30.0f
                              : static_cast<float>(ftToM(site->db.airports.front().elevFt));
    const FlatTerrain terrain{groundM};
    std::vector<const Airport*> airports;
    for (const Airport& a : site->db.airports) airports.push_back(&a);
    const TrafficWind wind{spec.windFromDeg, spec.windKt};
    const TrafficType& type = shippedTypes()[static_cast<size_t>(test::typeIndex(spec.type))];
    char typeName[kRadioTypeLen];
    radioTypeName(spec.type, typeName);
    const std::string me = std::string(typeName) + " 52B";

    Callsigns signs = callsigns;
    signs.reserve(me);  // as the app does: nobody else ends like the player
    auto system = std::make_unique<TrafficSystem>();
    auto flow = std::make_unique<AirportFlow>();
    auto radio = std::make_unique<Radio>();
    TrafficOptions options;
    options.density = TrafficDensity::Normal;
    options.wind = wind;
    system->configure(options, site->db, terrain, shippedTypes(), signs);
    FlowConditions conditions;
    conditions.surface = wind;
    world::UtcTime noon;
    noon.hour = 19;  // 12:00 local
    conditions.startUtc = noon;
    flow->configure(TrafficDensity::Normal, conditions, nullptr, site->db, terrain);

    truth::State s;
    Cockpit cockpit;
    cockpit.state = &s;
    Pilot pilot(site->flown, wind, 977ull * spec.seed + 13, type.jet(), cockpit);
    Masher mash;
    script(spec, pilot, mash);
    // The first steps place the aircraft.
    system->reset(pilot.view, spec.seed);
    flow->reset(*system, {pilot.view, 0.0, 1, nullptr}, spec.seed);
    RadioConditions radioConditions;
    radioConditions.surface = wind;
    radioConditions.startUtc = noon;
    radioConditions.nav = &site->db;
    radioConditions.playerProfileId = spec.type;
    radioConditions.terrain = &terrain;
    radioConditions.playerType = &type;
    radio->setChatter(spec.chatter);
    radio->reset(radioConditions);
    radio->setPlayerCallSign(me);

    truth::TruthChecker others(site->places, typeName, wind, kMagVarDeg, truth::kNoon);
    others.key = spec.chatter == RadioChatter::Key;
    TowerChecker tower(site->places, me, type, wind);
    accept::FlowChecker rules(airports, terrain);
    rules.reset(snapshot(*system, *flow, airports, wind, pilot.view, 0));
    std::deque<std::pair<double, PlayerView>> flown;  // the player, the last 45 s
    unsigned closeSeen = 0, flewInto = 0;
    bool closeByTraffic = false;
    unsigned twiceSeen = 0, takenSeen = 0, crossed = 0;
    bool twoOnOne = false, takenByOne = false;
    Watcher watcher(site->flown);
    std::map<std::uint32_t, std::string> callSignOf;
    TrafficRng rng(31ull * spec.seed + 7);
    const bool trace = !alone && envInt("FSIM_TOWER_TRACE", 0) != 0;
    long gpwsTicks = 0, fastTicks = 0;
    double t = 0;
    cockpit.press = [&](PlayerCall call) {
        if (alone) return false;
        const PlayerCalls& calls = radio->playerCalls();
        if (calls.fits != call &&
            std::find(calls.others.begin(), calls.others.end(), call) == calls.others.end())
            return false;
        radio->call(call);
        tower.press(call, t);
        fastTicks = 0;  // the button takes time back to 1x
        if (trace)
            std::printf("flight %d t=%.1f  press %s\n", spec.number, t, playerCallName(call));
        return true;
    };
    cockpit.offered = [&] { return radio->playerCalls(); };

    // Where everybody is and what the runway book has of them, for the trace.
    const auto dump = [&](double nowS) {
        for (const Airport* a : site->flown) {
            accept::Field f;
            f.build(*a);
            for (int r = 0; r < f.rw.count(); ++r) {
                const RunwayPos q = f.rw.position(r, pilot.view.latDeg, pilot.view.lonDeg);
                if (std::fabs(q.rightM) > 2500 || std::fabs(q.alongM) > 12000) continue;
                std::printf(
                    "    me  %s %s: along %.0f m right %.0f m, %.0f ft, %.0f kt, off %.0f\n",
                    a->ident.c_str(), a->runways[static_cast<size_t>(r)].ident.c_str(), q.alongM,
                    q.rightM, pilot.view.altMslFt - f.rw[r].thrElevFt,
                    static_cast<double>(pilot.view.gsKt),
                    wrap180(radToDeg(static_cast<double>(pilot.view.trackTrueRad) -
                                     f.rw[r].courseTrueRad)));
            }
        }
        for (int i = 0; i < kMaxTraffic; ++i) {
            const TrafficAircraft& a = system->aircraft()[static_cast<size_t>(i)];
            if (!a.active()) continue;
            const FlowAircraft& fa = flow->aircraft(i);
            if (fa.id != a.id || fa.field < 0 || fa.runway < 0) continue;
            const Airport* ap = flow->field(fa.field).airport;
            accept::Field f;
            f.build(*ap);
            const RunwayPos q = f.rw.position(fa.runway, a.cur.latDeg, a.cur.lonDeg);
            if (std::fabs(q.alongM) > 15000 || std::fabs(q.rightM) > 4000) continue;
            std::printf(
                "    %-12s %s %s %s: along %.0f right %.0f, %.0f ft, %.0f kt", a.callSign,
                ap->ident.c_str(), ap->runways[static_cast<size_t>(fa.runway)].ident.c_str(),
                flowPhaseName(fa.phase), q.alongM, q.rightM,
                a.cur.altMslFt - f.rw[fa.runway].thrElevFt, static_cast<double>(a.cur.gsKt));
            if (const BookEntry* e = flow->book(fa.field).find(fa.bookId)) {
                static constexpr const char* kRole[] = {"final", "hold", "on runway", "departing"};
                std::printf(" | book %s %.1f NM, eta %+.0f s, clear %+.0f s",
                            kRole[static_cast<int>(e->role)], e->distNm, e->etaS - nowS,
                            e->clearS - nowS);
            }
            std::printf("\n");
        }
    };
    size_t shown = 0;
    unsigned seen = 0;
    const long ticks = std::lround(spec.minutes * 60 / kTrafficTickS);
    for (long tick = 1; tick <= ticks; ++tick) {
        t = static_cast<double>(tick) * kTrafficTickS;
        cockpit.nowS = t;
        pilot.tick();
        mash.tick(pilot);
        if (spec.noise && rng.uniform() < kTrafficTickS / 60) gpwsTicks = 30;
        if (spec.noise && rng.uniform() < kTrafficTickS / 200) fastTicks = 300;
        const bool gpws = gpwsTicks > 0;
        const int timeScale = fastTicks > 0 ? 4 : 1;
        --gpwsTicks;
        --fastTicks;
        flow->tick(*system, {pilot.view, t, timeScale, nullptr, radio->tower().promise()});
        system->tick(pilot.view, t);
        const bool onFinal = pilot.view.altAglFt < 200 && system->playerOnFinal(pilot.view);
        radio->tick(*system, *flow, {pilot.view, t, timeScale, gpws, onFinal});

        s = {};
        s.simTimeS = t;
        s.player = pilot.view;
        s.gpws = gpws;
        s.timeScale = timeScale;
        s.inUse.assign(site->places.size(), -1);
        const auto placeOf = [&](const Airport* a) {
            for (size_t i = 0; i < site->places.size(); ++i)
                if (site->places[i].airport == a) return static_cast<int>(i);
            return -1;
        };
        for (int i = 0; i < kMaxFlowFields; ++i) {
            const FlowField& f = flow->field(i);
            if (f.airport == nullptr) continue;
            s.inUse[static_cast<size_t>(placeOf(f.airport))] = f.runway;
            if (f.active) s.active.push_back(placeOf(f.airport));
        }
        for (int i = 0; i < kMaxTraffic; ++i) {
            const TrafficAircraft& a = system->aircraft()[static_cast<size_t>(i)];
            if (!a.active()) continue;
            truth::Craft& c = s.craft[static_cast<size_t>(i)];
            char name[kRadioTypeLen];
            radioTypeName(system->type(a.typeIndex).id, name);
            c.id = a.id;
            c.callSign = a.callSign;
            c.type = name;
            c.jet = system->type(a.typeIndex).jet();
            c.pose = a.cur;
            const FlowAircraft& f = flow->aircraft(i);
            if (f.id != a.id || f.field < 0) continue;
            c.place = placeOf(flow->field(f.field).airport);
            c.runway = f.runway;
            c.phase = f.phase;
            c.goArounds = f.goArounds;
            if (const BookEntry* e = flow->book(f.field).find(f.bookId))
                c.bookNm = e->distNm, c.bookS = e->etaS - t;
        }
        rules.step(snapshot(*system, *flow, airports, wind, pilot.view, t));
        for (const TrafficAircraft& a : system->aircraft())
            if (a.active()) callSignOf[a.id] = a.callSign;
        // TRAFFIC.md section 9: traffic gives way "45 s before it would come that close". A pass
        // that the player, carrying on as 45 s before, would not have made is the player's doing.
        flown.emplace_back(t, pilot.view);
        while (flown.front().first < t - 45) flown.pop_front();
        const unsigned tooClose = rules.finding(accept::Rule::TooClose).episodes;
        if (tooClose > closeSeen) {
            closeSeen = tooClose;
            const PlayerView& was = flown.front().second;
            const double sinceS = t - flown.front().first;
            double latDeg = was.latDeg, lonDeg = was.lonDeg;
            if (was.gsKt > 0)
                destinationPoint(was.latDeg, was.lonDeg, was.trackTrueRad,
                                 ktToMps(was.gsKt) * sinceS, latDeg, lonDeg);
            const double altFt = was.altMslFt + (was.onGround ? 0 : was.vsFpm / 60.0 * sinceS);
            bool own = false, theirs = false;
            for (const TrafficAircraft& a : system->aircraft()) {
                if (!a.active() ||
                    std::fabs(a.cur.altMslFt - pilot.view.altMslFt) > accept::kTooCloseFt ||
                    greatCircleDistM(a.cur.latDeg, a.cur.lonDeg, pilot.view.latDeg,
                                     pilot.view.lonDeg) > nmToM(accept::kTooCloseNm))
                    continue;
                const bool wouldHave = std::fabs(a.cur.altMslFt - altFt) <= accept::kTooCloseFt &&
                                       greatCircleDistM(a.cur.latDeg, a.cur.lonDeg, latDeg,
                                                        lonDeg) <= nmToM(accept::kTooCloseNm);
                (wouldHave ? theirs : own) = true;
            }
            if (own && !theirs)
                ++flewInto;
            else
                closeByTraffic = true;
        }
        tower.observe(s);
        const unsigned twice = rules.finding(accept::Rule::TwoOnRunway).episodes;
        if (twice > twiceSeen) {
            twiceSeen = twice;
            if (tower.onlyCrossing())
                ++crossed;
            else
                twoOnOne = true;
        }
        const unsigned taken = rules.finding(accept::Rule::RunwayTaken).episodes;
        if (taken > takenSeen) {
            takenSeen = taken;
            takenByOne = takenByOne || !tower.onlyCrossingMe();
        }
        s.held = tower.contact();
        s.heldSure = tower.contactSure();
        others.observe(s);
        watcher.tick(pilot.view, s);
        if (radio->count() != seen) {
            REQUIRE(radio->count() == seen + 1);
            seen = radio->count();
            const RadioExchange& ex = radio->log(0);
            const std::array<std::string, 2> rows = {ex.text.rows[0].text, ex.text.rows[1].text};
            const double talkS = radioTalkS(ex.text);
            if (trace) {
                double nm = 1e9;
                for (const Airport* a : site->flown)
                    nm = std::min(nm, accept::distNm(a->latDeg, a->lonDeg, pilot.view.latDeg,
                                                     pilot.view.lonDeg));
                std::printf("flight %d t=%.1f %.1f NM %.0f ft  %s  |  %s\n", spec.number, t, nm,
                            static_cast<double>(pilot.view.altAglFt), rows[0].c_str(),
                            rows[1].c_str());
            }
            if (ex.call.aircraftId == kPlayerId) {
                cockpit.heard(tower.say(rows, s).said);
                others.heard(t, talkS);
            } else {
                others.say(rows, s);
                tower.traffic(t, talkS, rows[0].find("GO AROUND") != std::string::npos);
            }
            if (trace && ex.call.aircraftId == kPlayerId) dump(t);
        }
        if (trace && tower.figures.objections.size() > shown) {
            for (; shown < tower.figures.objections.size(); ++shown)
                std::printf("flight %d OBJ %s\n", spec.number,
                            tower.figures.objections[shown].c_str());
            dump(t);
        }
    }
    others.finish();
    tower.finish();

    Result out;
    out.minutes = spec.minutes;
    out.done = watcher.done;
    out.done.wanted = cockpit.wanted;
    out.done.flewInto = flewInto;
    out.done.crossed = crossed;
    out.tower = tower.figures;
    char head[128];
    std::snprintf(head, sizeof head,
                  "set %u flight %d (%s %d, %s, wind %.0f/%.0f): ", (spec.seed - 1) / 100,
                  spec.number, kCategories[spec.category - 1], spec.variant, site->name.c_str(),
                  static_cast<double>(wind.fromTrueDeg), static_cast<double>(wind.kt));
    for (std::string& o : out.tower.objections) o.insert(0, head);
    for (const std::string& o : others.found) out.truth.push_back(head + o);
    out.about = others.about;
    for (int i = 0; i < accept::kRules; ++i) {
        const accept::Finding& f = rules.finding(static_cast<accept::Rule>(i));
        if (static_cast<accept::Rule>(i) == accept::Rule::TooClose && !closeByTraffic) continue;
        if (static_cast<accept::Rule>(i) == accept::Rule::TwoOnRunway && !twoOnOne) continue;
        if (static_cast<accept::Rule>(i) == accept::Rule::RunwayTaken && !takenByOne) continue;
        if (f.episodes == 0) continue;
        const char* rule = accept::ruleName(static_cast<accept::Rule>(i));
        out.rules.push_back(head + std::string(rule) + ": " + f.first);
        // The aircraft the finding names; the twin must have the rule as often.
        std::string who;
        static const std::regex id("id ([0-9]+) ");
        for (std::sregex_iterator m(f.first.begin(), f.first.end(), id), end; m != end; ++m)
            who += (who.empty() ? "" : " and ") +
                   callSignOf[static_cast<std::uint32_t>(std::stoul((*m)[1]))];
        out.rulesAbout.push_back({who, rule + (" x" + std::to_string(f.episodes)), f.firstS});
    }
    return out;
}

// Which of a flight's objections its silent twin has too: about the same aircraft, for the same
// reason, within 30 s. Each of the twin's answers for one only.
std::vector<bool> alsoAlone(const std::vector<truth::About>& pressed,
                            std::vector<truth::About> alone) {
    std::vector<bool> shared;
    for (const truth::About& p : pressed) {
        const auto q = std::find_if(alone.begin(), alone.end(), [&](const truth::About& a) {
            return !p.callSign.empty() && a.callSign == p.callSign && a.why == p.why &&
                   std::fabs(a.t - p.t) <= 30;
        });
        shared.push_back(q != alone.end());
        if (q != alone.end()) alone.erase(q);
    }
    return shared;
}

std::string first(const std::vector<std::string>& lines, size_t most = 8) {
    std::string out;
    for (size_t i = 0; i < std::min(lines.size(), most); ++i) out += "\n" + lines[i];
    return out;
}

// ---- the checker, proven on made-up moments -----------------------------------------------------

// The large field, its tower open, the wind 290 true at 10 (280 magnetic). The player is a Skyhawk
// 5 NM out on the final to 28R unless a test puts it elsewhere; traffic is put where a test wants.
struct Moment {
    std::unique_ptr<truth::Site> site;
    accept::Field f;
    TrafficWind wind{290, 10};
    truth::State s;
    std::unique_ptr<TowerChecker> checker;
    TrafficType type;

    explicit Moment(const char* typeId = "c172p", truth::SiteKind kind = truth::SiteKind::Large,
                    const char* into = "28R")
        : site(truth::makeSite(kind, 1)),
          type(shippedTypes()[static_cast<size_t>(test::typeIndex(typeId))]) {
        f.build(*site->places[0].airport);
        s.simTimeS = 100;
        s.active = {0};
        s.inUse.assign(site->places.size(), -1);
        s.inUse[0] = runway(into);
        playerAt(into, -5 * kNm, pathFt(-5 * kNm), 90);
        checker = std::make_unique<TowerChecker>(site->places, "SKYHAWK 52B", type, wind);
    }
    static double pathFt(double x) { return mToFt((300 - x) * std::tan(degToRad(3))); }
    int runway(const char* ident) const {
        const auto& all = f.airport->runways;
        for (size_t i = 0; i < all.size(); ++i)
            if (all[i].ident == ident) return static_cast<int>(i);
        FAIL("no runway " << ident);
        return 0;
    }
    void playerAt(const char* ident, double x, double upFt, double gsKt, double y = 0,
                  double offDeg = 0) {
        const int r = runway(ident);
        const LatLon p = f.rw.at(r, x, y);
        s.player.latDeg = p.latDeg;
        s.player.lonDeg = p.lonDeg;
        s.player.altMslFt = truth::kElevFt + upFt;
        s.player.altAglFt = static_cast<float>(upFt);
        s.player.onGround = upFt <= 0;
        s.player.gsKt = static_cast<float>(gsKt);
        s.player.vsFpm = upFt <= 0 ? 0.0f : -400.0f;
        s.player.trackTrueRad = s.player.headingTrueRad =
            static_cast<float>(wrap2Pi(f.rw[r].courseTrueRad + degToRad(offDeg)));
    }
    truth::Craft& put(int slot, const char* craftType, const char* ident, double x, double upFt,
                      double gsKt, FlowPhase phase = FlowPhase::Approach, double y = 0,
                      double offDeg = 0) {
        truth::Craft& c = s.craft[static_cast<size_t>(slot)];
        c = {};
        c.id = static_cast<std::uint32_t>(slot + 1);
        c.callSign = "ALASKA " + std::to_string(400 + slot);
        c.type = craftType;
        c.place = 0;
        c.runway = runway(ident);
        c.phase = phase;
        const LatLon p = f.rw.at(c.runway, x, y);
        c.pose.latDeg = p.latDeg;
        c.pose.lonDeg = p.lonDeg;
        c.pose.altMslFt = truth::kElevFt + upFt;
        c.pose.onGround = upFt <= 0;
        c.pose.gsKt = static_cast<float>(gsKt);
        c.pose.trackTrueRad = c.pose.headingTrueRad =
            static_cast<float>(wrap2Pi(f.rw[c.runway].courseTrueRad + degToRad(offDeg)));
        c.bookNm = x < 0 ? -x / kNm : -1;
        return c;
    }
    void clear(int slot) { s.craft[static_cast<size_t>(slot)] = {}; }
    void run(double seconds) {
        for (int i = std::lround(seconds / kTrafficTickS); i > 0; --i) {
            s.simTimeS += kTrafficTickS;
            checker->observe(s);
        }
    }
    void press(PlayerCall call) {
        run(0.1);
        checker->press(call, s.simTimeS);
    }
    // The rows as the HUD would have them: with a read back that fits without the airport's
    // name, or else the sentence cut at a comma over both rows.
    static std::array<std::string, 2> laidOut(std::string row0, std::string row1) {
        if (row0.size() <= 50) return {row0, row1};
        if (row0.find(" TOWER, ") != std::string::npos) {
            const size_t cut = row0.find("52B, ") + 4;
            return {row0.substr(0, cut), row0.substr(cut + 1)};
        }
        if (!row1.empty()) {  // the station gives way to keep the read back
            std::string shorter = row0;
            if (shorter.rfind("PORTLAND ", 0) == 0) shorter.erase(0, 9);
            if (shorter.size() <= 50) return {shorter, row1};
        }
        size_t cut = row0.rfind(", ", 49);
        if (row0.size() - cut - 2 > 50 && row0.rfind("PORTLAND ", 0) == 0) row0.erase(0, 9);
        cut = row0.rfind(", ", 49);
        return {row0.substr(0, cut + 1), row0.substr(cut + 2)};
    }
    void say(const std::string& row0, const std::string& row1 = "") {
        run(0.1);
        checker->say(laidOut(row0, row1), s);
    }
    // The player calls and, after the call and the pause, may be answered.
    void call(PlayerCall what = PlayerCall::Inbound,
              const std::string& line = "PORTLAND TOWER, SKYHAWK 52B, 5 MILE FINAL 28R") {
        press(what);
        say(line);
        run(5);
    }
    void land() {
        say("PORTLAND TOWER: SKYHAWK 52B, 28R CLEARED TO LAND, WIND 280/10",
            "CLEARED TO LAND 28R, SKYHAWK 52B");
    }
    std::vector<std::string>& found() { return checker->figures.objections; }
    bool objects(const char* why) {
        for (const std::string& o : found())
            if (o.find(why) != std::string::npos) return true;
        return false;
    }
};

#define CHECK_FINE(m) CHECK_MESSAGE((m).found().empty(), first((m).found()))
#define CHECK_OBJECTS(m, why) CHECK_MESSAGE((m).objects(why), why, first((m).found()))

const std::string kMe = "PORTLAND TOWER: SKYHAWK 52B, ";

// In contact from a 5 NM final; the tower says this and the objection is the one meant.
void wrong(const char* why, const std::string& words, const std::string& back = "",
           const std::function<void(Moment&)>& before = nullptr) {
    Moment m;
    m.call();
    if (before) before(m);
    m.say(kMe + words, back);
    CHECK_OBJECTS(m, why);
}
// The same, and nothing to object to.
void right(const std::string& words, const std::string& back = "",
           const std::function<void(Moment&)>& before = nullptr) {
    Moment m;
    m.call();
    if (before) before(m);
    m.say(kMe + words, back);
    CHECK_MESSAGE(m.found().empty(), words, first(m.found()));
}

}  // namespace

TEST_CASE("tower flights: the checker accepts true rows") {
    right("28R CLEARED TO LAND, WIND 280/10", "CLEARED TO LAND 28R, SKYHAWK 52B");
    right("28R CLEARED FOR THE OPTION, WIND 280/10", "28R CLEARED FOR THE OPTION, SKYHAWK 52B");
    right("28R IN USE, WIND 280/10", "28R, SKYHAWK 52B");
    right("28R, CONTINUE", "CONTINUING 28R, SKYHAWK 52B");
    right("28R, CONTINUE, TRAFFIC ON RUNWAY", "",
          [](Moment& m) { m.put(0, "SKYHAWK", "28R", 500, 0, 20, FlowPhase::Landing); });
    right("28R, CONTINUE, TRAFFIC ON 2 MILE FINAL", "",
          [](Moment& m) { m.put(0, "SKYHAWK", "28R", -2 * kNm, 640, 80); });
    right("28R, NUMBER 2, FOLLOW SKYHAWK ON 2 MILE FINAL", "",
          [](Moment& m) { m.put(0, "SKYHAWK", "28R", -2 * kNm, 640, 80); });
    // Behind somebody, without the wind, and at the longest without where that one is.
    right("NUMBER 2, FOLLOW BOEING 737 ON FINAL, 28R CLEARED TO LAND", "",
          [](Moment& m) { m.put(0, "BOEING 737", "28R", -1 * kNm, 330, 140); });
    right("NUMBER 2, FOLLOW BOEING 737, 28R CLEARED FOR THE OPTION", "",
          [](Moment& m) { m.put(0, "BOEING 737", "28R", -1 * kNm, 330, 140); });
    {
        // The longest, broken between the type and where it is: no comma, no read back.
        Moment m;
        m.call();
        m.put(0, "SKYHAWK", "28R", -2 * kNm, 640, 80);
        m.say("TOWER: SKYHAWK 52B, NUMBER 2, FOLLOW SKYHAWK",
              "ON 2 MILE FINAL, 28R CLEARED FOR THE OPTION");
        CHECK_FINE(m);
    }
    {
        // The player's own place, in every form, and the station dropped from a long row.
        Moment m;
        m.playerAt("28R", -1.5 * kNm, Moment::pathFt(-1.5 * kNm), 80);
        m.call(PlayerCall::Option, "PORTLAND TOWER, SKYHAWK 52B, FINAL 28R, FOR THE OPTION");
        m.say("TOWER: SKYHAWK 52B, 28R CLEARED FOR THE OPTION,", "WIND 280/10");
        CHECK_FINE(m);
    }
    {
        Moment m;
        m.playerAt("28R", -5 * kNm, 1500, 90);
        const double brg = radToDeg(initialBearingTrueRad(m.f.airport->latDeg, m.f.airport->lonDeg,
                                                          m.s.player.latDeg, m.s.player.lonDeg)) -
                           kMagVarDeg;
        const int compass = static_cast<int>(std::lround(wrap360(brg) / 45)) % 8;
        static constexpr const char* kNames[8] = {"NORTH", "NORTHEAST", "EAST", "SOUTHEAST",
                                                  "SOUTH", "SOUTHWEST", "WEST", "NORTHWEST"};
        const double nm = accept::distNm(m.f.airport->latDeg, m.f.airport->lonDeg,
                                         m.s.player.latDeg, m.s.player.lonDeg);
        m.press(PlayerCall::Inbound);
        m.say("PORTLAND TOWER, SKYHAWK 52B,",
              std::to_string(std::lround(nm)) + " MILES " + kNames[compass] + ", INBOUND");
        CHECK_FINE(m);
    }
    {
        // Ready, held for traffic, then cleared by itself; off, and the contact is over.
        Moment m;
        m.playerAt("28R", 60, 0, 0, 70);
        m.put(0, "SKYHAWK", "28R", -1 * kNm, 330, 80);
        m.call(PlayerCall::Ready, "PORTLAND TOWER, SKYHAWK 52B, READY FOR DEPARTURE 28R");
        m.say(kMe + "HOLD SHORT 28R,", "TRAFFIC ON FINAL");
        m.run(10);
        m.clear(0);
        m.run(3);
        m.say(kMe + "28R CLEARED FOR TAKEOFF, WIND 280/10", "28R CLEARED FOR TAKEOFF, SKYHAWK 52B");
        CHECK_FINE(m);
        m.playerAt("28R", 300, 50, 70);
        m.run(10);
        CHECK_FINE(m);
        CHECK(m.checker->contact() < 0);
        CHECK(m.checker->figures.takeoffKept == 1);
    }
    {
        Moment m;
        m.playerAt("28R", 60, 0, 0);
        m.put(0, "SKYHAWK", "28R", -1 * kNm, 330, 80);
        m.call(PlayerCall::Ready, "PORTLAND TOWER, SKYHAWK 52B, READY FOR DEPARTURE 28R");
        m.say(kMe + "HOLD POSITION, TRAFFIC ON FINAL", "HOLDING POSITION, SKYHAWK 52B");
        CHECK_FINE(m);
    }
    {
        Moment m;
        m.call();
        m.put(0, "SKYHAWK", "28R", 500, 0, 20, FlowPhase::Landing);
        m.playerAt("28R", -0.5 * kNm, Moment::pathFt(-0.5 * kNm), 75);
        m.say(kMe + "GO AROUND, TRAFFIC ON RUNWAY", "GOING AROUND, SKYHAWK 52B");
        CHECK_FINE(m);
        m.run(6);
        m.press(PlayerCall::GoingAround);
        m.say("PORTLAND TOWER, SKYHAWK 52B, GOING AROUND");
        m.run(5);
        m.say(kMe + "ROGER, MAKE RIGHT TRAFFIC 28R", "RIGHT TRAFFIC 28R, SKYHAWK 52B");
        CHECK_FINE(m);
        m.run(8);
        m.press(PlayerCall::Leaving);
        m.say("PORTLAND TOWER, SKYHAWK 52B, LEAVING THE AREA");
        m.run(5);
        m.say(kMe + "ROGER");
        m.run(2);
        CHECK_FINE(m);
        CHECK(m.checker->figures.rogers == 0);  // LEAVING is answered so anyway
        CHECK(m.checker->contact() < 0);
    }
    {
        Moment m("737");
        m.call(PlayerCall::Inbound, "PORTLAND TOWER, SKYHAWK 52B, 5 MILE FINAL 03");
        CHECK(m.objects("not on that final"));  // and 03 is long enough
        Moment jet("787-8");
        jet.playerAt("03", -5 * kNm, Moment::pathFt(-5 * kNm), 140);
        jet.call(PlayerCall::Inbound, "PORTLAND TOWER, SKYHAWK 52B, 5 MILE FINAL 03");
        jet.say(kMe + "UNABLE 03, TOO SHORT", "ROGER, SKYHAWK 52B");
        CHECK_FINE(jet);
    }
    const auto ready = [](Moment& m) {
        m.playerAt("28R", 60, 0, 0, 70);
        m.run(1);
        m.call(PlayerCall::Ready, "PORTLAND TOWER, SKYHAWK 52B, READY FOR DEPARTURE 28R");
    };
    {
        // A jet still slowing: by its speed now 72 s away, by the book 100.
        Moment m;
        ready(m);
        m.put(0, "BOEING 737", "28R", -4 * kNm, 1300, 200).bookS = 100;
        m.say(kMe + "28R CLEARED FOR TAKEOFF, WIND 280/10");
        CHECK_FINE(m);
        // Said again, it is not given again: somebody may be close by then.
        m.run(12);
        m.put(0, "BOEING 737", "28R", -2.4 * kNm, 800, 140).bookS = 62;
        m.call(PlayerCall::SayAgain, "PORTLAND TOWER, SAY AGAIN, SKYHAWK 52B");
        m.say(kMe + "28R CLEARED FOR TAKEOFF, WIND 280/10");
        CHECK_FINE(m);
    }
    {
        // Quiet held the answer back, and the next press comes first.
        Moment m;
        m.call();
        m.s.gpws = true;
        m.run(18);
        m.s.gpws = false;
        m.press(PlayerCall::SayAgain);
        m.land();
        CHECK_FINE(m);
    }
}

TEST_CASE("tower flights: the checker objects to false rows") {
    {
        Moment m;
        m.call();
        m.say("NORTH BEND TOWER: SKYHAWK 52B, 28R, CONTINUE");
        CHECK_OBJECTS(m, "another station");
    }
    wrong("no runway 36", "36 CLEARED TO LAND");
    wrong("not understood", "28R, CONTINUE, GOOD DAY");
    wrong("not understood", "28R");
    wrong("not understood", "28R CLEARED TO LAND, HOLD SHORT 28R");
    wrong("not understood", "28R, FOLLOW SKYHAWK ON FINAL, CONTINUE");
    wrong("names no runway", "CLEARED TO LAND");
    wrong("nobody is on the runway", "28R, CONTINUE, TRAFFIC ON RUNWAY");
    wrong("nobody is departing", "28R, CONTINUE, TRAFFIC DEPARTING");
    wrong("no traffic there", "28R, CONTINUE, TRAFFIC ON 2 MILE FINAL");
    wrong("no traffic there", "28R, CONTINUE, TRAFFIC ON 4 MILE FINAL", "",
          [](Moment& m) { m.put(0, "SKYHAWK", "28R", -2 * kNm, 640, 80); });
    const auto ahead = [](Moment& m) { m.put(0, "SKYHAWK", "28R", -2 * kNm, 640, 80); };
    wrong("not that many", "28R, NUMBER 3", "", ahead);
    wrong("not that many", "28R, NUMBER 2");
    wrong("no number, but somebody is ahead", "28R CLEARED TO LAND", "", ahead);
    wrong("nobody to follow", "28R, NUMBER 2, FOLLOW CHEROKEE ON 2 MILE FINAL", "", ahead);
    wrong("nobody to follow", "28R, NUMBER 2, FOLLOW SKYHAWK ON LEFT BASE", "", ahead);
    wrong("nobody to follow", "28R, NUMBER 2, FOLLOW BOEING 737 ON 8 MILE FINAL", "",
          [&](Moment& m) {
              ahead(m);
              m.put(1, "BOEING 737", "28R", -8 * kNm, 2500, 140);  // behind
          });
    wrong("no wind", "28R IN USE", "28R, SKYHAWK 52B");
    wrong("no wind", "28R CLEARED TO LAND", "CLEARED TO LAND 28R, SKYHAWK 52B");
    wrong("no wind", "28R CLEARED TO LAND");
    wrong("no read back", "28R, CONTINUE");
    wrong("not the read back", "ROGER", "ROGER, SKYHAWK 52B");
    wrong("FOLLOW without where", "28R, NUMBER 2, FOLLOW SKYHAWK", "28R, NUMBER 2, SKYHAWK 52B",
          [](Moment& m) { m.put(0, "SKYHAWK", "28R", -2 * kNm, 640, 80); });
    wrong("wrong wind direction", "28R IN USE, WIND 100/10");
    wrong("wrong wind speed", "28R IN USE, WIND 280/14");
    wrong("not calm", "28R IN USE, WIND CALM");
    wrong("not the runway in use", "28L IN USE, WIND 280/10");
    wrong("the wrong side", "ROGER, MAKE LEFT TRAFFIC 28R");
    wrong("TOO SHORT is not so", "UNABLE 28R, TOO SHORT");
    wrong("NOT PAVED is not so", "UNABLE 28R, NOT PAVED");
    wrong("not the read back", "28R CLEARED TO LAND", "CLEARED TO LAND 28L, SKYHAWK 52B");
    // The player's own words.
    const auto line = [](const char* why, const std::string& words, PlayerCall call,
                         const std::function<void(Moment&)>& before = nullptr) {
        Moment m;
        if (before) before(m);
        m.call(call, "PORTLAND TOWER, SKYHAWK 52B, " + words);
        CHECK_OBJECTS(m, why);
    };
    line("wrong miles", "8 MILES SOUTH, INBOUND", PlayerCall::Inbound);
    line("wrong direction", "5 MILES NORTH, INBOUND", PlayerCall::Inbound);
    line("not overhead", "OVERHEAD, INBOUND", PlayerCall::Inbound);
    line("wrong miles on final", "3 MILE FINAL 28R", PlayerCall::Inbound);
    line("wrong miles on final", "FINAL 28R", PlayerCall::Inbound);
    line("not on that final", "5 MILE FINAL 10R", PlayerCall::Inbound);
    line("not on that leg", "LEFT BASE 28R", PlayerCall::Inbound);
    line("not on that leg", "RIGHT DOWNWIND 28R", PlayerCall::Inbound);
    line("not on that leg", "LEFT DOWNWIND 28R", PlayerCall::Inbound,
         [](Moment& m) { m.playerAt("28R", 500, 1000, 90, kNm, 180); });  // right, not left
    line("not at that runway", "READY FOR DEPARTURE 28R", PlayerCall::Ready);
    line("not what was pressed", "5 MILE FINAL 28R", PlayerCall::Option);
}

TEST_CASE("tower flights: the checker objects to impossible rows") {
    wrong("not lined up", "28L CLEARED TO LAND");
    wrong("not lined up", "03 CLEARED TO LAND");
    wrong("not lined up", "28R CLEARED TO LAND", "",
          [](Moment& m) { m.playerAt("28R", -5 * kNm, 1500, 90, 0, 40); });
    wrong("too steep", "28R CLEARED TO LAND", "",
          [](Moment& m) { m.playerAt("28R", -2 * kNm, 3000, 90); });
    const auto holding = [](Moment& m) {
        m.playerAt("28R", 60, 0, 0, 70);
        m.run(1);
    };
    const char* takeoff = "28R CLEARED FOR TAKEOFF";
    wrong("not at the runway", takeoff);
    wrong("while moving", takeoff, "", [&](Moment& m) {
        holding(m);
        m.s.player.gsKt = 20;
    });
    wrong("somebody is on the runway", takeoff, "", [&](Moment& m) {
        holding(m);
        m.put(0, "SKYHAWK", "28R", 800, 0, 0, FlowPhase::Stopped);
    });
    wrong("somebody is rolling", takeoff, "", [&](Moment& m) {
        holding(m);
        m.put(0, "SKYHAWK", "03", 300, 0, 30, FlowPhase::Rolling);
    });
    wrong("somebody on final", takeoff, "", [&](Moment& m) {
        holding(m);
        m.put(0, "BOEING 737", "28R", -2.4 * kNm, 800, 90);  // inside 2.5 NM
    });
    wrong("somebody on final", takeoff, "", [&](Moment& m) {
        holding(m);
        m.put(0, "BOEING 737", "28R", -3.0 * kNm, 900, 140);  // 77 s away
    });
    const auto ready = [](const char* why, const std::string& words, double y) {
        Moment m;
        m.playerAt("28R", 60, 0, 0, y);
        m.call(PlayerCall::Ready, "PORTLAND TOWER, SKYHAWK 52B, READY FOR DEPARTURE 28R");
        m.say(kMe + words);
        CHECK_OBJECTS(m, why);
    };
    ready("HOLD SHORT, and on it", "HOLD SHORT 28R", 0);
    ready("HOLD POSITION, and not on", "HOLD POSITION", 70);
    wrong("HOLD in the air", "HOLD SHORT 28R");
    const auto goAround = [](const char* why, double x, double upFt, bool occupied) {
        Moment m;
        m.call();
        if (occupied) m.put(0, "SKYHAWK", "28R", 500, 0, 20, FlowPhase::Landing);
        m.playerAt("28R", x, upFt, 75);
        m.say(kMe + "GO AROUND, TRAFFIC ON RUNWAY", "GOING AROUND, SKYHAWK 52B");
        CHECK_OBJECTS(m, why);
    };
    goAround("nobody is on the runway", -0.5 * kNm, 200, false);
    goAround("not on final", 600, 200, true);
    goAround("below 100 ft", -100, 70, true);
    goAround("not on final", -5 * kNm, 1600, true);

    // Card: for takeoff "what is left of it ahead" counts.
    wrong("too little runway ahead", takeoff, "", [](Moment& m) { m.playerAt("28R", 2500, 0, 0); });
    Moment shortOf;
    shortOf.playerAt("28R", 2500, 0, 0);
    shortOf.call(PlayerCall::Ready, "PORTLAND TOWER, SKYHAWK 52B, READY FOR DEPARTURE 28R");
    shortOf.say(kMe + "UNABLE 28R, TOO SHORT", "ROGER, SKYHAWK 52B");
    CHECK_FINE(shortOf);

    // Card: rolling along a runway that does not conflict is in nobody's way where it crosses one
    // that does; standing there is.
    const auto crossing = [](double gsKt) {
        auto m = std::make_unique<Moment>();
        m->playerAt("28R", 60, 0, 0);
        const int other = m->runway("28L"), crossed = m->runway("03");
        double atM = 0;
        for (double x = 0; x < 2700; x += 5) {
            const LatLon q = m->f.rw.at(other, x, 0);
            const RunwayPos on = m->f.rw.position(crossed, q.latDeg, q.lonDeg);
            if (std::fabs(on.rightM) < 5) atM = x;
        }
        REQUIRE(atM > 0);
        m->put(0, "SKYHAWK", "28L", atM, 0, gsKt, FlowPhase::Rolling);
        m->call(PlayerCall::Ready, "PORTLAND TOWER, SKYHAWK 52B, READY FOR DEPARTURE 28R");
        m->say(kMe + "28R CLEARED FOR TAKEOFF, WIND 280/10",
               "CLEARED FOR TAKEOFF 28R, SKYHAWK 52B");
        return m;
    };
    CHECK_FALSE(crossing(60)->objects("on the runway"));
    CHECK(crossing(0)->objects("on the runway"));
}

TEST_CASE("tower flights: the other parallel is the player's when it is nearer by enough") {
    // Cleared for the right one, the player moves until the left one's centerline is nearer by so
    // much: what the tower then says again about each, and whether the old one is still right.
    const auto moved = [](truth::SiteKind kind, const std::string& station, const char* right,
                          const char* left, double nearerM, const char* said) {
        Moment m("c172p", kind, right);
        const std::string me = station + " TOWER: SKYHAWK 52B, ";
        const std::string row = me + right + " CLEARED TO LAND, WIND 280/10";
        m.call(PlayerCall::Inbound, station + " TOWER, SKYHAWK 52B, 5 MILE FINAL " + right);
        m.say(row);
        m.run(8);
        const LatLon onRight = m.f.rw.at(m.runway(right), -4 * kNm, 0);
        const double apartM =
            std::fabs(m.f.rw.position(m.runway(left), onRight.latDeg, onRight.lonDeg).rightM);
        double y = (apartM - nearerM) / 2;  // off the left one, towards the right one
        const LatLon q = m.f.rw.at(m.runway(left), -4 * kNm, y);
        if (std::fabs(m.f.rw.position(m.runway(right), q.latDeg, q.lonDeg).rightM) > apartM) y = -y;
        m.playerAt(left, -4 * kNm, Moment::pathFt(-4 * kNm), 90, y);
        m.run(8);
        m.press(PlayerCall::SayAgain);
        m.say(station + " TOWER, SAY AGAIN, SKYHAWK 52B");
        m.run(5);
        m.say(me + said + " CLEARED TO LAND, WIND 280/10");
        return m.objects("not lined up");
    };
    using truth::SiteKind;
    // 944 m apart: 300 m.
    CHECK_FALSE(moved(SiteKind::Large, "PORTLAND", "28R", "28L", 280, "28R"));
    CHECK(moved(SiteKind::Large, "PORTLAND", "28R", "28L", 280, "28L"));
    CHECK(moved(SiteKind::Large, "PORTLAND", "28R", "28L", 320, "28R"));
    CHECK_FALSE(moved(SiteKind::Large, "PORTLAND", "28R", "28L", 320, "28L"));
    // 305 m apart: 30 m.
    CHECK_FALSE(moved(SiteKind::PartTime, "HILLSBORO", "13R", "13L", 20, "13R"));
    CHECK(moved(SiteKind::PartTime, "HILLSBORO", "13R", "13L", 20, "13L"));
    CHECK(moved(SiteKind::PartTime, "HILLSBORO", "13R", "13L", 40, "13R"));
    CHECK_FALSE(moved(SiteKind::PartTime, "HILLSBORO", "13R", "13L", 40, "13L"));
}

TEST_CASE("tower flights: the checker objects to repeats, the unasked and bad timing") {
    {
        Moment m;  // nothing to say for 8 s: ROGER, and counted
        m.call();
        m.say(kMe + "ROGER");
        CHECK_FINE(m);
        CHECK(m.checker->figures.answers == 1);
        CHECK(m.checker->figures.rogers == 1);
    }
    {
        // Card: "Of parallel runways the player is lined up with the one whose centerline is
        // nearest": after a side-step the other clearance is owed within 3 s and 2 s more.
        Moment m;
        m.call();
        m.land();
        m.run(5);
        m.playerAt("28L", -4 * kNm, Moment::pathFt(-4 * kNm), 90);
        m.run(4);
        CHECK_FINE(m);
        m.run(4);
        CHECK_OBJECTS(m, "clearance to land is owed");
    }
    // Card: "A clearance for another runway ends the one before: back on the first, the player is
    // given it anew, without asking."
    for (const bool saysIt : {false, true}) {
        Moment m;
        m.call();
        m.land();
        m.run(5);
        m.playerAt("28L", -4 * kNm, Moment::pathFt(-4 * kNm), 90);
        m.run(4);
        m.say("PORTLAND TOWER: SKYHAWK 52B, 28L CLEARED TO LAND, WIND 280/10",
              "CLEARED TO LAND 28L, SKYHAWK 52B");
        m.run(12);
        m.playerAt("28R", -4 * kNm, Moment::pathFt(-4 * kNm), 90);
        m.run(4);
        if (saysIt) m.land();  // no repeat
        m.run(20);
        if (saysIt)
            CHECK_FINE(m);
        else
            CHECK_OBJECTS(m, "clearance to land is owed");  // owed again
    }
    for (const bool saysIt : {false, true}) {
        // The same for takeoff.
        Moment m;
        const auto holding = [&m](const char* ident) {
            m.playerAt(ident, 60, 0, 0, 70);
            m.run(1);
        };
        const auto cleared = [&m](const std::string& ident) {
            m.say(kMe + ident + " CLEARED FOR TAKEOFF, WIND 280/10");
            m.run(12);
        };
        for (const char* ident : {"28R", "28L"}) {
            holding(ident);
            m.call(PlayerCall::Ready,
                   std::string("PORTLAND TOWER, SKYHAWK 52B, READY FOR DEPARTURE ") + ident);
            cleared(ident);
        }
        holding("28R");
        if (saysIt) cleared("28R");  // no repeat, and not asked for
        m.run(20);
        if (saysIt)
            CHECK_FINE(m);
        else
            CHECK_OBJECTS(m, "takeoff clearance is owed");
    }
    {
        Moment m;
        m.call();
        m.land();
        m.run(10);
        m.land();
        CHECK_OBJECTS(m, "and not asked for");
    }
    {
        Moment m;  // asked again: said again
        m.call();
        m.land();
        m.run(10);
        m.press(PlayerCall::SayAgain);
        m.say("PORTLAND TOWER, SAY AGAIN, SKYHAWK 52B");
        m.run(5);
        m.land();
        CHECK_FINE(m);
        m.run(5);
        m.say(kMe + "28R, CONTINUE");
        CHECK_OBJECTS(m, "two sentences for one press");
        CHECK_OBJECTS(m, "takes the clearance back");
    }
    {
        Moment m;
        m.press(PlayerCall::Inbound);
        m.say("PORTLAND TOWER, SKYHAWK 52B, 5 MILE FINAL 28R");
        m.run(5);
        m.say("PORTLAND TOWER, SKYHAWK 52B, 5 MILE FINAL 28R");
        CHECK_OBJECTS(m, "two sentences for one press");
    }
    {
        Moment m;
        m.call();
        m.put(0, "SKYHAWK", "28R", 500, 0, 20, FlowPhase::Landing);
        m.playerAt("28R", -0.7 * kNm, Moment::pathFt(-0.7 * kNm), 75);
        m.say(kMe + "GO AROUND, TRAFFIC ON RUNWAY");
        m.run(10);
        m.say(kMe + "GO AROUND, TRAFFIC ON RUNWAY");
        CHECK_OBJECTS(m, "GO AROUND twice");
    }
    {
        Moment m;  // a new approach may be cleared again
        m.call();
        m.land();
        m.playerAt("28R", -1 * kNm, 300, 75);
        m.run(1);
        m.playerAt("28R", -0.5 * kNm, 700, 75);
        m.run(1);
        m.playerAt("28R", -5 * kNm, Moment::pathFt(-5 * kNm), 90);
        m.run(3);
        m.land();
        CHECK_FINE(m);
    }
    {
        Moment m;
        m.land();
        CHECK_OBJECTS(m, "without contact");
    }
    // The call is answered; what follows long after that was not asked for.
    for (const char* words : {"28R IN USE, WIND 280/10", "28R, CONTINUE", "28R, NUMBER 2"}) {
        Moment m;
        m.call();
        m.say(kMe + "28R, CONTINUE", "CONTINUING 28R, SKYHAWK 52B");
        m.run(40);
        m.say(kMe + words);
        CHECK_OBJECTS(m, "without being asked");
    }
    wrong("without contact", "28R CLEARED TO LAND", "", [](Moment& m) {  // beyond 11 NM
        m.playerAt("28R", -12 * kNm, 3000, 90);
        m.run(1);
    });
    wrong("without contact", "28R CLEARED TO LAND", "", [](Moment& m) {  // landed
        m.playerAt("28R", 500, 0, 40);
        m.run(5);
    });
    wrong("without contact", "28R CLEARED TO LAND", "", [](Moment& m) {  // left
        m.press(PlayerCall::Leaving);
        m.say("PORTLAND TOWER, SKYHAWK 52B, LEAVING THE AREA");
        m.run(30);
    });
    wrong("without contact", "28R CLEARED TO LAND", "", [](Moment& m) {  // the tower closes
        m.site->places[0].openMin = 11 * 60;
        m.site->places[0].closeMin = 12 * 60 + 3;
        m.run(100);
    });
    {
        Moment m;
        m.site->places[0].openMin = 13 * 60;
        m.site->places[0].closeMin = 14 * 60;
        m.call();
        CHECK_OBJECTS(m, "closed");
    }
    {
        Moment m;
        m.call();
        m.land();
        m.checker->traffic(m.s.simTimeS + 1, 3);
        CHECK_OBJECTS(m, "overlap");
    }
    {
        Moment m;
        m.press(PlayerCall::Inbound);
        m.say("PORTLAND TOWER, SKYHAWK 52B, 5 MILE FINAL 28R");
        m.run(3.4);  // the call is 3.3 s long
        m.land();
        CHECK_OBJECTS(m, "within 1 s of the call");
    }
    wrong("more than 15 s after", "28R CLEARED TO LAND", "", [](Moment& m) { m.run(15); });
    wrong("while GPWS talks", "28R CLEARED TO LAND", "", [](Moment& m) { m.s.gpws = true; });
    wrong("above 1x", "28R CLEARED TO LAND", "", [](Moment& m) { m.s.timeScale = 4; });
    wrong("below 200 ft", "28R CLEARED TO LAND", "", [](Moment& m) {
        m.playerAt("28R", -500, 150, 75);
        m.run(0.1);
    });
}

TEST_CASE("tower flights: the checker watches the promises and asks for what is owed") {
    const auto cleared = [](Moment& m) {
        m.playerAt("28R", 60, 0, 0, 70);
        m.call(PlayerCall::Ready, "PORTLAND TOWER, SKYHAWK 52B, READY FOR DEPARTURE 28R");
        m.say(kMe + "28R CLEARED FOR TAKEOFF, WIND 280/10", "28R CLEARED FOR TAKEOFF, SKYHAWK 52B");
    };
    {
        Moment m;  // somebody lands in front of the player
        cleared(m);
        m.put(0, "SKYHAWK", "28R", -200, 100, 70);
        m.run(1);
        m.put(0, "SKYHAWK", "28R", 300, 0, 60, FlowPhase::Landing);
        m.run(1);
        CHECK_OBJECTS(m, "lands in front");
    }
    {
        Moment m;  // or starts, five minutes later
        cleared(m);
        m.run(300);
        m.put(0, "SKYHAWK", "28R", 60, 0, 0, FlowPhase::HoldShort);
        m.run(1);
        m.put(0, "SKYHAWK", "28R", 90, 0, 25, FlowPhase::Rolling);
        m.run(1);
        CHECK_OBJECTS(m, "starts in front");
    }
    // Cleared to land, then the player flies on to the threshold.
    const auto lands = [](Moment& m, double takenAtX, bool sendAround) {
        m.call();
        m.land();
        bool said = false;
        for (double x = -5 * kNm; x < 100; x += 4) {
            m.playerAt("28R", x, std::max(20.0, Moment::pathFt(x)), 78);
            if (x > takenAtX) m.put(0, "SKYHAWK", "28R", 800, 0, 0, FlowPhase::Stopped);
            if (sendAround && !said && x > takenAtX + 300) {
                m.say(kMe + "GO AROUND, TRAFFIC ON RUNWAY");
                said = true;
            }
            m.run(0.1);
        }
    };
    {
        Moment m;
        lands(m, -2 * kNm, false);
        CHECK_OBJECTS(m, "no GO AROUND");
        Moment told;
        lands(told, -2 * kNm, true);
        CHECK_FINE(told);
        CHECK(told.checker->figures.landKept == 1);
        Moment late;  // too late for a word
        lands(late, -400, false);
        CHECK_FINE(late);
        CHECK(late.checker->figures.tooLate == 1);
    }
    {
        Moment m;
        m.press(PlayerCall::Inbound);
        m.run(12);
        CHECK_FINE(m);  // it may wait 20 s for its turn
        m.run(10);
        CHECK_OBJECTS(m, "never made");
        Moment quiet;
        quiet.press(PlayerCall::Inbound);
        quiet.s.gpws = true;
        quiet.run(1);
        quiet.s.gpws = false;
        quiet.run(30);
        CHECK_FINE(quiet);
        CHECK(quiet.checker->figures.pressesExcused == 1);
        Moment unanswered;
        unanswered.call();
        unanswered.run(25);
        CHECK_OBJECTS(unanswered, "no answer within 20 s");
    }
    {
        Moment m;  // lined up with a free runway and nothing is said
        m.call();
        m.say(kMe + "28R IN USE");
        m.run(22);
        CHECK_OBJECTS(m, "clearance to land is owed");
        Moment behind;  // not while somebody is ahead
        behind.put(0, "SKYHAWK", "28R", -2 * kNm, 640, 80);
        behind.call();
        behind.say(kMe + "28R, NUMBER 2", "28R, NUMBER 2, SKYHAWK 52B");
        behind.run(22);
        CHECK_FINE(behind);
    }
    {
        const auto waiting = [](Moment& m) {
            m.playerAt("28R", 60, 0, 0, 70);
            m.call(PlayerCall::Ready, "PORTLAND TOWER, SKYHAWK 52B, READY FOR DEPARTURE 28R");
            m.say(kMe + "HOLD SHORT 28R", "HOLDING SHORT 28R, SKYHAWK 52B");
            m.run(22);
        };
        Moment m;
        waiting(m);
        CHECK_OBJECTS(m, "takeoff clearance is owed");
        Moment busy;
        busy.put(0, "SKYHAWK", "28R", -3.5 * kNm, 1100, 80);
        waiting(busy);
        CHECK_FINE(busy);
    }
}

// TRAFFIC.md section 12: a GO AROUND of the traffic goes "directly after what is being said,
// without the gap" of the player's exchange; everything else keeps the 4 s.
TEST_CASE("tower flights: only a GO AROUND follows the player's exchange without the gap") {
    Moment m;
    m.put(0, "SKYHAWK", "28R", -kNm, Moment::pathFt(-kNm), 70);
    const auto gapObjected = [&](const std::string& words, const std::string& back) {
        truth::TruthChecker others(m.site->places, "c172p", m.wind, kMagVarDeg, truth::kNoon);
        truth::State s = m.s;
        others.observe(s);
        others.heard(s.simTimeS, 3);
        s.simTimeS += 3;
        others.observe(s);
        others.say({"PORTLAND TOWER: ALASKA 400, " + words, back}, s);
        for (const std::string& o : others.found)
            if (o.find("after the last one") != std::string::npos) return true;
        return false;
    };
    CHECK_FALSE(gapObjected("GO AROUND", "GOING AROUND, ALASKA 400"));
    CHECK(gapObjected("28R CLEARED TO LAND", "CLEARED TO LAND 28R, ALASKA 400"));
}

// Card A9: rolling along a runway that does not conflict is in nobody's way where it crosses one
// that does; the same for two of the traffic.
TEST_CASE("tower flights: two on parallels that cross a third runway are not two on one") {
    const auto crossing = [](const char* other, double gsKt) {
        Moment m;
        const int parallel = m.runway("28L"), crossed = m.runway("03");
        double atM = 0;
        for (double x = 0; x < 2700; x += 5) {
            const LatLon q = m.f.rw.at(parallel, x, 0);
            if (std::fabs(m.f.rw.position(crossed, q.latDeg, q.lonDeg).rightM) < 5) atM = x;
        }
        REQUIRE(atM > 0);
        m.put(0, "SKYHAWK", "28L", atM, 0, gsKt, FlowPhase::Rolling);
        m.put(1, "SKYHAWK", other, 500, 0, 90, FlowPhase::Rolling);
        m.run(0.1);
        return m.checker->onlyCrossing();
    };
    CHECK(crossing("28R", 60));
    CHECK_FALSE(crossing("28R", 0));  // one stands where they cross
    CHECK_FALSE(crossing("28L", 60));

    // The player on one parallel, the traffic rolling the other over the third.
    const auto mine = [](double gsKt) {
        Moment m;
        const int other = m.runway("28R"), crossed = m.runway("03");
        double atM = 0;
        for (double x = 0; x < 2700; x += 5) {
            const LatLon q = m.f.rw.at(other, x, 0);
            if (std::fabs(m.f.rw.position(crossed, q.latDeg, q.lonDeg).rightM) < 5) atM = x;
        }
        REQUIRE(atM > 0);
        m.playerAt("28L", 500, 0, 60);
        m.put(0, "SKYHAWK", "28R", atM, 0, gsKt, FlowPhase::Rolling);
        m.run(0.1);
        return m.checker->onlyCrossingMe();
    };
    CHECK(mine(60));
    CHECK_FALSE(mine(0));
}

TEST_CASE("tower flights: only what the silent twin has too is dropped") {
    const truth::About a{"ALASKA 400", "no word", 100}, nobody{"", "no word", 100};
    const auto shared = [&](const std::vector<truth::About>& twin) {
        return alsoAlone({a, a, nobody}, twin);
    };
    const std::vector<bool> none{false, false, false}, one{true, false, false};
    CHECK(shared({}) == none);
    CHECK(shared({{"ALASKA 400", "no word", 129}}) == one);  // and it answers for one only
    CHECK(shared({{"ALASKA 400", "no word", 131}}) == none);
    CHECK(shared({{"ALASKA 401", "no word", 100}}) == none);
    CHECK(shared({{"ALASKA 400", "another word", 100}}) == none);
    CHECK(shared({nobody}) == none);
}

namespace {

// The 100 scripts with the seeds of one set; only > 0: that flight alone. In set 0 the pilots must
// also have managed what their names say, and the tower have said every kind of sentence.
void flySet(int set, int only) {
    const auto start = std::chrono::steady_clock::now();
    Figures all;
    Done done;
    std::array<Done, 10> by{};
    std::vector<std::string> truthFound, rulesFound, alsoWithout;
    double minutes = 0;
    for (int n = only > 0 ? only : 1; n <= (only > 0 ? only : 100); ++n) {
        const Spec spec = specOf(n, set);
        const Result r = fly(spec);
        all.add(r.tower);
        done.add(r.done);
        by[static_cast<size_t>(spec.category - 1)].add(r.done);
        minutes += r.minutes;
        if (!r.truth.empty()) {
            const std::vector<bool> shared = alsoAlone(r.about, fly(spec, true).about);
            REQUIRE(shared.size() == r.truth.size());
            for (size_t i = 0; i < shared.size(); ++i)
                (shared[i] ? alsoWithout : truthFound).push_back(r.truth[i]);
        }
        // A5's rules stay strict in set 0; the other sets count what the twin has too.
        if (!r.rules.empty()) {
            const std::vector<bool> shared =
                set == 0 ? std::vector<bool>(r.rules.size())
                         : alsoAlone(r.rulesAbout, fly(spec, true).rulesAbout);
            for (size_t i = 0; i < shared.size(); ++i)
                (shared[i] ? alsoWithout : rulesFound).push_back(r.rules[i]);
        }
        // The pilots do what their names say.
        INFO("set ", set, " flight ", n, " ", kCategories[spec.category - 1], " ", spec.variant);
        const Done& d = r.done;
        switch (set == 0 ? spec.category : 0) {
        case 1: CHECK(d.landings >= 1); break;
        case 2: CHECK(d.otherRunway >= 1); break;
        case 3: CHECK(d.orbits >= 1); break;
        case 4: CHECK((d.goArounds >= 2 && d.landings >= 1)); break;
        case 5: CHECK((d.wanted == 0 && r.tower.said == decltype(r.tower.said){})); break;
        case 6: CHECK((d.left >= 1 && d.returned >= 1)); break;
        case 7: CHECK((d.wanted >= 1 && d.takeoffs >= 1)); break;
        case 8: CHECK(d.wanted >= 15); break;
        case 9: CHECK(d.takeoffs + d.landings >= 1); break;
        case 10: CHECK(d.landings >= 1); break;
        default: break;
        }
        if (only > 0)
            MESSAGE("landings " << d.landings << ", takeoffs " << d.takeoffs << ", go-arounds "
                                << d.goArounds << ", orbits " << d.orbits << ", other runway "
                                << d.otherRunway << ", left " << d.left << ", back " << d.returned
                                << ", runway taken on short final " << d.blocked << ", cut in "
                                << d.close << ", presses " << d.wanted);
    }
    const double secs =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();

    std::string kinds;
    for (int i = 1; i < kSaid; ++i)
        kinds += std::string(" ") + kSaidNames[i] + " " +
                 std::to_string(all.said[static_cast<size_t>(i)]) + ",";
    const auto n = [&](Said said) { return all.said[static_cast<size_t>(said)]; };
    std::printf(
        "tower flights: set %d, %d flights, %.0f min, %u presses of %u meant; said:%s unread %u; "
        "clearances %u, go-arounds %u, holds %u, %u answers, %u of them ROGER after 8 s "
        "(%.1f %%); takeoff promises %u (kept %u, "
        "taxied off %u), "
        "landing %u (kept %u, left %u); near excuses: too late for GO AROUND %u, press %u, "
        "superseded %u, NUMBER one off %u; flew %u landings, %u takeoffs, %u go-arounds, %u "
        "orbits, %u other runways, %u times left, %u short finals with the runway taken, the "
        "player flew into "
        "traffic %u times, %u pairs on parallels across a third runway; %.1f s\n",
        set, only > 0 ? 1 : 100, minutes, all.presses, done.wanted, kinds.c_str(), n(Said::Unread),
        n(Said::Land) + n(Said::LandOption) + n(Said::Takeoff), n(Said::GoAround), n(Said::Hold),
        all.answers, all.rogers, 100.0 * all.rogers / std::max(1u, all.answers),
        all.takeoffPromises, all.takeoffKept, all.takeoffVoid, all.landPromises, all.landKept,
        all.landVoid, all.tooLate, all.pressesExcused, all.superseded, all.numberAllowed,
        done.landings, done.takeoffs, done.goArounds, done.orbits, done.otherRunway, done.left,
        done.blocked, done.flewInto, done.crossed, secs);
    if (envInt("FSIM_TOWER_TRACE", 0) != 0) {
        for (const auto* found : {&all.objections, &truthFound, &rulesFound})
            for (const std::string& o : *found) std::printf("OBJECTION %s\n", o.c_str());
    }
    CHECK_MESSAGE(all.objections.empty(), all.objections.size(), " objections to the tower",
                  first(all.objections));
    CHECK_MESSAGE(truthFound.empty(), truthFound.size(), " objections to the traffic's calls",
                  first(truthFound));
    for (const std::string& o : alsoWithout) MESSAGE("A7 or A5, also without the button: " << o);
    // A5's own, after what A5 does: none in set 0, one that the twin has not in each other set.
    if (set == 0) {
        CHECK_MESSAGE(rulesFound.empty(), rulesFound.size(), " broken traffic rules",
                      first(rulesFound));
    } else {
        for (const std::string& o : rulesFound) MESSAGE("A5, the twin has not: " << o);
        CHECK(rulesFound.size() <= 1);
    }
    if (only > 0 || set != 0) return;
    CHECK(alsoWithout.size() <= 8);  // so that it can't grow unnoticed
    CHECK(done.blocked >= 3);
    CHECK(by[9].close >= 3);  // the cut-ins do cut in
    // Every kind of sentence, a few times: the flights can't pass by silence.
    for (int i = 1; i < kSaid; ++i)
        REQUIRE_MESSAGE(all.said[static_cast<size_t>(i)] >= 3, kSaidNames[i]);
    REQUIRE(all.takeoffKept >= 5);
    REQUIRE(all.landKept >= 20);
}

}  // namespace

TEST_CASE("tower flights: 100 flights that do the unexpected") {
    const int only = envInt("FSIM_TOWER_FLIGHT", 0);
    const int one = envInt("FSIM_TOWER_SET", -1);
    const int last = one >= 0 ? one : longTests() ? 5 : 0;
    for (int set = one >= 0 ? one : 0; set <= last; ++set) flySet(set, only);
}

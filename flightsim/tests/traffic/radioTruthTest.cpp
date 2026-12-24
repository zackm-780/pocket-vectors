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
#include "traffic/flowChecker.h"
#include "traffic/taxiFixture.h"
#include "world/AirportGeometry.h"
#include "world/terrain/TerrainService.h"

using namespace fsim;
using namespace fsim::traffic;
using fsim::traffic::accept::addRunwayAt;
using fsim::traffic::accept::envInt;
using fsim::traffic::accept::longTests;
using fsim::traffic::accept::onPavement;
using fsim::traffic::test::at;
using fsim::traffic::test::kMagVarDeg;
using fsim::traffic::test::VectorNavDb;

namespace {

constexpr double kNm = 1852;
constexpr float kElevFt = 500;

// ---- what the words claim -----------------------------------------------------------------------

enum class Phrase {
    Ils,
    MileFinal,
    Final,
    Entering,
    Downwind,
    Base,
    Land,
    Option,
    Number,
    Wind,
    LineUp,
    Takeoff,
    Taking,
    GoAround,
    GoingAround,
    Exit,
    ClearOf,
    PlayerFinal,
    PlayerRunway,
    Count
};
constexpr int kPhrases = static_cast<int>(Phrase::Count);
constexpr const char* kPhraseNames[kPhrases] = {"ILS",
                                                "n MILE FINAL",
                                                "FINAL",
                                                "ENTERING DOWNWIND",
                                                "DOWNWIND",
                                                "BASE",
                                                "CLEARED TO LAND",
                                                "OPTION",
                                                "NUMBER",
                                                "WIND",
                                                "LINE UP",
                                                "CLEARED TAKEOFF",
                                                "TAKING RUNWAY",
                                                "GO AROUND",
                                                "GOING AROUND",
                                                "EXIT",
                                                "CLEAR OF",
                                                "player ON FINAL",
                                                "player ON RUNWAY"};

struct Claim {
    Phrase phrase = Phrase::Count;
    std::string runway, who;  // who: the player's type
    int side = 0;             // -1 left, +1 right
    int number = 0;           // miles, or the number to land
    int fromMagDeg = 0, kt = 0;
};

struct Words {
    std::vector<std::string> stations, callSigns, runways, unread;
    std::vector<Claim> claims;
    bool traffic = false;  // "... TRAFFIC": a pilot to whoever listens, else it is the tower's
};

template <class T> void addOnce(std::vector<T>& to, const T& value) {
    if (std::find(to.begin(), to.end(), value) == to.end()) to.push_back(value);
}

struct Pattern {
    Phrase phrase;
    std::regex re;
    int rwA, rwB, side, number;  // capture groups, 0: none
};
const std::vector<Pattern>& patterns() {
    static const std::vector<Pattern> all = [] {
        const std::string r = "(\\d{1,2}[LCR]?)", rw = "(?:RUNWAY )?" + r,
                          around = "(?:(?:RUNWAY )?" + r + " )?", after = "(?: " + rw + ")?",
                          side = "(LEFT|RIGHT) ";
        const auto re = [](const std::string& s) { return std::regex(s); };
        return std::vector<Pattern>{
            {Phrase::Ils, re("ILS " + rw), 1, 0, 0, 0},
            {Phrase::MileFinal, re("(\\d+) MILE FINAL " + rw), 2, 0, 0, 1},
            {Phrase::Final, re("FINAL " + rw), 1, 0, 0, 0},
            {Phrase::Entering, re("ENTERING " + side + "DOWNWIND " + rw), 2, 0, 1, 0},
            {Phrase::Downwind, re(side + "DOWNWIND " + rw), 2, 0, 1, 0},
            {Phrase::Base, re(side + "BASE " + rw), 2, 0, 1, 0},
            {Phrase::Land, re(around + "CLEARED TO LAND" + after), 1, 2, 0, 0},
            {Phrase::Option, re(around + "CLEARED FOR THE OPTION" + after), 1, 2, 0, 0},
            {Phrase::Number, re("NUMBER (\\d+)"), 0, 0, 0, 1},
            {Phrase::Wind, re("WIND (?:CALM|(\\d{3})(?: AT |/| )(\\d{1,3})(?: KT)?)"), 0, 0, 0, 0},
            {Phrase::LineUp, re(around + "LINE UP AND WAIT" + after), 1, 2, 0, 0},
            {Phrase::Takeoff, re(around + "CLEARED FOR TAKEOFF" + after), 1, 2, 0, 0},
            {Phrase::Taking, re("TAKING " + rw), 1, 0, 0, 0},
            {Phrase::GoAround, re("GO AROUND" + after), 1, 0, 0, 0},
            {Phrase::GoingAround, re("GOING AROUND" + after), 1, 0, 0, 0},
            {Phrase::Exit, re("EXIT " + rw + "(?: WHEN ABLE)?"), 1, 0, 0, 0},
            {Phrase::ClearOf, re("CLEAR OF " + rw), 1, 0, 0, 0},
            {Phrase::PlayerFinal, re("([A-Z][A-Z ]*) ON FINAL"), 0, 0, 0, 0},
            {Phrase::PlayerRunway, re("([A-Z][A-Z ]*) ON RUNWAY"), 0, 0, 0, 0}};
    }();
    return all;
}

// Every part between commas has to be understood: what isn't read can't be checked.
Words readWords(const std::array<std::string, 2>& rows, const std::vector<std::string>& names) {
    static const std::regex station("(.+) (TOWER|TRAFFIC)"), runway("RUNWAY (\\d{1,2}[LCR]?)"),
        exiting("EXITING (\\d{1,2}[LCR]?)"), option("CLEARED OPTION (\\d{1,2}[LCR]?)"),
        callSign("[A-Z0-9 -]*\\d[A-Z0-9 -]*");
    Words w;
    bool readBackOfExit = false, readBackOfOption = false;
    for (const std::string& row : rows) {
        size_t from = 0;
        while (from < row.size()) {
            const size_t end = std::min(row.find_first_of(",:", from), row.size());
            std::string part = row.substr(from, end - from);
            from = end + 1;
            while (!part.empty() && part.front() == ' ') part.erase(0, 1);
            while (!part.empty() && (part.back() == ' ' || part.back() == '.')) part.pop_back();
            if (part.empty()) continue;
            std::smatch m;
            const Pattern* found = nullptr;
            for (const Pattern& p : patterns())
                if (std::regex_match(part, m, p.re)) {
                    found = &p;
                    break;
                }
            if (found != nullptr) {
                Claim c;
                c.phrase = found->phrase;
                for (const int g : {found->rwA, found->rwB})
                    if (g > 0 && m[static_cast<size_t>(g)].matched) {
                        c.runway = m[static_cast<size_t>(g)];
                        addOnce(w.runways, c.runway);
                    }
                if (found->side > 0)
                    c.side = m[static_cast<size_t>(found->side)] == "LEFT" ? -1 : 1;
                if (found->number > 0) c.number = std::stoi(m[static_cast<size_t>(found->number)]);
                if (c.phrase == Phrase::Wind && m[1].matched) {
                    c.fromMagDeg = std::stoi(m[1]);
                    c.kt = std::stoi(m[2]);
                }
                if (c.phrase == Phrase::PlayerFinal || c.phrase == Phrase::PlayerRunway)
                    c.who = m[1];
                w.claims.push_back(c);
            } else if (std::regex_match(part, m, station)) {
                addOnce(w.stations, m[1].str());
                w.traffic = w.traffic || m[2] == "TRAFFIC";
            } else if (std::find(names.begin(), names.end(), part) != names.end()) {
                addOnce(w.stations, part);
            } else if (std::regex_match(part, m, exiting)) {
                addOnce(w.runways, m[1].str());
                readBackOfExit = true;
            } else if (std::regex_match(part, m, option)) {
                addOnce(w.runways, m[1].str());
                readBackOfOption = true;
            } else if (std::regex_match(part, m, runway)) {
                addOnce(w.runways, m[1].str());
            } else if (std::regex_match(part, callSign)) {
                addOnce(w.callSigns, part);
            } else if (part != "TOWER") {
                w.unread.push_back(part);
            }
        }
    }
    // A read back repeats the instruction: each thing is claimed once.
    const auto has = [&](Phrase phrase) {
        for (const Claim& c : w.claims)
            if (c.phrase == phrase) return true;
        return false;
    };
    std::vector<Claim> once;
    for (const Claim& c : w.claims) {
        bool again = c.phrase == Phrase::GoingAround && has(Phrase::GoAround);
        for (Claim& o : once)
            if (o.phrase == c.phrase && o.side == c.side && o.number == c.number &&
                (o.runway == c.runway || o.runway.empty() || c.runway.empty())) {
                if (o.runway.empty()) o.runway = c.runway;
                again = true;
            }
        if (!again) once.push_back(c);
    }
    w.claims = once;
    if (readBackOfExit && !has(Phrase::Exit)) w.unread.push_back("EXITING without the instruction");
    if (readBackOfOption && !has(Phrase::Option))
        w.unread.push_back("CLEARED OPTION without the clearance");
    return w;
}

// ---- what is so ---------------------------------------------------------------------------------

struct Craft {
    std::uint32_t id = 0;  // 0: an empty slot
    std::string callSign;
    bool jet = false;
    int place = -1;  // the flow has it at this airport, -1: it is not one of the flow's
    int runway = -1;
    FlowPhase phase = FlowPhase::Approach;
    int goArounds = 0;
    double bookNm = -1;  // what the flow's runway book has it still to fly, -1: not in it
    TrafficPose pose;
};

struct State {
    double simTimeS = 0;
    PlayerView player;
    std::array<Craft, kMaxTraffic> craft{};
    std::vector<int> active;  // the airports the flow has active
    bool gpws = false;
    int timeScale = 1;
};

struct Place {
    const Airport* airport = nullptr;
    std::string name;               // on the radio
    int openMin = 0, closeMin = 0;  // of the tower, local; equal: always
    bool tower = false;
};

TrafficPose poseOf(const PlayerView& p) {
    TrafficPose q;
    q.latDeg = p.latDeg;
    q.lonDeg = p.lonDeg;
    q.altMslFt = p.altMslFt;
    q.headingTrueRad = p.headingTrueRad;
    q.trackTrueRad = p.trackTrueRad;
    q.gsKt = p.gsKt;
    q.vsFpm = p.vsFpm;
    q.onGround = p.onGround;
    return q;
}

// An aircraft as seen from one runway.
struct Rel {
    double x = 0, y = 0;  // metres from the threshold along the landing direction, right of it
    double offDeg = 0;    // track from the landing direction
    double upFt = 0;      // above the airport
    bool air = false;
    float vsFpm = 0, gsKt = 0;

    double dNm() const { return -x / kNm; }
    bool linedUp(double mostDeg) const {
        return air && x < 0 && std::fabs(offDeg) < mostDeg && std::fabs(y) < -0.12 * x + 100;
    }
    bool final() const { return linedUp(20) && vsFpm < 300; }
    bool downwind(int side) const {
        return air && std::fabs(wrap180(offDeg - 180)) < 25 && side * y > 0 &&
               std::fabs(y) >= 0.25 * kNm && std::fabs(y) <= 3.2 * kNm && upFt >= 400 &&
               upFt <= 2600;
    }
    bool entering(int side) const {
        const double a = std::fabs(wrap180(offDeg - 180));
        return air && side * y > 0 && std::fabs(y) < 3.2 * kNm && a >= 20 && a <= 70 &&
               side * std::sin(degToRad(offDeg)) < 0;
    }
    bool base(int side) const {
        return air && x < 0 && side * y > 0 && std::fabs(wrap180(offDeg + side * 90)) < 40;
    }
    // On base, in the turn from it, or on final: closing on the line, before the threshold.
    bool baseOrFinal() const {
        const int side = y > 0 ? 1 : -1;
        return final() || (air && x < 0 && std::fabs(offDeg) <= 130 && vsFpm < 300 &&
                           side * std::sin(degToRad(offDeg)) < 0);
    }
};

// ---- the checker --------------------------------------------------------------------------------

struct Totals {
    std::array<unsigned, kPhrases> phrases{};
    std::array<unsigned, kRadioDrops> dropped{};
    std::array<unsigned, kRadioCallKinds> kinds{};  // as the radio names them, for the report
    std::map<std::string, unsigned> gone;           // called and gone within 60 s, by phase
    unsigned exchanges = 0, fromGround = 0, unresolved = 0, kept = 0;
    unsigned takeoffs = 0, landings = 0, lowPasses = 0;  // the player's
    // What became of those cleared to land, and of the others owed a GO AROUND.
    std::map<std::string, unsigned> cleared, uncleared;
    std::vector<std::string> objections;
};

class TruthChecker {
public:
    TruthChecker(std::vector<Place> places, std::string playerType, const TrafficWind& wind,
                 float magVarDeg, int startMin)
        : places_(std::move(places)), playerType_(std::move(playerType)), wind_(wind),
          magVarDeg_(magVarDeg), startMin_(startMin) {
        fields_.resize(places_.size());
        for (size_t i = 0; i < places_.size(); ++i) {
            fields_[i].build(*places_[i].airport);
            names_.push_back(places_[i].name);
        }
    }

    std::vector<std::string> found;  // objections, at once and later
    Totals totals;                   // fromGround, unresolved and kept (promises)
    bool key = false;                // RADIO CHATTER is KEY

    // Every tick, before say().
    void observe(const State& s) {
        for (const Craft& c : s.craft) {
            if (c.id == 0) continue;
            Past& p = past_[c.id];
            if (p.seen && (p.pose.onGround != c.pose.onGround || p.goArounds != c.goArounds))
                ++p.events;
            const bool sent = sentAway(p, c);
            p.bookNm = c.bookNm;
            p.seen = true;
            p.pose = c.pose;
            p.goArounds = c.goArounds;
            p.phase = c.phase;
            if (c.place < 0) continue;
            const accept::Field& f = fields_[static_cast<size_t>(c.place)];
            if (c.runway >= 0) follow(p, c, sent, s);
            for (int r = 0; r < f.rw.count(); ++r) {
                const size_t i = static_cast<size_t>(r);
                const bool on = c.pose.onGround && onRunway(c.place, r, c.pose, 5);
                if (on) p.lastOnS[i] = s.simTimeS;
                if (!on || c.pose.gsKt >= 1)
                    p.stoodFromS[i] = -1;
                else if (p.stoodFromS[i] < 0)
                    p.stoodFromS[i] = s.simTimeS;
            }
        }
        lookAtPlayer(s);
        if (s.gpws || s.timeScale > 1 || landing_) quiet_.insert(s.simTimeS);
        for (size_t i = 0; i < promises_.size();) {
            if (settled(promises_[i], s)) {
                promises_.erase(promises_.begin() + static_cast<long>(i));
                ++totals.kept;
            } else {
                ++i;
            }
        }
    }

    // The exchange that begins now; returns how many objections it raised at once.
    size_t say(const std::array<std::string, 2>& rows, const State& s) {
        const size_t before = found.size();
        const Words w = readWords(rows, names_);
        said_ = "\"" + rows[0] + "\" / \"" + rows[1] + "\"";
        const auto no = [&](const std::string& why) {
            object(s.simTimeS, said_, why, s, subject_);
        };
        subject_ = 0;
        manners(rows, s, no);
        for (const std::string& u : w.unread) no("not understood: " + u);
        for (const Claim& c : w.claims) ++totals.phrases[static_cast<size_t>(c.phrase)];
        ++totals.exchanges;
        if (w.claims.empty()) no("says nothing");
        if (w.stations.size() > 1) no("two stations");
        if (w.runways.size() > 1) no("two runways in one exchange");
        if (w.callSigns.size() != 1) {
            no("not one call sign");
            return found.size() - before;
        }
        const Craft* craft = nullptr;
        int matches = 0;
        for (const Craft& c : s.craft)
            if (c.id != 0 && c.callSign == w.callSigns[0]) {
                craft = &c;
                ++matches;
            }
        if (matches != 1) {
            no(std::to_string(matches) + " aircraft have the call sign");
            return found.size() - before;
        }
        subject_ = craft->id;
        exchanges_.back().id = craft->id;
        if (craft->place < 0) {
            no("the aircraft is not one of any airport's flow");
            return found.size() - before;
        }
        const Place& place = places_[static_cast<size_t>(craft->place)];
        station(w, place, craft->place, s, no);
        const std::string ident = w.runways.empty() ? "" : w.runways[0];
        int r = -1;
        for (size_t i = 0; i < place.airport->runways.size(); ++i)
            if (place.airport->runways[i].ident == ident) r = static_cast<int>(i);
        if (!ident.empty() && r < 0) {
            no("no runway " + ident + " there");
            return found.size() - before;
        }
        promises_.push_back({Promise::Pool, craft->id, craft->place, r, 0, s.simTimeS,
                             craft->goArounds, false, said_});
        for (const Claim& c : w.claims) claim(c, *craft, r, s, no);
        for (const Claim& c : w.claims)
            if (c.phrase == Phrase::Land || c.phrase == Phrase::Option) {
                past_[craft->id].cleared = true;
                past_[craft->id].decided = false;
            }
        for (const Claim& c : w.claims)
            if (c.phrase == Phrase::GoAround || c.phrase == Phrase::GoingAround) {
                past_[craft->id].aroundSaidS = s.simTimeS;
                past_[craft->id].approached = true;
            }
        const auto says = [&](Phrase phrase) {
            for (const Claim& c : w.claims)
                if (c.phrase == phrase) return true;
            return false;
        };
        if (r >= 0 && (says(Phrase::Land) || says(Phrase::Option)) && !says(Phrase::Number) &&
            ahead(*craft, r, s).first > 0)
            no("no number, but somebody is ahead");
        twice(w, *craft, r, s, no);
        return found.size() - before;
    }

    void finish() {
        totals.unresolved += static_cast<unsigned>(promises_.size());
        for (const Promise& p : promises_) {
            if (p.kind == Promise::Outcome) ++totals.cleared["cut by a reset"];
            if (p.kind == Promise::Owed) ++fate(p)["cut by a reset"];
        }
        promises_.clear();
    }

private:
    struct Past {
        bool seen = false;
        TrafficPose pose;
        int goArounds = 0;
        FlowPhase phase = FlowPhase::Approach;
        unsigned events = 0;  // touchdowns, takeoffs and go-arounds
        std::array<double, kMaxRunwayEnds> lastOnS;
        std::array<double, kMaxRunwayEnds> stoodFromS;
        double aroundSaidS = -1e9;  // when GO AROUND was last said about it
        bool approached = false;    // on final or told to go around, and on no downwind since
        double bookNm = -1;         // what was left of its way a tick ago
        double closeS = -1e9;       // when it last had 5 NM or less to fly, on base or final
        double decidedS = -1e9;     // when the flow last sent it another way
        bool decided = false;       // ... and that still counts for this approach
        bool cleared = false;       // told it may land, this approach
        Past() {
            lastOnS.fill(-1e9);
            stoodFromS.fill(-1);
        }
    };
    struct Promise {
        enum Kind { Pool, Downwind, NoTouchAndGo, Airborne, Around, Outcome, Owed, StaysDown } kind;
        std::uint32_t id;
        int place, runway, side;
        double sinceS;
        int goArounds;
        bool flag;  // NoTouchAndGo: has touched down; Around: has left the final; Owed: cleared
        std::string rows;
        double offDeg = 0, alongM = 0;  // Around: track and place when it was said
        double leftS = -1;              // Outcome: when it left the final
        double lowFt = 1e9;             // Outcome: the lowest on the final
    };
    struct Said {
        double startS, endS;
        std::uint32_t id;
    };
    struct Told {
        unsigned events = 0, times = 0;
        double dNm = 0;
    };

    Rel rel(int place, int r, const TrafficPose& p) const {
        const accept::Field& f = fields_[static_cast<size_t>(place)];
        const RunwayPos q = f.rw.position(r, p.latDeg, p.lonDeg);
        Rel o;
        o.x = q.alongM;
        o.y = q.rightM;
        o.offDeg = wrap180(radToDeg(static_cast<double>(p.trackTrueRad) - f.rw[r].courseTrueRad));
        o.upFt = p.altMslFt - f.airport->elevFt;
        o.air = !p.onGround;
        o.vsFpm = p.vsFpm;
        o.gsKt = p.gsKt;
        return o;
    }
    bool onRunway(int place, int r, const TrafficPose& p, double marginM) const {
        const accept::Field& f = fields_[static_cast<size_t>(place)];
        return onPavement(f.rw[r], f.rw.position(r, p.latDeg, p.lonDeg), marginM);
    }
    // Some runway that can't be used at the same time as r.
    bool onConflicting(int place, int r, const TrafficPose& p, double marginM) const {
        const accept::Field& f = fields_[static_cast<size_t>(place)];
        for (int j = 0; j < f.rw.count(); ++j)
            if (f.conflict(r, j) && onRunway(place, j, p, marginM)) return true;
        return false;
    }
    bool towerOpenAt(const Place& p, double t) const {
        if (!p.tower) return false;
        if (p.openMin == p.closeMin) return true;
        const int now = (startMin_ + static_cast<int>(std::floor(t / 60))) % 1440;
        return p.openMin < p.closeMin ? now >= p.openMin && now < p.closeMin
                                      : now >= p.openMin || now < p.closeMin;
    }
    double toAirportNm(const Airport& a, double latDeg, double lonDeg) const {
        return accept::distNm(a.latDeg, a.lonDeg, latDeg, lonDeg);
    }
    std::string describe(const State& s, std::uint32_t id) const {
        std::string out;
        char line[400];
        for (size_t i = 0; i < places_.size(); ++i)
            if (std::find(s.active.begin(), s.active.end(), static_cast<int>(i)) !=
                s.active.end()) {
                std::snprintf(line, sizeof line, "\n  active %s %s: player %.1f NM, tower %d",
                              places_[i].airport->ident.c_str(), places_[i].name.c_str(),
                              toAirportNm(*places_[i].airport, s.player.latDeg, s.player.lonDeg),
                              towerOpenAt(places_[i], s.simTimeS) ? 1 : 0);
                out += line;
            }
        int home = -1;
        for (const Craft& c : s.craft)
            if (c.id == id && id != 0) home = c.place;
        const auto one = [&](const char* who, const TrafficPose& p, int place, int runway) {
            if (place < 0 || runway < 0) return;
            const Rel o = rel(place, runway, p);
            std::snprintf(line, sizeof line,
                          "\n  %s: rw %s x %.0f y %.0f off %.0f up %.0f gs %.0f vs %.0f %s", who,
                          places_[static_cast<size_t>(place)]
                              .airport->runways[static_cast<size_t>(runway)]
                              .ident.c_str(),
                          o.x, o.y, o.offDeg, o.upFt, static_cast<double>(o.gsKt),
                          static_cast<double>(o.vsFpm), o.air ? "air" : "gnd");
            out += line;
        };
        int runway = 0;
        for (const Craft& c : s.craft)
            if (c.id == id && id != 0) runway = c.runway;
        one("player", poseOf(s.player), home, runway);
        for (const Craft& c : s.craft) {
            if (c.id == 0 || c.place != home || home < 0) continue;
            char who[96];
            std::snprintf(who, sizeof who, "%s%s id %u %s ga %d", c.id == id ? "> " : "",
                          c.callSign.c_str(), c.id, flowPhaseName(c.phase), c.goArounds);
            one(who, c.pose, c.place, c.runway);
        }
        return out;
    }
    void object(double t, const std::string& rows, const std::string& why, const State& s,
                std::uint32_t id) {
        char head[64];
        std::snprintf(head, sizeof head, "t=%.1f ", t);
        found.push_back(head + rows + ": " + why + describe(s, id));
    }
    template <class No>
    void manners(const std::array<std::string, 2>& rows, const State& s, const No& no) {
        const double t = s.simTimeS;
        for (const std::string& row : rows) {
            if (row.size() > 50) no("row of " + std::to_string(row.size()) + " characters");
            if (row.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789 ,:/-.") !=
                std::string::npos)
                no("characters the HUD doesn't have");
        }
        if (s.gpws) no("begins while GPWS talks");
        if (s.timeScale > 1) no("begins above 1x");
        if (landing_) no("begins while the player lands");
        while (!begins_.empty() && t - begins_.front() > 59.95) begins_.pop_front();
        begins_.push_back(t);
        if (begins_.size() > 5) no("more than 5 in 60 s");
        if (t < lastEndS_ + 4 - 0.05) no("less than 4 s after the last one");
        lastEndS_ = t + std::max(2.5, static_cast<double>(rows[0].size() + rows[1].size()) / 14.0);
        exchanges_.push_back({t, lastEndS_, 0});
    }

    // {on or beside a runway there; landing there, leaving it or in its pattern}
    std::pair<bool, bool> playerAtField(int place, const State& s) const {
        const accept::Field& f = fields_[static_cast<size_t>(place)];
        std::pair<bool, bool> at{false, false};
        for (int r = 0; r < f.rw.count(); ++r) {
            const Rel o = rel(place, r, poseOf(s.player));
            at.first = at.first || (!o.air && onRunway(place, r, poseOf(s.player), 100));
            const double pastM = o.x - f.rw[r].endM;
            at.second =
                at.second || (o.linedUp(30) && o.dNm() <= 10) ||
                (o.air && std::fabs(o.offDeg) < 30 && o.x >= 0 && pastM < 5 * kNm &&
                 std::fabs(o.y) < 600) ||
                (o.air && o.upFt < 3000 && std::fabs(o.x) < 4 * kNm && std::fabs(o.y) < 3.5 * kNm);
        }
        at.second = at.second || at.first;
        return at;
    }

    template <class No>
    void station(const Words& w, const Place& place, int index, const State& s, const No& no) {
        if (!w.stations.empty() && w.stations[0] != place.name)
            no("the aircraft is at " + place.name + ", not " + w.stations[0]);
        if (std::find(s.active.begin(), s.active.end(), index) == s.active.end())
            no("the station is not an active airport");
        // The field the player lands at, leaves or is on or beside a runway of comes first, then
        // the one whose pattern it is in, then the nearest.
        double nearest = 1e9;
        bool clearly = false, here = false, maybe = false;
        for (const int i : s.active) {
            nearest = std::min(nearest, toAirportNm(*places_[static_cast<size_t>(i)].airport,
                                                    s.player.latDeg, s.player.lonDeg));
            const auto [sure, could] = playerAtField(i, s);
            clearly = clearly || sure;
            here = here || (i == index && sure);
            maybe = maybe || (i == index && could);
        }
        if (clearly && !here) no("the player is on or beside a runway of another field");
        if (!clearly && !maybe &&
            toAirportNm(*place.airport, s.player.latDeg, s.player.lonDeg) > nearest + 2.2)
            no("another station is more than 2.2 NM nearer");
        // "TRAFFIC" only without an open tower, anything else only with one.
        bool fits = false;
        for (const double dt : {0.0, -1.1, 1.1})
            fits = fits || towerOpenAt(place, s.simTimeS + dt) != w.traffic;
        if (!fits) no(w.traffic ? "TRAFFIC while the tower is open" : "TOWER while it is closed");
    }

    // Lined up and near the line, not climbing: what is "on the final".
    static bool onTheFinal(const Rel& o) {
        return o.air && o.x < 0 && std::fabs(o.offDeg) < 30 && std::fabs(o.y) < 150 &&
               o.vsFpm < 300;
    }
    // Sent another way, as far as can be seen: told to go around, beside the line at pattern
    // height, or lined up with much further to fly (the flow's book) than the runway is away.
    bool turnedAway(const Craft& c) {
        const Past& p = past_[c.id];
        if (p.approached && p.aroundSaidS > -1e9) return true;
        const Rel o = rel(c.place, c.runway, c.pose);
        if (o.air && o.x < 0 && o.dNm() < 8 && std::fabs(o.offDeg) < 10 && std::fabs(o.y) > 300 &&
            std::fabs(o.y) < 800)
            return true;
        return o.linedUp(20) && c.bookNm > o.dNm() + 2;
    }
    // The flow sends an approach another way, as far as it shows: what its runway book has it
    // still to fly jumps up or goes, a go-around is counted, or it turns outbound.
    static bool sentAway(const Past& was, const Craft& c) {
        if (!was.seen || c.place < 0) return false;
        const bool approach = was.phase == FlowPhase::Approach;
        if ((approach || was.phase == FlowPhase::Landing) && c.goArounds > was.goArounds)
            return true;
        if (!approach) return false;
        if (c.phase == FlowPhase::Outbound) return true;
        return c.phase == FlowPhase::Approach && was.bookNm >= 0 &&
               (c.bookNm < 0 || c.bookNm > was.bookNm + 1);
    }
    // Whether that airport is the one the player hears: 1 yes, 0 no, -1 can't be told.
    int onFrequency(int place, const State& s) const {
        if (std::find(s.active.begin(), s.active.end(), place) == s.active.end()) return 0;
        const auto mine = playerAtField(place, s);
        if (mine.first || s.active.size() == 1) return 1;
        bool otherSure = false, otherMaybe = false;
        double otherNm = 1e9;
        for (const int i : s.active) {
            if (i == place) continue;
            const auto [sure, could] = playerAtField(i, s);
            otherSure = otherSure || sure;
            otherMaybe = otherMaybe || could;
            otherNm = std::min(otherNm, toAirportNm(*places_[static_cast<size_t>(i)].airport,
                                                    s.player.latDeg, s.player.lonDeg));
        }
        if (otherSure) return 0;
        if (mine.second != otherMaybe) return mine.second ? 1 : 0;
        if (mine.second) return -1;
        const double nm = toAirportNm(*places_[static_cast<size_t>(place)].airport, s.player.latDeg,
                                      s.player.lonDeg);
        return nm < otherNm - 2.2 ? 1 : nm > otherNm + 2.2 ? 0 : -1;
    }
    // With KEY: within 5 NM of the player, or for the runway the player is on, lands on or leaves.
    bool keyWorthy(const Craft& c, const State& s) const {
        const Rel o = rel(c.place, c.runway, poseOf(s.player));
        const bool uses = (!o.air && onRunway(c.place, c.runway, poseOf(s.player), 100)) ||
                          (o.linedUp(30) && o.dNm() <= 10) ||
                          (o.air && o.x >= 0 && std::fabs(o.offDeg) < 30 && std::fabs(o.y) < 600);
        return uses ||
               accept::distNm(s.player.latDeg, s.player.lonDeg, c.pose.latDeg, c.pose.lonDeg) <= 5;
    }
    void follow(Past& p, const Craft& c, bool sent, const State& s) {
        const double t = s.simTimeS;
        const Rel o = rel(c.place, c.runway, c.pose);
        if (o.final() && o.dNm() < 6) p.approached = true;
        // A downwind after that is another approach: what was said of the last may be said again.
        const bool downwind = o.air && std::fabs(wrap180(o.offDeg - 180)) < 45;
        if (p.approached && downwind) {
            p.approached = false;
            p.aroundSaidS = -1e9;
            ++p.events;
        }
        const bool straightIn = o.linedUp(20) && c.bookNm >= 0 && c.bookNm <= o.dNm() + 1;
        if (downwind || !o.air) p.cleared = p.decided = false;
        if (p.decided && t - p.decidedS > 10 && straightIn) p.decided = false;
        // The radio's 5 NM is the way still to fly: along the line on final, on base that and the
        // way across to it.
        const double toFlyM = std::fabs(o.x) + (o.final() ? 0 : std::fabs(o.y));
        if (c.phase == FlowPhase::Approach && o.baseOrFinal() && toFlyM <= 5 * kNm) p.closeS = t;
        if (!sent || p.decided) return;
        p.decided = true;
        p.decidedS = t;
        if (p.approached && p.aroundSaidS > -1e9) return;  // told already
        int heard = 1;
        if (!p.cleared) {
            if (t - p.closeS > 20 || (key && !keyWorthy(c, s))) return;
            heard = onFrequency(c.place, s);
            if (heard == 0) return;
        }
        char who[120];
        std::snprintf(who, sizeof who, "%s, %s, sent another way at t=%.1f", c.callSign.c_str(),
                      p.cleared ? "cleared" : "not cleared", t);
        promises_.push_back(
            {Promise::Owed, c.id, c.place, c.runway, heard, t, c.goArounds, p.cleared, who});
    }
    std::map<std::string, unsigned>& fate(const Promise& owed) {
        return owed.flag ? totals.cleared : totals.uncleared;
    }
    // Why the card lets nothing be said of it from t to t + 10 s; empty: it doesn't.
    std::string excuse(std::uint32_t id, double t) const {
        bool silent = true, anyQuiet = false, capped = true;
        for (int k = 0; k <= 100; ++k) {
            const double u = t + k * kTrafficTickS;
            const auto q = quiet_.lower_bound(u - 0.05);
            const bool quiet = q != quiet_.end() && *q < u + 0.05;
            bool busy = false;  // another one running, or its gap
            int inMinute = 0;
            for (const Said& e : exchanges_) {
                busy = busy || (e.startS <= u && u < e.endS + 4 - 0.05);
                if (e.startS <= u && u - e.startS <= 59.95) ++inMinute;
            }
            anyQuiet = anyQuiet || quiet;
            silent = silent && (quiet || busy);
            capped = capped && inMinute >= 5;
        }
        if (silent && anyQuiet) return "silence";
        for (const Said& e : exchanges_)
            if (e.id == id && e.startS <= t + 0.05 && t + 10 - e.startS < 20 - 0.05)
                return "spoken of within 20 s";
        return capped ? "5 a minute" : "";
    }

    // How far it still has to fly, at least and at most.
    std::pair<double, double> toGoNm(const Rel& o) const {
        const double y = std::fabs(o.y) / kNm, x = o.x / kNm;
        if (o.linedUp(30)) return {-x, -x};
        const int side = o.y > 0 ? 1 : -1;
        if (o.x < 0 && std::fabs(wrap180(o.offDeg + side * 90)) < 50) return {y - x, y - x};
        const auto round = [&](double finalNm) {
            return std::max(x + finalNm, 0.0) + y + std::max(finalNm, -x);
        };
        if (std::fabs(wrap180(o.offDeg - 180)) < 30) return {round(0.5), round(2)};
        const double lo = std::max(3.0, round(0.5));  // upwind, crosswind, entering
        return {lo, lo + 5};
    }

    // Others ahead of the subject to the runway or one that conflicts: surely, and at most.
    // "Ahead" is lands sooner: distance to go over ground speed, so a fast one further out counts.
    // One above a 6 degree path (650 ft a mile, and 100) is not surely landing from there.
    std::pair<int, int> ahead(const Craft& me, int r, const State& s) const {
        const accept::Field& f = fields_[static_cast<size_t>(me.place)];
        const auto mine = toGoNm(rel(me.place, r, me.pose));
        const auto toS = [](double nm, double gsKt) { return nm * 3600 / std::max(gsKt, 40.0); };
        const double mineKt = me.pose.gsKt, bothS = toS(1, mineKt);  // 1 NM of mine: both orders
        int sure = 0, most = 0;
        const auto count = [&](std::pair<double, double> other, double gsKt, bool approaching) {
            if (toS(other.first, gsKt) > toS(mine.second, mineKt) + bothS) return;
            ++most;
            if (approaching && toS(other.second, gsKt) < toS(mine.first, mineKt) - bothS) ++sure;
        };
        for (const Craft& c : s.craft) {
            if (c.id == 0 || c.id == me.id || c.place != me.place || c.runway < 0) continue;
            if (c.phase != FlowPhase::Approach || !f.conflict(r, c.runway)) continue;
            const Rel o = rel(c.place, c.runway, c.pose);
            const auto p = past_.find(c.id);
            const bool told =
                p != past_.end() && p->second.approached && p->second.aroundSaidS > -1e9;
            count(toGoNm(o), c.pose.gsKt, !told && (!o.final() || o.upFt <= 650 * o.dNm() + 100));
        }
        // The player, once for all the runways it could be landing on.
        std::pair<double, double> player{1e9, 1e9};
        bool sureOfIt = false;
        for (int j = 0; j < f.rw.count(); ++j) {
            if (!f.conflict(r, j)) continue;
            const Rel o = rel(me.place, j, poseOf(s.player));
            const bool final = o.final() && o.dNm() <= 10;
            const bool maybe = o.air && o.x < 0 && o.dNm() <= 10 && std::fabs(o.offDeg) <= 35 &&
                               std::fabs(o.y) < -0.3 * o.x + 200;
            const bool turning = o.baseOrFinal() && o.dNm() < 3 && std::fabs(o.y) < 2 * kNm;
            if (!final && !maybe && !turning) continue;
            const double d = std::hypot(o.x, o.y) / kNm;
            if (d < player.first) player = {d, final ? d : d + std::fabs(o.y) / kNm};
            sureOfIt = sureOfIt || final;
        }
        if (player.first < 1e9) count(player, s.player.gsKt, sureOfIt);
        return {sure, most};
    }

    template <class No>
    void claim(const Claim& c, const Craft& craft, int named, const State& s, const No& no) {
        const bool player = c.phrase == Phrase::PlayerFinal || c.phrase == Phrase::PlayerRunway;
        const int r = named < 0 && player ? craft.runway : named;
        const std::string what = kPhraseNames[static_cast<int>(c.phrase)];
        const auto need = [&](bool ok, const char* why) {
            if (!ok) no(what + ": " + why);
        };
        const bool needsRunway = c.phrase != Phrase::Number && c.phrase != Phrase::Wind &&
                                 c.phrase != Phrase::GoAround && c.phrase != Phrase::GoingAround;
        if (needsRunway && r < 0) return need(false, "names no runway");
        const int ap = craft.place;
        const accept::Field& f = fields_[static_cast<size_t>(ap)];
        const Airport& airport = *f.airport;
        const Rel o = r < 0 ? Rel{} : rel(ap, r, craft.pose);
        const bool ground = craft.pose.onGround;
        const PlayerView& me = s.player;
        const Past& past = past_[craft.id];
        const auto promise = [&](Promise::Kind kind, int runway, int side) {
            promises_.push_back(
                {kind, craft.id, ap, runway, side, s.simTimeS, craft.goArounds, false, said_});
        };
        const auto othersOnIt = [&]() {
            for (const Craft& other : s.craft)
                if (other.id != 0 && other.id != craft.id && other.pose.onGround &&
                    other.place == ap && onRunway(ap, r, other.pose, 0))
                    return true;
            return false;
        };
        switch (c.phrase) {
        case Phrase::Ils: {
            const auto& ils = airport.runways[static_cast<size_t>(r)].ils;
            need(o.final(), "not on final");
            need(craft.jet, "not a jet");
            need(ils && !ils->synthesized, "the runway has no ILS");
            need(o.dNm() <= 8.2, "more than 8 NM out");
            break;
        }
        case Phrase::MileFinal:
            need(o.final(), "not on final");
            need(std::fabs(c.number - o.dNm()) <= 0.6, "wrong miles");
            break;
        case Phrase::Final:
            need(o.final(), "not on final");
            need(o.dNm() < 2.1, "2 NM out or more, and no miles");
            break;
        case Phrase::Downwind: need(o.downwind(c.side), "not on that downwind"); break;
        case Phrase::Entering:
            need(o.entering(c.side), "not on the 45 to that downwind");
            promise(Promise::Downwind, r, c.side);
            break;
        case Phrase::Base: need(o.base(c.side), "not on that base"); break;
        case Phrase::Land:
        case Phrase::Option: {
            need(o.baseOrFinal(), "not on base or final");
            need(toGoNm(o).first <= 5.5, "more than 5 NM to go");
            need(!(me.onGround && onConflicting(ap, r, poseOf(me), 0)),
                 "the player is on the runway");
            for (const Craft& other : s.craft) {
                if (other.id == 0 || other.id == craft.id || other.place != ap) continue;
                const double from = past_[other.id].stoodFromS[static_cast<size_t>(r)];
                need(from < 0 || s.simTimeS - from < 10, "one has stood on the runway for 10 s");
            }
            need(!turnedAway(craft), "it has been turned away");
            for (const Craft& other : s.craft) {
                if (other.id == 0 || other.id == craft.id || other.place != ap ||
                    other.runway < 0 || other.phase != FlowPhase::Approach)
                    continue;
                const Rel q = rel(ap, r, other.pose);
                need(!(onTheFinal(q) && q.x > o.x && turnedAway(other)),
                     "one turned away is still on the final ahead");
            }
            if (c.phrase == Phrase::Land) promise(Promise::NoTouchAndGo, r, 0);
            promise(Promise::Outcome, r, 0);
            break;
        }
        case Phrase::Number: {
            const auto [sure, most] = r < 0 ? std::pair<int, int>{0, 99} : ahead(craft, r, s);
            need(c.number >= 2, "a number below 2");
            need(c.number - 1 >= sure && c.number - 1 <= most, "not that many are ahead");
            break;
        }
        case Phrase::Wind: {
            const double magDeg = wrap360(wind_.fromTrueDeg - magVarDeg_);
            if (c.fromMagDeg == 0 && c.kt == 0) {
                need(wind_.kt < 0.5f, "not calm");
                break;
            }
            need(c.fromMagDeg % 10 == 0 && c.fromMagDeg >= 10 && c.fromMagDeg <= 360,
                 "not to 10 degrees");
            need(std::fabs(wrap180(c.fromMagDeg - magDeg)) <= 5.001, "wrong direction");
            need(std::fabs(c.kt - wind_.kt) <= 0.501, "wrong speed");
            break;
        }
        case Phrase::LineUp:
            need(ground && onRunway(ap, r, craft.pose, 0), "not on the runway");
            need(craft.pose.gsKt < 1, "not standing");
            break;
        case Phrase::Takeoff:
        case Phrase::Taking: {
            need(ground && craft.pose.gsKt < 40, "not on the ground and slow");
            need(onRunway(ap, r, craft.pose, 150), "not on or at the runway");
            need(!(me.onGround && onConflicting(ap, r, poseOf(me), 0)),
                 "the player is on the runway");
            need(!othersOnIt(), "somebody else is on the runway");
            for (const Craft& other : s.craft) {
                if (other.id == 0 || other.id == craft.id || other.place != ap) continue;
                const Rel q = rel(ap, r, other.pose);
                need(!(q.final() && q.dNm() < 1.5), "traffic on short final");
            }
            const Rel q = rel(ap, r, poseOf(me));
            need(!(q.final() && q.dNm() < 1.5), "the player is on short final");
            promise(Promise::Airborne, r, 0);
            break;
        }
        case Phrase::GoAround:
        case Phrase::GoingAround:
            need(!ground, "on the ground");
            need(toAirportNm(airport, craft.pose.latDeg, craft.pose.lonDeg) <= 6, "far away");
            promise(Promise::Around, r, 0);
            {
                const Rel q = rel(ap, craft.runway, craft.pose);
                promises_.back().offDeg = q.offDeg;
                promises_.back().alongM = q.x;
            }
            break;
        case Phrase::Exit:
            need(ground && onRunway(ap, r, craft.pose, 0), "not on the runway");
            need(craft.pose.gsKt < 75, "too fast");
            promise(Promise::StaysDown, r, 0);
            break;
        case Phrase::ClearOf:
            need(ground && !onRunway(ap, r, craft.pose, 5), "not off the runway");
            need(s.simTimeS - past.lastOnS[static_cast<size_t>(r)] < 90, "wasn't on it lately");
            break;
        case Phrase::PlayerFinal: {
            need(c.who == playerType_, "not the player's type");
            bool is = false;
            for (int j = 0; j < f.rw.count(); ++j) {
                const double apartDeg =
                    std::fabs(wrap180(radToDeg(f.rw[j].courseTrueRad - f.rw[r].courseTrueRad)));
                if (!f.conflict(r, j) && apartDeg > 15) continue;
                const Rel q = rel(ap, j, poseOf(me));
                is = is || (q.final() && q.dNm() <= 8.3);
            }
            need(is, "the player is not on final");
            break;
        }
        case Phrase::PlayerRunway:
            need(c.who == playerType_, "not the player's type");
            need(me.onGround && onConflicting(ap, r, poseOf(me), 15),
                 "the player is not on the runway");
            break;
        case Phrase::Count: break;
        }
    }

    // The same words (without miles, wind and number) about an aircraft only once, until it has
    // touched down, taken off or gone around; a straight-in says FINAL far out and close in.
    template <class No>
    void twice(const Words& w, const Craft& craft, int r, const State& s, const No& no) {
        std::vector<std::string> keys;
        bool final = false;
        for (const Claim& c : w.claims) {
            if (c.phrase == Phrase::Number || c.phrase == Phrase::Wind ||
                c.phrase == Phrase::PlayerFinal || c.phrase == Phrase::PlayerRunway)
                continue;
            const bool isFinal = c.phrase == Phrase::Ils || c.phrase == Phrase::MileFinal ||
                                 c.phrase == Phrase::Final;
            final = final || isFinal;
            addOnce(keys, std::to_string(isFinal ? 0 : static_cast<int>(c.phrase)) + " " +
                              std::to_string(c.side));
        }
        std::string key = std::to_string(craft.id) + (w.traffic ? " ctaf " : " twr ") +
                          (w.runways.empty() ? "" : w.runways[0]);
        for (const std::string& k : keys) key += " " + k;
        const double dNm = r < 0 ? 0 : rel(craft.place, r, craft.pose).dNm();
        Told& t = told_[key];
        const unsigned events = past_[craft.id].events;
        if (t.times > 0 && t.events == events) {
            if (!(final && t.times == 1 && t.dNm > 3.4 && dNm < 3.1)) no("said twice");
        } else {
            t.times = 0;
        }
        ++t.times;
        t.events = events;
        t.dNm = dNm;
        const auto last = lastAboutS_.find(craft.id);
        if (last != lastAboutS_.end() && s.simTimeS - last->second < 20 - 0.05)
            no("the same aircraft within 20 s");
        lastAboutS_[craft.id] = s.simTimeS;
    }

    // Whether there is nothing more to watch; objects when the words did not come true.
    bool settled(Promise& p, const State& s) {
        const Craft* c = nullptr;
        for (const Craft& craft : s.craft)
            if (craft.id == p.id) c = &craft;
        const double age = s.simTimeS - p.sinceS;
        const auto broken = [&](const char* why) {
            object(s.simTimeS, p.rows, why, s, p.id);
            return true;
        };
        if (c == nullptr) {
            const bool down = past_[p.id].pose.onGround;
            if (p.kind == Promise::Pool) {
                ++totals.gone[flowPhaseName(past_[p.id].phase)];
                if (down) ++totals.fromGround;
                return down || broken("gone from the air within 60 s");
            }
            if (p.kind == Promise::Airborne) return broken("gone before it took off");
            if (p.kind == Promise::Outcome) ++totals.cleared[down ? "landed" : "gone from the air"];
            if (p.kind == Promise::Owed) ++fate(p)["gone"];
            return true;
        }
        const bool wentAround = c->goArounds != p.goArounds || c->phase == FlowPhase::Outbound;
        const bool ground = c->pose.onGround;
        switch (p.kind) {
        case Promise::Pool: return age >= 60;
        case Promise::Downwind:
            if (wentAround || rel(p.place, p.runway, c->pose).downwind(p.side)) return true;
            return age > 150 && broken("not on the downwind within 150 s");
        case Promise::NoTouchAndGo:
            if (!p.flag && wentAround) return true;
            if (!p.flag) {
                p.flag = ground;
                return age > 600;
            }
            if (!ground) return broken("took off again after being cleared to land");
            return !onRunway(p.place, p.runway, c->pose, 0);
        case Promise::Airborne:
            if (!ground) return true;
            if (s.player.onGround && onConflicting(p.place, p.runway, poseOf(s.player), 0))
                return true;
            return age > 150 && broken("not in the air within 150 s");
        case Promise::Around: {
            // It may first fly straight on. Of 179 go-arounds in 45 seeds, 171 had left the final
            // within 15 s of the words and the longest took 50 s: it has 60 s, or until the
            // threshold if that comes first. And it does not touch down before it has been on a
            // downwind, which is another approach.
            const Rel o = rel(p.place, c->runway < 0 ? p.runway : c->runway, c->pose);
            p.flag = p.flag || o.vsFpm > 100 || std::fabs(wrap180(o.offDeg - p.offDeg)) > 10;
            if (ground) return broken("landed from the approach it was sent around from");
            if (!p.flag && age > 60) return broken("neither climbs nor turns within 60 s");
            if (!p.flag && p.alongM < 0 && o.x >= 0)
                return broken("over the threshold without climbing or turning");
            return (p.flag && std::fabs(wrap180(o.offDeg - 180)) < 45) || age > 600;
        }
        case Promise::Outcome: {
            // Once the flow sends it another way, the word it is owed is counted as Owed.
            if (past_[p.id].decidedS >= p.sinceS) return true;
            if (past_[p.id].aroundSaidS > p.sinceS) return ++totals.cleared["GO AROUND"], true;
            if (ground) return ++totals.cleared["landed"], true;
            if (p.leftS >= 0) {
                // The word is owed from the moment the flow shows what it does with it (Owed).
                // One that never shows it and hears nothing is an objection too.
                if (s.simTimeS - p.leftS <= 60) return false;
                ++totals.cleared["no word"];
                return broken("cleared, left the final, no change in the book, no GO AROUND");
            }
            const Rel o = rel(p.place, p.runway, c->pose);
            p.flag = p.flag || onTheFinal(o);
            if (p.flag) p.lowFt = std::min(p.lowFt, o.upFt);
            if (p.flag && (std::fabs(o.y) > 300 || o.upFt > p.lowFt + 500))
                p.leftS = s.simTimeS;
            else if (age > 600)
                return ++totals.cleared["still in the air after 600 s"], true;
            return false;
        }
        case Promise::Owed: {
            if (past_[p.id].aroundSaidS >= p.sinceS - 0.05) return ++fate(p)["GO AROUND"], true;
            if (ground) return ++fate(p)["landed"], true;
            if (age <= 10.05) return false;
            const std::string why = excuse(p.id, p.sinceS);
            if (!why.empty()) return ++fate(p)["no word, " + why], true;
            // Two fields and no telling which the player hears: counted, not an objection.
            if (p.side < 0) return ++fate(p)["no word, frequency unknown"], true;
            ++fate(p)["no word"];
            return broken("no GO AROUND within 10 s, and nothing excuses it");
        }
        case Promise::StaysDown:
            if (!ground) return broken("in the air within 90 s of being told to exit");
            return age > 90;
        }
        return true;
    }

    void lookAtPlayer(const State& s) {
        const PlayerView& p = s.player;
        if (!p.onGround) {
            landing_ = false;
            if (p.altAglFt >= 200 || p.vsFpm > -50) return;
            for (size_t i = 0; i < places_.size(); ++i)
                for (int r = 0; r < fields_[i].rw.count(); ++r) {
                    const Rel o = rel(static_cast<int>(i), r, poseOf(p));
                    const RunwayEnd& e = fields_[i].rw[r];
                    landing_ = landing_ || (o.final() && o.dNm() < 1) ||
                               (std::fabs(o.offDeg) < 20 && onPavement(e, {o.x, o.y}, 30));
                }
            wasLow_ = landing_;
        } else {
            // Down from such an approach: until it is slow.
            landing_ = wasLow_ && p.gsKt > 30;
            wasLow_ = landing_;
        }
    }

    std::vector<Place> places_;
    std::vector<accept::Field> fields_;
    std::vector<std::string> names_;
    std::string playerType_, said_;
    TrafficWind wind_;
    float magVarDeg_;
    int startMin_;
    std::map<std::uint32_t, Past> past_;
    std::map<std::string, Told> told_;
    std::map<std::uint32_t, double> lastAboutS_;
    std::vector<Promise> promises_;
    std::deque<double> begins_;
    double lastEndS_ = -1e9;
    std::set<double> quiet_;  // when nothing may begin
    std::vector<Said> exchanges_;
    std::uint32_t subject_ = 0;
    bool landing_ = false, wasLow_ = false;
};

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

// ---- the fields ---------------------------------------------------------------------------------

struct Site {
    std::string name;
    VectorNavDb db;
    std::vector<Place> places;  // of all db's airports
    std::vector<const Airport*> flown;
    double minutes = 0;
};

Airport& addAirport(VectorNavDb& db, const char* ident, const LatLon& where, AirportType type,
                    const char* name) {
    db.add(ident, where, type);
    Airport& a = db.airports.back();
    a.name = name;
    a.elevFt = kElevFt;
    return a;
}

void addStrip(VectorNavDb& db, const LatLon& where) {
    Airport& a = addAirport(db, "STRP", where, AirportType::Small, "North Bend Municipal");
    addRunwayAt(a, 0, 0, 130, 4500, "13", "31");
    a.ops.rightTraffic = {"31"};
}

void addPartTime(VectorNavDb& db, const LatLon& where) {
    Airport& a = addAirport(db, "PART", where, AirportType::Medium, "Portland-Hillsboro Airport");
    addRunwayAt(a, 0, 0, 130, 6600, "13R", "31L");
    addRunwayAt(a, 305 * std::cos(degToRad(40)), 305 * std::sin(degToRad(40)), 130, 4000, "13L",
                "31R");
    a.ops.towerCall = "PORTLAND-HILLSBORO";
}

// Tower hours "HHMM-HHMM" from minutes after local midnight; the sim begins at local noon.
void setHours(Place& p, Airport& a, int openMin, int closeMin) {
    char text[32];
    std::snprintf(text, sizeof text, "%02d%02d-%02d%02d", openMin / 60, openMin % 60, closeMin / 60,
                  closeMin % 60);
    a.ops.towerHours = openMin == closeMin ? "24" : text;
    p.openMin = openMin;
    p.closeMin = closeMin;
}
constexpr int kNoon = 12 * 60;

enum class SiteKind { Strip, Large, PartTime, Two, Taxi };
constexpr SiteKind kSites[] = {SiteKind::Strip, SiteKind::Large, SiteKind::PartTime, SiteKind::Two,
                               SiteKind::Taxi};

std::unique_ptr<Site> makeSite(SiteKind kind, std::uint32_t seed) {
    auto site = std::make_unique<Site>();
    VectorNavDb& db = site->db;
    const bool odd = seed % 2 != 0;
    int flown = 1;
    switch (kind) {
    case SiteKind::Strip:
        site->name = "strip";
        site->minutes = 14;
        addStrip(db, at(0, 0));
        break;
    case SiteKind::Large: {
        site->name = "large";
        site->minutes = 18;
        Airport& a = addAirport(db, "LRGE", at(0, 0), AirportType::Large, "Portland Intl");
        const double eM = ftToM(1550) * std::sin(degToRad(10)),
                     nM = ftToM(1550) * std::cos(degToRad(10));
        addRunwayAt(a, eM, nM, 100, 9000, "10L", "28R");  // landing on 280, 28R is north
        addRunwayAt(a, -eM, -nM, 100, 9000, "10R", "28L");
        addRunwayAt(a, 500, 0, 30, 6000, "03", "21");
        for (Runway& r : a.runways) {
            if (r.ident != "28R" && r.ident != "28L" && r.ident != "10L") continue;
            r.ils.emplace();
            r.ils->freqMhz = 110.3f;
            r.ils->locLatDeg = r.endLatDeg;
            r.ils->locLonDeg = r.endLonDeg;
            r.ils->locCourseTrueDeg = r.headingTrueDeg;
            r.ils->gsLatDeg = r.thrLatDeg;
            r.ils->gsLonDeg = r.thrLonDeg;
            r.ils->gsElevFt = r.thrElevFt;
        }
        a.ops.towerCall = "PORTLAND";
        a.ops.towerHours = "24";
        a.ops.rightTraffic = {"28R", "10R"};
        break;
    }
    case SiteKind::PartTime:
        site->name = "part time tower";
        site->minutes = 16;
        addPartTime(db, at(0, 0));
        break;
    case SiteKind::Two:
        site->name = "two fields";
        site->minutes = 12;
        addStrip(db, at(0, 0));
        addPartTime(db, at(8, 4));
        flown = 2;
        break;
    case SiteKind::Taxi: {
        site->name = "taxiways";
        site->minutes = 12;
        db.airports.push_back(test::kothLikeField());
        Airport& a = db.airports.back();
        a.name = "Florence Municipal";
        if (odd) a.ops.towerCall = "FLORENCE";
        if (odd) a.ops.towerHours = "24";
        break;
    }
    }
    // Somewhere for enroute traffic to come from.
    const float elevFt = db.airports.front().elevFt;
    for (const double eastNm : {55.0, -48.0}) {
        Airport& a = addAirport(db, eastNm > 0 ? "FAR1" : "FAR2", at(eastNm, 30),
                                AirportType::Medium, "Faraway");
        a.elevFt = elevFt;
        test::addRunway(a, 40, 7000, true);
    }
    for (Airport& a : db.airports) {
        Place p;
        p.airport = &a;
        p.tower = !a.ops.towerCall.empty();
        p.name = a.ident == "STRP"   ? "NORTH BEND"
                 : a.ident == "LRGE" ? "PORTLAND"
                 : a.ident == "PART" ? "HILLSBORO"
                 : a.ident == "XKOT" ? "FLORENCE"
                                     : "FARAWAY";
        if (a.ident == "PART") {
            // Alone it opens and closes during the run, twice over the seeds; with the strip it is
            // open or shut all along.
            if (kind == SiteKind::PartTime && odd)
                setHours(p, a, kNoon + 11, kNoon + 5);
            else if (kind == SiteKind::PartTime)
                setHours(p, a, kNoon + 5, kNoon + 11);
            else
                setHours(p, a, odd ? 0 : 18 * 60, odd ? 0 : 19 * 60);
        }
        site->places.push_back(p);
    }
    for (int i = 0; i < flown; ++i) site->flown.push_back(&db.airports[static_cast<size_t>(i)]);
    return site;
}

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

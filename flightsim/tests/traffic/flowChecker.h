#pragma once
// A5b acceptance: a checker of airport traffic that works every rule out on its own, a scripted
// player, and the harness that runs them against TrafficSystem and AirportFlow. The checker sees
// only a Snapshot (the pool, the flow's read-only view, the player), so that made-up situations can
// prove it (flowAcceptanceTest.cpp). Nothing here calls AirportFlow::check or the runway book.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <map>
#include <memory>
#include <string>
#include <tuple>
#include <type_traits>
#include <vector>

#include "core/Geo.h"
#include "core/TerrainQuery.h"
#include "core/Units.h"
#include "traffic/AirportFlow.h"
#include "traffic/GroundFlow.h"
#include "traffic/trafficFixture.h"

namespace fsim::traffic::accept {

// ---- the rules ----------------------------------------------------------------------------------

enum class Rule {
    TooClose,        // to the player, by the traffic's own doing
    TwoOnRunway,     // or on two that conflict
    Separation,      // airborne traffic against traffic
    Underground,     //
    Touchdown,       // off the centerline or the touchdown zone
    Stuck,           //
    Leftovers,       // more than 4 stopped at a field, or more than 2 for over 3 minutes
    TaxiBack,        // near a standing player, on a pavement, or not to the hold short point
    SeenPopping,     // appeared or vanished while it would be seen
    Jump,            //
    RunwayTaken,     // nobody lines up or lands with the player on the runway (TRAFFIC.md 7)
    AtThreshold,     // somebody on the runway when a stable player crosses the threshold
    GoAroundReason,  // none, or not true
    SilentGoAround,  // climbed away from a landing without counting it
    BrokeOffReason,  // an approach broken off with no true reason (once the totals say why)
    Count
};
constexpr int kRules = static_cast<int>(Rule::Count);
inline const char* ruleName(Rule r) {
    static constexpr const char* kNames[kRules] = {
        "too close to the player",         "two on one runway",
        "traffic too close to traffic",    "underground",
        "touchdown off the mark",          "stuck",
        "leftovers stopped at a field",    "taxiing back wrongly",
        "appeared or vanished in view",    "jump",
        "took the player's runway",        "runway not clear at the threshold",
        "go-around without a true reason", "go-around not counted",
        "broken off without a true reason"};
    return kNames[static_cast<int>(r)];
}

constexpr double kTooCloseNm = 0.25, kTooCloseFt = 300;
constexpr double kSepNm = 0.5, kSepFt = 500;
constexpr double kOwnDoingS = 20;
constexpr double kAheadM = 6000 * 0.3048;
constexpr double kStableS = 60;
constexpr double kAimM = 300;  // of the player's 3 degree path, past the threshold
// The player coming onto a runway an aircraft is committed to (below kLateFt on approach, or on it):
// their closeness for kLateS after is counted apart.
constexpr double kLateFt = 300, kLateS = 60;
// Stopped at a field: never more than kStoppedMost, nor kLongMost for over kLongStoppedS.
constexpr int kStoppedMost = 4, kLongMost = 2;
constexpr double kLongStoppedS = 180;
// PlayerNear: the player, airborne or on a runway, was this close, or on straight lines would have
// been that close within kNearAheadS, at some time in the last kNearBackS.
constexpr double kNearNm = 1, kNearFt = 1000, kConvergeNm = 0.5, kConvergeFt = 700;
constexpr double kNearAheadS = 60, kNearBackS = 180;  // back: the time to come down again
constexpr double kPairS = 2;         // a break-off's count and the aircraft turning away
constexpr double kTaxiClearM = 100;  // from a player who has stood for kStandsS
constexpr double kStandsS = 5;
constexpr double kHoldOffM = 90;     // from the runway's edge (TRAFFIC.md 7: holding short)
constexpr double kHoldAlongM = 200;  // from the start of the pavement

using ByReason = std::array<unsigned, kBookReasons>;

// ---- what the checker sees ----------------------------------------------------------------------

struct Craft {
    std::uint32_t id = 0;  // 0: an empty slot
    bool flow = false;     // one of the airport flow's
    FlowPhase phase = FlowPhase::Approach;
    int airport = -1;     // index into the checker's airports
    int runway = -1;      // in that airport's runways
    int crosses = -1;     // taxiing: the runway it holds short of on its way
    bool queued = false;  // taxiing: stands behind one that holds, or waits for the player
    int goArounds = 0;
    float wingspanM = 11;
    float finalGsKt = 0;  // on short final: Vref less the headwind, 0: not known
    TrafficPose pose;
};

struct Snapshot {
    double simTimeS = 0;
    PlayerView player;
    std::array<Craft, kMaxTraffic> craft{};
    std::array<unsigned, kBookReasons> goArounds{};  // FlowTotals::goArounds
    ByReason brokenOff{};                            // FlowTotals::brokenOff
};

struct Finding {
    unsigned episodes = 0;
    double worst = -1e300;          // the larger, the worse
    std::string first, worstText;   // what, when and who
    double firstS = 0, worstS = 0;  // sim time
};

struct Stats {
    unsigned touchdowns = 0, liftoffs = 0, stableCrossings = 0, goAroundsSeen = 0;
    unsigned brokenOffSeen = 0;  // break-offs whose reason was looked at
    // Too close as written, but counted apart and not failed:
    Finding besideRunway;     // the player stands beside the runway
    Finding enteredLate;      // the player came onto a runway the aircraft was committed to
    unsigned passedInto = 0;  // too close, and the player's own move (not the traffic's doing)
    int mostFlow = 0, mostPool = 0;
    double worstAirNm = 99;        // least distance between two airborne within 500 ft
    double closestPlayerNm = 99;   // least distance to the player within 300 ft, airborne/runway
    double longestHoldShortS = 0;  // with the runway free for it
};

// ---- runway geometry ----------------------------------------------------------------------------

inline bool onPavement(const RunwayEnd& e, const RunwayPos& p, double marginM = 0) {
    return p.alongM >= e.startM - marginM && p.alongM <= e.endM + marginM &&
           std::fabs(p.rightM) <= e.halfWidthM + marginM;
}

// Which runways can't be used at the same time, worked out here (design section 2): the same
// pavement; crossing ones that come within 300 m; parallels under 2,500 ft apart.
struct Field {
    const Airport* airport = nullptr;
    FieldRunways rw;
    std::array<std::uint16_t, kMaxRunwayEnds> conflicts{};

    void build(const Airport& a) {
        airport = &a;
        rw.build(a);
        const int n = rw.count();
        for (int i = 0; i < n; ++i) {
            const RunwayEnd& e = rw[i];
            for (int j = 0; j < n; ++j) {
                const Runway& r = a.runways[static_cast<size_t>(j)];
                const RunwayPos s = rw.position(i, r.startLatDeg, r.startLonDeg);
                const RunwayPos t = rw.position(i, r.endLatDeg, r.endLonDeg);
                const double dDeg =
                    std::fabs(wrap180(radToDeg(rw[j].courseTrueRad - e.courseTrueRad)));
                bool c;
                if (dDeg < 15 || dDeg > 165) {
                    c = std::fabs(0.5 * (s.rightM + t.rightM)) < ftToM(2500);
                } else {
                    c = false;
                    for (int k = 0; k <= 64 && !c; ++k) {
                        const double u = k / 64.0;
                        const double x = s.alongM + (t.alongM - s.alongM) * u;
                        const double y = s.rightM + (t.rightM - s.rightM) * u;
                        const double beyond = std::max({e.startM - x, x - e.endM, 0.0});
                        c = std::hypot(beyond, y) < 300;
                    }
                }
                if (c || i == j) {
                    conflicts[static_cast<size_t>(i)] |= static_cast<std::uint16_t>(1u << j);
                    conflicts[static_cast<size_t>(j)] |= static_cast<std::uint16_t>(1u << i);
                }
            }
        }
    }
    bool conflict(int a, int b) const { return (conflicts[static_cast<size_t>(a)] >> b & 1u) != 0; }
};

inline double distNm(double lat1, double lon1, double lat2, double lon2) {
    return mToNm(greatCircleDistM(lat1, lon1, lat2, lon2));
}

// ---- the checker --------------------------------------------------------------------------------

class FlowChecker {
public:
    FlowChecker(const std::vector<const Airport*>& airports, const TerrainQuery& terrain)
        : terrain_(terrain) {
        fields_.resize(airports.size());
        flags_.resize(airports.size());
        for (size_t i = 0; i < airports.size(); ++i) fields_[i].build(*airports[i]);
    }

    const Finding& finding(Rule r) const { return findings_[static_cast<size_t>(r)]; }
    const Stats& stats() const { return stats_; }
    unsigned broken() const {
        unsigned n = 0;
        for (const Finding& f : findings_) n += f.episodes;
        return n;
    }

    // After a jump: whatever is there may be there.
    void reset(const Snapshot& s) {
        history_.clear();
        flags_.assign(fields_.size(), {});
        mem_ = {};
        goArounds_ = s.goArounds;
        brokenOff_ = s.brokenOff;
        stillSinceS_ = -1;
        counts_.clear();
        lefts_.clear();
        goAroundCountS_ = -1e9;
        ++tick_;
        now_ = s.simTimeS;
        look(s.player, s.simTimeS);
        for (int i = 0; i < kMaxTraffic; ++i) remember(i, s.craft[static_cast<size_t>(i)], s);
        last_ = s;
    }

    void step(const Snapshot& s) {
        ++tick_;
        now_ = s.simTimeS;
        const double dtS = std::max(0.0, s.simTimeS - last_.simTimeS);
        look(s.player, s.simTimeS);
        standing(s.player);
        popping(s);
        int flowCount = 0, poolCount = 0;
        std::array<int, 64> stopped{}, longStopped{};
        for (int i = 0; i < kMaxTraffic; ++i) {
            const Craft& c = s.craft[static_cast<size_t>(i)];
            if (c.id == 0) {
                mem_[static_cast<size_t>(i)] = {};
                continue;
            }
            ++poolCount;
            flowCount += c.flow ? 1 : 0;
            Mem& m = mem_[static_cast<size_t>(i)];
            const bool same = m.id == c.id;
            if (same) {
                moved(m, c, dtS);
            } else {
                remember(i, c, s);
                m.wasMask = 0;  // it was nowhere before
            }
            occupy(m, c);
            nearPlayer(m, c);
            underground(c);
            enteredLate(m, c);
            tooClose(m, c);
            runwayTaken(m, c);
            if (same) {
                stuck(m, c, s, dtS);
                silentGoAround(m, c, s);
                taxiBack(m, c, s);
            }
            leftovers(m, c, stopped, longStopped);
        }
        stats_.mostFlow = std::max(stats_.mostFlow, flowCount);
        stats_.mostPool = std::max(stats_.mostPool, poolCount);
        pairs(s);
        thresholds(s);
        goArounds(s);
        brokenOffs(s);
        for (int i = 0; i < kMaxTraffic; ++i) {
            const Craft& c = s.craft[static_cast<size_t>(i)];
            Mem& m = mem_[static_cast<size_t>(i)];
            if (c.id == 0) continue;
            m.pose = c.pose;
            m.phase = c.phase;
            m.goArounds = c.goArounds;
            m.wasMask = m.mask;
            m.wasAirport = m.occAirport;
            m.airport = c.airport;
            m.runway = c.runway;
            m.flow = c.flow;
        }
        goArounds_ = s.goArounds;
        brokenOff_ = s.brokenOff;
        last_ = s;
    }

private:
    // What is remembered of the aircraft in a slot.
    struct Mem {
        std::uint32_t id = 0;
        TrafficPose pose;
        FlowPhase phase = FlowPhase::Approach;
        int airport = -1, runway = -1, goArounds = 0;
        bool flow = false, everFlow = false;
        // runways it is on now and was on
        int occAirport = -1, wasAirport = -1;
        std::uint16_t mask = 0, wasMask = 0;
        bool lifting = false;  // airborne off a runway it is still over
        int liftAirport = -1, liftRunway = -1;
        // stuck
        double anchorLat = 0, anchorLon = 0, anchorS = 0, holdFreeS = 0, unseenS = 0;
        // go-around watch
        double lateUntilS = -1e9;   // close to a player who came onto its runway: apart till then
        double stoppedSinceS = -1;  // in phase Stopped since
        double nearS = -1e9;        // the player was last near or converging (PlayerNear)
        double playerM = -1;        // distance to the player a tick ago
        bool armed = false;
        double lowFt = 0, seenS = -1;
        int armedGoArounds = 0;
        unsigned armedBrokenOff = 0, armedTotal = 0;
    };
    // What the player has lately been doing at a runway.
    struct Flag {
        double onSinceS = -1, onS = -1e9, besideS = -1e9, arrivingS = -1e9, etaS = 0;
        double departingS = -1e9, touchS = -1e9;
        bool conflictingOn = false;  // the player is on a pavement that conflicts with this one
        bool cameOn = false;         // and came onto it this tick
        double stableSinceS = -1, alongM = 1e9;
        float minGsKt = 0, maxGsKt = 0;
    };
    using Flags = std::array<Flag, kMaxRunwayEnds>;

    // ---- reporting ------------------------------------------------------------------------------

    const char* ident(int airport) const {
        return airport < 0 ? "?" : fields_[static_cast<size_t>(airport)].airport->ident.c_str();
    }
    std::string runwayName(int airport, int runway) const {
        if (airport < 0 || runway < 0) return "-";
        return std::string(ident(airport)) + " " +
               fields_[static_cast<size_t>(airport)]
                   .airport->runways[static_cast<size_t>(runway)]
                   .ident;
    }
    std::string describe(const Craft& c) const {
        char text[200];
        std::snprintf(text, sizeof text, "id %u (%s %s, %s, %.0f ft %.0f kt)", c.id,
                      c.flow ? flowPhaseName(c.phase) : "not the flow's",
                      runwayName(c.airport, c.runway).c_str(), c.pose.onGround ? "ground" : "air",
                      c.pose.altMslFt, static_cast<double>(c.pose.gsKt));
        return text;
    }

    // One episode per (rule, a, b) while it lasts.
    template <class... Args>
    void add(Rule rule, long long a, long long b, double severity, const char* format,
             Args... args) {
        addTo(findings_[static_cast<size_t>(rule)], static_cast<int>(rule), a, b, severity, format,
              args...);
    }
    template <class... Args>
    void addTo(Finding& f, int kind, long long a, long long b, double severity, const char* format,
               Args... args) {
        const auto key = std::make_tuple(kind, a, b);
        const auto it = open_.find(key);
        const bool fresh = it == open_.end() || tick_ - it->second > 1;
        open_[key] = tick_;
        if (fresh) ++f.episodes;
        if (!fresh && severity <= f.worst) return;
        char text[640];
        std::snprintf(text, sizeof text, format, args...);
        if (f.first.empty()) {
            f.first = text;
            f.firstS = now_;
        }
        if (severity > f.worst) {
            f.worst = severity;
            f.worstText = text;
            f.worstS = now_;
        }
    }

    // ---- the player -----------------------------------------------------------------------------

    void look(const PlayerView& p, double t) {
        history_.push_back({t, p});
        while (history_.size() > 1 && history_[1].t <= t - kOwnDoingS + 1e-6) history_.pop_front();
        float gsBefore = p.gsKt;
        for (auto it = history_.rbegin(); it != history_.rend(); ++it) {
            gsBefore = it->view.gsKt;
            if (it->t <= t - 1) break;
        }
        for (size_t a = 0; a < fields_.size(); ++a) {
            const Field& f = fields_[a];
            if (distNm(p.latDeg, p.lonDeg, f.airport->latDeg, f.airport->lonDeg) > 25) {
                for (Flag& g : flags_[a]) {
                    g.onSinceS = g.stableSinceS = -1;
                    g.conflictingOn = g.cameOn = false;
                }
                continue;
            }
            for (int r = 0; r < f.rw.count(); ++r)
                lookAt(f, r, flags_[a][size_t(r)], p, t, gsBefore);
            for (int r = 0; r < f.rw.count(); ++r) {
                bool on = false;
                for (int other = 0; other < f.rw.count(); ++other)
                    on = on || (f.conflict(r, other) && flags_[a][size_t(other)].onS == t);
                Flag& g = flags_[a][size_t(r)];
                g.cameOn = on && !g.conflictingOn;
                g.conflictingOn = on;
            }
        }
    }

    void lookAt(const Field& f, int r, Flag& g, const PlayerView& p, double t, float gsBefore) {
        const RunwayEnd& e = f.rw[r];
        const RunwayPos pos = f.rw.position(r, p.latDeg, p.lonDeg);
        const double offCourseDeg = std::fabs(wrap180(radToDeg(p.trackTrueRad - e.courseTrueRad)));
        const double headOffDeg = std::fabs(wrap180(radToDeg(p.headingTrueRad - e.courseTrueRad)));
        const double upFt = p.altMslFt - e.thrElevFt;
        const bool on = p.onGround && onPavement(e, pos, 10);
        const bool low = !p.onGround && onPavement(e, pos, 10) && upFt < 200;
        g.onSinceS = on ? (g.onSinceS < 0 ? t : g.onSinceS) : -1;
        if (on) g.onS = t;
        if (on || low) g.touchS = t;
        if (p.onGround && !on && onPavement(e, pos, 150)) g.besideS = t;

        const double outM = -pos.alongM;
        const bool cone = !p.onGround && outM > 0 && outM < nmToM(10.5) &&
                          std::fabs(pos.rightM) < outM * std::tan(degToRad(16)) + 30 &&
                          offCourseDeg < 33 && upFt < 3700 && p.vsFpm <= 300;
        const bool overLow = !p.onGround && onPavement(e, pos, 30) && upFt < 250 &&
                             p.vsFpm <= 300 && offCourseDeg < 33;
        if (cone || overLow) {
            g.arrivingS = t;
            g.etaS = t + std::max(0.0, outM) / ktToMps(std::max(30.0f, p.gsKt));
        }
        if (on && headOffDeg < 90 && p.gsKt > 35 && p.gsKt > gsBefore) g.departingS = t;
        if (!p.onGround && !cone && t - g.touchS < 60) g.departingS = t;

        // A stable approach, and its crossing of the threshold.
        const double pathFt = mToFt(std::max(0.0, kAimM - pos.alongM) * std::tan(degToRad(3)));
        const bool stable = !p.onGround && outM > 0 && outM < nmToM(14) &&
                            std::fabs(pos.rightM) <= std::max(20.0, outM * std::tan(degToRad(3))) &&
                            std::fabs(upFt - pathFt) <= 200 && offCourseDeg < 10;
        const bool crossing = g.alongM < 0 && pos.alongM >= 0 && !p.onGround &&
                              std::fabs(pos.rightM) < 100 && offCourseDeg < 10;
        if (crossing && g.stableSinceS >= 0 && t - g.stableSinceS >= kStableS &&
            std::fabs(p.gsKt - g.minGsKt) <= 10 && std::fabs(p.gsKt - g.maxGsKt) <= 10)
            crossed_.push_back(r + static_cast<int>(&f - fields_.data()) * kMaxRunwayEnds);
        if (!stable) {
            g.stableSinceS = -1;
        } else if (g.stableSinceS < 0 ||
                   std::max(g.maxGsKt, p.gsKt) - std::min(g.minGsKt, p.gsKt) > 10) {
            g.stableSinceS = t;
            g.minGsKt = g.maxGsKt = p.gsKt;
        } else {
            g.minGsKt = std::min(g.minGsKt, p.gsKt);
            g.maxGsKt = std::max(g.maxGsKt, p.gsKt);
        }
        g.alongM = pos.alongM;
    }

    // ---- aircraft -------------------------------------------------------------------------------

    double aboveFt(const TrafficPose& p) const {
        return p.altMslFt - mToFt(terrain_.elevationM(p.latDeg, p.lonDeg));
    }

    bool seenByPlayer(const Craft& c, const PlayerView& p) const {
        const double dNm = distNm(p.latDeg, p.lonDeg, c.pose.latDeg, c.pose.lonDeg);
        const double offDeg = std::fabs(wrap180(
            radToDeg(initialBearingTrueRad(p.latDeg, p.lonDeg, c.pose.latDeg, c.pose.lonDeg) -
                     p.headingTrueRad)));
        if (c.pose.onGround) return dNm <= 1.5 && offDeg <= 90;
        const double slantM = std::hypot(nmToM(dNm), ftToM(c.pose.altMslFt - p.altMslFt));
        return offDeg <= 50 && c.wingspanM / std::max(1.0, slantM) * kViewPxPerRad >= 1;
    }

    void popping(const Snapshot& s) {
        for (const Craft& c : s.craft) {
            if (c.id == 0 || had(last_, c.id) || !seenByPlayer(c, s.player)) continue;
            const double d = distNm(s.player.latDeg, s.player.lonDeg, c.pose.latDeg, c.pose.lonDeg);
            add(Rule::SeenPopping, c.id, 0, -d, "t=%.1f appeared %.2f NM from the player: %s", now_,
                d, describe(c).c_str());
        }
        for (const Craft& c : last_.craft) {
            if (c.id == 0 || had(s, c.id) || !seenByPlayer(c, s.player)) continue;
            const double d = distNm(s.player.latDeg, s.player.lonDeg, c.pose.latDeg, c.pose.lonDeg);
            if (d > 14.9) continue;  // the bubble's own edge (TRAFFIC.md section 5)
            add(Rule::SeenPopping, c.id, 1, -d, "t=%.1f vanished %.2f NM from the player: %s", now_,
                d, describe(c).c_str());
        }
    }
    static bool had(const Snapshot& s, std::uint32_t id) {
        for (const Craft& c : s.craft)
            if (c.id == id) return true;
        return false;
    }

    void remember(int slot, const Craft& c, const Snapshot& s) {
        Mem& m = mem_[static_cast<size_t>(slot)];
        m = {};
        if (c.id == 0) return;
        m.id = c.id;
        m.pose = c.pose;
        m.phase = c.phase;
        m.goArounds = c.goArounds;
        m.airport = c.airport;
        m.runway = c.runway;
        m.flow = c.flow;
        m.everFlow = c.flow;
        m.anchorLat = c.pose.latDeg;
        m.anchorLon = c.pose.lonDeg;
        m.anchorS = s.simTimeS;
        if (c.flow && c.phase == FlowPhase::Stopped) m.stoppedSinceS = s.simTimeS;
        occupy(m, c);
        m.wasMask = m.mask;
        m.wasAirport = m.occAirport;
        nearPlayer(m, c);
    }

    void moved(Mem& m, const Craft& c, double dtS) {
        m.everFlow = m.everFlow || c.flow;
        const TrafficPose &a = m.pose, &b = c.pose;
        const double movedM = greatCircleDistM(a.latDeg, a.lonDeg, b.latDeg, b.lonDeg);
        const double canM = 1.5 * ktToMps(std::max(a.gsKt, b.gsKt)) * dtS + 0.5;
        if (movedM > canM)
            add(Rule::Jump, c.id, 0, movedM, "t=%.1f moved %.1f m in a tick at %.0f kt: %s", now_,
                movedM, static_cast<double>(b.gsKt), describe(c).c_str());
        if (std::fabs(b.altMslFt - a.altMslFt) > 10)
            add(Rule::Jump, c.id, 1, std::fabs(b.altMslFt - a.altMslFt),
                "t=%.1f height changed %.1f ft in a tick: %s", now_, b.altMslFt - a.altMslFt,
                describe(c).c_str());
        const double turnDeg = std::fabs(wrap180(radToDeg(b.headingTrueRad - a.headingTrueRad)));
        if (!a.onGround && !b.onGround && turnDeg > 10)
            add(Rule::Jump, c.id, 2, turnDeg, "t=%.1f heading jumped %.1f deg: %s", now_, turnDeg,
                describe(c).c_str());
        if (!a.onGround && b.onGround) touchdown(m, c);
        if (a.onGround && !b.onGround) {
            ++stats_.liftoffs;
            const int f = fieldOf(b);
            if (f >= 0) {
                const int r = runwayUnder(f, b, 10);
                m.liftAirport = f;
                m.liftRunway = r;
            }
        }
        if (b.onGround) m.liftRunway = -1;
    }

    int fieldOf(const TrafficPose& p) const {
        int best = -1;
        double bestNm = 15;
        for (size_t a = 0; a < fields_.size(); ++a) {
            const double d =
                distNm(p.latDeg, p.lonDeg, fields_[a].airport->latDeg, fields_[a].airport->lonDeg);
            if (d < bestNm) {
                bestNm = d;
                best = static_cast<int>(a);
            }
        }
        return best;
    }
    // The runway whose pavement it is over and that it points along, the nearest its centerline.
    int runwayUnder(int field, const TrafficPose& p, double marginM) const {
        const Field& f = fields_[static_cast<size_t>(field)];
        int best = -1;
        double bestM = 1e9;
        for (int r = 0; r < f.rw.count(); ++r) {
            const RunwayPos pos = f.rw.position(r, p.latDeg, p.lonDeg);
            if (!onPavement(f.rw[r], pos, marginM)) continue;
            const double offDeg =
                std::fabs(wrap180(radToDeg(p.headingTrueRad - f.rw[r].courseTrueRad)));
            if (offDeg > 60 || std::fabs(pos.rightM) >= bestM) continue;
            best = r;
            bestM = std::fabs(pos.rightM);
        }
        return best;
    }

    void touchdown(Mem& m, const Craft& c) {
        ++stats_.touchdowns;
        m.liftRunway = -1;
        const int f = fieldOf(c.pose);
        const int r = f < 0 ? -1 : runwayUnder(f, c.pose, 0);
        if (r < 0) {
            add(Rule::Touchdown, c.id, 0, 1e6, "t=%.1f touched down off every runway: %s", now_,
                describe(c).c_str());
            return;
        }
        const Field& fd = fields_[static_cast<size_t>(f)];
        const RunwayPos pos = fd.rw.position(r, c.pose.latDeg, c.pose.lonDeg);
        const double zoneM =
            std::min(ftToM(3000), ftToM(static_cast<double>(fd.rw[r].lengthFt)) / 3);
        const double offM = std::fabs(pos.rightM);
        if (offM > 5 || pos.alongM < -1 || pos.alongM > zoneM + 1)
            add(Rule::Touchdown, c.id, 0, std::max(offM, pos.alongM - zoneM),
                "t=%.1f touched down %.1f m off the centerline, %.0f m in (zone %.0f m): %s", now_,
                offM, pos.alongM, zoneM, describe(c).c_str());
    }

    // The runways it takes up: on the pavement, about to touch down on it, or lifting off it.
    void occupy(Mem& m, const Craft& c) {
        m.mask = 0;
        m.lifting = false;
        const TrafficPose& p = c.pose;
        m.occAirport = fieldOf(p);
        if (m.occAirport < 0) return;
        const Field& f = fields_[static_cast<size_t>(m.occAirport)];
        const double upFt = p.onGround ? 0 : aboveFt(p);
        for (int r = 0; r < f.rw.count(); ++r) {
            const RunwayEnd& e = f.rw[r];
            const RunwayPos pos = f.rw.position(r, p.latDeg, p.lonDeg);
            bool on = false;
            if (p.onGround) {
                on = onPavement(e, pos);
            } else {
                on = upFt <= 50 && p.vsFpm < 0 && onPavement(e, pos, 10);
                if (m.liftRunway == r && m.liftAirport == m.occAirport) {
                    if (upFt < 500 && pos.alongM >= e.startM && pos.alongM <= e.endM &&
                        std::fabs(pos.rightM) <= e.halfWidthM + 30) {
                        on = true;
                        m.lifting = true;
                    } else {
                        m.liftRunway = -1;  // gone from it, for good
                    }
                }
            }
            if (on) m.mask |= static_cast<std::uint16_t>(1u << r);
        }
    }

    void underground(const Craft& c) {
        const double upFt = aboveFt(c.pose);
        const double limitFt = c.pose.onGround ? -3 : -0.5;
        if (upFt < limitFt)
            add(Rule::Underground, c.id, 0, -upFt, "t=%.1f %.1f ft below the terrain: %s", now_,
                -upFt, describe(c).c_str());
    }

    // On a runway, or low over one or its two ends (as far as "too close" reaches): where a player
    // who stands beside it has no say, since TRAFFIC.md 7 lets traffic use that runway past it.
    bool atRunway(const TrafficPose& p) const {
        const int a = fieldOf(p);
        if (a < 0) return false;
        const Field& f = fields_[static_cast<size_t>(a)];
        const double upFt = p.onGround ? 0 : aboveFt(p);
        for (int r = 0; r < f.rw.count(); ++r) {
            const RunwayEnd& e = f.rw[r];
            const RunwayPos pos = f.rw.position(r, p.latDeg, p.lonDeg);
            const double endsM = nmToM(kTooCloseNm);
            if (p.onGround
                    ? onPavement(e, pos)
                    // (The ground under a climb-out lies a little off the player's.)
                    : upFt < kTooCloseFt + 10 && std::fabs(pos.rightM) <= e.halfWidthM + 30 &&
                          pos.alongM >= e.startM - endsM && pos.alongM <= e.endM + endsM)
                return true;
        }
        return false;
    }
    // How long the player has been on a runway, -1 when it is on none.
    double onRunwayForS() const {
        double most = -1;
        for (const Flags& flags : flags_)
            for (const Flag& g : flags)
                if (g.onSinceS >= 0) most = std::max(most, now_ - g.onSinceS);
        return most;
    }
    bool onAnyRunway(const TrafficPose& p, double marginM) const {
        const int a = fieldOf(p);
        if (a < 0) return false;
        const Field& f = fields_[static_cast<size_t>(a)];
        for (int r = 0; r < f.rw.count(); ++r)
            if (onPavement(f.rw[r], f.rw.position(r, p.latDeg, p.lonDeg), marginM)) return true;
        return false;
    }

    // Committed to its runway at the moment the player comes onto it: on approach below 300 ft
    // above the threshold, or on the runway.
    void enteredLate(Mem& m, const Craft& c) {
        if (!c.flow || c.airport < 0 || c.runway < 0 || !had(last_, c.id)) return;
        const Field& f = fields_[static_cast<size_t>(c.airport)];
        const Flags& flags = flags_[static_cast<size_t>(c.airport)];
        // One that taxis across a runway is committed to that one, not to the one it flies from.
        if (c.phase == FlowPhase::TaxiingOut || c.phase == FlowPhase::TaxiingIn) {
            for (int r = 0; r < f.rw.count(); ++r)
                if (m.occAirport == c.airport && (m.mask >> r & 1u) != 0 &&
                    flags[static_cast<size_t>(r)].cameOn)
                    m.lateUntilS = now_ + kLateS;
            return;
        }
        if (!flags[static_cast<size_t>(c.runway)].cameOn) return;
        const bool approach = (c.phase == FlowPhase::Approach || c.phase == FlowPhase::Landing) &&
                              !c.pose.onGround &&
                              c.pose.altMslFt - f.rw[c.runway].thrElevFt < kLateFt;
        const bool onIt = m.occAirport == c.airport && (m.mask >> c.runway & 1u) != 0;
        if (approach || onIt) m.lateUntilS = now_ + kLateS;
    }

    void nearPlayer(Mem& m, const Craft& c) {
        const PlayerView& p = history_.back().view;
        if (p.onGround && !onAnyRunway(poseOf(p), 10)) return;
        const TrafficPose& q = c.pose;
        const double nm = distNm(p.latDeg, p.lonDeg, q.latDeg, q.lonDeg);
        if (nm <= kNearNm && std::fabs(q.altMslFt - p.altMslFt) <= kNearFt) {
            m.nearS = now_;
            return;
        }
        // Both straight on, second by second, on a flat earth (a few miles of it). Too far to close
        // in time: not looked at.
        const double kNmPerS = 1.0 / 3600;  // of one knot
        if (nm > kConvergeNm + (static_cast<double>(p.gsKt) + q.gsKt) * kNearAheadS * kNmPerS)
            return;
        const double eastNm = wrap180(q.lonDeg - p.lonDeg) * 60 * std::cos(degToRad(p.latDeg));
        const double northNm = (q.latDeg - p.latDeg) * 60;
        const double eastKt = q.gsKt * std::sin(q.trackTrueRad) - p.gsKt * std::sin(p.trackTrueRad);
        const double northKt =
            q.gsKt * std::cos(q.trackTrueRad) - p.gsKt * std::cos(p.trackTrueRad);
        const double upFpm = (q.onGround ? 0 : q.vsFpm) - (p.onGround ? 0 : p.vsFpm);
        for (double aheadS = 1; aheadS <= kNearAheadS; aheadS += 1) {
            const double upFt = q.altMslFt - p.altMslFt + upFpm / 60.0 * aheadS;
            if (std::fabs(upFt) <= kConvergeFt &&
                std::hypot(eastNm + eastKt * aheadS * kNmPerS,
                           northNm + northKt * aheadS * kNmPerS) <= kConvergeNm) {
                m.nearS = now_;
                return;
            }
        }
    }

    void tooClose(const Mem& m, const Craft& c) {
        const PlayerView& p = history_.back().view;
        const TrafficPose& q = c.pose;
        const double upFt = std::fabs(q.altMslFt - p.altMslFt);
        if (upFt > kTooCloseFt) return;
        const double dNm = distNm(p.latDeg, p.lonDeg, q.latDeg, q.lonDeg);
        if (dNm > kTooCloseNm) return;
        if (q.onGround && !onAnyRunway(q, 0)) return;
        stats_.closestPlayerNm = std::min(stats_.closestPlayerNm, dNm);
        // Where the player would be, had it gone on as it did 20 s ago.
        const PlayerView& was = history_.front().view;
        const double sinceS = history_.back().t - history_.front().t;
        double latDeg = was.latDeg, lonDeg = was.lonDeg;
        if (was.gsKt > 0)
            destinationPoint(was.latDeg, was.lonDeg, was.trackTrueRad, ktToMps(was.gsKt) * sinceS,
                             latDeg, lonDeg);
        const double altFt = was.altMslFt + (was.onGround ? 0 : was.vsFpm / 60.0 * sinceS);
        const double thenNm = distNm(latDeg, lonDeg, q.latDeg, q.lonDeg);
        if (thenNm > kTooCloseNm || std::fabs(q.altMslFt - altFt) > kTooCloseFt) {
            if (open_.emplace(std::make_tuple(-1, c.id, 0LL), tick_).second) ++stats_.passedInto;
            return;
        }
        // Passing a player who stands, or by that line would still stand, beside the runway.
        TrafficPose held;
        held.latDeg = latDeg;
        held.lonDeg = lonDeg;
        const bool beside =
            (p.onGround && !onAnyRunway(poseOf(p), 10)) || (was.onGround && !onAnyRunway(held, 10));
        // A player who is on a runway now does not stand beside one, whatever the old line says.
        const bool apartBeside =
            beside && atRunway(q) && !(p.onGround && onAnyRunway(poseOf(p), 10));
        const bool late = !apartBeside && now_ <= m.lateUntilS + 1e-6;
        Finding& into = apartBeside ? stats_.besideRunway
                        : late      ? stats_.enteredLate
                                    : findings_[static_cast<size_t>(Rule::TooClose)];
        const int kind = apartBeside ? -2 : late ? -3 : static_cast<int>(Rule::TooClose);
        addTo(into, kind, c.id, 0, -dNm,
              "t=%.1f %.3f NM and %.0f ft from the player (%s, %.0f kt, %.0f ft msl, on a runway "
              "for %.0f s): %s",
              now_, dNm, upFt, p.onGround ? "on the ground" : "airborne",
              static_cast<double>(p.gsKt), p.altMslFt, onRunwayForS(), describe(c).c_str());
    }

    void standing(const PlayerView& p) {
        if (!p.onGround || p.gsKt > 0.5f)
            stillSinceS_ = -1;
        else if (stillSinceS_ < 0)
            stillSinceS_ = now_;
    }

    void leftovers(Mem& m, const Craft& c, std::array<int, 64>& stopped,
                   std::array<int, 64>& longStopped) {
        if (!c.flow || c.phase != FlowPhase::Stopped) {
            m.stoppedSinceS = -1;
            return;
        }
        if (m.stoppedSinceS < 0) m.stoppedSinceS = now_;
        if (c.airport < 0 || c.airport >= 64) return;
        const size_t a = static_cast<size_t>(c.airport);
        if (++stopped[a] > kStoppedMost)
            add(Rule::Leftovers, c.airport, 0, stopped[a],
                "t=%.1f %d stopped at %s, the latest id %u", now_, stopped[a], ident(c.airport),
                c.id);
        if (now_ - m.stoppedSinceS > kLongStoppedS + 1e-6 && ++longStopped[a] > kLongMost)
            add(Rule::Leftovers, c.airport, 1, longStopped[a],
                "t=%.1f %d stopped at %s for over 3 minutes, the latest id %u for %.0f s", now_,
                longStopped[a], ident(c.airport), c.id, now_ - m.stoppedSinceS);
    }

    void taxiBack(Mem& m, const Craft& c, const Snapshot& s) {
        const TrafficPose& q = c.pose;
        const double playerM =
            greatCircleDistM(s.player.latDeg, s.player.lonDeg, q.latDeg, q.lonDeg);
        const double beforeM = m.playerM;
        m.playerM = playerM;
        if (!c.flow) return;
        if (c.phase == FlowPhase::TaxiingBack) {
            // Coming nearer: one that starts inside and leaves is doing what it should.
            if (stillSinceS_ >= 0 && now_ - stillSinceS_ >= kStandsS && playerM < kTaxiClearM &&
                beforeM >= 0 && playerM < beforeM - 0.01)
                add(Rule::TaxiBack, c.id, 0, -playerM,
                    "t=%.1f taxied to %.0f m from the standing player: %s", now_, playerM,
                    describe(c).c_str());
            if (onAnyRunway(q, 0))
                add(Rule::TaxiBack, c.id, 1, 1, "t=%.1f on a pavement while taxiing back: %s", now_,
                    describe(c).c_str());
            return;
        }
        if (m.phase != FlowPhase::TaxiingBack) return;
        bool atHold = false;
        double alongM = 0, rightM = 0;
        if ((c.phase == FlowPhase::HoldShort || c.phase == FlowPhase::LiningUp) && c.airport >= 0 &&
            c.runway >= 0) {
            const Field& f = fields_[static_cast<size_t>(c.airport)];
            const RunwayEnd& e = f.rw[c.runway];
            const RunwayPos pos = f.rw.position(c.runway, q.latDeg, q.lonDeg);
            alongM = pos.alongM - e.startM;
            rightM = std::fabs(pos.rightM) - e.halfWidthM;
            atHold = rightM > 0 && rightM <= kHoldOffM && std::fabs(alongM) <= kHoldAlongM;
        }
        if (!atHold)
            add(Rule::TaxiBack, c.id, 2, 1,
                "t=%.1f ended taxiing back %.0f m along from the start and %.0f m off the edge, "
                "not at a hold short point: %s",
                now_, alongM, rightM, describe(c).c_str());
    }
    static TrafficPose poseOf(const PlayerView& p) {
        TrafficPose q;
        q.latDeg = p.latDeg;
        q.lonDeg = p.lonDeg;
        q.altMslFt = p.altMslFt;
        q.headingTrueRad = p.headingTrueRad;
        q.onGround = p.onGround;
        return q;
    }

    // Whether one is lifting off more than 6,000 ft ahead of the other.
    bool liftingAhead(const Mem& a, const Craft& ca, const Craft& cb) const {
        if (!a.lifting || a.liftAirport < 0) return false;
        const Field& f = fields_[static_cast<size_t>(a.liftAirport)];
        const RunwayPos pa = f.rw.position(a.liftRunway, ca.pose.latDeg, ca.pose.lonDeg);
        const RunwayPos pb = f.rw.position(a.liftRunway, cb.pose.latDeg, cb.pose.lonDeg);
        const bool samePavement = std::fabs(pb.rightM) <= f.rw[a.liftRunway].halfWidthM + 10;
        const double farM = std::hypot(pa.alongM - pb.alongM, pa.rightM - pb.rightM);
        return farM > kAheadM && (!samePavement || pa.alongM > pb.alongM);
    }

    void pairs(const Snapshot& s) {
        for (int i = 0; i < kMaxTraffic; ++i) {
            const Craft& a = s.craft[static_cast<size_t>(i)];
            if (a.id == 0) continue;
            const Mem& ma = mem_[static_cast<size_t>(i)];
            for (int j = i + 1; j < kMaxTraffic; ++j) {
                const Craft& b = s.craft[static_cast<size_t>(j)];
                if (b.id == 0) continue;
                const Mem& mb = mem_[static_cast<size_t>(j)];
                const long long lo = std::min(a.id, b.id), hi = std::max(a.id, b.id);
                if (ma.mask != 0 && mb.mask != 0 && ma.occAirport == mb.occAirport &&
                    conflictBetween(ma.occAirport, ma.mask, mb.mask) && !liftingAhead(ma, a, b) &&
                    !liftingAhead(mb, b, a)) {
                    const double m = greatCircleDistM(a.pose.latDeg, a.pose.lonDeg, b.pose.latDeg,
                                                      b.pose.lonDeg);
                    add(Rule::TwoOnRunway, lo, hi, -m, "t=%.1f %.0f m apart: %s and %s", now_, m,
                        describe(a).c_str(), describe(b).c_str());
                }
                if (a.pose.onGround || b.pose.onGround || !(ma.everFlow || mb.everFlow)) continue;
                const double upFt = std::fabs(a.pose.altMslFt - b.pose.altMslFt);
                // "Closer than": two levels 500 ft apart are apart.
                if (upFt > kSepFt - 0.5) continue;
                const double dNm =
                    distNm(a.pose.latDeg, a.pose.lonDeg, b.pose.latDeg, b.pose.lonDeg);
                stats_.worstAirNm = std::min(stats_.worstAirNm, dNm);
                if (dNm < kSepNm)
                    add(Rule::Separation, lo, hi, -dNm,
                        "t=%.1f %.3f NM and %.0f ft apart: %s and %s", now_, dNm, upFt,
                        describe(a).c_str(), describe(b).c_str());
            }
        }
    }
    bool conflictBetween(int field, std::uint16_t a, std::uint16_t b) const {
        const Field& f = fields_[static_cast<size_t>(field)];
        for (int r = 0; r < f.rw.count(); ++r)
            if ((a >> r & 1u) != 0 && (f.conflicts[static_cast<size_t>(r)] & b) != 0) return true;
        return false;
    }

    void runwayTaken(const Mem& m, const Craft& c) {
        if (m.mask == 0) return;
        const Field& f = fields_[static_cast<size_t>(m.occAirport)];
        for (int r = 0; r < f.rw.count(); ++r) {
            const Flag& g = flags_[static_cast<size_t>(m.occAirport)][static_cast<size_t>(r)];
            if (g.onSinceS < 0 || now_ - g.onSinceS < 30) continue;
            const std::uint16_t theirs = f.conflicts[static_cast<size_t>(r)];
            if ((m.mask & theirs) == 0) continue;
            if (m.wasAirport == m.occAirport && (m.wasMask & theirs) != 0) continue;
            add(Rule::RunwayTaken, c.id, 0, now_ - g.onSinceS,
                "t=%.1f went onto %s, the player there for %.0f s: %s", now_,
                runwayName(m.occAirport, r).c_str(), now_ - g.onSinceS, describe(c).c_str());
            return;
        }
    }

    void thresholds(const Snapshot& s) {
        for (const int at : crossed_) {
            const int a = at / kMaxRunwayEnds, r = at % kMaxRunwayEnds;
            const Field& f = fields_[static_cast<size_t>(a)];
            ++stats_.stableCrossings;
            for (int i = 0; i < kMaxTraffic; ++i) {
                const Craft& c = s.craft[static_cast<size_t>(i)];
                const Mem& m = mem_[static_cast<size_t>(i)];
                if (c.id == 0 || m.mask == 0 || m.occAirport != a ||
                    (f.conflicts[static_cast<size_t>(r)] & m.mask) == 0)
                    continue;
                const RunwayPos pos = f.rw.position(r, c.pose.latDeg, c.pose.lonDeg);
                if (m.lifting && pos.alongM > kAheadM) continue;
                add(Rule::AtThreshold, c.id, at, -pos.alongM,
                    "t=%.1f the player crossed %s, %.0f m ahead on it: %s", now_,
                    runwayName(a, r).c_str(), pos.alongM, describe(c).c_str());
            }
        }
        crossed_.clear();
    }

    void stuck(Mem& m, const Craft& c, const Snapshot& s, double dtS) {
        if (!c.flow) return;
        // One that holds short of a runway across its way is a hold short like the others.
        const bool holds = c.phase == FlowPhase::HoldShort || c.crosses >= 0;
        if (greatCircleDistM(m.anchorLat, m.anchorLon, c.pose.latDeg, c.pose.lonDeg) > 50 ||
            c.phase == FlowPhase::Stopped || holds || c.queued || c.phase == FlowPhase::AtSpot) {
            m.anchorLat = c.pose.latDeg;
            m.anchorLon = c.pose.lonDeg;
            m.anchorS = now_;
        }
        if (now_ - m.anchorS > 600)
            add(Rule::Stuck, c.id, 0, now_ - m.anchorS, "t=%.1f not moved for %.0f s: %s", now_,
                now_ - m.anchorS, describe(c).c_str());
        if (!holds)
            m.holdFreeS = 0;
        else if (runwayFree(c, s))
            m.holdFreeS += dtS;
        stats_.longestHoldShortS = std::max(stats_.longestHoldShortS, m.holdFreeS);
        if (m.holdFreeS > 600)
            add(Rule::Stuck, c.id, 1, m.holdFreeS,
                "t=%.1f held short %.0f s with the runway free: %s", now_, m.holdFreeS,
                describe(c).c_str());
        const bool stands = c.phase == FlowPhase::Stopped || c.phase == FlowPhase::AtSpot;
        m.unseenS = stands && !seenByPlayer(c, s.player) ? m.unseenS + dtS : 0;
        if (m.unseenS > 600)
            add(Rule::Stuck, c.id, 2, m.unseenS, "t=%.1f stopped and unseen for %.0f s: %s", now_,
                m.unseenS, describe(c).c_str());
    }
    bool runwayFree(const Craft& c, const Snapshot& s) const {
        const int runway = c.crosses >= 0 ? c.crosses : c.runway;
        if (c.airport < 0 || runway < 0) return false;
        const Field& f = fields_[static_cast<size_t>(c.airport)];
        for (int r = 0; r < f.rw.count(); ++r) {
            if (!f.conflict(runway, r)) continue;
            const Flag& g = flags_[static_cast<size_t>(c.airport)][static_cast<size_t>(r)];
            if (now_ - g.onS < 1 || now_ - g.departingS < 1 ||
                (now_ - g.arrivingS < 1 && g.etaS - now_ < 120))
                return false;
            for (int i = 0; i < kMaxTraffic; ++i) {
                const Craft& o = s.craft[static_cast<size_t>(i)];
                const Mem& m = mem_[static_cast<size_t>(i)];
                if (o.id == 0 || o.id == c.id) continue;
                if (m.occAirport == c.airport && (m.mask >> r & 1u) != 0) return false;
                const RunwayPos pos = f.rw.position(r, o.pose.latDeg, o.pose.lonDeg);
                if (!o.pose.onGround && pos.alongM < 0 && pos.alongM > -nmToM(3) &&
                    std::fabs(pos.rightM) < 300)
                    return false;
            }
        }
        return true;
    }

    // ---- going around ---------------------------------------------------------------------------

    void silentGoAround(Mem& m, const Craft& c, const Snapshot& s) {
        if (!c.flow) return;
        const unsigned total = sum(s.goArounds);
        if (m.seenS >= 0 && now_ - m.seenS >= 20) {
            if (c.goArounds == m.armedGoArounds && total == m.armedTotal &&
                sum(s.brokenOff) == m.armedBrokenOff)
                add(Rule::SilentGoAround, c.id, 0, 1,
                    "t=%.1f climbed away from a landing, nothing counted: %s", m.seenS,
                    describe(c).c_str());
            m.seenS = -1;
        }
        const bool approach = c.phase == FlowPhase::Approach || c.phase == FlowPhase::Landing;
        if (c.pose.onGround || !approach) {
            m.armed = false;
            return;
        }
        if (m.armed) {
            m.lowFt = std::min(m.lowFt, c.pose.altMslFt);
            if (c.pose.altMslFt > m.lowFt + 80) {
                m.armed = false;
                m.seenS = now_;
                ++stats_.goAroundsSeen;
            }
            return;
        }
        if (c.airport < 0 || c.runway < 0 || c.pose.vsFpm > -100 || aboveFt(c.pose) > 600) return;
        const Field& f = fields_[static_cast<size_t>(c.airport)];
        const RunwayPos pos = f.rw.position(c.runway, c.pose.latDeg, c.pose.lonDeg);
        const double offDeg =
            std::fabs(wrap180(radToDeg(c.pose.headingTrueRad - f.rw[c.runway].courseTrueRad)));
        if (pos.alongM < -nmToM(2) || pos.alongM > 0.3 * f.rw[c.runway].endM || offDeg > 30) return;
        m.armed = true;
        m.lowFt = c.pose.altMslFt;
        m.armedGoArounds = m.goArounds;
        m.armedBrokenOff = sum(brokenOff_);
        m.armedTotal = sum(goArounds_);
    }

    void goArounds(const Snapshot& s) {
        unsigned counted = 0, own = 0;
        for (int why = 0; why < kBookReasons; ++why) {
            const size_t w = static_cast<size_t>(why);
            for (unsigned n = goArounds_[w]; n < s.goArounds[w]; ++n) {
                ++counted;
                // Whose it was: those whose own count rose; else any that was on approach.
                std::vector<int> who;
                for (int i = 0; i < kMaxTraffic; ++i) {
                    const Craft& c = s.craft[static_cast<size_t>(i)];
                    const Mem& m = mem_[static_cast<size_t>(i)];
                    if (c.id != 0 && m.id == c.id && c.goArounds > m.goArounds) who.push_back(i);
                }
                if (who.empty())
                    for (int i = 0; i < kMaxTraffic; ++i) {
                        const Mem& m = mem_[static_cast<size_t>(i)];
                        if (m.id != 0 && m.flow &&
                            (m.phase == FlowPhase::Approach || m.phase == FlowPhase::Landing))
                            who.push_back(i);
                    }
                bool isTrue = false;
                std::string names;
                for (const int i : who) {
                    const Craft& c = s.craft[static_cast<size_t>(i)];
                    const Mem& m = mem_[static_cast<size_t>(i)];
                    isTrue = isTrue ||
                             reasonHolds(static_cast<BookReason>(why), i, m.airport, m.runway, s);
                    names += describe(c) + " on " + runwayName(m.airport, m.runway) + "; ";
                }
                if (!isTrue)
                    add(Rule::GoAroundReason, static_cast<long long>(tick_), why, why,
                        "t=%.1f reason '%s' is not true of %s", now_, reasonName(why),
                        names.empty() ? "anybody" : names.c_str());
            }
        }
        for (int i = 0; i < kMaxTraffic; ++i) {
            const Craft& c = s.craft[static_cast<size_t>(i)];
            const Mem& m = mem_[static_cast<size_t>(i)];
            if (c.id != 0 && m.id == c.id && c.goArounds > m.goArounds)
                own += static_cast<unsigned>(c.goArounds - m.goArounds);
        }
        if (own > counted)
            add(Rule::GoAroundReason, static_cast<long long>(tick_), 99, 99,
                "t=%.1f an aircraft counts a go-around that the totals do not (%u, %u)", now_, own,
                counted);
    }

    static unsigned sum(const ByReason& n) {
        unsigned all = 0;
        for (const unsigned v : n) all += v;
        return all;
    }

    // Each approach broken off has a reason that is true, by the same look as for a go-around. The
    // flow counts it when it decides, and the aircraft turns Outbound within a tick or so: the two
    // are paired within kPairS. The reason is judged at the count. And none leaves its approach with
    // nothing counted (one that has gone around has been).
    void brokenOffs(const Snapshot& s) {
        for (int why = 0; why < kBookReasons; ++why) {
            const size_t w = static_cast<size_t>(why);
            for (unsigned n = brokenOff_[w]; n < s.brokenOff[w]; ++n) {
                BrokeOff b;
                b.why = why;
                b.t = now_;
                for (int i = 0; i < kMaxTraffic; ++i) {
                    const Craft& c = s.craft[static_cast<size_t>(i)];
                    const Mem& m = mem_[static_cast<size_t>(i)];
                    if (c.id == 0 || m.id != c.id || !m.flow || m.phase != FlowPhase::Approach)
                        continue;
                    if (reasonHolds(static_cast<BookReason>(why), i, m.airport, m.runway, s))
                        b.holds.push_back(c.id);
                    b.names += describe(c) + " on " + runwayName(m.airport, m.runway) + "; ";
                }
                counts_.push_back(b);
                ++stats_.brokenOffSeen;
            }
        }
        if (sum(s.goArounds) > sum(goArounds_)) goAroundCountS_ = now_;
        for (int i = 0; i < kMaxTraffic; ++i) {
            const Craft& c = s.craft[static_cast<size_t>(i)];
            const Mem& m = mem_[static_cast<size_t>(i)];
            if (c.id == 0 || m.id != c.id || !m.flow || m.phase != FlowPhase::Approach ||
                c.phase != FlowPhase::Outbound)
                continue;
            lefts_.push_back({c.id, now_, c.goArounds, describe(c)});
        }
        // Pair them, one for which the reason holds first.
        for (size_t l = 0; l < lefts_.size();) {
            const Left& left = lefts_[l];
            // One that leaves after its own go-around is explained by that: it takes no count.
            if (left.goArounds > 0 && std::fabs(goAroundCountS_ - left.t) <= kPairS) {
                lefts_.erase(lefts_.begin() + static_cast<std::ptrdiff_t>(l));
                continue;
            }
            auto best = counts_.end();
            bool isTrue = false;
            for (auto it = counts_.begin(); it != counts_.end() && !isTrue; ++it) {
                if (std::fabs(it->t - left.t) > kPairS) continue;
                isTrue = std::find(it->holds.begin(), it->holds.end(), left.id) != it->holds.end();
                if (isTrue || best == counts_.end()) best = it;
            }
            if (best != counts_.end()) {
                if (!isTrue)
                    add(Rule::BrokeOffReason, left.id, best->why, best->why,
                        "t=%.1f broken off for '%s', not true of %s", best->t,
                        reasonName(best->why), left.text.c_str());
                counts_.erase(best);
            } else if (now_ - left.t <= kPairS) {
                ++l;
                continue;
            } else if (left.goArounds == 0 && std::fabs(goAroundCountS_ - left.t) > kPairS) {
                add(Rule::BrokeOffReason, left.id, -1, 100,
                    "t=%.1f broke off with nothing counted: %s", left.t, left.text.c_str());
            }
            lefts_.erase(lefts_.begin() + static_cast<std::ptrdiff_t>(l));
        }
        // A count that no aircraft was seen to follow: true of one that was on approach, at least.
        while (!counts_.empty() && now_ - counts_.front().t > kPairS) {
            const BrokeOff& b = counts_.front();
            if (b.holds.empty())
                add(Rule::BrokeOffReason, static_cast<long long>(tick_), b.why, b.why,
                    "t=%.1f broken off for '%s', not true of %s", b.t, reasonName(b.why),
                    b.names.empty() ? "anybody" : b.names.c_str());
            counts_.pop_front();
        }
    }

public:
    static const char* reasonName(int why) {
        static constexpr const char* kNames[] = {"none",
                                                 "player on runway",
                                                 "player arriving",
                                                 "player waiting",
                                                 "player departing",
                                                 "occupied",
                                                 "arrival close",
                                                 "gap",
                                                 "player near"};
        return why >= 0 && why < kBookReasons ? kNames[why] : "new reason";
    }

private:
    bool reasonHolds(BookReason why, int slot, int airport, int runway, const Snapshot& s) const {
        if (airport < 0 || runway < 0) return false;
        const Field& f = fields_[static_cast<size_t>(airport)];
        const Craft& me = s.craft[static_cast<size_t>(slot)];
        const RunwayPos mine = f.rw.position(runway, me.pose.latDeg, me.pose.lonDeg);
        // When it would be at the threshold: between holding its speed and flying the rest at its
        // final-approach speed.
        const double outM = std::max(0.0, -mine.alongM);
        const float fastKt = std::max(30.0f, me.pose.gsKt);
        const float slowKt =
            me.finalGsKt > 0 ? std::max(20.0f, std::min(me.finalGsKt, fastKt)) : fastKt;
        const double earlyS = now_ + outM / ktToMps(fastKt), lateS = now_ + outM / ktToMps(slowKt);
        const bool final =
            mine.alongM < 0 && std::fabs(mine.rightM) < 300 &&
            std::fabs(wrap180(radToDeg(me.pose.headingTrueRad - f.rw[runway].courseTrueRad))) < 45;
        // Not about the runway at all: the player in the way of this aircraft.
        if (why == BookReason::PlayerNear)
            return now_ - mem_[static_cast<size_t>(slot)].nearS <= kNearBackS + 1e-6;
        for (int r = 0; r < f.rw.count(); ++r) {
            if (!f.conflict(runway, r)) continue;
            const Flag& g = flags_[static_cast<size_t>(airport)][static_cast<size_t>(r)];
            switch (why) {
            case BookReason::PlayerOnRunway:
                if (now_ - g.onS <= 10) return true;
                break;
            case BookReason::PlayerArriving: {
                // How long before the player we would be. Only a straight final says when; a lap
                // still to be flown (after a touch and go) does not.
                if (now_ - g.arrivingS <= 10 &&
                    (!final || (g.etaS - lateS < 150 && g.etaS - earlyS > -150)))
                    return true;
                break;
            }
            case BookReason::PlayerWaiting:
                if (now_ - g.besideS <= 10) return true;
                break;
            case BookReason::PlayerDeparting:
                if (now_ - g.departingS <= 90) return true;
                break;
            case BookReason::Occupied:
            case BookReason::ArrivalClose: {
                for (int i = 0; i < kMaxTraffic; ++i) {
                    const Craft& o = s.craft[static_cast<size_t>(i)];
                    if (i == slot || o.id == 0) continue;
                    const RunwayPos p = f.rw.position(r, o.pose.latDeg, o.pose.lonDeg);
                    const bool near = onPavement(f.rw[r], p, 60);
                    const bool ahead = !o.pose.onGround && std::fabs(p.rightM) < 400 &&
                                       p.alongM > -nmToM(3) && p.alongM < f.rw[r].endM;
                    const bool using_ =
                        o.flow && o.airport == airport && o.runway >= 0 &&
                        f.conflict(o.runway, r) &&
                        (o.phase == FlowPhase::LiningUp || o.phase == FlowPhase::Rolling ||
                         o.phase == FlowPhase::Landing);
                    if (why == BookReason::Occupied ? near || ahead || using_ : ahead) return true;
                }
                break;
            }
            default: return false;  // None, and Gap alone is never a reason (design section 8)
            }
        }
        return false;
    }

    const TerrainQuery& terrain_;
    std::vector<Field> fields_;
    std::vector<Flags> flags_;
    std::array<Mem, kMaxTraffic> mem_{};
    struct Seen {
        double t;
        PlayerView view;
    };
    std::deque<Seen> history_;
    std::vector<int> crossed_;  // runways a stable player crossed this tick
    Snapshot last_;
    std::array<unsigned, kBookReasons> goArounds_{};
    ByReason brokenOff_{};
    struct BrokeOff {  // counted, not yet paired with an aircraft
        int why = 0;
        double t = 0;
        std::vector<std::uint32_t> holds;  // on approach, and the reason true of them
        std::string names;
    };
    struct Left {  // turned from its approach to Outbound, not yet paired with a count
        std::uint32_t id;
        double t;
        int goArounds;
        std::string text;
    };
    std::deque<BrokeOff> counts_;
    std::vector<Left> lefts_;
    double goAroundCountS_ = -1e9;
    double stillSinceS_ = -1;  // the player stands on the ground since
    std::array<Finding, kRules> findings_{};
    std::map<std::tuple<int, long long, long long>, long> open_;
    long tick_ = 0;
    double now_ = 0;
    Stats stats_;
};

// ---- the harness --------------------------------------------------------------------------------

inline bool longTests() {
    const char* v = std::getenv("FSIM_LONG_TESTS");
    return v != nullptr && v[0] == '1';
}
inline int envInt(const char* name, int otherwise) {
    const char* v = std::getenv(name);
    return v != nullptr ? std::atoi(v) : otherwise;
}

// TrafficSystem and AirportFlow driven as the game drives them, checked after every tick.
class Harness {
public:
    Harness(const NavDatabase& nav, const TerrainQuery& terrain,
            const std::vector<const Airport*>& checked)
        : nav_(nav), terrain_(terrain), airports_(checked), checker_(checked, terrain),
          system_(std::make_unique<TrafficSystem>()), flow_(std::make_unique<AirportFlow>()) {}

    void configure(TrafficDensity density, const FlowConditions& conditions,
                   const Airport* destination = nullptr, const FlowRequest* request = nullptr) {
        TrafficOptions options;
        options.density = density;
        options.wind = conditions.surface;
        wind_ = conditions.surface;
        system_->configure(options, nav_, terrain_, test::shippedTypes());
        flow_->configure(density, conditions, request, nav_, terrain_);
        destination_ = destination;
    }
    void reset(const PlayerView& player, std::uint32_t seed) {
        tick_ = 0;
        system_->reset(player, seed);
        flow_->reset(*system_, {player, 0.0, 1, destination_}, seed);
        checker_.reset(snapshot(player));
    }
    // The player has already moved.
    void tick(const PlayerView& player) {
        const double t = static_cast<double>(++tick_) * kTrafficTickS;
        flow_->tick(*system_, {player, t, 1, destination_});
        system_->tick(player, t);
        checker_.step(snapshot(player));
        if (trace_) printCounts();
        if (trace_ && tick_ % 10 == 0 && t >= envInt("FSIM_ACC_FROM", 0) &&
            t <= envInt("FSIM_ACC_TO", 1 << 30))
            print(player);
    }
    void trace(bool on) { trace_ = on; }
    double simTimeS() const { return static_cast<double>(tick_) * kTrafficTickS; }

    // What one that stands on its way is waiting for: a runway across it, or somebody who is.
    void lookAtTaxi(Craft& c, int slot) const {
        const auto taxis = [](FlowPhase p) {
            return p == FlowPhase::TaxiingOut || p == FlowPhase::TaxiingIn;
        };
        const GroundMover& m = flow_->mover(slot);
        if (!taxis(c.phase) || m.id != c.id) return;
        if (m.wait == GroundWait::Released) {
            const Airport& a = *airports_[static_cast<size_t>(c.airport)];
            Field rw;
            rw.build(a);
            for (double aheadM = 10; aheadM <= 150 && c.crosses < 0; aheadM += 10) {
                double latDeg = 0, lonDeg = 0;
                destinationPoint(c.pose.latDeg, c.pose.lonDeg, c.pose.headingTrueRad, aheadM,
                                 latDeg, lonDeg);
                for (int r = 0; r < rw.rw.count() && c.crosses < 0; ++r)
                    if (onPavement(rw.rw[r], rw.rw.position(r, latDeg, lonDeg))) c.crosses = r;
            }
            return;
        }
        const GroundMover* at = &m;
        for (int k = 0; k < kMaxTraffic && at->wait == GroundWait::Traffic; ++k) {
            const int next = system_->slotOf(at->waitsFor);
            if (next < 0) return;
            const FlowPhase phase = flow_->aircraft(next).phase;
            at = &flow_->mover(next);
            if (phase == FlowPhase::HoldShort || (taxis(phase) && at->wait == GroundWait::Released))
                c.queued = true;
        }
        c.queued = c.queued || at->wait == GroundWait::Player;
    }

    Snapshot snapshot(const PlayerView& player) const {
        Snapshot s;
        s.simTimeS = simTimeS();
        s.player = player;
        for (int i = 0; i < kMaxTraffic; ++i) {
            const TrafficAircraft& a = system_->aircraft()[static_cast<size_t>(i)];
            if (!a.active()) continue;
            Craft& c = s.craft[static_cast<size_t>(i)];
            c.id = a.id;
            c.pose = a.cur;
            const TrafficType& type = system_->type(a.typeIndex);
            c.wingspanM = type.wingspanM;
            const FlowAircraft& f = flow_->aircraft(i);
            if (f.id != a.id) continue;
            c.flow = true;
            c.phase = f.phase;
            c.runway = f.runway;
            c.goArounds = f.goArounds;
            if (f.field >= 0 && f.field < kMaxFlowFields)
                c.airport = indexOf(flow_->field(f.field));
            if (c.airport < 0 || c.runway < 0) continue;
            const Airport& ap = *airports_[static_cast<size_t>(c.airport)];
            const double offRad =
                degToRad(wind_.fromTrueDeg) -
                degToRad(ap.runways[static_cast<size_t>(c.runway)].headingTrueDeg);
            c.finalGsKt = static_cast<float>(type.vrefKt - wind_.kt * std::cos(offRad));
            lookAtTaxi(c, i);
        }
        s.goArounds = flow_->totals().goArounds;
        s.brokenOff = flow_->totals().brokenOff;
        return s;
    }

    TrafficSystem& system() { return *system_; }
    const AirportFlow& flow() const { return *flow_; }
    FlowChecker& checker() { return checker_; }

    // The runway in use at an airport, -1 while the flow has none.
    int runwayInUse(const Airport& a) const {
        for (int i = 0; i < kMaxFlowFields; ++i)
            if (flow_->field(i).airport == &a) return flow_->field(i).runway;
        return -1;
    }

private:
    int indexOf(const FlowField& field) const {
        for (size_t i = 0; i < airports_.size(); ++i)
            if (airports_[i] == field.airport) return static_cast<int>(i);
        return -1;
    }
    // A line at each go-around or break-off counted.
    void printCounts() {
        const FlowTotals& t = flow_->totals();
        for (int why = 0; why < kBookReasons; ++why) {
            const size_t w = static_cast<size_t>(why);
            if (t.goArounds[w] != printed_.goArounds[w])
                std::printf("t=%.1f go-around counted: %s\n", simTimeS(),
                            FlowChecker::reasonName(why));
            if (t.brokenOff[w] != printed_.brokenOff[w])
                std::printf("t=%.1f break-off counted: %s\n", simTimeS(),
                            FlowChecker::reasonName(why));
        }
        printed_ = t;
    }
    // One line per aircraft and second, in the frame of the first checked airport's first runway.
    void print(const PlayerView& p) {
        if (airports_.empty()) return;
        FieldRunways rw;
        rw.build(*airports_[0]);
        const RunwayPos me = rw.position(0, p.latDeg, p.lonDeg);
        std::printf("t=%.0f player x=%.0f y=%.0f alt=%.0f gs=%.0f trk=%.0f %s inUse=%d\n",
                    simTimeS(), me.alongM, me.rightM, p.altMslFt, static_cast<double>(p.gsKt),
                    wrap360(radToDeg(static_cast<double>(p.trackTrueRad))),
                    p.onGround ? "gnd" : "air", runwayInUse(*airports_[0]));
        const Snapshot s = snapshot(p);
        for (int i = 0; i < kMaxTraffic; ++i) {
            const Craft& c = s.craft[static_cast<size_t>(i)];
            if (c.id == 0) continue;
            const RunwayPos q = rw.position(0, c.pose.latDeg, c.pose.lonDeg);
            const TrafficType& type =
                system_->type(system_->aircraft()[static_cast<size_t>(i)].typeIndex);
            std::printf("    id=%u %s %s rw=%d x=%.0f y=%.0f alt=%.0f gs=%.0f hdg=%.0f %s ga=%d\n",
                        c.id, type.id.c_str(), c.flow ? flowPhaseName(c.phase) : "enroute",
                        c.runway, q.alongM, q.rightM, c.pose.altMslFt,
                        static_cast<double>(c.pose.gsKt),
                        wrap360(radToDeg(static_cast<double>(c.pose.headingTrueRad))),
                        c.pose.onGround ? "gnd" : "air", c.goArounds);
        }
    }

    const NavDatabase& nav_;
    const TerrainQuery& terrain_;
    std::vector<const Airport*> airports_;
    FlowChecker checker_;
    std::unique_ptr<TrafficSystem> system_;
    std::unique_ptr<AirportFlow> flow_;
    const Airport* destination_ = nullptr;
    TrafficWind wind_;
    long tick_ = 0;
    bool trace_ = false;
    FlowTotals printed_;
};

// One runway of a made-up airport: its middle eastM and northM of the airport's, both landing
// directions (the first one landing on headingTrueDeg), level at the airport's height.
inline void addRunwayAt(Airport& a, double eastM, double northM, double headingTrueDeg,
                        float lengthFt, const char* idA, const char* idB) {
    double latDeg = 0, lonDeg = 0;
    destinationPoint(a.latDeg, a.lonDeg, std::atan2(eastM, northM), std::hypot(eastM, northM),
                     latDeg, lonDeg);
    const Airport at{a.ident, "", "", latDeg, lonDeg, a.elevFt, a.type, {}, {}, {}, {}};
    Airport one = at;
    test::addRunway(one, headingTrueDeg, lengthFt, true);
    one.runways[0].ident = idA;
    one.runways[0].oppositeIdent = idB;
    one.runways[1].ident = idB;
    one.runways[1].oppositeIdent = idA;
    a.runways.insert(a.runways.end(), one.runways.begin(), one.runways.end());
}

// What many runs found: per rule the number of episodes and of runs, and the first and the worst
// with what replays it.
struct Tally {
    struct Row {
        unsigned episodes = 0, runs = 0;
        double worst = -1e300;
        std::string first, worstText;
    };
    std::array<Row, kRules> rows{};
    Stats sum;
    FlowTotals totals;
    int runs = 0;
    std::vector<std::string> failed;  // a line per rule a run broke, with what replays it

    void take(const FlowChecker& c, const std::string& replay, const FlowTotals& t) {
        ++runs;
        for (int i = 0; i < kRules; ++i) {
            const Finding& f = c.finding(static_cast<Rule>(i));
            Row& r = rows[static_cast<size_t>(i)];
            if (f.episodes == 0) continue;
            r.episodes += f.episodes;
            ++r.runs;
            failed.push_back(replay + ": " + ruleName(static_cast<Rule>(i)) + " (" +
                             std::to_string(f.episodes) + "x), " + f.worstText);
            if (r.first.empty()) r.first = replay + ": " + f.first;
            if (f.worst > r.worst) {
                r.worst = f.worst;
                r.worstText = replay + ": " + f.worstText;
            }
        }
        const Stats& s = c.stats();
        sum.touchdowns += s.touchdowns;
        sum.liftoffs += s.liftoffs;
        sum.stableCrossings += s.stableCrossings;
        sum.goAroundsSeen += s.goAroundsSeen;
        sum.brokenOffSeen += s.brokenOffSeen;
        merge(sum.besideRunway, s.besideRunway, replay);
        merge(sum.enteredLate, s.enteredLate, replay);
        sum.passedInto += s.passedInto;
        sum.mostFlow = std::max(sum.mostFlow, s.mostFlow);
        sum.mostPool = std::max(sum.mostPool, s.mostPool);
        sum.worstAirNm = std::min(sum.worstAirNm, s.worstAirNm);
        sum.closestPlayerNm = std::min(sum.closestPlayerNm, s.closestPlayerNm);
        sum.longestHoldShortS = std::max(sum.longestHoldShortS, s.longestHoldShortS);
        totals.landings += t.landings;
        totals.takeoffs += t.takeoffs;
        totals.touchAndGoes += t.touchAndGoes;
        for (size_t i = 0; i < totals.brokenOff.size(); ++i) totals.brokenOff[i] += t.brokenOff[i];
        totals.rejected += t.rejected;
        for (size_t i = 0; i < totals.goArounds.size(); ++i) totals.goArounds[i] += t.goArounds[i];
    }

    static void merge(Finding& to, const Finding& f, const std::string& replay) {
        to.episodes += f.episodes;
        if (f.episodes == 0 || f.worst <= to.worst) return;
        to.worst = f.worst;
        to.worstText = replay + ": " + f.worstText;
    }
    static std::string byReason(const ByReason& n) {
        std::string line;
        for (int why = 0; why < kBookReasons; ++why)
            if (n[static_cast<size_t>(why)] != 0)
                line += std::string(" [") + FlowChecker::reasonName(why) + " " +
                        std::to_string(n[static_cast<size_t>(why)]) + "]";
        return line.empty() ? " none" : line;
    }
    static std::string apart(const char* name, const Finding& f) {
        std::string line =
            std::string("\n  ") + name + " (not failed): " + std::to_string(f.episodes);
        return f.episodes == 0 ? line : line + ", worst " + f.worstText;
    }

    std::string summary() const {
        char text[512];
        std::snprintf(
            text, sizeof text,
            "%d runs: %u touchdowns, %u liftoffs, %u stable crossings, %u go-arounds, %u broken "
            "off; at most %d of the flow (%d in the pool); closest in the air %.2f NM, to the "
            "player %.2f NM; too close by the player's move %u; longest free hold short %.0f s",
            runs, sum.touchdowns, sum.liftoffs, sum.stableCrossings, totals.goAroundCount(),
            totals.brokenOffCount(), sum.mostFlow, sum.mostPool, sum.worstAirNm,
            sum.closestPlayerNm, sum.passedInto, sum.longestHoldShortS);
        std::string why = "\n  go-arounds by reason:" + byReason(totals.goArounds) +
                          "\n  broken off by reason:" + byReason(totals.brokenOff);
        return text + why + apart("beside the runway", sum.besideRunway) +
               apart("entered late", sum.enteredLate);
    }
    static std::string line(int rule, const Row& r) {
        char head[160];
        std::snprintf(head, sizeof head, "%s: %u times in %u runs",
                      ruleName(static_cast<Rule>(rule)), r.episodes, r.runs);
        return std::string(head) + "\n  first " + r.first + "\n  worst " + r.worstText;
    }
};

}  // namespace fsim::traffic::accept

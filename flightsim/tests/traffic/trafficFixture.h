#pragma once
// A1: a made-up country for the traffic tests (about 80 airports on a jittered grid around 45 N,
// 122 W), scripted players, and a checker of the bubble's rules that runs after every tick. The
// checker works the rules out on its own, from the pool before and after the tick.

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <set>
#include <string>
#include <vector>

#include "core/FlatTerrain.h"
#include "core/Geo.h"
#include "core/NavDatabase.h"
#include "core/Paths.h"
#include "core/Units.h"
#include "traffic/TrafficSystem.h"

namespace fsim::traffic::test {

constexpr double kLat0Deg = 45.0, kLon0Deg = -122.0;
constexpr float kMagVarDeg = 15.0f;

inline const std::vector<TrafficType>& shippedTypes() {
    static const std::vector<TrafficType> types = [] {
        const Paths paths = Paths::resolve({});
        std::vector<TrafficType> t;
        std::string error;
        loadTrafficTypes(paths.asset("assets/traffic/types.ini"), paths.asset("assets/aircraft"), t,
                         error);
        return t;
    }();
    REQUIRE(!types.empty());
    return types;
}

inline int typeIndex(const char* id) {
    const int i = findTrafficType(shippedTypes(), id);
    REQUIRE(i >= 0);
    return i;
}

// East and north nautical miles from the middle of the country.
inline LatLon at(double eastNm, double northNm) {
    LatLon p;
    const double mPerDeg = kEarthRadiusM * kRadPerDeg;
    p.latDeg = kLat0Deg + nmToM(northNm) / mPerDeg;
    p.lonDeg = wrap180(kLon0Deg + nmToM(eastNm) / (mPerDeg * std::cos(degToRad(kLat0Deg))));
    return p;
}

inline double nmBetween(double lat1Deg, double lon1Deg, double lat2Deg, double lon2Deg) {
    return mToNm(greatCircleDistM(lat1Deg, lon1Deg, lat2Deg, lon2Deg));
}

// Both landing directions of one runway, centred on the airport.
inline void addRunway(Airport& a, double headingTrueDeg, float lengthFt, bool hard) {
    for (int end = 0; end < 2; ++end) {
        const double hdgDeg = wrap360(headingTrueDeg + 180.0 * end);
        Runway r;
        r.airportIdent = a.ident;
        r.ident = std::to_string(static_cast<int>(hdgDeg / 10.0));
        r.headingTrueDeg = static_cast<float>(hdgDeg);
        r.lengthFt = lengthFt;
        r.widthFt = hard ? 150.0f : 80.0f;
        r.hard = hard;
        const double halfM = 0.5 * ftToM(lengthFt);
        destinationPoint(a.latDeg, a.lonDeg, degToRad(hdgDeg + 180.0), halfM, r.thrLatDeg,
                         r.thrLonDeg);
        destinationPoint(a.latDeg, a.lonDeg, degToRad(hdgDeg), halfM, r.endLatDeg, r.endLonDeg);
        r.startLatDeg = r.thrLatDeg;
        r.startLonDeg = r.thrLonDeg;
        r.thrElevFt = r.endElevFt = a.elevFt;
        a.runways.push_back(r);
    }
}

class VectorNavDb : public NavDatabase {
public:
    std::vector<Airport> airports;

    void add(const std::string& ident, const LatLon& at, AirportType type = AirportType::Small) {
        Airport a;
        a.ident = ident;
        a.latDeg = at.latDeg;
        a.lonDeg = at.lonDeg;
        a.type = type;
        airports.push_back(a);
    }
    const Airport* findAirport(std::string_view ident) const override {
        for (const Airport& a : airports)
            if (a.ident == ident) return &a;
        return nullptr;
    }
    std::vector<const Airport*> nearestAirports(double, double, int, float) const override {
        return {};
    }
    std::vector<const Airport*> searchAirports(std::string_view, int) const override { return {}; }
    std::vector<const Navaid*> findNavaids(std::string_view) const override { return {}; }
    std::vector<Waypoint> findFixes(std::string_view) const override { return {}; }
    std::vector<const Airport*> airportsInBox(double south, double west, double north,
                                              double east) const override {
        std::vector<const Airport*> out;
        for (const Airport& a : airports)
            if (a.latDeg >= south && a.latDeg <= north && a.lonDeg >= west && a.lonDeg <= east)
                out.push_back(&a);
        return out;
    }
    float magVarDeg(double, double) const override { return kMagVarDeg; }
};

// 9 x 9 airports, 28 NM apart: grass strips, small paved fields and big ones with two runways.
inline VectorNavDb gridNavDb() {
    VectorNavDb db;
    TrafficRng rng(99);
    for (int i = 0; i < 9; ++i) {
        for (int j = 0; j < 9; ++j) {
            char ident[32];
            std::snprintf(ident, sizeof ident, "K%d%d", i, j);
            db.add(ident,
                   at(28.0 * (i - 4) + rng.uniform(-6, 6), 28.0 * (j - 4) + rng.uniform(-6, 6)));
            Airport& a = db.airports.back();
            const double hdgDeg = rng.uniform(0, 180);
            switch ((i + 2 * j) % 3) {
            case 0: addRunway(a, hdgDeg, 1900, false); break;
            case 1: addRunway(a, hdgDeg, 3500, true); break;
            default: addRunway(a, hdgDeg, 10000, true); addRunway(a, hdgDeg + 70, 10000, true);
            }
        }
    }
    return db;
}

// A player on a simple script.
struct Player {
    PlayerView view;
    double turnDegPerS = 0;
    double ceilingFt = 1e9;

    void step(double dtS = kTrafficTickS) {
        if (view.gsKt > 0) {
            destinationPoint(view.latDeg, view.lonDeg, view.trackTrueRad, ktToMps(view.gsKt) * dtS,
                             view.latDeg, view.lonDeg);
        }
        view.trackTrueRad =
            static_cast<float>(wrap2Pi(view.trackTrueRad + degToRad(turnDegPerS) * dtS));
        view.headingTrueRad = view.trackTrueRad;
        view.altMslFt += view.vsFpm / 60.0 * dtS;
        if (view.altMslFt >= ceilingFt) view.vsFpm = 0;
        view.altAglFt = static_cast<float>(view.altMslFt);
    }
};

inline Player flying(const LatLon& pos, double altFt, double gsKt, double trackDeg,
                     double vsFpm = 0) {
    Player p;
    p.view.latDeg = pos.latDeg;
    p.view.lonDeg = pos.lonDeg;
    p.view.altMslFt = altFt;
    p.view.altAglFt = static_cast<float>(altFt);
    p.view.gsKt = static_cast<float>(gsKt);
    p.view.vsFpm = static_cast<float>(vsFpm);
    p.view.trackTrueRad = p.view.headingTrueRad = static_cast<float>(degToRad(trackDeg));
    p.view.wingspanM = 11;
    return p;
}

// Standing in the middle of the first runway of an airport.
inline Player parkedAt(const Airport& a) {
    Player p = flying({a.latDeg, a.lonDeg}, a.elevFt, 0, a.runways.front().headingTrueDeg);
    p.view.onGround = true;
    p.view.altAglFt = 0;
    return p;
}

// 100 kt at 15 degrees of bank.
inline Player circling() {
    Player p = flying(at(3, -4), 3500, 100, 0);
    p.turnDegPerS = radToDeg(kStdGravityMps2 * std::tan(degToRad(15)) / ktToMps(100));
    return p;
}
inline Player crossing737() {
    return flying(at(-110, 2), 33000, 440, 90);
}
inline Player straightC172() {
    return flying(at(-10, -25), 3500, 100, 20);
}
inline Player climbingC172() {
    Player p = flying(at(10, -10), 1000, 90, 300, 700);
    p.ceilingFt = 9500;
    return p;
}

// Whether a position is on the last 8 NM of a runway the player is using. A shade inside the
// rule's own edges, which the system may measure a few metres differently.
inline bool onPlayersFinal(const VectorNavDb& db, const PlayerView& player, double latDeg,
                           double lonDeg, double altMslFt) {
    const LatLon pos{latDeg, lonDeg}, me{player.latDeg, player.lonDeg};
    for (const Airport& a : db.airports) {
        if (nmBetween(a.latDeg, a.lonDeg, me.latDeg, me.lonDeg) > 12) continue;
        for (const Runway& r : a.runways) {
            const LatLon thr{r.thrLatDeg, r.thrLonDeg}, end{r.endLatDeg, r.endLonDeg};
            const double lenM = greatCircleDistM(thr.latDeg, thr.lonDeg, end.latDeg, end.lonDeg);
            const double alongM = alongTrackM(me, thr, end);
            const double offM = std::fabs(crossTrackM(me, thr, end));
            const double tanGlide = std::tan(degToRad(3));
            bool uses = false;
            if (player.onGround) {
                uses = alongM >= -25 && alongM <= lenM + 25 && offM <= 0.5 * ftToM(r.widthFt) + 25;
            } else {
                const double off = wrapPi(player.trackTrueRad - degToRad(r.headingTrueDeg));
                uses =
                    std::fabs(off) < degToRad(29) && alongM > -nmToM(9.9) && alongM < lenM &&
                    offM < nmToM(0.99) &&
                    player.altMslFt < r.thrElevFt + mToFt(std::max(0.0, -alongM) * tanGlide) + 1990;
            }
            if (!uses) continue;
            const double s = alongTrackM(pos, thr, end);
            if (s > -nmToM(7.99) && s < lenM &&
                std::fabs(crossTrackM(pos, thr, end)) < nmToM(0.99) &&
                altMslFt < r.thrElevFt + mToFt(std::max(0.0, -s) * tanGlide) + 990)
                return true;
        }
    }
    return false;
}

// The rules of the bubble, checked after every tick and every reset.
class Rules {
public:
    Rules(const TrafficSystem& system, const VectorNavDb& db, const TerrainQuery& terrain)
        : system_(system), db_(db), terrain_(terrain) {}

    int broken = 0;
    std::string first;
    int created = 0, removed = 0;
    long ticks = 0, ticksWithin12 = 0, ticksAny = 0;
    std::set<std::uint32_t> passedWithin5;

    void afterReset(const PlayerView& player) {
        removals_.clear();
        for (int i = 0; i < kMaxTraffic; ++i) {
            const TrafficAircraft& a = system_.aircraft()[static_cast<size_t>(i)];
            if (a.active()) {
                ++created;
                check(a.id > lastId_, "an id came back", a);
                check(nm(a.cur, player) >= 2.0 || a.placed, "within 2 NM after a jump", a);
                check(std::fabs(a.cur.altMslFt - player.altMslFt) >= 999.9 || a.placed,
                      "within 1000 ft after a jump", a);
                if (!a.placed) checkNew(a, player);
            }
        }
        remember();
    }

    void afterTick(const PlayerView& player, double simTimeS) {
        ++ticks;
        int enroute = 0;
        bool near = false;
        for (int i = 0; i < kMaxTraffic; ++i) {
            const TrafficAircraft& a = system_.aircraft()[static_cast<size_t>(i)];
            const TrafficAircraft& was = before_[static_cast<size_t>(i)];
            if (was.active() && a.id != was.id) checkRemoved(was, player, simTimeS);
        }
        for (int i = 0; i < kMaxTraffic; ++i) {
            const TrafficAircraft& a = system_.aircraft()[static_cast<size_t>(i)];
            const TrafficAircraft& was = before_[static_cast<size_t>(i)];
            if (!a.active()) continue;
            const double d = nm(a.cur, player);
            near = near || d <= 12;
            if (d <= 5) passedWithin5.insert(a.id);
            if (!a.placed && a.state == TrafficState::Enroute) ++enroute;
            if (a.id == was.id) {
                checkMoved(was, a);
            } else {
                ++created;
                check(a.id > lastId_, "an id came back", a);
                check(d >= 8.0 && d <= 12.1, "created outside the ring", a);
                checkView(a, player);
                checkNew(a, player);
                for (const Removal& r : removals_)
                    check(simTimeS - r.simTimeS > 120 ||
                              nmBetween(r.latDeg, r.lonDeg, a.cur.latDeg, a.cur.lonDeg) > 2.95,
                          "created where one had just left", a);
            }
            check(a.placed || d <= 15.0 || simTimeS < a.pinnedUntilS, "stayed past 15 NM", a);
        }
        check(system_.count() <= system_.poolLimit(), "pool over its limit", {});
        check(enroute <= system_.enrouteLimit(), "too much enroute traffic", {});
        ticksWithin12 += near ? 1 : 0;
        ticksAny += system_.count() > 0 ? 1 : 0;
        remember();
    }

private:
    struct Removal {
        double latDeg, lonDeg, simTimeS;
    };

    void check(bool ok, const char* what, const TrafficAircraft& a) {
        if (ok) return;
        if (broken++ == 0) {
            char text[200];
            std::snprintf(text, sizeof text, "%s: id %u at %.5f %.5f %.0f ft, tick %ld", what, a.id,
                          a.cur.latDeg, a.cur.lonDeg, a.cur.altMslFt, ticks);
            first = text;
        }
    }
    static double nm(const TrafficPose& p, const PlayerView& player) {
        return nmBetween(p.latDeg, p.lonDeg, player.latDeg, player.lonDeg);
    }
    void checkRemoved(const TrafficAircraft& was, const PlayerView& player, double simTimeS) {
        ++removed;
        removals_.push_back({was.cur.latDeg, was.cur.lonDeg, simTimeS});
        removals_.erase(
            std::remove_if(removals_.begin(), removals_.end(),
                           [simTimeS](const Removal& r) { return simTimeS - r.simTimeS > 120; }),
            removals_.end());
        if (was.placed) return;  // its time is up, wherever it is
        check(nm(was.cur, lastPlayer_) > 5.0, "removed within 5 NM", was);
        check(simTimeS >= was.pinnedUntilS, "removed while pinned", was);
        check(nm(was.cur, player) > 14.9, "removed within 15 NM", was);
    }
    void checkMoved(const TrafficAircraft& was, const TrafficAircraft& a) {
        const double movedM =
            greatCircleDistM(was.cur.latDeg, was.cur.lonDeg, a.cur.latDeg, a.cur.lonDeg);
        const double gsKt = std::max(was.cur.gsKt, a.cur.gsKt);
        check(movedM <= ktToMps(gsKt) * kTrafficTickS + 1.0, "position jumped", a);
        // Nor does it stop: an enroute path never runs out.
        if (!a.placed && a.state == TrafficState::Enroute)
            check(movedM >= ktToMps(std::min(was.cur.gsKt, a.cur.gsKt)) * kTrafficTickS - 1.0,
                  "stopped", a);
        const TrafficType& t = system_.type(a.typeIndex);
        const double riseFt = a.cur.altMslFt - was.cur.altMslFt;
        check(riseFt <= t.climbFpm / 600.0 + 0.01 && riseFt >= -t.descentFpm / 600.0 - 0.01,
              "height changed too fast", a);
        check(a.prev.latDeg == was.cur.latDeg && a.prev.altMslFt == was.cur.altMslFt,
              "prev is not the last pose", a);
    }
    void checkView(const TrafficAircraft& a, const PlayerView& player) {
        const double brgRad =
            initialBearingTrueRad(player.latDeg, player.lonDeg, a.cur.latDeg, a.cur.lonDeg);
        if (std::fabs(wrapPi(brgRad - player.headingTrueRad)) > degToRad(50)) return;
        const double slantM =
            std::hypot(nmToM(nm(a.cur, player)), ftToM(a.cur.altMslFt - player.altMslFt));
        const double widthPx = system_.type(a.typeIndex).wingspanM / slantM * kViewPxPerRad;
        check(widthPx < 1.0, "appeared in view", a);
    }
    // Height for the direction, over the terrain, off the player's final, on a route that passes
    // the player, and not next to another aircraft.
    void checkNew(const TrafficAircraft& a, const PlayerView& player) {
        const LatLon pos{a.cur.latDeg, a.cur.lonDeg};
        LatLon onward;
        destinationPoint(pos.latDeg, pos.lonDeg, a.cur.trackTrueRad, nmToM(100), onward.latDeg,
                         onward.lonDeg);
        // 0.1 NM: the path's first track is in its flat frame.
        check(std::fabs(crossTrackM({player.latDeg, player.lonDeg}, pos, onward)) <= nmToM(10.1),
              "route does not pass the player", a);
        for (const TrafficAircraft& b : system_.aircraft())
            check(!b.active() || b.id == a.id ||
                      std::fabs(b.cur.altMslFt - a.cur.altMslFt) >= 999 ||
                      nmBetween(b.cur.latDeg, b.cur.lonDeg, pos.latDeg, pos.lonDeg) >= 2.95,
                  "created next to another", a);
        const TrafficType& t = system_.type(a.typeIndex);
        const double altFt = a.cur.altMslFt;
        const double magDeg = wrap360(radToDeg(a.cur.trackTrueRad) - kMagVarDeg);
        const double vfrFt = t.jet() ? 0 : 500;
        const double level = (altFt - vfrFt) / 1000.0;
        check(std::fabs(level - std::round(level)) < 1e-3, "not a cruising level", a);
        const bool odd = std::lround(level) % 2 == 1;
        if (std::fabs(magDeg - 180) > 1 && magDeg > 1 && magDeg < 359)
            check(odd == (magDeg < 180), "wrong level for the direction", a);
        check(t.jet() ? altFt > 10000 && altFt <= 41000 : altFt < 10000, "class at that height", a);
        check(altFt <= t.cruiseAltFt + 4000, "above what the type flies", a);
        check(std::fabs(altFt - player.altMslFt) >= 999.9, "within 1000 ft of the player", a);
        check(std::fabs(altFt - player.altMslFt) <= 6000.1, "far from the player's height", a);
        for (int s = 0; s <= 30; ++s) {
            double latDeg = 0, lonDeg = 0;
            destinationPoint(a.cur.latDeg, a.cur.lonDeg, a.cur.trackTrueRad, nmToM(s), latDeg,
                             lonDeg);
            check(altFt >= mToFt(terrain_.elevationM(latDeg, lonDeg)) + 1999.9,
                  "low over terrain ahead", a);
        }
        check(!onPlayersFinal(db_, player, a.cur.latDeg, a.cur.lonDeg, altFt),
              "on the player's final", a);
    }
    void remember() {
        for (int i = 0; i < kMaxTraffic; ++i) {
            before_[static_cast<size_t>(i)] = system_.aircraft()[static_cast<size_t>(i)];
            lastId_ = std::max(lastId_, before_[static_cast<size_t>(i)].id);
        }
    }

public:
    // The player of the tick before, for "was it pinned then".
    void sawPlayer(const PlayerView& p) { lastPlayer_ = p; }

private:
    const TrafficSystem& system_;
    const VectorNavDb& db_;
    const TerrainQuery& terrain_;
    std::array<TrafficAircraft, kMaxTraffic> before_{};
    std::uint32_t lastId_ = 0;
    std::vector<Removal> removals_;
    PlayerView lastPlayer_;
};

inline TrafficOptions normalOptions(TrafficDensity density = TrafficDensity::Normal) {
    TrafficOptions o;
    o.density = density;
    return o;
}

// Ticks a system with a scripted player, checking the rules.
struct Flight {
    TrafficSystem& system;
    Rules& rules;
    Player& player;
    double simTimeS = 0;
    long tick = 0;

    void reset(std::uint32_t seed) {
        system.reset(player.view, seed, simTimeS);
        rules.sawPlayer(player.view);
        rules.afterReset(player.view);
    }
    void run(double durationS) {
        const long last = tick + std::lround(durationS / kTrafficTickS);
        while (tick < last) {
            rules.sawPlayer(player.view);
            player.step();
            simTimeS = static_cast<double>(++tick) * kTrafficTickS;
            system.tick(player.view, simTimeS);
            rules.afterTick(player.view, simTimeS);
        }
    }
};

}  // namespace fsim::traffic::test

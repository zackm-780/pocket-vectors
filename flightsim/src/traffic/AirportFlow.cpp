// Who appears, lands, takes off, goes around and leaves. One record per aircraft (the slot of the
// pool), one per airport. All of an aircraft's plans are made whole before it is committed to them,
// and at most one is made per tick.

#include "traffic/AirportFlow.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <string_view>

#include "core/Geo.h"
#include "core/Log.h"
#include "core/Units.h"
#include "traffic/AirportOps.h"
#include "traffic/FlowPaths.h"

namespace fsim::traffic {
namespace {

// Airports (TRAFFIC.md sections 5 and 7; start values).
constexpr double kActiveNm = 15, kDestinationNm = 25, kActiveAglFt = 10000;
constexpr double kNearerNm = 2;  // before another airport takes over
constexpr double kLookS = 5, kRunwayS = 120, kRunwayRetryS = 10, kForcedS = 600;
constexpr double kLargeTarget = 5, kTowerTarget = 3, kStripTarget = 1;
constexpr float kStripFt = 1800;
constexpr float kPatternVisM = 4828, kPatternCeilingFt = 1000;  // 3 miles
constexpr float kJetsAtLarge = 3, kLightAtLarge = 0.3f;
// New aircraft.
constexpr double kAppearMinNm = 8, kAppearMaxNm = 12, kShortestFinalNm = 3;
constexpr double kKeptFinalNm = 8, kResetFinalNm = 5, kResetClearNm = 2, kResetClearFt = 1000;
constexpr double kMakeMinS = 20, kMakeMaxS = 60, kRetryS = 2;
constexpr double kPlayerClearM = 150, kStoppedClearM = 60, kPlayerSpotM = 100;
constexpr double kPlanSlackS = 15;  // on top of the book's numbers, for a plan
constexpr double kDepartureGapS = 120;
constexpr double kPlayerTrackS = 90, kOtherTrackS = 420;
// For a plan from the runway: by the time it is off, a slower player ahead is where it is caught.
constexpr double kPlayerAheadS = 240;
constexpr int kNewTurnTries = 3;  // refused this often, a departure turns out another way
// The player on the takeoff roll: the speed and climb to expect, and how fast it gets there.
constexpr double kTakeoffKt = 65, kTakeoffFpm = 600, kTakeoffKtps = 3;
// Approaches.
constexpr double kDecisionFt = 300, kBreakOffFt = 500, kLandsFt = 100, kWatchFt = 400;
constexpr double kNoLastsS = 2, kSlowFromNm = 4, kLongestFinalNm = 8;
constexpr double kOffNm = 2, kOffM = 100, kOffFt = 100;  // given way: go around
constexpr double kOffNearNm = 0.5, kOffNearM = 5, kOffNearFt = 30;
constexpr double kPlayerStaysS = 60, kPlayerEntersS = 30;
constexpr double kAheadS = 30;    // how far along its path a turn is looked for
constexpr double kPullOutS = 10;  // a player this short of a pavement is pulling onto it
constexpr double kBesideM = 250;  // of the centerline: the player is watching from there
constexpr float kRejectVr = 0.6f;
// Leftovers.
constexpr double kUnseenNm = 1.5, kSeenS = 90, kHoldS = 480;
constexpr double kWayStepM = 20;   // how closely a way on the ground is looked along
constexpr double kWayLookM = 150;  // of a taxiing one, ahead of it
constexpr std::uint32_t kWayTicks = 5;
constexpr double kStaleS = 5;  // of a hold, after which a plan is not to be trusted
// Stopped beside the runway and on the way to it, at a target up to kSmallTarget and above it.
constexpr int kSmallTarget = 3, kMaxLeftovers = 2, kMaxLeftoversBusy = 4;
constexpr double kGoneFt = 6000;  // ahead of a follower, airborne (RunwayBook)
constexpr double kTakeoffGapS = 60, kHeavyGapS = 120;
constexpr float kHeavySpanM = 40;

constexpr int kPhases = static_cast<int>(FlowPhase::TaxiingBack) + 1;
constexpr int kClear = 4;  // room(): as far apart as a plan has to be
struct Margin {
    double nm, ft;
};
constexpr Margin kMargins[kClear] = {{0.1, 100}, {0.3, 300}, {0.5, 500}, {kPlanSepNm, kPlanSepFt}};

const char* reasonName(BookReason r) {
    static constexpr const char* kNames[kBookReasons] = {
        "no reason",      "player on the runway", "player arriving",
        "player waiting", "player taking off",    "runway occupied",
        "arrival close",  "too close behind",     "gave way to the player"};
    return kNames[static_cast<int>(r)];
}

double slowKt(const TrafficType& t) {  // the slowest an arrival is asked to fly
    return std::max<double>(t.minKt, 1.2 * t.vrefKt);
}

double nmFrom(const PlayerView& player, double latDeg, double lonDeg) {
    return mToNm(greatCircleDistM(player.latDeg, player.lonDeg, latDeg, lonDeg));
}

bool conflicts(const FieldRunways& runways, int a, int b) {
    return a >= 0 && b >= 0 && runways.conflict(a, b);
}

// Seconds from the threshold to the end of an air path that ends at a flare.
double pastThresholdS(const AirPath& a, const TrafficType& t) {
    return (a.path.lengthM() - a.thrM) / ktToMps(std::max<double>(t.vrefKt, 40));
}

struct Landing {  // what follows an air path that ends at a flare
    SurfaceMove move;
    double etaS = 0;  // over the threshold
    double occS = 0;  // from there to off the runway
};

struct Plane : FlowAircraft {
    int typeIndex = 0;
    double sinceS = 0;  // in this phase
    TrafficPose pose;   // as driven
    // In the air: the path being flown, or the departure to come. land: what follows it.
    AirPath path;
    double distM = 0, limitKt = 0;
    Landing land;
    bool circuit = false;  // a pattern or a go-around
    // On the runway.
    SurfaceMove move, takeoff;  // takeoff: planned behind a line-up or a touch and go
    double moveS = 0;
    bool halted = false;  // taxiing back: somebody is in the way
    double heldS = 0;     // lining up: how long it has waited for somebody in the way
    double fromM = 0;     // of the line-up
    int side = 1;         // of the line-up
    bool touchAndGo = false, rejected = false;
    double turnDeg = 0;
    // The next circuit, planned on the downwind or behind a takeoff, with its place in the book.
    AirPath next;
    Landing nextLand;
    std::uint32_t nextId = 0;
    int lapTries = 0;
    // The entry of its takeoff, until the book has no more use for it.
    std::uint32_t depId = 0;
    double depSinceS = 0;
    // The book said no, or it is turning away.
    double noSinceS = -1;
    bool away = false;
    int tries = 0, best = -1, bestRoom = -1;
    int refused = 0;  // departure paths that were not clear
    FlightTrack track, nextTrack;
};

struct Field : FlowField {
    FieldRunways runways;
    PlayerIntent intent;
    RunwayBook book;
    double runwayS = 0, makeS = 0;  // when to look again
    int closed = -1;                // the runway the player started on
    double stillS = 0;
};

enum class Away { Side, OtherSide, Out, OtherOut, Ahead };  // the ways to turn away, best first

}  // namespace

struct AirportFlow::Impl {
    TrafficDensity density = TrafficDensity::Off;
    FlowConditions cond;
    const NavDatabase* nav = nullptr;
    const TerrainQuery* terrain = nullptr;
    const Airport* requested = nullptr;  // runway_flow
    int requestedRunway = -1, requestedArrivals = 0;

    std::array<Field, kMaxFlowFields> fields{};
    std::array<Plane, kMaxTraffic> planes{};
    FlowTotals totals;
    TrafficRng rng;
    std::uint32_t seed = 0, ticks = 0;
    double lookS = 0, forcedUntilS = 0;
    const Airport* primary = nullptr;
    bool planned = false;  // this tick has made its one plan
    AirPath scratch;
    FlightTrack probe, line;

    // Of the running call.
    TrafficSystem* sys = nullptr;
    const FlowInputs* in = nullptr;
    double now = 0;

    const PlayerView& player() const { return in->player; }
    Field& fieldOf(const Plane& p) { return fields[static_cast<std::size_t>(p.field)]; }
    FlowSite site(const Field& f, int runway, int typeIndex) const {
        return {&f.runways, runway, &sys->type(typeIndex), terrain, cond.surface};
    }
    FlowSite site(const Plane& p) { return site(fieldOf(p), p.runway, p.typeIndex); }
    double aglFt(const Plane& p) {
        return p.pose.altMslFt - fieldOf(p).runways[p.runway].thrElevFt;
    }
    bool patternAllowed() const {
        return cond.visibilityM >= kPatternVisM &&
               (cond.ceilingFt < 0 || cond.ceilingFt >= kPatternCeilingFt);
    }

    // ---- the player -----------------------------------------------------------------------------

    // On the pavement of this runway or one that conflicts with it, now or aheadS from now.
    bool playerOnPavement(const Field& f, int runway, double aheadS = 0) const {
        if (!player().onGround) return false;
        double latDeg = player().latDeg, lonDeg = player().lonDeg;
        destinationPoint(latDeg, lonDeg, player().trackTrueRad, ktToMps(player().gsKt) * aheadS,
                         latDeg, lonDeg);
        for (int i = 0; i < f.runways.count(); ++i) {
            if (!f.runways.conflict(runway, i)) continue;
            const RunwayEnd& r = f.runways[i];
            const RunwayPos p = f.runways.position(i, latDeg, lonDeg);
            if (p.alongM > r.startM - 10 && p.alongM < r.endM + 10 &&
                std::fabs(p.rightM) < r.halfWidthM + 10)
                return true;
        }
        return false;
    }
    // On it so long that it may well stay.
    bool playerStays(const Field& f, int runway) const {
        const PlayerSeen& s = f.intent.seen();
        return (s.doing == PlayerDoing::OnRunway || s.doing == PlayerDoing::Departing) &&
               conflicts(f.runways, runway, s.runway) && now - s.sinceS >= kPlayerStaysS;
    }
    bool oncoming(const Field& f, int runway) const {
        const PlayerSeen& s = f.intent.seen();
        return s.doing == PlayerDoing::Arriving && f.runways[runway].opposite == s.runway;
    }
    // Where the ground is in view: near, and not behind.
    bool unseen(const TrafficPose& p) const {
        const double brgRad =
            initialBearingTrueRad(player().latDeg, player().lonDeg, p.latDeg, p.lonDeg);
        return nmFrom(player(), p.latDeg, p.lonDeg) > kUnseenNm ||
               std::fabs(wrapPi(brgRad - player().headingTrueRad)) > kPi / 2;
    }
    // The side of the runway away from the player, or else from a parallel runway.
    int awaySide(const Field& f, int runway) const {
        const RunwayPos p = f.runways.position(runway, player().latDeg, player().lonDeg);
        if (std::hypot(p.alongM, p.rightM) < nmToM(3) && std::fabs(p.rightM) > 30)
            return p.rightM > 0 ? -1 : 1;
        for (int i = 0; i < f.runways.count(); ++i) {
            if (f.runways.conflict(runway, i)) continue;
            const RunwayEnd& r = f.runways[i];
            const double offRad = wrapPi(r.courseTrueRad - f.runways[runway].courseTrueRad);
            if (std::fabs(std::sin(offRad)) > std::sin(degToRad(15))) continue;
            const LatLon mid = f.runways.at(i, 0.5 * r.endM, 0);
            return f.runways.position(runway, mid.latDeg, mid.lonDeg).rightM > 0 ? -1 : 1;
        }
        const Airport& a = *f.airport;
        return rightTraffic(a, a.runways[static_cast<std::size_t>(runway)].ident) ? 1 : -1;
    }

    // The runway the player is on the takeoff roll of, nullptr otherwise.
    const RunwayEnd* takingOff() const {
        if (!player().onGround) return nullptr;
        for (const Field& f : fields) {
            const PlayerSeen& s = f.intent.seen();
            if (f.airport && s.doing == PlayerDoing::Departing) return &f.runways[s.runway];
        }
        return nullptr;
    }
    // Whether the player takes off or flies within 1 NM of there.
    bool playerFlyingBy(const TrafficPose& at) const {
        return (!player().onGround || takingOff()) &&
               greatCircleDistM(player().latDeg, player().lonDeg, at.latDeg, at.lonDeg) < nmToM(1);
    }
    // awaySide, but next to a player who flies: the side of the player's track it is on, so as not
    // to cross it. In line with it: the right, which is where giving way takes it too.
    int turnSide(const Field& f, int runway, const TrafficPose& from) const {
        if (!playerFlyingBy(from)) return awaySide(f, runway);
        const RunwayEnd* roll = takingOff();
        const double trackRad = roll ? roll->courseTrueRad : player().trackTrueRad;
        const double brgRad =
            initialBearingTrueRad(player().latDeg, player().lonDeg, from.latDeg, from.lonDeg);
        const double rightM =
            greatCircleDistM(player().latDeg, player().lonDeg, from.latDeg, from.lonDeg) *
            std::sin(wrapPi(brgRad - trackRad));
        return rightM < -30 ? -1 : 1;
    }

    // ---- records and the book -------------------------------------------------------------------

    void drop(Plane& p) {
        RunwayBook& book = fieldOf(p).book;
        for (const std::uint32_t key : {p.bookId, p.nextId, p.depId})
            if (key != 0) book.remove(key);
        p = Plane{};
    }
    void remove(Plane& p) {
        sys->removeDriven(p.id, now);
        drop(p);
    }
    void sweep() {
        for (int i = 0; i < kMaxTraffic; ++i) {
            Plane& p = planes[static_cast<std::size_t>(i)];
            if (p.id != 0 && sys->slotOf(p.id) != i) drop(p);
        }
    }
    std::uint32_t freeKey(Plane& p) {
        for (const std::uint32_t key : {p.id, p.id | kLapBit})
            if (key != p.bookId && key != p.nextId && key != p.depId && !fieldOf(p).book.find(key))
                return key;
        return 0;
    }
    BookEntry entry(int runway, int typeIndex, std::uint32_t id, RunwayRole role) const {
        BookEntry e;
        e.id = id;
        e.runway = runway;
        e.role = role;
        e.sinceS = now;
        e.heavy = sys->type(typeIndex).wingspanM > kHeavySpanM;
        return e;
    }
    BookEntry finalEntry(int runway, int typeIndex, std::uint32_t id, const Landing& l,
                         double toGoM) const {
        BookEntry e = entry(runway, typeIndex, id, RunwayRole::Final);
        e.etaS = l.etaS;
        e.clearS = l.etaS + l.occS;
        e.distNm = mToNm(std::max(0.0, toGoM));
        return e;
    }
    BookEntry finalEntry(const Plane& p, std::uint32_t id, const Landing& l, double toGoM) const {
        return finalEntry(p.runway, p.typeIndex, id, l, toGoM);
    }
    // A takeoff on the runway, or one that conflicts, too short a time ago to follow it.
    bool tookOffJustNow(const Plane& p) {
        const Field& f = fieldOf(p);
        for (const Plane& q : planes) {
            if (q.id == 0 || &q == &p || q.field != p.field) continue;
            for (const std::uint32_t key : {q.bookId, q.depId}) {
                const BookEntry* e = key ? f.book.find(key) : nullptr;
                if (e && e->role == RunwayRole::Departing &&
                    f.runways.conflict(p.runway, e->runway) &&
                    now - e->sinceS < (e->heavy ? kHeavyGapS : kTakeoffGapS))
                    return true;
            }
        }
        return false;
    }
    // From liftoff at liftM until far enough ahead to be out of a follower's way.
    double goneS(const Field& f, int runway, double liftM, double gsKt) const {
        const RunwayEnd& r = f.runways[runway];
        const double needM = std::min(ftToM(kGoneFt), r.endM - r.startM);
        return std::max(0.0, needM - (liftM - r.startM)) / ktToMps(std::max(gsKt, 40.0));
    }
    double takeoffS(const Plane& p, const SurfaceMove& m) {
        return m.durationS +
               goneS(fieldOf(p), p.runway, m.alongM(m.durationS), mpsToKt(m.at(m.durationS).vMps));
    }
    double aheadFt(const Plane& p) {
        const Field& f = fieldOf(p);
        const RunwayPos at = f.runways.position(p.runway, p.pose.latDeg, p.pose.lonDeg);
        return mToFt(at.alongM - f.runways[p.runway].startM);
    }

    // The book's entries, from what the aircraft is doing.
    void record(Plane& p) {
        Field& f = fieldOf(p);
        if (p.depId != 0) {
            if (const BookEntry* d = f.book.find(p.depId)) {
                BookEntry e = *d;
                e.airborne = true;
                e.aheadFt = std::max(e.aheadFt, aheadFt(p));
                f.book.observe(e);
            } else {
                p.depId = 0;
            }
        }
        if (p.nextId != 0) f.book.observe(finalEntry(p, p.nextId, p.nextLand, nmToM(99)));
        if (p.bookId == 0) return;
        const double leftS = p.move.durationS - p.moveS;
        BookEntry e = entry(p.runway, p.typeIndex, p.bookId, RunwayRole::OnRunway);
        e.sinceS = p.sinceS;
        switch (p.phase) {
        case FlowPhase::Approach: e = finalEntry(p, p.bookId, p.land, p.path.thrM - p.distM); break;
        case FlowPhase::Landing:
            e.etaS = p.land.etaS;
            e.clearS = p.laps > 0 && p.nextId != 0
                           ? now + std::max(0.0, p.move.brakeS - p.moveS) + takeoffS(p, p.takeoff)
                           : std::max(now + 5, p.land.etaS + p.land.occS);
            break;
        case FlowPhase::Vacating: {
            const Field& at = f;
            const RunwayPos pos = at.runways.position(p.runway, p.pose.latDeg, p.pose.lonDeg);
            const double clearM =
                at.runways[p.runway].halfWidthM + 0.5 * sys->type(p.typeIndex).wingspanM + 5;
            if (std::fabs(pos.rightM) > clearM) {
                f.book.remove(p.bookId);
                p.bookId = 0;
                return;
            }
            e.etaS = p.land.etaS;
            e.clearS = now + leftS;
            break;
        }
        case FlowPhase::HoldShort: e.role = RunwayRole::HoldShort; break;
        case FlowPhase::LiningUp:
            // Held before it reached the runway, it is one that holds short until it asks again.
            if (p.heldS > 0 && offPavement(p)) e.role = RunwayRole::HoldShort;
            e.clearS = now + leftS + takeoffS(p, p.takeoff);
            break;
        case FlowPhase::Rolling:
            if (p.rejected) {
                e.clearS = now + leftS + 60;
                break;
            }
            e.role = RunwayRole::Departing;
            e.aheadFt = aheadFt(p);
            e.clearS = now + takeoffS(p, p.move) - p.moveS;
            break;
        default: return;
        }
        f.book.observe(e);
    }

    // The one place where the phase, the pool's state and the book change together.
    void enter(Plane& p, FlowPhase phase) {
        p.phase = phase;
        p.sinceS = now;
        TrafficState state = TrafficState::Departure;
        if (phase == FlowPhase::Approach || phase == FlowPhase::Landing ||
            (phase == FlowPhase::Rolling && p.touchAndGo))
            state = p.circuit ? TrafficState::Pattern : TrafficState::Arrival;
        if (phase == FlowPhase::Vacating || phase == FlowPhase::Stopped ||
            phase == FlowPhase::TaxiingBack)
            state = TrafficState::Taxi;
        sys->setState(p.id, state, now);
        if ((phase == FlowPhase::Stopped || phase == FlowPhase::Outbound) && p.bookId != 0) {
            fieldOf(p).book.remove(p.bookId);
            p.bookId = 0;
        }
        record(p);
    }
    void begin(Plane& p, const SurfaceMove& m, FlowPhase phase) {
        p.move = m;
        p.moveS = 0;
        enter(p, phase);
    }

    // ---- planning -------------------------------------------------------------------------------

    TrafficPose poseOn(const FlowSite& s, const AirPath& a, double distM) const {
        TrafficPose p = a.path.sample(distM);
        const double upFt = p.altMslFt - (*s.runways)[s.runway].thrElevFt;
        p.gearDown = !s.type->retractableGear || upFt < 1000;
        return p;
    }
    int spots(const Field& f, const Plane* self, std::array<Spot, kMaxTraffic + 1>& out) const {
        int n = 0;
        if (player().onGround)
            out[static_cast<std::size_t>(n++)] = {{player().latDeg, player().lonDeg}, kPlayerSpotM};
        for (const Plane& q : planes) {
            if (q.id == 0 || &q == self || &fields[static_cast<std::size_t>(q.field)] != &f)
                continue;
            TrafficPose at = q.pose;
            if (q.phase == FlowPhase::Vacating)
                at = q.move.pose(site(f, q.runway, q.typeIndex), q.move.durationS);
            else if (q.phase != FlowPhase::Stopped && q.phase != FlowPhase::HoldShort &&
                     q.phase != FlowPhase::TaxiingBack)
                continue;
            out[static_cast<std::size_t>(n++)] = {{at.latDeg, at.lonDeg}, kStoppedClearM};
        }
        return n;
    }
    // One who watches from beside the runway keeps the view and the way back: not that side.
    int exitSide(const Field& f, int runway) const {
        if (!player().onGround) return 0;
        const RunwayPos p = f.runways.position(runway, player().latDeg, player().lonDeg);
        const RunwayEnd& r = f.runways[runway];
        if (p.alongM < r.startM || p.alongM > r.endM || std::fabs(p.rightM) > kBesideM) return 0;
        return p.rightM > 0 ? -1 : 1;
    }
    // The landing, the exit and the times behind an air path flown from distM at startS. False when
    // the type can't land off it or finds no place to leave the runway.
    bool landing(const FlowSite& s, const Field& f, const AirPath& a, double distM, double startS,
                 double limitKt, double gsKt, const Plane* self, Landing& out) const {
        if (!landingMove(s, a.path.sample(a.path.lengthM()), out.move)) return false;
        std::array<Spot, kMaxTraffic + 1> taken;
        const double endM = out.move.alongM(out.move.durationS);
        const ExitPlan exit =
            chooseExit(s, endM, taken.data(), spots(f, self, taken), exitSide(f, s.runway));
        if (!exit.free) return false;
        out.etaS = startS + secondsToGo(a.path, distM, a.thrM, limitKt, gsKt);
        out.occS = pastThresholdS(a, *s.type) + out.move.durationS +
                   vacateMove(s, endM, exit.rollOnM, exit.side).durationS;
        return true;
    }
    // Whether the book has room for a planned landing, a little early or late too (frontS early).
    bool slot(const Field& f, const BookEntry& e, double frontS = kPlanSlackS) const {
        for (const double offS : {0.0, -frontS, kPlanSlackS}) {
            BookEntry at = e;
            at.etaS += offS;
            at.clearS += offS;
            if (!f.book.slotFree(at, now).yes) return false;
        }
        return true;
    }
    // While somebody waits to depart, a new plan to land leaves a gap for that in front of it.
    double frontS(const Field& f, int runway, const Plane* self) const {
        for (const Plane& p : planes)
            if (p.id != 0 && &p != self && &fields[static_cast<std::size_t>(p.field)] == &f &&
                (p.phase == FlowPhase::HoldShort || p.phase == FlowPhase::TaxiingBack ||
                 (p.phase == FlowPhase::LiningUp && p.heldS > kStaleS)) &&
                f.runways.conflict(p.runway, runway))
                return kDepartureGapS;
        return kPlanSlackS;
    }
    // How clear of everybody else a track stays: kClear when as clear as a plan has to be. playerS:
    // how far along its line the player in the air is looked for.
    int room(const FlightTrack& t, const Plane* self, double playerS = kPlayerTrackS) {
        int best = kClear;
        const auto against = [&](const FlightTrack& other) {
            while (best > 0) {
                const Margin& m = kMargins[best - 1];
                if (tracksClear(t, other, now, m.nm, m.ft)) break;
                --best;
            }
        };
        for (int i = 0; i < kMaxTraffic; ++i) {
            const TrafficAircraft& a = sys->aircraft()[static_cast<std::size_t>(i)];
            const Plane& q = planes[static_cast<std::size_t>(i)];
            if (!a.active() || &q == self) continue;
            if (q.id == 0) {
                if (a.cur.onGround) continue;
                line.straight(a.cur, now, kOtherTrackS);
                against(line);
                continue;
            }
            if (q.phase == FlowPhase::Approach || q.phase == FlowPhase::Outbound ||
                ((q.phase == FlowPhase::LiningUp || q.phase == FlowPhase::Rolling) && !q.rejected))
                against(q.track);
            if (q.nextId != 0) against(q.nextTrack);
        }
        if (player().onGround) {
            if (takingOff()) against(playerLine());
        } else {
            against(playerLine(playerS));
            // So far ahead, one who climbs now may well have levelled off.
            if (playerS > kPlayerTrackS && player().vsFpm > 0) against(playerLine(playerS, true));
        }
        return best;
    }
    // Where the player is going if nothing changes; from the takeoff roll, up the runway and off.
    const FlightTrack& playerLine(double durationS = kPlayerTrackS, bool level = false) {
        TrafficPose p;
        p.latDeg = player().latDeg;
        p.lonDeg = player().lonDeg;
        p.altMslFt = player().altMslFt;
        p.gsKt = player().gsKt;
        p.vsFpm = level ? 0 : player().vsFpm;
        p.trackTrueRad = player().trackTrueRad;
        const RunwayEnd* roll = takingOff();
        if (roll) {  // as if it had been climbing all along; the fixes below the field are put on it
            const double liftS = std::max(0.0, kTakeoffKt - player().gsKt) / kTakeoffKtps;
            p.gsKt = std::max(p.gsKt, static_cast<float>(kTakeoffKt));
            p.vsFpm = static_cast<float>(kTakeoffFpm);
            p.altMslFt -= kTakeoffFpm / 60 * liftS;
            p.trackTrueRad = static_cast<float>(roll->courseTrueRad);
        }
        line.straight(p, now, durationS);
        for (int i = 0; roll && i < line.count; ++i) {
            float& altFt = line.fixes[static_cast<std::size_t>(i)].altFt;
            altFt = std::max(altFt, static_cast<float>(player().altMslFt));
        }
        return line;
    }
    // Round again while the player climbs out alongside: it must not turn across them.
    bool wouldCross(const Plane& p) {
        return p.goArounds > 0 && playerFlyingBy(p.pose) &&
               !tracksClear(p.track, playerLine(), now, kMargins[1].nm, kMargins[1].ft);
    }
    void retrack(Plane& p) {
        p.track.followPath(p.path.path, p.distM, now, now, p.limitKt, p.pose.gsKt);
    }
    void dropNext(Plane& p) {
        if (p.nextId != 0) fieldOf(p).book.remove(p.nextId);
        p.nextId = 0;
        p.lapTries = 0;
    }

    // A circuit from a liftoff liftM along the runway at liftS, with its landing and its slot.
    bool planCircuit(Plane& p, double liftM, double liftS, double finalNm,
                     double playerS = kPlayerTrackS) {
        Field& f = fieldOf(p);
        const FlowSite s = site(p);
        Landing l;
        if (!patternPath(s, liftM, finalNm, 0, scratch) ||
            !landing(s, f, scratch, 0, liftS, 0, 0, &p, l))
            return false;
        const std::uint32_t key = freeKey(p);
        const BookEntry e = finalEntry(p, key, l, nmToM(99));
        if (key == 0 || !slot(f, e, frontS(f, s.runway, &p))) return false;
        probe.followPath(scratch.path, 0, liftS, now);
        if (room(probe, &p, playerS) < kClear || !f.book.add(e)) return false;
        p.next = scratch;
        p.nextLand = l;
        p.nextId = key;
        p.nextTrack = probe;
        return true;
    }
    // On the downwind of a lap with more to come: the next one, or this landing is a full stop.
    void planLap(Plane& p) {
        if (p.laps <= 0 || p.nextId != 0 || p.path.baseM <= 0 || planned ||
            p.distM < p.path.baseM - nmToM(1.5))
            return;
        planned = true;
        const SurfaceMove& land = p.land.move;
        const double fromM = land.alongM(land.brakeS);
        if (p.distM < p.path.baseM && patternAllowed() && fieldOf(p).active &&
            takeoffMove(site(p), fromM, land.at(land.brakeS).vMps, p.takeoff)) {
            const double liftS = p.land.etaS + pastThresholdS(p.path, sys->type(p.typeIndex)) +
                                 land.brakeS + p.takeoff.durationS;
            if (planCircuit(p, p.takeoff.alongM(p.takeoff.durationS), liftS, 1.5 * p.lapTries))
                return;
            if (++p.lapTries < 3) return;  // a longer final next tick
        }
        p.laps = 0;
    }

    // ---- turning away ---------------------------------------------------------------------------

    void away(Plane& p, BookReason why) {
        p.away = true;
        p.tries = 0;
        p.best = p.bestRoom = -1;
        if (aglFt(p) >= kBreakOffFt) {
            ++totals.brokenOff[static_cast<std::size_t>(why)];
            return;
        }
        ++p.goArounds;
        ++totals.goArounds[static_cast<std::size_t>(why)];
        const int i = sys->slotOf(p.id);
        LOG_INFO("traffic: %s goes around at %s (%s)",
                 sys->aircraft()[static_cast<std::size_t>(i)].callSign,
                 fieldOf(p).airport->ident.c_str(), reasonName(why));
    }
    // Where it really is, which is not on its path while it gives way.
    TrafficPose whereNow(const Plane& p) const {
        const int i = sys->slotOf(p.id);
        return sys->givingWay(i) ? sys->aircraft()[static_cast<std::size_t>(i)].cur : p.pose;
    }
    // Onto the path in scratch, whose track is in probe: round again to a landing, or away.
    void turnOnto(Plane& p, TrafficPose from, const Landing* round) {
        sys->takeOffset(p.id, from);
        p.pose = from;
        p.away = false;
        p.noSinceS = -1;
        p.path = scratch;
        p.distM = p.limitKt = 0;
        p.track = probe;
        dropNext(p);
        if (round) {
            p.land = *round;
            p.circuit = true;
            enter(p, FlowPhase::Approach);
        } else {
            p.laps = 0;
            enter(p, FlowPhase::Outbound);
        }
    }
    // The last resort, which is always there: straight ahead and up, whatever the ground does.
    void climbAway(Plane& p) {
        const TrafficPose from = whereNow(p);
        if (!breakOffPath(site(p), from, 0, scratch)) return;
        probe.followPath(scratch.path, 0, now, now, 0, from.gsKt);
        turnOnto(p, from, nullptr);
    }
    // One way per tick: the first that is clear, after the last one the roomiest.
    void turnAway(Plane& p) {
        planned = true;
        Field& f = fieldOf(p);
        const FlowSite s = site(p);
        const bool again = p.goArounds < 2 && !playerStays(f, p.runway) && !oncoming(f, p.runway) &&
                           patternAllowed() && f.active;
        const int ways = again ? 5 : 3;
        const bool last = p.tries >= ways;
        if (last && p.best < 0) return climbAway(p);
        const Away way = static_cast<Away>(last ? p.best : p.tries + 5 - ways);
        const TrafficPose from = whereNow(p);
        const int side = way == Away::Ahead ? 0
                                            : turnSide(f, p.runway, from) *
                                                  (way == Away::Side || way == Away::Out ? 1 : -1);
        const bool round = way == Away::Side || way == Away::OtherSide;
        Landing l;
        const bool ok = round ? goAroundPath(s, from, side, scratch) &&
                                    landing(s, f, scratch, 0, now, 0, from.gsKt, &p, l) &&
                                    slot(f, finalEntry(p, p.bookId, l, scratch.thrM))
                              : breakOffPath(s, from, side, scratch);
        int clear = -1;
        if (ok) {
            probe.followPath(scratch.path, 0, now, now, 0, from.gsKt);
            clear = room(probe, &p);
        }
        if (!ok || (!last && clear < kClear)) {
            if (last) return climbAway(p);  // it could be flown a moment ago
            if (clear > p.bestRoom) {
                p.bestRoom = clear;
                p.best = static_cast<int>(way);
            }
            ++p.tries;
            return;
        }
        turnOnto(p, from, round ? &l : nullptr);
    }

    // ---- approaches -----------------------------------------------------------------------------

    bool slow(Plane& p, double needS) {
        const TrafficType& t = sys->type(p.typeIndex);
        const double limitKt = slowKt(t);
        if (p.limitKt > 0 || p.path.path.iasKtAt(p.distM) <= limitKt + 1) return false;
        Landing l = p.land;
        l.etaS = now + secondsToGo(p.path.path, p.distM, p.path.thrM, limitKt, p.pose.gsKt);
        // Slower is somewhere else at any time: no less clear of the others than it was.
        probe.followPath(p.path.path, p.distM, now, now, limitKt, p.pose.gsKt);
        if (l.etaS - p.land.etaS < needS || room(probe, &p) < room(p.track, &p) ||
            !fieldOf(p).book.update(finalEntry(p, p.bookId, l, p.path.thrM - p.distM)))
            return false;
        p.limitKt = limitKt;
        p.land = l;
        p.track = probe;
        return true;
    }
    // A longer downwind.
    bool extend(Plane& p, double needS) {
        if (p.path.baseM <= 0 || p.distM > p.path.baseM - 300) return false;
        const double finalNm =
            mToNm(p.path.thrM - p.path.finalM + 0.5 * needS * ktToMps(p.pose.gsKt));
        if (finalNm > kLongestFinalNm) return false;
        planned = true;
        Field& f = fieldOf(p);
        const FlowSite s = site(p);
        Landing l;
        if (!extendPath(s, p.pose, finalNm, scratch) ||
            !landing(s, f, scratch, 0, now, p.limitKt, p.pose.gsKt, &p, l) ||
            l.etaS < p.land.etaS + needS - 5)
            return false;
        const BookEntry e = finalEntry(p, p.bookId, l, scratch.thrM);
        probe.followPath(scratch.path, 0, now, now, p.limitKt, p.pose.gsKt);
        if (!slot(f, e) || room(probe, &p) < kClear || !f.book.update(e)) return false;
        p.path = scratch;
        p.distM = 0;
        p.land = l;
        p.track = probe;
        dropNext(p);
        return true;
    }
    // Something on the runway that will not be off it in time.
    bool blocked(const Plane& p) {
        const Field& f = fieldOf(p);
        for (const Plane& q : planes) {
            if (q.id == 0 || &q == &p || q.field != p.field) continue;
            for (const std::uint32_t key : {q.bookId, q.depId}) {
                const BookEntry* e = key ? f.book.find(key) : nullptr;
                if (e && (e->role == RunwayRole::OnRunway || e->role == RunwayRole::Departing) &&
                    !(e->airborne && e->aheadFt > kGoneFt) && e->clearS > p.land.etaS &&
                    f.runways.conflict(p.runway, e->runway))
                    return true;
            }
        }
        return false;
    }
    void judge(Plane& p) {
        Field& f = fieldOf(p);
        const double upFt = aglFt(p), toGoM = p.path.thrM - p.distM;
        const bool down = toGoM <= 0 || upFt < kLandsFt;
        const bool playerAhead =
            playerOnPavement(f, p.runway) &&
            f.runways.position(p.runway, player().latDeg, player().lonDeg).alongM >
                f.runways.position(p.runway, p.pose.latDeg, p.pose.lonDeg).alongM;
        if (down && !playerAhead) return;
        if (wouldCross(p)) return away(p, BookReason::PlayerNear);
        BookAnswer a = f.book.mayLand(p.bookId, now);
        if (down) a = {false, BookReason::PlayerOnRunway, 0};
        if (!a.yes && a.why == BookReason::Gap) {
            if (upFt <= kDecisionFt && blocked(p)) {
                a.why = BookReason::Occupied;
            } else {
                slow(p, 0);
                a.yes = true;
            }
        }
        if (a.yes) {
            p.noSinceS = -1;
            return;
        }
        if (p.noSinceS < 0) p.noSinceS = now;
        if (upFt <= kDecisionFt) return away(p, a.why);
        if (now - p.noSinceS < kNoLastsS) return;
        if (upFt < kBreakOffFt) {  // only the runway: it may clear
            if (a.why == BookReason::PlayerArriving) away(p, a.why);
            return;
        }
        const bool stays = playerStays(f, p.runway);
        if (!stays) {
            const double needS = a.notBeforeS - p.land.etaS;
            if (needS > 0 && toGoM > nmToM(kSlowFromNm) && slow(p, needS)) return;
            if (planned) return;
            if (needS > 0 && extend(p, needS)) return;
            if (a.why != BookReason::PlayerArriving && a.why != BookReason::PlayerWaiting) return;
        }
        away(p, a.why);
    }
    // A3 has moved it too far from its path to land from there.
    void watchOffset(Plane& p) {
        const int i = sys->slotOf(p.id);
        const double toGoNm = mToNm(p.path.thrM - p.distM);
        if (!sys->givingWay(i) || toGoNm > kOffNm) return;
        const TrafficPose& cur = sys->aircraft()[static_cast<std::size_t>(i)].cur;
        const bool near = toGoNm < kOffNearNm;
        if (greatCircleDistM(cur.latDeg, cur.lonDeg, p.pose.latDeg, p.pose.lonDeg) <=
                (near ? kOffNearM : kOffM) &&
            std::fabs(cur.altMslFt - p.pose.altMslFt) <= (near ? kOffNearFt : kOffFt))
            return;
        away(p, BookReason::PlayerNear);
    }

    // ---- motion ---------------------------------------------------------------------------------

    void vacate(Plane& p, double fromM) {
        const Field& f = fieldOf(p);
        const FlowSite s = site(p);
        std::array<Spot, kMaxTraffic + 1> taken;
        ExitPlan exit =
            chooseExit(s, fromM, taken.data(), spots(f, &p, taken), exitSide(f, p.runway));
        if (!exit.free)  // nowhere is: at the far end
            exit.rollOnM = std::max(0.0, f.runways[p.runway].endM - fromM -
                                             std::max(15.0, 0.5 * s.type->wingspanM));
        p.side = exit.side;
        begin(p, vacateMove(s, fromM, exit.rollOnM, exit.side), FlowPhase::Vacating);
    }
    // Whether the next circuit of a touch and go, flown from now, still keeps clear.
    bool lapStillClear(const Plane& p) {
        if (oncoming(fieldOf(p), p.runway)) return false;
        probe.followPath(p.next.path, 0, now + p.takeoff.durationS, now);
        return room(probe, &p) == kClear;
    }
    void liftoff(Plane& p) {
        p.depId = p.bookId;
        p.bookId = 0;
        if (!p.touchAndGo) ++totals.takeoffs;
        p.distM = p.limitKt = 0;
        if (p.nextId == 0) {
            p.laps = 0;
            return enter(p, FlowPhase::Outbound);
        }
        p.path = p.next;
        p.land = p.nextLand;
        p.land.etaS = now + secondsToGo(p.path.path, 0, p.path.thrM);
        p.track = p.nextTrack;
        p.bookId = p.nextId;
        p.nextId = 0;
        p.lapTries = 0;
        p.circuit = true;
        enter(p, FlowPhase::Approach);
    }
    void advance(Plane& p) {
        const FlowSite s = site(p);
        const double wasS = p.moveS;
        switch (p.phase) {
        case FlowPhase::Approach:
            if (!p.away) watchOffset(p);
            p.pose = flyPath(s, p.path.path, p.distM, p.pose, p.limitKt);
            if (p.distM >= p.path.path.lengthM()) {
                if (p.away) return climbAway(p);  // told no: it never lands
                SurfaceMove m;
                begin(p, landingMove(s, p.pose, m) ? m : p.land.move, FlowPhase::Landing);
            }
            return;
        case FlowPhase::Outbound: p.pose = flyPath(s, p.path.path, p.distM, p.pose); return;
        case FlowPhase::Stopped:
        case FlowPhase::HoldShort: return;
        case FlowPhase::LiningUp:
            if (playerBlocksLineUp(p)) {
                p.heldS += kTrafficTickS;
                if (p.nextId != 0) p.nextLand.etaS += kTrafficTickS;
                p.pose.gsKt = 0;
                return;
            }
            // Its plan is old by now: it asks again like one that waits, once a second.
            if (p.heldS > kStaleS && !(tickOfSecond(p) && askAgain(p))) {
                p.pose.gsKt = 0;
                return;
            }
            p.heldS = 0;
            break;
        case FlowPhase::TaxiingBack:
            // Looked at twice a second, each in its own tick: 4 m at taxi speed.
            if ((ticks + static_cast<std::uint32_t>(&p - planes.data())) % kWayTicks == 0)
                p.halted = !wayClear(p, p.move, p.moveS, kWayLookM);
            if (p.halted) {
                p.pose.gsKt = 0;
                return;
            }
            break;
        default: break;
        }
        p.moveS += kTrafficTickS;
        p.pose = p.move.pose(s, p.moveS);
        const bool done = p.moveS >= p.move.durationS;
        if (p.phase == FlowPhase::TaxiingBack) {
            if (!done) return;
            p.bookId = freeKey(p);
            p.turnDeg = 45.0 * (rng.index(5) - 2);
            enter(p, FlowPhase::HoldShort);
        } else if (p.phase == FlowPhase::Landing) {
            // The circuit was planned on the downwind: before it goes, it is looked at again.
            if (p.nextId != 0 && p.moveS >= p.move.brakeS &&
                (tookOffJustNow(p) || !lapStillClear(p))) {
                dropNext(p);
                p.laps = 0;
                ++totals.landings;
            }
            const bool goes = p.laps > 0 && p.nextId != 0;
            if (!goes && wasS < p.move.touchdownS && p.moveS >= p.move.touchdownS)
                ++totals.landings;
            if (goes && p.moveS >= p.move.brakeS) {
                --p.laps;
                ++totals.touchAndGoes;
                p.touchAndGo = true;
                begin(p, p.takeoff, FlowPhase::Rolling);
            } else if (done) {
                vacate(p, p.move.alongM(p.move.durationS));
            }
        } else if (p.phase == FlowPhase::Vacating) {
            if (done) enter(p, FlowPhase::Stopped);
        } else if (p.phase == FlowPhase::LiningUp) {
            if (done) {
                p.touchAndGo = false;
                begin(p, p.takeoff, FlowPhase::Rolling);
            }
        } else if (!p.rejected && !p.touchAndGo &&
                   p.move.at(p.moveS).vMps < kRejectVr * ktToMps(s.type->vrKt) &&
                   playerOnPavement(fieldOf(p), p.runway)) {
            ++totals.rejected;
            p.rejected = true;
            dropNext(p);
            p.laps = 0;
            const SurfaceMove::At at = p.move.at(p.moveS);
            begin(p, brakeMove(s, at.xM, at.vMps), FlowPhase::Rolling);
        } else if (done) {
            if (p.rejected)
                vacate(p, p.move.alongM(p.move.durationS));
            else
                liftoff(p);
        }
    }

    // ---- waiting and leaving --------------------------------------------------------------------

    bool offPavement(const Plane& p) {
        const double clearM =
            fieldOf(p).runways[p.runway].halfWidthM + 0.5 * sys->type(p.typeIndex).wingspanM + 5;
        return std::fabs(p.move.at(p.moveS).yM) > clearM;
    }
    bool tickOfSecond(const Plane& p) const {
        return (ticks + static_cast<std::uint32_t>(&p - planes.data())) % 10 == 0;
    }
    // The departure path from a liftoff at liftM and liftS, left in scratch and probe: false when it
    // is not clear.
    bool clearDeparture(Plane& p, double liftM, double liftS, double playerS) {
        if (!departurePath(site(p), liftM, p.turnDeg, magVarDeg(fieldOf(p)), scratch)) return false;
        probe.followPath(scratch.path, 0, liftS, now);
        if (room(probe, &p, playerS) == kClear) return true;
        if (++p.refused >= kNewTurnTries) {
            p.refused = 0;
            p.turnDeg = p.turnDeg >= 90 ? -90 : p.turnDeg + 45;
        }
        return false;
    }
    // After a hold on the way to the runway: may it still go, and what way out is there now?
    bool askAgain(Plane& p) {
        if (planned) return false;
        planned = true;
        Field& f = fieldOf(p);
        const double leftS = p.move.durationS - p.moveS;
        const double rollS = leftS + takeoffS(p, p.takeoff);
        BookEntry e = entry(p.runway, p.typeIndex, p.bookId, RunwayRole::OnRunway);
        e.clearS = now + rollS;
        if (!f.book.mayTakeOff(e, now, rollS + kPlanSlackS).yes) return false;
        const double liftM = p.takeoff.alongM(p.takeoff.durationS);
        const double liftS = now + leftS + p.takeoff.durationS;
        // One already on the runway has to get off it: no looking far ahead there.
        const double playerS = offPavement(p) ? kPlayerAheadS : kPlayerTrackS;
        if (p.nextId != 0) {  // the circuit again, or none
            dropNext(p);
            if (!planCircuit(p, liftM, liftS, 0, playerS)) p.laps = 0;
        }
        if (p.nextId == 0) {
            p.laps = 0;
            if (!clearDeparture(p, liftM, liftS, playerS)) return false;
            p.path = scratch;
            p.track = probe;
        }
        return true;
    }

    // Onto the runway from where it waits, when the book, the plan and the others allow.
    void lineUp(Plane& p) {
        Field& f = fieldOf(p);
        const FlowSite s = site(p);
        const SurfaceMove lu = lineUpMove(s, p.fromM, p.side);
        const SurfaceMove::At on = lu.at(lu.durationS);
        SurfaceMove roll;
        // Not while the player is taxiing onto it.
        if (planned || (player().gsKt > 2 && playerOnPavement(f, p.runway, kPlayerEntersS)) ||
            !takeoffMove(s, on.xM, on.vMps, roll))
            return;
        const std::uint32_t key = p.bookId ? p.bookId : freeKey(p);
        BookEntry e = entry(p.runway, p.typeIndex, key, RunwayRole::OnRunway);
        const double rollS = lu.durationS + takeoffS(p, roll);
        e.clearS = now + rollS;
        if (key == 0 || !f.book.mayTakeOff(e, now, rollS + kPlanSlackS).yes) return;
        planned = true;
        const double liftM = roll.alongM(roll.durationS);
        const double liftS = now + lu.durationS + roll.durationS;
        p.bookId = key;
        bool circuit = !s.type->jet() && f.active && patternAllowed() && rng.uniform() < 0.35;
        circuit = circuit && planCircuit(p, liftM, liftS, 0, kPlayerAheadS);
        if (!circuit && !clearDeparture(p, liftM, liftS, kPlayerAheadS)) return;
        if (!(f.book.find(key) ? f.book.update(e) : f.book.add(e))) return dropNext(p);
        if (!circuit) {
            p.path = scratch;
            p.track = probe;
        }
        p.laps = circuit ? 1 + rng.index(4) : 0;
        p.takeoff = roll;
        p.heldS = 0;
        begin(p, lu, FlowPhase::LiningUp);
    }
    double magVarDeg(const Field& f) const {
        return nav->magVarDeg(f.airport->latDeg, f.airport->lonDeg);
    }
    void leave(Plane& p) {
        const int i = sys->slotOf(p.id);
        const TrafficAircraft& a = sys->aircraft()[static_cast<std::size_t>(i)];
        const bool end = p.distM >= p.path.path.lengthM();
        if (nmFrom(player(), p.pose.latDeg, p.pose.lonDeg) > kRemoveNm &&
            !sys->pinned(a, player(), now))
            return remove(p);
        const TrafficType& t = sys->type(p.typeIndex);
        const bool seen = wouldBeSeen(a.cur, t.wingspanM, player());
        const bool upToSpeed = aglFt(p) > 1000 && p.path.path.iasKtAt(p.distM) >= t.cruiseKt - 2;
        if (end || (upToSpeed && !seen)) {
            const double cruiseFt = std::max<double>(p.path.cruiseAltFt, p.pose.altMslFt);
            if (sys->joinEnroute(p.id, cruiseFt, now)) return drop(p);
        }
        if (!end) return;
        if (!seen) return remove(p);
        // In view with nowhere to go: on and away.
        const int side = rng.index(2) ? 1 : -1;
        if (planned) return;
        const FlowSite s = site(p);
        for (const int way : {side, -side, 0}) {  // the first that is clear, or straight ahead
            if (!breakOffPath(s, p.pose, way, scratch)) continue;
            probe.followPath(scratch.path, 0, now, now, 0, p.pose.gsKt);
            if (way != 0 && room(probe, &p) < kClear) continue;
            planned = true;
            p.path = scratch;
            p.distM = 0;
            p.track = probe;
            return;
        }
    }
    // ---- back to the hold short point ------------------------------------------------------------

    // Whether nobody stands on the next aheadM of a way from fromS.
    bool wayClear(const Plane& p, const SurfaceMove& m, double fromS, double aheadM) {
        const Field& f = fieldOf(p);
        std::array<Spot, kMaxTraffic + 1> taken;
        const int n = spots(f, &p, taken);
        std::array<RunwayPos, kMaxTraffic + 1> on;  // the way's own frame: no spherical sums
        for (std::size_t i = 0; i < static_cast<std::size_t>(n); ++i)
            on[i] = f.runways.position(p.runway, taken[i].at.latDeg, taken[i].at.lonDeg);
        const double toM = std::min(m.lengthM, m.at(fromS).sM + aheadM);
        for (double d = m.at(fromS).sM;; d += kWayStepM) {
            const SurfaceMove::At at = m.along(std::min(d, toM));
            for (std::size_t i = 0; i < static_cast<std::size_t>(n); ++i)
                if (std::hypot(at.xM - on[i].alongM, at.yM - on[i].rightM) < taken[i].clearM)
                    return false;
            if (d >= toM) return true;
        }
    }
    // Whether a way stays off the other runways: they don't move, so this is asked once.
    bool offRunways(const Plane& p, const SurfaceMove& m) {
        const Field& f = fieldOf(p);
        for (double d = 0;; d += kWayStepM) {
            const SurfaceMove::At at = m.along(std::min(d, m.lengthM));
            const LatLon where = f.runways.at(p.runway, at.xM, at.yM);
            for (int i = 0; i < f.runways.count(); ++i) {
                if (i == p.runway || i == f.runways[p.runway].opposite) continue;
                const RunwayEnd& r = f.runways[i];
                const RunwayPos on = f.runways.position(i, where.latDeg, where.lonDeg);
                if (on.alongM > r.startM - kStoppedClearM && on.alongM < r.endM + kStoppedClearM &&
                    std::fabs(on.rightM) < r.halfWidthM + kStoppedClearM)
                    return false;
            }
            if (d >= m.lengthM) return true;
        }
    }
    // From where it stopped to the hold short point, when it can take off from there and the whole
    // way is free. The point is its own while it is on the way.
    void taxiBack(Plane& p) {
        const Field& f = fieldOf(p);
        const FlowSite s = site(p);
        const double holdM = f.runways[p.runway].startM + 2;
        const double atM = f.runways.position(p.runway, p.pose.latDeg, p.pose.lonDeg).alongM;
        const SurfaceMove lu = lineUpMove(s, holdM, p.side);
        SurfaceMove roll;
        if (!takeoffMove(s, lu.alongM(lu.durationS), lu.endMps, roll)) return;
        const SurfaceMove back = taxiBackMove(s, atM, p.side, holdM);
        if (atM - holdM < 2 * back.radiusM || !offRunways(p, back) ||
            !wayClear(p, back, 0, back.lengthM))
            return;
        for (const Plane& q : planes)
            if (q.id != 0 && q.field == p.field && q.runway == p.runway && q.side == p.side &&
                (q.phase == FlowPhase::LiningUp || q.phase == FlowPhase::TaxiingBack))
                return;
        p.fromM = holdM;
        p.rejected = p.halted = false;
        begin(p, back, FlowPhase::TaxiingBack);
    }

    // The runway in use, or a parallel one that arrivals are sent to instead of it.
    static bool inUse(const Field& f, int runway) {
        const double offRad =
            wrapPi(f.runways[runway].courseTrueRad - f.runways[f.runway].courseTrueRad);
        return runway == f.runway ||
               (!f.runways.conflict(f.runway, runway) && std::fabs(offRad) < degToRad(15));
    }
    // Lining up, and the player is in the way: on what is left of it, or (while it is still off
    // the runway) on or about to be on a pavement near where it goes.
    bool playerBlocksLineUp(const Plane& p) {
        if (!player().onGround) return false;
        const Field& f = fieldOf(p);
        const RunwayEnd& r = f.runways[p.runway];
        const auto playerM = [&](double atS) {
            const SurfaceMove::At at = p.move.at(atS);
            const LatLon w = f.runways.at(p.runway, at.xM, at.yM);
            return greatCircleDistM(w.latDeg, w.lonDeg, player().latDeg, player().lonDeg);
        };
        const bool off = std::fabs(p.move.at(p.moveS).yM) > r.halfWidthM + 10;
        if (off && playerM(p.move.durationS) < nmToM(0.3) &&
            playerOnPavement(f, p.runway, kPullOutS))
            return true;
        for (double atS = p.moveS;; atS += 2) {
            const double s = std::min(atS, p.move.durationS);
            if (playerM(s) < kStoppedClearM) return true;
            if (s >= p.move.durationS) return false;
        }
    }
    // Once a second for those that wait or leave.
    void wait(Plane& p) {
        if (p.phase == FlowPhase::Outbound) return leave(p);
        const Field& f = fieldOf(p);
        if (p.phase == FlowPhase::Stopped) {
            if (unseen(p.pose)) return remove(p);
            if (now - p.sinceS >= kSeenS && f.active && inUse(f, p.runway)) taxiBack(p);
            return;
        }
        if (p.phase == FlowPhase::TaxiingBack && p.pose.gsKt == 0 && p.moveS > 0 && unseen(p.pose))
            return remove(p);  // held up where nobody sees it
        if (p.phase != FlowPhase::HoldShort) return;
        if ((!f.active || !inUse(f, p.runway) || now - p.sinceS > kHoldS) && unseen(p.pose))
            return remove(p);
        lineUp(p);
    }

    // ---- new aircraft ---------------------------------------------------------------------------

    // Types the runway takes; at a large airport mostly jets.
    int pickType(const Airport& a, int runway) {
        const Runway& r = a.runways[static_cast<std::size_t>(runway)];
        const auto weight = [&](int i) {
            const TrafficType& t = sys->type(i);
            if (r.lengthFt < t.minRunwayFt || (t.hardRunwayOnly && !r.hard)) return 0.0f;
            const bool large = a.type == AirportType::Large;
            return t.weight * (!large ? 1.0f : t.jet() ? kJetsAtLarge : kLightAtLarge);
        };
        double sum = 0;
        for (int i = 0; i < sys->typeCount(); ++i) sum += weight(i);
        double pick = rng.uniform(0, sum);
        for (int i = 0; i < sys->typeCount(); ++i) {
            pick -= weight(i);
            if (pick < 0) return i;
        }
        return -1;
    }
    Plane* create(Field& f, int runway, int typeIndex, TrafficState state,
                  const TrafficPose& pose) {
        if (sys->count() >= sys->poolLimit()) {  // room is only made for an arrival
            if (state != TrafficState::Arrival && state != TrafficState::Pattern) return nullptr;
            if (!sys->makeRoom(player(), now)) return nullptr;
            sweep();
        }
        const std::uint32_t id = sys->addDriven(state, typeIndex, pose, now);
        if (id == 0) return nullptr;
        Plane& p = planes[static_cast<std::size_t>(sys->slotOf(id))];
        p = Plane{};
        p.id = p.bookId = id;
        p.field = static_cast<int>(&f - fields.data());
        p.runway = runway;
        p.typeIndex = typeIndex;
        p.pose = pose;
        p.sinceS = now;
        return &p;
    }
    // Where along the path in scratch a new arrival may appear: far enough, unseen, and off the
    // final the player is using.
    double appearM(const Field& f, int runway, float wingspanM) const {
        const bool players = conflicts(f.runways, runway, f.intent.seen().runway);
        for (double d = 0; d <= scratch.thrM - nmToM(kShortestFinalNm); d += nmToM(0.5)) {
            if (players && scratch.thrM - d < nmToM(kKeptFinalNm)) break;
            const TrafficPose p = scratch.path.sample(d);
            const double awayNm = nmFrom(player(), p.latDeg, p.lonDeg);
            if (awayNm >= kAppearMinNm && awayNm <= kAppearMaxNm &&
                !wouldBeSeen(p, wingspanM, player()))
                return d;
        }
        return -1;
    }
    bool resetClear(const TrafficPose& p) const {
        return nmFrom(player(), p.latDeg, p.lonDeg) >= kResetClearNm ||
               std::fabs(p.altMslFt - player().altMslFt) >= kResetClearFt;
    }
    // The runway for a new arrival: the one in use, or a parallel one when that is taken.
    int arrivalRunway(const Field& f) const {
        const auto taken = [&](int r) {
            return conflicts(f.runways, r, f.closed) || playerStays(f, r);
        };
        if (!taken(f.runway)) return f.runway;
        for (int i = 0; i < f.runways.count(); ++i) {
            const double offRad =
                wrapPi(f.runways[i].courseTrueRad - f.runways[f.runway].courseTrueRad);
            if (!f.runways.conflict(f.runway, i) && std::fabs(offRad) < degToRad(15) && !taken(i))
                return i;
        }
        return -1;
    }
    // resetNm > 0: at a reset, that far out on a straight final. ofType: -1 for any.
    // No join across the final of a parallel runway: from the other side, or else straight in.
    static int joinSide(const Field& f, int runway, int side) {
        const RunwayEnd& r = f.runways[runway];
        bool left = false, right = false;
        for (int i = 0; i < f.runways.count(); ++i) {
            const RunwayEnd& other = f.runways[i];
            if (i == runway ||
                std::fabs(wrapPi(other.courseTrueRad - r.courseTrueRad)) > degToRad(15))
                continue;
            const LatLon at = f.runways.at(i, other.startM, 0);
            const double rightM = f.runways.position(runway, at.latDeg, at.lonDeg).rightM;
            left = left || rightM < -r.halfWidthM;
            right = right || rightM > r.halfWidthM;
        }
        if ((side < 0 && left) || (side > 0 && right)) side = -side;
        return (side < 0 && left) || (side > 0 && right) ? 0 : side;
    }
    bool arrival(Field& f, double resetNm, int ofType = -1) {
        const int runway = arrivalRunway(f);
        const int typeIndex = runway < 0 ? -1 : ofType >= 0 ? ofType : pickType(*f.airport, runway);
        if (typeIndex < 0) return false;
        const TrafficType& t = sys->type(typeIndex);
        const FlowSite s = site(f, runway, typeIndex);
        const bool circuit = resetNm <= 0 && !t.jet() && patternAllowed() &&
                             !hasTower(*f.airport) && rng.uniform() < 0.6;
        const int laps = circuit && rng.uniform() < 0.8 ? 2 + rng.index(4) : 0;
        const int join = resetNm > 0 ? 0 : joinSide(f, runway, rng.index(3) - 1);
        if (!(circuit
                  ? entryPath(s, rng.uniform(9, 12), scratch)
                  : finalPath(s, resetNm > 0 ? resetNm + 1 : rng.uniform(10, 14), join, scratch)))
            return false;
        const double distM =
            resetNm > 0 ? scratch.thrM - nmToM(resetNm) : appearM(f, runway, t.wingspanM);
        if (distM < 0) return false;
        const TrafficPose pose = poseOn(s, scratch, distM);
        if (resetNm > 0 &&
            (!resetClear(pose) ||
             (resetNm < kResetFinalNm && conflicts(f.runways, runway, f.intent.seen().runway))))
            return false;
        const double gapS = frontS(f, runway, nullptr);
        Landing l;
        double limitKt = 0;
        while (true) {  // too early for a slot: once more, slowed
            const double gsKt = limitKt > 0 ? pose.gsKt : 0;  // fast still when it appears
            if (!landing(s, f, scratch, distM, now, limitKt, gsKt, nullptr, l)) return false;
            if (slot(f, finalEntry(runway, typeIndex, 0, l, scratch.thrM - distM), gapS)) break;
            if (limitKt > 0 || circuit) return false;
            limitKt = slowKt(t);
        }
        probe.followPath(scratch.path, distM, now, now, limitKt, pose.gsKt);
        if (room(probe, nullptr) < kClear) return false;
        Plane* p = create(f, runway, typeIndex,
                          circuit ? TrafficState::Pattern : TrafficState::Arrival, pose);
        if (!p) return false;
        p->path = scratch;
        p->distM = distM;
        p->limitKt = limitKt;
        p->land = l;
        p->track = probe;
        p->circuit = circuit;
        p->laps = laps;
        record(*p);
        return true;
    }
    // At the hold short point, with a way out worked out.
    bool departure(Field& f, bool atReset) {
        const int runway = f.runway;
        const int typeIndex = pickType(*f.airport, runway);
        if (typeIndex < 0 || conflicts(f.runways, runway, f.closed)) return false;
        const FlowSite s = site(f, runway, typeIndex);
        const int side = apronSide(f.runways, runway);
        const double fromM = f.runways[runway].startM + 2;
        const SurfaceMove lu = lineUpMove(s, fromM, side);
        const TrafficPose hold = lu.pose(s, 0);
        if (nmFrom(player(), hold.latDeg, hold.lonDeg) < mToNm(kPlayerClearM) ||
            (!atReset && !unseen(hold)))
            return false;
        for (const Plane& q : planes)
            if (q.id != 0 && q.phase != FlowPhase::Approach && q.phase != FlowPhase::Outbound &&
                greatCircleDistM(q.pose.latDeg, q.pose.lonDeg, hold.latDeg, hold.lonDeg) <
                    kStoppedClearM)
                return false;
        const double turnDeg = 45.0 * (rng.index(5) - 2);
        SurfaceMove roll;
        if (!takeoffMove(s, lu.alongM(lu.durationS), lu.at(lu.durationS).vMps, roll) ||
            !departurePath(s, roll.alongM(roll.durationS), turnDeg, magVarDeg(f), scratch))
            return false;
        Plane* p = create(f, runway, typeIndex, TrafficState::Departure, hold);
        if (!p) return false;
        p->fromM = fromM;
        p->side = side;
        p->turnDeg = turnDeg;
        p->path = scratch;
        enter(*p, FlowPhase::HoldShort);
        return true;
    }
    // At a reset: one that has just taken off.
    bool climbOut(Field& f) {
        const int typeIndex = pickType(*f.airport, f.runway);
        if (typeIndex < 0) return false;
        const FlowSite s = site(f, f.runway, typeIndex);
        SurfaceMove roll;
        if (!takeoffMove(s, 0, 0, roll) ||
            !departurePath(s, roll.alongM(roll.durationS), 45.0 * (rng.index(5) - 2), magVarDeg(f),
                           scratch))
            return false;
        const double distM = nmToM(2);
        const TrafficPose pose = poseOn(s, scratch, distM);
        probe.followPath(scratch.path, distM, now, now);
        if (!resetClear(pose) || room(probe, nullptr) < kClear) return false;
        Plane* p = create(f, f.runway, typeIndex, TrafficState::Departure, pose);
        if (!p) return false;
        p->bookId = 0;
        p->phase = FlowPhase::Outbound;
        p->path = scratch;
        p->distM = distM;
        p->track = probe;
        return true;
    }
    // At a reset: one that has landed and left the runway.
    bool parked(Field& f) {
        const int typeIndex = pickType(*f.airport, f.runway);
        if (typeIndex < 0) return false;
        const FlowSite s = site(f, f.runway, typeIndex);
        const double fromM = 0.5 * f.runways[f.runway].endM;
        std::array<Spot, kMaxTraffic + 1> taken;
        const ExitPlan exit =
            chooseExit(s, fromM, taken.data(), spots(f, nullptr, taken), exitSide(f, f.runway));
        const SurfaceMove m = vacateMove(s, fromM, exit.rollOnM, exit.side);
        const TrafficPose pose = m.pose(s, m.durationS);
        if (!exit.free) return false;
        Plane* p = create(f, f.runway, typeIndex, TrafficState::Taxi, pose);
        if (!p) return false;
        p->bookId = 0;
        p->side = exit.side;
        p->phase = FlowPhase::Stopped;
        p->move = m;
        p->moveS = m.durationS;
        return true;
    }
    // How many of the airport's aircraft are in each phase.
    std::array<int, kPhases> phasesAt(const Field& f) const {
        std::array<int, kPhases> n{};
        for (const Plane& p : planes)
            if (p.id != 0 && &fields[static_cast<std::size_t>(p.field)] == &f)
                ++n[static_cast<std::size_t>(p.phase)];
        return n;
    }
    static int of(const std::array<int, kPhases>& n, FlowPhase phase) {
        return n[static_cast<std::size_t>(phase)];
    }
    // Aircraft that count against the target: all that are not on their way out.
    int busyAt(const Field& f) const {
        const std::array<int, kPhases> n = phasesAt(f);
        return std::accumulate(n.begin(), n.end(), 0) - of(n, FlowPhase::Outbound);
    }
    // Those left standing beside the runway, and those on their way to a full stop.
    int leftovers(const Field& f) const {
        int n = 0;
        for (const Plane& p : planes) {
            if (p.id == 0 || &fields[static_cast<std::size_t>(p.field)] != &f) continue;
            const bool landing = p.phase == FlowPhase::Approach || p.phase == FlowPhase::Landing;
            n += (landing && p.laps == 0) || p.phase == FlowPhase::Vacating ||
                 (p.phase == FlowPhase::Stopped && now - p.sinceS > kSeenS);
        }
        return n;
    }
    void make() {
        if (in->timeScale >= 4) return;
        for (Field& f : fields) {
            if (!f.airport || !f.active || f.runway < 0 || now < f.makeS || busyAt(f) >= f.target)
                continue;
            planned = true;
            const std::array<int, kPhases> n = phasesAt(f);
            const int coming = of(n, FlowPhase::Approach) + of(n, FlowPhase::Landing);
            const int holding = of(n, FlowPhase::HoldShort) + of(n, FlowPhase::TaxiingBack);
            const int going = holding + of(n, FlowPhase::LiningUp) + of(n, FlowPhase::Rolling);
            // One place is kept for a departure; otherwise about one of each.
            const int most = f.target <= kSmallTarget ? kMaxLeftovers : kMaxLeftoversBusy;
            const bool arrive = leftovers(f) < most && (f.target == 1 || coming < f.target - 1) &&
                                (coming <= going || rng.uniform() < 0.5);
            const bool made = arrive ? arrival(f, 0) : holding == 0 && departure(f, false);
            f.makeS = now + (made ? rng.uniform(kMakeMinS, kMakeMaxS) : kRetryS);
            return;
        }
    }
    void fill(Field& f) {
        const auto wanted = [&] { return busyAt(f) < f.target; };
        const bool requestedHere = f.airport == requested && requestedArrivals > 0;
        // Each from close in outwards. Those asked for are one type, so that they fit in a row.
        const int type = requestedHere ? pickType(*f.airport, f.runway) : -1;
        for (int i = 0; i < (requestedHere ? requestedArrivals : 1) && wanted(); ++i)
            for (double nm = requestedHere ? 4 : 5; nm <= (requestedHere ? 16 : 13); nm += 0.5)
                if (arrival(f, nm, type)) break;
        if (wanted()) departure(f, true);
        if (wanted()) climbOut(f);
        if (wanted()) parked(f);
        for (int i = 0; i < 4 && wanted() && !requestedHere; ++i)
            if (arrival(f, 0)) break;
    }

    // ---- airports -------------------------------------------------------------------------------

    int targetFor(const Airport& a) const {
        bool towered = hasTower(a), night = false;
        if (cond.startUtc) {
            world::UtcTime t = *cond.startUtc;
            t.minute += static_cast<int>(now / 60);
            t.second += std::fmod(now, 60.0);
            towered = towerOpen(a, t);
            night = world::sunAngles(world::solarPosition(t), a.latDeg, a.lonDeg).elevationRad <
                    degToRad(-6);
        }
        const bool strip = std::any_of(a.runways.begin(), a.runways.end(), [](const Runway& r) {
            return r.hard && r.lengthFt >= kStripFt;
        });
        double base = a.type == AirportType::Large ? kLargeTarget
                      : towered                    ? kTowerTarget
                      : strip                      ? kStripTarget
                                                   : 0;
        base *= (night ? 0.5 : 1.0) * (density == TrafficDensity::Light ? 0.5 : 1.0);
        std::uint64_t hash = seed;
        for (const char c : a.ident) hash = hash * 31 + static_cast<unsigned char>(c);
        const int target = static_cast<int>(base + TrafficRng(hash).uniform());
        return &a == requested ? std::max({target, requestedArrivals, 1}) : target;
    }
    Field* findField(const Airport* a) {
        for (Field& f : fields)
            if (f.airport == a) return &f;
        return nullptr;
    }
    void setActive(Field& f, bool active) {
        f.active = active;
        for (const Plane& p : planes)
            if (p.id != 0 && &fieldOf(p) == &f) sys->setAirportInactive(p.id, !active);
    }
    void look() {
        lookS = now + kLookS;
        std::array<const Airport*, TrafficSystem::kMaxNearFields> near{};
        const int n = sys->fieldsNear(player().latDeg, player().lonDeg, kActiveNm, near.data(),
                                      TrafficSystem::kMaxNearFields);
        const auto eligible = [&](const Airport* a) {
            return player().altMslFt - a->elevFt < kActiveAglFt && targetFor(*a) > 0;
        };
        const auto nmTo = [&](const Airport* a) { return nmFrom(player(), a->latDeg, a->lonDeg); };
        const Airport* nearest = nullptr;
        bool kept = false;
        for (int i = 0; i < n; ++i) {
            const Airport* a = near[static_cast<std::size_t>(i)];
            if (!eligible(a)) continue;
            if (!nearest) nearest = a;
            kept = kept || a == primary;
        }
        if (kept && nmTo(primary) - nmTo(nearest) < kNearerNm) nearest = primary;
        primary = nearest;

        std::array<const Airport*, 2> want{};
        std::size_t wanted = 0;
        const auto add = [&](const Airport* a) {
            if (a && wanted < want.size() && a != want[0]) want[wanted++] = a;
        };
        add(requested);
        add(primary);
        const Airport* dest = in->destination;
        if (dest && nmTo(dest) <= kDestinationNm && eligible(dest) && !dest->runways.empty())
            add(dest);

        for (Field& f : fields) {
            if (!f.airport) continue;
            const bool active = f.airport == want[0] || f.airport == want[1];
            if (active != f.active) setActive(f, active);
            const std::array<int, kPhases> n = phasesAt(f);
            if (!f.active && std::accumulate(n.begin(), n.end(), 0) == 0) f = Field{};
        }
        for (const Airport* a : want) {
            if (!a || findField(a)) continue;
            Field* f = findField(nullptr);
            if (!f) continue;  // all busy emptying: later
            f->airport = a;
            f->active = true;
            f->runways.build(*a);
            f->book.reset(&f->runways);
            f->makeS = now + rng.uniform(0, 10);
        }
        for (Field& f : fields)
            if (f.airport) f.target = targetFor(*f.airport);
    }
    void watch(Field& f) {
        f.intent.update(f.runways, player(), now);
        f.book.setPlayer(f.intent.seen(), player(), now);
        if (f.closed >= 0) {
            const PlayerSeen& s = f.intent.seen();
            if (player().gsKt > 1) f.stillS = now;
            if (s.doing != PlayerDoing::OnRunway || !conflicts(f.runways, s.runway, f.closed) ||
                now - f.stillS >= kPlayerStaysS)
                f.closed = -1;
        }
        const bool forced = f.airport == requested && requestedRunway >= 0 && now < forcedUntilS;
        if (f.runway >= 0 && now < f.runwayS) return;
        const bool first = f.runway < 0;
        if (!first && !forced && f.book.finalBusy()) {
            f.runwayS = now + kRunwayRetryS;
            return;
        }
        f.runwayS = forced ? forcedUntilS : now + kRunwayS;
        const int runway = forced ? requestedRunway
                                  : chooseRunway(f.runways, f.intent, cond.surface.fromTrueDeg,
                                                 cond.surface.kt, now, f.runway);
        if (runway == f.runway || runway < 0) return;
        f.runway = runway;
        LOG_INFO("traffic: %s %s runway %s, %d aircraft", f.airport->ident.c_str(),
                 first ? "active," : "changes to",
                 f.airport->runways[static_cast<std::size_t>(runway)].ident.c_str(), f.target);
    }

    // ---- the calls ------------------------------------------------------------------------------

    void restart(std::uint32_t newSeed) {
        for (Plane& p : planes) p = Plane{};
        for (Field& f : fields) f = Field{};
        totals = {};
        seed = newSeed;
        rng = TrafficRng(seed ^ 0xA1B0F10Cu);
        ticks = 0;
        primary = nullptr;
        lookS = now;
        forcedUntilS = now + kForcedS;
        look();
        for (Field& f : fields) {
            if (!f.airport) continue;
            watch(f);
            const PlayerSeen& s = f.intent.seen();
            if (s.doing == PlayerDoing::OnRunway) f.closed = s.runway;
            f.stillS = now;
        }
        for (Field& f : fields)
            if (f.airport && f.active && f.runway >= 0) fill(f);
    }
    // The pose for the coming tick and, in the air, where the path takes it: a turn shows there.
    void drive(const Plane& p) {
        // One in view is not to make room for another. Once a second is often enough.
        if (ticks % 10 == p.id % 10 &&
            wouldBeSeen(p.pose, sys->type(p.typeIndex).wingspanM, player()))
            sys->pinUntil(p.id, now + 2);
        const bool air = p.phase == FlowPhase::Approach || p.phase == FlowPhase::Outbound;
        const double mps = ktToMps(p.pose.gsKt);
        const double toM = std::min(p.path.path.lengthM(), p.distM + mps * kAheadS);
        if (!air || mps < 1 || toM - p.distM < mps * kAheadS / 3)
            return sys->drive(p.id, p.pose, air);
        const TrafficPose ahead = p.path.path.sample(toM);
        sys->drive(p.id, p.pose, true, &ahead, (toM - p.distM) / mps);
    }
    void step() {
        planned = false;
        ++ticks;
        sweep();
        if (now >= lookS) look();
        for (Field& f : fields)
            if (f.airport) watch(f);
        const auto due = [&](int i) { return (ticks + static_cast<std::uint32_t>(i)) % 10 == 0; };
        for (int i = 0; i < kMaxTraffic; ++i) {
            Plane& p = planes[static_cast<std::size_t>(i)];
            if (p.id == 0) continue;
            advance(p);
            if (p.phase == FlowPhase::Approach && due(i) && p.distM < p.path.thrM) {
                p.land.etaS =
                    now + secondsToGo(p.path.path, p.distM, p.path.thrM, p.limitKt, p.pose.gsKt);
                if (p.nextId != 0) {
                    const double liftS = p.land.etaS +
                                         pastThresholdS(p.path, sys->type(p.typeIndex)) +
                                         p.land.move.brakeS + p.takeoff.durationS;
                    p.nextLand.etaS = liftS + secondsToGo(p.next.path, 0, p.next.thrM);
                }
            }
            record(p);
        }
        for (Field& f : fields)
            if (f.airport) f.book.prune(now);
        for (int i = 0; i < kMaxTraffic; ++i) {
            Plane& p = planes[static_cast<std::size_t>(i)];
            if (p.id == 0) continue;
            if (p.phase == FlowPhase::Approach) {
                if (!p.away && (due(i) || p.noSinceS >= 0 || aglFt(p) < kWatchFt)) judge(p);
                if (p.away && !planned) turnAway(p);
                if (p.phase == FlowPhase::Approach && !p.away) planLap(p);
            } else if (due(i)) {
                wait(p);
            }
        }
        if (!planned) make();
        for (const Plane& p : planes) {
            if (p.id == 0) continue;
            drive(p);
        }
    }
};

const char* flowPhaseName(FlowPhase phase) {
    static constexpr const char* kNames[] = {"approach", "landing",    "vacating",
                                             "stopped",  "hold short", "lining up",
                                             "rolling",  "outbound",   "taxiing back"};
    return kNames[static_cast<int>(phase)];
}

unsigned FlowTotals::goAroundCount() const {
    return std::accumulate(goArounds.begin(), goArounds.end(), 0u);
}
unsigned FlowTotals::brokenOffCount() const {
    return std::accumulate(brokenOff.begin(), brokenOff.end(), 0u);
}

AirportFlow::AirportFlow() : impl_(std::make_unique<Impl>()) {}
AirportFlow::~AirportFlow() = default;

void AirportFlow::configure(TrafficDensity density, const FlowConditions& conditions,
                            const FlowRequest* request, const NavDatabase& nav,
                            const TerrainQuery& terrain) {
    Impl& m = *impl_;
    m.density = density;
    m.cond = conditions;
    m.nav = &nav;
    m.terrain = &terrain;
    m.requested = nullptr;
    m.requestedRunway = -1;
    m.requestedArrivals = 0;
    for (Plane& p : m.planes) p = Plane{};
    for (Field& f : m.fields) f = Field{};
    m.totals = {};
    if (density == TrafficDensity::Off || !request) return;
    const Airport* a = nav.findAirport(request->airportIdent);
    if (a) {
        for (std::size_t i = 0; i < a->runways.size() && i < kMaxRunwayEnds; ++i)
            if (a->runways[i].ident == request->runwayIdent)
                m.requestedRunway = static_cast<int>(i);
    }
    if (m.requestedRunway < 0) {
        LOG_WARN("traffic: runway_flow: no runway %s at %s", request->runwayIdent.c_str(),
                 request->airportIdent.c_str());
        return;
    }
    m.requested = a;
    m.requestedArrivals = std::clamp(request->arrivals, 0, 4);
}

void AirportFlow::reset(TrafficSystem& traffic, const FlowInputs& in, std::uint32_t seed) {
    Impl& m = *impl_;
    if (m.density == TrafficDensity::Off) return;
    m.sys = &traffic;
    m.in = &in;
    m.now = in.simTimeS;
    m.restart(seed);
}

void AirportFlow::tick(TrafficSystem& traffic, const FlowInputs& in) {
    Impl& m = *impl_;
    if (m.density == TrafficDensity::Off) return;
    m.sys = &traffic;
    m.in = &in;
    m.now = in.simTimeS;
    m.step();
}

const FlowAircraft& AirportFlow::aircraft(int slot) const {
    return impl_->planes[static_cast<std::size_t>(slot)];
}
const FlowAircraft* AirportFlow::find(std::uint32_t id) const {
    for (const Plane& p : impl_->planes)
        if (id != 0 && p.id == id) return &p;
    return nullptr;
}
const FlowField& AirportFlow::field(int i) const {
    return impl_->fields[static_cast<std::size_t>(i)];
}
const RunwayBook& AirportFlow::book(int field) const {
    return impl_->fields[static_cast<std::size_t>(field)].book;
}
const FlowTotals& AirportFlow::totals() const {
    return impl_->totals;
}

const char* AirportFlow::check(const TrafficSystem& traffic) const {
    const Impl& m = *impl_;
    std::array<int, kMaxFlowFields> entries{};
    for (int i = 0; i < kMaxTraffic; ++i) {
        const Plane& p = m.planes[static_cast<std::size_t>(i)];
        const TrafficAircraft& a = traffic.aircraft()[static_cast<std::size_t>(i)];
        if (p.id == 0) {
            if (a.active() && !a.placed && a.state != TrafficState::Enroute)
                return "an aircraft without its record";
            continue;
        }
        if (a.id != p.id) return "a record without its aircraft";
        if (p.field < 0 || p.field >= kMaxFlowFields ||
            !m.fields[static_cast<std::size_t>(p.field)].airport)
            return "a record without its airport";
        const RunwayBook& book = m.fields[static_cast<std::size_t>(p.field)].book;
        for (const std::uint32_t key : {p.bookId, p.nextId, p.depId}) {
            const BookEntry* e = key ? book.find(key) : nullptr;
            if (e)
                ++entries[static_cast<std::size_t>(p.field)];
            else if (key != 0 && key != p.depId)
                return "a record without its book entry";
        }
        const bool airPhase = p.phase == FlowPhase::Outbound || p.phase == FlowPhase::Stopped ||
                              p.phase == FlowPhase::TaxiingBack;
        if (airPhase && p.bookId != 0) return "an entry for one that is gone from the runway";
        if (!airPhase && p.phase != FlowPhase::Vacating && p.bookId == 0)
            return "no entry for one that uses the runway";
        if (p.phase == FlowPhase::Approach && book.find(p.bookId)->role != RunwayRole::Final)
            return "an approach that is not booked as one";
    }
    for (int f = 0; f < kMaxFlowFields; ++f)
        if (m.fields[static_cast<std::size_t>(f)].book.count() !=
            entries[static_cast<std::size_t>(f)])
            return "a book entry without its aircraft";
    return nullptr;
}

}  // namespace fsim::traffic

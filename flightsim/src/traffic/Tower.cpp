#include "traffic/Tower.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "core/FlatTerrain.h"
#include "core/Geo.h"
#include "core/Units.h"
#include "traffic/AirportOps.h"
#include "traffic/FlowPaths.h"
#include "traffic/Legs.h"

namespace fsim::traffic {
namespace {

constexpr double kAtFieldNm = 3;     // on the ground this close to an airport: at it
constexpr float kStillKt = 10;       // slower: it may call ready, or has come to a stop
constexpr double kDownS = 3;         // on the ground after flying: the contact is over
constexpr double kAwayS = 10;        // taxied away from the runway
constexpr double kBackUpFt = 300;    // above the lowest point: the approach is over
constexpr double kCloseS = 90;       // to go: the approach has begun in earnest ...
constexpr double kShortS = 45;       // ... and somebody still on the runway means go around
constexpr double kBrokeFt = 150;     // above the lowest point: broke off
constexpr double kBackDownFt = 100;  // ... or was only a bump
constexpr double kClimbFpm = 300, kClimbS = 2, kDescendFpm = 200;
constexpr double kBrokenS = 45;  // GOING AROUND fits for this long
// Where the player is, in its own words.
constexpr double kLegNm = 3, kLegAglFt = 2500, kOverheadNm = 0.7;
// What can be flown (TRAFFIC.md section 12, rule 4).
constexpr double kSteepRad = degToRad(6.5), kSteepJetRad = degToRad(4.5);
constexpr double kAimFt = 1000;  // past the threshold
constexpr double kTerrainGapFt = 100, kTerrainStepNm = 0.25, kTerrainFreeNm = 0.75;
constexpr double kLookS = 1;
constexpr double kNearerM = 30;  // another centerline this much nearer: lined up with that one

}  // namespace

// What the functions of one tick look at.
struct Tower::Look {
    const RadioScene& scene;
    const RadioWatch& watch;
    const PlayerView& player;
    double now;

    Look(const RadioScene& s, const RadioWatch& w)
        : scene(s), watch(w), player(s.player), now(s.simTimeS) {}

    const RadioField& field(int i) const { return watch.field(i); }
    // The record is there, and the watch and the flow mean the same airport by it.
    bool usable(int i) const {
        const Airport* a = scene.flow.field(i).airport;
        return a && watch.field(i).airport == a;
    }
    // An airport of the traffic with an open tower.
    bool towered(int i) const {
        const FlowField& f = scene.flow.field(i);
        return usable(i) && f.active && f.runway >= 0 && watch.field(i).towerOpen;
    }
    double nmTo(const Airport& a) const {
        return mToNm(greatCircleDistM(player.latDeg, player.lonDeg, a.latDeg, a.lonDeg));
    }
    // On a runway of the field, or holding short of one.
    bool atRunway(int i) const {
        const PlayerSeen& s = watch.field(i).player.seen();
        return s.doing == PlayerDoing::OnRunway || s.doing == PlayerDoing::Departing ||
               (s.doing == PlayerDoing::Holding && s.runway >= 0);
    }
    // Why the tower of this field, if it has one, can't be called.
    RadioNo noTower(int i) const {
        return hasTower(*field(i).airport) && !field(i).towerOpen ? RadioNo::TowerClosed
                                                                  : RadioNo::NoTower;
    }
    // The slot of the aircraft a book entry is of, -1 when there is none.
    int slotOf(std::uint32_t id) const { return scene.traffic.slotOf(id & ~kLapBit); }
    const TrafficPose& pose(int slot) const {
        return scene.traffic.aircraft()[static_cast<std::size_t>(slot)].cur;
    }
    // Sent another way by the flow: it is not to be named.
    bool elsewhere(std::uint32_t id, const FieldRunways& runways) const {
        const int slot = slotOf(id);
        if (slot < 0) return true;
        const FlowAircraft& f = scene.flow.aircraft(slot);
        return f.id == (id & ~kLapBit) &&
               (f.phase == FlowPhase::Outbound || turnedAway(scene.flow, f, runways, pose(slot)));
    }
    // It is on the pavement now, not only booked there.
    bool onPavement(std::uint32_t id, const FieldRunways& runways, int runway) const {
        const int slot = slotOf(id);
        if (slot < 0) return false;
        const TrafficPose& p = pose(slot);
        return p.onGround && onConflictingPavement(runways, runway, p.latDeg, p.lonDeg);
    }
    // Where it is, as it is said; NotSaid on no leg that can be named. miles: to go on final.
    RadioPlace placeOf(std::uint32_t id, const FieldRunways& runways, int runway,
                       int& miles) const {
        miles = 0;
        const int slot = slotOf(id);
        if (slot < 0 || pose(slot).onGround || elsewhere(id, runways)) return RadioPlace::NotSaid;
        const FlowAircraft& f = scene.flow.aircraft(slot);
        const Where w = locate(runways, f.id != 0 ? f.runway : runway, pose(slot));
        if (finalLeg(w)) {
            miles = static_cast<int>(std::lround(toGoNm(w)));
            return RadioPlace::Final;
        }
        if (baseLeg(w)) return w.side < 0 ? RadioPlace::LeftBase : RadioPlace::RightBase;
        if (downwindLeg(w))
            return w.side < 0 ? RadioPlace::LeftDownwind : RadioPlace::RightDownwind;
        return RadioPlace::NotSaid;
    }
    // The player on base or downwind of this runway. side: the one its pattern is published on.
    RadioPlace playerLeg(const FieldRunways& runways, int runway, bool& side) const {
        const Airport& a = *runways.airport();
        const Where w = locate(runways, runway, player);
        if (std::hypot(w.alongM, w.rightM) > nmToM(kLegNm) ||
            player.altMslFt - a.elevFt > kLegAglFt)
            return RadioPlace::NotSaid;
        const bool right = rightTraffic(a, a.runways[static_cast<std::size_t>(runway)].ident);
        side = right == (w.side > 0);
        if (baseLeg(w)) return w.side < 0 ? RadioPlace::LeftBase : RadioPlace::RightBase;
        if (downwindLeg(w))
            return w.side < 0 ? RadioPlace::LeftDownwind : RadioPlace::RightDownwind;
        return RadioPlace::NotSaid;
    }
    // The runway whose base or downwind the player is on, -1: none clearly. That of the runway in
    // use, unless another one is flown on its published side and that one is not.
    int legRunway(int field, RadioPlace& place) const {
        const FieldRunways& runways = this->field(field).runways;
        const int inUse = scene.flow.field(field).runway;
        int best = -1, bestRank = 0, count = 0;
        place = RadioPlace::NotSaid;
        for (int i = 0; i < runways.count(); ++i) {
            bool side = false;
            const RadioPlace p = playerLeg(runways, i, side);
            if (p == RadioPlace::NotSaid) continue;
            const int rank = (side ? 2 : 0) + (i == inUse ? 1 : 0) + 1;
            if (rank < bestRank) continue;
            count = rank > bestRank ? 1 : count + 1;
            best = i, bestRank = rank, place = p;
        }
        if (count == 1) return best;
        place = RadioPlace::NotSaid;
        return -1;
    }
    // Runway from, or one beside it the same way that conflicts with it: close parallels.
    bool alongside(int field, int from, int runway) const {
        const FieldRunways& r = this->field(field).runways;
        return runway == from ||
               (r.conflict(from, runway) &&
                std::fabs(wrapPi(r[runway].courseTrueRad - r[from].courseTrueRad)) <= kFinalRad);
    }
    // Lined up in the air: seen arriving, and on the final of that runway or of one beside it, by
    // geometry: the one with the nearest centerline. The watch keeps the old one of close parallels
    // far too long. was: the one it was lined up with, which holds on until another is clearly
    // nearer.
    int linedUp(int field, int was) const {
        const PlayerSeen& s = this->field(field).player.seen();
        if (player.onGround || s.doing != PlayerDoing::Arriving) return -1;
        const FieldRunways& runways = this->field(field).runways;
        int best = -1;
        double bestM = 0;
        for (int i = 0; i < runways.count(); ++i) {
            if (!alongside(field, s.runway, i)) continue;
            const Where w = locate(runways, i, player);
            const double offM = std::fabs(w.rightM) - (i == was ? kNearerM : 0);
            if (finalLeg(w) && (best < 0 || offM < bestM)) best = i, bestM = offM;
        }
        return best;
    }
    // Over the threshold of this one: the watch's time is for the runway it saw, and the
    // thresholds of parallels are staggered.
    double etaS(int field, int runway) const {
        const PlayerSeen& s = this->field(field).player.seen();
        if (runway == s.runway) return s.etaS;
        const FieldRunways& runways = this->field(field).runways;
        const double fartherM = runways.position(s.runway, player.latDeg, player.lonDeg).alongM -
                                runways.position(runway, player.latDeg, player.lonDeg).alongM;
        return s.etaS + fartherM / ktToMps(std::max(static_cast<double>(player.gsKt), 30.0));
    }
    // On the pavement, along the runway and in its first third: about to take off on it.
    bool linedUpToGo(int field, int runway) const {
        const FieldRunways& runways = this->field(field).runways;
        const RunwayEnd& r = runways[runway];
        const RunwayPos p = runways.position(runway, player.latDeg, player.lonDeg);
        return onStrip(r, p.alongM, p.rightM, kEdgeM) &&
               p.alongM - r.startM < (r.endM - r.startM) / 3 &&
               std::fabs(wrapPi(player.headingTrueRad - r.courseTrueRad)) < kFinalRad;
    }
};

const char* playerCallName(PlayerCall call) {
    static constexpr const char* kNames[] = {
        "",          "INBOUND",        "READY FOR DEPARTURE", "GOING AROUND",
        "SAY AGAIN", "FOR THE OPTION", "LEAVING THE AREA",    "INBOUND"};
    return kNames[static_cast<int>(call)];
}

const char* radioNoText(RadioNo no) {
    static constexpr const char* kTexts[] = {
        "",
        "TRAFFIC IS OFF",
        "RADIO CHATTER IS OFF",
        "NO TOWER HERE",
        "TOWER CLOSED",
        "TOWER TOO FAR",
        "CALL AT THE RUNWAY",
    };
    return kTexts[static_cast<int>(no)];
}

void Tower::configure(const RadioConditions& conditions) {
    surface_ = conditions.surface;
    terrain_ = conditions.terrain;
    type_ = conditions.playerType;
    trafficOff_ = conditions.trafficOff;
    forget();
}

void Tower::forget() {
    calls_ = {};
    if (trafficOff_) calls_.no = RadioNo::TrafficOff;
    asked_ = pending_ = PlayerCall::None;
    endContact();
    approach_ = {};
    promise_ = {};
    awayS_ = -1;
    fieldAt_ = other_ = lined_ = ready_ = -1;
    flyAirport_ = patternAirport_ = nullptr;
}

void Tower::off() {
    forget();
    if (!trafficOff_) calls_.no = RadioNo::ChatterOff;
}

void Tower::setPlayerCallSign(std::string_view callSign) {
    std::snprintf(callSign_, sizeof callSign_, "%.*s", static_cast<int>(callSign.size()),
                  callSign.data());
}

void Tower::endContact() {
    contact_ = {};
    due_ = {};
    decision_ = {};
    volunteers_ = false;
    ready_ = -1;
}

// What was told of one approach counts for that one only.
void Tower::endApproach() {
    approach_.runway = approach_.closeRunway = -1;
    approach_.lowestFt = 1e9;
    approach_.close = approach_.ordered = false;
    approach_.climbingS = -1;
    contact_.cleared = -1;
    contact_.numbered = contact_.follow = 0;
}

// The field the calls are about: on the ground the one the player is at, in the air that of the
// contact, without one the radio's or the nearest with an open tower in reach.
void Tower::pickField(const Look& look, int station) {
    fieldAt_ = other_ = -1;
    why_ = RadioNo::NoTower;
    if (!look.player.onGround) {
        fieldAt_ = contact_.field;
    } else {
        // At a runway it is that field's tower or none.
        int here = -1;
        double hereNm = kAtFieldNm;
        bool runway = false;
        for (int i = 0; i < kMaxFlowFields; ++i) {
            if (!look.usable(i)) continue;
            const double nm = look.nmTo(*look.field(i).airport);
            if (look.atRunway(i)) {
                if (!runway || nm < hereNm) here = i, hereNm = nm, runway = true;
            } else if (!runway && nm <= hereNm) {
                here = i, hereNm = nm;
            }
        }
        if (runway && !look.towered(here) && here != contact_.field) {
            why_ = look.noTower(here);
            return;
        }
        fieldAt_ = runway ? here : contact_.field;
        if (fieldAt_ < 0 && here >= 0) {
            if (look.towered(here))
                fieldAt_ = here;
            else
                why_ = look.noTower(here);
        }
        return;
    }
    if (fieldAt_ < 0) {
        double bestNm = kTowerReachNm;
        for (int i = 0; i < kMaxFlowFields; ++i) {
            if (!look.towered(i)) continue;
            const double nm = look.nmTo(*look.field(i).airport);
            if (nm > kTowerReachNm) continue;
            if (i == station) {
                fieldAt_ = i;
                break;
            }
            if (nm <= bestNm) fieldAt_ = i, bestNm = nm;
        }
    }
    double otherNm = kTowerReachNm;
    for (int i = 0; i < kMaxFlowFields; ++i) {
        if (i == fieldAt_ || !look.towered(i)) continue;
        const double nm = look.nmTo(*look.field(i).airport);
        if (nm <= otherNm) other_ = i, otherNm = nm;
    }
    if (fieldAt_ >= 0) return;
    for (int i = 0; i < kMaxFlowFields; ++i) {
        if (!look.usable(i)) continue;
        if (look.towered(i)) why_ = why_ == RadioNo::TowerClosed ? why_ : RadioNo::TooFar;
        if (look.nmTo(*look.field(i).airport) <= kTowerReachNm &&
            look.noTower(i) == RadioNo::TowerClosed)
            why_ = RadioNo::TowerClosed;
    }
}

void Tower::keepContact(const Look& look) {
    Contact& c = contact_;
    if (!c.airport) return;
    if (!look.usable(c.field) || look.field(c.field).airport != c.airport ||
        !look.field(c.field).towerOpen || look.nmTo(*c.airport) > kTowerLostNm)
        return endContact();
    const PlayerView& p = look.player;
    if (!p.onGround) {
        c.flew = true;
        c.groundS = c.slowS = c.offS = -1;
        if (c.departing) endContact();
        return;
    }
    const auto since = [&](double& fromS, bool so, double forS) {
        if (!so)
            fromS = -1;
        else if (fromS < 0)
            fromS = look.now;
        return so && look.now - fromS >= forS - 1e-6;
    };
    const FieldRunways& runways = look.field(c.field).runways;
    bool on = false;
    for (int i = 0; i < runways.count(); ++i) on = on || playerOnPavement(runways, i, p);
    if (c.flew) {
        // With the option the next circuit is still to come.
        if (!c.option ? since(c.groundS, true, kDownS)
                      : since(c.slowS, p.gsKt < kStillKt, kDownS) || !on)
            return endContact();
    }
    if (since(c.offS, !on && !look.atRunway(c.field), kAwayS)) endContact();
}

// The takeoff clearance holds until the player is off the ground or has taxied away.
void Tower::keepPromise(const Look& look) {
    if (!promise_.airport) return;
    if (!look.player.onGround) {
        promise_ = {};
        return;
    }
    for (int i = 0; i < kMaxFlowFields; ++i) {
        if (look.field(i).airport != promise_.airport) continue;
        const FieldRunways& runways = look.field(i).runways;
        const PlayerSeen& s = look.field(i).player.seen();
        const bool there = playerOnPavement(runways, promise_.runway, look.player) ||
                           (s.doing == PlayerDoing::Holding && s.runway >= 0 &&
                            runways.conflict(s.runway, promise_.runway));
        if (there)
            awayS_ = -1;
        else if (awayS_ < 0)
            awayS_ = look.now;
        else if (look.now - awayS_ > kAwayS)
            lapsePromise();
        return;
    }
    lapsePromise();  // the airport is not the traffic's any more
}

// A9: on the ground the clearance is gone with it: back at that runway it is given anew.
void Tower::lapsePromise() {
    promise_ = {};
    contact_.takeoff = ready_ = -1;
}

// The approach as it is flown: what is lined up with, how low it has been and whether it was given
// up.
void Tower::followApproach(const Look& look) {
    Approach& a = approach_;
    const Airport* airport = fieldAt_ < 0 ? nullptr : look.field(fieldAt_).airport;
    if (airport != a.airport) {
        a = Approach{};
        a.airport = airport;
    }
    lined_ = fieldAt_ < 0 ? -1 : look.linedUp(fieldAt_, a.runway);
    if (!airport) return;
    const PlayerView& p = look.player;
    if (p.onGround) {
        endApproach();
        a.brokeS = -1;
        return;
    }
    const FieldRunways& runways = look.field(fieldAt_).runways;
    const PlayerSeen& s = look.field(fieldAt_).player.seen();
    const bool arriving = s.doing == PlayerDoing::Arriving && p.vsFpm <= kDescendFpm;
    const bool close = arriving && s.etaS - look.now < kCloseS;
    // Coming down again, a while after it broke off: the next approach.
    if (close && a.brokeS >= 0 && look.now - a.brokeS > kBrokenS) {
        a.brokeS = -1;
        a.close = false;
        a.lowestFt = 1e9;
    }
    if (close) {
        if (!a.close) {
            a.brokeS = -1;
            a.said = false;
        }
        a.close = true;
        a.closeRunway = lined_ >= 0 ? lined_ : s.runway;
    }
    if (lined_ >= 0) a.runway = lined_;
    if (a.close || a.runway >= 0) a.lowestFt = std::min(a.lowestFt, p.altMslFt);

    if (p.vsFpm <= kClimbFpm)
        a.climbingS = -1;
    else if (a.climbingS < 0)
        a.climbingS = look.now;
    const bool climbs = a.climbingS >= 0 && look.now - a.climbingS >= kClimbS - 1e-6;
    if (a.close && a.brokeS < 0 && (climbs || p.altMslFt > a.lowestFt + kBrokeFt)) {
        a.brokeS = look.now;
        a.brokeRunway = a.closeRunway;
    } else if (a.brokeS >= 0 && p.vsFpm < -kDescendFpm && p.altMslFt < a.lowestFt + kBackDownFt) {
        a.brokeS = -1;
    }

    const bool backUp = a.lowestFt < 1e9 && p.altMslFt > a.lowestFt + kBackUpFt;
    const bool past = a.runway >= 0 && runways.position(a.runway, p.latDeg, p.lonDeg).alongM >
                                           runways[a.runway].endM;
    if (backUp || past) endApproach();
}

bool Tower::makesSense(PlayerCall call, const Look& look) const {
    const bool air = !look.player.onGround;
    const bool tower = fieldAt_ >= 0;
    switch (call) {
    case PlayerCall::Inbound:
    case PlayerCall::Option: return air && tower;
    case PlayerCall::Ready:
        return !air && tower && look.atRunway(fieldAt_) && look.player.gsKt < kStillKt;
    case PlayerCall::GoingAround:
        return air && tower && approach_.brokeS >= 0 && !approach_.said &&
               look.now - approach_.brokeS <= kBrokenS;
    case PlayerCall::SayAgain: return contact_.airport && contact_.heard;
    case PlayerCall::Leaving: return air && contact_.airport;
    case PlayerCall::OtherTower: return air && other_ >= 0;
    default: return false;
    }
}

void Tower::listCalls(const Look& look) {
    calls_ = {};
    if (trafficOff_ || !look.scene.traffic.enabled()) {
        calls_.no = RadioNo::TrafficOff;
        return;
    }
    const int station = fieldAt_ >= 0 ? fieldAt_ : contact_.field;
    if (station >= 0)
        std::snprintf(calls_.station, sizeof calls_.station, "%s", look.field(station).name);
    if (fieldAt_ < 0) {
        calls_.no = why_;
        return;
    }
    const bool air = !look.player.onGround;
    if (!air) {
        if (!makesSense(PlayerCall::Ready, look)) {
            calls_.no = RadioNo::AtTheRunway;
            return;
        }
        calls_.fits = promise_.airport == look.field(fieldAt_).airport && contact_.airport
                          ? PlayerCall::SayAgain
                          : PlayerCall::Ready;
    } else if (makesSense(PlayerCall::GoingAround, look)) {
        calls_.fits = PlayerCall::GoingAround;
    } else {
        calls_.fits = contact_.cleared >= 0 ? PlayerCall::SayAgain : PlayerCall::Inbound;
    }
    calls_.no = RadioNo::None;
    if (calls_.fits != PlayerCall::SayAgain && makesSense(PlayerCall::SayAgain, look))
        calls_.others[0] = PlayerCall::SayAgain;
    if (!air) return;
    calls_.others[1] = PlayerCall::Option;
    if (contact_.airport) calls_.others[2] = PlayerCall::Leaving;
    if (calls_.fits == PlayerCall::Inbound && other_ >= 0) {
        calls_.others[3] = PlayerCall::OtherTower;
        std::snprintf(calls_.other, sizeof calls_.other, "%s", look.field(other_).name);
    }
}

void Tower::update(const RadioScene& scene, const RadioWatch& watch, int station) {
    const Look look(scene, watch);
    keepContact(look);
    keepPromise(look);
    pickField(look, station);
    followApproach(look);

    if (asked_ != PlayerCall::None) {
        pending_ = asked_;
        pendingS_ = look.now;
        asked_ = PlayerCall::None;
    }
    if (pending_ != PlayerCall::None &&
        (look.now - pendingS_ > kPlayerCallAgeS || !makesSense(pending_, look)))
        pending_ = PlayerCall::None;
    listCalls(look);

    const Decision was = decision_;
    decision_ = decide(look);
    if (!decision_.same(was)) decisionS_ = look.now;

    volunteers_ = false;
    const Decision& d = decision_;
    if (!d.any) return;
    const bool air = !look.player.onGround;
    if (d.kind == RadioCallKind::TowerGoAround) volunteers_ = !approach_.ordered;
    // A clearance is said once. One for another runway ends it: back on the first, anew.
    else if (d.kind == RadioCallKind::TowerLand)
        // Not to one that has just broken off, before the watch has seen it.
        volunteers_ = air && d.runway == lined_ && d.runway != contact_.cleared &&
                      approach_.climbingS < 0 &&
                      (approach_.brokeS < 0 || look.now - approach_.brokeS > kBrokenS);
    else if (d.kind == RadioCallKind::TowerTakeoff)
        volunteers_ = d.runway != contact_.takeoff;
}

// ---- what the tower would say -------------------------------------------------------------------

Tower::Decision Tower::decide(const Look& look) {
    if (!contact_.airport || fieldAt_ != contact_.field) return {};
    if (!look.player.onGround) return decideAir(look);
    return contact_.departing ? decideGround(look) : Decision{};
}

Tower::Decision Tower::inUse(const Look& look) const {
    Decision d;
    d.runway = look.scene.flow.field(contact_.field).runway;
    d.any = d.runway >= 0;
    d.kind = RadioCallKind::TowerInUse;
    return d;
}

// Asked after it sent the player round: the pattern while the player climbs away.
Tower::Decision Tower::afterGoAround(const Look& look) {
    const int runway = approach_.brokeRunway >= 0 ? approach_.brokeRunway : approach_.closeRunway;
    if (look.player.vsFpm <= kClimbFpm || runway < 0 || !patternFlies(look, runway))
        return inUse(look);
    Decision d;
    d.any = true;
    d.kind = RadioCallKind::TowerPattern;
    d.runway = runway;
    return d;
}

// The clearance, with the number and, on the same runway, who to follow.
Tower::Decision Tower::land(const Look& look, int runway) const {
    Decision d;
    d.any = true;
    d.kind = RadioCallKind::TowerLand;
    d.runway = runway;
    const PlayerSeen& s = look.field(contact_.field).player.seen();
    if (s.doing != PlayerDoing::Arriving || !look.alongside(contact_.field, s.runway, runway))
        return d;
    const FieldRunways& runways = look.field(contact_.field).runways;
    const RunwayBook& book = look.scene.flow.book(contact_.field);
    const double etaS = look.etaS(contact_.field, runway);
    const auto elsewhere = [&](const BookEntry& o) { return look.elsewhere(o.id, runways); };
    const int number = book.numberFor(runway, etaS, elsewhere);
    d.number = number >= 2 ? number : 0;
    const BookEntry* e = book.aheadOfPlayer(runway, etaS, elsewhere);
    if (!e) return d;
    d.ahead = e->id & ~kLapBit;
    d.theirs = e->runway;
    int miles = 0;
    const RadioPlace place = look.placeOf(e->id, runways, e->runway, miles);
    if (e->runway == runway && place != RadioPlace::NotSaid) {
        d.place = place;
        d.who = d.ahead;
    }
    return d;
}

Tower::Decision Tower::decideAir(const Look& look) {
    const RadioField& field = look.field(contact_.field);
    const FieldRunways& runways = field.runways;
    const RunwayBook& book = look.scene.flow.book(contact_.field);
    const auto unable = [&](int runway) {
        const RunwayEnd& r = runways[runway];
        return type_ && ((type_->hardRunwayOnly && !r.hard) || mToFt(r.endM) < type_->minRunwayFt);
    };
    Decision d;
    d.any = true;
    const int r = lined_;
    int q = r;
    RadioPlace leg = RadioPlace::NotSaid;
    if (r < 0) q = look.legRunway(contact_.field, leg);

    const double etaS = r >= 0 ? look.etaS(contact_.field, r) : 0;
    if (r >= 0 && etaS - look.now <= kShortS) {
        const BookEntry* e = book.stillOn(
            r, etaS, [&](const BookEntry& o) { return look.onPavement(o.id, runways, r); });
        if (e) {
            d.kind = RadioCallKind::TowerGoAround;
            d.runway = r;
            d.place = RadioPlace::OnRunway;
            d.who = e->id & ~kLapBit;
            d.theirs = e->runway;
            return d;
        }
    }
    if (q >= 0 && unable(q)) {
        d.kind = RadioCallKind::TowerUnable;
        d.runway = q;
        return d;
    }
    // The clearance stands, wherever the player flies, until another runway is its own.
    if (contact_.cleared >= 0 && (q < 0 || q == contact_.cleared))
        return land(look, contact_.cleared);
    // Given up: no clearance while it is still flying away from it.
    if (approach_.ordered ||
        (approach_.said && approach_.brokeS >= 0 && look.now - approach_.brokeS <= kBrokenS))
        return afterGoAround(look);
    if (q < 0) return inUse(look);
    d.runway = q;
    d.kind = RadioCallKind::TowerContinue;

    const auto pavement = [&](const BookEntry& o) {
        return o.role == RunwayRole::OnRunway && look.onPavement(o.id, runways, q);
    };
    // Why, from one entry.
    const auto reason = [&](const BookEntry& o, RadioPlace place) {
        d.place = place;
        d.who = o.id & ~kLapBit;
        d.theirs = o.runway;
    };
    if (r >= 0) {
        if (!flyable(look, r)) return inUse(look);
        const BookEntry* e = book.landBlocker(r, etaS);
        if (!e) return land(look, r);
        if (e->role == RunwayRole::Final) {
            if (e->distNm >= kPlannedNm - 1 || look.elsewhere(e->id, runways)) return d;
            const Decision first = land(look, r);  // the number and who to follow
            if (first.number < 2) return d;
            d = first;
            d.kind = RadioCallKind::TowerNumber;
        } else if (pavement(*e)) {
            reason(*e, RadioPlace::OnRunway);
        } else if (e->role == RunwayRole::Departing) {
            reason(*e, RadioPlace::Departing);
        }
        return d;
    }
    // On base or downwind: what is on the runway, coming to it or leaving it.
    const BookEntry *on = nullptr, *coming = nullptr, *going = nullptr;
    double nearNm = 5;
    book.forConflicting(q, [&](const BookEntry& o) {
        int miles = 0;
        if (pavement(o))
            on = &o;
        else if (o.role == RunwayRole::Departing && look.slotOf(o.id) >= 0 && !book.gone(o))
            going = &o;
        else if (o.role == RunwayRole::Final && o.distNm <= nearNm &&
                 look.placeOf(o.id, runways, o.runway, miles) == RadioPlace::Final)
            coming = &o, nearNm = o.distNm;
    });
    if (on)
        reason(*on, RadioPlace::OnRunway);
    else if (coming)
        reason(*coming, RadioPlace::Final);
    else if (going)
        reason(*going, RadioPlace::Departing);
    return d;
}

Tower::Decision Tower::decideGround(const Look& look) {
    const RadioField& field = look.field(contact_.field);
    const FieldRunways& runways = field.runways;
    const PlayerView& p = look.player;
    const PlayerSeen& s = field.player.seen();
    // Ready's runway: the one the player is on or holds short of; midway along it, the direction of
    // the runway in use. A clearance stays with its runway until the player lines up with another.
    if (look.atRunway(contact_.field)) {
        int runway = s.runway;
        const int inUse = look.scene.flow.field(contact_.field).runway;
        if (s.doing == PlayerDoing::Holding && inUse >= 0 &&
            (runways[runway].opposite == inUse || runway == inUse)) {
            const RunwayEnd& r = runways[runway];
            const double share = (runways.position(runway, p.latDeg, p.lonDeg).alongM - r.startM) /
                                 (r.endM - r.startM);
            if (share > 1.0 / 3 && share < 2.0 / 3) runway = inUse;
        }
        const bool stays = promise_.airport == field.airport && runway != promise_.runway &&
                           !look.linedUpToGo(contact_.field, runway);
        ready_ = stays ? promise_.runway : runway;
    }
    const int q = ready_;
    if (q < 0 || p.gsKt >= kStillKt) return {};
    Decision d;
    d.any = true;
    d.runway = q;
    const RunwayEnd& r = runways[q];
    const double fromM =
        std::clamp(runways.position(q, p.latDeg, p.lonDeg).alongM, r.startM, r.endM);
    if (type_ &&
        ((type_->hardRunwayOnly && !r.hard) || mToFt(r.endM - fromM) < type_->minRunwayFt)) {
        d.kind = RadioCallKind::TowerUnable;
        return d;
    }
    d.kind = RadioCallKind::TowerTakeoff;
    if (promise_.airport == field.airport && promise_.runway == q) return d;
    const BookEntry* e = look.scene.flow.book(contact_.field).takeoffBlocker(q, look.now);
    if (!e) return d;
    d.kind = RadioCallKind::TowerHold;
    int miles = 0;
    if (e->role == RunwayRole::Final) {
        d.place = look.placeOf(e->id, runways, e->runway, miles);
    } else if (e->role == RunwayRole::Departing) {
        d.place = RadioPlace::Departing;
    } else if (look.onPavement(e->id, runways, q)) {
        d.place = RadioPlace::OnRunway;
    }
    if (d.place != RadioPlace::NotSaid) d.who = e->id & ~kLapBit, d.theirs = e->runway;
    return d;
}

// ---- what can be flown ---------------------------------------------------------------------------

// No steeper down to the runway than the type flies, and no terrain in that straight line.
bool Tower::flyable(const Look& look, int runway) {
    const Airport* airport = look.field(contact_.field).airport;
    if (airport == flyAirport_ && runway == flyRunway_ && look.now - flyS_ < kLookS - 1e-6)
        return flyOk_;
    flyAirport_ = airport;
    flyRunway_ = runway;
    flyS_ = look.now;
    const FieldRunways& runways = look.field(contact_.field).runways;
    const PlayerView& p = look.player;
    const RunwayPos at = runways.position(runway, p.latDeg, p.lonDeg);
    const double outM = -at.alongM, aimM = ftToM(kAimFt);
    const double downM = ftToM(p.altMslFt - runways.surfaceFt(runway, aimM));
    const double limit = type_ && type_->jet() ? kSteepJetRad : kSteepRad;
    flyOk_ = std::atan2(downM, outM + aimM) <= limit;
    const double thrFt = runways[runway].thrElevFt;
    for (double goneM = nmToM(kTerrainStepNm);
         flyOk_ && terrain_ && outM - goneM > nmToM(kTerrainFreeNm);
         goneM += nmToM(kTerrainStepNm)) {
        const double share = goneM / outM;
        const LatLon ll = runways.at(runway, at.alongM + goneM, at.rightM * (1 - share));
        const double lineFt = p.altMslFt + share * (thrFt - p.altMslFt);
        flyOk_ = mToFt(terrain_->elevationM(ll.latDeg, ll.lonDeg)) <= lineFt - kTerrainGapFt;
    }
    return flyOk_;
}

// Whether the player's type can fly the pattern of this runway, 500 ft over the terrain.
bool Tower::patternFlies(const Look& look, int runway) {
    const Airport* airport = look.field(fieldAt_).airport;
    if (airport == patternAirport_ && runway == patternRunway_) return patternOk_;
    patternAirport_ = airport;
    patternRunway_ = runway;
    patternOk_ = false;
    if (!type_) return false;
    static const FlatTerrain kFlat;
    const FieldRunways& runways = look.field(fieldAt_).runways;
    const FlowSite site{&runways, runway, type_, terrain_ ? terrain_ : &kFlat, surface_};
    AirPath path;
    patternOk_ = patternPath(site, 0.5 * runways[runway].endM, 0, 0, path);
    return patternOk_;
}

// ---- speaking ------------------------------------------------------------------------------------

// The traffic of a decision, as it is said now.
void Tower::trafficFacts(const Look& look, const Decision& d, RadioFacts& out) const {
    out.place = d.place;
    if (d.place == RadioPlace::NotSaid) return;
    const FieldRunways& runways = look.field(fieldAt_).runways;
    if (d.place == RadioPlace::Final) {
        int miles = 0;
        look.placeOf(d.who, runways, d.theirs, miles);
        out.placeMiles = miles >= 2 ? miles : 0;
    }
    // Named when it is another runway, not the same one from its other end.
    if (d.theirs >= 0 && d.theirs != d.runway && runways[d.runway].opposite != d.theirs)
        std::snprintf(out.placeRunway, sizeof out.placeRunway, "%s",
                      runways.airport()->runways[static_cast<std::size_t>(d.theirs)].ident.c_str());
}

// Where the player is, in its own words (card A9 step 3).
int Tower::playerPlace(const Look& look, RadioFacts& out) const {
    const RadioField& field = look.field(fieldAt_);
    const Airport& airport = *field.airport;
    if (lined_ >= 0) {
        const RunwayPos p = field.runways.position(lined_, look.player.latDeg, look.player.lonDeg);
        const int miles = static_cast<int>(std::lround(mToNm(-p.alongM)));
        out.place = RadioPlace::Final;
        out.placeMiles = miles >= 2 ? miles : 0;
        return lined_;
    }
    RadioPlace leg = RadioPlace::NotSaid;
    const int q = look.legRunway(fieldAt_, leg);
    if (q >= 0) {
        out.place = leg;
        return q;
    }
    const double nm = look.nmTo(airport);
    if (nm <= kOverheadNm) {
        out.place = RadioPlace::Overhead;
        return -1;
    }
    const double magDeg =
        wrap360(radToDeg(initialBearingTrueRad(airport.latDeg, airport.lonDeg, look.player.latDeg,
                                               look.player.lonDeg)) -
                field.magVarDeg);
    out.place = RadioPlace::MilesOut;
    out.placeMiles = std::max(1, static_cast<int>(std::lround(nm)));
    out.placeCompass8 = static_cast<int>(std::lround(magDeg / 45)) % 8;
    return -1;
}

void Tower::stamp(const Look& look, int runway, RadioCall& call, RadioFacts& facts) {
    const RadioField& field = look.field(fieldAt_);
    call.serial = 0x80000000u | ++serial_;  // never one of the watch's
    call.kind = facts.kind;
    call.aircraftId = kPlayerId;
    call.field = fieldAt_;
    call.airport = field.airport;
    call.runway = runway;
    call.eventS = look.now;
    std::snprintf(facts.station, sizeof facts.station, "%s", field.name);
    std::snprintf(facts.callSign, sizeof facts.callSign, "%s", callSign_);
    if (runway >= 0)
        std::snprintf(facts.runway, sizeof facts.runway, "%s",
                      field.airport->runways[static_cast<std::size_t>(runway)].ident.c_str());
}

// The player begins to say a call: the contact is there from now.
void Tower::begin(const Look& look, PlayerCall call, RadioFacts& out) {
    if (call == PlayerCall::OtherTower) {
        fieldAt_ = other_;
        other_ = -1;  // it is the one called, not another, until the next tick finds one
        lined_ = look.linedUp(fieldAt_, -1);
    }
    const Airport* airport = look.field(fieldAt_).airport;
    // A new one: another field, or ready again after a flight.
    if (contact_.airport != airport || (call == PlayerCall::Ready && contact_.flew)) {
        endContact();
        contact_.airport = airport;
        contact_.field = fieldAt_;
    }
    switch (call) {
    case PlayerCall::Inbound:
    case PlayerCall::OtherTower:
        contact_.option = false;  // the words are the button's: this one takes the option back
        out.kind = RadioCallKind::PlayerInbound;
        break;
    case PlayerCall::Option:
        contact_.option = true;
        out.kind = RadioCallKind::PlayerInbound;
        break;
    case PlayerCall::Ready:
        contact_.departing = true;
        out.kind = RadioCallKind::PlayerReady;
        break;
    case PlayerCall::GoingAround:
        // The landing clearance and what was told of this approach end here: the next one is new.
        approach_.said = true;
        contact_.cleared = -1;
        contact_.numbered = contact_.follow = 0;
        out.kind = RadioCallKind::PlayerGoingAround;
        break;
    case PlayerCall::SayAgain: out.kind = RadioCallKind::PlayerSayAgain; break;
    default: out.kind = RadioCallKind::PlayerLeaving; break;
    }
    if (out.kind == RadioCallKind::PlayerInbound) out.option = contact_.option;
    due_ = {call, -1};
}

// The tower says the decision: what that does.
void Tower::answer(const Look& look, const Decision& d, bool asked, RadioFacts& out) {
    out.kind = d.kind;
    const Airport& airport = *look.field(fieldAt_).airport;
    switch (d.kind) {
    case RadioCallKind::TowerLand:
    case RadioCallKind::TowerNumber:
        out.number = d.number;
        out.option = d.kind == RadioCallKind::TowerLand && contact_.option;
        // Not again who to follow, unless asked.
        if (d.kind == RadioCallKind::TowerLand && !asked && d.ahead != 0 &&
            d.ahead == contact_.numbered) {
            out.number = 0;
        } else if (d.who != 0) {
            const TrafficAircraft& a =
                look.scene.traffic.aircraft()[static_cast<std::size_t>(look.slotOf(d.who))];
            radioTypeName(look.scene.traffic.type(a.typeIndex).id, out.followType);
            trafficFacts(look, d, out);
        }
        if (d.ahead != 0) contact_.follow = d.ahead;
        if (d.kind == RadioCallKind::TowerNumber) {
            contact_.numbered = d.ahead;
        } else {
            contact_.cleared = d.runway;
        }
        break;
    case RadioCallKind::TowerTakeoff:
        promise_ = {&airport, d.runway};
        awayS_ = -1;
        contact_.takeoff = d.runway;
        break;
    case RadioCallKind::TowerContinue:
    case RadioCallKind::TowerHold:
        trafficFacts(look, d, out);
        if (d.kind == RadioCallKind::TowerHold)
            out.onRunway = playerOnPavement(look.field(fieldAt_).runways, d.runway, look.player);
        break;
    case RadioCallKind::TowerGoAround:
        out.place = RadioPlace::OnRunway;
        approach_.ordered = approach_.said = true;
        contact_.cleared = -1;
        break;
    case RadioCallKind::TowerPattern:
        out.side = rightTraffic(airport, airport.runways[static_cast<std::size_t>(d.runway)].ident)
                       ? 1
                       : -1;
        break;
    case RadioCallKind::TowerUnable: {
        const RunwayEnd& r = look.field(fieldAt_).runways[d.runway];
        out.notPaved = type_->hardRunwayOnly && !r.hard;
        break;
    }
    default: break;
    }
    if (d.kind == RadioCallKind::TowerLand || d.kind == RadioCallKind::TowerTakeoff ||
        d.kind == RadioCallKind::TowerInUse)
        radioWind(surface_, look.field(fieldAt_).magVarDeg, out.windFromMagDeg, out.windKt);
    contact_.heard = true;
    due_ = {};
    volunteers_ = false;
}

bool Tower::next(const RadioScene& scene, const RadioWatch& watch, const TowerFrequency& frequency,
                 RadioCall& call, RadioFacts& facts) {
    const Look look(scene, watch);
    if (!speak(look, frequency, call, facts)) return false;
    listCalls(look);  // what is said changes what there is to call
    return true;
}

bool Tower::speak(const Look& look, const TowerFrequency& frequency, RadioCall& call,
                  RadioFacts& facts) {
    if (due_.to != PlayerCall::None) {
        // The first time round the frequency is busy with the call itself.
        if (due_.saidS < 0) due_.saidS = frequency.freeS;
        if (look.now - due_.saidS > kTowerLateS) due_ = {};
    }
    if (frequency.quiet) return false;
    const bool free = look.now >= frequency.freeS + kTowerReplyS - 1e-6;
    const bool sure = decision_.any && look.now - decisionS_ >= kTowerSureS - 1e-6;
    // Low on the landing only GO AROUND is left to say.
    const bool goAround = volunteers_ && sure && fieldAt_ == contact_.field &&
                          decision_.kind == RadioCallKind::TowerGoAround &&
                          (!frequency.landing || look.player.altAglFt >= kTowerGoAroundAglFt);
    facts = RadioFacts{};

    if (goAround && due_.to == PlayerCall::None) {
        if (look.now < frequency.freeS - 1e-6) return false;
        const Decision d = decision_;
        answer(look, d, false, facts);
        stamp(look, d.runway, call, facts);
        return true;
    }
    if (frequency.yield) return false;
    if (pending_ != PlayerCall::None && due_.to == PlayerCall::None) {
        if (!free || frequency.landing) return false;
        const PlayerCall said = pending_;
        pending_ = PlayerCall::None;
        begin(look, said, facts);
        int runway = -1;
        if (facts.kind == RadioCallKind::PlayerInbound) {
            runway = playerPlace(look, facts);
        } else if (said == PlayerCall::Ready) {
            ready_ = -1;
            decideGround(look);
            runway = ready_;
        } else if (said == PlayerCall::GoingAround) {
            runway = approach_.brokeRunway;
        }
        stamp(look, runway, call, facts);
        return true;
    }
    if (due_.to != PlayerCall::None) {
        if (!free) return false;
        if (frequency.landing && !goAround) return false;
        Decision d = decision_;
        if (due_.to == PlayerCall::GoingAround || due_.to == PlayerCall::Leaving) {
            d = Decision{};
            d.any = true;
            const int runway = approach_.brokeRunway;
            if (due_.to == PlayerCall::GoingAround && runway >= 0 && patternFlies(look, runway)) {
                d.kind = RadioCallKind::TowerPattern;
                d.runway = runway;
            }
        } else if (!sure) {
            if (look.now - due_.saidS < kTowerAnswerS - 1e-6) return false;
            d = Decision{};
            d.any = true;
        }
        const bool left = due_.to == PlayerCall::Leaving;
        answer(look, d, true, facts);
        stamp(look, d.runway, call, facts);
        if (left) endContact();
        return true;
    }
    if (!volunteers_ || !sure || !free || frequency.landing || fieldAt_ != contact_.field)
        return false;
    if (decision_.kind == RadioCallKind::TowerGoAround) return false;  // said above, or too low
    const Decision d = decision_;
    answer(look, d, false, facts);
    stamp(look, d.runway, call, facts);
    return true;
}

}  // namespace fsim::traffic

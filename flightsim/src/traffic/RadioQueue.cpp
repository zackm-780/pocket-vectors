#include "traffic/RadioQueue.h"

#include <algorithm>
#include <numeric>

#include "core/Geo.h"
#include "core/Units.h"

namespace fsim::traffic {
namespace {

constexpr double kSwitchNm = 2;  // another field must be this much nearer
constexpr float kRolledOutKt = 30;
constexpr float kClimbsAwayFpm = 300;
constexpr float kOffAgainFt = 50;

// How much the player has to do with a field. 2: on or beside one of its runways, or flying to or
// from one. 1: in its pattern, which is no more than near and low. 0: passing, or on the ground
// elsewhere.
int claimOf(const PlayerSeen& s) {
    if (s.doing == PlayerDoing::InPattern) return 1;
    return s.doing == PlayerDoing::Passing || s.runway < 0 ? 0 : 2;
}

std::size_t index(RadioDrop d) {
    return static_cast<std::size_t>(d);
}

}  // namespace

double radioTalkS(const RadioText& text) {
    return std::max(kRadioMinTalkS, text.chars() / kRadioCharsPerS);
}

const char* radioDropName(RadioDrop d) {
    static constexpr const char* kNames[] = {"untrue", "old",   "silenced",
                                             "full",   "newer", "other field"};
    static_assert(sizeof kNames / sizeof kNames[0] == kRadioDrops);
    return kNames[static_cast<int>(d)];
}

unsigned RadioCounts::droppedCount() const {
    return std::accumulate(dropped.begin(), dropped.end(), 0u);
}

// ---- the queue ----------------------------------------------------------------------------------

void RadioQueue::clear() {
    *this = RadioQueue();
}

void RadioQueue::add(const RadioCall& call, int priority, double nowS) {
    for (int i = 0; i < count_; ++i) {
        if (waiting_[static_cast<std::size_t>(i)].call.aircraftId != call.aircraftId) continue;
        ++counts_.dropped[index(RadioDrop::Newer)];
        take(i);
        break;
    }
    if (count_ < kRadioWaiting) {
        waiting_[static_cast<std::size_t>(count_++)] = {call, priority, nowS};
        return;
    }
    ++counts_.dropped[index(RadioDrop::Full)];
    Waiting& least =
        *std::max_element(waiting_.begin(), waiting_.end(), [](const Waiting& a, const Waiting& b) {
            return a.priority != b.priority ? a.priority < b.priority : a.sinceS > b.sinceS;
        });
    if (priority <= least.priority) least = {call, priority, nowS};
}

void RadioQueue::dropAll(RadioDrop why) {
    counts_.dropped[index(why)] += static_cast<unsigned>(count_);
    count_ = 0;
}

void RadioQueue::dropOld(double nowS, bool silent) {
    for (int i = count_ - 1; i >= 0; --i) {
        if (!old(waiting_[static_cast<std::size_t>(i)], nowS)) continue;
        ++counts_.dropped[index(silent ? RadioDrop::Silenced : RadioDrop::Old)];
        take(i);
    }
}

bool RadioQueue::old(const Waiting& w, double nowS) {
    return nowS - w.sinceS > kRadioMaxAgeS + kRadioEpsS;
}

bool RadioQueue::lately(const Waiting& w, double nowS) const {
    return std::any_of(said_.begin(), said_.end(), [&](const Said& s) {
        return s.aircraftId == w.call.aircraftId &&
               nowS - s.startS < kRadioAircraftGapS - kRadioEpsS;
    });
}

bool RadioQueue::underLimit(double nowS) const {
    // said_[begun_ % n] is the oldest of the last n.
    return begun_ < kRadioPerMinute ||
           nowS - said_[begun_ % kRadioPerMinute].startS >= 60 - kRadioEpsS;
}

int RadioQueue::pick(double nowS, const RadioCallKind* only) const {
    int best = -1;
    for (int i = 0; i < count_; ++i) {
        const Waiting& w = waiting_[static_cast<std::size_t>(i)];
        if ((only && w.call.kind != *only) || lately(w, nowS)) continue;
        const Waiting* b = best < 0 ? nullptr : &waiting_[static_cast<std::size_t>(best)];
        if (!b || w.priority < b->priority || (w.priority == b->priority && w.sinceS < b->sinceS))
            best = i;
    }
    return best;
}

void RadioQueue::take(int i) {
    std::copy(waiting_.begin() + i + 1, waiting_.begin() + count_, waiting_.begin() + i);
    --count_;
}

void RadioQueue::begin(const RadioCall& call, double nowS, double talkS) {
    ++counts_.said;
    said_[begun_++ % kRadioPerMinute] = {call.aircraftId, nowS};
    freeS_ = nowS + talkS + kRadioGapS;
    goAroundFreeS_ = playerSays(call.kind) || towerToPlayer(call.kind) ? nowS + talkS : freeS_;
}

// ---- the radio ----------------------------------------------------------------------------------

void Radio::setChatter(RadioChatter chatter) {
    if (chatter == chatter_) return;
    if (chatter == RadioChatter::Off) {
        queue_.dropAll(RadioDrop::Silenced);
        tower_.off();  // A9
        showing_ = false;
    } else if (chatter_ == RadioChatter::Off) {
        watch_.forget();
        station_ = -1;
        stationAirport_ = nullptr;
        landing_ = false;
        high_ = true;
    }
    chatter_ = chatter;
}

void Radio::reset(const RadioConditions& conditions) {
    watch_.configure(conditions);
    tower_.configure(conditions);
    if (chatter_ == RadioChatter::Off) tower_.off();
    queue_.clear();
    station_ = -1;
    stationAirport_ = nullptr;
    landing_ = showing_ = false;
    high_ = true;
    logged_ = 0;
}

// The field on the frequency: the nearest of the active ones with a runway in use that the player
// has most to do with, and the last one stays until another is kSwitchNm nearer. Distance alone
// would give a long final to a small field that it passes.
int Radio::nearestField(const AirportFlow& flow, const PlayerView& player) const {
    int best = -1, kept = -1, most = 0;
    double bestNm = 0, keptNm = 0;
    for (int i = 0; i < kMaxFlowFields; ++i) {
        const FlowField& f = flow.field(i);
        if (!f.airport || !f.active || f.runway < 0) continue;
        const int claim = claimOf(watch_.field(i).player.seen());
        if (claim < most) continue;
        if (claim > most) most = claim, best = kept = -1;
        const double nm = mToNm(
            greatCircleDistM(player.latDeg, player.lonDeg, f.airport->latDeg, f.airport->lonDeg));
        if (f.airport == stationAirport_) kept = i, keptNm = nm;
        if (best < 0 || nm < bestNm) best = i, bestNm = nm;
    }
    return kept >= 0 && keptNm - bestNm <= kSwitchNm ? kept : best;
}

int Radio::priority(const RadioCall& call, const RadioScene& scene) const {
    const int mine = watch_.playerRunway(call.field, scene.flow);
    if (mine >= 0 && watch_.field(call.field).runways.conflict(call.runway, mine)) return 0;
    const TrafficPose& p =
        scene.traffic.aircraft()[static_cast<std::size_t>(scene.traffic.slotOf(call.aircraftId))]
            .cur;
    const double nm =
        mToNm(greatCircleDistM(scene.player.latDeg, scene.player.lonDeg, p.latDeg, p.lonDeg));
    return nm <= kRadioNearNm ? 1 : 2;
}

// Whether nothing is to be said now. The player's landing begins low on final after it has been
// higher up, so a takeoff is none, and lasts until it has rolled out or has gone away again.
bool Radio::silent(const RadioInputs& in) {
    const PlayerView& p = in.player;
    if (p.onGround) {
        high_ = false;
        if (p.gsKt <= kRolledOutKt) landing_ = false;
    } else if (p.altAglFt > kRadioQuietAglFt) {
        high_ = true;
        landing_ = false;
    } else if (high_ && in.playerOnFinal && p.altAglFt < kRadioQuietAglFt) {
        landing_ = true;
    } else if (p.vsFpm > kClimbsAwayFpm && (high_ ? !in.playerOnFinal : p.altAglFt > kOffAgainFt)) {
        landing_ = false;  // gone around, or off again after a touch and go: more than a bounce
    }
    return in.gpwsTalks || in.timeScale > 1 || station_ < 0 || landing_;
}

// A9: in contact with a tower the frequency stays with its airport.
void Radio::tune(const AirportFlow& flow, int field) {
    station_ = field;
    const Airport* airport = station_ < 0 ? nullptr : flow.field(station_).airport;
    if (airport != stationAirport_) queue_.dropAll(RadioDrop::OtherField);
    stationAirport_ = airport;
}

void Radio::tick(TrafficSystem& traffic, const AirportFlow& flow, const RadioInputs& in) {
    if (chatter_ == RadioChatter::Off) return;
    const RadioScene scene{traffic, flow, in.player, in.simTimeS};
    if (showing_ && in.simTimeS >= log(0).endS()) showing_ = false;

    RadioWatch::Calls calls;
    const int n = watch_.update(scene, calls);

    // After the watch: what it has seen of the player is then of the flow's airports.
    const int nearest = nearestField(flow, in.player);
    tower_.update(scene, watch_, nearest);  // A9
    tune(flow, tower_.field() >= 0 ? tower_.field() : nearest);

    for (int i = 0; i < n; ++i) {
        const RadioCall& c = calls[static_cast<std::size_t>(i)];
        if (c.field != station_) continue;
        const int rank = priority(c, scene);
        // KEY leaves the others for later, not for good: a clearance comes 5 NM from the
        // threshold, which is farther than that from a player on the apron.
        if (chatter_ == RadioChatter::Full || rank <= 1)
            queue_.add(c, rank, in.simTimeS);
        else
            watch_.later(c);
    }

    // A9: the player and the tower first, without the queue's limits; the others wait for them.
    const bool quiet = silent(in);
    TowerFrequency frequency;
    if (logged_ > 0) frequency.freeS = log(0).startS + log(0).talkS;
    frequency.quiet = in.gpwsTalks || in.timeScale > 1;
    frequency.landing = landing_;
    const auto stillTrue = [&](const RadioCall& c) { return watch_.stillTrue(c, scene); };
    // But a GO AROUND of the traffic is not to grow old behind them: it goes before everything
    // they say to each other, but for the tower's GO AROUND to the player.
    static constexpr RadioCallKind kGoAround = RadioCallKind::GoAround;
    frequency.yield =
        !quiet && !tower_.sendsRound() && queue_.holds(kGoAround, in.simTimeS, stillTrue);
    RadioCall call;
    RadioFacts facts;
    if (tower_.next(scene, watch_, frequency, call, facts)) {
        if (call.field != station_) tune(flow, call.field);  // another tower is called
        begin(call, facts, in.simTimeS);
    } else if ((!tower_.busy() || frequency.yield) &&
               queue_.next(in.simTimeS, quiet, stillTrue, call,
                           tower_.busy() ? &kGoAround : nullptr)) {
        watch_.facts(call, scene, facts);
        begin(call, facts, in.simTimeS);
        watch_.said(call);
        traffic.pinUntil(call.aircraftId, in.simTimeS + kRadioPinS);
    }
    // A9: the one the player follows stays.
    if (tower_.follows() != 0) traffic.pinUntil(tower_.follows(), in.simTimeS + kRadioPinS);
}

void Radio::begin(const RadioCall& call, const RadioFacts& facts, double nowS) {
    RadioExchange& e = log_[count_ % kRadioLog];
    e.call = call;
    e.facts = facts;
    radioText(e.facts, e.text);
    e.startS = nowS;
    e.talkS = talkTime_ ? talkTime_->talkS(call, e.facts) : 0;  // A8
    if (!(e.talkS > 0)) e.talkS = radioTalkS(e.text);
    ++count_;
    logged_ = std::min(logged_ + 1, kRadioLog);
    showing_ = true;
    queue_.begin(call, nowS, e.talkS);
}

}  // namespace fsim::traffic

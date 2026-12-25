#include "traffic/RunwayBook.h"

#include <algorithm>
#include <cmath>

#include "core/Units.h"

namespace fsim::traffic {
namespace {

// Between traffic (TRAFFIC.md section 7).
constexpr double kLandGapS = 90, kLandHeavyS = 120;
constexpr double kTakeoffGapS = 60, kTakeoffHeavyS = 120;
constexpr double kTakeoffArrivalNm = 2.5;
constexpr double kAheadFt = 6000;  // lifting off this far ahead: the runway is free
// Around the player.
constexpr double kOnLongS = 60;                      // on the runway this long: it may stay
constexpr double kOnNearS = 60, kOnLongNearS = 150;  // no ETA this close while it is there
constexpr double kAheadOfS = 75, kOppositeS = 120;   // an arrival in front of the player's
constexpr double kClearBeforeS = 30;                 // ... or off the runway this long before
constexpr double kLandedS = 60;                      // the player's landing, to off the runway
constexpr double kSlotS = 90, kSlotEveryS = kSlotS + 180;
constexpr double kShortNm = 2;  // arrivals this close land before the first slot
constexpr double kPatternNm = 3, kPatternSpareS = 30;
constexpr double kBusyNm = 5;
constexpr float kHeavySpanM = 40;  // (start)
// A9: the player cleared by the tower.
constexpr double kPromiseS = 75;    // no landing this close while it holds its takeoff clearance
constexpr double kOffBeforeS = 10;  // off the runway before the player lands
constexpr double kClearedArrivalNm = 2.5, kClearedS = 90;  // and no arrival this close to start
// Runway in use.
constexpr double kWindKt = 5, kTieKt = 1;
constexpr double kShortFrac = 0.6;  // of the longest: long enough to be chosen
constexpr double kRecentS = 180;

double landGapS(bool heavy) {
    return heavy ? kLandHeavyS : kLandGapS;
}
double takeoffGapS(bool heavy) {
    return heavy ? kTakeoffHeavyS : kTakeoffGapS;
}
bool onPavementRole(RunwayRole r) {
    return r == RunwayRole::OnRunway || r == RunwayRole::Departing;
}
// From when a follower may cross the threshold behind this one.
double freeFromS(const BookEntry& e) {
    const bool landed = e.role != RunwayRole::Departing && e.etaS > 0;
    return landed ? std::max(e.clearS, e.etaS + landGapS(e.heavy)) : e.clearS;
}

// Who of two on final is in front: the earlier ETA, then the lower id.
bool isAhead(const BookEntry& o, double etaS, std::uint32_t id) {
    return o.etaS < etaS || (o.etaS == etaS && o.id < id);
}

}  // namespace

// What stands in the way at one time: the first reason, and the latest time one of them ends.
struct RunwayBook::Verdict {
    BookReason why = BookReason::None;
    double untilS = 0;
    void no(BookReason reason, double endsS) {
        if (why == BookReason::None) why = reason;
        untilS = std::max(untilS, endsS);
    }
};

void RunwayBook::reset(const FieldRunways* runways) {
    *this = RunwayBook();
    runways_ = runways;
}

bool RunwayBook::conflicts(int a, int b) const {
    return a >= 0 && b >= 0 && runways_->conflict(a, b);
}

bool RunwayBook::gone(const BookEntry& e) const {
    if (e.role != RunwayRole::Departing || !e.airborne) return false;
    const RunwayEnd& r = (*runways_)[e.runway];
    return e.aheadFt > std::min(kAheadFt, mToFt(r.endM - r.startM));
}

// The rules between two aircraft of the traffic, whatever the time.
BookReason RunwayBook::clash(const BookEntry& a, const BookEntry& b) const {
    if (!conflicts(a.runway, b.runway)) return BookReason::None;
    const bool aOn = onPavementRole(a.role) && !gone(a), bOn = onPavementRole(b.role) && !gone(b);
    if (aOn && bOn) return BookReason::Occupied;
    const bool aFinal = a.role == RunwayRole::Final, bFinal = b.role == RunwayRole::Final;
    if ((aFinal && (bFinal || bOn)) || (bFinal && aOn)) {
        const bool aLeads = !aFinal || (bFinal && a.etaS <= b.etaS);
        const BookEntry& lead = aLeads ? a : b;
        const BookEntry& next = aLeads ? b : a;
        if (next.etaS < lead.clearS) return BookReason::Occupied;
        if (next.etaS < freeFromS(lead)) return BookReason::Gap;
    }
    if (a.role == RunwayRole::Departing && b.role == RunwayRole::Departing) {
        const BookEntry& first = a.sinceS <= b.sinceS ? a : b;
        if (std::fabs(a.sinceS - b.sinceS) < takeoffGapS(first.heavy)) return BookReason::Gap;
    }
    return BookReason::None;
}

bool RunwayBook::valid(const BookEntry& e) const {
    return runways_ && e.id != 0 && e.id != kPlayerId && e.runway >= 0 &&
           e.runway < runways_->count();
}

bool RunwayBook::accepts(const BookEntry& e, const BookEntry* old) const {
    if (!valid(e)) return false;
    // Lining up or starting to roll is where an arrival has to be far enough out.
    const bool takingOffNow =
        onPavementRole(e.role) && (!old || old->role == RunwayRole::HoldShort);
    for (int i = 0; i < count_; ++i) {
        const BookEntry& o = entries_[static_cast<std::size_t>(i)];
        if (o.id == e.id) continue;
        if (clash(e, o) != BookReason::None) return false;
        if (takingOffNow && o.role == RunwayRole::Final && conflicts(e.runway, o.runway) &&
            o.distNm < kTakeoffArrivalNm)
            return false;
    }
    return true;
}

const BookEntry* RunwayBook::find(std::uint32_t id) const {
    for (int i = 0; i < count_; ++i)
        if (entries_[static_cast<std::size_t>(i)].id == id)
            return &entries_[static_cast<std::size_t>(i)];
    return nullptr;
}

bool RunwayBook::add(const BookEntry& entry) {
    return !find(entry.id) && accepts(entry, nullptr) && observe(entry);
}

bool RunwayBook::update(const BookEntry& entry) {
    const BookEntry* old = find(entry.id);
    return old && accepts(entry, old) && observe(entry);
}

bool RunwayBook::observe(const BookEntry& entry) {
    const BookEntry* old = find(entry.id);
    if (!valid(entry) || (!old && count_ == kMaxBookEntries)) return false;
    const std::size_t i =
        old ? static_cast<std::size_t>(old - entries_.data()) : static_cast<std::size_t>(count_++);
    entries_[i] = entry;
    return true;
}

void RunwayBook::remove(std::uint32_t id) {
    if (const BookEntry* e = find(id))
        entries_[static_cast<std::size_t>(e - entries_.data())] =
            entries_[static_cast<std::size_t>(--count_)];
}

void RunwayBook::prune(double nowS) {
    for (int i = count_ - 1; i >= 0; --i) {
        const BookEntry& e = entries_[static_cast<std::size_t>(i)];
        if (gone(e) && nowS >= e.sinceS + takeoffGapS(e.heavy)) remove(e.id);
    }
}

void RunwayBook::setPlayer(const PlayerSeen& seen, const PlayerView& player, double nowS) {
    player_ = seen;
    playerGsKt_ = player.gsKt;
    playerHeavy_ = player.wingspanM > kHeavySpanM;
    double nearM = 1e9, alongM = 0, ownM = 1e9;
    for (int i = 0; i < runways_->count(); ++i) {
        const RunwayPos p = runways_->position(i, player.latDeg, player.lonDeg);
        const double thrM = std::hypot(p.alongM, p.rightM);
        nearM = std::min(nearM, thrM);
        if (i == seen.runway) alongM = p.alongM, ownM = thrM;
    }
    playerNearM_ = nearM;
    playerDistNm_ = mToNm(ownM);

    bool has = seen.doing == PlayerDoing::OnRunway;
    if (seen.doing == PlayerDoing::Departing) {
        const RunwayEnd& r = (*runways_)[seen.runway];
        const double aheadM = alongM - r.startM;
        has = player.onGround || (alongM <= r.endM && mToFt(aheadM) <= kAheadFt);
        departRunway_ = seen.runway;
        departS_ = seen.sinceS;
    }
    if (!has)
        onSinceS_ = -1;
    else if (onSinceS_ < 0)
        onSinceS_ = seen.sinceS;

    const int beside = seen.doing == PlayerDoing::Holding ? seen.runway : -1;
    if (beside >= 0 && !conflicts(beside, slotRunway_)) {
        // The first slot starts when those close in have landed and are off.
        slotS_ = nowS;
        for (int i = 0; i < count_; ++i) {
            const BookEntry& e = entries_[static_cast<std::size_t>(i)];
            const bool close = e.role == RunwayRole::Final && e.distNm <= kShortNm;
            if (conflicts(beside, e.runway) && (close || e.role == RunwayRole::OnRunway))
                slotS_ = std::max(slotS_, e.clearS);
        }
    }
    slotRunway_ = beside;
}

// Whether [fromS, toS] meets one of the slots kept for the player holding short.
bool RunwayBook::inPlayersSlot(double fromS, double toS, double& endS) const {
    if (toS < slotS_) return false;
    const double startS = slotS_ + std::floor((toS - slotS_) / kSlotEveryS) * kSlotEveryS;
    endS = startS + kSlotS;
    return fromS < endS;
}

bool RunwayBook::playerArrivingAt(int runway) const {
    return player_.doing == PlayerDoing::Arriving && conflicts(runway, player_.runway);
}

// A9: why the runway is kept for a cleared player, as it is true: on it, leaving it, or beside it.
BookReason RunwayBook::promiseReason(int runway) const {
    if (onSinceS_ < 0 || !conflicts(runway, player_.runway)) return BookReason::PlayerWaiting;
    return player_.doing == PlayerDoing::Departing ? BookReason::PlayerDeparting
                                                   : BookReason::PlayerOnRunway;
}

// What stands in the way of crossing the threshold at etaS.
void RunwayBook::landing(const BookEntry& e, double etaS, double nowS, bool aheadOnly,
                         Verdict& v) const {
    const double occupiedS = std::max(0.0, e.clearS - e.etaS);
    if (onSinceS_ >= 0 && conflicts(e.runway, player_.runway)) {
        const double nearS = nowS - onSinceS_ < kOnLongS ? kOnNearS : kOnLongNearS;
        if (etaS < nowS + nearS)
            v.no(player_.doing == PlayerDoing::Departing ? BookReason::PlayerDeparting
                                                         : BookReason::PlayerOnRunway,
                 nowS + nearS);
    }
    if (playerArrivingAt(e.runway)) {
        const bool opposite = (*runways_)[e.runway].opposite == player_.runway;
        const double frontS =
            std::max(opposite ? kOppositeS : kAheadOfS, occupiedS + kClearBeforeS);
        const double behindS = landGapS(playerHeavy_);
        if (etaS + frontS > player_.etaS && etaS < player_.etaS + behindS)
            v.no(BookReason::PlayerArriving, player_.etaS + behindS);
    }
    if (conflicts(e.runway, promised_) && etaS < nowS + kPromiseS)
        v.no(promiseReason(e.runway), nowS + kPromiseS);
    double slotEndS = 0;
    const bool close = e.distNm > 0 && e.distNm <= kShortNm;
    if (slotRunway_ >= 0 && !close && conflicts(e.runway, slotRunway_) &&
        inPlayersSlot(etaS, etaS + occupiedS, slotEndS))
        v.no(BookReason::PlayerWaiting, slotEndS);

    BookEntry mine = e;
    mine.role = RunwayRole::Final;
    mine.etaS = etaS;
    mine.clearS = etaS + occupiedS;
    for (int i = 0; i < count_; ++i) {
        const BookEntry& o = entries_[static_cast<std::size_t>(i)];
        const bool behind = o.role == RunwayRole::Final && !isAhead(o, etaS, e.id);
        if (o.id == e.id || (aheadOnly && behind)) continue;
        const BookReason why = clash(mine, o);
        if (why != BookReason::None) v.no(why, freeFromS(o));
    }
}

// What stands in the way of starting at startS.
void RunwayBook::takingOff(const BookEntry& e, double startS, double nowS, double rollS,
                           Verdict& v) const {
    if (onSinceS_ >= 0 && conflicts(e.runway, player_.runway))
        v.no(player_.doing == PlayerDoing::Departing ? BookReason::PlayerDeparting
                                                     : BookReason::PlayerOnRunway,
             nowS + kOnNearS);
    if (conflicts(e.runway, promised_)) v.no(promiseReason(e.runway), nowS + kPromiseS);
    if (conflicts(e.runway, departRunway_)) {
        const double freeS = departS_ + takeoffGapS(playerHeavy_);
        if (startS < freeS) v.no(BookReason::PlayerDeparting, freeS);
    }
    if (playerArrivingAt(e.runway)) {
        const double landedS = player_.etaS + kLandedS;
        if ((startS == nowS || startS < landedS) && startS + rollS > player_.etaS - kClearBeforeS)
            v.no(BookReason::PlayerArriving, landedS);
    }
    if (player_.doing == PlayerDoing::InPattern && playerNearM_ <= nmToM(kPatternNm) &&
        rollS + kPatternSpareS >= playerNearM_ / ktToMps(std::max(playerGsKt_, 30.0)))
        v.no(BookReason::PlayerArriving, nowS + kPatternSpareS);
    double slotEndS = 0;
    if (slotRunway_ >= 0 && conflicts(e.runway, slotRunway_) &&
        inPlayersSlot(startS, startS + rollS, slotEndS))
        v.no(BookReason::PlayerWaiting, slotEndS);

    for (int i = 0; i < count_; ++i) {
        const BookEntry& o = entries_[static_cast<std::size_t>(i)];
        if (o.id == e.id || !conflicts(e.runway, o.runway)) continue;
        const bool done = startS > nowS && o.clearS <= startS;
        if (o.role == RunwayRole::Final) {
            if (!done && (o.distNm < kTakeoffArrivalNm || o.etaS < startS + rollS))
                v.no(BookReason::ArrivalClose, o.clearS);
        } else if (onPavementRole(o.role) && !gone(o) && !done) {
            v.no(BookReason::Occupied, o.clearS);
        }
        if (o.role == RunwayRole::Departing && startS < o.sinceS + takeoffGapS(o.heavy))
            v.no(BookReason::Gap, o.sinceS + takeoffGapS(o.heavy));
    }
}

// The answer for atS, and for a no the first later time at which nothing stands in the way.
template <class Rules> BookAnswer RunwayBook::soonest(double atS, const Rules& rules) {
    BookAnswer a;
    for (int pass = 0; pass < 2 * kMaxBookEntries; ++pass) {
        Verdict v;
        rules(atS, v);
        if (pass == 0) a.why = v.why;
        if (v.why == BookReason::None || v.untilS <= atS) break;
        atS = v.untilS;
    }
    a.yes = a.why == BookReason::None;
    a.notBeforeS = a.yes ? 0 : atS;
    return a;
}

BookAnswer RunwayBook::slotFree(const BookEntry& arrival, double nowS) const {
    return soonest(arrival.etaS,
                   [&](double s, Verdict& v) { landing(arrival, s, nowS, false, v); });
}

BookAnswer RunwayBook::mayLand(std::uint32_t id, double nowS) const {
    const BookEntry* e = find(id);
    if (!e) return {};
    // A later ETA is a new plan: it has to fit in front of what it would then pass, too.
    return soonest(e->etaS, [&](double s, Verdict& v) { landing(*e, s, nowS, s == e->etaS, v); });
}

BookAnswer RunwayBook::mayTakeOff(const BookEntry& entry, double nowS, double rollS) const {
    return soonest(nowS, [&](double s, Verdict& v) { takingOff(entry, s, nowS, rollS, v); });
}

BookAnswer RunwayBook::mayTakeOff(std::uint32_t id, double nowS, double rollS) const {
    const BookEntry* e = find(id);
    return e ? mayTakeOff(*e, nowS, rollS) : BookAnswer{};
}

int RunwayBook::number(std::uint32_t id) const {
    const BookEntry* e = find(id);
    const bool player = id == kPlayerId;
    if (player ? player_.doing != PlayerDoing::Arriving : !e || e->role != RunwayRole::Final)
        return 0;
    const int runway = player ? player_.runway : e->runway;
    const double etaS = player ? player_.etaS : e->etaS;
    int n = 1;
    for (int i = 0; i < count_; ++i) {
        const BookEntry& o = entries_[static_cast<std::size_t>(i)];
        // To the player a circuit that is only booked is not one more aircraft ahead.
        if (o.id != id && o.role == RunwayRole::Final && conflicts(runway, o.runway) &&
            isAhead(o, etaS, player ? 0 : id) &&  // the player wins a tie
            !(player && o.distNm >= kPlannedNm - 1))
            ++n;
    }
    if (!player && playerArrivingAt(runway) && player_.etaS <= etaS) ++n;
    return n;
}

// ---- A9: the tower's questions ------------------------------------------------------------------

bool RunwayBook::isFinalAhead(const BookEntry& o, int runway, double etaS) const {
    return o.role == RunwayRole::Final && o.distNm < kPlannedNm - 1 &&
           conflicts(runway, o.runway) && isAhead(o, etaS, 0);  // the player wins a tie
}

const BookEntry* RunwayBook::landBlocker(int runway, double etaS) const {
    const BookEntry *last = nullptr, *booked = nullptr;
    for (int i = 0; i < count_; ++i) {
        const BookEntry& o = entries_[static_cast<std::size_t>(i)];
        const bool planned = o.role == RunwayRole::Final && o.distNm >= kPlannedNm - 1;
        const bool stands = o.role == RunwayRole::OnRunway ||
                            (o.role == RunwayRole::Departing && !gone(o)) ||
                            (o.role == RunwayRole::Final && isAhead(o, etaS, 0));
        if (!stands || !conflicts(runway, o.runway) || o.clearS + kOffBeforeS <= etaS) continue;
        const BookEntry*& best = planned ? booked : last;
        if (!best || o.clearS > best->clearS) best = &o;
    }
    return last ? last : booked;
}

const BookEntry* RunwayBook::takeoffBlocker(int runway, double nowS) const {
    const BookEntry *on = nullptr, *coming = nullptr;
    for (int i = 0; i < count_; ++i) {
        const BookEntry& o = entries_[static_cast<std::size_t>(i)];
        if (!conflicts(runway, o.runway)) continue;
        if (onPavementRole(o.role) && !gone(o)) {
            if (!on || o.clearS > on->clearS) on = &o;
        } else if (o.role == RunwayRole::Final &&
                   (o.distNm < kClearedArrivalNm || o.etaS < nowS + kClearedS)) {
            if (!coming || o.distNm < coming->distNm) coming = &o;
        }
    }
    return on ? on : coming;
}

bool RunwayBook::finalBusy() const {
    for (int i = 0; i < count_; ++i) {
        const BookEntry& e = entries_[static_cast<std::size_t>(i)];
        if (e.role == RunwayRole::Final && e.distNm <= kBusyNm) return true;
    }
    return player_.doing == PlayerDoing::Arriving && playerDistNm_ <= kBusyNm;
}

const char* RunwayBook::check() const {
    for (int i = 0; i < count_; ++i) {
        for (int j = i + 1; j < count_; ++j) {
            const BookReason why =
                clash(entries_[static_cast<std::size_t>(i)], entries_[static_cast<std::size_t>(j)]);
            if (why == BookReason::Occupied) return "two on one runway";
            if (why != BookReason::None) return "too little time between two";
        }
    }
    return nullptr;
}

int chooseRunway(const FieldRunways& runways, const PlayerIntent& player, double windFromTrueDeg,
                 double windKt, double nowS, int current) {
    const PlayerSeen& seen = player.seen();
    if (seen.doing == PlayerDoing::OnRunway || seen.doing == PlayerDoing::Departing ||
        seen.doing == PlayerDoing::Arriving)
        return seen.runway;
    if (player.lastRunway() >= 0 && nowS - player.leftRunwayS() < kRecentS)
        return player.lastRunway();

    bool anyHard = false;
    for (int i = 0; i < runways.count(); ++i) anyHard = anyHard || runways[i].hard;
    float longestFt = 0;
    for (int i = 0; i < runways.count(); ++i)
        if (runways[i].hard == anyHard) longestFt = std::max(longestFt, runways[i].lengthFt);
    const bool windy = windKt >= kWindKt;
    const auto headKt = [&](int i) {
        return windy ? windKt * std::cos(degToRad(windFromTrueDeg) - runways[i].courseTrueRad) : 0;
    };
    const auto longEnough = [&](int i) {
        return runways[i].hard == anyHard &&
               runways[i].lengthFt >= (windy ? kShortFrac * longestFt : longestFt);
    };
    double mostKt = -1e9;
    for (int i = 0; i < runways.count(); ++i)
        if (longEnough(i)) mostKt = std::max(mostKt, headKt(i));
    int best = -1;
    for (int i = 0; i < runways.count(); ++i) {
        if (!longEnough(i) || headKt(i) < mostKt - kTieKt) continue;
        if (best < 0 || runways[i].lengthFt > runways[best].lengthFt ||
            (i == current && runways[i].lengthFt == runways[best].lengthFt))
            best = i;
    }
    return best;
}

}  // namespace fsim::traffic

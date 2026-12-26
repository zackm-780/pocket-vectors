#pragma once
// A5: the runway book of one airport (TRAFFIC.md section 7): who is on final, holding short, on a
// runway or departing, the player among them, and what that allows next. Times are absolute sim
// seconds. Parallel and crossing runways are looked at together (FieldRunways::conflict).

#include <array>
#include <cstdint>

#include "traffic/PlayerIntent.h"

namespace fsim::traffic {

constexpr std::uint32_t kPlayerId = 0xFFFFFFFFu;
constexpr int kMaxBookEntries = 16;  // traffic; the player is kept beside them
constexpr double kPlannedNm = 99;    // Final: the distNm of a circuit booked and not flown yet

enum class RunwayRole : std::uint8_t { Final, HoldShort, OnRunway, Departing };

struct BookEntry {
    std::uint32_t id = 0;
    int runway = -1;
    RunwayRole role = RunwayRole::Final;
    double etaS = 0;    // Final (and OnRunway after it): over the threshold. 0: never was on final
    double clearS = 0;  // off the runway again (Departing: airborne and out of the way)
    double sinceS = 0;  // in this role
    bool heavy = false;
    double aheadFt = 0;  // Departing: how far past the start of the runway it is
    bool airborne = false;
    double distNm = 0;  // Final: to go to the threshold; keep it up to date
};

enum class BookReason : std::uint8_t {
    None,
    PlayerOnRunway,
    PlayerArriving,
    PlayerWaiting,
    PlayerDeparting,
    Occupied,
    ArrivalClose,
    Gap,
    PlayerNear  // gave way to the player and can't land from there; the book itself never answers it
};

// A9: the runway the tower has cleared the player to take off from; none: runway -1.
struct TakeoffPromise {
    const Airport* airport = nullptr;
    int runway = -1;  // in its Airport::runways
};

struct BookAnswer {
    bool yes = false;
    BookReason why = BookReason::None;
    double notBeforeS = 0;  // for a no: the earliest ETA or start that would do as things stand
};

class RunwayBook {
public:
    void reset(const FieldRunways* runways);

    // False, and nothing changed, when traffic alone would break a rule with it.
    bool add(const BookEntry& entry);
    bool update(const BookEntry& entry);
    // What an aircraft is in fact doing (it has slid later, it has touched down late): taken like
    // the player, and what that breaks shows in the others' answers. False: no room.
    bool observe(const BookEntry& entry);
    void remove(std::uint32_t id);
    void setPlayer(const PlayerSeen& seen, const PlayerView& player, double nowS);
    // A9: the player has a takeoff clearance for this runway, -1: none. It has no end of its own:
    // while it is set nobody starts on it or on one that conflicts, and nobody lands there within
    // 75 s, however close.
    void setPromise(int runway) { promised_ = runway; }
    void prune(double nowS);  // departures that are gone and no longer space the next one

    const BookEntry* find(std::uint32_t id) const;
    int count() const { return count_; }  // traffic only

    // mayLand: as booked, against what is ahead only. slotFree: a plan, against both ways.
    BookAnswer mayLand(std::uint32_t id, double nowS) const;
    BookAnswer slotFree(const BookEntry& arrival, double nowS) const;
    // rollS: from the start until airborne and off the runway; lining up is part of it.
    BookAnswer mayTakeOff(const BookEntry& entry, double nowS, double rollS) const;
    BookAnswer mayTakeOff(std::uint32_t id, double nowS, double rollS) const;
    int number(std::uint32_t id) const;  // 1 = next to land, 0 = not on final
    bool finalBusy() const;              // somebody within 5 NM on final
    const char* check() const;           // nullptr, or what is broken between traffic

    // A9: what the tower asks about the player. nullptr: nobody is in the way, or ahead.
    //
    // ARRIVING on runway, over its threshold at etaS. It may land when everybody on a conflicting
    // runway, departing from one, or ahead on final is off it 10 s before that; else who is off
    // last (one that is flying its approach before one whose next circuit is only booked).
    const BookEntry* landBlocker(int runway, double etaS) const;
    // Why it may not start from this runway now: somebody on the pavement or departing before
    // somebody on final within 2.5 NM or 90 s.
    const BookEntry* takeoffBlocker(int runway, double nowS) const;
    // The last of those ahead on final: the one the player follows.
    template <class Skip> const BookEntry* aheadOfPlayer(int runway, double etaS, Skip skip) const {
        const BookEntry* last = nullptr;
        for (int i = 0; i < count_; ++i) {
            const BookEntry& o = entries_[static_cast<std::size_t>(i)];
            if (isFinalAhead(o, runway, etaS) && !skip(o) &&
                (!last || last->etaS < o.etaS || (last->etaS == o.etaS && last->id < o.id)))
                last = &o;
        }
        return last;
    }
    const BookEntry* aheadOfPlayer(int runway, double etaS) const {
        return aheadOfPlayer(runway, etaS, [](const BookEntry&) { return false; });
    }
    // Its number to that threshold: one more than are ahead by the same measure, so there is no
    // somebody to follow without a number.
    template <class Skip> int numberFor(int runway, double etaS, Skip skip) const {
        int n = 1;
        for (int i = 0; i < count_; ++i) {
            const BookEntry& o = entries_[static_cast<std::size_t>(i)];
            if (isFinalAhead(o, runway, etaS) && !skip(o)) ++n;
        }
        return n;
    }
    int numberFor(int runway, double etaS) const {
        return numberFor(runway, etaS, [](const BookEntry&) { return false; });
    }
    // Who is on a conflicting runway, or not yet airborne off it, and will not be off it by etaS:
    // the first that there() agrees is on the pavement.
    template <class There> const BookEntry* stillOn(int runway, double etaS, There there) const {
        for (int i = 0; i < count_; ++i) {
            const BookEntry& o = entries_[static_cast<std::size_t>(i)];
            const bool on =
                o.role == RunwayRole::OnRunway || (o.role == RunwayRole::Departing && !o.airborne);
            if (on && o.clearS > etaS && conflicts(runway, o.runway) && there(o)) return &o;
        }
        return nullptr;
    }
    const BookEntry* stillOn(int runway, double etaS) const {
        return stillOn(runway, etaS, [](const BookEntry&) { return true; });
    }
    // A departure that no longer holds its runway.
    bool gone(const BookEntry& e) const;
    // Calls f for everybody booked on a runway that conflicts with this one.
    template <class F> void forConflicting(int runway, F f) const {
        for (int i = 0; i < count_; ++i) {
            const BookEntry& o = entries_[static_cast<std::size_t>(i)];
            if (conflicts(runway, o.runway)) f(o);
        }
    }

private:
    struct Verdict;
    BookReason clash(const BookEntry& a, const BookEntry& b) const;
    bool valid(const BookEntry& e) const;
    bool accepts(const BookEntry& entry, const BookEntry* old) const;
    bool conflicts(int a, int b) const;
    bool isFinalAhead(const BookEntry& o, int runway, double etaS) const;  // of the player
    bool playerArrivingAt(int runway) const;
    BookReason promiseReason(int runway) const;  // A9
    void landing(const BookEntry& e, double etaS, double nowS, bool aheadOnly, Verdict& v) const;
    void takingOff(const BookEntry& e, double startS, double nowS, double rollS, Verdict& v) const;
    bool inPlayersSlot(double fromS, double toS, double& endS) const;
    template <class Rules> static BookAnswer soonest(double atS, const Rules& rules);

    const FieldRunways* runways_ = nullptr;
    std::array<BookEntry, kMaxBookEntries> entries_{};
    int count_ = 0;

    PlayerSeen player_;
    double playerDistNm_ = 0;                  // arriving: to the threshold
    double playerNearM_ = 0, playerGsKt_ = 0;  // to the nearest threshold, and how fast
    bool playerHeavy_ = false;
    double onSinceS_ = -1;   // the player has had a runway since then, -1: it has none
    int departRunway_ = -1;  // where the player last took off, and when it started
    double departS_ = 0;
    int slotRunway_ = -1;  // holding short of it: slots are kept from slotS_ on
    double slotS_ = 0;
    int promised_ = -1;  // A9
};

// The runway in use (TRAFFIC.md section 7), -1 without runways. The caller looks every 2 minutes and
// changes only when !finalBusy. current: kept when it is as good as the best.
int chooseRunway(const FieldRunways& runways, const PlayerIntent& player, double windFromTrueDeg,
                 double windKt, double nowS, int current);

}  // namespace fsim::traffic

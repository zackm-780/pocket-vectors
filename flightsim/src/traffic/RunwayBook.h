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

private:
    struct Verdict;
    BookReason clash(const BookEntry& a, const BookEntry& b) const;
    bool gone(const BookEntry& e) const;
    bool valid(const BookEntry& e) const;
    bool accepts(const BookEntry& entry, const BookEntry* old) const;
    bool conflicts(int a, int b) const;
    bool playerArrivingAt(int runway) const;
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
};

// The runway in use (TRAFFIC.md section 7), -1 without runways. The caller looks every 2 minutes and
// changes only when !finalBusy. current: kept when it is as good as the best.
int chooseRunway(const FieldRunways& runways, const PlayerIntent& player, double windFromTrueDeg,
                 double windKt, double nowS, int current);

}  // namespace fsim::traffic

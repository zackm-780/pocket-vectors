#pragma once
// A7: when something is said on the radio (TRAFFIC.md section 10). RadioQueue keeps a few calls and
// the limits that make it pleasant; Radio puts it together with RadioWatch, picks the frequency,
// keeps quiet when it should, and has the exchange on the screen and the last ten. Simulation owns
// one Radio and ticks it after the traffic.

#include <algorithm>
#include <array>
#include <cstdint>
#include <string_view>

#include "traffic/RadioCalls.h"
#include "traffic/Tower.h"

namespace fsim::traffic {

constexpr int kRadioWaiting = 3;
constexpr double kRadioMaxAgeS = 10;       // a call not said by then is dropped
constexpr double kRadioGapS = 4;           // from the end of one exchange to the next
constexpr int kRadioPerMinute = 5;         // exchanges begun in any 60 s
constexpr double kRadioAircraftGapS = 20;  // between two about the same aircraft
constexpr double kRadioCharsPerS = 14, kRadioMinTalkS = 2.5;
constexpr double kRadioStaysS = 3;  // the text, after it was said
constexpr double kRadioPinS = 60;   // the aircraft stays in the pool (section 5)
constexpr double kRadioNearNm = 5;
constexpr double kRadioQuietAglFt = 200;  // the player's landing, below this
constexpr int kRadioLog = 10;
constexpr double kRadioEpsS = 1e-6;  // sim times that are meant to be the same

double radioTalkS(const RadioText& text);

enum class RadioDrop : std::uint8_t {
    Untrue,     // at its turn it was no longer so
    Old,        // no turn within kRadioMaxAgeS
    Silenced,   // ... because of a silence
    Full,       // more important ones waited
    Newer,      // the same aircraft had something newer to say
    OtherField  // the frequency changed
};
constexpr int kRadioDrops = static_cast<int>(RadioDrop::OtherField) + 1;
const char* radioDropName(RadioDrop d);  // "untrue"

struct RadioCounts {  // since the last clear()
    unsigned said = 0;
    std::array<unsigned, kRadioDrops> dropped{};
    unsigned droppedCount() const;
};

class RadioQueue {
public:
    void clear();
    // priority: 0 first. A call of the same aircraft that waits gives way to the new one. When
    // three wait, the least important one goes, the oldest of equals; that may be the new one, but
    // among equals it is not.
    void add(const RadioCall& call, int priority, double nowS);
    void dropAll(RadioDrop why);
    int waiting() const { return count_; }

    // The call whose turn it is, taken out of the queue: the most important and then the oldest
    // that the limits allow and that is still true. Those that are too old or no longer true are
    // dropped. False: nothing is to be said now. stillTrue: bool(const RadioCall&).
    // only: A9, nothing but calls of this kind.
    template <class StillTrue>
    bool next(double nowS, bool silent, StillTrue&& stillTrue, RadioCall& out,
              const RadioCallKind* only = nullptr) {
        dropOld(nowS, silent);
        static constexpr RadioCallKind kGoAround = RadioCallKind::GoAround;
        if (silent || nowS < minuteFreeS() - kRadioEpsS) return false;
        if (nowS < freeS_ - kRadioEpsS) {  // the gap
            if (nowS < goAroundFreeS_ - kRadioEpsS) return false;
            only = &kGoAround;
        }
        for (int i = pick(nowS, only); i >= 0; i = pick(nowS, only)) {
            out = waiting_[static_cast<std::size_t>(i)].call;
            const bool yes = stillTrue(static_cast<const RadioCall&>(out));
            take(i);
            if (yes) return true;
            ++counts_.dropped[static_cast<std::size_t>(RadioDrop::Untrue)];
        }
        return false;
    }
    // A9: a call of this kind waits that is still true and whose turn can come before it is too
    // old: the limits for its aircraft and for a minute end in time (the gap is not counted).
    template <class StillTrue>
    bool holds(RadioCallKind kind, double nowS, StillTrue&& stillTrue) const {
        for (int i = 0; i < count_; ++i) {
            const Waiting& w = waiting_[static_cast<std::size_t>(i)];
            if (w.call.kind == kind && !old(w, std::max(nowS, allowedS(w))) && stillTrue(w.call))
                return true;
        }
        return false;
    }
    // What next() gave is said from nowS on, for talkS.
    void begin(const RadioCall& call, double nowS, double talkS);

    const RadioCounts& counts() const { return counts_; }

private:
    struct Waiting {
        RadioCall call;
        int priority = 0;
        double sinceS = 0;
    };
    struct Said {
        std::uint32_t aircraftId = 0;
        double startS = 0;
    };
    void dropOld(double nowS, bool silent);
    static bool old(const Waiting& w, double nowS);
    // From when the limits let it be said: for its aircraft, and of exchanges in a minute.
    double aircraftFreeS(const Waiting& w) const;
    double minuteFreeS() const;
    double allowedS(const Waiting& w) const { return std::max(aircraftFreeS(w), minuteFreeS()); }
    // The first whose aircraft may be talked about, -1: none.
    int pick(double nowS, const RadioCallKind* only) const;
    void take(int i);

    std::array<Waiting, kRadioWaiting> waiting_{};
    int count_ = 0;
    std::array<Said, kRadioPerMinute> said_{};  // the last ones begun, a ring
    unsigned begun_ = 0;
    double freeS_ = -1e9;  // the gap after the last one ends
    // A9: after what the player and the tower said, a GO AROUND comes right after it.
    double goAroundFreeS_ = -1e9;
    RadioCounts counts_;
};

struct RadioExchange {
    RadioCall call;
    RadioFacts facts;
    RadioText text;
    double startS = 0, talkS = 0;  // sim time
    double endS() const { return startS + talkS + kRadioStaysS; }
};

struct RadioInputs {
    const PlayerView& player;
    double simTimeS = 0;
    int timeScale = 1;
    bool gpwsTalks = false;
    bool playerOnFinal = false;  // TrafficSystem::playerOnFinal; only asked for low down
};

// A8: how long a call takes to say, asked as it begins. 0: it is not spoken, and the length of
// its text counts.
class RadioTalkTime {
public:
    virtual ~RadioTalkTime() = default;
    virtual double talkS(const RadioCall& call, const RadioFacts& facts) = 0;
};

class Radio {
public:
    Radio() { tower_.off(); }  // A9: the chatter is off until it is set
    // Off: no work and nothing on the screen; back on, it starts from what is so then. The log stays.
    void setChatter(RadioChatter chatter);
    RadioChatter chatter() const { return chatter_; }
    // A8: the voices; nullptr: text only. It must stay alive while it is set.
    void setTalkTime(RadioTalkTime* talkTime) { talkTime_ = talkTime; }
    // A new flight, or the pool was filled again: forgets everything but count().
    void reset(const RadioConditions& conditions);
    // Once a traffic tick, after TrafficSystem::tick. Pins the aircraft of a call it begins.
    void tick(TrafficSystem& traffic, const AirportFlow& flow, const RadioInputs& in);

    // On the screen at the last tick; nullptr: nothing.
    const RadioExchange* shown() const { return showing_ ? &log(0) : nullptr; }
    // Exchanges begun since this object was made: one more is a new one to log or to speak (A8).
    unsigned count() const { return count_; }
    int logCount() const { return logged_; }
    const RadioExchange& log(int i) const {  // 0: the newest
        return log_[(count_ + 2 * kRadioLog - 1 - static_cast<unsigned>(i)) % kRadioLog];
    }
    const RadioCounts& counts() const { return queue_.counts(); }
    const RadioWatch& watch() const { return watch_; }
    int station() const { return station_; }  // the field on the frequency, -1: none

    // A9: the player and the tower.
    void setPlayerCallSign(std::string_view callSign) { tower_.setPlayerCallSign(callSign); }
    void call(PlayerCall call) {
        if (chatter_ != RadioChatter::Off) tower_.call(call);
    }
    const PlayerCalls& playerCalls() const { return tower_.calls(); }
    const Tower& tower() const { return tower_; }

private:
    int nearestField(const AirportFlow& flow, const PlayerView& player) const;
    int priority(const RadioCall& call, const RadioScene& scene) const;
    bool silent(const RadioInputs& in);
    void tune(const AirportFlow& flow, int field);  // another field drops what waits
    void begin(const RadioCall& call, const RadioFacts& facts, double nowS);  // an exchange

    RadioChatter chatter_ = RadioChatter::Off;
    RadioTalkTime* talkTime_ = nullptr;  // A8
    RadioWatch watch_;
    RadioQueue queue_;
    Tower tower_;  // A9
    int station_ = -1;
    const Airport* stationAirport_ = nullptr;
    bool landing_ = false;  // the player, from kRadioQuietAglFt until slow on the ground
    bool high_ = true;      // above that since last on the ground; true at the start of a flight
    bool showing_ = false;
    std::array<RadioExchange, kRadioLog> log_{};
    unsigned count_ = 0;
    int logged_ = 0;
};

}  // namespace fsim::traffic

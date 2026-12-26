#pragma once
// A9: a tower that sees the player (TRAFFIC.md section 12). It speaks only after the player has
// called, and only of what is so at that moment: the runway book, the traffic and the player as they
// are. Tower looks once a tick, finds the call that fits the player now, decides what the tower would
// say, and says when it is time for it; Radio owns it, begins its exchanges and has them on the
// screen like any other. No allocation.

#include <array>
#include <cstdint>
#include <string_view>

#include "traffic/RadioCalls.h"
#include "traffic/RunwayBook.h"

namespace fsim::traffic {

constexpr double kTowerReachNm = 10;  // the player may call from here in ...
constexpr double kTowerLostNm = 11;   // ... and is out of contact from here out
constexpr double kTowerSureS = 2;     // a decision has stood for this long before it is spoken
constexpr double kTowerReplyS = 1;    // from the end of one to the next, for the player's exchanges
constexpr double kPlayerCallAgeS = 20;  // the player's call, without a turn: an exchange is shorter
constexpr double kTowerAnswerS = 8;     // no decision has stood by then: "ROGER"
constexpr double kTowerLateS = 20;      // an answer that could not be said by then is not wanted
constexpr double kTowerGoAroundAglFt = 100;  // the lowest GO AROUND on the landing

// What the player can say with the button.
enum class PlayerCall : std::uint8_t {
    None,
    Inbound,
    Ready,
    GoingAround,
    SayAgain,
    Option,
    Leaving,
    OtherTower  // Inbound, to the other open tower in reach
};
const char* playerCallName(PlayerCall call);  // for the list: "FOR THE OPTION"

// Why no call fits.
enum class RadioNo : std::uint8_t {
    None,
    TrafficOff,
    ChatterOff,
    NoTower,
    TowerClosed,
    TooFar,
    AtTheRunway  // on the ground, away from a runway or rolling
};
const char* radioNoText(RadioNo no);  // for the HUD: "NO TOWER HERE"

struct PlayerCalls {
    PlayerCall fits = PlayerCall::None;
    RadioNo no = RadioNo::NoTower;  // None when one fits
    // Up, right, down and left on the D-pad: SayAgain, Option, Leaving, OtherTower. None: not now.
    std::array<PlayerCall, 4> others{};
    char other[kRadioNameLen] = {0};  // OtherTower's: "TROUTDALE"
    // The airport the fitting call goes to, else that of the contact; empty when there is none.
    char station[kRadioNameLen] = {0};
};

// What Radio knows of the frequency at a tick.
struct TowerFrequency {
    double freeS = -1e9;   // the last exchange has been said by then (sim time)
    bool quiet = false;    // the GPWS talks, or above 1x: nothing at all
    bool landing = false;  // low on the player's landing: only GO AROUND, and not below 100 ft
    bool yield = false;    // a GO AROUND of the traffic waits: only the tower's own goes before it
};

class Tower {
public:
    void configure(const RadioConditions& conditions);  // and forget()
    void forget();                                      // the contact and everything said in it
    void off();  // RADIO CHATTER is off: forget(), and calls() says so
    void setPlayerCallSign(std::string_view callSign);  // "SKYHAWK 52B"

    // The player's press. It is taken up at the next update, if it still fits then.
    void call(PlayerCall call) {
        if (!trafficOff_) asked_ = call;
    }
    const PlayerCalls& calls() const { return calls_; }  // at the last tick
    // A call of the player has not had its turn yet.
    bool waiting() const { return asked_ != PlayerCall::None || pending_ != PlayerCall::None; }

    // Once a tick, after the watch. station: Radio's field, -1: none.
    void update(const RadioScene& scene, const RadioWatch& watch, int station);
    // After update. True: an exchange begins now, the player's or the tower's, with these facts.
    bool next(const RadioScene& scene, const RadioWatch& watch, const TowerFrequency& frequency,
              RadioCall& call, RadioFacts& facts);
    // The traffic's calls wait: the player has pressed and has no answer yet, or the tower has
    // something to say.
    bool busy() const {
        return pending_ != PlayerCall::None || due_.to != PlayerCall::None || volunteers_;
    }
    // The tower has a GO AROUND for the player, said or about to be.
    bool sendsRound() const {
        return volunteers_ && decision_.kind == RadioCallKind::TowerGoAround;
    }
    int field() const { return contact_.field; }  // AirportFlow::field of the contact, -1: none
    // The takeoff clearance that stands, for FlowInputs.
    const TakeoffPromise& promise() const { return promise_; }
    // The aircraft the player was told to follow, for as long as that matters; 0: none.
    std::uint32_t follows() const { return contact_.follow; }

private:
    // What the tower would say if it were asked now.
    struct Decision {
        bool any = false;
        RadioCallKind kind = RadioCallKind::TowerRoger;
        int runway = -1;
        RadioPlace place = RadioPlace::NotSaid;  // of the traffic that is the reason, or to follow
        std::uint32_t who = 0;                   // ... and which aircraft that is, when it is named
        int theirs = -1;                         // ... and the runway it is booked on
        int number = 0;
        std::uint32_t ahead = 0;  // the one directly ahead, named or not
        bool same(const Decision& o) const {
            return any == o.any && kind == o.kind && runway == o.runway && place == o.place &&
                   who == o.who && number == o.number;
        }
    };
    // From the player's first call until the contact ends.
    struct Contact {
        int field = -1;
        const Airport* airport = nullptr;            // nullptr: no contact
        bool option = false;                         // asked for the option
        bool heard = false;                          // the tower has said something
        bool departing = false;                      // the player said it was ready
        bool flew = false;                           // ... or has been in the air
        double groundS = -1, slowS = -1, offS = -1;  // since when it is down, slow, off the runway
        int cleared = -1;            // the runway of the landing clearance, -1: none
        int takeoff = -1;            // ... and of the takeoff clearance last given
        std::uint32_t numbered = 0;  // who TowerNumber has told of
        std::uint32_t follow = 0;
    };
    // The player's approach at the field looked at, with a contact or without.
    struct Approach {
        const Airport* airport = nullptr;
        int runway = -1;  // lined up with, -1: not in this approach
        double lowestFt = 1e9;
        bool close = false;  // seen arriving with less than 90 s to go
        int closeRunway = -1;
        double climbingS = -1;  // since it climbs, -1: it doesn't
        double brokeS = -1;     // it broke off then, -1: not
        int brokeRunway = -1;
        bool said = false;     // ... and has said GOING AROUND, or read it back
        bool ordered = false;  // the tower has told it to go around
    };
    struct Due {
        PlayerCall to = PlayerCall::None;
        double saidS = -1;  // when the player had said it, -1: not known yet
    };
    struct Look;  // the tick at hand: Tower.cpp

    bool speak(const Look& look, const TowerFrequency& frequency, RadioCall& call,
               RadioFacts& facts);
    void pickField(const Look& look, int station);
    void keepContact(const Look& look);
    void keepPromise(const Look& look);
    void lapsePromise();
    void followApproach(const Look& look);
    void endContact();
    void endApproach();
    bool makesSense(PlayerCall call, const Look& look) const;
    void listCalls(const Look& look);
    Decision decide(const Look& look);
    Decision decideAir(const Look& look);
    Decision decideGround(const Look& look);
    Decision land(const Look& look, int runway) const;
    Decision inUse(const Look& look) const;
    Decision afterGoAround(const Look& look);
    bool flyable(const Look& look, int runway);
    bool patternFlies(const Look& look, int runway);
    void trafficFacts(const Look& look, const Decision& d, RadioFacts& out) const;
    int playerPlace(const Look& look, RadioFacts& out) const;  // the runway it names, or -1
    void begin(const Look& look, PlayerCall call, RadioFacts& out);
    void answer(const Look& look, const Decision& d, bool asked, RadioFacts& out);
    void stamp(const Look& look, int runway, RadioCall& call, RadioFacts& facts);

    TrafficWind surface_;
    const TerrainQuery* terrain_ = nullptr;
    const TrafficType* type_ = nullptr;  // of the player, nullptr: any
    bool trafficOff_ = false;
    char callSign_[kCallSignLen] = {0};

    PlayerCalls calls_;
    PlayerCall asked_ = PlayerCall::None, pending_ = PlayerCall::None;
    double pendingS_ = 0;
    Due due_;
    Contact contact_;
    Approach approach_;
    Decision decision_;
    double decisionS_ = 0;     // it has been the same since
    bool volunteers_ = false;  // decision_ is to be said without being asked

    // Of the tick: the field the calls are about and the one other tower in reach.
    int fieldAt_ = -1, other_ = -1;
    RadioNo why_ = RadioNo::NoTower;  // no field: why
    int lined_ = -1;                  // the runway the player is lined up with in the air
    int ready_ = -1;                  // ... and will take off from, on the ground

    TakeoffPromise promise_;
    double awayS_ = -1;  // since when the player is away from the promised runway

    const Airport* flyAirport_ = nullptr;  // the last answer of flyable(), kept for a second
    int flyRunway_ = -1;
    double flyS_ = -1e9;
    bool flyOk_ = true;
    const Airport* patternAirport_ = nullptr;  // ... and of patternFlies()
    int patternRunway_ = -1;
    bool patternOk_ = false;
    std::uint32_t serial_ = 0;
};

}  // namespace fsim::traffic

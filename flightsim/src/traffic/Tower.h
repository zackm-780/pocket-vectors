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
constexpr double kPlayerCallAgeS = 10;  // the player's call, without a turn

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
};

class Tower {
public:
    void configure(const RadioConditions& conditions);  // and forget()
    void forget();                                      // the contact and everything said in it
    void setPlayerCallSign(std::string_view callSign);  // "SKYHAWK 52B"

    // The player's press. It is taken up at the next update, if it still fits then.
    void call(PlayerCall call) { asked_ = call; }
    const PlayerCalls& calls() const { return calls_; }  // at the last update
    bool waiting() const { return false; }  // a call of the player has not had its turn yet

private:
    PlayerCalls calls_;
    PlayerCall asked_ = PlayerCall::None;
};

}  // namespace fsim::traffic

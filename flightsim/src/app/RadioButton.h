#pragma once
// A9: the one button to the tower (L2 + A, Y). Let go at once, it makes the call that fits; held,
// it lists the others and the D-pad picks one (docs/CONTROLS.md). Letting go of L2 counts as
// letting go of the button until the list is open, and closes it without a call once it is. Pure
// logic, no allocation: the app feeds it the frame's actions before anything else reads them.

#include "core/Actions.h"
#include "traffic/Tower.h"

namespace fsim {

constexpr double kRadioHoldS = 0.4;  // held this long, the list opens
constexpr double kRadioWaitS = 1.0;  // a call that waits longer than this is said to wait

// What the button did this frame.
struct RadioPress {
    bool began = false;   // it went down: time goes back to 1x, whatever comes of it
    bool called = false;  // the player made a call ...
    traffic::PlayerCall call = traffic::PlayerCall::None;  // ... this one; None: nothing fits
};

class RadioButton {
public:
    // Once a frame. `calls` is what can be said now. Not `usable` (a menu, a pause, a crash): the
    // list is closed, nothing is made, and a button that is still down has to be pressed again.
    RadioPress update(const ActionState& actions, const traffic::PlayerCalls& calls,
                      double frameDtS, bool usable);
    bool listOpen() const { return state_ == State::Open; }
    // The D-pad belongs to the list: while it is open, and then until the D-pad is let go.
    bool takesDpad() const { return state_ == State::Open || dpadTaken_; }

private:
    enum class State { Idle, Held, Open, Spent };  // Spent: done with it, still down
    State state_ = State::Idle;
    double heldS_ = 0;
    bool withL2_ = false;  // L2 was down at the press, so letting go of it is watched
    bool wasDown_ = false;
    bool dpadTaken_ = false;
};

// Takes what the D-pad does (view snaps, map, trim, flaps, bugs, altimeter) out of `actions`, so
// that a pick does nothing else.
void blockRadioDpad(ActionState& actions);

// One message for a call that does not get its turn: true in the frame it has waited long enough.
class RadioWaitNotice {
public:
    bool update(bool waiting, double frameDtS);
    void reset() { *this = RadioWaitNotice(); }

private:
    double waitedS_ = 0;
    bool said_ = false;
};

}  // namespace fsim

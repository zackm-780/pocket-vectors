#include "app/RadioButton.h"

#include <cstddef>

namespace fsim {
namespace {

constexpr Action kPicks[] = {Action::RadioPickUp, Action::RadioPickRight, Action::RadioPickDown,
                             Action::RadioPickLeft};  // the order of PlayerCalls::others

constexpr Action kDpadActions[] = {
    Action::LookLeft,       Action::LookRight,       Action::LookBack,  Action::LookDown,
    Action::MenuUp,         Action::MenuDown,        Action::MenuLeft,  Action::MenuRight,
    Action::TrimNoseUp,     Action::TrimNoseDown,    Action::FlapsUp,   Action::FlapsDown,
    Action::HdgBugDec,      Action::HdgBugInc,       Action::AltBugDec, Action::AltBugInc,
    Action::RudderTrimLeft, Action::RudderTrimRight, Action::BaroInc,   Action::BaroDec};

int at(Action a) {
    return static_cast<int>(a);
}

}  // namespace

RadioPress RadioButton::update(const ActionState& actions, const traffic::PlayerCalls& calls,
                               double frameDtS, bool usable) {
    RadioPress press;
    const bool down = actions.down[at(Action::RadioCall)];
    const bool pressed = down && !wasDown_;
    wasDown_ = down;
    bool pickDown = false;
    for (const Action a : kPicks) pickDown = pickDown || actions.down[at(a)];
    if (!pickDown) dpadTaken_ = false;

    const bool l2 = actions.down[at(Action::LookHold)];
    if (!usable) {
        state_ = State::Idle;
    } else if (state_ == State::Idle) {
        if (pressed) {
            state_ = State::Held;
            heldS_ = 0;
            withL2_ = l2;
            press.began = true;
        }
    } else if (state_ == State::Spent) {
        if (!down) state_ = State::Idle;
    } else {
        const bool l2Gone = withL2_ && !l2;
        if (state_ == State::Held) {
            // Both fingers come up at about the same time, so L2 first is a tap all the same.
            if (!down || l2Gone) {
                press.called = true;
                press.call = calls.fits;
                state_ = down ? State::Spent : State::Idle;
            } else {
                heldS_ += frameDtS;
                if (heldS_ >= kRadioHoldS) state_ = State::Open;
            }
        } else if (l2Gone && down) {
            state_ = State::Spent;  // the list is open: closed without a call
        }
        if (state_ == State::Open) {
            for (std::size_t i = 0; i < calls.others.size(); ++i) {
                if (!actions.pressed[at(kPicks[i])] || calls.others[i] == traffic::PlayerCall::None)
                    continue;
                press.called = true;
                press.call = calls.others[i];
                dpadTaken_ = true;
                state_ = State::Spent;
                break;
            }
            if (!down) state_ = State::Idle;  // let go: closed, with or without a pick
        }
    }
    // A pick held over from the list stays the list's, however it closed.
    if (state_ == State::Open && pickDown) dpadTaken_ = true;
    return press;
}

void blockRadioDpad(ActionState& actions) {
    for (const Action a : kDpadActions) {
        actions.pressed[at(a)] = false;
        actions.down[at(a)] = false;
        actions.repeatCount[at(a)] = 0;
    }
}

bool RadioWaitNotice::update(bool waiting, double frameDtS) {
    if (!waiting) {
        reset();
        return false;
    }
    waitedS_ += frameDtS;
    if (said_ || waitedS_ <= kRadioWaitS) return false;
    said_ = true;
    return true;
}

}  // namespace fsim

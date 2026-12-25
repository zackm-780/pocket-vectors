// A9: the one button to the tower (app/RadioButton): press or hold, pick and let go, as a table;
// and on the pad, that L2 + D-pad looks around while the list is closed and does not while it is
// open.
#include <doctest/doctest.h>

#include <string>
#include <vector>

#include "app/RadioButton.h"
#include "input/InputTestUtil.h"

using namespace fsim;
using namespace fsim::testutil;
using traffic::PlayerCall;

namespace {

constexpr double kStepS = 0.125;  // exact: the list opens in the fourth frame after the press

// One frame of a script. The keys: B the button, l L2, ^ > v < the four picks, m a frame on which
// the button may not be used.
struct Case {
    const char* name;
    std::vector<std::string> frames;
    std::vector<PlayerCall> made;  // in order; None: "nothing fits" was asked for
    bool open = false;             // the list, after the last frame
};

traffic::PlayerCalls allCalls() {
    traffic::PlayerCalls c;
    c.fits = PlayerCall::Inbound;
    c.no = traffic::RadioNo::None;
    c.others = {PlayerCall::SayAgain, PlayerCall::Option, PlayerCall::Leaving,
                PlayerCall::OtherTower};
    return c;
}

struct Rig {
    RadioButton button;
    traffic::PlayerCalls calls = allCalls();
    ActionState actions;
    std::vector<PlayerCall> made;
    int began = 0;

    RadioPress frame(const std::string& keys) {
        auto set = [&](Action a, char key) {
            const bool down = keys.find(key) != std::string::npos;
            actions.pressed[idx(a)] = down && !actions.down[idx(a)];
            actions.down[idx(a)] = down;
        };
        set(Action::RadioCall, 'B');
        set(Action::LookHold, 'l');
        set(Action::RadioPickUp, '^');
        set(Action::RadioPickRight, '>');
        set(Action::RadioPickDown, 'v');
        set(Action::RadioPickLeft, '<');
        const RadioPress p =
            button.update(actions, calls, kStepS, keys.find('m') == std::string::npos);
        if (p.called) made.push_back(p.call);
        if (p.began) ++began;
        return p;
    }
};

const std::vector<std::string> kHeld = {"B", "B", "B", "B", "B"};  // the list is open

std::vector<std::string> then(std::vector<std::string> a, const std::vector<std::string>& b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
}

}  // namespace

TEST_CASE("radio button: press, hold, pick and let go") {
    const PlayerCall fit = PlayerCall::Inbound;
    const std::vector<Case> table = {
        {"a tap", {"B", ""}, {fit}},
        {"let go after 0.375 s", {"B", "B", "B", "B", ""}, {fit}},
        {"held 0.5 s: the list", kHeld, {}, true},
        {"held, then let go without a pick", then(kHeld, {""}), {}},
        {"pick up", then(kHeld, {"B^"}), {PlayerCall::SayAgain}},
        {"pick right", then(kHeld, {"B>"}), {PlayerCall::Option}},
        {"pick down", then(kHeld, {"Bv"}), {PlayerCall::Leaving}},
        {"pick left", then(kHeld, {"B<"}), {PlayerCall::OtherTower}},
        {"after a pick, letting go does nothing",
         then(kHeld, {"B>", "B", "B", ""}),
         {PlayerCall::Option}},
        {"after a pick, no second one",
         then(kHeld, {"B>", "B", "Bv", "B", "B", "B", "B", "B"}),
         {PlayerCall::Option}},
        {"a pick in the frame of letting go", then(kHeld, {">"}), {PlayerCall::Option}},
        {"a pick before the list is open is none", {"B", "B>", "B", ""}, {fit}},
        {"with L2", {"l", "Bl", ""}, {fit}},
        {"with L2: A and L2 let go in one frame", {"l", "Bl", "Bl", ""}, {fit}},
        {"with L2: L2 let go first, at once", {"l", "Bl", "B", ""}, {fit}},
        {"with L2: L2 let go first after 0.375 s", {"l", "Bl", "Bl", "Bl", "Bl", "B", ""}, {fit}},
        {"with L2: L2 let go first, then A held on",
         {"l", "Bl", "B", "B", "B", "B", "B", "B"},
         {fit}},
        {"with L2: that tap spends the button", {"l", "Bl", "B", "Bl", "Bl>", "Bl", ""}, {fit}},
        {"with L2: and the next tap works", {"l", "Bl", "B", "", "l", "Bl", ""}, {fit, fit}},
        {"with L2: L2 closes the list", {"l", "Bl", "Bl", "Bl", "Bl", "Bl", "B", "B>", ""}, {}},
        {"with L2: and back again does not reopen it",
         {"l", "Bl", "Bl", "Bl", "Bl", "Bl", "B", "Bl", "Bl>", ""},
         {}},
        {"L2 pressed later is not watched", {"B", "Bl", "B", ""}, {fit}},
        {"a menu over the list closes it", then(kHeld, {"Bm", "B", "B>", ""}), {}},
        {"a menu while timing", {"B", "Bm", ""}, {}},
        {"pressed in a menu: press again", {"Bm", "B", "B", "B", "B", "B", "B", ""}, {}},
        {"and then it works", {"Bm", "B", "", "B", ""}, {fit}},
        {"two taps, two calls", {"B", "", "B", ""}, {fit, fit}},
    };
    for (const Case& c : table) {
        CAPTURE(c.name);
        Rig rig;
        for (const std::string& f : c.frames) rig.frame(f);
        CHECK(rig.made == c.made);
        CHECK(rig.button.listOpen() == c.open);
    }
}

TEST_CASE("radio button: opens at 0.4 s, and says when it went down") {
    Rig rig;
    CHECK(rig.frame("B").began);
    for (int i = 0; i < 3; ++i) {
        CHECK_FALSE(rig.frame("B").began);
        CHECK_FALSE(rig.button.listOpen());
    }
    rig.frame("B");  // 0.5 s
    CHECK(rig.button.listOpen());
    CHECK(rig.began == 1);
    Rig menu;
    menu.frame("Bm");
    menu.frame("");
    CHECK(menu.began == 0);
}

TEST_CASE("radio button: a choice that is not offered leaves the list open") {
    Rig rig;
    rig.calls.others = {PlayerCall::SayAgain, PlayerCall::None, PlayerCall::None, PlayerCall::None};
    for (const std::string& f : kHeld) rig.frame(f);
    for (const char* f : {"B>", "B", "Bv", "B", "B<", "B"}) rig.frame(f);
    CHECK(rig.made.empty());
    CHECK(rig.button.listOpen());
    rig.frame("B^");
    CHECK(rig.made == std::vector<PlayerCall>{PlayerCall::SayAgain});
}

TEST_CASE("radio button: nothing fits, so the press says so") {
    Rig rig;
    rig.calls = traffic::PlayerCalls{};  // NoTower
    rig.frame("B");
    rig.frame("");
    CHECK(rig.made == std::vector<PlayerCall>{PlayerCall::None});
}

TEST_CASE("radio button: the D-pad is the list's until it is let go") {
    Rig rig;
    rig.frame("B");
    rig.frame("B>");  // not open yet
    CHECK_FALSE(rig.button.takesDpad());
    rig.frame("B");
    for (int i = 0; i < 3; ++i) rig.frame("B");
    CHECK(rig.button.takesDpad());
    rig.frame("B<");  // the pick closes the list ...
    CHECK_FALSE(rig.button.listOpen());
    CHECK(rig.button.takesDpad());  // ... and the direction still held does nothing
    rig.frame("B<");
    CHECK(rig.button.takesDpad());
    rig.frame("<");
    CHECK(rig.button.takesDpad());
    rig.frame("");
    CHECK_FALSE(rig.button.takesDpad());

    ActionState a;
    for (bool& b : a.down) b = true;
    for (bool& b : a.pressed) b = true;
    blockRadioDpad(a);
    for (const Action gone :
         {Action::LookLeft, Action::LookRight, Action::LookBack, Action::LookDown, Action::MenuUp,
          Action::MenuRight, Action::TrimNoseDown, Action::FlapsDown, Action::HdgBugInc,
          Action::AltBugDec, Action::RudderTrimLeft, Action::BaroInc}) {
        CHECK_FALSE(a.down[idx(gone)]);
        CHECK_FALSE(a.pressed[idx(gone)]);
    }
    for (const Action kept : {Action::LookHold, Action::RadioCall, Action::RadioPickUp,
                              Action::GearToggle, Action::Pause, Action::MapToggle})
        CHECK(a.down[idx(kept)]);
}

TEST_CASE("radio button: on the pad, L2 + D-pad looks around only while the list is closed") {
    InputSystem in;
    in.setConfig(defaultConfig());
    RadioButton button;
    const traffic::PlayerCalls calls = allCalls();
    std::vector<PlayerCall> made;
    auto frame = [&]() {
        ActionState a = in.update(kStepS);
        const RadioPress p = button.update(a, calls, kStepS, true);
        if (p.called) made.push_back(p.call);
        if (button.takesDpad()) blockRadioDpad(a);
        return a;
    };
    auto l2 = [&](bool down) { padAxis(in, SDL_CONTROLLER_AXIS_TRIGGERLEFT, down ? 1.0f : 0.0f); };

    l2(true);
    padButton(in, PadInput::DpadLeft, true);
    ActionState a = frame();
    CHECK(a.pressed[idx(Action::LookLeft)]);
    padButton(in, PadInput::DpadLeft, false);

    padButton(in, PadInput::A, true);
    for (int i = 0; i < 6; ++i) a = frame();
    REQUIRE(button.listOpen());
    CHECK_FALSE(a.down[idx(Action::GearToggle)]);
    padButton(in, PadInput::DpadRight, true);
    a = frame();
    CHECK_FALSE(a.down[idx(Action::LookRight)]);
    CHECK_FALSE(a.pressed[idx(Action::LookRight)]);
    CHECK(made == std::vector<PlayerCall>{PlayerCall::Option});
    a = frame();  // still held after the pick
    CHECK_FALSE(a.down[idx(Action::LookRight)]);
    padButton(in, PadInput::DpadRight, false);
    padButton(in, PadInput::A, false);
    frame();
    padButton(in, PadInput::DpadDown, true);
    a = frame();
    CHECK(a.pressed[idx(Action::LookBack)]);
    padButton(in, PadInput::DpadDown, false);
    frame();

    // L2 let go first: the list closes without a call, and A does not move the gear.
    padButton(in, PadInput::A, true);
    for (int i = 0; i < 6; ++i) frame();
    REQUIRE(button.listOpen());
    l2(false);
    a = frame();
    CHECK_FALSE(button.listOpen());
    CHECK_FALSE(a.down[idx(Action::GearToggle)]);
    CHECK_FALSE(a.pressed[idx(Action::GearToggle)]);
    padButton(in, PadInput::A, false);
    a = frame();
    CHECK_FALSE(a.pressed[idx(Action::GearToggle)]);
    CHECK(made.size() == 1);
    padButton(in, PadInput::DpadUp, true);  // and the D-pad trims again
    CHECK(frame().pressed[idx(Action::TrimNoseDown)]);
}

TEST_CASE("radio button: a call that waits is said once, after a second") {
    RadioWaitNotice notice;
    for (int i = 0; i < 8; ++i) CHECK_FALSE(notice.update(true, kStepS));  // 1 s
    CHECK(notice.update(true, kStepS));
    for (int i = 0; i < 20; ++i) CHECK_FALSE(notice.update(true, kStepS));
    CHECK_FALSE(notice.update(false, kStepS));
    for (int i = 0; i < 8; ++i) CHECK_FALSE(notice.update(true, kStepS));
    CHECK(notice.update(true, kStepS));  // the next wait is said again
    notice.reset();
    CHECK_FALSE(notice.update(true, kStepS));
}

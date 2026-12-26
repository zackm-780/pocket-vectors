#pragma once
// Semantic input actions. P2 binds physical inputs (keyboard, gamepad) to these.

namespace fsim {

// BugRate (additive, P2): L1 + right stick Y, rate-based VS / speed bug adjust, +1 = increase.
enum class Axis { Pitch, Roll, Rudder, ThrottleRate, LookYaw, LookPitch, BugRate, Count };

enum class Action {
    TrimNoseUp,
    TrimNoseDown,
    FlapsUp,
    FlapsDown,
    GearToggle,
    Brakes,
    ParkingBrake,
    SpeedbrakeCycle,
    ReverseToggle,
    HudDeclutter,
    MapToggle,
    Pause,
    LookHold,
    LookLeft,
    LookRight,
    LookBack,
    LookDown,
    ApToggle,
    AtToggle,
    FdToggle,
    HdgMode,
    NavMode,
    AprMode,
    AltMode,
    VsMode,
    HdgBugDec,
    HdgBugInc,
    AltBugDec,
    AltBugInc,
    SyncBugs,
    NavSourceCycle,
    DirectTo,
    RudderTrimLeft,
    RudderTrimRight,
    MenuUp,
    MenuDown,
    MenuLeft,
    MenuRight,
    MenuAccept,
    MenuBack,
    Screenshot,
    Quit,  // additive (P2): Select+Start chord or Ctrl+Q
    // Additive (I1): altimeter setting up / down one step (0.01 inHg or 1 hPa) and to standard.
    BaroInc,
    BaroDec,
    BaroStd,
    // Additive (W6): L3 cycles world-overlay presets. R3 stays unbound.
    OverlayPreset,
    // Additive (N7): TO/GA (L1 + L3) and FLC (L1 + Start); F6 / F7 on the keyboard.
    GoAround,
    FlcMode,
    // Additive (V1): cockpit <-> external chase view (L2 + L3, C on the keyboard).
    ViewToggle,
    // Additive (N11b): undo the last destructive plan edit within 10 s (R1 + Start, Ctrl+Z).
    PlanUndo,
    // Additive (U4): time acceleration 1x, 2x, 4x, 8x (L2 + X, T).
    TimeScaleCycle,
    // Additive (A9): the button to the tower (L2 + A, Y) and, while it is held, the four picks of
    // its list (L2 + D-pad, 1 to 4).
    RadioCall,
    RadioPickUp,
    RadioPickRight,
    RadioPickDown,
    RadioPickLeft,
    Count
};

struct ActionState {
    float axis[static_cast<int>(Axis::Count)] = {};   // -1..1 after deadzone/curve
    bool down[static_cast<int>(Action::Count)] = {};  // held
    bool pressed[static_cast<int>(Action::Count)] =
        {};  // edge this frame (auto-repeat where bound)
    // Additive (P2): auto-repeats fired so far in the current hold (0 on the first press).
    // Consumers use it to accelerate bug steps (see input/InputCurves.h acceleratedStep).
    int repeatCount[static_cast<int>(Action::Count)] = {};
};

}  // namespace fsim

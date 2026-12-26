#pragma once
// A9: what can be said to the tower, on the screen while the button is held: four choices in the
// shape of the D-pad on a dark plate (HUD.md section 3).

#include "hud/HudLogic.h"
#include "hud/Renderer2D.h"
#include "traffic/Tower.h"

namespace fsim {

namespace hudzones {
// Centred, in the sky between the heading tape and the flight path marker: low on the screen the
// messages, the LOC scale and the radio's rows leave no room for it.
constexpr HudRect kRadioList{116, 72, 408, 108};
}  // namespace hudzones

// The plate, the title (`station` and TOWER, or why nothing can be said) and the choices that are
// offered now. Draw it in a batch of its own, so that the plate covers the HUD beneath. No
// allocation.
void drawRadioList(Renderer2D& r, const traffic::PlayerCalls& calls, const char* station,
                   Color accent);

}  // namespace fsim

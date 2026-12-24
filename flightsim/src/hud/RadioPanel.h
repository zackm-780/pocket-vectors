#pragma once
// A7: what was said on the radio, as two rows of size S at the bottom left (HUD.md section 3).

#include "hud/HudLogic.h"
#include "hud/Renderer2D.h"
#include "traffic/RadioCalls.h"

namespace fsim {

namespace hudzones {
// Left anchored, under the LOC scale (y 392) and above the status panel: 50 characters of size S.
constexpr HudRect kRadioPanel{16, 403, 340, 27};
constexpr float kRadioRow1BaselinePx = 414.0f, kRadioRow2BaselinePx = 427.0f;
}  // namespace hudzones

// One monospaced line per row: the station in `accent`, the rest white, a read back dimmer. An
// empty row draws nothing. No allocation.
void drawRadioPanel(Renderer2D& r, const traffic::RadioText& text, Color accent);

}  // namespace fsim

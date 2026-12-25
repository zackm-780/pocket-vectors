#pragma once
// A9: the rows of what the player and the tower say to each other (TRAFFIC.md section 12, card A9
// steps 3 and 4). radioText() comes here for those kinds. The spoken words are in
// audio/RadioSpeech.cpp. No allocation.

#include "traffic/RadioCalls.h"

namespace fsim::traffic {

// Always fits. The player's call: one row, or two with the call sign at the end of the first. The
// tower's: one row and the read back in the second; when it is too long, both rows are the tower's.
void towerRadioText(const RadioFacts& facts, RadioText& out);

// "SOUTHEAST": 0 north, 1 northeast .. 7 northwest.
const char* compassName(int compass8);

}  // namespace fsim::traffic

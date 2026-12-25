#include "traffic/TowerWords.h"

#include <cstdio>

namespace fsim::traffic {

void towerRadioText(const RadioFacts& facts, RadioText& out) {
    std::snprintf(out.rows[0].text, sizeof out.rows[0].text, "%s", radioCallKindName(facts.kind));
}

const char* compassName(int compass8) {
    static constexpr const char* kNames[] = {"NORTH", "NORTHEAST", "EAST", "SOUTHEAST",
                                             "SOUTH", "SOUTHWEST", "WEST", "NORTHWEST"};
    return kNames[static_cast<unsigned>(compass8) % 8];
}

}  // namespace fsim::traffic

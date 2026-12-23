#pragma once
// A4: what the radio and the traffic ask about an airport, from Airport::ops (DATA.md 5.11) with a
// default wherever the data says nothing. The common frequency is just airport.ops.ctafMhz.

#include <string>
#include <string_view>

#include "core/NavTypes.h"
#include "world/Atmosphere.h"

namespace fsim::traffic {

bool hasTower(const Airport& airport);

// False without a tower. Hours "HHMM-HHMM" are local clock time, open from the first up to but not
// including the second; "24" and any other text count as open. Local time is an approximation from
// the longitude (15 degrees an hour) with US daylight time: it is an hour out near a time zone
// border on the wrong side of it, and in summer in Arizona and Hawaii, which keep standard time.
bool towerOpen(const Airport& airport, const world::UtcTime& utc);

// The traffic pattern's altitude: the published one (which is for light aircraft) or a default.
double patternAltMslFt(const Airport& airport, bool jet);

// Whether the pattern for landing on this runway ("28R") turns right.
bool rightTraffic(const Airport& airport, std::string_view runwayIdent);

// The name on the radio: "NORTH BEND". The tower's call, else the airport's name without "Airport",
// "Municipal" and the like. Builds a string: ask once per airport, not every tick.
std::string radioName(const Airport& airport);

}  // namespace fsim::traffic

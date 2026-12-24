#pragma once
// U3: flight conditions. The choices of the CONDITIONS screen (time of day, weather, wind and where
// the wind comes from) and what they mean as Scenario fields: time_utc, [weather] and [clouds]. The
// choices travel in the scenario's [conditions] section, so RESUME, RESTART and the next NEW FLIGHT
// show them. Also the clock that moves the sun during a flight. Pure logic: no GL, no UI state.

#include <cstdint>
#include <string>

#include "app/Scenario.h"
#include "core/AircraftProfile.h"
#include "world/Atmosphere.h"
#include "world/CloudsLogic.h"

namespace fsim {

// ---- the choices ---------------------------------------------------------------------------------

// Default writes no time: noon on 21 June (defaultStartUtc). RealTime is the device's clock.
enum class TimeChoice { Default, Dawn, Morning, Noon, Afternoon, Dusk, Night, RealTime };
constexpr int kTimeChoiceCount = 8;
// AsReported writes nothing: the METAR when there is one, else clear and calm.
enum class WeatherChoice { AsReported, Clear, Few, Broken, Overcast, LowIfr };
constexpr int kWeatherChoiceCount = 6;
enum class WindChoice { AsReported, Calm, Light, Breezy, Strong };
constexpr int kWindChoiceCount = 5;
// Relative to the start runway (a start in the air heads along the runway too).
enum class WindFrom { Ahead, Left45, Right45, LeftCross, RightCross };
constexpr int kWindFromCount = 5;

struct FlightConditions {
    TimeChoice time = TimeChoice::Default;
    WeatherChoice weather = WeatherChoice::AsReported;
    WindChoice wind = WindChoice::AsReported;
    WindFrom windFrom = WindFrom::Ahead;

    bool operator==(const FlightConditions& o) const {
        return time == o.time && weather == o.weather && wind == o.wind && windFrom == o.windFrom;
    }
    // Nothing is chosen (windFrom means nothing without a wind).
    bool isDefault() const {
        return time == TimeChoice::Default && weather == WeatherChoice::AsReported &&
               wind == WindChoice::AsReported;
    }
    // WIND FROM only matters for a wind that blows from somewhere.
    bool windHasDirection() const {
        return wind != WindChoice::AsReported && wind != WindChoice::Calm;
    }
};

// Where the flight starts.
struct ConditionsSite {
    double latDeg = 0, lonDeg = 0;
    float headingTrueDeg = 0;  // start runway
};

// ---- choices -> scenario ---------------------------------------------------------------------------

// Writes the choices ([conditions]) and what they mean into `s`. A choice left at its default writes
// nothing, so a flight without any choice is the same scenario as before U3. `nowUtc` is used by
// RealTime and, S3, decides with the site's position whether an OVERCAST flight rains.
void applyConditions(const FlightConditions& c, const ConditionsSite& site,
                     const world::UtcTime& nowUtc, Scenario& s);
// The remembered choices. Unknown words read as the default.
FlightConditions conditionsFromScenario(const Scenario& s);

// The UTC time of a choice on 21 June at the site (RealTime: nowUtc). Dawn and dusk put the sun 2
// degrees above the horizon, or as near to that as the latitude allows; night is solar midnight.
world::UtcTime conditionsUtc(TimeChoice t, double latDeg, double lonDeg,
                             const world::UtcTime& nowUtc);

// Speeds of a wind choice in knots (0 for AsReported and Calm); gustKt 0 = no gusts.
struct WindSpeeds {
    float windKt = 0, gustKt = 0, turbulence = 0;
};
WindSpeeds windSpeeds(WindChoice w);
// Crosswind of the choices on the start runway, gusts included, + from the right.
float peakCrosswindKt(const FlightConditions& c);

// SURPRISE ME: all four at random, the same for the same seed. Never a peak crosswind above
// kSurpriseMaxPistonCrosswindKt for a piston aircraft, never LowIfr without an approach.
constexpr float kSurpriseMaxPistonCrosswindKt = 15.0f;
FlightConditions surpriseConditions(std::uint32_t seed, AircraftCategory category,
                                    bool approachLoaded);

// The CLOUDS setting for this flight: a chosen WEATHER, or a challenge (U6), beats the setting's
// manual layer. OFF stays off (it saves frames on the handheld).
world::CloudMode cloudModeForFlight(world::CloudMode setting, const Scenario& s);

// ---- text ------------------------------------------------------------------------------------------

const char* timeLabel(TimeChoice t);
const char* weatherLabel(WeatherChoice w);
const char* windLabel(WindChoice w);
const char* windFromLabel(WindFrom f);
// One line for the NEW FLIGHT row: "DUSK  BROKEN  LIGHT XWIND L"; "AS REPORTED, NOON" by default.
std::string conditionsSummary(const FlightConditions& c);
// What a choice means, for the hint under the list: "OVERCAST AT 1800 FT, VISIBILITY 8 KM".
std::string timeHint(TimeChoice t);
std::string weatherHint(WeatherChoice w);
std::string windHint(WindChoice w);

// ---- the sky's clock --------------------------------------------------------------------------------

// Without a time in the scenario: 21 June, 12:00 local mean solar time at the start longitude.
world::UtcTime defaultStartUtc(double lonDeg);
world::UtcTime utcPlusSeconds(const world::UtcTime& t, double seconds);
std::string utcText(const world::UtcTime& t);  // "2026-06-21T18:00:00", as time_utc

// The time in the sky: the start time plus the simulation time, so it stops with the pause menu.
class SkyClock {
public:
    static constexpr double kStepS = 10.0;  // the sun moves 0.04 degrees in a step

    // A flight begins; the time at simTimeS 0 is startUtc.
    void start(const world::UtcTime& startUtc) {
        startUtc_ = startUtc;
        shownSimTimeS_ = 0;
    }
    // True, with the new time in `out`, when the time has moved by kStepS or more since the last one.
    bool advance(double simTimeS, world::UtcTime& out);

private:
    world::UtcTime startUtc_;
    double shownSimTimeS_ = 0;
};

}  // namespace fsim

#include "ui/FlightConditions.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>

#include "core/Geo.h"
#include "core/Units.h"

namespace fsim {

using world::UtcTime;

namespace {

// ---- tables (enum order) -----------------------------------------------------------------------

struct ChoiceText {
    const char* word;       // in the scenario's [conditions]
    const char* label;      // on the CONDITIONS screen
    const char* shortText;  // in the summary
};

constexpr ChoiceText kTimes[kTimeChoiceCount] = {{"default", "DEFAULT (NOON)", ""},
                                                 {"dawn", "DAWN", "DAWN"},
                                                 {"morning", "MORNING", "MORNING"},
                                                 {"noon", "NOON", "NOON"},
                                                 {"afternoon", "AFTERNOON", "AFTERNOON"},
                                                 {"dusk", "DUSK", "DUSK"},
                                                 {"night", "NIGHT", "NIGHT"},
                                                 {"real_time", "REAL TIME NOW", "REAL TIME"}};

constexpr ChoiceText kWeathers[kWeatherChoiceCount] = {
    {"as_reported", "AS REPORTED", ""},   {"clear", "CLEAR", "CLEAR"},
    {"few", "FEW CLOUDS", "FEW CLOUDS"},  {"broken", "BROKEN", "BROKEN"},
    {"overcast", "OVERCAST", "OVERCAST"}, {"low_ifr", "LOW IFR", "LOW IFR"}};

constexpr ChoiceText kWinds[kWindChoiceCount] = {{"as_reported", "AS REPORTED", ""},
                                                 {"calm", "CALM", "CALM"},
                                                 {"light", "LIGHT", "LIGHT"},
                                                 {"breezy", "BREEZY", "BREEZY"},
                                                 {"strong", "STRONG", "STRONG"}};

constexpr ChoiceText kWindFroms[kWindFromCount] = {{"ahead", "AHEAD", "HEADWIND"},
                                                   {"left_45", "LEFT 45", "WIND L45"},
                                                   {"right_45", "RIGHT 45", "WIND R45"},
                                                   {"left_cross", "LEFT CROSS", "XWIND L"},
                                                   {"right_cross", "RIGHT CROSS", "XWIND R"}};
constexpr float kWindFromOffsetDeg[kWindFromCount] = {0, -45, 45, -90, 90};

struct SkySpec {
    const char* text;
    bool hasLayer;
    world::CloudCover cover;
    float baseAglFt, visibilityM;
    float rainChance01;  // S3: the share of flights with light rain (1 = drizzle, always)
};
// 25 km is the atmosphere's clear air, what a METAR's "10 km or more" shows as well.
constexpr float kClearVisibilityM = world::Atmosphere::kDefaultVisibilityM;
constexpr SkySpec kSkies[kWeatherChoiceCount] = {
    {"", false, world::CloudCover::Few, 0, 0, 0},  // AsReported: not used
    {"NO CLOUDS", false, world::CloudCover::Few, 0, kClearVisibilityM, 0},
    {"FEW CLOUDS", true, world::CloudCover::Few, 4500, kClearVisibilityM, 0},
    {"BROKEN CLOUDS", true, world::CloudCover::Broken, 3000, 16000, 0},
    {"OVERCAST", true, world::CloudCover::Overcast, 1800, 8000, 0.4f},
    {"OVERCAST", true, world::CloudCover::Overcast, 400, 2400, 1.0f}};

constexpr WindSpeeds kWindSpeeds[kWindChoiceCount] = {
    {0, 0, 0}, {0, 0, 0}, {6, 0, 0}, {14, 0, 0.3f}, {22, 32, 0.6f}};

template <typename E, int N> const ChoiceText& textOf(const ChoiceText (&table)[N], E value) {
    return table[std::clamp(static_cast<int>(value), 0, N - 1)];
}
template <typename E, int N>
E choiceFromWord(const ChoiceText (&table)[N], const std::string& word) {
    for (int i = 0; i < N; ++i)
        if (word == table[i].word) return static_cast<E>(i);
    return static_cast<E>(0);
}
// The word of a choice, empty for the default (the first of each table), which is not written.
template <typename E, int N> std::string wordToWrite(const ChoiceText (&table)[N], E value) {
    return static_cast<int>(value) == 0 ? "" : textOf(table, value).word;
}

// ---- S3: rain ----------------------------------------------------------------------------------

std::uint64_t mix64(std::uint64_t x) {  // the splitmix64 finalizer
    x += 0x9E3779B97F4A7C15ull;
    x ^= x >> 30;
    x *= 0xBF58476D1CE4E5B9ull;
    x ^= x >> 27;
    x *= 0x94D049BB133111EBull;
    return x ^ (x >> 31);
}

// [0, 1) from the date, the second and the place the flight is set up: no random generator, so the
// same inputs give the same weather.
double flightDraw01(const UtcTime& t, const ConditionsSite& site) {
    std::uint64_t h = 0;
    for (const long long v : {t.year * 10000LL + t.month * 100 + t.day,
                              t.hour * 3600LL + t.minute * 60 + static_cast<long long>(t.second),
                              std::llround(site.latDeg * 1e4), std::llround(site.lonDeg * 1e4)})
        h = mix64(h ^ static_cast<std::uint64_t>(v));
    return static_cast<double>(h >> 40) / 16777216.0;
}

// ---- the sun -----------------------------------------------------------------------------------------

constexpr double kLowSunDeg = 2.0;             // dawn and dusk
constexpr double kMorningHourAngleDeg = -60;   // 08:00 solar time
constexpr double kAfternoonHourAngleDeg = 60;  // 16:00

// The time on 21 June (UTC date) when the sun's hour angle at lonDeg is hourAngleDeg (0 = solar
// noon, negative = morning).
UtcTime utcAtMinute(double utcMin) {
    UtcTime t;  // 21 June
    const long daySec = std::lround(utcMin * 60.0) % 86400;
    t.hour = static_cast<int>(daySec / 3600);
    t.minute = static_cast<int>(daySec / 60 % 60);
    t.second = static_cast<double>(daySec % 60);
    return t;
}
UtcTime utcAtHourAngle(double hourAngleDeg, double lonDeg, const world::SolarPosition& sun) {
    // solarPosition: subsolarLon = -(utcMin + EoT - 720) / 4, and hour angle = lon - subsolarLon.
    const double min = 720.0 - sun.equationOfTimeMin - 4.0 * (lonDeg - hourAngleDeg);
    return utcAtMinute(std::fmod(std::fmod(min, 1440.0) + 1440.0, 1440.0));
}

// Hour angle (0..180 degrees) at which the sun stands elevDeg above the horizon. Where it never
// gets that low (or that high), the closest it comes: midnight (or noon).
double hourAngleAtElevationDeg(double elevDeg, double latDeg, const world::SolarPosition& sun) {
    const double lat = degToRad(latDeg), decl = sun.declinationRad;
    const double den = std::max(1e-9, std::cos(lat) * std::cos(decl));
    const double cosH = (std::sin(degToRad(elevDeg)) - std::sin(lat) * std::sin(decl)) / den;
    return radToDeg(std::acos(std::clamp(cosH, -1.0, 1.0)));
}

std::string cloudText(const SkySpec& k) {
    char b[80];
    if (k.hasLayer)
        std::snprintf(b, sizeof b, "%s AT %.0f FT, VISIBILITY %g KM", k.text,
                      static_cast<double>(k.baseAglFt), static_cast<double>(k.visibilityM) / 1000);
    else
        std::snprintf(b, sizeof b, "%s, VISIBILITY %g KM", k.text,
                      static_cast<double>(k.visibilityM) / 1000);
    std::string out = b;
    if (k.rainChance01 >= 1)  // S3
        out += ", DRIZZLE";
    else if (k.rainChance01 > 0)
        out += ", MAYBE RAIN";
    return out;
}

}  // namespace

// ---- choices -> scenario ---------------------------------------------------------------------------

WindSpeeds windSpeeds(WindChoice w) {
    return kWindSpeeds[std::clamp(static_cast<int>(w), 0, kWindChoiceCount - 1)];
}

float peakCrosswindKt(const FlightConditions& c) {
    const WindSpeeds w = windSpeeds(c.wind);
    const double offsetRad = degToRad(kWindFromOffsetDeg[static_cast<int>(c.windFrom)]);
    return static_cast<float>(std::max(w.windKt, w.gustKt) * std::sin(offsetRad));
}

UtcTime conditionsUtc(TimeChoice choice, double latDeg, double lonDeg, const UtcTime& nowUtc) {
    if (choice == TimeChoice::RealTime) return nowUtc;
    if (choice == TimeChoice::Default) return defaultStartUtc(lonDeg);
    UtcTime t;
    // The declination and the equation of time move a little during the day: solve, then once more
    // with the sun of the first answer.
    for (int i = 0; i < 2; ++i) {
        const world::SolarPosition sun = world::solarPosition(t);
        double hourAngleDeg = 0;
        switch (choice) {
        case TimeChoice::Dawn:
            hourAngleDeg = -hourAngleAtElevationDeg(kLowSunDeg, latDeg, sun);
            break;
        case TimeChoice::Morning: hourAngleDeg = kMorningHourAngleDeg; break;
        case TimeChoice::Afternoon: hourAngleDeg = kAfternoonHourAngleDeg; break;
        case TimeChoice::Dusk:
            hourAngleDeg = hourAngleAtElevationDeg(kLowSunDeg, latDeg, sun);
            break;
        case TimeChoice::Night: hourAngleDeg = 180; break;
        case TimeChoice::Default:
        case TimeChoice::Noon:
        case TimeChoice::RealTime: break;
        }
        t = utcAtHourAngle(hourAngleDeg, lonDeg, sun);
    }
    return t;
}

void applyConditions(const FlightConditions& c, const ConditionsSite& site, const UtcTime& nowUtc,
                     Scenario& s) {
    s.conditions.time = wordToWrite(kTimes, c.time);
    s.conditions.weather = wordToWrite(kWeathers, c.weather);
    s.conditions.wind = wordToWrite(kWinds, c.wind);
    s.conditions.windFrom = wordToWrite(kWindFroms, c.windFrom);

    if (c.time != TimeChoice::Default)
        s.timeUtc = utcText(conditionsUtc(c.time, site.latDeg, site.lonDeg, nowUtc));

    if (c.weather != WeatherChoice::AsReported) {
        const SkySpec& sky = kSkies[static_cast<int>(c.weather)];
        s.weather.visibilityM = sky.visibilityM;
        // S3: always written, so a METAR's rain does not come back. Decided here, once: the
        // scenario keeps it for RESTART and RESUME.
        world::Precip precip;
        if (flightDraw01(nowUtc, site) < sky.rainChance01)
            precip.strength = world::PrecipStrength::Light;
        s.weather.precip = precip;
        s.clouds = world::CloudSetup{};
        s.clouds.set = true;  // also without a layer: the METAR's clouds must not come back
        if (sky.hasLayer) {
            world::CloudLayerSpec layer;
            layer.cover = sky.cover;
            layer.baseAglFt = sky.baseAglFt;
            s.clouds.layers.push_back(layer);
        }
    }

    if (c.wind != WindChoice::AsReported) {
        const WindSpeeds w = windSpeeds(c.wind);
        const float offsetDeg =
            c.windHasDirection() ? kWindFromOffsetDeg[static_cast<int>(c.windFrom)] : 0.0f;
        const float fromTrueDeg = static_cast<float>(wrap360(site.headingTrueDeg + offsetDeg));
        s.weather.windFromTrueDeg = s.windFromTrueDeg = fromTrueDeg;
        s.weather.windKt = s.windSpeedKt = w.windKt;
        s.weather.gustKt = w.gustKt > 0 ? std::optional<float>(w.gustKt) : std::nullopt;
        s.weather.turbulence = w.turbulence > 0 ? std::optional<float>(w.turbulence) : std::nullopt;
        s.weather.uniformWind = false;  // veers and strengthens with height, like a METAR wind
    }
}

FlightConditions conditionsFromScenario(const Scenario& s) {
    FlightConditions c;
    c.time = choiceFromWord<TimeChoice>(kTimes, s.conditions.time);
    c.weather = choiceFromWord<WeatherChoice>(kWeathers, s.conditions.weather);
    c.wind = choiceFromWord<WindChoice>(kWinds, s.conditions.wind);
    c.windFrom = choiceFromWord<WindFrom>(kWindFroms, s.conditions.windFrom);
    return c;
}

FlightConditions surpriseConditions(std::uint32_t seed, AircraftCategory category,
                                    bool approachLoaded) {
    std::mt19937 rng(seed);
    // rng() % n rather than a distribution: the same on every standard library.
    auto pick = [&](int first, int last) {
        return first + static_cast<int>(rng() % static_cast<unsigned>(last - first + 1));
    };
    FlightConditions c;
    // Something definite: neither the default time, the real clock nor AS REPORTED.
    c.time = static_cast<TimeChoice>(
        pick(static_cast<int>(TimeChoice::Dawn), static_cast<int>(TimeChoice::Night)));
    c.weather = static_cast<WeatherChoice>(
        pick(static_cast<int>(WeatherChoice::Clear),
             static_cast<int>(approachLoaded ? WeatherChoice::LowIfr : WeatherChoice::Overcast)));
    do {  // ends: AHEAD has no crosswind
        c.wind = static_cast<WindChoice>(
            pick(static_cast<int>(WindChoice::Calm), static_cast<int>(WindChoice::Strong)));
        c.windFrom = static_cast<WindFrom>(pick(0, kWindFromCount - 1));
    } while (category == AircraftCategory::Piston &&
             std::fabs(peakCrosswindKt(c)) > kSurpriseMaxPistonCrosswindKt);
    return c;
}

world::CloudMode cloudModeForFlight(world::CloudMode setting, const Scenario& s) {
    if (setting == world::CloudMode::Off) return setting;
    // U6: a challenge's clouds are its own.
    const bool own =
        !s.challengeId.empty() || conditionsFromScenario(s).weather != WeatherChoice::AsReported;
    return own ? world::CloudMode::Auto : setting;
}

// ---- text ------------------------------------------------------------------------------------------

const char* timeLabel(TimeChoice t) {
    return textOf(kTimes, t).label;
}
const char* weatherLabel(WeatherChoice w) {
    return textOf(kWeathers, w).label;
}
const char* windLabel(WindChoice w) {
    return textOf(kWinds, w).label;
}
const char* windFromLabel(WindFrom f) {
    return textOf(kWindFroms, f).label;
}

std::string conditionsSummary(const FlightConditions& c) {
    if (c.isDefault()) return "AS REPORTED, NOON";
    std::string out = textOf(kTimes, c.time).shortText;
    auto add = [&](const std::string& text) {
        if (text.empty()) return;
        if (!out.empty()) out += "  ";
        out += text;
    };
    add(textOf(kWeathers, c.weather).shortText);
    std::string wind = textOf(kWinds, c.wind).shortText;
    if (c.windHasDirection()) wind += std::string(" ") + textOf(kWindFroms, c.windFrom).shortText;
    add(wind);
    return out;
}

std::string timeHint(TimeChoice t) {
    switch (t) {
    case TimeChoice::Default: return "NOON ON 21 JUNE";
    case TimeChoice::Dawn: return "THE SUN HAS JUST COME UP";
    case TimeChoice::Morning: return "8 IN THE MORNING, SUN TIME";
    case TimeChoice::Noon: return "THE SUN AT ITS HIGHEST";
    case TimeChoice::Afternoon: return "4 IN THE AFTERNOON, SUN TIME";
    case TimeChoice::Dusk: return "THE SUN IS ABOUT TO SET";
    case TimeChoice::Night: return "MIDNIGHT, SUN TIME";
    case TimeChoice::RealTime: return "THE DATE AND TIME OF THIS DEVICE";
    }
    return "";
}

std::string weatherHint(WeatherChoice w) {
    if (w == WeatherChoice::AsReported) return "THE AIRPORT'S METAR WHEN THERE IS ONE, ELSE CLEAR";
    return cloudText(kSkies[static_cast<int>(w)]);
}

std::string windHint(WindChoice w) {
    if (w == WindChoice::AsReported) return "THE AIRPORT'S METAR WHEN THERE IS ONE, ELSE CALM";
    if (w == WindChoice::Calm) return "NO WIND";
    const WindSpeeds k = windSpeeds(w);
    char b[80];
    if (k.gustKt > 0)
        std::snprintf(b, sizeof b, "%.0f KT GUSTING %.0f, MODERATE TURBULENCE",
                      static_cast<double>(k.windKt), static_cast<double>(k.gustKt));
    else
        std::snprintf(b, sizeof b, "%.0f KT%s", static_cast<double>(k.windKt),
                      k.turbulence > 0 ? ", LIGHT TURBULENCE" : "");
    return b;
}

// ---- the sky's clock --------------------------------------------------------------------------------

UtcTime defaultStartUtc(double lonDeg) {
    UtcTime noon;  // 21 June
    const double utcH = std::fmod(12.0 - lonDeg / 15.0 + 24.0, 24.0);
    noon.hour = static_cast<int>(std::floor(utcH));
    noon.minute = static_cast<int>((utcH - noon.hour) * 60.0);
    return noon;
}

UtcTime utcPlusSeconds(const UtcTime& t, double seconds) {
    double daySec = t.hour * 3600.0 + t.minute * 60.0 + t.second + seconds;
    int days = static_cast<int>(std::floor(daySec / 86400.0));
    daySec -= days * 86400.0;
    UtcTime out = t;
    auto daysInMonth = [&out]() {
        static constexpr int kDays[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
        const bool leap = (out.year % 4 == 0 && out.year % 100 != 0) || out.year % 400 == 0;
        return out.month == 2 && leap ? 29 : kDays[out.month - 1];
    };
    for (; days > 0; --days) {
        if (++out.day <= daysInMonth()) continue;
        out.day = 1;
        if (++out.month > 12) {
            out.month = 1;
            ++out.year;
        }
    }
    for (; days < 0; ++days) {
        if (--out.day >= 1) continue;
        if (--out.month < 1) {
            out.month = 12;
            --out.year;
        }
        out.day = daysInMonth();
    }
    out.hour = static_cast<int>(daySec / 3600.0);
    out.minute = static_cast<int>((daySec - out.hour * 3600.0) / 60.0);
    out.second = daySec - out.hour * 3600.0 - out.minute * 60.0;
    return out;
}

std::string utcText(const UtcTime& t) {
    char b[64];
    std::snprintf(b, sizeof b, "%04d-%02d-%02dT%02d:%02d:%02d", t.year, t.month, t.day, t.hour,
                  t.minute, static_cast<int>(t.second));
    return b;
}

bool SkyClock::advance(double simTimeS, UtcTime& out) {
    if (std::fabs(simTimeS - shownSimTimeS_) < kStepS) return false;
    shownSimTimeS_ = simTimeS;
    out = utcPlusSeconds(startUtc_, simTimeS);
    return true;
}

}  // namespace fsim

#include "traffic/AirportOps.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace fsim::traffic {
namespace {

constexpr double kLightPatternAglFt = 1000;
constexpr double kJetPatternAglFt = 1500;
constexpr double kJetAbovePatternFt = 500;  // AIM 4-3-3: large and turbine above the published one
constexpr double kDegPerHour = 15;
constexpr int kMinutesPerDay = 24 * 60;

// Days since 1970-01-01 of a Gregorian date.
long daysFromCivil(int year, int month, int day) {
    const int y = month <= 2 ? year - 1 : year;  // the year that starts in March
    const int era = (y >= 0 ? y : y - 399) / 400;
    const int yearOfEra = y - era * 400;
    const int dayOfYear = (153 * (month > 2 ? month - 3 : month + 9) + 2) / 5 + day - 1;
    const int dayOfEra = yearOfEra * 365 + yearOfEra / 4 - yearOfEra / 100 + dayOfYear;
    return era * 146097L + dayOfEra - 719468L;
}

// The day number of the nth Sunday (1 = first) of a month.
long sunday(int year, int month, int nth) {
    const long first = daysFromCivil(year, month, 1);
    const int weekday = static_cast<int>(((first + 4) % 7 + 7) % 7);  // 0 = Sunday
    return first + (7 - weekday) % 7 + 7 * (nth - 1);
}

// The local clock in minutes after midnight.
int localMinute(const world::UtcTime& utc, double lonDeg) {
    const long offsetH = std::lround(lonDeg / kDegPerHour);
    const long standard = daysFromCivil(utc.year, utc.month, utc.day) * kMinutesPerDay +
                          (utc.hour + offsetH) * 60 + utc.minute;
    // US daylight time, in standard time: from 02:00 on the second Sunday of March to 01:00 (02:00
    // on the daylight clock) on the first Sunday of November. New Year is outside in any year.
    const long from = sunday(utc.year, 3, 2) * kMinutesPerDay + 2 * 60;
    const long to = sunday(utc.year, 11, 1) * kMinutesPerDay + 60;
    const long local = standard + (standard >= from && standard < to ? 60 : 0);
    return static_cast<int>((local % kMinutesPerDay + kMinutesPerDay) % kMinutesPerDay);
}

std::string_view trimSpaces(std::string_view s) {
    while (!s.empty() && s.front() == ' ') s.remove_prefix(1);
    while (!s.empty() && s.back() == ' ') s.remove_suffix(1);
    return s;
}

// "HHMM" as minutes after midnight, up to 2400.
bool clockMinute(std::string_view s, int& out) {
    if (s.size() != 4) return false;
    int v = 0;
    for (const char c : s) {
        if (c < '0' || c > '9') return false;
        v = v * 10 + (c - '0');
    }
    const int hour = v / 100, minute = v % 100;
    out = hour * 60 + minute;
    return minute < 60 && out <= kMinutesPerDay;
}

bool genericWord(std::string_view word) {
    static constexpr std::string_view kWords[] = {
        "AIRPORT",  "AIRFIELD",      "AIRPARK", "AIRSTRIP",  "FIELD",    "MUNICIPAL",
        "REGIONAL", "INTERNATIONAL", "INTL",    "EXECUTIVE", "MEMORIAL", "SEAPLANE"};
    return std::find(std::begin(kWords), std::end(kWords), word) != std::end(kWords);
}

}  // namespace

bool hasTower(const Airport& airport) {
    return !airport.ops.towerCall.empty();
}

bool towerOpen(const Airport& airport, const world::UtcTime& utc) {
    if (!hasTower(airport)) return false;
    const std::string_view hours = trimSpaces(airport.ops.towerHours);
    const size_t dash = hours.find('-');
    int open = 0, close = 0;
    if (dash == std::string_view::npos || !clockMinute(trimSpaces(hours.substr(0, dash)), open) ||
        !clockMinute(trimSpaces(hours.substr(dash + 1)), close) || open == kMinutesPerDay)
        return true;
    close %= kMinutesPerDay;  // 2400 and 0000 are both midnight
    if (open == close) return true;
    const int now = localMinute(utc, airport.lonDeg);
    return open < close ? now >= open && now < close : now >= open || now < close;
}

double patternAltMslFt(const Airport& airport, bool jet) {
    const double publishedFt = airport.ops.patternAltMslFt;
    const double elevFt = airport.elevFt;
    if (!jet) return publishedFt > 0 ? publishedFt : elevFt + kLightPatternAglFt;
    const double jetFt = elevFt + kJetPatternAglFt;
    return publishedFt > 0 ? std::max(jetFt, publishedFt + kJetAbovePatternFt) : jetFt;
}

bool rightTraffic(const Airport& airport, std::string_view runwayIdent) {
    const std::vector<std::string>& right = airport.ops.rightTraffic;
    return std::find(right.begin(), right.end(), runwayIdent) != right.end();
}

std::string radioName(const Airport& airport) {
    if (hasTower(airport)) return airport.ops.towerCall;
    // Upper case, dashes as spaces; a '/' or '(' starts something that isn't said.
    std::string text;
    const std::string_view name = airport.name;
    for (size_t i = 0; i < name.size(); ++i) {
        const char c = name[i];
        if (c == '/' || c == '(') break;
        const std::string_view rest = name.substr(i, 3);
        if (rest == "\xE2\x80\x93" || rest == "\xE2\x80\x94") {  // en and em dash
            text += ' ';
            i += 2;
        } else if (c == '-') {
            text += ' ';
        } else {
            text += c >= 'a' && c <= 'z' ? static_cast<char>(c - 'a' + 'A') : c;
        }
    }
    std::vector<std::string_view> words;
    const std::string_view all = text;
    for (size_t i = 0; i < all.size();) {
        const size_t end = std::min(all.find(' ', i), all.size());
        if (end > i) {
            const std::string_view word = all.substr(i, end - i);
            if (!words.empty() && genericWord(word)) break;
            words.push_back(word);
        }
        i = end + 1;
    }
    if (words.size() > 1 && words.back() == "STATE") words.pop_back();
    std::string out;
    for (const std::string_view word : words) {
        if (!out.empty()) out += ' ';
        out += word;
    }
    return out.empty() ? airport.ident : out;
}

}  // namespace fsim::traffic

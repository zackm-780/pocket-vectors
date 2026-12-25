#pragma once
// A4: call signs for traffic (TRAFFIC.md section 11): the names, their weights, the flight number
// ranges and the excluded numbers come from assets/traffic/callsigns.ini.

#include <array>
#include <bitset>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "traffic/TrafficTypes.h"

namespace fsim {
class Ini;
}

namespace fsim::traffic {

class TrafficRng;  // TrafficSystem.h, which includes this header

constexpr int kRegistrationLen = 7;  // "N12345" and the NUL

// A US registration, "N" and 3 to 5 characters by the FAA pattern: a first digit 1-9, then digits,
// with at most two letters (never I or O) at the end. Mostly 5.
void makeRegistration(TrafficRng& rng, char (&out)[kRegistrationLen]);

class Callsigns {
public:
    // Replaces what was loaded before. Lines with a mistake are logged and skipped. False when the
    // file can't be read.
    bool loadFile(const std::string& path, std::string& error);
    void loadText(std::string_view text);
    int badLines() const { return badLines_; }

    // Finds the types the lines name in this list (index = TrafficAircraft::typeIndex). Returns how
    // many ids it does not know. Allocates.
    int bind(const std::vector<TrafficType>& types);

    // A9: the player's call sign. No call sign made from here on ends in its last two characters,
    // as if it were of the pool. Empty (or one character): nothing is reserved. Loading a file
    // forgets it.
    void reserve(std::string_view callSign);

    // A call sign for an aircraft, from the seed alone unless it clashes: never the same last two
    // characters as another one in the pool. `out` may be a call sign of the pool (the aircraft's
    // own). A type without a line, or nothing loaded: a registration. No allocation.
    void make(int typeIndex, std::uint64_t seed,
              const std::array<TrafficAircraft, kMaxTraffic>& pool,
              char (&out)[kCallSignLen]) const;

private:
    enum class Form : std::uint8_t {
        Registration,  // "N415BX"
        Suffix,        // "SKYHAWK 52B": the last three of a registration
        Flight         // "ALASKA 452"
    };
    // One line of [types] or [airlines].
    struct Line {
        std::string key;  // for the warnings
        std::string name;
        Form form = Form::Registration;
        float weight = 0;
        int low = 0, high = 0;             // Flight
        std::vector<std::string> typeIds;  // lower case
    };

    void parse(const Ini& ini);
    bool addType(const std::string& key, std::string_view value);
    bool addAirline(const std::string& key, std::string_view value);
    bool addExcluded(std::string_view value);

    std::vector<Line> lines_;
    std::vector<std::vector<int>> choices_;  // per type index: indices into lines_
    std::bitset<10000> excluded_;
    std::array<char, 2> reserved_{};  // A9: the last two of the player's, zeros: none
    int badLines_ = 0;
};

}  // namespace fsim::traffic

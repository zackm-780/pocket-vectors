#include <doctest/doctest.h>

#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "core/Ini.h"
#include "traffic/Callsigns.h"
#include "traffic/allocCounter.h"
#include "traffic/trafficFixture.h"

using namespace fsim;
using namespace fsim::traffic;
using namespace fsim::traffic::test;

namespace {

using Pool = std::array<TrafficAircraft, kMaxTraffic>;

std::string shippedPath() {
    return Paths::resolve({}).asset("assets/traffic/callsigns.ini");
}

Callsigns shipped() {
    Callsigns c;
    std::string error;
    REQUIRE_MESSAGE(c.loadFile(shippedPath(), error), error);
    CHECK(c.badLines() == 0);
    CHECK(c.bind(shippedTypes()) == 0);
    return c;
}

bool digit(char c) {
    return c >= '0' && c <= '9';
}
bool letter(char c) {
    return c >= 'A' && c <= 'Z' && c != 'I' && c != 'O';
}
// Digits, then at most two letters; the first is a digit.
bool registrationTail(const std::string& s) {
    size_t digits = 0;
    while (digits < s.size() && digit(s[digits])) ++digits;
    size_t letters = 0;
    while (digits + letters < s.size() && letter(s[digits + letters])) ++letters;
    return digits >= 1 && letters <= 2 && digits + letters == s.size();
}
bool registration(const std::string& s) {
    return s.size() >= 4 && s.size() <= 6 && s[0] == 'N' && s[1] != '0' &&
           registrationTail(s.substr(1));
}

// What the file allows for one type, read without the code under test.
struct Allowed {
    bool wholeRegistration = false;
    std::string spoken;                                  // "" = no [types] name
    std::map<std::string, std::pair<int, int>> flights;  // name -> numbers
    std::map<std::string, double> weight;                // name or "N"
};

struct File {
    std::vector<Allowed> types;
    std::set<int> excluded;

    File() {
        Ini ini;
        REQUIRE(ini.loadFile(shippedPath()));
        types.resize(shippedTypes().size());
        for (const Ini::Entry& e : ini.entries("types")) {
            const auto parts = splitTrim(e.second, ',');
            Allowed& a = types[static_cast<size_t>(typeIndex(e.first.c_str()))];
            a.weight[parts[0]] = std::atof(parts[1].c_str());
            if (parts[0] == "N")
                a.wholeRegistration = true;
            else
                a.spoken = parts[0];
        }
        for (const Ini::Entry& e : ini.entries("airlines")) {
            const auto parts = splitTrim(e.second, ',');
            const auto range = splitTrim(parts[2], '-');
            for (const std::string& id : splitTrim(parts[3], ' ')) {
                if (id.empty()) continue;
                Allowed& a = types[static_cast<size_t>(typeIndex(id.c_str()))];
                a.flights[parts[0]] = {std::atoi(range[0].c_str()), std::atoi(range[1].c_str())};
                a.weight[parts[0]] = std::atof(parts[1].c_str());
            }
        }
        for (const Ini::Entry& e : ini.entries("excluded"))
            for (const std::string& n : splitTrim(e.second, ','))
                excluded.insert(std::atoi(n.c_str()));
    }

    // The name a call sign was made from ("N" = a registration of its own), "" if it isn't allowed.
    std::string kindOf(int type, const std::string& callSign) const {
        const Allowed& a = types[static_cast<size_t>(type)];
        if (registration(callSign)) return a.wholeRegistration ? "N" : "";
        const size_t space = callSign.rfind(' ');
        if (space == std::string::npos) return "";
        const std::string name = callSign.substr(0, space), tail = callSign.substr(space + 1);
        if (name == a.spoken) return tail.size() == 3 && registrationTail(tail) ? name : "";
        const auto it = a.flights.find(name);
        if (it == a.flights.end() || tail.empty() || tail.size() > 4 || tail[0] == '0') return "";
        for (const char c : tail)
            if (!digit(c)) return "";
        const int n = std::atoi(tail.c_str());
        return n >= it->second.first && n <= it->second.second && !excluded.count(n) ? name : "";
    }
};

std::string ending(const char* callSign) {
    const size_t len = std::strlen(callSign);
    return len < 2 ? std::string() : std::string(callSign + len - 2);
}

bool distinctEndings(const Pool& pool) {
    std::set<std::string> seen;
    for (const TrafficAircraft& a : pool)
        if (a.active() && !seen.insert(ending(a.callSign)).second) return false;
    return true;
}

// Fills the whole pool with one type.
Pool fill(const Callsigns& c, int type) {
    Pool pool{};
    TrafficRng rng(5);
    for (int i = 0; i < kMaxTraffic; ++i) {
        TrafficAircraft& a = pool[static_cast<size_t>(i)];
        a.id = static_cast<std::uint32_t>(i) + 1;
        c.make(type, rng.next(), pool, a.callSign);
    }
    return pool;
}

}  // namespace

TEST_CASE("traffic: registrations follow the FAA pattern") {
    TrafficRng rng(3);
    int five = 0, bad = 0;
    std::set<size_t> lengths;
    for (int i = 0; i < 10000; ++i) {
        char text[kRegistrationLen];
        makeRegistration(rng, text);
        const std::string s = text;
        bad += registration(s) ? 0 : 1;
        lengths.insert(s.size() - 1);
        five += s.size() == 6 ? 1 : 0;
    }
    CHECK(bad == 0);
    CHECK(lengths == std::set<size_t>{3, 4, 5});
    CHECK(five > 7000);
}

TEST_CASE("traffic: 10,000 call signs from the shipped file") {
    const Callsigns c = shipped();
    const File file;
    const int types = static_cast<int>(shippedTypes().size());
    for (const int n : {6, 11, 93, 175, 800, 1549, 5569}) CHECK(file.excluded.count(n) == 1);

    Pool pool{};
    TrafficRng rng(2026);
    int invalid = 0, clashed = 0, changed = 0;
    std::string firstInvalid;
    for (int i = 0; i < 10000; ++i) {
        TrafficAircraft& a = pool[static_cast<size_t>(i % kMaxTraffic)];
        a = {};
        const int type = rng.index(types);
        const std::uint64_t seed = rng.next();
        char first[kCallSignLen], again[kCallSignLen];
        c.make(type, seed, pool, first);
        c.make(type, seed, pool, again);
        changed += std::strcmp(first, again) == 0 ? 0 : 1;
        a.id = static_cast<std::uint32_t>(i) + 1;
        a.typeIndex = type;
        c.make(type, seed, pool, a.callSign);  // into the pool's own slot
        changed += std::strcmp(first, a.callSign) == 0 ? 0 : 1;
        // A clash after 32 draws falls back to a registration, which is rare enough not to happen.
        if (file.kindOf(type, a.callSign).empty() && invalid++ == 0) firstInvalid = a.callSign;
        clashed += distinctEndings(pool) ? 0 : 1;
    }
    CHECK_MESSAGE(invalid == 0, firstInvalid);
    CHECK(clashed == 0);
    CHECK(changed == 0);
}

TEST_CASE("traffic: the names appear about as often as the file says") {
    const Callsigns c = shipped();
    const File file;
    const Pool empty{};
    TrafficRng rng(11);
    for (int type = 0; type < static_cast<int>(shippedTypes().size()); ++type) {
        CAPTURE(shippedTypes()[static_cast<size_t>(type)].id);
        const Allowed& a = file.types[static_cast<size_t>(type)];
        REQUIRE(!a.weight.empty());
        constexpr int kDrawn = 4000;
        std::map<std::string, int> seen;
        for (int i = 0; i < kDrawn; ++i) {
            char text[kCallSignLen];
            c.make(type, rng.next(), empty, text);
            ++seen[file.kindOf(type, text)];
        }
        CHECK(seen.count("") == 0);
        double total = 0;
        for (const auto& [name, weight] : a.weight) total += weight;
        for (const auto& [name, weight] : a.weight) {
            CAPTURE(name);
            CHECK(std::fabs(seen[name] / double(kDrawn) - weight / total) < 0.03);
        }
    }
}

TEST_CASE("traffic: a file with one flight number still gives different endings") {
    const int b737 = typeIndex("737");
    Callsigns one;
    one.loadText("[airlines]\nx = Only Air, 1, 10-10, 737\n");
    CHECK(one.badLines() == 0);
    CHECK(one.bind(shippedTypes()) == 0);
    const Pool pool = fill(one, b737);
    CHECK(distinctEndings(pool));
    CHECK(std::string(pool[0].callSign) == "ONLY AIR 10");
    for (int i = 1; i < kMaxTraffic; ++i)
        CHECK(registration(pool[static_cast<size_t>(i)].callSign));

    // Its only number excluded: registrations.
    Callsigns none;
    none.loadText("[airlines]\nx = Only Air, 1, 11-11, 737\n[excluded]\nnumbers = 11\n");
    none.bind(shippedTypes());
    CHECK(registration(fill(none, b737)[0].callSign));
}

// A9: the player's call sign is nobody else's ending.
TEST_CASE("traffic: no call sign ends like the reserved one") {
    const int c172 = typeIndex("c172p");
    Callsigns signs = shipped();
    // An ending the pool would have, taken for the player.
    const Pool free = fill(signs, c172);
    const std::string taken = free[3].callSign;
    const std::string ending = taken.substr(taken.size() - 2);
    signs.reserve("SKYHAWK 9" + ending);
    const Pool pool = fill(signs, c172);
    CHECK(distinctEndings(pool));
    for (const TrafficAircraft& a : pool) {
        const std::string name = a.callSign;
        CHECK(name.substr(name.size() - 2) != ending);
    }
    // Nothing reserved: as before.
    signs.reserve("");
    const Pool again = fill(signs, c172);
    for (int i = 0; i < kMaxTraffic; ++i)
        CHECK(std::string(again[static_cast<size_t>(i)].callSign) ==
              free[static_cast<size_t>(i)].callSign);
}

TEST_CASE("traffic: bad call sign lines are skipped") {
    Callsigns c;
    c.loadText("[types]\n"
               "c172p = Skyhawk, 1\n"
               "pa28 = CHEROKEE\n"
               "c182 = SKYLANE, 0\n"
               "c310 = A NAME OF SEVENTEEN, 1\n"
               "737 = O'HARE, 1\n"
               "nosuchtype = GLIDER, 1\n"
               "[airlines]\n"
               "a = ALASKA, 1, 100-1999\n"
               "b = ALASKA, -1, 100-1999, 737\n"
               "c = ALASKA, 1, 9-99, 737\n"
               "d = ALASKA, 1, 100-10000, 737\n"
               "e = ALASKA, 1, 200-100, 737\n"
               "f = ALASKA, 1, 100, 737\n"
               "g = , 1, 100-1999, 737\n"
               "h = ALASKA, x, 100-1999, 737\n"
               "[excluded]\n"
               "numbers = 12, seven\n"
               "other = 5\n");
    CHECK(c.badLines() == 14);
    CHECK(c.bind(shippedTypes()) == 1);  // nosuchtype
    const Pool empty{};
    char text[kCallSignLen];
    c.make(typeIndex("c172p"), 1, empty, text);
    CHECK(std::string(text).rfind("SKYHAWK ", 0) == 0);
    for (const char* id : {"pa28", "c182", "c310", "737"}) {
        CAPTURE(id);
        c.make(typeIndex(id), 1, empty, text);
        CHECK(registration(text));
    }
}

TEST_CASE("traffic: without a call sign file every aircraft gets a registration") {
    Callsigns c = shipped();
    std::string error;
    CHECK_FALSE(c.loadFile("/no/such/callsigns.ini", error));
    CHECK(error.find("/no/such/callsigns.ini") != std::string::npos);
    c.bind(shippedTypes());
    const Callsigns never;
    for (const Callsigns* signs : {static_cast<const Callsigns*>(&c), &never}) {
        const Pool pool = fill(*signs, 0);
        CHECK(distinctEndings(pool));
        for (const TrafficAircraft& a : pool) CHECK(registration(a.callSign));
    }
}

TEST_CASE("traffic: making a call sign does not allocate") {
    const Callsigns c = shipped();
    Pool pool = fill(c, typeIndex("737"));
    TrafficRng rng(8);
    const std::size_t before = fsim::test::allocationCount();
    for (int i = 0; i < 1000; ++i)
        c.make(i % static_cast<int>(shippedTypes().size()), rng.next(), pool,
               pool[static_cast<size_t>(i % kMaxTraffic)].callSign);
    CHECK(fsim::test::allocationCount() == before);
}

TEST_CASE("traffic: call signs in flight are distinct and change nothing else") {
    const VectorNavDb db = gridNavDb();
    const FlatTerrain terrain;
    const File file;
    const Callsigns signs = shipped();
    auto named = std::make_unique<TrafficSystem>();
    auto plain = std::make_unique<TrafficSystem>();
    named->configure(normalOptions(), db, terrain, shippedTypes(), signs);
    plain->configure(normalOptions(), db, terrain, shippedTypes());

    int clashed = 0, differed = 0, invalid = 0;
    std::set<std::uint32_t> seen;
    for (std::uint32_t seed = 1; seed <= 3; ++seed) {
        Player player = circling();
        named->reset(player.view, seed);
        plain->reset(player.view, seed);
        for (int tick = 1; tick <= 3000; ++tick) {
            player.step();
            named->tick(player.view, tick * kTrafficTickS);
            plain->tick(player.view, tick * kTrafficTickS);
            clashed += distinctEndings(named->aircraft()) ? 0 : 1;
            for (size_t i = 0; i < kMaxTraffic; ++i) {
                const TrafficAircraft &a = named->aircraft()[i], &b = plain->aircraft()[i];
                differed += a.id == b.id && a.typeIndex == b.typeIndex &&
                                    a.cur.latDeg == b.cur.latDeg && a.cur.lonDeg == b.cur.lonDeg &&
                                    a.cur.altMslFt == b.cur.altMslFt &&
                                    a.cur.headingTrueRad == b.cur.headingTrueRad
                                ? 0
                                : 1;
                if (!a.active()) continue;
                invalid += file.kindOf(a.typeIndex, a.callSign).empty() ? 1 : 0;
                seen.insert(a.id);
            }
        }
    }
    CHECK(clashed == 0);
    CHECK(differed == 0);
    CHECK(invalid == 0);
    CHECK(seen.size() > 5);
}

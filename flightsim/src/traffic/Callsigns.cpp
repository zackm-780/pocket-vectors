#include "traffic/Callsigns.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "core/Ini.h"
#include "core/Log.h"
#include "traffic/TrafficSystem.h"

namespace fsim::traffic {
namespace {

constexpr size_t kMaxNameLen = 16;
constexpr int kMinFlight = 10, kMaxFlight = 9999;
constexpr int kDraws = 32;  // in one form, before the next resort

// An upper-cased name of the allowed characters; false for anything else.
bool parseName(std::string_view text, std::string& out) {
    if (text.empty() || text.size() > kMaxNameLen) return false;
    out.clear();
    for (char c : text) {
        if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
        if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == ' ' || c == '-'))
            return false;
        out += c;
    }
    return true;
}

bool parseWeight(const std::string& text, float& out) {
    char* end = nullptr;
    out = std::strtof(text.c_str(), &end);
    return !text.empty() && *end == '\0' && std::isfinite(out) && out > 0;
}

// Digits only, at most four of them.
bool parseFlight(std::string_view text, int& out) {
    if (text.empty() || text.size() > 4) return false;
    out = 0;
    for (const char c : text) {
        if (c < '0' || c > '9') return false;
        out = out * 10 + (c - '0');
    }
    return true;
}

// The words of a list separated by spaces or commas.
std::vector<std::string_view> words(std::string_view text) {
    std::vector<std::string_view> out;
    for (size_t i = 0; i < text.size();) {
        const size_t end = std::min(text.find_first_of(" ,\t", i), text.size());
        if (end > i) out.push_back(text.substr(i, end - i));
        i = end + 1;
    }
    return out;
}

// Whether another aircraft of the pool, or the player (A9), has a call sign ending in the same two
// characters.
bool clashes(const char* callSign, const std::array<TrafficAircraft, kMaxTraffic>& pool,
             const char* own, const std::array<char, 2>& reserved) {
    const size_t len = std::strlen(callSign);
    if (std::memcmp(reserved.data(), callSign + len - 2, 2) == 0) return true;
    for (const TrafficAircraft& a : pool) {
        if (!a.active() || a.callSign == own) continue;
        const size_t otherLen = std::strlen(a.callSign);
        if (otherLen >= 2 && std::memcmp(a.callSign + otherLen - 2, callSign + len - 2, 2) == 0)
            return true;
    }
    return false;
}

}  // namespace

void makeRegistration(TrafficRng& rng, char (&out)[kRegistrationLen]) {
    static constexpr char kLetters[] = "ABCDEFGHJKLMNPQRSTUVWXYZ";  // no I, no O
    const int share = rng.index(20);
    const int length = share < 15 ? 5 : share < 19 ? 4 : 3;  // after the "N"
    const int letters = rng.index(3);
    out[0] = 'N';
    out[1] = static_cast<char>('1' + rng.index(9));
    for (int i = 2; i <= length; ++i)
        out[i] = i > length - letters ? kLetters[rng.index(sizeof kLetters - 1)]
                                      : static_cast<char>('0' + rng.index(10));
    out[length + 1] = '\0';
}

bool Callsigns::loadFile(const std::string& path, std::string& error) {
    Ini ini;
    if (!ini.loadFile(path)) {
        *this = {};
        error = "cannot open " + path;
        return false;
    }
    parse(ini);
    return true;
}

void Callsigns::loadText(std::string_view text) {
    Ini ini;
    ini.loadText(text);
    parse(ini);
}

void Callsigns::parse(const Ini& ini) {
    *this = {};
    auto read = [&](const char* section, auto&& add) {
        for (const Ini::Entry& e : ini.entries(section)) {
            if (add(e.first, e.second)) continue;
            LOG_WARN("callsigns: [%s] %s = %s: bad line", section, e.first.c_str(),
                     e.second.c_str());
            ++badLines_;
        }
    };
    read("types", [&](const std::string& k, const std::string& v) { return addType(k, v); });
    read("airlines", [&](const std::string& k, const std::string& v) { return addAirline(k, v); });
    read("excluded", [&](const std::string& k, const std::string& v) {
        return k == "numbers" && addExcluded(v);
    });
}

void Callsigns::reserve(std::string_view callSign) {
    reserved_ = {};
    if (callSign.size() >= 2) std::copy_n(callSign.end() - 2, 2, reserved_.begin());
}

bool Callsigns::addType(const std::string& key, std::string_view value) {
    const std::vector<std::string> parts = splitTrim(value, ',');
    Line line;
    line.key = key;
    if (parts.size() != 2 || !parseName(parts[0], line.name) || !parseWeight(parts[1], line.weight))
        return false;
    line.form = line.name == "N" ? Form::Registration : Form::Suffix;
    line.typeIds = {key};
    lines_.push_back(std::move(line));
    return true;
}

bool Callsigns::addAirline(const std::string& key, std::string_view value) {
    const std::vector<std::string> parts = splitTrim(value, ',');
    Line line;
    line.key = key;
    line.form = Form::Flight;
    if (parts.size() != 4 || !parseName(parts[0], line.name) || !parseWeight(parts[1], line.weight))
        return false;
    const std::vector<std::string> range = splitTrim(parts[2], '-');
    if (range.size() != 2 || !parseFlight(range[0], line.low) ||
        !parseFlight(range[1], line.high) || line.low < kMinFlight || line.high > kMaxFlight ||
        line.low > line.high)
        return false;
    for (const std::string_view id : words(parts[3])) line.typeIds.push_back(toLower(id));
    if (line.typeIds.empty()) return false;
    lines_.push_back(std::move(line));
    return true;
}

// The good numbers of a line count even when another one is not a number.
bool Callsigns::addExcluded(std::string_view value) {
    bool good = true;
    for (const std::string_view word : words(value)) {
        int number = 0;
        if (parseFlight(word, number))
            excluded_.set(static_cast<size_t>(number));
        else
            good = false;
    }
    return good;
}

int Callsigns::bind(const std::vector<TrafficType>& types) {
    choices_.assign(types.size(), {});
    int unknown = 0;
    for (size_t i = 0; i < lines_.size(); ++i) {
        for (const std::string& id : lines_[i].typeIds) {
            const int type = findTrafficType(types, id);
            if (type >= 0) {
                choices_[static_cast<size_t>(type)].push_back(static_cast<int>(i));
                continue;
            }
            LOG_WARN("callsigns: line '%s': unknown aircraft type '%s'", lines_[i].key.c_str(),
                     id.c_str());
            ++unknown;
        }
    }
    return unknown;
}

void Callsigns::make(int typeIndex, std::uint64_t seed,
                     const std::array<TrafficAircraft, kMaxTraffic>& pool,
                     char (&out)[kCallSignLen]) const {
    TrafficRng rng(seed);
    char text[kCallSignLen] = {0};
    char registration[kRegistrationLen];
    // The line of this type, by weight.
    const Line* line = nullptr;
    if (typeIndex >= 0 && static_cast<size_t>(typeIndex) < choices_.size()) {
        const std::vector<int>& choices = choices_[static_cast<size_t>(typeIndex)];
        double total = 0;
        for (const int i : choices) total += lines_[static_cast<size_t>(i)].weight;
        double at = rng.uniform() * total;
        for (const int i : choices) {
            line = &lines_[static_cast<size_t>(i)];
            at -= line->weight;
            if (at < 0) break;
        }
    }
    auto taken = [&] {
        if (clashes(text, pool, out, reserved_)) return false;
        std::memcpy(out, text, sizeof text);
        return true;
    };

    for (int draw = 0; line && draw < kDraws; ++draw) {
        if (line->form == Form::Flight) {
            const int number = line->low + rng.index(line->high - line->low + 1);
            if (excluded_.test(static_cast<size_t>(number))) continue;
            std::snprintf(text, sizeof text, "%s %d", line->name.c_str(), number);
        } else {
            makeRegistration(rng, registration);
            if (line->form == Form::Suffix)
                std::snprintf(text, sizeof text, "%s %s", line->name.c_str(),
                              registration + std::strlen(registration) - 3);
            else
                std::snprintf(text, sizeof text, "%s", registration);
        }
        if (taken()) return;
    }
    for (int draw = 0; draw < kDraws; ++draw) {
        makeRegistration(rng, registration);
        std::snprintf(text, sizeof text, "%s", registration);
        if (taken()) return;
    }
    // Certain: a hundred endings, and at most eleven other aircraft.
    for (int n = 0; n < 100; ++n) {
        std::snprintf(text, sizeof text, "N1%02d", n);
        if (taken()) return;
    }
}

}  // namespace fsim::traffic

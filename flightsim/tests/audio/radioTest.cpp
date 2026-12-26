// A8: radio voices. The mu-law table and the voice files, what is said for every call, the
// synthesizer's radio channel and the game thread's side of it. Most tests use a made-up bank that
// has every word as a short tone; a few read the shipped files in assets/audio/radio.
#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "audio/AudioSynth.h"
#include "audio/RadioBank.h"
#include "audio/RadioSpeech.h"
#include "audio/VoiceBank.h"
#include "core/Ini.h"
#include "core/Log.h"
#include "core/Units.h"
#include "nav/NavDb.h"
#include "traffic/AirportFlow.h"
#include "traffic/AirportOps.h"
#include "traffic/TowerWords.h"
#include "traffic/allocCounter.h"
#include "traffic/trafficFixture.h"

using namespace fsim;
using namespace fsim::audio;
using traffic::RadioCall;
using traffic::RadioCallKind;
using traffic::RadioExchange;
using traffic::RadioFacts;
using traffic::RadioPlace;
using traffic::RadioPlayer;

namespace {

using Bytes = std::vector<std::uint8_t>;
using Buf = std::vector<float>;

// ---- G.711 mu-law, from the standard's own terms ------------------------------------------------
// A code word is sent inverted: sign, three bits of segment s, four bits of step q. The decoded
// value on the 14-bit scale is (2q + 33) * 2^s - 33, four times that on the 16-bit scale.
std::array<int, 256> g711() {
    std::array<int, 256> t{};
    for (int sign = 0; sign < 2; ++sign)
        for (int s = 0; s < 8; ++s)
            for (int q = 0; q < 16; ++q) {
                const int sent = 0xFF ^ ((sign << 7) | (s << 4) | q);
                const int value = 4 * ((2 * q + 33) * (1 << s) - 33);
                t[static_cast<std::size_t>(sent)] = sign ? -value : value;
            }
    return t;
}
std::uint8_t encode(int sample) {
    static const std::array<int, 256> table = g711();
    int best = 0;
    for (int c = 1; c < 256; ++c)
        if (std::abs(table[static_cast<std::size_t>(c)] - sample) <
            std::abs(table[static_cast<std::size_t>(best)] - sample))
            best = c;
    return static_cast<std::uint8_t>(best);
}
Bytes tone(double hz, int samples, double amplitude) {
    Bytes b(static_cast<std::size_t>(samples));
    for (int i = 0; i < samples; ++i)
        b[static_cast<std::size_t>(i)] = encode(
            static_cast<int>(std::lround(amplitude * std::sin(kTwoPi * hz * i / kRadioRateHz))));
    return b;
}

// ---- voice files --------------------------------------------------------------------------------
struct Entry {
    std::string word;
    Bytes data;
    std::uint16_t flags = 0;
};
void put(Bytes& b, std::uint32_t v, int bytes) {
    for (int i = 0; i < bytes; ++i) b.push_back(static_cast<std::uint8_t>(v >> (8 * i)));
}
Bytes voiceFile(std::vector<Entry> entries, bool sorted = true) {
    if (sorted)
        std::sort(entries.begin(), entries.end(), [](const Entry& a, const Entry& b) {
            return std::strcmp(a.word.c_str(), b.word.c_str()) < 0;
        });
    Bytes b = {'P', 'V', 'R', 'A', 'D', 'I', 'O', '1'};
    put(b, static_cast<std::uint32_t>(entries.size()), 4);
    put(b, 8000, 4);
    std::uint32_t offset = 0;
    for (const Entry& e : entries) {
        char word[24] = {0};
        std::memcpy(word, e.word.data(), std::min<std::size_t>(e.word.size(), 24));
        b.insert(b.end(), word, word + 24);
        put(b, offset, 4);
        put(b, static_cast<std::uint32_t>(e.data.size()), 2);
        put(b, e.flags, 2);
        offset += static_cast<std::uint32_t>(e.data.size());
    }
    for (const Entry& e : entries) b.insert(b.end(), e.data.begin(), e.data.end());
    return b;
}

std::string testsDir() {
    std::string f = __FILE__;  // .../tests/audio/radioTest.cpp
    f = f.substr(0, f.find_last_of('/'));
    return f.substr(0, f.find_last_of('/'));
}
std::vector<std::string> towerStations() {
    std::ifstream in(testsDir() + "/fixtures/radio_stations.txt");
    std::vector<std::string> out;
    for (std::string line; std::getline(in, line);)
        if (!line.empty() && line[0] != ';') out.push_back(line);
    REQUIRE(out.size() == 39);
    return out;
}

struct CallSigns {
    std::vector<std::string> airlines, types;  // the names in callsigns.ini
    std::vector<std::pair<int, int>> numbers;  // of each airline
};
CallSigns callSigns() {
    Ini ini;
    REQUIRE(ini.loadFile("assets/traffic/callsigns.ini"));  // tests run in the build dir
    CallSigns c;
    for (const auto& [id, value] : ini.entries("airlines")) {
        const std::vector<std::string> parts = splitTrim(value, ',');
        REQUIRE(parts.size() >= 3);
        c.airlines.push_back(parts[0]);
        std::pair<int, int> range;
        REQUIRE(std::sscanf(parts[2].c_str(), "%d-%d", &range.first, &range.second) == 2);
        c.numbers.push_back(range);
    }
    for (const auto& [id, value] : ini.entries("types")) {
        const std::string name = splitTrim(value, ',').at(0);
        if (name != "N") c.types.push_back(name);
    }
    REQUIRE(c.airlines.size() > 10);
    REQUIRE(c.types.size() >= 4);
    return c;
}

// The words of a voice as docs name them, between bars: what every voice has, the tower's, the
// pilots' and the player's own.
const char* const kSharedWords =
    "ZERO|ONE|TWO|THREE|FOUR|FIVE|SIX|SEVEN|EIGHT|NINER|NINE|TEN|ELEVEN|TWELVE|THIRTEEN|"
    "FOURTEEN|FIFTEEN|SIXTEEN|SEVENTEEN|EIGHTEEN|NINETEEN|TWENTY|THIRTY|FORTY|FIFTY|SIXTY|"
    "SEVENTY|EIGHTY|NINETY|HUNDRED|THOUSAND|"
    "ALFA|BRAVO|CHARLIE|DELTA|ECHO|FOXTROT|GOLF|HOTEL|INDIA|JULIETT|KILO|LIMA|MIKE|NOVEMBER|"
    "OSCAR|PAPA|QUEBEC|ROMEO|SIERRA|TANGO|UNIFORM|VICTOR|WHISKEY|X-RAY|YANKEE|ZULU|"
    "SKYHAWK|CHEROKEE|SKYLANE|TWIN CESSNA|GLOBAL|BOEING 737|BOEING 787|BOEING 747|AIRBUS|MD-11|"
    "RUNWAY|LEFT|RIGHT|CENTER|ON FINAL|ON THE RUNWAY|CLEARED TO LAND|CLEARED FOR THE OPTION|"
    "CLEARED FOR TAKEOFF|LINE UP AND WAIT|TRAFFIC|MILE FINAL|FINAL|LEFT DOWNWIND|"
    "RIGHT DOWNWIND|LEFT BASE|RIGHT BASE";
const char* const kTowerWords =
    "NUMBER|GO AROUND|EXIT|WHEN ABLE|WIND|WIND CALM|AT|IN USE|CONTINUE|FOLLOW|ON|DEPARTING|"
    "HOLD SHORT|HOLD POSITION|ROGER|MAKE LEFT TRAFFIC|MAKE RIGHT TRAFFIC|UNABLE|TOO SHORT|"
    "NOT PAVED";
const char* const kPilotWords = "TOWER|ILS|GOING AROUND|EXITING|ENTERING|CLEAR OF|TAKING";
// pilot1 only; SOUTHWEST is an airline.
const char* const kPlayerWords =
    "NORTH|NORTHEAST|EAST|SOUTHEAST|SOUTH|WEST|NORTHWEST|MILE|MILES|INBOUND|OVERHEAD|"
    "FOR THE OPTION|READY FOR DEPARTURE|SAY AGAIN|LEAVING THE AREA|CONTINUING|NUMBER|"
    "HOLDING SHORT|HOLDING POSITION|LEFT TRAFFIC|RIGHT TRAFFIC|ROGER";

// A made-up bank with every word, as short tones.
RadioBank toyBank(const std::set<std::string>& without = {},
                  const std::vector<int>& voices = {0, 1, 2, 3}) {
    const Bytes clip = tone(600, 480, 8000);
    const std::vector<std::string> stations = towerStations();
    const CallSigns signs = callSigns();
    RadioBank bank;
    for (const int v : voices) {
        std::map<std::string, std::uint16_t> words;
        for (const char* list : {kSharedWords, v == 0 ? kTowerWords : kPilotWords})
            for (const std::string& w : splitTrim(list, '|')) words[w] = 0;
        if (v == 1)
            for (const std::string& w : splitTrim(kPlayerWords, '|')) words[w] = 0;
        if (v > 0)
            for (const std::string& s : stations) words[s] = 0;
        for (const std::string& a : signs.airlines) words[a] = 1;  // groups
        std::vector<Entry> entries;
        for (const auto& [word, flags] : words) {
            if (without.count(word)) continue;
            const std::size_t n = 160 + 40 * (entries.size() % 8);
            entries.push_back(
                {word, Bytes(clip.begin(), clip.begin() + static_cast<long>(n)), flags});
        }
        std::string error;
        REQUIRE_MESSAGE(bank.parse(v, voiceFile(entries), error), error);
    }
    return bank;
}

const RadioBank& fullToyBank() {
    static const RadioBank bank = toyBank();
    return bank;
}
const RadioBank& shippedBank() {
    static RadioBank bank;
    static const int loaded = bank.loadDir("assets/audio/radio");
    REQUIRE_MESSAGE(loaded == kRadioVoices, "assets/audio/radio/*.bin: the four voice files");
    return bank;
}

// The words of a speech as a line: T: the tower's, P: a pilot's, // where the other side begins,
// ~ where two words hold together.
std::string spoken(const RadioSpeech& s, const RadioBank& bank) {
    std::string out;
    int voice = -1;
    for (int i = 0; i < s.count; ++i) {
        const RadioWord& w = s.words[static_cast<std::size_t>(i)];
        if (i > 0)
            out += w.gap == RadioGap::Tight    ? "~"
                   : w.gap == RadioGap::Word   ? " "
                   : w.gap == RadioGap::Phrase ? ", "
                                               : " // ";
        if (i == 0 || w.gap == RadioGap::Over) {
            voice = w.voice;
            out += voice == 0 ? "T: " : "P: ";
        } else if (w.voice != voice) {
            out += "(another voice) ";
        }
        out += bank.word(w.voice, w.clip);
    }
    return out;
}

RadioFacts facts(RadioCallKind kind, const char* station, const std::string& callSign,
                 const char* runway) {
    RadioFacts f;
    f.kind = kind;
    std::snprintf(f.station, sizeof f.station, "%s", station);
    std::snprintf(f.callSign, sizeof f.callSign, "%s", callSign.c_str());
    std::snprintf(f.runway, sizeof f.runway, "%s", runway);
    f.side = -1;
    return f;
}
RadioFacts seen(RadioFacts f, RadioPlayer player, const char* type = "SKYHAWK") {
    f.player = player;
    std::snprintf(f.playerType, sizeof f.playerType, "%s", type);
    return f;
}
std::string say(const RadioFacts& f, const RadioBank& bank = fullToyBank()) {
    RadioSpeech s;
    RadioMissing missing;
    if (!radioSpeech(f, 1, bank, s, missing))
        return missing.words.empty() ? "(text only)" : "missing " + missing.words.front();
    return spoken(s, bank);
}

// ---- the synthesizer ----------------------------------------------------------------------------
Buf render(AudioSynth& syn, int samples) {
    Buf v(static_cast<std::size_t>(samples));
    syn.render(v.data(), samples);
    return v;
}
int ms(double v) {
    return static_cast<int>(std::lround(v * kSampleRateHz / 1000.0));
}
float rms(const Buf& v, int from, int to) {
    double a = 0;
    for (int i = from; i < to; ++i)
        a += static_cast<double>(v[static_cast<std::size_t>(i)]) * v[static_cast<std::size_t>(i)];
    return static_cast<float>(std::sqrt(a / (to - from)));
}
float peak(const Buf& v, int from, int to) {
    float p = 0;
    for (int i = from; i < to; ++i) p = std::max(p, std::fabs(v[static_cast<std::size_t>(i)]));
    return p;
}
void start(AudioSynth& syn, const AudioParams& p) {
    syn.setParams(p);
    syn.snapToParams();
}
AudioParams piston(float rpm, float thr) {
    AudioParams p;
    p.engineKind = EngineKind::Piston;
    p.engineCount = 1;
    p.engRunning[0] = true;
    p.engRpm[0] = rpm;
    p.engThrottleNorm[0] = thr;
    return p;
}
// One word of the pilot's, n times over.
RadioSpeech repeated(const RadioBank& bank, const char* word, int n) {
    RadioSpeech s;
    const int clip = bank.find(1, word);
    REQUIRE(clip >= 0);
    for (s.count = 0; s.count < n; ++s.count)
        s.words[static_cast<std::size_t>(s.count)] = {static_cast<std::uint16_t>(clip), 1,
                                                      RadioGap::Word};
    s.durS = static_cast<float>(radioSpeechSamples(s, bank)) / kSampleRateHz;
    return s;
}
// A bank with one long word.
RadioBank longWord(double hz = 700, double amplitude = 8000) {
    RadioBank bank;
    std::string error;
    REQUIRE(bank.parse(1, voiceFile({{"LONG", tone(hz, 16000, amplitude), 0}}), error));
    return bank;
}
AudioEvent event(AudioEventType type) {
    AudioEvent e;
    e.type = type;
    return e;
}
AudioEvent gpwsEvent() {
    AudioEvent e = event(AudioEventType::Voice);
    e.clip = static_cast<std::uint8_t>(VoiceClip::PullUp);
    e.priority = 5;
    e.gain01 = 0.8f;
    return e;
}
VoiceBank gpwsBank(int samples, int amplitude) {
    VoiceBank b;
    std::vector<std::int16_t> v(static_cast<std::size_t>(samples));
    for (std::size_t i = 0; i < v.size(); ++i)
        v[i] = static_cast<std::int16_t>(std::lround(
            amplitude * std::sin(kTwoPi * 440.0 * static_cast<double>(i) / kSampleRateHz)));
    b.set(VoiceClip::PullUp, std::move(v));
    return b;
}

// ---- every call of the game ----------------------------------------------------------------------
void sayEverything(const RadioBank& bank) {
    const CallSigns signs = callSigns();
    std::vector<std::string> sign;
    for (std::size_t i = 0; i < signs.airlines.size(); ++i)
        for (const int n : {signs.numbers[i].first, signs.numbers[i].second})
            sign.push_back(signs.airlines[i] + " " + std::to_string(n));
    for (const std::string& t : signs.types) sign.push_back(t + " 52B");
    for (const char* n :
         {"N123AB", "N456CD", "N789EF", "N10GHI", "N1JKLM", "N2NOPQ", "N3RSTU", "N4VWXY", "N5Z"})
        sign.push_back(n);
    std::vector<std::string> types;
    for (const auto& file : std::filesystem::directory_iterator("assets/aircraft")) {
        if (file.path().extension() != ".ini") continue;
        char name[traffic::kRadioTypeLen];
        traffic::radioTypeName(file.path().stem().string(), name);
        types.emplace_back(name);
    }
    REQUIRE(types.size() >= 10);
    std::vector<std::string> runways;
    for (int n = 1; n <= 36; ++n)
        for (const char* side : {"", "L", "R", "C"}) {
            char r[8];
            std::snprintf(r, sizeof r, "%02d%s", n, side);
            runways.emplace_back(r);
        }
    const std::vector<std::string> stations = towerStations();

    RadioMissing missing;
    RadioSpeech s;
    int said = 0, failed = 0;
    const auto call = [&](const RadioFacts& f) {
        for (std::uint32_t id = 0; id < 3; ++id) {  // each pilot
            ++said;
            if (!radioSpeech(f, id, bank, s, missing)) ++failed;
        }
    };
    for (int k = 0; k < traffic::kRadioCallKinds; ++k) {
        const RadioFacts base =
            facts(static_cast<RadioCallKind>(k), "NORTH BEND", "ALASKA 452", "28R");
        RadioFacts f = base;
        for (const std::string& c : sign) {
            std::snprintf(f.callSign, sizeof f.callSign, "%s", c.c_str());
            call(f);
        }
        for (const std::string& type : types) {
            call(seen(base, RadioPlayer::OnFinal, type.c_str()));
            call(seen(base, RadioPlayer::OnRunway, type.c_str()));
        }
        f = base;
        for (const std::string& r : runways) {
            std::snprintf(f.runway, sizeof f.runway, "%s", r.c_str());
            call(f);
        }
        f = base;
        for (const std::string& station : stations) {
            std::snprintf(f.station, sizeof f.station, "%s", station.c_str());
            call(f);
        }
        for (const bool flag : {false, true}) {
            f = base;
            f.ils = f.option = flag;
            f.side = flag ? 1 : -1;
            for (int n = 0; n <= 9; ++n) {
                f.miles = f.number = n;
                call(f);
            }
        }
        f = base;
        for (int deg = 10; deg <= 360; deg += 10)
            for (const int kt : {0, 1, 9, 15, 40, 108}) {
                f.windFromMagDeg = kt ? deg : 0;
                f.windKt = kt;
                call(f);
            }
    }
    // Every flight number, in the tower's voice and in a pilot's.
    RadioFacts f = facts(RadioCallKind::ClearedToLand, "NORTH BEND", "", "28R");
    for (int n = 0; n <= 10500; ++n) {
        std::snprintf(f.callSign, sizeof f.callSign, "%s %d", signs.airlines[0].c_str(), n);
        call(f);
    }
    std::string words;
    for (const std::string& w : missing.words) words += w + "; ";
    INFO("missing: ", words);
    CHECK(missing.words.empty());
    CHECK(failed == 0);
    MESSAGE("radio voice: ", said, " calls said");
}

// ---- a radio at work, for the talk-time hook ----------------------------------------------------
struct Field {
    traffic::test::VectorNavDb db;
    FlatTerrain terrain;
    traffic::TrafficSystem system;
    traffic::AirportFlow flow;
    traffic::Radio radio;
    traffic::PlayerView me;
    traffic::FlowConditions conditions;
    double t = 0;
    std::vector<RadioExchange> said;

    explicit Field(traffic::RadioTalkTime* talk) {
        using namespace traffic::test;
        db.add("KAAA", at(0, 0), AirportType::Medium);
        addRunway(db.airports.back(), 90, 3500.f, true);  // "9" and "27", no tower
        me = flying(at(0, -10), 0, 0, 90).view;
        me.onGround = true;
        me.altAglFt = 0;
        conditions.surface = {100, 8};
        const traffic::FlowRequest request{"KAAA", "9", 3};
        system.configure({traffic::TrafficDensity::Normal, {}, {}}, db, terrain, shippedTypes());
        system.reset(me, 1, t);
        flow.configure(traffic::TrafficDensity::Normal, conditions, &request, db, terrain);
        flow.reset(system, {me, t, 1, nullptr}, 1);
        radio.setTalkTime(talk);
        radio.setChatter(traffic::RadioChatter::Full);
        radio.reset({conditions.surface, conditions.startUtc, &db, "c172p"});
    }
    void run(double seconds) {
        for (long i = std::lround(seconds / traffic::kTrafficTickS); i > 0; --i) {
            t += traffic::kTrafficTickS;
            flow.tick(system, {me, t, 1, nullptr});
            system.tick(me, t);
            const unsigned was = radio.count();
            radio.tick(system, flow, {me, t, 1, false, false});
            if (radio.count() != was) said.push_back(radio.log(0));
        }
    }
};

struct FixedTalk : traffic::RadioTalkTime {
    double answerS = 0;
    int asked = 0;
    double talkS(const RadioCall&, const RadioFacts&) override {
        ++asked;
        return answerS;
    }
};

}  // namespace

TEST_CASE("radio voice: mu-law bytes decode as G.711 says") {
    const std::array<int, 256> table = g711();
    for (int c = 0; c < 256; ++c) {
        CAPTURE(c);
        CHECK(muLawToS16(static_cast<std::uint8_t>(c)) == table[static_cast<std::size_t>(c)]);
    }
    CHECK(muLawToS16(0xFF) == 0);
    CHECK(muLawToS16(0x7F) == 0);
    CHECK(muLawToS16(0x80) == 32124);
    CHECK(muLawToS16(0x00) == -32124);
}

TEST_CASE("radio voice: a voice file is taken whole or refused with a reason") {
    const std::vector<Entry> entries = {{"ALASKA", Bytes(30, 1), 1},
                                        {"CLEARED TO LAND", Bytes(20, 2), 0},
                                        {"MD-11", Bytes(10, 3), 0}};
    const Bytes good = voiceFile(entries);
    RadioBank bank;
    std::string error;
    REQUIRE_MESSAGE(bank.parse(0, good, error), error);
    CHECK(bank.has(0));
    CHECK_FALSE(bank.has(1));
    CHECK(bank.bytes() == good.size());
    CHECK(bank.clipCount(0) == 3);
    CHECK(bank.find(0, "ALASKA") == 0);
    CHECK(bank.find(0, "MD-11") == 2);
    CHECK(bank.find(0, "CLEARED TO") == -1);
    CHECK(bank.find(0, "ZULU") == -1);
    CHECK(bank.find(1, "ALASKA") == -1);
    CHECK(bank.word(0, 1) == "CLEARED TO LAND");
    CHECK(bank.clip(0, 0).groups);
    CHECK_FALSE(bank.clip(0, 1).groups);
    CHECK(bank.clip(0, 1).samples == 20);
    CHECK(bank.clip(0, 1).data[0] == 2);
    CHECK(bank.clip(0, 2).data[9] == 3);
    CHECK(bank.clip(0, 3).data == nullptr);
    CHECK(bank.clip(0, -1).data == nullptr);
    CHECK(bank.clip(9, 0).data == nullptr);

    // Byte 16 starts the first entry, 16 + 32 the second.
    const auto set = [&](std::size_t at, std::uint32_t v, int n) {
        Bytes b = good;
        for (int i = 0; i < n; ++i)
            b[at + static_cast<std::size_t>(i)] = static_cast<std::uint8_t>(v >> (8 * i));
        return b;
    };
    const auto words = [&](const char* a, const char* b) {
        return voiceFile({{a, Bytes(4, 1), 0}, {b, Bytes(4, 1), 0}}, false);
    };
    Bytes longer = good, cut = good, filler = good;
    longer.push_back(0);
    cut.pop_back();
    filler[16 + 10] = 'X';  // after the NUL that ends "ALASKA"
    const std::vector<std::pair<const char*, Bytes>> damaged = {
        {"empty file", {}},
        {"half a header", Bytes(good.begin(), good.begin() + 10)},
        {"magic", set(0, 'X', 1)},
        {"rate", set(12, 22050, 4)},
        {"no clips", set(8, 0, 4)},
        {"one clip too many", set(8, 4, 4)},
        {"a count that wraps round", set(8, 0x08000000u, 4)},
        {"the largest count", set(8, 0xFFFFFFFFu, 4)},
        {"not in order", words("BRAVO", "ALFA")},
        {"the same word twice", words("ALFA", "ALFA")},
        {"lower case", words("ALFA", "Bravo")},
        {"not ASCII", words("ALFA", "\xC3\x89")},
        {"empty word", words("", "ALFA")},
        {"24 characters", words("ALFA", "ABCDEFGHIJKLMNOPQRSTUVWX")},
        {"bytes after the NUL", filler},
        {"an empty clip", set(16 + 28, 0, 2)},
        {"unknown flag", set(16 + 30, 2, 2)},
        {"offset past the end", set(16 + 24, 31, 4)},
        {"offset that wraps round", set(16 + 24, 0xFFFFFFF0u, 4)},
        {"length past the end", set(16 + 64 + 28, 11, 2)},
        {"a byte after the last clip", longer},
        {"a byte short", cut},
    };
    for (const auto& [name, bytes] : damaged) {
        CAPTURE(name);
        std::string why;
        CHECK_FALSE(bank.parse(0, bytes, why));
        CHECK_FALSE(why.empty());
        CHECK(bank.bytes() == good.size());  // as it was
    }
    CHECK_FALSE(bank.parse(4, good, error));
    CHECK_FALSE(bank.parse(-1, good, error));

    const std::string dir =
        (std::filesystem::temp_directory_path() / "fsim_a8_tests" / "bank").string();
    std::filesystem::remove_all(dir);
    std::filesystem::create_directories(dir);
    const auto write = [&](const char* name, const Bytes& b) {
        std::ofstream out(dir + "/" + name, std::ios::binary);
        out.write(reinterpret_cast<const char*>(b.data()), static_cast<long>(b.size()));
    };
    write("tower.bin", good);
    write("pilot1.bin", longer);  // damaged: skipped, as are an empty one and one too large
    write("pilot2.bin", {});
    write("pilot3.bin", Bytes(kRadioMaxFileBytes + 1, 0));  // too large to be read
    RadioBank loaded;
    CHECK(loaded.loadDir(dir) == 1);
    CHECK(loaded.has(0));
    CHECK_FALSE(loaded.has(1));
    CHECK(RadioBank().loadDir("no/such/directory") == 0);
    std::filesystem::remove(dir + "/pilot3.bin");  // 3 MB, not left lying about
}

TEST_CASE("radio voice: a flight number is said in groups after an airline's name") {
    struct Case {
        const char* callSign;
        const char* words;
    };
    for (const Case c : {
             Case{"UNITED 7", "UNITED SEVEN"},
             {"UNITED 9", "UNITED NINE"},
             {"UNITED 10", "UNITED TEN"},
             {"UNITED 15", "UNITED FIFTEEN"},
             {"UNITED 19", "UNITED NINETEEN"},
             {"UNITED 40", "UNITED FORTY"},
             {"UNITED 55", "UNITED FIFTY~FIVE"},
             {"UNITED 99", "UNITED NINETY~NINE"},
             {"UNITED 100", "UNITED ONE HUNDRED"},
             {"UNITED 400", "UNITED FOUR HUNDRED"},
             {"UNITED 405", "UNITED FOUR ZERO FIVE"},
             {"UNITED 410", "UNITED FOUR TEN"},
             {"UNITED 452", "UNITED FOUR FIFTY~TWO"},
             {"UNITED 909", "UNITED NINE ZERO NINE"},
             {"UNITED 1000", "UNITED ONE THOUSAND"},
             {"UNITED 1200", "UNITED TWELVE HUNDRED"},
             {"UNITED 1205", "UNITED TWELVE ZERO FIVE"},
             {"UNITED 1234", "UNITED TWELVE THIRTY~FOUR"},
             {"UNITED 1999", "UNITED NINETEEN NINETY~NINE"},
             {"UNITED 2000", "UNITED TWO THOUSAND"},
             {"UNITED 2005", "UNITED TWENTY ZERO FIVE"},
             {"UNITED 0045", "UNITED FORTY~FIVE"},
             {"UNITED 0", "UNITED ZERO"},
             {"UNITED 19009", "UNITED ONE NINER ZERO ZERO NINER"},
             {"SUN COUNTRY 309", "SUN COUNTRY THREE ZERO NINE"},
             {"DELTA 12", "DELTA TWELVE"},
             // Not all digits, or not an airline: one at a time.
             {"UNITED 9A", "UNITED NINER ALFA"},
             {"SKYHAWK 452", "SKYHAWK FOUR FIVE TWO"},
             {"TWIN CESSNA 9XZ", "TWIN CESSNA NINER X-RAY ZULU"},
             {"N415BX", "NOVEMBER FOUR ONE FIVE BRAVO X-RAY"},
             {"N90210", "NOVEMBER NINER ZERO TWO ONE ZERO"},
         }) {
        CAPTURE(c.callSign);
        const std::string line = say(facts(RadioCallKind::GoingAround, "EXEC", c.callSign, "9"));
        CHECK(line ==
              "P: EXEC TRAFFIC, " + std::string(c.words) + ", GOING AROUND, RUNWAY NINER, EXEC");
    }
}

TEST_CASE("radio voice: runways, winds and numbers one digit at a time") {
    struct Runway {
        const char* ident;
        const char* words;
    };
    for (const Runway r : {Runway{"9", "NINER"},
                           {"09", "NINER"},
                           {"08L", "EIGHT LEFT"},
                           {"28R", "TWO EIGHT RIGHT"},
                           {"16C", "ONE SIX CENTER"},
                           {"36", "THREE SIX"},
                           {"10", "ONE ZERO"}}) {
        CAPTURE(r.ident);
        CHECK(say(facts(RadioCallKind::TakingRunway, "EXEC", "N1", r.ident)) ==
              "P: EXEC TRAFFIC, NOVEMBER ONE, TAKING RUNWAY " + std::string(r.words) + ", EXEC");
    }
    // A runway that isn't one is a missing word: the call stays text.
    CHECK(say(facts(RadioCallKind::TakingRunway, "EXEC", "N1", "H1")) == "missing H");
    CHECK(say(facts(RadioCallKind::TakingRunway, "EXEC", "N1", "")) == "(text only)");
    struct Wind {
        int fromMagDeg, kt;
        const char* words;
    };
    for (const Wind w : {Wind{290, 15, "WIND TWO NINER ZERO AT ONE FIVE"},
                         {40, 7, "WIND ZERO FOUR ZERO AT SEVEN"},
                         {360, 9, "WIND THREE SIX ZERO AT NINER"},
                         {10, 108, "WIND ZERO ONE ZERO AT ONE ZERO EIGHT"},
                         {0, 0, "WIND CALM"}}) {
        CAPTURE(w.words);
        RadioFacts f = facts(RadioCallKind::ClearedToLand, "EXEC", "N1", "9");
        f.windFromMagDeg = w.fromMagDeg;
        f.windKt = w.kt;
        CHECK(say(f) == "T: NOVEMBER ONE, RUNWAY NINER, CLEARED TO LAND, " + std::string(w.words) +
                            " // P: CLEARED TO LAND, NINER, NOVEMBER ONE");
    }
}

TEST_CASE("radio voice: the words of every call") {
    const char* st = "NORTH BEND";
    const std::string alaska = "ALASKA FOUR FIFTY~TWO";
    RadioFacts f = facts(RadioCallKind::OnFinal, st, "ALASKA 452", "28R");
    CHECK(say(f) == "P: NORTH BEND TOWER, " + alaska + ", FINAL, RUNWAY TWO EIGHT RIGHT");
    f.miles = 4;
    CHECK(say(f) == "P: NORTH BEND TOWER, " + alaska + ", FOUR MILE FINAL, RUNWAY TWO EIGHT RIGHT");
    f.ils = true;
    CHECK(say(f) == "P: NORTH BEND TOWER, " + alaska + ", ILS TWO EIGHT RIGHT");

    f = facts(RadioCallKind::ClearedToLand, st, "ALASKA 452", "28R");
    f.number = 2;
    f.windFromMagDeg = 290;
    f.windKt = 15;
    CHECK(say(f) == "T: " + alaska +
                        ", NUMBER TWO, RUNWAY TWO EIGHT RIGHT, CLEARED TO LAND, WIND TWO NINER "
                        "ZERO AT ONE FIVE // P: CLEARED TO LAND, TWO EIGHT RIGHT, " +
                        alaska);
    f.number = 1;
    f.option = true;
    f.windKt = 0;
    CHECK(say(f) == "T: " + alaska +
                        ", RUNWAY TWO EIGHT RIGHT, CLEARED FOR THE OPTION, WIND CALM // P: "
                        "CLEARED FOR THE OPTION, TWO EIGHT RIGHT, " +
                        alaska);

    f = facts(RadioCallKind::LineUpAndWait, st, "N415BX", "10L");
    const std::string n = "NOVEMBER FOUR ONE FIVE BRAVO X-RAY";
    const std::string lineUp = "T: " + n + ", RUNWAY ONE ZERO LEFT, LINE UP AND WAIT";
    const std::string lineUpBack = " // P: LINE UP AND WAIT, ONE ZERO LEFT, " + n;
    CHECK(say(f) == lineUp + lineUpBack);
    CHECK(say(seen(f, RadioPlayer::OnFinal)) == lineUp + ", SKYHAWK ON FINAL" + lineUpBack);

    f.kind = RadioCallKind::ClearedForTakeoff;
    CHECK(say(f) == "T: " + n +
                        ", RUNWAY ONE ZERO LEFT, CLEARED FOR TAKEOFF // P: CLEARED FOR TAKEOFF, "
                        "ONE ZERO LEFT, " +
                        n);
    f.kind = RadioCallKind::GoAround;
    const std::string around = " // P: GOING AROUND, " + n;
    CHECK(say(f) == "T: " + n + ", GO AROUND" + around);
    CHECK(say(seen(f, RadioPlayer::OnRunway, "BOEING 737")) ==
          "T: " + n + ", GO AROUND, BOEING 737 ON THE RUNWAY" + around);
    f.kind = RadioCallKind::ExitRunway;
    CHECK(say(f) ==
          "T: " + n + ", EXIT RUNWAY ONE ZERO LEFT, WHEN ABLE // P: EXITING ONE ZERO LEFT, " + n);

    // No tower: one pilot.
    f = facts(RadioCallKind::EnteringPattern, st, "SKYHAWK 52B", "04");
    const std::string who = "P: NORTH BEND TRAFFIC, SKYHAWK FIVE TWO BRAVO, ";
    const std::string end = ", NORTH BEND";
    CHECK(say(f) == who + "ENTERING LEFT DOWNWIND, RUNWAY FOUR" + end);
    f.side = 1;
    CHECK(say(f) == who + "ENTERING RIGHT DOWNWIND, RUNWAY FOUR" + end);
    f.kind = RadioCallKind::Downwind;
    CHECK(say(f) == who + "RIGHT DOWNWIND, RUNWAY FOUR" + end);
    CHECK(say(seen(f, RadioPlayer::OnFinal)) ==
          who + "RIGHT DOWNWIND, RUNWAY FOUR, SKYHAWK ON FINAL" + end);
    f.side = -1;
    CHECK(say(f) == who + "LEFT DOWNWIND, RUNWAY FOUR" + end);
    f.kind = RadioCallKind::Base;
    CHECK(say(f) == who + "LEFT BASE, RUNWAY FOUR" + end);
    f.side = 1;
    CHECK(say(f) == who + "RIGHT BASE, RUNWAY FOUR" + end);
    f.kind = RadioCallKind::Final;
    CHECK(say(f) == who + "FINAL, RUNWAY FOUR" + end);
    f.miles = 3;
    CHECK(say(seen(f, RadioPlayer::OnRunway)) ==
          who + "THREE MILE FINAL, RUNWAY FOUR, SKYHAWK ON THE RUNWAY" + end);
    f.ils = true;
    CHECK(say(f) == who + "ILS FOUR" + end);
    f.kind = RadioCallKind::ClearOfRunway;
    CHECK(say(f) == who + "CLEAR OF RUNWAY FOUR" + end);
    f.kind = RadioCallKind::TakingRunway;
    CHECK(say(f) == who + "TAKING RUNWAY FOUR" + end);
    f.kind = RadioCallKind::GoingAround;
    CHECK(say(seen(f, RadioPlayer::OnRunway)) ==
          who + "GOING AROUND, RUNWAY FOUR, SKYHAWK ON THE RUNWAY" + end);
}

// ---- A9: the player and the tower ---------------------------------------------------------------

namespace {

RadioFacts placed(RadioFacts f, RadioPlace place, int miles = 0, int compass8 = 0) {
    f.place = place;
    f.placeMiles = miles;
    f.placeCompass8 = compass8;
    return f;
}
RadioFacts following(RadioFacts f, int number, const char* type, RadioPlace place, int miles = 0) {
    f.number = number;
    std::snprintf(f.followType, sizeof f.followType, "%s", type);
    return placed(f, place, miles);
}
std::string sayAlone(const RadioFacts& f, const RadioBank& bank = fullToyBank()) {
    RadioSpeech s;
    RadioMissing missing;
    if (!radioSpeech(f, 1, bank, s, missing, false))
        return missing.words.empty() ? "(text only)" : "missing " + missing.words.front();
    return spoken(s, bank);
}

// Every call of the player and of the tower, with everything that changes its words. timed: print
// the longest and the average length of those said with the player's own voice.
void sayTheTower(const RadioBank& bank, bool timed) {
    const CallSigns signs = callSigns();
    std::vector<std::string> types = signs.types;
    for (const auto& file : std::filesystem::directory_iterator("assets/aircraft")) {
        if (file.path().extension() != ".ini") continue;
        char name[traffic::kRadioTypeLen];
        traffic::radioTypeName(file.path().stem().string(), name);
        types.emplace_back(name);
    }
    std::vector<std::string> runways;
    for (int n = 1; n <= 36; ++n)
        for (const char* side : {"", "L", "R", "C"}) {
            char r[8];
            std::snprintf(r, sizeof r, "%02d%s", n, side);
            runways.emplace_back(r);
        }
    const std::vector<std::string> stations = towerStations();
    const RadioPlace places[] = {RadioPlace::NotSaid,      RadioPlace::MilesOut,
                                 RadioPlace::Overhead,     RadioPlace::Final,
                                 RadioPlace::LeftBase,     RadioPlace::RightBase,
                                 RadioPlace::LeftDownwind, RadioPlace::RightDownwind,
                                 RadioPlace::OnRunway,     RadioPlace::Departing};

    RadioMissing missing;
    RadioSpeech s;
    int said = 0, ownSaid = 0, failed = 0, wrongVoice = 0, mostWords = 0;
    float longestS = 0;
    double sumS = 0;
    const auto call = [&](const RadioFacts& f) {
        for (const bool own : {true, false}) {
            const bool mine = traffic::playerSays(f.kind);
            const bool built = radioSpeech(f, 2, bank, s, missing, own);
            if (mine && !own) {
                failed += built || s.count != 0;  // text only
                continue;
            }
            ++said;
            if (!built) {
                ++failed;
                continue;
            }
            // The player is voice 1; the tower is 0, and then the player's read back.
            int overs = 0;
            for (int i = 0; i < s.count; ++i) {
                const RadioWord& w = s.words[static_cast<std::size_t>(i)];
                overs += i > 0 && w.gap == RadioGap::Over;
                wrongVoice += w.voice != (mine || overs > 0 ? 1 : 0);
            }
            const bool back = !mine && own && f.kind != RadioCallKind::TowerRoger &&
                              (f.kind != RadioCallKind::TowerPattern || f.side != 0);
            wrongVoice += overs != (back ? 1 : 0);
            mostWords = std::max(mostWords, s.count);
            if (own) {
                ++ownSaid;
                longestS = std::max(longestS, s.durS);
                sumS += s.durS;
            }
        }
    };
    int owned = 0;
    for (int k = static_cast<int>(RadioCallKind::PlayerInbound); k < traffic::kRadioCallKinds;
         ++k) {
        const auto kind = static_cast<RadioCallKind>(k);
        const RadioFacts base = facts(kind, "NORTH BEND", "SKYHAWK 52B", "28R");
        const int before = said;
        for (const RadioPlace place : places) {
            for (int miles = 0; miles <= 10; ++miles) {
                for (int compass = 0; compass < 8; ++compass) {
                    RadioFacts f = following(base, 2, "SKYHAWK", place, miles);
                    f.placeCompass8 = compass;
                    for (const bool flag : {false, true}) {
                        f.option = f.onRunway = f.notPaved = flag;
                        std::snprintf(f.placeRunway, sizeof f.placeRunway, "%s", flag ? "28L" : "");
                        call(f);
                    }
                }
            }
        }
        for (int number = 0; number <= 9; ++number) {
            for (const int side : {-1, 0, 1}) {
                RadioFacts f = following(base, number, "", RadioPlace::NotSaid);
                f.side = side;
                call(f);
                for (const std::string& type : types) {
                    std::snprintf(f.followType, sizeof f.followType, "%s", type.c_str());
                    call(f);
                }
            }
        }
        for (const std::string& type : types) {
            RadioFacts f = base;
            std::snprintf(f.callSign, sizeof f.callSign, "%s 52B", type.c_str());
            call(f);
        }
        for (const std::string& r : runways) {
            RadioFacts f = placed(base, RadioPlace::Final, 3);
            std::snprintf(f.runway, sizeof f.runway, "%s", r.c_str());
            std::snprintf(f.placeRunway, sizeof f.placeRunway, "%s", r.c_str());
            call(f);
        }
        for (const std::string& station : stations) {
            RadioFacts f = base;
            std::snprintf(f.station, sizeof f.station, "%s", station.c_str());
            call(f);
        }
        for (int deg = 10; deg <= 360; deg += 10)
            for (const int kt : {0, 1, 9, 15, 45}) {
                RadioFacts f = base;
                f.windFromMagDeg = kt ? deg : 0;
                f.windKt = kt;
                call(f);
            }
        // The most there is to say.
        RadioFacts f = following(
            facts(kind, "SAN FRANCISCO", "TWIN CESSNA 9XZ", "28R"), 9, "TWIN CESSNA",
            kind == RadioCallKind::PlayerInbound ? RadioPlace::MilesOut : RadioPlace::Final, 10);
        f.placeCompass8 = 3;
        f.option = true;
        f.windFromMagDeg = 270;
        f.windKt = 45;
        std::snprintf(f.placeRunway, sizeof f.placeRunway, "28L");
        call(f);
        owned += said - before;
    }
    std::string words;
    for (const std::string& w : missing.words) words += w + "; ";
    INFO("missing: ", words);
    CHECK(missing.words.empty());
    CHECK(failed == 0);
    CHECK(wrongVoice == 0);
    CHECK(mostWords < kMaxRadioWords);
    REQUIRE(owned > 0);
    MESSAGE("player and tower: ", said, " calls said, most words ", mostWords);
    if (timed)
        MESSAGE("player and tower: longest ", longestS, " s, average ", sumS / ownSaid, " s");
}

}  // namespace

TEST_CASE("radio voice: the words of what the player and the tower say") {
    const std::string me = "SKYHAWK FIVE TWO BRAVO", rwy = "RUNWAY TWO EIGHT RIGHT",
                      digits = "TWO EIGHT RIGHT";
    const std::string to = "P: NORTH BEND TOWER, ";
    const auto base = [](RadioCallKind kind) {
        RadioFacts f = facts(kind, "NORTH BEND", "SKYHAWK 52B", "28R");
        f.windFromMagDeg = 280;
        f.windKt = 8;
        return f;
    };
    const std::string wind = "WIND TWO EIGHT ZERO AT EIGHT";

    RadioFacts f = placed(base(RadioCallKind::PlayerInbound), RadioPlace::MilesOut, 8, 3);
    CHECK(say(f) == to + me + ", EIGHT MILES SOUTHEAST, INBOUND");
    f.placeMiles = 1;
    f.placeCompass8 = 5;
    f.option = true;
    CHECK(say(f) == to + me + ", ONE MILE SOUTHWEST, INBOUND, FOR THE OPTION");
    f.placeMiles = 10;
    f.placeCompass8 = 0;
    f.option = false;
    CHECK(say(f) == to + me + ", ONE ZERO MILES NORTH, INBOUND");
    CHECK(say(placed(f, RadioPlace::Overhead)) == to + me + ", OVERHEAD, INBOUND");
    CHECK(say(placed(f, RadioPlace::Final, 4)) == to + me + ", FOUR MILE FINAL, " + rwy);
    CHECK(say(placed(f, RadioPlace::Final, 1)) == to + me + ", FINAL, " + rwy);
    CHECK(say(placed(f, RadioPlace::LeftBase)) == to + me + ", LEFT BASE, " + rwy);
    CHECK(say(placed(f, RadioPlace::RightDownwind)) == to + me + ", RIGHT DOWNWIND, " + rwy);
    CHECK(say(base(RadioCallKind::PlayerReady)) == to + me + ", READY FOR DEPARTURE " + rwy);
    CHECK(say(base(RadioCallKind::PlayerGoingAround)) == to + me + ", GOING AROUND");
    CHECK(say(base(RadioCallKind::PlayerSayAgain)) == to + "SAY AGAIN, " + me);
    CHECK(say(base(RadioCallKind::PlayerLeaving)) == to + me + ", LEAVING THE AREA");
    CHECK(sayAlone(base(RadioCallKind::PlayerLeaving)) == "(text only)");

    // The tower, the read back, and the tower alone when the player has no voice.
    const auto both = [&](const RadioFacts& c, const std::string& tower, const std::string& back) {
        const std::string said = "T: " + me + ", " + tower;
        CHECK(sayAlone(c) == said);
        CHECK(say(c) == (back.empty() ? said : said + " // P: " + back + ", " + me));
    };
    both(base(RadioCallKind::TowerInUse), rwy + ", IN USE, " + wind, digits);
    f = base(RadioCallKind::TowerContinue);
    both(f, rwy + ", CONTINUE", "CONTINUING " + digits);
    both(placed(f, RadioPlace::OnRunway), rwy + ", CONTINUE, TRAFFIC ON THE RUNWAY",
         "CONTINUING " + digits);
    both(placed(f, RadioPlace::Departing), rwy + ", CONTINUE, TRAFFIC DEPARTING",
         "CONTINUING " + digits);
    both(placed(f, RadioPlace::Final, 2), rwy + ", CONTINUE, TRAFFIC ON TWO MILE FINAL",
         "CONTINUING " + digits);
    both(following(base(RadioCallKind::TowerNumber), 2, "SKYHAWK", RadioPlace::Final),
         rwy + ", NUMBER TWO, FOLLOW SKYHAWK ON FINAL", digits + ", NUMBER TWO");
    both(following(base(RadioCallKind::TowerNumber), 3, "", RadioPlace::NotSaid),
         rwy + ", NUMBER THREE", digits + ", NUMBER THREE");
    f = following(base(RadioCallKind::TowerLand), 1, "SKYHAWK", RadioPlace::Final);
    both(f, rwy + ", CLEARED TO LAND, " + wind, "CLEARED TO LAND, " + digits);
    f = following(f, 2, "BOEING 737", RadioPlace::LeftDownwind);
    f.option = true;
    both(f,
         "NUMBER TWO, FOLLOW BOEING 737 ON LEFT DOWNWIND, " + rwy + ", CLEARED FOR THE OPTION, " +
             wind,
         "CLEARED FOR THE OPTION, " + digits);
    both(base(RadioCallKind::TowerTakeoff), rwy + ", CLEARED FOR TAKEOFF, " + wind,
         "CLEARED FOR TAKEOFF, " + digits);
    f = base(RadioCallKind::TowerHold);
    both(placed(f, RadioPlace::Departing), "HOLD SHORT " + rwy + ", TRAFFIC DEPARTING",
         "HOLDING SHORT " + digits);
    std::snprintf(f.placeRunway, sizeof f.placeRunway, "28L");
    both(placed(f, RadioPlace::LeftBase),
         "HOLD SHORT " + rwy + ", TRAFFIC ON LEFT BASE RUNWAY TWO EIGHT LEFT",
         "HOLDING SHORT " + digits);
    f.onRunway = true;
    both(placed(f, RadioPlace::OnRunway), "HOLD POSITION, TRAFFIC ON THE RUNWAY TWO EIGHT LEFT",
         "HOLDING POSITION");
    both(placed(base(RadioCallKind::TowerGoAround), RadioPlace::OnRunway),
         "GO AROUND, TRAFFIC ON THE RUNWAY", "GOING AROUND");
    f = base(RadioCallKind::TowerPattern);
    both(f, "ROGER, MAKE LEFT TRAFFIC " + rwy, "LEFT TRAFFIC " + digits);
    f.side = 1;
    both(f, "ROGER, MAKE RIGHT TRAFFIC " + rwy, "RIGHT TRAFFIC " + digits);
    f.side = 0;
    both(f, "ROGER", "");
    both(base(RadioCallKind::TowerRoger), "ROGER", "");
    f = base(RadioCallKind::TowerUnable);
    both(f, "UNABLE " + rwy + ", TOO SHORT", "ROGER");
    f.notPaved = true;
    both(f, "UNABLE " + rwy + ", NOT PAVED", "ROGER");
}

TEST_CASE("radio voice: the player and the tower need their own two voices and no more") {
    const RadioFacts ready = facts(RadioCallKind::PlayerReady, "EXEC", "N1", "9");
    const RadioFacts takeoff = facts(RadioCallKind::TowerTakeoff, "EXEC", "N1", "9");
    const RadioBank two = toyBank({}, {0, 1});
    CHECK(say(ready, two).front() == 'P');
    CHECK(say(takeoff, two).front() == 'T');
    // Without pilot1 the player's voice can't be another's.
    const RadioBank others = toyBank({}, {0, 2, 3});
    CHECK(say(ready, others) == "(text only)");
    CHECK(say(takeoff, others) == "(text only)");
    CHECK(sayAlone(takeoff, others) ==
          "T: NOVEMBER ONE, RUNWAY NINER, CLEARED FOR TAKEOFF, WIND CALM");
    CHECK(say(takeoff, toyBank({}, {1})) == "(text only)");
}

TEST_CASE("radio voice: MY VOICE off leaves the player's calls text and drops the read back") {
    const RadioBank& bank = fullToyBank();
    RadioTalker talker;
    talker.setBank(&bank);
    RadioCall call;
    call.serial = 1;
    call.aircraftId = traffic::kPlayerId;
    const RadioFacts ready = facts(RadioCallKind::PlayerReady, "EXEC", "N1", "9");
    const RadioFacts takeoff = facts(RadioCallKind::TowerTakeoff, "EXEC", "N1", "9");
    const double readyS = talker.talkS(call, ready), takeoffS = talker.talkS(call, takeoff);
    CHECK(readyS > 0);
    talker.setOwnVoice(false);
    CHECK(talker.talkS(call, ready) == 0);
    const double aloneS = talker.talkS(call, takeoff);
    CHECK(aloneS > 0);
    CHECK(aloneS < takeoffS);
    talker.setOwnVoice(true);
    CHECK(talker.talkS(call, ready) == doctest::Approx(readyS));
}

TEST_CASE("radio voice: every call of the player and the tower is said, toy bank") {
    sayTheTower(fullToyBank(), false);
}

TEST_CASE("radio voice: every call of the player and the tower is said, shipped voices") {
    sayTheTower(shippedBank(), true);
}

TEST_CASE("radio voice: the player's words are in pilot1 and in no other pilot's file") {
    const RadioBank& bank = shippedBank();
    for (const std::string& w : splitTrim(kPlayerWords, '|')) {
        CAPTURE(w);
        CHECK(bank.find(1, w) >= 0);
        CHECK(bank.find(2, w) == -1);
        CHECK(bank.find(3, w) == -1);
    }
    for (const std::string& w : splitTrim(kTowerWords, '|')) {
        CAPTURE(w);
        CHECK(bank.find(0, w) >= 0);
    }
}

TEST_CASE("radio voice: every call of the game resolves with a bank of every word") {
    sayEverything(fullToyBank());
}

TEST_CASE("radio voice: every call of the game resolves against the shipped voices") {
    sayEverything(shippedBank());
}

TEST_CASE("radio voice: the shipped voices are under 3 MB, on the card and in memory") {
    const RadioBank& bank = shippedBank();
    std::uintmax_t onCard = 0;
    for (int v = 0; v < kRadioVoices; ++v)
        onCard +=
            std::filesystem::file_size(std::string("assets/audio/radio/") + radioVoiceFile(v));
    MESSAGE("radio voices: ", onCard, " bytes");
    CHECK(onCard <= 3000000u);
    CHECK(bank.bytes() == onCard);
    CHECK(bank.bytes() < 3u * 1024u * 1024u);
}

TEST_CASE("radio voice: every towered field of the real data has its station name") {
    const char* env = std::getenv("FSIM_REAL_DATA_DIR");
    if (!env || !*env) return;
    CsvNavDatabase nav;
    std::string error;
    REQUIRE_MESSAGE(nav.load(std::string(env) + "/nav", error), error);
    const RadioBank& bank = shippedBank();
    std::ifstream ops(std::string(env) + "/nav/airport_ops.csv");
    std::string line;
    std::getline(ops, line);
    int towered = 0;
    while (std::getline(ops, line)) {
        const std::vector<std::string> cell = splitTrim(line, ',');
        if (cell.size() < 2 || cell[1].empty()) continue;
        const Airport* airport = nav.findAirport(cell[0]);
        REQUIRE_MESSAGE(airport, cell[0]);
        REQUIRE(traffic::hasTower(*airport));
        char station[traffic::kRadioNameLen];
        traffic::radioStationName(traffic::radioName(*airport), station);
        for (int v = 1; v < kRadioVoices; ++v) {
            CAPTURE(v);
            CHECK_MESSAGE(bank.find(v, station) >= 0, cell[0], ": ", station);
        }
        ++towered;
    }
    MESSAGE("towered fields: ", towered);
    CHECK(towered >= 39);
}

TEST_CASE("radio voice: one missing word leaves the call text, and is logged once") {
    const RadioBank bank = toyBank({"NUMBER", "NORTH BEND"});
    const auto dir = std::filesystem::temp_directory_path() / "fsim_a8_tests";
    std::filesystem::create_directories(dir);
    const std::string log = (dir / "missing.log").string();
    REQUIRE(log::openFile(log));
    RadioMissing missing;
    RadioSpeech s;
    RadioFacts landing = facts(RadioCallKind::ClearedToLand, "EXEC", "ALASKA 452", "28R");
    landing.number = 2;
    const RadioFacts base = facts(RadioCallKind::Base, "NORTH BEND", "N1", "9");
    for (std::uint32_t id = 0; id < 20; ++id) {
        CHECK_FALSE(radioSpeech(landing, id, bank, s, missing));
        CHECK(s.count == 0);
        CHECK_FALSE(radioSpeech(base, id, bank, s, missing));
    }
    log::closeFile();
    CHECK(missing.words == std::vector<std::string>{"NUMBER", "NORTH BEND"});
    std::ifstream in(log);
    int number = 0, station = 0;
    for (std::string line; std::getline(in, line);) {
        number += line.find("\"NUMBER\"") != std::string::npos;
        station += line.find("\"NORTH BEND\"") != std::string::npos;
    }
    CHECK(number == 1);
    CHECK(station == 1);
    // What does not need the words is still said.
    landing.number = 1;
    CHECK(radioSpeech(landing, 0, bank, s, missing));
}

TEST_CASE("radio voice: the same aircraft has the same voice, and the tower's is no pilot's") {
    const RadioBank& bank = fullToyBank();
    std::set<int> used;
    for (std::uint32_t id = 1; id <= 60; ++id) {
        const int v = bank.pilotVoice(id);
        CHECK(v >= 1);
        CHECK(v <= 3);
        CHECK(v == bank.pilotVoice(id));
        used.insert(v);
        RadioSpeech s;
        RadioMissing missing;
        REQUIRE(
            radioSpeech(facts(RadioCallKind::GoAround, "EXEC", "N1", "9"), id, bank, s, missing));
        bool over = false;
        for (int i = 0; i < s.count; ++i) {
            const RadioWord& w = s.words[static_cast<std::size_t>(i)];
            over = over || w.gap == RadioGap::Over;
            CHECK(w.voice == (over ? v : 0));
        }
        CHECK(over);
    }
    CHECK(used == std::set<int>{1, 2, 3});
    // Only the pilots that loaded; without any, or without the tower for its calls, text only.
    const RadioBank two = toyBank({}, {0, 2});
    for (std::uint32_t id = 0; id < 8; ++id) CHECK(two.pilotVoice(id) == 2);
    const RadioBank tower = toyBank({}, {0});
    CHECK(tower.pilotVoice(1) == -1);
    CHECK(say(facts(RadioCallKind::GoAround, "EXEC", "N1", "9"), tower) == "(text only)");
    const RadioBank pilots = toyBank({}, {1, 2, 3});
    CHECK(say(facts(RadioCallKind::GoAround, "EXEC", "N1", "9"), pilots) == "(text only)");
    CHECK(say(facts(RadioCallKind::OnFinal, "EXEC", "N1", "9"), pilots) ==
          "P: EXEC TOWER, NOVEMBER ONE, FINAL, RUNWAY NINER");
}

TEST_CASE("radio voice: a speech plays for its length, the words in order, then silence") {
    RadioBank bank;
    std::string error;
    REQUIRE(bank.parse(0,
                       voiceFile({{"A", tone(500, 2000, 8000), 0},
                                  {"B", tone(1100, 1600, 8000), 0},
                                  {"C", tone(1900, 1200, 8000), 0}}),
                       error));
    REQUIRE(bank.parse(1, voiceFile({{"D", tone(800, 2400, 8000), 0}}), error));
    RadioSpeech s;
    s.words[0] = {0, 0, RadioGap::Word};
    s.words[1] = {1, 0, RadioGap::Word};
    s.words[2] = {2, 0, RadioGap::Phrase};
    s.words[3] = {0, 1, RadioGap::Over};
    s.words[4] = {0, 1, RadioGap::Tight};
    s.count = 5;

    // Click 8, hiss 60, the words and gaps, hiss 60, click 8; 300 ms; the same again.
    const auto clip = [](int samples) { return samples * 1000.0 / 8000.0; };  // ms
    struct Word {
        double fromMs, lenMs, hz;
    };
    std::vector<Word> words;
    double at = 68;
    const auto word = [&](int samples, double hz, double gapMs) {
        at += gapMs;
        words.push_back({at, clip(samples), hz});
        at += clip(samples);
    };
    word(2000, 500, 0);
    word(1600, 1100, 20);
    word(1200, 1900, 60);
    at += 68;
    const double pauseFromMs = at;
    at += 300 + 68;
    word(2400, 800, 0);
    word(2400, 800, 0);
    const double totalMs = at + 68;

    CHECK(std::fabs(radioSpeechSamples(s, bank) * 1000.0 / kSampleRateHz - totalMs) <= 1.0);
    AudioSynth syn;
    syn.setRadioBank(&bank);
    start(syn, AudioParams());
    REQUIRE(syn.say(s));
    Buf v = render(syn, ms(totalMs - 1));
    CHECK(syn.radioPlaying());
    const Buf rest = render(syn, ms(2));
    CHECK_FALSE(syn.radioPlaying());
    v.insert(v.end(), rest.begin(), rest.end());
    const Buf after = render(syn, ms(500));
    CHECK(peak(after, 0, static_cast<int>(after.size())) == 0.0f);
    CHECK(peak(v, ms(totalMs - 8), ms(totalMs - 4)) > 0.001f);  // the squelch is there

    for (const Word& w : words) {
        const int from = ms(w.fromMs + 5), to = ms(w.fromMs + w.lenMs - 5);
        CAPTURE(w.fromMs);
        CHECK(rms(v, from, to) > 0.08f);
        double best = 0, bestHz = 0;
        for (const double hz : {500.0, 800.0, 1100.0, 1900.0}) {
            std::complex<double> sum = 0;
            for (int i = from; i < to; ++i)
                sum += static_cast<double>(v[static_cast<std::size_t>(i)]) *
                       std::polar(1.0, -kTwoPi * hz * i / kSampleRateHz);
            if (std::abs(sum) > best) best = std::abs(sum), bestHz = hz;
        }
        CHECK(bestHz == w.hz);
    }
    // Hiss, quietly, where there is no word, and none between the transmissions.
    CHECK(rms(v, ms(20), ms(65)) > 0.001f);
    CHECK(rms(v, ms(20), ms(65)) < 0.03f);
    CHECK(peak(v, ms(pauseFromMs + 20), ms(pauseFromMs + 299)) < 1e-6f);
    CHECK(rms(v, ms(pauseFromMs + 310), ms(pauseFromMs + 360)) > 0.001f);
}

TEST_CASE("radio voice: a speech the bank cannot play is left out, and a full queue says so") {
    const RadioBank& bank = fullToyBank();
    AudioSynth syn;
    start(syn, AudioParams());
    const RadioSpeech good = repeated(bank, "ONE", 3);
    REQUIRE(syn.say(good));
    render(syn, 256);
    CHECK_FALSE(syn.radioPlaying());  // no bank
    syn.setRadioBank(&bank);
    std::vector<RadioSpeech> bad(6, good);
    bad[0].words[1].clip = 60000;
    bad[1].words[2].voice = 4;
    bad[2].words[0].voice = 200;
    bad[3].count = 0;
    bad[4].count = kMaxRadioWords + 1;
    bad[5].words[0].clip = static_cast<std::uint16_t>(bank.clipCount(1));
    for (const RadioSpeech& s : bad) {
        CHECK(radioSpeechSamples(s, bank) == 0);
        REQUIRE(syn.say(s));
        const Buf v = render(syn, 256);
        CHECK_FALSE(syn.radioPlaying());
        CHECK(peak(v, 0, 256) == 0.0f);
    }
    for (int i = 0; i < 4; ++i) CHECK(syn.say(good));
    CHECK_FALSE(syn.say(good));
    render(syn, 64);
    CHECK(syn.radioPlaying());
    CHECK(syn.say(good));
    // The event ring full: nothing of the speech is queued.
    AudioSynth full;
    while (full.post(event(AudioEventType::UiClick))) {
    }
    for (int i = 0; i < 8; ++i) CHECK_FALSE(full.say(good));
    render(full, 64);
    CHECK(full.say(good));
}

TEST_CASE("radio voice: a GPWS clip or an alert tone cuts the call, which does not come back") {
    const RadioBank bank = longWord();
    const VoiceBank gpws = gpwsBank(ms(600), 12000);
    const RadioSpeech speech = repeated(bank, "LONG", 2);
    for (const AudioEvent& alert : {gpwsEvent(), makeTone(800, 0.25f, 3, 0.05f, 0.7f, 1200)}) {
        CAPTURE(static_cast<int>(alert.type));
        AudioSynth with, without;
        for (AudioSynth* syn : {&with, &without}) {
            syn->setVoiceBank(&gpws);
            start(*syn, piston(900, 0.1f));
        }
        with.setRadioBank(&bank);
        REQUIRE(with.say(speech));
        const Buf a = render(with, ms(1000)), b = render(without, ms(1000));
        CHECK(rms(a, ms(500), ms(1000)) > 1.5f * rms(b, ms(500), ms(1000)));
        with.post(alert);
        without.post(alert);
        const Buf cut = render(with, ms(20));
        render(without, ms(20));
        CHECK_FALSE(with.radioPlaying());
        CHECK(peak(cut, 0, ms(20)) > 0.0f);
        const int after = ms(2000);  // past the alert, and on
        const Buf c = render(with, after), d = render(without, after);
        int differ = 0;
        for (std::size_t i = 0; i < c.size(); ++i) differ += c[i] != d[i];
        CHECK(differ == 0);
        CHECK_FALSE(with.radioPlaying());

        // One that arrives while the alert sounds is not started.
        with.post(alert);
        render(with, ms(100));
        REQUIRE(with.say(speech));
        render(with, ms(100));
        CHECK_FALSE(with.radioPlaying());
        render(with, ms(2000));
        CHECK_FALSE(with.radioPlaying());
        // And one posted with the alert, before it, is cut by it.
        REQUIRE(with.say(speech));
        with.post(alert);
        render(with, ms(10));
        CHECK_FALSE(with.radioPlaying());
    }
}

TEST_CASE("radio voice: the fade of a cut is at most 5 ms") {
    const RadioBank bank = longWord();
    AudioSynth syn;
    syn.setRadioBank(&bank);
    start(syn, AudioParams());
    REQUIRE(syn.say(repeated(bank, "LONG", 1)));
    const Buf playing = render(syn, ms(500));
    CHECK(peak(playing, ms(400), ms(500)) > 0.1f);
    syn.post(event(AudioEventType::RadioStop));
    const Buf v = render(syn, ms(100));
    CHECK(peak(v, 0, ms(1)) > 0.05f);  // not at once: faded
    CHECK(peak(v, ms(5), ms(100)) == 0.0f);
    CHECK_FALSE(syn.radioPlaying());
}

TEST_CASE("radio voice: a pause holds the place, and RadioStop ends the call") {
    const RadioBank bank = longWord();
    const RadioSpeech speech = repeated(bank, "LONG", 2);  // about 4.2 s
    const int total = ms(speech.durS * 1000.0);
    AudioSynth syn;
    syn.setRadioBank(&bank);
    AudioParams p;
    start(syn, p);
    REQUIRE(syn.say(speech));
    render(syn, ms(1000));
    p.paused = true;
    syn.setParams(p);
    render(syn, ms(500));
    const Buf held = render(syn, ms(5000));
    CHECK(peak(held, 0, ms(5000)) == 0.0f);
    CHECK(syn.radioPlaying());
    p.paused = false;
    syn.setParams(p);
    // What was left, less the short fade.
    const Buf rest = render(syn, total - ms(1000) - ms(150));
    CHECK(syn.radioPlaying());
    CHECK(rms(rest, ms(100), ms(600)) > 0.08f);
    render(syn, ms(170));
    CHECK_FALSE(syn.radioPlaying());

    for (const bool paused : {false, true}) {
        p.paused = false;
        syn.setParams(p);
        render(syn, ms(200));
        REQUIRE(syn.say(speech));
        render(syn, ms(1000));
        p.paused = paused;
        syn.setParams(p);
        render(syn, ms(500));
        syn.post(event(AudioEventType::RadioStop));
        render(syn, ms(10));
        CHECK_FALSE(syn.radioPlaying());
    }
}

TEST_CASE("radio voice: nothing clips with the engines, a GPWS alert and the radio at HIGH") {
    // Everything as loud as it gets, with full-scale clips of both voices.
    RadioBank bank;
    std::string error;
    REQUIRE(bank.parse(1, voiceFile({{"LONG", tone(450, 24000, 32000), 0}}), error));
    const VoiceBank gpws = gpwsBank(ms(700), 32767);
    float loudest = 0;
    for (const EngineKind kind : {EngineKind::Piston, EngineKind::Turboprop, EngineKind::Jet}) {
        for (const bool reverse : {false, true}) {
            AudioParams p;
            p.engineKind = kind;
            p.engineCount = kMaxEngineVoices;
            for (int e = 0; e < kMaxEngineVoices; ++e) {
                p.engRunning[e] = true;
                p.engRpm[e] = kind == EngineKind::Piston ? 2700 : 2000;
                p.engN1Pct[e] = 100;
                p.engThrottleNorm[e] = 1;
                p.engReverse[e] = reverse;
            }
            p.iasKt = 350;
            p.rain01 = 1;
            p.rollGsKt = 150;
            p.rollSoft = true;
            p.dragNoise01 = 1.25f;
            p.gearMoving = p.flapsMoving = p.stallHorn = true;
            p.masterGain01 = 1;
            p.radioGain01 = radioVolumeGain(RadioVolume::High);
            AudioSynth syn;
            syn.setVoiceBank(&gpws);
            syn.setRadioBank(&bank);
            start(syn, p);
            REQUIRE(syn.say(repeated(bank, "LONG", 2)));
            for (int block = 0; block < 400; ++block) {
                if (block == 200) {
                    REQUIRE(syn.radioPlaying());
                    syn.post(gpwsEvent());
                }
                const Buf v = render(syn, 256);
                const bool covered = syn.radioPlaying() || syn.voiceClipPlaying() >= 0;
                for (const float x : v) {
                    REQUIRE(std::isfinite(x));
                    if (covered) loudest = std::max(loudest, std::fabs(x));
                }
            }
        }
    }
    MESSAGE("radio voice: the loudest sample was ", loudest);
    CHECK(loudest > 0.99f);  // the test reaches the limiter
    CHECK(loudest < 1.0f);
}

TEST_CASE("radio voice: engines, wind and weather go down 3 dB under a call, the horn does not") {
    const RadioBank bank = longWord();
    AudioParams engine = piston(2400, 0.7f), wind, rain, horn;
    wind.iasKt = 140;
    rain.rain01 = 1;
    horn.stallHorn = true;
    for (AudioParams* p : {&engine, &wind, &rain, &horn}) {
        p->masterGain01 = 0.3f;  // where the limiter is all but straight
        p->radioGain01 = 0;      // the radio plays unheard: what is left is what it does to others
        AudioSynth with, without;
        with.setRadioBank(&bank);
        start(with, *p);
        start(without, *p);
        const RadioSpeech speech = repeated(bank, "LONG", 1);
        REQUIRE(with.say(speech));
        const int total = ms(speech.durS * 1000.0);
        const Buf a = render(with, total), b = render(without, total);
        const double db =
            20 * std::log10(rms(a, ms(50), total - ms(50)) / rms(b, ms(50), total - ms(50)));
        CAPTURE(db);
        if (p == &horn) {
            for (std::size_t i = 0; i < a.size(); ++i) REQUIRE(a[i] == b[i]);
        } else {
            CHECK(db == doctest::Approx(-3.0).epsilon(0).scale(0).epsilon(0.1));
        }
        render(with, ms(30));
        render(without, ms(30));
        const Buf c = render(with, ms(500)), d = render(without, ms(500));
        for (std::size_t i = 0; i < c.size(); ++i) REQUIRE(c[i] == d[i]);  // back to the bit
    }
}

TEST_CASE("radio voice: with no call playing the output is bit for bit as without a bank") {
    const RadioBank& bank = fullToyBank();
    const VoiceBank gpws = gpwsBank(ms(300), 20000);
    AudioParams p = piston(2500, 1.0f);
    p.iasKt = 120;
    p.rollGsKt = 60;
    p.rain01 = 0.5f;
    p.gearMoving = p.stallHorn = true;
    AudioSynth with, without;
    with.setRadioBank(&bank);
    for (AudioSynth* syn : {&with, &without}) {
        syn->setVoiceBank(&gpws);
        start(*syn, p);
    }
    const auto same = [&](int samples) {
        const Buf a = render(with, samples), b = render(without, samples);
        int differ = 0;
        for (std::size_t i = 0; i < a.size(); ++i) differ += a[i] != b[i];
        CHECK(differ == 0);
    };
    same(ms(300));
    for (const AudioEvent& e :
         {event(AudioEventType::Touchdown), event(AudioEventType::UiClick), makeTone(800, 0.1f),
          gpwsEvent(), event(AudioEventType::RadioStop), event(AudioEventType::Radio)}) {
        with.post(e);
        without.post(e);
        same(ms(400));
    }
    // After a call as well.
    const RadioSpeech speech = repeated(bank, "ONE", 4);
    REQUIRE(with.say(speech));
    render(with, ms(speech.durS * 1000.0 + 30));
    render(without, ms(speech.durS * 1000.0 + 30));
    same(ms(500));
}

TEST_CASE("radio voice: nothing is allocated while a call is said, cut or held") {
    const RadioBank& bank = fullToyBank();
    const VoiceBank gpws = gpwsBank(ms(100), 10000);
    const RadioFacts f = facts(RadioCallKind::ClearedToLand, "EXEC", "ALASKA 452", "28R");
    RadioSpeech speech;
    RadioMissing missing;
    AudioSynth syn;
    syn.setRadioBank(&bank);
    syn.setVoiceBank(&gpws);
    AudioParams p = piston(2400, 0.5f);
    start(syn, p);
    std::vector<float> buf(kSampleRateHz);
    const std::size_t before = fsim::test::allocationCount();
    const bool built = radioSpeech(f, 1, bank, speech, missing);
    const bool queued = syn.say(speech);
    syn.render(buf.data(), kSampleRateHz / 2);
    p.paused = true;
    syn.setParams(p);
    syn.render(buf.data(), kSampleRateHz);
    p.paused = false;
    syn.setParams(p);
    syn.render(buf.data(), kSampleRateHz / 2);
    syn.post(gpwsEvent());
    syn.render(buf.data(), kSampleRateHz / 2);
    const bool again = syn.say(speech);
    syn.render(buf.data(), kSampleRateHz);
    syn.post(event(AudioEventType::RadioStop));
    syn.render(buf.data(), kSampleRateHz / 2);
    const std::size_t after = fsim::test::allocationCount();
    CHECK(built);
    CHECK(queued);
    CHECK(again);
    CHECK(after == before);
}

TEST_CASE("radio voice: a call is said once, at its start, and stops with its text") {
    using Action = RadioTalker::Action;
    const RadioBank& bank = fullToyBank();
    RadioTalker talker;
    RadioExchange shown;
    shown.facts = facts(RadioCallKind::Downwind, "EXEC", "N1", "9");
    shown.call.aircraftId = 7;
    std::uint32_t serial = 0;
    const auto begin = [&] {  // as Radio::tick does
        shown.call.serial = ++serial;
        return talker.talkS(shown.call, shown.facts);
    };

    CHECK(begin() == 0);  // voices off: not spoken
    CHECK(talker.update(&shown, 1) == Action::None);
    talker.setBank(&bank);
    CHECK(talker.update(&shown, 1) == Action::None);  // on in the middle: not this one

    RadioSpeech expected;
    RadioMissing missing;
    REQUIRE(radioSpeech(shown.facts, 7, bank, expected, missing));
    CHECK(begin() == doctest::Approx(expected.durS));
    CHECK(talker.update(&shown, 1) == Action::Say);
    CHECK(spoken(talker.speech(), bank) == spoken(expected, bank));
    CHECK(talker.update(&shown, 1) == Action::None);
    CHECK(talker.update(nullptr, 1) == Action::Stop);  // crash, new flight, chatter off
    CHECK(talker.update(nullptr, 1) == Action::None);
    CHECK(talker.update(&shown, 1) == Action::None);  // not again

    begin();  // fast forward
    CHECK(talker.update(&shown, 1) == Action::Say);
    CHECK(talker.update(&shown, 2) == Action::Stop);
    CHECK(talker.update(&shown, 2) == Action::None);
    CHECK(talker.update(&shown, 1) == Action::None);

    begin();  // switched off, and on again
    CHECK(talker.update(&shown, 1) == Action::Say);
    talker.setBank(nullptr);
    CHECK(talker.update(&shown, 1) == Action::Stop);
    talker.setBank(&bank);
    CHECK(talker.update(&shown, 1) == Action::None);

    begin();  // never late: gone, fast or off at its first frame
    CHECK(talker.update(nullptr, 1) == Action::None);
    CHECK(talker.update(&shown, 1) == Action::None);
    begin();
    CHECK(talker.update(&shown, 4) == Action::None);
    CHECK(talker.update(&shown, 1) == Action::None);
    begin();
    talker.setBank(nullptr);
    CHECK(talker.update(&shown, 1) == Action::None);
    talker.setBank(&bank);
    CHECK(talker.update(&shown, 1) == Action::None);

    begin();  // the next call takes the place of one still being said
    CHECK(talker.update(&shown, 1) == Action::Say);
    begin();
    CHECK(talker.update(&shown, 1) == Action::Say);
    ++shown.call.serial;  // ... and one that is not spoken ends it
    CHECK(talker.update(&shown, 1) == Action::Stop);
}

TEST_CASE("radio voice: the radio's times follow how long a call takes to say") {
    FixedTalk talk;
    talk.answerS = 9;
    Field spoken9(&talk), text(nullptr);
    spoken9.run(400);
    text.run(400);
    REQUIRE(spoken9.said.size() > 3);
    CHECK(talk.asked == static_cast<int>(spoken9.said.size()));
    for (std::size_t i = 0; i < spoken9.said.size(); ++i) {
        const RadioExchange& e = spoken9.said[i];
        CHECK(e.talkS == 9);
        CHECK(e.endS() == doctest::Approx(e.startS + 12));
        if (i > 0) CHECK(e.startS >= spoken9.said[i - 1].startS + 9 + 4 - 1e-6);
    }
    // 0: not spoken, the length of the text counts, as without a hook.
    FixedTalk none;
    Field asText(&none);
    asText.run(400);
    REQUIRE(asText.said.size() == text.said.size());
    for (std::size_t i = 0; i < text.said.size(); ++i) {
        CHECK(asText.said[i].talkS == traffic::radioTalkS(asText.said[i].text));
        CHECK(asText.said[i].startS == text.said[i].startS);
        CHECK(asText.said[i].talkS == text.said[i].talkS);
    }
    // With the voices, the speech's own length.
    const RadioBank& bank = fullToyBank();
    RadioTalker talker;
    talker.setBank(&bank);
    Field voiced(&talker);
    voiced.run(400);
    REQUIRE(!voiced.said.empty());
    for (const RadioExchange& e : voiced.said) {
        RadioSpeech s;
        RadioMissing missing;
        CAPTURE(e.facts.callSign);
        CAPTURE(e.facts.station);
        if (radioSpeech(e.facts, e.call.aircraftId, bank, s, missing))
            CHECK(e.talkS == doctest::Approx(s.durS));
        else
            CHECK(e.talkS == traffic::radioTalkS(e.text));
    }
}

TEST_CASE("radio voice: WAVs of three calls (only when FSIM_RADIO_WAV is set)") {
    const char* prefix = std::getenv("FSIM_RADIO_WAV");
    if (!prefix) return;
    const RadioBank& bank = shippedBank();
    RadioFacts landing = facts(RadioCallKind::ClearedToLand, "NORTH BEND", "ALASKA 452", "28R");
    landing.number = 2;
    landing.windFromMagDeg = 290;
    landing.windKt = 15;
    RadioFacts downwind = seen(facts(RadioCallKind::Downwind, "NORTH BEND", "SKYHAWK 52B", "04"),
                               RadioPlayer::OnFinal);
    downwind.side = 1;
    const RadioFacts takeoff =
        facts(RadioCallKind::ClearedForTakeoff, "NORTH BEND", "N415BX", "10L");
    const std::pair<const char*, RadioFacts> calls[] = {
        {"_cleared_to_land.wav", landing}, {"_downwind.wav", downwind}, {"_takeoff.wav", takeoff}};
    for (const auto& [name, f] : calls) {
        RadioSpeech s;
        RadioMissing missing;
        REQUIRE(radioSpeech(f, 1, bank, s, missing));
        AudioSynth syn;
        syn.setRadioBank(&bank);
        start(syn, piston(900, 0.1f));  // a quiet C172
        std::vector<std::int16_t> pcm(static_cast<std::size_t>(ms(500)));
        syn.renderS16(pcm.data(), static_cast<int>(pcm.size()));
        REQUIRE(syn.say(s));
        std::vector<std::int16_t> call(static_cast<std::size_t>(ms(s.durS * 1000.0 + 700)));
        syn.renderS16(call.data(), static_cast<int>(call.size()));
        pcm.insert(pcm.end(), call.begin(), call.end());
        const std::string path = std::string(prefix) + name;
        CHECK(
            writeWavMono16(path.c_str(), pcm.data(), static_cast<int>(pcm.size()), kSampleRateHz));
        MESSAGE(path, ": ", s.durS, " s, ", spoken(s, bank));
    }
}

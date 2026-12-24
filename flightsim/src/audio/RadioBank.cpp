#include "audio/RadioBank.h"

#include <cstring>
#include <fstream>
#include <utility>

#include "core/Log.h"

namespace fsim::audio {
namespace {

constexpr std::size_t kHeaderBytes = 16, kEntryBytes = 32, kWordBytes = 24;
constexpr std::uint16_t kGroupsFlag = 1;

std::uint16_t le16(const std::uint8_t* p) {
    return static_cast<std::uint16_t>(p[0] | (p[1] << 8));
}
std::uint32_t le32(const std::uint8_t* p) {
    return static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8) |
           (static_cast<std::uint32_t>(p[2]) << 16) | (static_cast<std::uint32_t>(p[3]) << 24);
}

// The word of an index entry that parse() has accepted.
std::string_view entryWord(const std::uint8_t* entry) {
    const std::string_view text(reinterpret_cast<const char*>(entry), kWordBytes);
    return text.substr(0, text.find('\0'));
}

// 1 to 23 upper case ASCII characters, then NULs to the end.
bool wordOk(const std::uint8_t* word) {
    std::size_t len = 0;
    while (len < kWordBytes && word[len] != 0) ++len;
    if (len == 0 || len == kWordBytes) return false;
    for (std::size_t i = 0; i < len; ++i)
        if (word[i] < ' ' || word[i] > '~' || (word[i] >= 'a' && word[i] <= 'z')) return false;
    for (std::size_t i = len; i < kWordBytes; ++i)
        if (word[i] != 0) return false;
    return true;
}

constexpr std::array<std::int16_t, 256> muLawTable() {
    std::array<std::int16_t, 256> table{};
    for (int i = 0; i < 256; ++i) {
        const int u = ~i & 0xFF;
        const int magnitude = ((((u & 0x0F) << 3) + 0x84) << ((u >> 4) & 7)) - 0x84;
        table[static_cast<std::size_t>(i)] =
            static_cast<std::int16_t>((u & 0x80) != 0 ? -magnitude : magnitude);
    }
    return table;
}
constexpr std::array<std::int16_t, 256> kMuLaw = muLawTable();

// The whole file, in a buffer of exactly its size: the voices are the RAM the card allows them.
bool readVoiceFile(std::ifstream& in, std::vector<std::uint8_t>& out, std::string& error) {
    in.seekg(0, std::ios::end);
    const std::streamoff size = in.tellg();
    in.seekg(0, std::ios::beg);
    if (size < 0 || !in) {
        error = "cannot tell its size";
        return false;
    }
    if (static_cast<std::uint64_t>(size) > kRadioMaxFileBytes) {
        error = "larger than a voice file may be";
        return false;
    }
    out = std::vector<std::uint8_t>(static_cast<std::size_t>(size));
    in.read(reinterpret_cast<char*>(out.data()), static_cast<std::streamsize>(size));
    if (in.gcount() != size) {
        error = "could not be read whole";
        return false;
    }
    return true;
}

}  // namespace

std::int16_t muLawToS16(std::uint8_t byte) {
    return kMuLaw[byte];
}

const char* radioVoiceFile(int voice) {
    static constexpr const char* kNames[kRadioVoices] = {"tower.bin", "pilot1.bin", "pilot2.bin",
                                                         "pilot3.bin"};
    return voice >= 0 && voice < kRadioVoices ? kNames[voice] : "";
}

bool RadioBank::parse(int voice, std::vector<std::uint8_t> bytes, std::string& error) {
    const auto fail = [&](const char* why) {
        error = why;
        return false;
    };
    if (voice < 0 || voice >= kRadioVoices) return fail("no such voice");
    if (bytes.size() < kHeaderBytes) return fail("shorter than the header");
    const std::uint8_t* b = bytes.data();
    if (std::memcmp(b, "PVRADIO1", 8) != 0) return fail("not a PVRADIO1 file");
    const std::uint32_t count = le32(b + 8);
    if (le32(b + 12) != static_cast<std::uint32_t>(kRadioRateHz)) return fail("not at 8000 Hz");
    if (count == 0) return fail("no clips");
    // Divided, not multiplied: a large count must not wrap round.
    if (count > (bytes.size() - kHeaderBytes) / kEntryBytes)
        return fail("the index runs past the end of the file");
    const std::size_t dataBytes = bytes.size() - kHeaderBytes - count * kEntryBytes;
    std::uint64_t used = 0;
    std::string_view previous;
    for (std::uint32_t i = 0; i < count; ++i) {
        const std::uint8_t* e = b + kHeaderBytes + i * kEntryBytes;
        if (!wordOk(e)) return fail("a word is not upper case ASCII, NUL padded");
        const std::string_view word = entryWord(e);
        if (i > 0 && previous.compare(word) >= 0) return fail("the words are not in order");
        previous = word;
        const std::uint32_t offset = le32(e + 24);
        const std::uint16_t samples = le16(e + 28);
        if (samples == 0) return fail("an empty clip");
        if ((le16(e + 30) & ~kGroupsFlag) != 0) return fail("unknown flags");
        const std::uint64_t end = static_cast<std::uint64_t>(offset) + samples;
        if (end > dataBytes) return fail("a clip runs past the end of the file");
        if (end > used) used = end;
    }
    if (used != dataBytes) return fail("bytes after the last clip");
    files_[static_cast<std::size_t>(voice)] = std::move(bytes);
    return true;
}

int RadioBank::loadDir(const std::string& dir) {
    int loaded = 0;
    for (int v = 0; v < kRadioVoices; ++v) {
        const std::string path = dir + "/" + radioVoiceFile(v);
        std::ifstream in(path, std::ios::binary);
        if (!in) continue;
        std::vector<std::uint8_t> bytes;
        std::string error;
        if (!readVoiceFile(in, bytes, error) || !parse(v, std::move(bytes), error)) {
            LOG_WARN("radio: %s: %s", path.c_str(), error.c_str());
            continue;
        }
        ++loaded;
    }
    return loaded;
}

int RadioBank::clipCount(int voice) const {
    if (voice < 0 || voice >= kRadioVoices) return 0;
    const std::vector<std::uint8_t>& f = files_[static_cast<std::size_t>(voice)];
    return f.empty() ? 0 : static_cast<int>(le32(f.data() + 8));
}

std::string_view RadioBank::word(int voice, int index) const {
    if (index < 0 || index >= clipCount(voice)) return {};
    return entryWord(files_[static_cast<std::size_t>(voice)].data() + kHeaderBytes +
                     static_cast<std::size_t>(index) * kEntryBytes);
}

int RadioBank::find(int voice, std::string_view text) const {
    int low = 0, high = clipCount(voice);
    while (low < high) {
        const int mid = low + (high - low) / 2;
        const int order = word(voice, mid).compare(text);
        if (order == 0) return mid;
        if (order < 0)
            low = mid + 1;
        else
            high = mid;
    }
    return -1;
}

RadioClip RadioBank::clip(int voice, int index) const {
    RadioClip c;
    const int count = clipCount(voice);
    if (index < 0 || index >= count) return c;
    const std::uint8_t* f = files_[static_cast<std::size_t>(voice)].data();
    const std::uint8_t* e = f + kHeaderBytes + static_cast<std::size_t>(index) * kEntryBytes;
    c.data = f + kHeaderBytes + static_cast<std::size_t>(count) * kEntryBytes + le32(e + 24);
    c.samples = le16(e + 28);
    c.groups = (le16(e + 30) & kGroupsFlag) != 0;
    return c;
}

int RadioBank::pilotVoice(std::uint32_t aircraftId) const {
    int pilots[kRadioVoices - 1];
    std::uint32_t n = 0;
    for (int v = 1; v < kRadioVoices; ++v)
        if (has(v)) pilots[n++] = v;
    return n == 0 ? -1 : pilots[aircraftId % n];
}

std::size_t RadioBank::bytes() const {
    std::size_t n = 0;
    for (const auto& f : files_) n += f.size();
    return n;
}

int radioSpeechSamples(const RadioSpeech& speech, const RadioBank& bank) {
    if (speech.count <= 0 || speech.count > kMaxRadioWords) return 0;
    constexpr int kOpen = kRadioClickSamples + kRadioHissSamples;
    int total = kOpen;
    for (int i = 0; i < speech.count; ++i) {
        const RadioWord& w = speech.words[static_cast<std::size_t>(i)];
        const RadioClip c = bank.clip(w.voice, w.clip);
        if (!c.data) return 0;
        if (i > 0)  // the other side: this one closes, a pause, and that one opens
            total += w.gap == RadioGap::Over ? kOpen + kRadioOverSamples + kOpen
                                             : radioGapSamples(w.gap);
        total += radioClipSamples(c.samples);
    }
    return total + kOpen;
}

}  // namespace fsim::audio

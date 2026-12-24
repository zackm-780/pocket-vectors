#pragma once
// A8: the radio voices. One file for each voice in assets/audio/radio (made by tools/audio): a
// header, an index of words in byte order and a block of G.711 mu-law clips at 8 kHz, little
// endian. A file stays in memory as it is, so the voices cost as much RAM as they cost on the
// card. Read-only after loading, so the audio thread can play from it without locks. A missing
// file is not an error: the calls that need it stay text.
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "audio/AudioTypes.h"

namespace fsim::audio {

constexpr int kRadioRateHz = 8000;
constexpr int kRadioVoices = 4;  // 0 the tower, 1..3 pilots
// No voice file is larger than this: all of them together are meant to stay under it.
constexpr std::size_t kRadioMaxFileBytes = 3000000;

// The timing of a transmission, in samples at kSampleRateHz: a key click, hiss, the words, hiss
// and the click of the squelch. radioSpeechSamples() and the synthesizer both follow these.
constexpr int kRadioClickSamples = kSampleRateHz * 8 / 1000;
constexpr int kRadioHissSamples = kSampleRateHz * 60 / 1000;    // before and after the words
constexpr int kRadioWordSamples = kSampleRateHz * 20 / 1000;    // RadioGap::Word
constexpr int kRadioPhraseSamples = kSampleRateHz * 60 / 1000;  // RadioGap::Phrase
constexpr int kRadioOverSamples = kSampleRateHz * 300 / 1000;   // between transmissions, no hiss

// The silence a gap puts before a word of the same transmission.
constexpr int radioGapSamples(RadioGap gap) {
    return gap == RadioGap::Word ? kRadioWordSamples
                                 : (gap == RadioGap::Phrase ? kRadioPhraseSamples : 0);
}
// How long a clip of n samples at kRadioRateHz plays, in samples at kSampleRateHz.
constexpr int radioClipSamples(int n) {
    return static_cast<int>((static_cast<std::int64_t>(n) * kSampleRateHz + kRadioRateHz - 1) /
                            kRadioRateHz);
}

std::int16_t muLawToS16(std::uint8_t byte);  // G.711
const char* radioVoiceFile(int voice);       // "tower.bin", "pilot1.bin", ...

struct RadioClip {
    const std::uint8_t* data = nullptr;  // mu-law, nullptr: no such clip
    int samples = 0;                     // at kRadioRateHz
    bool groups = false;                 // an airline: the number after it is said in groups
};

class RadioBank {
public:
    // Loads the voice files found in `dir`; returns how many loaded. Bad files are logged and
    // skipped.
    int loadDir(const std::string& dir);
    // Takes one voice file. False with the reason in `error`, and the voice is as it was.
    bool parse(int voice, std::vector<std::uint8_t> bytes, std::string& error);

    bool has(int voice) const { return clipCount(voice) > 0; }
    int clipCount(int voice) const;
    // The index of the word's clip in a voice, -1: it has none.
    int find(int voice, std::string_view word) const;
    std::string_view word(int voice, int index) const;  // empty: no such clip
    RadioClip clip(int voice, int index) const;
    // The voice of an aircraft, among the pilots that loaded: the same one for the same id.
    // -1: there is no pilot.
    int pilotVoice(std::uint32_t aircraftId) const;
    std::size_t bytes() const;

private:
    std::array<std::vector<std::uint8_t>, kRadioVoices> files_;
};

// How long the synthesizer plays a speech, in samples at kSampleRateHz. 0: it is empty, or names
// a voice or a clip the bank does not have. No allocation.
int radioSpeechSamples(const RadioSpeech& speech, const RadioBank& bank);

}  // namespace fsim::audio

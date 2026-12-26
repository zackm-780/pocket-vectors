#pragma once
// A8: from a radio call to what the synthesizer says. radioSpeech() turns the facts of a call into
// clips and gaps, and RadioTalker is the game thread's side of the voices: it tells the radio how
// long a call takes to say and the game when to say it or to stop.
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "audio/AudioTypes.h"
#include "audio/RadioBank.h"
#include "traffic/RadioQueue.h"

namespace fsim::audio {

// The words the voices do not have, so that each is logged once however often it is met.
struct RadioMissing {
    std::vector<std::string> words;  // in the order they were met
    void note(std::string_view word, int voice);
};

// A9: the voice of the player's own lines, whichever aircraft is flown.
constexpr int kRadioPlayerVoice = 1;

// What is said for a call. A tower call is the tower and then the aircraft's read back. False,
// and nothing to say, when a voice or a word is missing: the call stays text. Allocates only for
// a word that is missing for the first time.
// A9: ownVoice false: the player's call is not spoken and the tower's ends before the read back.
bool radioSpeech(const traffic::RadioFacts& facts, std::uint32_t aircraftId, const RadioBank& bank,
                 RadioSpeech& out, RadioMissing& missing, bool ownVoice = true);

class RadioTalker final : public traffic::RadioTalkTime {
public:
    // nullptr: the voices are off. The bank must outlive the talker.
    void setBank(const RadioBank* bank) { bank_ = bank; }
    // A9: whether the player's own lines are spoken too, or only the tower's.
    void setOwnVoice(bool on) { ownVoice_ = on; }

    // A call begins: its speech is built and kept. Returns its length, 0: it is not spoken.
    double talkS(const traffic::RadioCall& call, const traffic::RadioFacts& facts) override;

    enum class Action { None, Say, Stop };
    // Once a frame, with what is on the screen (nullptr: nothing). Say: give speech() to the
    // synthesizer. Stop: the call that was being said is gone, the voices are off or time runs
    // fast. A call is said once, at its start or not at all.
    Action update(const traffic::RadioExchange* shown, int timeScale);

    const RadioSpeech& speech() const { return speech_; }
    const RadioMissing& missing() const { return missing_; }

private:
    const RadioBank* bank_ = nullptr;
    bool ownVoice_ = true;
    RadioSpeech speech_;
    RadioMissing missing_;
    std::uint32_t built_ = 0;   // RadioCall::serial of speech_ while it waits to be said, 0: none
    std::uint32_t saying_ = 0;  // ... of the call given out to be said
};

}  // namespace fsim::audio

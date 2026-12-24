#pragma once
// S1: procedural audio synthesizer. Pure CPU code with no SDL dependency, so tests and the WAV
// tool can render offline. Allocation-free after construction.
//
// Threading: one producer (the game thread) calls setParams()/post()/say(); one consumer (the
// audio callback, or a test) calls render*(). setParams uses a mutex the consumer only
// try_locks, so the callback never blocks; events travel through a lock-free single-producer
// ring.
#include <atomic>
#include <cstdint>
#include <mutex>

#include "audio/AudioTypes.h"
#include "audio/RadioBank.h"
#include "audio/VoiceBank.h"

namespace fsim::audio {

class AudioSynth {
public:
    AudioSynth();

    void setParams(const AudioParams& p);
    // Jump smoothed values straight to the current params (tests, first frame).
    void snapToParams();
    // Queue a one-shot event. Returns false if the ring is full (event dropped).
    bool post(const AudioEvent& e);

    // S2: the clips Voice events play. Set before the device starts (or between renders); the
    // bank must outlive the synth and not change while it is set.
    void setVoiceBank(const VoiceBank* bank) { bank_.store(bank); }
    // The clip playing now, -1 when the voice channel is idle (tests).
    int voiceClipPlaying() const { return voicePlaying_ ? static_cast<int>(voiceClip_) : -1; }

    // A8: the voices say() speaks with. As setVoiceBank().
    void setRadioBank(const RadioBank* bank) { radioBank_.store(bank); }
    // Queue a radio call, in order with the events. False, and nothing is queued, when there is no
    // room. A speech the bank cannot play, or that meets an alert, is not started.
    bool say(const RadioSpeech& speech);
    // A speech is being played, its fade-out included (tests).
    bool radioPlaying() const { return radio_.playing; }

    // Render n mono samples. Output is finite and within [-1, 1].
    void render(float* out, int n);
    void renderS16(std::int16_t* out, int n);

private:
    struct ToneSlot {
        bool active = false;
        AudioEvent ev;
        float tS = 0;
        float phase = 0;
    };
    struct TouchdownVoice {
        bool active = false;
        float tS = 0, inten = 0, chirp = 0, thumpPhase = 0, lp = 0;
    };

    // S3: a gain that moves in a straight line across a chunk, so that nothing clicks.
    struct Ramp {
        float cur = 0, v = 0, step = 0;
        void aim(float tgt, float invLen) {
            v = cur;
            step = (tgt - cur) * invLen;
            cur = tgt;
        }
        bool on() const { return v != 0.0f || step != 0.0f; }
        float next() { return v += step; }
    };
    // S3: the ground and weather voices. Gains are smoothed per chunk, then ramped per sample.
    struct RollVoice {  // tyre rumble, and the joints between concrete slabs
        Ramp body, joint;
        float gain = 0, soft01 = 0;  // smoothed gain and the pavement 0 .. grass 1 blend
        float coef = 0.05f, mid = 0, norm = 0, roughDepth = 0;
        float roughStep = 0, jointStep = 0;  // phase per sample, from the distance rolled
        float lp1 = 0, lp2 = 0;
        float roughPhase = 0, roughTgt = 1, rough = 1;
        float jointPhase = 0.5f, env = 0, envLp = 0, tonePhase = 0;
    };
    struct SquealVoice {
        Ramp amp;
        float gain = 0, gsKt = 0, freqHz = 1500, pitchState = 0, levelState = 0, phase = 0;
    };
    struct NoiseVoice {  // drag and reverse: low-passed noise
        Ramp amp;
        float gain = 0, lp1 = 0, lp2 = 0;
    };
    struct RainVoice {
        Ramp amp;
        float gain = 0, dropChance = 0, drop = 0, hiLp = 0, loLp = 0;
    };

    void drainEvents();
    void startEvent(const AudioEvent& e);
    void updateChunk();
    float nextNoise();

    // S3 voices. They draw from their own noise generator, so that the other voices sound the
    // same sample for sample whether these are on or off.
    float nextAmbientNoise();
    void updateAmbient(const AudioParams& p, float kSlow, float kFast);
    bool aimAmbient(float invLen);  // false: all silent for this chunk
    float ambientSample();
    float rollSample();
    float squealSample();
    float dragSample();
    float reverseSample();
    float rainSample();

    void startVoice(std::uint8_t clip, std::uint8_t priority, float gain);
    float nextVoiceSample();

    // A8: the radio channel. A speech is a key click, hiss, the words with their gaps, hiss and
    // the click of the squelch; for the other side all of that again after a pause.
    enum class RadioStage : std::uint8_t { Key, Lead, Gap, Word, Tail, Squelch, Pause };
    struct Biquad {
        float b0 = 0, b1 = 0, b2 = 0, a1 = 0, a2 = 0;
        float z1 = 0, z2 = 0;
        float next(float x) {
            const float y = b0 * x + z1;
            z1 = b1 * x - a1 * y + z2;
            z2 = b2 * x - a2 * y;
            return y;
        }
    };
    struct RadioChannel {
        bool playing = false, cutting = false;
        const RadioBank* bank = nullptr;
        RadioSpeech speech;
        int word = 0;
        RadioStage stage = RadioStage::Key;
        int left = 0, pos = 0;  // samples left in the stage, samples into the clip
        RadioClip clip;
        float click = 0, fade = 1;
        Biquad high, low;
    };
    void startRadio();
    void cutRadio();
    void enterRadio(RadioStage stage, int samples);
    void nextRadioStage();
    float radioSample();

    // S2 voice channel: one clip at a time, a short queue behind it.
    static constexpr int kVoiceQueue = 4;
    std::atomic<const VoiceBank*> bank_{nullptr};
    bool voicePlaying_ = false;
    std::uint8_t voiceClip_ = 0, voicePriority_ = 0;
    float voiceGain_ = 0.8f;
    std::size_t voicePos_ = 0;
    struct QueuedVoice {
        std::uint8_t clip, priority;
        float gain;
    };
    QueuedVoice voiceQueue_[kVoiceQueue] = {};
    int voiceQueued_ = 0;

    static constexpr int kChunk = 64;
    static constexpr int kRing = 64;
    static constexpr int kToneSlots = 4;
    static constexpr int kTable = 1024;
    static constexpr int kSpeechRing = 4;

    // parameters shared with the audio thread
    std::mutex paramMutex_;
    AudioParams shared_;
    bool sharedDirty_ = false;
    AudioParams target_;
    bool snapRequested_ = false;

    // event ring
    AudioEvent ring_[kRing];
    std::atomic<unsigned> ringHead_{0}, ringTail_{0};

    // A8: the speeches of the Radio events in the ring, in the same order
    RadioSpeech speechRing_[kSpeechRing];
    std::atomic<unsigned> speechHead_{0}, speechTail_{0};
    std::atomic<const RadioBank*> radioBank_{nullptr};
    RadioChannel radio_;
    bool radioHeld_ = false;  // paused and faded out: the speech waits
    float radioGain_ = 0;
    Ramp radioDuck_;  // on the engines, the wind and the ambient voices

    // tables
    float sinTab_[kTable + 1];
    float pistonTab_[kTable + 1];

    // smoothed per-chunk state
    float master_ = 0, simGain_ = 0;
    float engGain_[kMaxEngineVoices] = {}, engFreq_[kMaxEngineVoices] = {},
          engRoar_[kMaxEngineVoices] = {}, engLump_[kMaxEngineVoices] = {},
          engBlade_[kMaxEngineVoices] = {}, engBladeHz_[kMaxEngineVoices] = {};
    float windAmp_ = 0, windCoef_ = 0.02f, gust_ = 1.0f, gustState_ = 0;
    float gearGain_ = 0, flapGain_ = 0, hornGain_ = 0;

    // per-sample oscillator and filter state
    float enginePhase_[kMaxEngineVoices] = {}, lumpPhase_[kMaxEngineVoices] = {},
          bladePhase_[kMaxEngineVoices] = {}, roarLp_[kMaxEngineVoices] = {};
    float windLp_ = 0, gearPhase_ = 0, flapPhase_ = 0, hornPhase_ = 0, gearAm_ = 0, flapAm_ = 0;
    float gearNoiseLp_ = 0;
    RollVoice roll_;
    SquealVoice squeal_;
    NoiseVoice drag_, reverse_;
    RainVoice rain_;
    ToneSlot tones_[kToneSlots];
    TouchdownVoice td_[2];
    int tdNext_ = 0;
    float clickT_ = 1e9f;
    std::uint32_t rng_ = 0x12345678u;
    std::uint32_t ambRng_ = 0x9E3779B9u;    // S3
    std::uint32_t radioRng_ = 0x6C8E9CF5u;  // A8: its own, as S3's
};

// Minimal 16-bit mono WAV writer (offline renders). Returns false on IO failure.
bool writeWavMono16(const char* path, const std::int16_t* samples, int count, int rateHz);

}  // namespace fsim::audio

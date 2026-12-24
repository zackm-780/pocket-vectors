#include "audio/AudioSynth.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "core/Units.h"

namespace fsim::audio {
namespace {

constexpr float kTwoPi = 6.28318530718f;
constexpr float kDt = 1.0f / static_cast<float>(kSampleRateHz);

inline float approach(float cur, float tgt, float k) {
    const float d = tgt - cur;
    if (std::fabs(d) < 1e-5f) return tgt;  // snap: also keeps decaying gains out of denormals
    return cur + d * k;
}
inline float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}
inline float fracf(float v) {
    return v - std::floor(v);
}
inline float finiteOr(float v, float fallback) {
    return std::isfinite(v) ? v : fallback;
}

// Amplitude compensation so one-pole low-passed uniform noise has roughly constant RMS.
inline float noiseNorm(float c) {
    return 0.6f * std::sqrt((2.0f - c) / c);
}

template <int N> inline float lut(const float (&tab)[N], float phase01) {
    const float x = phase01 * static_cast<float>(N - 1);
    const int i = static_cast<int>(x);
    const float f = x - static_cast<float>(i);
    return tab[i] + (tab[i + 1] - tab[i]) * f;
}

inline float roarCoef(float whineHz) {
    return 0.08f + 0.35f * clampf(whineHz / 4400.0f, 0.0f, 1.0f);
}

// ---- S3: ground and weather voices. Filter coefficient c is a cutoff of c * 22050 / 2pi Hz.
inline float lerpf(float a, float b, float t) {
    return a + (b - a) * t;
}

// Two equal one-poles in series keep half the power of one, hence the extra sqrt(2).
inline float noiseNorm2(float c) {
    return 1.41421356f * noiseNorm(c);
}

// The loudest roll-out leaves the limiter little room. While a ground or weather voice sounds, the
// rare tall peaks of the sustained mix are bent over: untouched up to the knee, never past the
// ceiling (0.976 after the limiter).
constexpr float kKnee = 0.75f, kCeiling = 0.87f;

inline float softKnee(float x) {
    const float over = std::fabs(x) - kKnee;
    if (over <= 0.0f) return x;
    return std::copysign(kKnee + over / (1.0f + over / (kCeiling - kKnee)), x);
}

// Rolling: gain at 100 kt on pavement, and what grass changes.
constexpr float kRollGain = 0.14f, kRollSoftGain = 1.6f;
constexpr float kRollMinKt = 0.5f;
// Share of the first filter pole in the rumble. The handheld's speaker plays little below 300 Hz,
// and pavement needs this to be heard over the wind on it. Grass is coarse enough without.
constexpr float kRollMidHard = 0.5f, kRollMidSoft = 0.0f;
constexpr float kRoughHard = 0.12f, kRoughSoft = 0.65f;  // depth of the unevenness
constexpr float kRoughEveryM = 1.8f, kRoughCoef = 0.006f;
constexpr float kJointEveryM = 7.6f;  // 25 ft concrete slabs
constexpr float kJointDecayS = 0.035f, kJointAttackCoef = 0.04f;
constexpr float kJointHz = 110.0f, kJointNoise = 0.8f, kJointLevel = 0.8f;

constexpr float kSquealGain = 0.035f;
constexpr float kDragGain = 0.25f, kDragCoef = 0.06f;
// In reverse the engine's own high roar gives way to the deep one, which also keeps the loudest
// roll-out clear of the limiter.
constexpr float kReverseGain = 0.36f, kReverseCoef = 0.05f, kReverseRoarScale = 0.65f;

// Rain: a hiss between two cutoffs (one-pole kRainHiCoef minus one-pole kRainLoCoef) with drops.
constexpr float kRainGain = 0.11f;
constexpr float kRainHiCoef = 0.45f, kRainLoCoef = 0.12f;
constexpr float kDropDecayS = 0.003f;

// Scales that difference of one-poles on uniform noise (variance 1/3) to RMS 0.35.
inline float rainNorm() {
    const float a = kRainHiCoef, b = kRainLoCoef;
    const float var =
        (a / (2.0f - a) + b / (2.0f - b) - 2.0f * a * b / (a + b - a * b)) * (1.0f / 3.0f);
    return 0.35f / std::sqrt(var);
}
const float kRainNorm = rainNorm();
const float kDragNorm = noiseNorm(kDragCoef);
const float kReverseNorm = noiseNorm2(kReverseCoef);
const float kJointDecay = std::exp(-kDt / kJointDecayS);
const float kDropDecay = std::exp(-kDt / kDropDecayS);

// ---- A8: the radio
constexpr float kRadioHighPassHz = 300.0f, kRadioLowPassHz = 3000.0f;
constexpr float kRadioHiss = 0.02f, kRadioClick = 0.25f;
const float kRadioClickDecay = std::exp(-kDt / 0.0015f);
constexpr float kRadioCutStep = 1.0f / (0.004f * kSampleRateHz);  // an alert cuts in 4 ms
constexpr float kRadioDuck = 0.708f;                              // 3 dB
constexpr float kRadioDuckStep = (1.0f - kRadioDuck) / 4.0f;      // a chunk: 12 ms in all
constexpr float kRadioHeldGain = 0.02f;                           // of the pause fade

// With the radio or the GPWS voice, the mix may not reach the limiter's clamp: what is above the
// knee is bent toward, and never to, the ceiling.
constexpr float kFullKnee = 0.9f, kFullCeiling = 0.995f;
inline float fullKnee(float x) {
    const float over = std::fabs(x) - kFullKnee;
    if (over <= 0.0f) return x;
    return std::copysign(kFullKnee + over / (1.0f + over / (kFullCeiling - kFullKnee)), x);
}

}  // namespace

AudioSynth::AudioSynth() {
    for (int i = 0; i <= kTable; ++i) {
        const float ph = static_cast<float>(i) / static_cast<float>(kTable);
        sinTab_[i] = std::sin(kTwoPi * ph);
    }
    // One firing pulse per cycle: a decaying harmonic series, normalized to peak 1. The
    // fundamental stays the strongest partial so the pitch tracks RPM audibly and measurably.
    float peak = 0;
    for (int i = 0; i <= kTable; ++i) {
        const float ph = static_cast<float>(i) / static_cast<float>(kTable);
        float v = 0;
        for (int k = 1; k <= 10; ++k)
            v += std::sin(kTwoPi * static_cast<float>(k) * ph + 0.5f * static_cast<float>(k - 1)) /
                 std::pow(static_cast<float>(k), 1.1f);
        pistonTab_[i] = v;
        peak = std::max(peak, std::fabs(v));
    }
    for (float& v : pistonTab_) v /= peak;
    pistonTab_[kTable] = pistonTab_[0];
    sinTab_[kTable] = sinTab_[0];

    // A8: the radio's band, two second-order Butterworth filters (RBJ cookbook).
    const auto butterworth = [](Biquad& f, float cutHz, bool highPass) {
        const float w = kTwoPi * cutHz * kDt, c = std::cos(w);
        const float alpha = std::sin(w) * 0.70710678f;  // sin w / 2Q
        const float a0 = 1.0f + alpha;
        f.b1 = (highPass ? -(1.0f + c) : 1.0f - c) / a0;
        f.b0 = f.b2 = std::fabs(f.b1) * 0.5f;
        f.a1 = -2.0f * c / a0;
        f.a2 = (1.0f - alpha) / a0;
    };
    butterworth(radio_.high, kRadioHighPassHz, true);
    butterworth(radio_.low, kRadioLowPassHz, false);
    radioDuck_.cur = radioDuck_.v = 1.0f;
}

bool AudioSynth::say(const RadioSpeech& speech) {
    const unsigned head = speechHead_.load(std::memory_order_relaxed);
    const unsigned tail = speechTail_.load(std::memory_order_acquire);
    if (head - tail >= static_cast<unsigned>(kSpeechRing)) return false;
    // Room for the event too: only this thread fills the ring, so post() below cannot fail.
    if (ringHead_.load(std::memory_order_relaxed) - ringTail_.load(std::memory_order_acquire) >=
        static_cast<unsigned>(kRing))
        return false;
    speechRing_[head % kSpeechRing] = speech;
    speechHead_.store(head + 1, std::memory_order_release);
    AudioEvent e;
    e.type = AudioEventType::Radio;
    return post(e);
}

void AudioSynth::setParams(const AudioParams& p) {
    std::lock_guard<std::mutex> lk(paramMutex_);
    shared_ = p;
    sharedDirty_ = true;
}

void AudioSynth::snapToParams() {
    snapRequested_ = true;
    updateChunk();
    aimAmbient(0.0f);  // S3: the ramps start at their targets
}

bool AudioSynth::post(const AudioEvent& e) {
    const unsigned head = ringHead_.load(std::memory_order_relaxed);
    const unsigned tail = ringTail_.load(std::memory_order_acquire);
    if (head - tail >= static_cast<unsigned>(kRing)) return false;
    ring_[head % kRing] = e;
    ringHead_.store(head + 1, std::memory_order_release);
    return true;
}

float AudioSynth::nextNoise() {
    rng_ ^= rng_ << 13;
    rng_ ^= rng_ >> 17;
    rng_ ^= rng_ << 5;
    return static_cast<float>(static_cast<std::int32_t>(rng_)) * (1.0f / 2147483648.0f);
}

float AudioSynth::nextAmbientNoise() {
    ambRng_ ^= ambRng_ << 13;
    ambRng_ ^= ambRng_ >> 17;
    ambRng_ ^= ambRng_ << 5;
    return static_cast<float>(static_cast<std::int32_t>(ambRng_)) * (1.0f / 2147483648.0f);
}

void AudioSynth::startEvent(const AudioEvent& e) {
    switch (e.type) {
    case AudioEventType::Touchdown: {
        TouchdownVoice& v = td_[tdNext_];
        tdNext_ = (tdNext_ + 1) % 2;
        v = TouchdownVoice();
        v.active = true;
        v.inten = clampf(finiteOr(e.intensity01, 0.5f), 0.0f, 1.0f);
        v.chirp = clampf(finiteOr(e.chirp01, 0.0f), 0.0f, 1.0f);
        break;
    }
    case AudioEventType::Voice:
        cutRadio();  // A8: an alert wins
        startVoice(e.clip, e.priority, clampf(finiteOr(e.gain01, 0.8f), 0.0f, 1.0f));
        break;
    case AudioEventType::Tone: {
        cutRadio();  // A8
        if (e.repeats <= 0 || !(e.durS > 0.0f) || !(e.freqHz > 0.0f)) break;
        int slot = 0;
        bool found = false;
        for (int i = 0; i < kToneSlots; ++i) {
            if (!tones_[i].active) {
                slot = i;
                found = true;
                break;
            }
            if (tones_[i].tS > tones_[slot].tS) slot = i;  // otherwise steal the oldest
        }
        (void)found;
        ToneSlot& t = tones_[slot];
        t = ToneSlot();
        t.active = true;
        t.ev = e;
        t.ev.freqHz = clampf(e.freqHz, 50.0f, 8000.0f);
        t.ev.freqAltHz = e.freqAltHz > 0 ? clampf(e.freqAltHz, 50.0f, 8000.0f) : 0.0f;
        t.ev.gain01 = clampf(finiteOr(e.gain01, 0.5f), 0.0f, 1.0f);
        t.ev.gapS = std::max(0.0f, finiteOr(e.gapS, 0.0f));
        t.ev.durS = clampf(e.durS, 0.005f, 10.0f);
        t.ev.repeats = std::min(e.repeats, 64);
        break;
    }
    case AudioEventType::UiClick: clickT_ = 0; break;
    case AudioEventType::Radio: startRadio(); break;  // A8
    case AudioEventType::RadioStop: cutRadio(); break;
    }
}

void AudioSynth::drainEvents() {
    unsigned tail = ringTail_.load(std::memory_order_relaxed);
    const unsigned head = ringHead_.load(std::memory_order_acquire);
    while (tail != head) {
        startEvent(ring_[tail % kRing]);
        ++tail;
    }
    ringTail_.store(tail, std::memory_order_release);
}

// Runs once per kChunk samples: pulls new params (try_lock only) and moves the smoothed values.
void AudioSynth::updateChunk() {
    if (paramMutex_.try_lock()) {
        if (sharedDirty_) {
            target_ = shared_;
            sharedDirty_ = false;
        }
        paramMutex_.unlock();
    }
    const AudioParams& p = target_;
    const bool snap = snapRequested_;
    snapRequested_ = false;
    const float kSlow = snap ? 1.0f : 0.04f;  // ~70 ms time constant
    const float kFast = snap ? 1.0f : 0.25f;  // ~10 ms
    const float kPitch = snap ? 1.0f : 0.12f;

    master_ = approach(master_, clampf(finiteOr(p.masterGain01, 1.0f), 0.0f, 1.0f), kFast);
    simGain_ = approach(simGain_, p.paused ? 0.0f : 1.0f, kFast * 0.5f);

    const int n = std::clamp(p.engineCount, 0, kMaxEngineVoices);
    // Several engines share the mix: n equal voices are scaled so the total stays sane.
    const float share = n > 0 ? 1.0f / std::sqrt(static_cast<float>(n)) : 0.0f;
    for (int i = 0; i < kMaxEngineVoices; ++i) {
        float gain = 0, roar = 0, blade = 0, lump = 0;
        float freq = engFreq_[i];
        float bladeHz = engBladeHz_[i];
        if (i < n && p.engineKind != EngineKind::None && p.engRunning[i]) {
            const float thr = clampf(finiteOr(p.engThrottleNorm[i], 0.0f), 0.0f, 1.0f);
            const float detune = 1.0f + 0.004f * static_cast<float>(i);
            if (p.engineKind == EngineKind::Piston) {
                const float rpm = clampf(finiteOr(p.engRpm[i], 0.0f), 0.0f, 6000.0f);
                const int cyl = std::clamp(p.cylinders, 1, 12);
                freq = rpm / 60.0f * static_cast<float>(cyl) * 0.5f * detune;
                gain = share * 0.30f * (0.45f + 0.55f * thr) * clampf(rpm / 700.0f, 0.0f, 1.0f);
                lump = 0.15f;
            } else {
                const float n1 = clampf(finiteOr(p.engN1Pct[i], 0.0f), 0.0f, 110.0f) / 100.0f;
                freq = (600.0f + 3800.0f * n1) * detune;
                gain = share * 0.05f * n1 * n1;
                roar = share * 0.38f * std::pow(n1, 1.5f);
                if (p.engReverse[i]) roar *= kReverseRoarScale;  // S3
                if (p.engineKind == EngineKind::Turboprop) {
                    const float rpm = clampf(finiteOr(p.engRpm[i], 0.0f), 0.0f, 3000.0f);
                    bladeHz = rpm / 60.0f * 3.0f;  // three blades
                    blade = share * 0.10f * clampf(rpm / 1000.0f, 0.0f, 1.0f);
                }
            }
        }
        engGain_[i] = approach(engGain_[i], gain, kSlow);
        engRoar_[i] = approach(engRoar_[i], roar, kSlow);
        engBlade_[i] = approach(engBlade_[i], blade, kSlow);
        engLump_[i] = lump;
        engFreq_[i] = (snap || engFreq_[i] <= 0.0f) ? freq : approach(engFreq_[i], freq, kPitch);
        engBladeHz_[i] =
            (snap || engBladeHz_[i] <= 0.0f) ? bladeHz : approach(engBladeHz_[i], bladeHz, kPitch);
    }

    const float ias = clampf(finiteOr(p.iasKt, 0.0f), 0.0f, 600.0f);
    const float x = ias / 250.0f;
    windAmp_ = approach(windAmp_, 0.5f * std::pow(std::min(x, 1.6f), 1.6f), kSlow);
    windCoef_ = approach(windCoef_, 0.02f + 0.33f * std::min(x, 1.0f), kSlow);
    gustState_ += 0.02f * (nextNoise() - gustState_);
    gust_ = clampf(1.0f + 3.0f * gustState_, 0.6f, 1.4f);

    gearGain_ = approach(gearGain_, p.gearMoving ? 1.0f : 0.0f, kFast);
    flapGain_ = approach(flapGain_, p.flapsMoving ? 1.0f : 0.0f, kFast);
    hornGain_ = approach(hornGain_, p.stallHorn ? 1.0f : 0.0f, kFast * 1.2f);

    updateAmbient(p, kSlow, kFast);  // S3

    // A8
    radioGain_ =
        approach(radioGain_, clampf(finiteOr(p.radioGain01, kRadioGainNormal), 0.0f, 4.0f), kFast);
    radioHeld_ = p.paused && simGain_ < kRadioHeldGain;
}

// S3: the smoothed gains and the per-chunk settings of the ground and weather voices.
void AudioSynth::updateAmbient(const AudioParams& p, float kSlow, float kFast) {
    const float ias = clampf(finiteOr(p.iasKt, 0.0f), 0.0f, 600.0f);

    // ---- rolling. The speed is kept while the sound fades out after lift-off.
    const float gsKt = clampf(finiteOr(p.rollGsKt, 0.0f), 0.0f, 250.0f);
    const bool rolling = gsKt >= kRollMinKt;
    RollVoice& r = roll_;
    const float softTgt = p.rollSoft ? 1.0f : 0.0f;
    // A silent voice takes the surface at once; a running one cross-fades to it.
    r.soft01 = r.gain <= 0.0f ? softTgt : approach(r.soft01, softTgt, kSlow);
    float gain = 0;
    if (rolling) {
        const float x = std::min(gsKt / 100.0f, 1.4f);
        const float xs = std::min(x, 1.0f);
        gain = kRollGain * std::pow(x, 0.7f) * lerpf(1.0f, kRollSoftGain, r.soft01);
        r.coef = lerpf(0.05f + 0.05f * xs, 0.09f + 0.07f * xs, r.soft01);
        r.mid = lerpf(kRollMidHard, kRollMidSoft, r.soft01);
        // The mix of the two poles has sqrt(1 + mid^2) times the RMS of the second one alone.
        r.norm = noiseNorm2(r.coef) / std::sqrt(1.0f + r.mid * r.mid);
        const float gsMps = static_cast<float>(ktToMps(gsKt));
        r.roughStep = gsMps / kRoughEveryM * kDt;
        r.jointStep = gsMps / kJointEveryM * kDt;
    }
    r.roughDepth = lerpf(kRoughHard, kRoughSoft, r.soft01);
    r.gain = approach(r.gain, gain, kFast);

    // ---- brake squeal: pitch and level wander a little. The walks always run, so the noise
    // sequence of the other voices does not depend on the brakes.
    SquealVoice& q = squeal_;
    q.pitchState += 0.02f * (nextAmbientNoise() - q.pitchState);
    q.levelState += 0.02f * (nextAmbientNoise() - q.levelState);
    if (rolling) q.gsKt = gsKt;
    q.freqHz = (1500.0f + 600.0f * std::min(q.gsKt, 30.0f) / 30.0f) *
               (1.0f + 0.02f * clampf(4.0f * q.pitchState, -1.0f, 1.0f));
    q.gain =
        approach(q.gain, kSquealGain * clampf(finiteOr(p.brakeSqueal01, 0.0f), 0.0f, 1.0f), kSlow);

    // ---- gear, flaps and speed brakes in the wind: with the speed squared
    const float q2 = std::min((ias / 150.0f) * (ias / 150.0f), 3.2f);
    drag_.gain = approach(
        drag_.gain, kDragGain * clampf(finiteOr(p.dragNoise01, 0.0f), 0.0f, 1.5f) * q2, kSlow);

    // ---- reverse thrust: turbines only
    float reverse = 0;
    const int n = std::clamp(p.engineCount, 0, kMaxEngineVoices);
    if (p.engineKind == EngineKind::Jet || p.engineKind == EngineKind::Turboprop) {
        const float share = n > 0 ? 1.0f / std::sqrt(static_cast<float>(n)) : 0.0f;
        for (int i = 0; i < n; ++i) {
            if (!p.engRunning[i] || !p.engReverse[i]) continue;
            const float n1 = clampf(finiteOr(p.engN1Pct[i], 0.0f), 0.0f, 110.0f) / 100.0f;
            reverse += kReverseGain * share * std::pow(n1, 1.3f);
        }
    }
    reverse_.gain = approach(reverse_.gain, reverse, kSlow);

    // ---- rain on the windshield
    const float rain = clampf(finiteOr(p.rain01, 0.0f), 0.0f, 1.0f);
    rain_.gain = approach(rain_.gain,
                          kRainGain * rain * (0.3f + 0.7f * std::min(ias / 120.0f, 1.3f)), kSlow);
    if (rain > 0.0f) rain_.dropChance = (25.0f + 200.0f * rain) * kDt;
}

// S3: point the ramps at this chunk's gains and flush decayed states before they get denormal.
bool AudioSynth::aimAmbient(float invLen) {
    RollVoice& r = roll_;
    r.body.aim(r.gain, invLen);
    r.joint.aim(r.gain * kJointLevel * (1.0f - r.soft01), invLen);
    squeal_.amp.aim(squeal_.gain * (0.75f + 0.25f * clampf(4.0f * squeal_.levelState, -1.0f, 1.0f)),
                    invLen);
    drag_.amp.aim(drag_.gain * gust_, invLen);
    reverse_.amp.aim(reverse_.gain, invLen);
    rain_.amp.aim(rain_.gain, invLen);

    if (!r.body.on()) {  // the next touchdown starts half a slab before a joint
        r.env = r.envLp = 0;
        r.jointPhase = 0.5f;
    }
    if (r.env < 1e-4f) r.env = 0;
    if (r.env == 0 && r.envLp < 1e-4f) r.envLp = 0;
    if (rain_.drop < 1e-4f) rain_.drop = 0;

    return r.body.on() || squeal_.amp.on() || drag_.amp.on() || reverse_.amp.on() || rain_.amp.on();
}

inline float AudioSynth::rollSample() {
    RollVoice& r = roll_;
    r.lp1 += r.coef * (nextAmbientNoise() - r.lp1);
    r.lp2 += r.coef * (r.lp1 - r.lp2);
    const float body = r.norm * lerpf(r.lp2, r.lp1, r.mid);
    // The unevenness of the ground: a new level every kRoughEveryM rolled.
    r.roughPhase += r.roughStep;
    if (r.roughPhase >= 1.0f) {
        r.roughPhase -= 1.0f;
        r.roughTgt = 1.0f + r.roughDepth * nextAmbientNoise();
    }
    r.rough += kRoughCoef * (r.roughTgt - r.rough);
    float out = r.body.next() * r.rough * body;

    if (r.joint.on()) {  // pavement: a light thump at every joint
        r.jointPhase += r.jointStep;
        if (r.jointPhase >= 1.0f) {
            r.jointPhase -= 1.0f;
            r.env = 0.9f + 0.1f * nextAmbientNoise();
            r.tonePhase = 0;
        }
        r.env *= kJointDecay;
        r.envLp += kJointAttackCoef * (r.env - r.envLp);
        const float tone =
            lut(sinTab_, r.tonePhase) + 0.5f * lut(sinTab_, fracf(2.0f * r.tonePhase));
        r.tonePhase = fracf(r.tonePhase + kJointHz * kDt);
        out += r.joint.next() * r.envLp * (tone + kJointNoise * body);
    }
    return out;
}

inline float AudioSynth::squealSample() {
    SquealVoice& q = squeal_;
    q.phase = fracf(q.phase + q.freqHz * kDt);
    return q.amp.next() * (lut(sinTab_, q.phase) + 0.3f * lut(sinTab_, fracf(2.0f * q.phase)));
}

inline float AudioSynth::dragSample() {
    drag_.lp1 += kDragCoef * (nextAmbientNoise() - drag_.lp1);
    return drag_.amp.next() * kDragNorm * drag_.lp1;
}

inline float AudioSynth::reverseSample() {
    reverse_.lp1 += kReverseCoef * (nextAmbientNoise() - reverse_.lp1);
    reverse_.lp2 += kReverseCoef * (reverse_.lp1 - reverse_.lp2);
    return reverse_.amp.next() * kReverseNorm * reverse_.lp2;
}

inline float AudioSynth::rainSample() {
    RainVoice& r = rain_;
    const float n = nextAmbientNoise();
    r.hiLp += kRainHiCoef * (n - r.hiLp);
    r.loLp += kRainLoCoef * (n - r.loLp);
    // One draw decides whether a drop lands, and if it does, how big it is (1 .. 2.5).
    const float u = 0.5f * nextAmbientNoise() + 0.5f;
    if (u < r.dropChance) r.drop = 1.0f + 1.5f * u / r.dropChance;
    r.drop *= kDropDecay;
    return r.amp.next() * kRainNorm * (r.hiLp - r.loLp) * (1.0f + r.drop);
}

inline float AudioSynth::ambientSample() {
    float out = 0;
    if (roll_.body.on()) out += rollSample();
    if (squeal_.amp.on()) out += squealSample();
    if (drag_.amp.on()) out += dragSample();
    if (reverse_.amp.on()) out += reverseSample();
    if (rain_.amp.on()) out += rainSample();
    return out;
}

void AudioSynth::render(float* out, int n) {
    int done = 0;
    while (done < n) {
        drainEvents();
        updateChunk();
        const int len = std::min(kChunk, n - done);
        const AudioParams& p = target_;
        const int engines = std::clamp(p.engineCount, 0, kMaxEngineVoices);
        const bool piston = p.engineKind == EngineKind::Piston;
        const bool turboprop = p.engineKind == EngineKind::Turboprop;
        const float windNorm = noiseNorm(windCoef_);
        const float firingToRev = 2.0f / static_cast<float>(std::clamp(p.cylinders, 1, 12));
        float roarC[kMaxEngineVoices], roarN[kMaxEngineVoices];
        for (int e = 0; e < kMaxEngineVoices; ++e) {
            roarC[e] = roarCoef(engFreq_[e]);
            roarN[e] = noiseNorm(roarC[e]);
        }
        const bool ambient = aimAmbient(1.0f / static_cast<float>(len));  // S3
        // A8: the duck under the radio.
        const float duckTgt = radio_.playing && !radio_.cutting ? kRadioDuck : 1.0f;
        float duck =
            radioDuck_.cur + clampf(duckTgt - radioDuck_.cur, -kRadioDuckStep, kRadioDuckStep);
        if (std::fabs(duckTgt - duck) < 1e-3f) duck = duckTgt;
        radioDuck_.aim(duck, 1.0f / static_cast<float>(len));

        for (int s = 0; s < len; ++s) {
            const float noise = nextNoise();
            float mix = 0;

            // ---- engines
            for (int e = 0; e < engines; ++e) {
                if (engGain_[e] <= 0.0f && engRoar_[e] <= 0.0f && engBlade_[e] <= 0.0f) continue;
                enginePhase_[e] = fracf(enginePhase_[e] + engFreq_[e] * kDt);
                if (piston) {
                    lumpPhase_[e] = fracf(lumpPhase_[e] + engFreq_[e] * firingToRev * kDt);
                    const float lump = 1.0f + engLump_[e] * lut(sinTab_, lumpPhase_[e]);
                    mix += engGain_[e] * lump * lut(pistonTab_, enginePhase_[e]);
                } else {
                    const float whine = lut(sinTab_, enginePhase_[e]) +
                                        0.4f * lut(sinTab_, fracf(2.0f * enginePhase_[e]));
                    roarLp_[e] += roarC[e] * (noise - roarLp_[e]);
                    mix += engGain_[e] * whine + engRoar_[e] * roarN[e] * roarLp_[e];
                    if (turboprop) {
                        bladePhase_[e] = fracf(bladePhase_[e] + engBladeHz_[e] * kDt);
                        mix += engBlade_[e] * (lut(sinTab_, bladePhase_[e]) +
                                               0.5f * lut(sinTab_, fracf(2.0f * bladePhase_[e])));
                    }
                }
            }

            // ---- wind
            windLp_ += windCoef_ * (noise - windLp_);
            mix += windAmp_ * gust_ * windNorm * windLp_;

            // ---- gear and flap motors
            if (gearGain_ > 0.0f) {
                gearPhase_ = fracf(gearPhase_ + 95.0f * kDt);
                gearAm_ = fracf(gearAm_ + 23.0f * kDt);
                gearNoiseLp_ += 0.2f * (noise - gearNoiseLp_);
                const float am = 0.75f + 0.25f * lut(sinTab_, gearAm_);
                mix += gearGain_ * am *
                       (0.10f * lut(sinTab_, gearPhase_) +
                        0.05f * lut(sinTab_, fracf(2.0f * gearPhase_)) + 0.12f * gearNoiseLp_);
            }
            if (flapGain_ > 0.0f) {
                flapPhase_ = fracf(flapPhase_ + 160.0f * kDt);
                flapAm_ = fracf(flapAm_ + 41.0f * kDt);
                const float am = 0.7f + 0.3f * lut(sinTab_, flapAm_);
                mix += flapGain_ * am *
                       (0.07f * lut(sinTab_, flapPhase_) +
                        0.04f * lut(sinTab_, fracf(2.0f * flapPhase_)) + 0.04f * noise);
            }

            const float ducked = radioDuck_.next();  // A8: exactly 1 without a radio
            mix *= ducked;

            // ---- stall horn (continuous reed tone, odd harmonics)
            if (hornGain_ > 0.0f) {
                hornPhase_ = fracf(hornPhase_ + 460.0f * kDt);
                mix += hornGain_ * 0.22f *
                       (lut(sinTab_, hornPhase_) + 0.45f * lut(sinTab_, fracf(3.0f * hornPhase_)) +
                        0.2f * lut(sinTab_, fracf(5.0f * hornPhase_)));
            }

            // ---- S3: the ground and the weather
            if (ambient) mix = softKnee(mix + ambientSample() * ducked);

            mix *= simGain_;

            // ---- touchdown thump and tyre chirp
            for (TouchdownVoice& v : td_) {
                if (!v.active) continue;
                v.thumpPhase = fracf(v.thumpPhase + 58.0f * kDt);
                v.lp += 0.12f * (noise - v.lp);
                const float thump = lut(sinTab_, v.thumpPhase) * std::exp(-v.tS / 0.11f) * 0.8f +
                                    v.lp * 2.0f * std::exp(-v.tS / 0.05f);
                const float chirp = (noise - v.lp) * std::exp(-v.tS / 0.07f) * 0.30f * v.chirp;
                mix += v.inten * (thump + chirp);
                v.tS += kDt;
                if (v.tS > 1.5f) v.active = false;
            }

            // ---- alert tones
            for (ToneSlot& t : tones_) {
                if (!t.active) continue;
                const float cycle = t.ev.durS + t.ev.gapS;
                const int idx = static_cast<int>(t.tS / cycle);
                if (idx >= t.ev.repeats) {
                    t.active = false;
                    continue;
                }
                const float inBeep = t.tS - static_cast<float>(idx) * cycle;
                if (inBeep < t.ev.durS) {
                    const float ramp = std::min(0.005f, t.ev.durS * 0.25f);
                    const float env = std::min({1.0f, inBeep / ramp, (t.ev.durS - inBeep) / ramp});
                    const float f =
                        (idx % 2 == 1 && t.ev.freqAltHz > 0) ? t.ev.freqAltHz : t.ev.freqHz;
                    t.phase = fracf(t.phase + f * kDt);
                    mix += t.ev.gain01 * env * lut(sinTab_, t.phase);
                }
                t.tS += kDt;
            }

            // ---- S2 voice callouts (after the sim fade like the alert tones)
            mix += nextVoiceSample();

            // ---- A8: the radio, which fades and waits with the sim voices
            const bool radioOn = radio_.playing && !radioHeld_;
            if (radioOn) mix += radioSample() * radioGain_ * simGain_;

            // ---- UI click (ignores the pause fade; still follows master volume)
            float click = 0;
            if (clickT_ < 0.03f) {
                click = 0.25f * std::exp(-clickT_ / 0.006f) * noise;
                clickT_ += kDt;
            }

            // ---- master volume and a smooth limiter: clamp, then 1.5x - 0.5x^3 (peak exactly 1)
            float y = (mix + click) * master_;
            if (radioOn || voicePlaying_) y = fullKnee(y);  // A8
            y = clampf(y, -1.0f, 1.0f);
            y = 1.5f * y - 0.5f * y * y * y;
            out[done + s] = y;
        }
        done += len;
    }
}

void AudioSynth::startVoice(std::uint8_t clip, std::uint8_t priority, float gain) {
    const VoiceBank* bank = bank_.load();
    if (!bank || clip >= kVoiceClipCount || !bank->has(static_cast<VoiceClip>(clip))) return;
    if (voicePlaying_ && priority <= voicePriority_) {
        // Wait behind the current clip; a full queue drops the lowest-priority entry.
        if (voiceQueued_ < kVoiceQueue) {
            voiceQueue_[voiceQueued_++] = {clip, priority, gain};
        } else {
            int low = 0;
            for (int i = 1; i < kVoiceQueue; ++i)
                if (voiceQueue_[i].priority < voiceQueue_[low].priority) low = i;
            if (voiceQueue_[low].priority < priority) voiceQueue_[low] = {clip, priority, gain};
        }
        return;
    }
    voicePlaying_ = true;  // idle, or a higher priority interrupts at once
    voiceClip_ = clip;
    voicePriority_ = priority;
    voiceGain_ = gain;
    voicePos_ = 0;
}

float AudioSynth::nextVoiceSample() {
    if (!voicePlaying_) return 0.0f;
    const VoiceBank* bank = bank_.load();
    if (!bank) {
        voicePlaying_ = false;
        return 0.0f;
    }
    const std::vector<std::int16_t>& c = bank->clip(static_cast<VoiceClip>(voiceClip_));
    if (voicePos_ >= c.size()) {
        voicePlaying_ = false;
        // Next: the highest priority waiting, oldest first among equals.
        if (voiceQueued_ > 0) {
            int best = 0;
            for (int i = 1; i < voiceQueued_; ++i)
                if (voiceQueue_[i].priority > voiceQueue_[best].priority) best = i;
            const QueuedVoice q = voiceQueue_[best];
            for (int i = best; i + 1 < voiceQueued_; ++i) voiceQueue_[i] = voiceQueue_[i + 1];
            --voiceQueued_;
            startVoice(q.clip, q.priority, q.gain);
        }
        return 0.0f;
    }
    return voiceGain_ * static_cast<float>(c[voicePos_++]) / 32768.0f;
}

// ---- A8: the radio channel ----------------------------------------------------------------------

void AudioSynth::startRadio() {
    const unsigned tail = speechTail_.load(std::memory_order_relaxed);
    if (tail == speechHead_.load(std::memory_order_acquire)) return;
    const RadioSpeech& speech = speechRing_[tail % kSpeechRing];
    const RadioBank* bank = radioBank_.load();
    bool alert = voicePlaying_;
    for (const ToneSlot& t : tones_) alert |= t.active;
    // The whole speech is checked here, so that no word of it can point outside the bank.
    if (!alert && bank && radioSpeechSamples(speech, *bank) > 0) {
        radio_.playing = true;
        radio_.cutting = false;
        radio_.bank = bank;
        radio_.speech = speech;
        radio_.word = 0;
        radio_.fade = 1.0f;
        radio_.high.z1 = radio_.high.z2 = radio_.low.z1 = radio_.low.z2 = 0;
        enterRadio(RadioStage::Key, kRadioClickSamples);
    }
    speechTail_.store(tail + 1, std::memory_order_release);
}

void AudioSynth::cutRadio() {
    if (!radio_.playing) return;
    radio_.cutting = true;
    if (radioHeld_) radio_.playing = false;  // silent already, and it would not fade while held
}

void AudioSynth::enterRadio(RadioStage stage, int samples) {
    radio_.stage = stage;
    radio_.left = samples;
    radio_.pos = 0;
    if (stage == RadioStage::Key || stage == RadioStage::Squelch) radio_.click = kRadioClick;
}

// The stage after the one that has run out.
void AudioSynth::nextRadioStage() {
    RadioChannel& r = radio_;
    const auto word = [&] { return r.speech.words[static_cast<std::size_t>(r.word)]; };
    const auto speak = [&] {
        r.clip = r.bank->clip(word().voice, word().clip);
        enterRadio(RadioStage::Word, radioClipSamples(r.clip.samples));
    };
    switch (r.stage) {
    case RadioStage::Key: enterRadio(RadioStage::Lead, kRadioHissSamples); break;
    case RadioStage::Lead:
    case RadioStage::Gap: speak(); break;
    case RadioStage::Word:
        if (++r.word >= r.speech.count || word().gap == RadioGap::Over)
            enterRadio(RadioStage::Tail, kRadioHissSamples);
        else
            enterRadio(RadioStage::Gap, radioGapSamples(word().gap));
        break;
    case RadioStage::Tail: enterRadio(RadioStage::Squelch, kRadioClickSamples); break;
    case RadioStage::Squelch:
        if (r.word >= r.speech.count)
            r.playing = false;
        else
            enterRadio(RadioStage::Pause, kRadioOverSamples);
        break;
    case RadioStage::Pause: enterRadio(RadioStage::Key, kRadioClickSamples); break;
    }
}

float AudioSynth::radioSample() {
    RadioChannel& r = radio_;
    if (radioBank_.load(std::memory_order_relaxed) != r.bank) {  // taken away: nothing to read
        r.playing = false;
        return 0.0f;
    }
    float x = 0;
    if (r.stage != RadioStage::Pause) {
        radioRng_ ^= radioRng_ << 13;
        radioRng_ ^= radioRng_ >> 17;
        radioRng_ ^= radioRng_ << 5;
        const float noise =
            static_cast<float>(static_cast<std::int32_t>(radioRng_)) * (1.0f / 2147483648.0f);
        x = kRadioHiss * noise;
        if (r.stage == RadioStage::Key || r.stage == RadioStage::Squelch) {
            x += r.click * noise;
            r.click *= kRadioClickDecay;
        } else if (r.stage == RadioStage::Word) {
            // 8 kHz to the output rate on a straight line between samples, to silence at the end.
            const std::int64_t at = static_cast<std::int64_t>(r.pos) * kRadioRateHz;
            const int i = static_cast<int>(at / kSampleRateHz);
            const float frac = static_cast<float>(at % kSampleRateHz) * kDt;
            const float a = muLawToS16(r.clip.data[i]);
            const float b = i + 1 < r.clip.samples ? muLawToS16(r.clip.data[i + 1]) : 0.0f;
            x += (a + (b - a) * frac) / 32768.0f;
        }
    }
    float y = r.low.next(r.high.next(x));
    // In the pause the filters ring out; then they are cleared, before they get denormal.
    if (r.stage == RadioStage::Pause && r.pos >= kRadioWordSamples) {
        r.high.z1 = r.high.z2 = r.low.z1 = r.low.z2 = 0;
        y = 0;
    }
    ++r.pos;
    --r.left;
    while (r.playing && r.left <= 0) nextRadioStage();
    if (r.cutting) {
        r.fade -= kRadioCutStep;
        if (r.fade <= 0.0f) r.playing = false;
        y *= std::max(r.fade, 0.0f);
    }
    return y;
}

void AudioSynth::renderS16(std::int16_t* out, int n) {
    constexpr int kBlock = 256;
    float buf[kBlock];
    int done = 0;
    while (done < n) {
        const int len = std::min(kBlock, n - done);
        render(buf, len);
        for (int i = 0; i < len; ++i)
            out[done + i] =
                static_cast<std::int16_t>(std::lrintf(clampf(buf[i], -1.0f, 1.0f) * 32767.0f));
        done += len;
    }
}

bool writeWavMono16(const char* path, const std::int16_t* samples, int count, int rateHz) {
    std::FILE* f = std::fopen(path, "wb");
    if (!f) return false;
    auto u32 = [&](std::uint32_t v) {
        const unsigned char b[4] = {
            static_cast<unsigned char>(v), static_cast<unsigned char>(v >> 8),
            static_cast<unsigned char>(v >> 16), static_cast<unsigned char>(v >> 24)};
        std::fwrite(b, 1, 4, f);
    };
    auto u16 = [&](std::uint16_t v) {
        const unsigned char b[2] = {static_cast<unsigned char>(v),
                                    static_cast<unsigned char>(v >> 8)};
        std::fwrite(b, 1, 2, f);
    };
    const std::uint32_t dataBytes = static_cast<std::uint32_t>(count) * 2u;
    std::fwrite("RIFF", 1, 4, f);
    u32(36u + dataBytes);
    std::fwrite("WAVEfmt ", 1, 8, f);
    u32(16);
    u16(1);
    u16(1);
    u32(static_cast<std::uint32_t>(rateHz));
    u32(static_cast<std::uint32_t>(rateHz) * 2u);
    u16(2);
    u16(16);
    std::fwrite("data", 1, 4, f);
    u32(dataBytes);
    for (int i = 0; i < count; ++i) u16(static_cast<std::uint16_t>(samples[i]));
    return std::fclose(f) == 0;
}

}  // namespace fsim::audio

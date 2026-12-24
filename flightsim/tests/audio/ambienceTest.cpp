// S3 ground and weather sounds: offline renders, no audio device needed.
#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <limits>
#include <string>
#include <vector>

#include "audio/AudioControl.h"
#include "audio/AudioSynth.h"
#include "core/Units.h"

using namespace fsim;
using namespace fsim::audio;

namespace {

using Buf = std::vector<float>;

Buf renderSamples(AudioSynth& syn, size_t n) {
    Buf v(n);
    syn.render(v.data(), static_cast<int>(n));
    return v;
}
Buf renderSec(AudioSynth& syn, float sec) {
    return renderSamples(syn, static_cast<size_t>(sec * kSampleRateHz));
}
// The steady sound of `p`.
Buf steady(const AudioParams& p, float sec) {
    AudioSynth syn;
    syn.setParams(p);
    syn.snapToParams();
    return renderSec(syn, sec);
}

float rms(const Buf& v, size_t from = 0, size_t to = 0) {
    if (to == 0 || to > v.size()) to = v.size();
    double a = 0;
    for (size_t i = from; i < to; ++i) a += static_cast<double>(v[i]) * v[i];
    return static_cast<float>(std::sqrt(a / static_cast<double>(to - from)));
}
float peakAbs(const Buf& v) {
    float p = 0;
    for (float x : v) p = std::fmax(p, std::fabs(x));
    return p;
}
float maxStep(const Buf& v) {
    float m = 0;
    for (size_t i = 1; i < v.size(); ++i) m = std::fmax(m, std::fabs(v[i] - v[i - 1]));
    return m;
}
// What `with` adds to `without`: two synths with the same noise, sample by sample.
Buf added(const AudioParams& without, const AudioParams& with, float sec = 2.0f) {
    const Buf a = steady(without, sec);
    Buf b = steady(with, sec);
    for (size_t i = 0; i < b.size(); ++i) b[i] -= a[i];
    return b;
}

// RMS above about 300 Hz, what the handheld's small speaker plays (two-pole high-pass).
float speakerRms(Buf v) {
    const float a = static_cast<float>(std::exp(-kTwoPi * 300.0 / kSampleRateHz));
    for (int pass = 0; pass < 2; ++pass) {
        float prevIn = 0, y = 0;
        for (float& x : v) {
            y = a * (y + x - prevIn);
            prevIn = x;
            x = y;
        }
    }
    return rms(v);
}

// Spectral centroid from the power spectrum, averaged over 4096-sample Hann windows.
float centroidHz(const Buf& v) {
    constexpr size_t kN = 4096;
    double num = 0, den = 0;
    std::vector<std::complex<double>> x(kN);
    for (size_t at = 0; at + kN <= v.size(); at += kN) {
        for (size_t i = 0; i < kN; ++i) {
            const double hann = 0.5 - 0.5 * std::cos(kTwoPi * static_cast<double>(i) / (kN - 1));
            x[i] = v[at + i] * hann;
        }
        for (size_t i = 1, j = 0; i < kN; ++i) {  // bit reversal, then radix-2 butterflies
            size_t bit = kN >> 1;
            for (; j & bit; bit >>= 1) j ^= bit;
            j ^= bit;
            if (i < j) std::swap(x[i], x[j]);
        }
        for (size_t len = 2; len <= kN; len <<= 1) {
            const std::complex<double> w = std::polar(1.0, -kTwoPi / static_cast<double>(len));
            for (size_t i = 0; i < kN; i += len) {
                std::complex<double> wk = 1.0;
                for (size_t k = 0; k < len / 2; ++k, wk *= w) {
                    const auto a = x[i + k], b = x[i + k + len / 2] * wk;
                    x[i + k] = a + b;
                    x[i + k + len / 2] = a - b;
                }
            }
        }
        for (size_t i = 1; i < kN / 2; ++i) {
            const double p = std::norm(x[i]);
            num += p * static_cast<double>(i) * kSampleRateHz / kN;
            den += p;
        }
    }
    return den > 0 ? static_cast<float>(num / den) : 0.0f;
}

// Magnitude of one frequency in a series sampled at rateHz (mean removed).
double toneMag(const std::vector<double>& v, double freqHz, double rateHz) {
    double mean = 0;
    for (double x : v) mean += x;
    mean /= static_cast<double>(v.size());
    std::complex<double> sum = 0;
    const std::complex<double> w = std::polar(1.0, -kTwoPi * freqHz / rateHz);
    std::complex<double> ph = 1.0;
    for (double x : v) {
        sum += (x - mean) * ph;
        ph *= w;
    }
    return std::abs(sum);
}

// RMS of consecutive blocks.
std::vector<double> envelope(const Buf& v, size_t block) {
    std::vector<double> e;
    for (size_t i = 0; i + block <= v.size(); i += block) e.push_back(rms(v, i, i + block));
    return e;
}
// Standard deviation over mean of the lowest keep01 of the values.
double spread(std::vector<double> e, double keep01) {
    std::sort(e.begin(), e.end());
    e.resize(static_cast<size_t>(static_cast<double>(e.size()) * keep01));
    double mean = 0, var = 0;
    for (double x : e) mean += x;
    mean /= static_cast<double>(e.size());
    for (double x : e) var += (x - mean) * (x - mean);
    return std::sqrt(var / static_cast<double>(e.size())) / mean;
}

AudioParams rolling(float gsKt, bool soft) {
    AudioParams p;
    p.rollGsKt = gsKt;
    p.rollSoft = soft;
    return p;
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
AudioParams jets(int count, float n1Pct, bool reverse) {
    AudioParams p;
    p.engineKind = EngineKind::Jet;
    p.engineCount = count;
    for (int i = 0; i < count; ++i) {
        p.engRunning[i] = true;
        p.engN1Pct[i] = n1Pct;
        p.engThrottleNorm[i] = 0.7f;
        p.engReverse[i] = reverse;
    }
    return p;
}
AudioParams raining(float rain01, float iasKt) {
    AudioParams p;
    p.rain01 = rain01;
    p.iasKt = iasKt;
    return p;
}

// Every ground and weather voice at once (reverse needs the engines of `base`).
AudioParams allAmbient(AudioParams base) {
    base.rollGsKt = 120;
    base.rollSoft = true;
    base.brakeSqueal01 = 1;
    base.dragNoise01 = 1.25f;
    for (bool& r : base.engReverse) r = true;
    base.rain01 = 1;
    return base;
}

}  // namespace

TEST_CASE("ambience: silent with nothing on, and again after lift-off") {
    for (float x : steady(AudioParams(), 1.0f)) REQUIRE(x == 0.0f);
    for (float x : steady(rolling(0.4f, false), 0.5f)) REQUIRE(x == 0.0f);
    for (bool soft : {false, true}) {
        AudioSynth syn;
        syn.setParams(rolling(70, soft));
        syn.snapToParams();
        CHECK(rms(renderSec(syn, 1.0f)) > 0.02f);
        syn.setParams(rolling(0, soft));
        renderSec(syn, 0.1f);
        CHECK(peakAbs(renderSec(syn, 1.0f)) < 1e-4f);
    }
}

TEST_CASE("ambience: the control gives no rolling when airborne or crashed") {
    AircraftState s;
    s.valid = true;
    s.gsKt = 60;
    AudioControl ctl;
    AudioParams params;
    std::vector<AudioEvent> ev;
    AudioFrameInput in;
    in.state = &s;
    in.groundSoft = true;
    auto step = [&] {
        s.simTimeS += 1.0 / 60.0;
        ctl.update(in, params, ev);
    };
    step();
    CHECK(params.rollGsKt == 0.0f);
    s.wowAny = true;
    step();
    CHECK(params.rollGsKt == doctest::Approx(60.0f));
    CHECK(params.rollSoft);
    in.paused = true;  // set while paused too: the synth fades everything
    in.rain01 = 2.0f;
    step();
    CHECK(params.rollGsKt == doctest::Approx(60.0f));
    CHECK(params.rain01 == 1.0f);
    s.gsKt = std::numeric_limits<float>::quiet_NaN();
    in.rain01 = s.gsKt;
    step();
    CHECK(params.rollGsKt == 0.0f);
    CHECK(params.rain01 == 0.0f);
    s.gsKt = 60;
    s.crashed = true;
    step();
    CHECK(params.rollGsKt == 0.0f);
}

TEST_CASE("ambience: rolling is louder with speed") {
    for (bool soft : {false, true}) {
        float prev = 0;
        for (float gsKt : {10.0f, 40.0f, 80.0f, 120.0f}) {
            const float r = rms(steady(rolling(gsKt, soft), 4.0f));
            CHECK(r > prev);
            prev = r;
        }
    }
}

TEST_CASE("ambience: grass is louder than pavement and rougher") {
    for (float gsKt : {20.0f, 40.0f, 80.0f}) {
        const Buf hard = steady(rolling(gsKt, false), 8.0f);
        const Buf soft = steady(rolling(gsKt, true), 8.0f);
        CHECK(rms(soft) > 1.3f * rms(hard));
        // 20 ms envelope; the loudest quarter is left out so that the joint thumps on pavement
        // do not count as unevenness.
        const size_t block = kSampleRateHz / 50;
        const double h = spread(envelope(hard, block), 0.75);
        const double g = spread(envelope(soft, block), 0.75);
        MESSAGE("20 ms envelope spread at ", gsKt, " kt: pavement ", h, ", grass ", g);
        CHECK(g > 1.25 * h);
    }
}

TEST_CASE("ambience: joints thump once per 25 ft slab on pavement, not on grass") {
    const float gsKt = 60;
    const double jointsPerS = ktToMps(gsKt) / 7.6;
    // Line strength of the joint rate in the envelope of the sound below about 150 Hz, against the
    // median of the other rates.
    auto line = [&](bool soft) {
        Buf v = steady(rolling(gsKt, soft), 20.0f);
        float a = 0, b = 0;
        for (float& x : v) {
            a += 0.04f * (x - a);
            b += 0.04f * (a - b);
            x = b;
        }
        const size_t block = kSampleRateHz / 200;
        const std::vector<double> e = envelope(v, block);
        const double rateHz = static_cast<double>(kSampleRateHz) / block;
        std::vector<double> others;
        for (double f = 1.0; f < 12.0; f += 0.1) others.push_back(toneMag(e, f, rateHz));
        std::sort(others.begin(), others.end());
        double best = 0, bestHz = 0;
        for (double f = jointsPerS - 0.3; f <= jointsPerS + 0.3; f += 0.01) {
            const double m = toneMag(e, f, rateHz);
            if (m > best) {
                best = m;
                bestHz = f;
            }
        }
        return std::make_pair(best / others[others.size() / 2], bestHz);
    };
    const auto hard = line(false), soft = line(true);
    MESSAGE("joint line: pavement ", hard.first, " at ", hard.second, " Hz (expected ", jointsPerS,
            "), grass ", soft.first);
    CHECK(hard.first > 8.0);
    CHECK(std::fabs(hard.second - jointsPerS) < 0.05);
    CHECK(soft.first < 4.0);
}

TEST_CASE("ambience: no click when a voice starts, stops or changes surface") {
    const AudioParams quiet;
    AudioParams squeal;
    squeal.brakeSqueal01 = 1;
    AudioParams clean;
    clean.iasKt = 140;
    AudioParams dirty = clean;
    dirty.dragNoise01 = 1.25f;
    struct Switch {
        const char* name;
        AudioParams a, b;
    };
    const std::vector<Switch> switches = {
        {"pavement", quiet, rolling(80, false)},
        {"grass", quiet, rolling(80, true)},
        {"pavement-grass", rolling(80, false), rolling(80, true)},
        {"squeal", quiet, squeal},
        {"drag", clean, dirty},
        {"reverse", jets(2, 80, false), jets(2, 80, true)},
        {"rain", quiet, raining(1, 0)},
    };
    for (const Switch& sw : switches) {
        const float limit =
            1.1f * std::max(maxStep(steady(sw.a, 2.0f)), maxStep(steady(sw.b, 2.0f)));
        for (bool back : {false, true}) {
            for (int phase = 0; phase < 5; ++phase) {
                AudioSynth syn;
                syn.setParams(back ? sw.b : sw.a);
                syn.snapToParams();
                Buf v = renderSamples(syn, kSampleRateHz / 2 + 1777 * static_cast<size_t>(phase));
                v.erase(v.begin(), v.end() - 1);  // keep the step across the switch
                syn.setParams(back ? sw.a : sw.b);
                const Buf w = renderSec(syn, 0.030f);
                v.insert(v.end(), w.begin(), w.end());
                INFO(sw.name, back ? " back" : "", " phase ", phase);
                CHECK(maxStep(v) <= limit);
            }
        }
    }
}

TEST_CASE("ambience: the brakes squeal only when braking hard on pavement below 30 kt") {
    AircraftState s;
    s.valid = true;
    s.wowAny = true;
    s.brakeLeftNorm = 1;
    AudioFrameInput in;
    in.state = &s;
    auto squealAt = [&](float gsKt) {
        AudioControl ctl;
        AudioParams params;
        std::vector<AudioEvent> ev;
        s.gsKt = gsKt;
        ctl.update(in, params, ev);
        return params.brakeSqueal01;
    };
    CHECK(squealAt(35) == 0.0f);
    CHECK(squealAt(30) == 0.0f);
    CHECK(squealAt(26) == doctest::Approx(0.5f));
    CHECK(squealAt(22) == doctest::Approx(1.0f));
    CHECK(squealAt(10) == doctest::Approx(1.0f));
    CHECK(squealAt(2) == 0.0f);
    CHECK(squealAt(0) == 0.0f);
    s.brakeLeftNorm = 0;
    s.brakeRightNorm = 0.8f;  // either pedal
    CHECK(squealAt(10) == doctest::Approx(0.5f));
    s.brakeRightNorm = 0.5f;  // light braking
    CHECK(squealAt(10) == 0.0f);
    s.brakeRightNorm = 1;
    in.groundSoft = true;
    CHECK(squealAt(10) == 0.0f);
    in.groundSoft = false;
    s.wowAny = false;
    CHECK(squealAt(10) == 0.0f);

    for (float gsKt : {3.0f, 15.0f, 29.0f}) {
        AudioParams without = rolling(gsKt, false), with = without;
        with.brakeSqueal01 = 1;
        const Buf v = added(without, with, 1.0f);
        const size_t block = kSampleRateHz / 1000;
        CHECK(rms(v) > 0.01f);
        const float hz = centroidHz(v);
        CHECK(hz > 1500.0f);
        CHECK(hz < 2500.0f);  // the second harmonic lifts the centroid above the pitch
        // The pitch itself: the strongest frequency from 1 to 3 kHz.
        std::vector<double> x(v.begin(), v.begin() + 100 * block);
        double best = 0, bestHz = 0;
        for (double f = 1000; f <= 3000; f += 5) {
            const double m = toneMag(x, f, kSampleRateHz);
            if (m > best) {
                best = m;
                bestHz = f;
            }
        }
        CHECK(bestHz >= 1470);
        CHECK(bestHz <= 2150);
    }
}

TEST_CASE("ambience: gear, flaps and speed brakes make wind noise, with the speed squared") {
    AircraftState s;
    s.valid = true;
    s.gearRetractable = true;
    s.gearPosNorm = 0;
    s.iasKt = 140;
    auto paramsOf = [&] {
        AudioControl ctl;
        AudioParams params;
        std::vector<AudioEvent> ev;
        AudioFrameInput in;
        in.state = &s;
        ctl.update(in, params, ev);
        params.engineCount = 0;  // wind only
        return params;
    };
    auto level = [&] { return rms(steady(paramsOf(), 2.0f)); };
    const float clean = level();
    s.gearPosNorm = 1;
    const float gear = level();
    CHECK(gear > 1.05f * clean);
    s.flapPosNorm = 1;
    const float flaps = level();
    CHECK(flaps > 1.05f * gear);
    s.speedbrakePosNorm = 1;
    CHECK(level() > 1.05f * flaps);
    CHECK(paramsOf().dragNoise01 == doctest::Approx(1.25f));

    s.flapPosNorm = s.speedbrakePosNorm = 0;
    s.gearRetractable = false;  // a fixed gear is in the wind sound already
    CHECK(paramsOf().dragNoise01 == 0.0f);

    auto noiseAt = [](float iasKt) {
        AudioParams without;
        without.iasKt = iasKt;
        AudioParams with = without;
        with.dragNoise01 = 0.85f;
        return rms(added(without, with, 4.0f));
    };
    const float ratio = noiseAt(140) / noiseAt(70);
    CHECK(ratio > 3.5f);
    CHECK(ratio < 4.3f);
}

TEST_CASE("ambience: reverse thrust is louder and deeper than the same N1 without it") {
    for (float n1Pct : {50.0f, 85.0f}) {
        const Buf fwd = steady(jets(2, n1Pct, false), 2.0f);
        const Buf rev = steady(jets(2, n1Pct, true), 2.0f);
        MESSAGE("reverse at N1 ", n1Pct, ": RMS x ", rms(rev) / rms(fwd), ", centroid x ",
                centroidHz(rev) / centroidHz(fwd));
        CHECK(rms(rev) > 1.1f * rms(fwd));
        CHECK(centroidHz(rev) < 0.8f * centroidHz(fwd));
    }
    // Nothing for pistons.
    AudioParams p = piston(2000, 0.5f), r = p;
    r.engReverse[0] = true;
    for (float x : added(p, r, 0.5f)) REQUIRE(x == 0.0f);
}

TEST_CASE("ambience: rain grows with strength and speed, and is heard when parked") {
    for (float x : steady(raining(0, 0), 0.5f)) REQUIRE(x == 0.0f);
    float prev = 0;
    for (float rain01 : {0.33f, 0.66f, 1.0f}) {
        const float r = rms(steady(raining(rain01, 0), 4.0f));
        CHECK(r > prev);
        prev = r;
    }
    CHECK(rms(steady(raining(0.33f, 0), 2.0f)) > 0.005f);
    prev = 0;
    for (float iasKt : {0.0f, 60.0f, 120.0f}) {
        const float r = rms(added(raining(0, iasKt), raining(0.66f, iasKt), 4.0f));
        CHECK(r > prev);
        prev = r;
    }
}

TEST_CASE("ambience: the new voices stay under the engine and far under the alerts") {
    const float engine = rms(steady(piston(2400, 1.0f), 2.0f));

    const float roll = rms(steady(rolling(120, true), 2.0f));
    AudioParams slow = rolling(15, false), squeal = slow;
    squeal.brakeSqueal01 = 1;
    const float brakes = rms(added(slow, squeal));
    AudioParams clean;
    clean.iasKt = 140;
    AudioParams dirty = clean;
    dirty.dragNoise01 = 0.85f;  // a jet with the gear down and full flaps
    const float drag = rms(added(clean, dirty));
    const float rain = rms(added(raining(0, 120), raining(1, 120)));
    const float reverse = rms(added(jets(2, 80, false), jets(2, 80, true)));

    AudioParams all = dirty;
    all.rollGsKt = 120;
    all.rollSoft = true;
    all.brakeSqueal01 = 1;
    all.rain01 = 1;
    AudioParams none = clean;
    const float together = rms(added(none, all));

    AudioSynth syn;
    syn.setParams(AudioParams());
    syn.snapToParams();
    const AudioEvent tone = AudioControl::minimumsTone();
    syn.post(tone);
    const Buf beeps = renderSec(syn, 0.7f);
    const float alert = rms(beeps, 0, static_cast<size_t>(tone.durS * kSampleRateHz));

    std::printf("[ambience] RMS: C172 full power %.3f, minimums tone %.3f\n", engine, alert);
    std::printf("[ambience] RMS: rolling 120 kt grass %.3f, squeal %.3f, drag %.3f, rain %.3f, "
                "together %.3f, reverse (2 jets N1 80) %.3f\n",
                roll, brakes, drag, rain, together, reverse);
    CHECK(roll < engine);
    CHECK(brakes < engine);
    CHECK(drag < engine);
    CHECK(rain < engine);
    CHECK(together <= 0.5f * alert);
    // Reverse is the loudest of them, and still below the alert.
    for (float other : {roll, brakes, drag, rain}) CHECK(reverse > other);
    CHECK(reverse <= 0.5f * alert);

    // On the small speaker the touchdown must be heard: pavement over the wind of the same speed,
    // and grass over pavement.
    AudioParams wind;
    wind.iasKt = 60;
    const float windHigh = speakerRms(steady(wind, 4.0f));
    const float pavementHigh = speakerRms(steady(rolling(60, false), 4.0f));
    const float grassHigh = speakerRms(steady(rolling(60, true), 4.0f));
    std::printf("[ambience] RMS above 300 Hz at 60 kt: wind %.4f, pavement %.4f, grass %.4f\n",
                windHigh, pavementHigh, grassHigh);
    CHECK(pavementHigh >= 1.3f * windHigh);
    CHECK(grassHigh >= 1.3f * pavementHigh);

    // At taxi and landing speeds on pavement the rumble is there, well under the engine.
    for (float gsKt : {30.0f, 60.0f}) {
        const float r = rms(steady(rolling(gsKt, false), 2.0f));
        CHECK(r > 0.1f * engine);
        CHECK(r < 0.6f * engine);
    }
}

TEST_CASE("ambience: a sustained roll-out in reverse stays off the limiter") {
    // A 737: both engines in reverse at N1 85, 130 kt, everything out, heavy rain.
    AudioParams p = jets(2, 85, true);
    p.iasKt = 130;
    p.rollGsKt = 130;
    p.dragNoise01 = 1.25f;
    p.rain01 = 1;
    for (bool soft : {false, true}) {
        p.rollSoft = soft;
        float peak = 0;
        for (size_t phase = 0; phase < 5; ++phase) {
            AudioSynth syn;
            syn.setParams(p);
            syn.snapToParams();
            renderSamples(syn, 1 + 4999 * phase);
            peak = std::max(peak, peakAbs(renderSec(syn, 10.0f)));
        }
        std::printf("[ambience] peak of the roll-out on %s: %.3f\n", soft ? "grass" : "pavement",
                    peak);
        CHECK(peak < 0.98f);
    }
}

TEST_CASE("ambience: the touchdown thump clips hardly more with the new voices") {
    // At the touchdown: engines near idle, no reverse yet, speed brakes out, heavy rain. The
    // thump alone already reaches the limiter, so compare with the same scene without them.
    AudioParams without = jets(2, 35, false);
    without.iasKt = 130;
    AudioParams with = without;
    with.rollGsKt = 130;
    with.dragNoise01 = 1.25f;
    with.rain01 = 1;
    auto clippedPct = [](const AudioParams& q) {
        size_t over = 0, total = 0;
        for (size_t phase = 0; phase < 40; ++phase) {
            AudioSynth syn;
            syn.setParams(q);
            syn.snapToParams();
            renderSamples(syn, kSampleRateHz / 2 + 997 * phase);
            AudioEvent td;
            td.type = AudioEventType::Touchdown;
            td.intensity01 = 0.6f;  // a firm 1.2 m/s
            syn.post(td);
            for (float x : renderSec(syn, 0.5f)) {
                over += std::fabs(x) >= 0.98f;
                ++total;
            }
        }
        return 100.0 * static_cast<double>(over) / static_cast<double>(total);
    };
    for (bool soft : {false, true}) {
        with.rollSoft = soft;
        const double a = clippedPct(without), b = clippedPct(with);
        std::printf("[ambience] samples >= 0.98 after the thump on %s: %.4f %% (without the new "
                    "voices %.4f %%)\n",
                    soft ? "grass" : "pavement", b, a);
        CHECK(b - a <= 0.15);
    }
}

TEST_CASE("ambience: absurd input stays finite, without denormals, and dies away") {
    AudioParams p = allAmbient(jets(4, 100, true));
    p.iasKt = 350;
    p.gearMoving = p.flapsMoving = p.stallHorn = true;
    const float inf = std::numeric_limits<float>::infinity();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    AudioParams bad = p;
    bad.rollGsKt = 1e30f;
    bad.brakeSqueal01 = 1e30f;
    bad.dragNoise01 = 1e30f;
    bad.rain01 = 1e30f;
    AudioParams worse = p;
    worse.rollGsKt = inf;
    worse.brakeSqueal01 = nan;
    worse.dragNoise01 = -inf;
    worse.rain01 = nan;
    worse.iasKt = nan;
    worse.engN1Pct[0] = inf;
    AudioParams negative = p;
    negative.rollGsKt = negative.brakeSqueal01 = negative.dragNoise01 = negative.rain01 = -5;
    AudioSynth syn;
    for (const AudioParams& q : {p, bad, worse, negative, p}) {
        syn.setParams(q);
        for (float x : renderSec(syn, 0.7f)) {
            REQUIRE(std::isfinite(x));
            REQUIRE(std::fabs(x) <= 1.0f);
            REQUIRE(std::fpclassify(x) != FP_SUBNORMAL);
        }
    }
    syn.setParams(AudioParams());
    for (float x : renderSec(syn, 5.0f)) REQUIRE(std::fpclassify(x) != FP_SUBNORMAL);
    for (float x : renderSec(syn, 0.5f)) REQUIRE(x == 0.0f);
}

TEST_CASE("ambience: pause silences the ground and the weather") {
    AudioParams p = allAmbient(AudioParams());
    p.iasKt = 140;
    AudioSynth syn;
    syn.setParams(p);
    syn.snapToParams();
    CHECK(rms(renderSec(syn, 0.3f)) > 0.05f);
    p.paused = true;
    syn.setParams(p);
    renderSec(syn, 0.5f);
    for (float x : renderSec(syn, 0.5f)) REQUIRE(x == 0.0f);
}

TEST_CASE("ambience: landing WAVs (only when FSIM_LANDING_WAV is set)") {
    const char* prefix = std::getenv("FSIM_LANDING_WAV");
    if (!prefix) return;
    constexpr int kFps = 60;
    constexpr int kSeconds = 20;
    // Straight lines between (time s, value) points.
    auto curve = [](float tS, std::initializer_list<std::pair<float, float>> pts) {
        std::pair<float, float> prev = *pts.begin();
        for (const auto& pt : pts) {
            if (tS <= pt.first) {
                if (pt.first <= prev.first) return pt.second;
                return prev.second +
                       (pt.second - prev.second) * (tS - prev.first) / (pt.first - prev.first);
            }
            prev = pt;
        }
        return prev.second;
    };
    // `fly` fills the state for the time tS.
    auto write = [&](const char* name, const AircraftProfile& prof, bool soft, float rain01,
                     const std::function<void(float, AircraftState&)>& fly) {
        AudioSynth syn;
        AudioControl ctl;
        AudioParams params;
        std::vector<AudioEvent> ev;
        std::vector<std::int16_t> pcm, buf;
        for (int f = 0; f < kSeconds * kFps; ++f) {
            const float tS = static_cast<float>(f) / kFps;
            AircraftState s;
            s.valid = true;
            s.simTimeS = tS;
            fly(tS, s);
            AudioFrameInput in;
            in.state = &s;
            in.profile = &prof;
            in.groundSoft = soft;
            in.rain01 = rain01;
            in.volumePct = 100;
            ev.clear();
            ctl.update(in, params, ev);
            syn.setParams(params);
            for (const AudioEvent& e : ev) syn.post(e);
            if (f == 0) syn.snapToParams();
            const long from = static_cast<long>(f) * kSampleRateHz / kFps;
            const long to = static_cast<long>(f + 1) * kSampleRateHz / kFps;
            buf.resize(static_cast<size_t>(to - from));
            syn.renderS16(buf.data(), static_cast<int>(buf.size()));
            pcm.insert(pcm.end(), buf.begin(), buf.end());
        }
        CHECK(pcm.size() == static_cast<size_t>(kSeconds) * kSampleRateHz);
        const std::string path = std::string(prefix) + name;
        CHECK(
            writeWavMono16(path.c_str(), pcm.data(), static_cast<int>(pcm.size()), kSampleRateHz));
    };

    // C172: final at 65 kt with full flaps, touchdown at 3 s at 1 m/s, light braking to 30 kt,
    // then hard, stopped at 16 s.
    auto c172 = [&](float tS, AircraftState& s) {
        s.engineCount = 1;
        s.engines[0].running = true;
        s.engines[0].rpm = curve(tS, {{2.5f, 900}, {4, 700}});
        s.flapPosNorm = 1;
        s.wowAny = tS >= 3;
        s.velDownMps = s.wowAny ? 0.0f : 1.0f;
        s.gsKt = curve(tS, {{0, 65}, {3, 61}, {9, 30}, {16, 0}});
        s.iasKt = s.gsKt;
        if (s.wowAny) s.brakeLeftNorm = s.brakeRightNorm = s.gsKt > 30 ? 0.3f : 0.9f;
    };
    AircraftProfile piston172;
    write("_c172_pavement.wav", piston172, false, 0, c172);
    write("_c172_grass.wav", piston172, true, 0, c172);

    // 737 in moderate rain: touchdown at 3 s at 130 kt, speed brakes, reverse with N1 up to 80
    // until 60 kt, brakes, about 40 kt at the end.
    AircraftProfile jet;
    jet.category = AircraftCategory::Jet;
    write("_b737_rain.wav", jet, false, 0.66f, [&](float tS, AircraftState& s) {
        s.engineCount = 2;
        s.gearRetractable = true;
        s.gearPosNorm = 1;
        s.flapPosNorm = 1;
        s.wowAny = tS >= 3;
        s.velDownMps = s.wowAny ? 0.0f : 1.2f;
        s.gsKt = curve(tS, {{0, 134}, {3, 130}, {14, 60}, {20, 40}});
        s.iasKt = s.gsKt;
        s.speedbrakePosNorm = curve(tS, {{3, 0}, {3.5f, 1}});
        for (int i = 0; i < 2; ++i) {
            s.engines[i].running = true;
            s.engines[i].n1Pct =
                curve(tS, {{2.5f, 40}, {3.5f, 25}, {4, 25}, {6.5f, 80}, {14, 80}, {16, 25}});
            s.engines[i].reverserDeployed = tS >= 3.8f && s.gsKt > 60;
        }
        if (tS >= 5) s.brakeLeftNorm = s.brakeRightNorm = 0.4f;
    });
}

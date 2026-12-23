#pragma once
// A2: which traffic aircraft are drawn and how (TRAFFIC.md sections 4 and 9). Pure logic, no GL:
// the draw list (model or dot), the point sprites of the dots and lights, the model limit and the
// symbols of the map pages. TrafficRenderer.h draws it. Nothing here allocates.

#include <array>
#include <cstddef>
#include <cstdint>

#include "gfx/Camera.h"
#include "traffic/TrafficSystem.h"
#include "world/CloudsLogic.h"

namespace fsim::world {

// ---- draw list -----------------------------------------------------------------------------------

constexpr float kTrafficModelPx = 4.0f;      // wingspan on screen from which it is a model ...
constexpr float kTrafficModelHystPx = 1.0f;  // ... until it is this much smaller
constexpr int kMaxTrafficModels = 4;         // TRAFFIC.md section 4
// The dot stays under a model and fades out between these spans, in pixels of a 480-line view: seen
// from ahead or astern the wing is a line, and the fuselage is under 2 px until the span is about 20.
constexpr float kTrafficDotFadePx = 4.0f;
constexpr float kTrafficDotGonePx = 20.0f;

struct TrafficDrawInput {  // one slot of the pool; id 0 = empty
    std::uint32_t id = 0;
    int typeIndex = 0;
    float wingspanM = 0;
    traffic::TrafficPose pose;
};
using TrafficDrawInputs = std::array<TrafficDrawInput, traffic::kMaxTraffic>;
// The pool as drawn: traffic.pose(slot, alpha) with the type's span.
TrafficDrawInputs trafficDrawInputs(const traffic::TrafficSystem& traffic, double alpha);

struct TrafficDrawItem {
    int input = 0;  // index into TrafficDrawInputs
    bool model = false;
    bool cloudInFront = false;  // a cloud surface (or the cloud the eye is in) may cover it
    float distM = 0, sizePx = 0;
};
struct TrafficDrawList {  // models first (nearest first), then dots (nearest first)
    std::array<TrafficDrawItem, traffic::kMaxTraffic> items{};
    int count = 0, modelCount = 0;
};
struct TrafficDrawMemory {  // ids drawn as models in the frame before, for the hysteresis
    std::array<std::uint32_t, traffic::kMaxTraffic> modelIds{};
    int count = 0;
};

float trafficFocalPx(const gfx::Camera& camera, int viewportH);  // px per radian at the centre

// Leaves out what is behind the camera, beside the view, past the visibility or behind an
// overcast. At most maxModels models: the nearest.
void buildDrawList(const TrafficDrawInputs& inputs, const gfx::Camera& camera, int viewportH,
                   float visibilityM, const CloudDeck& clouds, int maxModels,
                   TrafficDrawMemory& memory, TrafficDrawList& out);

// True when an overcast layer hides an aircraft at altMslFt from an eye at eyeAltMslFt. Thinner
// covers are left to the depth test against the cloud surface.
bool hiddenByOvercast(const CloudDeck& clouds, double eyeAltMslFt, double altMslFt);

// ---- dots and lights -----------------------------------------------------------------------------

// One point sprite, blended premultiplied (GL_ONE, GL_ONE_MINUS_SRC_ALPHA): rgb 0 with a > 0
// darkens what is behind, a = 0 with rgb > 0 adds light.
struct TrafficSprite {
    float posM[3];  // from the eye, ECEF axes
    float rgba[4];
    float sizePx;
};
constexpr int kMaxSpritesPerAircraft = 6;  // dot, red, green, tail, strobe, landing light
constexpr int kMaxTrafficSprites = traffic::kMaxTraffic * kMaxSpritesPerAircraft;

enum TrafficLightBit : unsigned { kLightRed = 1, kLightGreen = 2, kLightTail = 4 };
// The position lights seen by a viewer at bearingRad from the nose (right positive).
unsigned positionLightsSeen(double bearingRad);
// Two short flashes a second; the phase comes from the id.
bool strobeOn(std::uint32_t id, double clockS);
// 0..1: on below 10,000 ft MSL, seen from ahead (offNoseRad: nose axis to the eye).
float landingLightStrength(double altMslFt, double offNoseRad);
float trafficLightsOn(float sunElevDeg);  // 0 by day .. 1 from dusk

struct TrafficSpriteLook {
    float fogDensityPerM = 0;
    float lightsOn = 0;  // trafficLightsOn
    float nightFactor = 0;
    double clockS = 0;  // flight time, for the strobes
};
// The sprites of everything in `list`: first those with cloudInFront (drawn before the clouds),
// then the rest (drawn after them), each farthest first within its models and its dots. Returns how
// many were written to `out`; cloudCount gets how many of them are of the first group.
int buildTrafficSprites(const TrafficDrawInputs& inputs, const TrafficDrawList& list,
                        const gfx::Camera& camera, int viewportH, const TrafficSpriteLook& look,
                        TrafficSprite* out, int capacity, int* cloudCount = nullptr);

// ---- model limit ---------------------------------------------------------------------------------

// Section 4: 28 ms for 3 s -> one model less; 20 ms for 10 s -> one more. Frame times are averaged
// over whole seconds, so one quick or one slow frame changes nothing.
class TrafficModelLimiter {
public:
    bool update(double frameMs);  // once per flown frame; true when the limit changed
    int limit() const { return limit_; }

private:
    int limit_ = kMaxTrafficModels;
    double sumMs_ = 0;
    int frames_ = 0;
    int slowS_ = 0, fastS_ = 0;
};

// ---- map symbols ---------------------------------------------------------------------------------

constexpr int kMaxTrafficSymbols = 8;
constexpr double kTrafficSymbolNm = 10.0;

struct TrafficSymbol {
    double latDeg = 0, lonDeg = 0;
    float distNm = 0;
    char heightText[6] = {0};  // hundreds of feet above (+) or below (-) the player
    int trend = 0;             // trafficTrend
};
struct TrafficSymbols {  // nearest first
    std::array<TrafficSymbol, kMaxTrafficSymbols> items{};
    int count = 0;
};

void trafficHeightText(double diffFt, char* out, size_t outSize);  // "+05", "-12", "00", "+120"
int trafficTrend(float vsFpm);  // +1 climbing, -1 descending, 0 within 300 fpm of level
TrafficSymbols trafficSymbols(const TrafficDrawInputs& inputs, double latDeg, double lonDeg,
                              double altMslFt);

}  // namespace fsim::world

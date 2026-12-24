#pragma once
// W10: the rain and snow you see: thin lines (rain) or small points (snow) in a box ahead of the
// eye. The drops are fixed in the moving air, so speed, wind and turns show in them by
// themselves. One draw call, no textures, no uploads after init().
//
// The planning and the scroll arithmetic are free of GL and unit tested; the GL class is below.

#include "gfx/Camera.h"
#include "gfx/GlApi.h"
#include "gfx/Shader.h"
#include "world/Atmosphere.h"
#include "world/Weather.h"

namespace fsim::world {

constexpr int kPrecipMinDrops = 150, kPrecipMaxDrops = 400;
constexpr float kPrecipBoxM = 20.0f;  // side of the box the drops live in, ahead of the eye
constexpr float kRainFallMps = 8.0f, kSnowFallMps = 1.5f;
constexpr float kPrecipExposureS = 1.0f / 25.0f;  // a rain line is the path of a drop in this time
constexpr float kPrecipMaxStreakM = 2.5f;

struct PrecipInputs {    // one frame
    Precip precip;       // Weather's
    float topFtMsl = 0;  // precipTopFtMsl(...)
    float eyeAltMslFt = 0;
    float windFromTrueDeg = 0, windKt = 0;
    float eyeVelNedMps[3] = {0, 0, 0};  // over the ground
    int maxDrops = kPrecipMaxDrops;     // RenderQuality: 0 = off (LOW)
    bool viewShown = true;              // false on the map page and behind a full-screen menu
};

struct PrecipPlan {
    int drops = 0;  // 0: nothing is drawn
    bool snow = false;
    float opacity01 = 0;
    float relVelNedMps[3] = {0, 0,
                             0};      // the drops as seen from the eye: wind + fall - eye velocity
    float streakNedM[3] = {0, 0, 0};  // the line of one drop, along relVel (0 for snow)
};

PrecipPlan planPrecip(const PrecipInputs& in);

// How wet the pavement looks, 0..1: 0 when dry or snowing.
float wetSurface01(const Precip& p);

// travelM is how far the drops have moved past the eye: relVel added up over sim time, kept
// modulo the box. dtS outside 0..1 s is cut off, so pause freezes the rain and a new flight
// (the clock jumps back) does no harm.
void advancePrecipTravel(const float relVelNedMps[3], double dtS, double travelM[3]);
// The shader puts a drop with the seed a (0..1 per axis) at
//     centre + box * (fract(a + scroll) - 0.5)
// With this scroll that is the point a * box + travel, wrapped into the box around the centre:
// moving the centre (looking around) does not move a drop that stays inside.
void precipScroll01(const double travelM[3], const float centreNedM[3], float scroll01[3]);

class Precipitation {
public:
    Precipitation(const gfx::GlApi& gl, gfx::GlFlavor flavor) : gl_(gl), flavor_(flavor) {}
    ~Precipitation();
    Precipitation(const Precipitation&) = delete;
    Precipitation& operator=(const Precipitation&) = delete;

    bool init();
    // Call every frame, after the opaque world: depth test on, depth writes off, alpha blended.
    void render(const gfx::Camera& camera, const Atmosphere& atmosphere, const PrecipInputs& in,
                double simTimeS, int viewportHeightPx);
    int lastDrawCalls() const { return lastDrawCalls_; }

private:
    const gfx::GlApi& gl_;
    gfx::GlFlavor flavor_;
    gfx::ShaderProgram program_;
    gfx::GLint uMvp_ = -1, uCentre_ = -1, uScroll_ = -1, uStreak_ = -1, uColor_ = -1,
               uLampAlpha_ = -1, uPoint_ = -1;
    LampUniforms lamp_;
    gfx::GLuint vbo_ = 0;
    double travelM_[3] = {0, 0, 0};
    double lastSimTimeS_ = 0;
    bool haveTime_ = false;
    int lastDrawCalls_ = 0;
};

}  // namespace fsim::world

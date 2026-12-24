#include "world/Precipitation.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "core/Geo.h"
#include "core/Units.h"

namespace fsim::world {
namespace {

using namespace fsim::gfx;  // GL constants

constexpr GLenum kGlProgramPointSize = 0x8642;  // desktop only; always on in ES2
constexpr float kCentreAheadM = 0.45f * kPrecipBoxM;
constexpr float kSnowFlakeM = 0.07f;
// A flake is a few pixels where a line is dozens, and white on a grey sky: it takes more opacity.
constexpr float kSnowOpacityGain = 1.4f;

// A drop: xyz = its random place in the unit cube, w = which end of the line (0 or 1). p is in
// north-east-down axes around the eye. The landing light (fsimLamp) is part of this shader at all
// times: by day its colour is 0, and 800 vertices are too few to matter.
static_assert(kPrecipBoxM == 20.0f, "kBoxDefine holds the box side as text");
// Text, not std::to_string: that follows the C locale, and a decimal comma breaks the shader.
constexpr char kBoxDefine[] = "#define BOX 20.0\n";

constexpr char kVertexBody[] =
    "attribute vec4 aDrop;\n"
    "uniform mat4 uMvp;\n"
    "uniform vec3 uCentre;\n"
    "uniform vec3 uScroll;\n"
    "uniform vec3 uStreak;\n"
    "uniform vec4 uColor;\n"
    "uniform float uLampAlpha;\n"
    "uniform vec3 uPoint;\n"  // x = flake size in pixels at 1 m, y = smallest, z = largest
    "varying vec4 vColor;\n"
    "void main() {\n"
    "  vec3 mid = uCentre + BOX * (fract(aDrop.xyz + uScroll) - 0.5);\n"
    "  vec3 p = mid + uStreak * (aDrop.w - 0.5);\n"
    "  float d = length(mid);\n"
    // Gone toward the far side of the box (the wrap-around never shows) and right at the eye
    // (no line sweeps across the whole screen).
    "  float fade = smoothstep(1.0, 2.5, d) * (1.0 - smoothstep(11.0, 17.0, d));\n"
    "  vec3 lamp = fsimLamp(p);\n"
    "  vColor = vec4(uColor.rgb + lamp, fade * min(uColor.a + uLampAlpha * lamp.r, 0.9));\n"
    "  gl_PointSize = clamp(uPoint.x / max(length(p), 0.5), uPoint.y, uPoint.z);\n"
    "  gl_Position = uMvp * vec4(p, 1.0);\n"
    "}\n";

constexpr char kFragmentBody[] = "varying vec4 vColor;\n"
                                 "void main() { gl_FragColor = vColor; }\n";

}  // namespace

PrecipPlan planPrecip(const PrecipInputs& in) {
    PrecipPlan plan;
    const float amount01 = precipAmount01(in.precip, in.topFtMsl, in.eyeAltMslFt);
    const int most = std::min(in.maxDrops, kPrecipMaxDrops);
    if (!in.viewShown || most <= 0 || !(amount01 > 0.0f)) return plan;

    static constexpr int kDrops[3] = {kPrecipMinDrops, 260, kPrecipMaxDrops};  // light..heavy
    static constexpr float kOpacity01[3] = {0.45f, 0.58f, 0.70f};
    const int s = std::clamp(static_cast<int>(in.precip.strength) - 1, 0, 2);
    plan.drops = std::max(std::min(kPrecipMinDrops, most), kDrops[s] * most / kPrecipMaxDrops);
    plan.snow = in.precip.kind == PrecipKind::Snow;
    // Below the top fade precipAmount01 is at its full value; near the top the drops thin out.
    plan.opacity01 = kOpacity01[s] * amount01 / precipAmount01(in.precip, kPrecipFadeFt, 0.0f);

    // Wind "from" a direction moves the air the opposite way.
    const float windMps = static_cast<float>(ktToMps(in.windKt));
    const float fromRad = static_cast<float>(degToRad(in.windFromTrueDeg));
    const float airNedMps[3] = {-windMps * std::cos(fromRad), -windMps * std::sin(fromRad),
                                plan.snow ? kSnowFallMps : kRainFallMps};
    for (int i = 0; i < 3; ++i) plan.relVelNedMps[i] = airNedMps[i] - in.eyeVelNedMps[i];

    if (!plan.snow) {
        const float speedMps =
            std::hypot(plan.relVelNedMps[0], plan.relVelNedMps[1], plan.relVelNedMps[2]);
        const float scale =
            std::min(kPrecipExposureS, speedMps > 0 ? kPrecipMaxStreakM / speedMps : 0.0f);
        for (int i = 0; i < 3; ++i) plan.streakNedM[i] = plan.relVelNedMps[i] * scale;
    }
    return plan;
}

float wetSurface01(const Precip& p) {
    if (!p.any() || p.kind != PrecipKind::Rain) return 0.0f;
    switch (p.strength) {
    case PrecipStrength::Light: return 0.6f;
    case PrecipStrength::Moderate: return 0.8f;
    default: return 1.0f;
    }
}

void advancePrecipTravel(const float relVelNedMps[3], double dtS, double travelM[3]) {
    const double dt = std::isfinite(dtS) ? std::clamp(dtS, 0.0, 1.0) : 0.0;
    for (int i = 0; i < 3; ++i) {
        const double v = relVelNedMps[i];
        if (!std::isfinite(v)) continue;
        travelM[i] = std::fmod(travelM[i] + v * dt, static_cast<double>(kPrecipBoxM));
    }
}

void precipScroll01(const double travelM[3], const float centreNedM[3], float scroll01[3]) {
    for (int i = 0; i < 3; ++i) {
        const double s = (travelM[i] - centreNedM[i]) / kPrecipBoxM + 0.5;
        scroll01[i] = static_cast<float>(s - std::floor(s));
    }
}

Precipitation::~Precipitation() {
    if (vbo_ != 0) gl_.DeleteBuffers(1, &vbo_);
}

bool Precipitation::init() {
    const std::string vs = std::string(kBoxDefine) + lampGlsl() + kVertexBody;
    if (!program_.build(gl_, flavor_, vs.c_str(), kFragmentBody, {"aDrop"})) return false;
    uMvp_ = program_.uniform("uMvp");
    uCentre_ = program_.uniform("uCentre");
    uScroll_ = program_.uniform("uScroll");
    uStreak_ = program_.uniform("uStreak");
    uColor_ = program_.uniform("uColor");
    uLampAlpha_ = program_.uniform("uLampAlpha");
    uPoint_ = program_.uniform("uPoint");
    lamp_.locate(program_);

    std::vector<float> verts(static_cast<size_t>(kPrecipMaxDrops) * 8);
    std::uint32_t state = 0x9E3779B9u;  // xorshift32, fixed seed: the same drops on every run
    auto next01 = [&state]() {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        return static_cast<float>(state >> 8) * (1.0f / 16777216.0f);
    };
    for (int d = 0; d < kPrecipMaxDrops; ++d) {
        float* v = &verts[static_cast<size_t>(d) * 8];
        for (int i = 0; i < 3; ++i) v[i] = v[4 + i] = next01();
        v[3] = 0.0f;  // tail
        v[7] = 1.0f;  // head
    }
    gl_.GenBuffers(1, &vbo_);
    gl_.BindBuffer(GL_ARRAY_BUFFER, vbo_);
    gl_.BufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(verts.size() * sizeof(float)),
                   verts.data(), GL_STATIC_DRAW);
    gl_.BindBuffer(GL_ARRAY_BUFFER, 0);
    return true;
}

void Precipitation::render(const Camera& camera, const Atmosphere& atmosphere,
                           const PrecipInputs& in, double simTimeS, int viewportHeightPx) {
    lastDrawCalls_ = 0;
    const PrecipPlan plan = planPrecip(in);
    const double dtS = haveTime_ ? simTimeS - lastSimTimeS_ : 0.0;
    lastSimTimeS_ = simTimeS;
    haveTime_ = true;
    if (plan.drops == 0 || !program_.valid() || vbo_ == 0) return;
    advancePrecipTravel(plan.relVelNedMps, dtS, travelM_);

    const GeoPos& eye = camera.eyeGeo();
    const Mat3d nedToEc = nedToEcef(eye.latDeg, eye.lonDeg);
    const Mat3d nedToEye = camera.ecefToEye() * nedToEc;
    // The view direction is the eye's -z axis; its north-east-down parts are in row 2.
    float centre[3];
    for (int i = 0; i < 3; ++i) centre[i] = static_cast<float>(-nedToEye.m[2][i]) * kCentreAheadM;
    float scroll[3];
    precipScroll01(travelM_, centre, scroll);

    // Light grey-white by the ambient light (dusk dims it); at night almost nothing is left
    // except what the landing light picks out.
    const LightParams& light = atmosphere.light();
    const float ambient =
        0.3f * light.ambientRgb[0] + 0.6f * light.ambientRgb[1] + 0.1f * light.ambientRgb[2];
    const float grey = std::min(1.0f, 0.15f + 1.9f * ambient);
    const float opacity = std::min(0.9f, plan.opacity01 * (plan.snow ? kSnowOpacityGain : 1.0f));
    const float alpha = opacity * (1.0f - 0.9f * light.nightFactor);

    program_.use();
    const float zero[3] = {0, 0, 0};
    const Mat4 mvp = camera.projection() * Mat4::rotationOfTranslated(nedToEye, zero);
    gl_.UniformMatrix4fv(uMvp_, 1, 0, mvp.m);
    gl_.Uniform3f(uCentre_, centre[0], centre[1], centre[2]);
    gl_.Uniform3f(uScroll_, scroll[0], scroll[1], scroll[2]);
    gl_.Uniform3f(uStreak_, plan.streakNedM[0], plan.streakNedM[1], plan.streakNedM[2]);
    gl_.Uniform4f(uColor_, 0.94f * grey, 0.97f * grey, grey, alpha);
    gl_.Uniform1f(uLampAlpha_, opacity);
    const Mat3d ecefToNed = transpose(nedToEc);
    lamp_.set(gl_, light.lamp, &ecefToNed);
    const float screenScale = static_cast<float>(viewportHeightPx) / kHudVirtualHeight;
    const float focalPx =
        static_cast<float>(viewportHeightPx) * 0.5f / std::tan(camera.vFovRad() * 0.5f);
    gl_.Uniform3f(uPoint_, kSnowFlakeM * focalPx, 2.0f * screenScale, 5.0f * screenScale);

    gl_.Enable(GL_DEPTH_TEST);
    gl_.DepthMask(0);
    gl_.Disable(GL_CULL_FACE);
    gl_.Enable(GL_BLEND);
    gl_.BlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    gl_.BindBuffer(GL_ARRAY_BUFFER, vbo_);
    gl_.EnableVertexAttribArray(0);
    // Snow takes every second vertex (the tail of each line), so each drop is one point.
    const GLsizei stride = static_cast<GLsizei>((plan.snow ? 8 : 4) * sizeof(float));
    gl_.VertexAttribPointer(0, 4, GL_FLOAT, 0, stride, nullptr);
    if (plan.snow) {
        if (flavor_ == GlFlavor::Desktop21) gl_.Enable(kGlProgramPointSize);
        gl_.DrawArrays(GL_POINTS, 0, plan.drops);
    } else {
        // Wider than one pixel: a one-pixel line is lost against the sky on the handheld's small
        // screen.
        gl_.LineWidth(std::max(1.0f, 1.5f * screenScale));
        gl_.DrawArrays(GL_LINES, 0, 2 * plan.drops);
        gl_.LineWidth(1.0f);
    }
    ++lastDrawCalls_;
    gl_.DisableVertexAttribArray(0);
    gl_.BindBuffer(GL_ARRAY_BUFFER, 0);
    gl_.DepthMask(1);
    gl_.Disable(GL_BLEND);
}

}  // namespace fsim::world

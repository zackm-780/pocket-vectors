#include "world/TrafficDrawList.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "core/Geo.h"
#include "core/Units.h"
#include "world/Atmosphere.h"

namespace fsim::world {
namespace {

constexpr double kCloudFadeFt = 200.0;  // as planClouds: this deep inside, nothing is seen
constexpr float kMinDotAlpha = 0.02f;
constexpr float kMinLightsOn = 0.02f;
constexpr double kLandingLightCeilingFt = 10000.0;

// The aircraft's position from the eye, ECEF axes.
Vec3d fromEye(const gfx::Camera& camera, const traffic::TrafficPose& pose) {
    GeoPos geo;
    geo.latDeg = pose.latDeg;
    geo.lonDeg = pose.lonDeg;
    geo.altMslM = ftToM(pose.altMslFt);
    const Ecef p = geodeticToEcef(geo);
    const Ecef& eye = camera.eyeEcef();
    return {p.x - eye.x, p.y - eye.y, p.z - eye.z};
}

double length(const Vec3d& v) {
    return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

float smooth01(double t) {
    const double c = std::clamp(t, 0.0, 1.0);
    return static_cast<float>(c * c * (3.0 - 2.0 * c));
}

bool wasModel(const TrafficDrawMemory& memory, std::uint32_t id) {
    for (int i = 0; i < memory.count; ++i)
        if (memory.modelIds[static_cast<size_t>(i)] == id) return true;
    return false;
}

}  // namespace

TrafficDrawInputs trafficDrawInputs(const traffic::TrafficSystem& traffic, double alpha) {
    TrafficDrawInputs in{};
    for (int i = 0; i < traffic::kMaxTraffic; ++i) {
        const traffic::TrafficAircraft& a = traffic.aircraft()[static_cast<size_t>(i)];
        if (!a.active()) continue;
        TrafficDrawInput& d = in[static_cast<size_t>(i)];
        d.id = a.id;
        d.typeIndex = a.typeIndex;
        d.wingspanM = traffic.type(a.typeIndex).wingspanM;
        d.pose = traffic.pose(i, alpha);
    }
    return in;
}

float trafficFocalPx(const gfx::Camera& camera, int viewportH) {
    return static_cast<float>(viewportH) * 0.5f / std::tan(camera.vFovRad() * 0.5f);
}

bool hiddenByOvercast(const CloudDeck& clouds, double eyeAltMslFt, double altMslFt) {
    for (int i = 0; i < clouds.count; ++i) {
        const CloudLayer& l = clouds.layers[i];
        if (l.cover != CloudCover::Overcast) continue;
        const double baseFt = l.baseFtMsl, topFt = l.topFtMsl;
        if (altMslFt >= baseFt && altMslFt <= topFt) return true;
        if (eyeAltMslFt - baseFt >= kCloudFadeFt && topFt - eyeAltMslFt >= kCloudFadeFt)
            return true;
        const bool eyeBelow = eyeAltMslFt < 0.5 * (baseFt + topFt);
        if (eyeBelow ? altMslFt > topFt : altMslFt < baseFt) return true;
    }
    return false;
}

void buildDrawList(const TrafficDrawInputs& inputs, const gfx::Camera& camera, int viewportH,
                   float visibilityM, const CloudDeck& clouds, int maxModels,
                   TrafficDrawMemory& memory, TrafficDrawList& out) {
    const float focalPx = trafficFocalPx(camera, viewportH);
    const double tanV = std::tan(camera.vFovRad() * 0.5);
    const double tanH = tanV * camera.aspect();
    const double eyeAltFt = mToFt(camera.eyeGeo().altMslM);
    // The surfaces Clouds will draw: one of them between the eye and an aircraft covers it.
    const CloudPlan plan = planClouds(clouds, static_cast<float>(eyeAltFt));

    std::array<TrafficDrawItem, traffic::kMaxTraffic> seen{};  // nearest first
    int count = 0;
    for (int i = 0; i < traffic::kMaxTraffic; ++i) {
        const TrafficDrawInput& in = inputs[static_cast<size_t>(i)];
        if (in.id == 0) continue;
        const Vec3d rel = fromEye(camera, in.pose);
        const Vec3d eye = camera.ecefDirToEye(rel);
        const double depthM = -eye.z;
        if (depthM <= 0) continue;
        // A sphere of one span against the four side planes: beside the screen, no model slot.
        const double radiusM = in.wingspanM;
        if (std::fabs(eye.x) - depthM * tanH > radiusM * std::sqrt(1.0 + tanH * tanH)) continue;
        if (std::fabs(eye.y) - depthM * tanV > radiusM * std::sqrt(1.0 + tanV * tanV)) continue;
        const double distM = std::max(1.0, length(rel));
        if (distM > visibilityM) continue;
        if (hiddenByOvercast(clouds, eyeAltFt, in.pose.altMslFt)) continue;
        TrafficDrawItem item;
        item.input = i;
        item.distM = static_cast<float>(distM);
        item.sizePx = static_cast<float>(in.wingspanM * focalPx / distM);
        item.cloudInFront = plan.insideLayer >= 0;
        for (int d = 0; d < plan.drawCount; ++d) {
            const double surfaceFt = plan.draws[d].surfaceFtMsl;
            if ((eyeAltFt - surfaceFt) * (in.pose.altMslFt - surfaceFt) < 0)
                item.cloudInFront = true;
        }
        int at = count++;
        for (; at > 0 && seen[static_cast<size_t>(at - 1)].distM > item.distM; --at)
            seen[static_cast<size_t>(at)] = seen[static_cast<size_t>(at - 1)];
        seen[static_cast<size_t>(at)] = item;
    }

    out.count = 0;
    out.modelCount = 0;
    TrafficDrawMemory now;
    for (int i = 0; i < count; ++i) {
        TrafficDrawItem item = seen[static_cast<size_t>(i)];
        const std::uint32_t id = inputs[static_cast<size_t>(item.input)].id;
        const float minPx =
            wasModel(memory, id) ? kTrafficModelPx - kTrafficModelHystPx : kTrafficModelPx;
        if (now.count >= maxModels || item.sizePx < minPx) continue;
        now.modelIds[static_cast<size_t>(now.count++)] = id;
        item.model = true;
        seen[static_cast<size_t>(i)].model = true;
        out.items[static_cast<size_t>(out.count++)] = item;
    }
    out.modelCount = out.count;
    for (int i = 0; i < count; ++i)
        if (!seen[static_cast<size_t>(i)].model)
            out.items[static_cast<size_t>(out.count++)] = seen[static_cast<size_t>(i)];
    memory = now;
}

unsigned positionLightsSeen(double bearingRad) {
    const double deg = radToDeg(wrapPi(bearingRad));
    unsigned seen = 0;
    if (deg >= -110.0 && deg <= 5.0) seen |= kLightRed;  // the left wing
    if (deg >= -5.0 && deg <= 110.0) seen |= kLightGreen;
    if (std::fabs(deg) > 110.0) seen |= kLightTail;
    return seen;
}

bool strobeOn(std::uint32_t id, double clockS) {
    const double golden = id * 0.6180339887;
    double t = std::fmod(std::fmod(clockS, 1.0) + (golden - std::floor(golden)), 1.0);
    if (t < 0) t += 1.0;
    return t < 0.08 || (t >= 0.2 && t < 0.28);
}

float landingLightStrength(double altMslFt, double offNoseRad) {
    if (altMslFt >= kLandingLightCeilingFt) return 0;
    const double deg = std::fabs(radToDeg(offNoseRad));
    return smooth01((25.0 - deg) / (25.0 - 8.0));
}

float trafficLightsOn(float sunElevDeg) {
    return smooth01((3.0 - sunElevDeg) / 6.0);
}

int buildTrafficSprites(const TrafficDrawInputs& inputs, const TrafficDrawList& list,
                        const gfx::Camera& camera, int viewportH, const TrafficSpriteLook& look,
                        TrafficSprite* out, int capacity, int* cloudCount) {
    const float focalPx = trafficFocalPx(camera, viewportH);
    const float ui = std::max(1.0f, static_cast<float>(viewportH) / 480.0f);
    int n = 0;
    if (cloudCount) *cloudCount = 0;
    // Two groups (before and after the clouds), each back to front for the blending: the dots,
    // which are behind the models, then the models.
    for (int i = 0; i < 2 * list.count; ++i) {
        if (i == list.count && cloudCount) *cloudCount = n;
        const TrafficDrawItem& item =
            list.items[static_cast<size_t>(list.count - 1 - i % list.count)];
        if (item.cloudInFront != (i < list.count)) continue;
        const TrafficDrawInput& in = inputs[static_cast<size_t>(item.input)];
        const traffic::TrafficPose& pose = in.pose;
        const Vec3d rel = fromEye(camera, pose);
        const Mat3d bodyToEcef = nedToEcef(pose.latDeg, pose.lonDeg) *
                                 bodyToNed(pose.rollRad, pose.pitchRad, pose.headingTrueRad);
        const double centreDepthM = -camera.ecefDirToEye(rel).z;
        const double spanM = in.wingspanM;
        const float distM = item.distM;
        const double distNm = mToNm(distM);
        int k = 0;  // within this aircraft
        // Sprites write depth, so each is moved along its own line of sight (its place on screen
        // stays) to just in front of the aircraft, the later ones a little nearer.
        auto add = [&](const Vec3d& body, const float rgba[4], float sizePx) {
            if (n >= capacity) return;
            const Vec3d offset = bodyToEcef * body;
            const Vec3d p{rel.x + offset.x, rel.y + offset.y, rel.z + offset.z};
            const double depthM = -camera.ecefDirToEye(p).z;
            if (depthM <= 0) return;
            const double toM =
                std::max(0.5 * centreDepthM, centreDepthM - 0.6 * spanM - k * 0.003 * centreDepthM);
            const double s = toM / depthM;
            TrafficSprite& sprite = out[n++];
            sprite.posM[0] = static_cast<float>(p.x * s);
            sprite.posM[1] = static_cast<float>(p.y * s);
            sprite.posM[2] = static_cast<float>(p.z * s);
            for (int c = 0; c < 4; ++c) sprite.rgba[c] = rgba[c];
            sprite.sizePx = sizePx;
            ++k;
        };

        // The dot: a little darker than what is behind it, by day. It melts into a model.
        const float px480 = item.sizePx / ui;
        const float fade =
            item.model
                ? std::clamp((kTrafficDotGonePx - px480) / (kTrafficDotGonePx - kTrafficDotFadePx),
                             0.0f, 1.0f)
                : 1.0f;
        const float alpha = 0.55f * fogTransmittance(look.fogDensityPerM, 0.5f * distM) *
                            (1.0f - look.nightFactor) * std::clamp(px480, 0.4f, 1.0f) * fade;
        if (alpha >= kMinDotAlpha) {
            const float rgba[4] = {0, 0, 0, alpha};
            add({0, 0, 0}, rgba, (2.0f + std::clamp((px480 - 1.0f) / 3.0f, 0.0f, 1.0f)) * ui);
        }

        if (look.lightsOn <= kMinLightsOn) continue;
        // The eye from the aircraft, body axes.
        const Vec3d toEye = transpose(bodyToEcef) * Vec3d{-rel.x, -rel.y, -rel.z};
        const double bearingRad = std::atan2(toEye.y, toEye.x);
        const double offNoseRad = std::atan2(std::hypot(toEye.y, toEye.z), toEye.x);
        const float through = look.lightsOn * fogTransmittance(look.fogDensityPerM, 0.2f * distM);
        auto light = [&](const Vec3d& body, float r, float g, float b, double refNm, float strength,
                         float sizeM, float minPx, float maxPx) {
            const float reach =
                static_cast<float>(std::clamp(refNm / std::max(distNm, 1e-3), 0.2, 1.0));
            const float f = strength * through * reach;
            const float rgba[4] = {r * f, g * f, b * f, 0};
            add(body, rgba, std::clamp(sizeM * focalPx / distM, minPx, maxPx) * ui);
        };
        const unsigned seen = positionLightsSeen(bearingRad);
        if (seen & kLightRed) light({0, -0.5 * spanM, 0}, 1.0f, 0.12f, 0.08f, 2, 1, 0.5f, 2, 5);
        if (seen & kLightGreen) light({0, 0.5 * spanM, 0}, 0.1f, 1.0f, 0.35f, 2, 1, 0.5f, 2, 5);
        if (seen & kLightTail) light({-0.5 * spanM, 0, 0}, 1.0f, 0.97f, 0.9f, 2, 1, 0.5f, 2, 5);
        if (strobeOn(in.id, look.clockS)) light({0, 0, 0}, 1.0f, 0.97f, 0.9f, 6, 1, 1.2f, 3, 9);
        const float landing = landingLightStrength(pose.altMslFt, offNoseRad);
        if (landing > 0.01f)
            light({0.3 * spanM, 0, 0}, 1.0f, 0.97f, 0.9f, 8, landing, 1.5f * landing, 3, 12);
    }
    return n;
}

bool TrafficModelLimiter::update(double frameMs) {
    sumMs_ += frameMs;
    ++frames_;
    if (sumMs_ < 1000.0) return false;
    const double meanMs = sumMs_ / frames_;
    sumMs_ = 0;
    frames_ = 0;
    slowS_ = meanMs > 28.0 ? slowS_ + 1 : 0;
    fastS_ = meanMs < 20.0 ? fastS_ + 1 : 0;
    if (slowS_ >= 3) {
        slowS_ = 0;
        if (limit_ > 1) {
            --limit_;
            return true;
        }
    }
    if (fastS_ >= 10) {
        fastS_ = 0;
        if (limit_ < kMaxTrafficModels) {
            ++limit_;
            return true;
        }
    }
    return false;
}

void trafficHeightText(double diffFt, char* out, size_t outSize) {
    const int hundreds = static_cast<int>(std::clamp(std::lround(diffFt / 100.0), -999L, 999L));
    if (hundreds == 0)
        std::snprintf(out, outSize, "00");
    else
        std::snprintf(out, outSize, "%+03d", hundreds);
}

int trafficTrend(float vsFpm) {
    return vsFpm > 300.0f ? 1 : vsFpm < -300.0f ? -1 : 0;
}

TrafficSymbols trafficSymbols(const TrafficDrawInputs& inputs, double latDeg, double lonDeg,
                              double altMslFt) {
    TrafficSymbols out;
    for (const TrafficDrawInput& in : inputs) {
        if (in.id == 0) continue;
        const double distNm =
            mToNm(greatCircleDistM(latDeg, lonDeg, in.pose.latDeg, in.pose.lonDeg));
        if (distNm > kTrafficSymbolNm) continue;
        int at = out.count;
        while (at > 0 && out.items[static_cast<size_t>(at - 1)].distNm > distNm) --at;
        if (at >= kMaxTrafficSymbols) continue;
        out.count = std::min(out.count + 1, kMaxTrafficSymbols);
        for (int i = out.count - 1; i > at; --i)
            out.items[static_cast<size_t>(i)] = out.items[static_cast<size_t>(i - 1)];
        TrafficSymbol& s = out.items[static_cast<size_t>(at)];
        s.latDeg = in.pose.latDeg;
        s.lonDeg = in.pose.lonDeg;
        s.distNm = static_cast<float>(distNm);
        trafficHeightText(in.pose.altMslFt - altMslFt, s.heightText, sizeof s.heightText);
        s.trend = trafficTrend(in.pose.vsFpm);
    }
    return out;
}

}  // namespace fsim::world

// A2: which traffic is drawn and how (models, dots, lights, the model limit, the map symbols), and
// that the renderer keeps to its draws and buffers. Synthetic poses; no GL context.
#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "core/SyntheticNavDb.h"
#include "core/Units.h"
#include "hud/MiniNav.h"
#include "traffic/allocCounter.h"
#include "ui/MapPage.h"
#include "world/TrafficDrawList.h"
#include "world/TrafficRenderer.h"

using namespace fsim;
using namespace fsim::world;

namespace {

constexpr float kC172SpanM = 10.9f;
constexpr float k737SpanM = 28.86f;
constexpr double kEyeAltFt = 5000;
constexpr int kViewH = 480;

// Level, looking north from 40 N 100 W.
gfx::Camera makeCamera(double eyeAltFt = kEyeAltFt, double headingTrueDeg = 0) {
    AircraftState s;
    s.latDeg = 40;
    s.lonDeg = -100;
    s.altMslFt = eyeAltFt;
    s.altAglFt = static_cast<float>(eyeAltFt - 2000);
    s.headingTrueRad = static_cast<float>(degToRad(headingTrueDeg));
    s.eyeBodyM[0] = s.eyeBodyM[1] = s.eyeBodyM[2] = 0;
    gfx::Camera camera;
    camera.setViewport(640, kViewH);
    camera.setPoseFromAircraft(s);
    return camera;
}

// An aircraft distNm from the eye's place on the given true bearing, heading north.
TrafficDrawInput at(std::uint32_t id, float spanM, double distNm, double bearingTrueDeg = 0,
                    double altMslFt = kEyeAltFt, double headingTrueDeg = 0) {
    TrafficDrawInput in;
    in.id = id;
    in.wingspanM = spanM;
    destinationPoint(40, -100, degToRad(bearingTrueDeg), nmToM(distNm), in.pose.latDeg,
                     in.pose.lonDeg);
    in.pose.altMslFt = altMslFt;
    in.pose.headingTrueRad = static_cast<float>(degToRad(headingTrueDeg));
    return in;
}

TrafficDrawList listOf(const TrafficDrawInputs& in, const gfx::Camera& camera,
                       TrafficDrawMemory& memory, int maxModels = kMaxTrafficModels,
                       float visibilityM = 40000, const CloudDeck& clouds = {}) {
    TrafficDrawList list;
    buildDrawList(in, camera, kViewH, visibilityM, clouds, maxModels, memory, list);
    return list;
}

TrafficDrawList listOfOne(const TrafficDrawInput& one, TrafficDrawMemory& memory) {
    TrafficDrawInputs in{};
    in[0] = one;
    return listOf(in, makeCamera(), memory);
}

CloudDeck deckOf(CloudCover cover, float baseFtMsl, float topFtMsl) {
    CloudDeck deck;
    deck.count = 1;
    deck.layers[0] = {cover, baseFtMsl, topFtMsl};
    return deck;
}

// A GlApi that only counts. Nothing in it allocates, but the static meshes' sizes.
struct GlCalls {
    static inline int calls = 0, genBuffers = 0, bufferData = 0, triangleDraws = 0, pointDraws = 0,
                      subData = 0;
    static inline gfx::GLuint nextName = 1;
    static inline std::vector<long long> staticBytes;
    static void reset() {
        calls = genBuffers = bufferData = triangleDraws = pointDraws = subData = 0;
    }
};

gfx::GlApi countingGl() {
    using namespace fsim::gfx;
    GlCalls::reset();
    GlCalls::staticBytes.clear();
    GlCalls::staticBytes.reserve(64);
    GlApi api;
    api.Enable = [](GLenum) { ++GlCalls::calls; };
    api.Disable = [](GLenum) { ++GlCalls::calls; };
    api.DepthFunc = [](GLenum) { ++GlCalls::calls; };
    api.DepthMask = [](GLboolean) { ++GlCalls::calls; };
    api.BlendFunc = [](GLenum, GLenum) { ++GlCalls::calls; };
    api.GenBuffers = [](GLsizei n, GLuint* b) {
        ++GlCalls::calls;
        GlCalls::genBuffers += n;
        for (GLsizei i = 0; i < n; ++i) b[i] = GlCalls::nextName++;
    };
    api.DeleteBuffers = [](GLsizei, const GLuint*) { ++GlCalls::calls; };
    api.BindBuffer = [](GLenum, GLuint) { ++GlCalls::calls; };
    api.BufferData = [](GLenum, GLsizeiptr size, const void*, GLenum usage) {
        ++GlCalls::calls;
        ++GlCalls::bufferData;
        if (usage == GL_STATIC_DRAW) GlCalls::staticBytes.push_back(size);
    };
    api.BufferSubData = [](GLenum, GLintptr, GLsizeiptr, const void*) {
        ++GlCalls::calls;
        ++GlCalls::subData;
    };
    api.CreateShader = [](GLenum) -> GLuint { return 1; };
    api.ShaderSource = [](GLuint, GLsizei, const GLchar* const*, const GLint*) {};
    api.CompileShader = [](GLuint) {};
    api.GetShaderiv = [](GLuint, GLenum, GLint* p) { *p = 1; };
    api.GetShaderInfoLog = [](GLuint, GLsizei, GLsizei*, GLchar*) {};
    api.DeleteShader = [](GLuint) {};
    api.CreateProgram = []() -> GLuint { return 3; };
    api.AttachShader = [](GLuint, GLuint) {};
    api.BindAttribLocation = [](GLuint, GLuint, const GLchar*) {};
    api.LinkProgram = [](GLuint) {};
    api.GetProgramiv = [](GLuint, GLenum, GLint* p) { *p = 1; };
    api.GetProgramInfoLog = [](GLuint, GLsizei, GLsizei*, GLchar*) {};
    api.UseProgram = [](GLuint) { ++GlCalls::calls; };
    api.DeleteProgram = [](GLuint) {};
    api.GetUniformLocation = [](GLuint, const GLchar*) -> GLint { return 0; };
    api.Uniform1f = [](GLint, GLfloat) { ++GlCalls::calls; };
    api.Uniform3f = [](GLint, GLfloat, GLfloat, GLfloat) { ++GlCalls::calls; };
    api.UniformMatrix4fv = [](GLint, GLsizei, GLboolean, const GLfloat*) { ++GlCalls::calls; };
    api.EnableVertexAttribArray = [](GLuint) { ++GlCalls::calls; };
    api.DisableVertexAttribArray = [](GLuint) { ++GlCalls::calls; };
    api.VertexAttribPointer = [](GLuint, GLint, GLenum, GLboolean, GLsizei, const void*) {
        ++GlCalls::calls;
    };
    api.DrawArrays = [](GLenum mode, GLint, GLsizei) {
        ++GlCalls::calls;
        if (mode == GL_POINTS)
            ++GlCalls::pointDraws;
        else
            ++GlCalls::triangleDraws;
    };
    return api;
}

const std::vector<ExternalModelKind> kAllKinds = {
    ExternalModelKind::Single, ExternalModelKind::Twin, ExternalModelKind::Bizjet,
    ExternalModelKind::Airliner, ExternalModelKind::Heavy};

}  // namespace

TEST_CASE("traffic renderer: no buffer made or resized per frame") {
    const gfx::GlApi api = countingGl();
    TrafficRenderer renderer(api, gfx::GlFlavor::Desktop21);
    REQUIRE(renderer.init());
    renderer.setTypes(kAllKinds);
    CHECK(renderer.typeCount() == 5);
    CHECK(GlCalls::genBuffers == 14);  // 4 sprite buffers and 5 kinds x gear up, down
    CHECK(GlCalls::bufferData == 14);
    REQUIRE(GlCalls::staticBytes.size() == 10);
    for (long long bytes : GlCalls::staticBytes)  // every mesh under 1,500 triangles
        CHECK(bytes / (kExternalVertexFloats * 4 * 3) < 1500);
    renderer.setTypes(kAllKinds);
    CHECK(GlCalls::genBuffers == 14);

    const gfx::Camera camera = makeCamera();
    const Atmosphere atmosphere;
    const CloudDeck clouds;
    TrafficDrawInputs in{};
    int mostModels = 0, fewestModels = 99;
    const std::size_t allocations = fsim::test::allocationCount();
    for (int frame = 0; frame < 200; ++frame) {
        // They slide from close to far and back, gear up and down.
        const double slide = std::fabs((frame % 100) - 50) / 50.0;
        for (int i = 0; i < 12; ++i) {
            TrafficDrawInput& d = in[static_cast<size_t>(i)];
            d = at(i + 1, k737SpanM, 0.3 + 0.15 * i + 4.0 * slide, i - 6.0);
            d.typeIndex = i % 5;
            d.pose.gearDown = (frame / 7 + i) % 2 == 0;
        }
        renderer.render(camera, 640, kViewH, in, 4, atmosphere, clouds, frame / 60.0);
        renderer.renderAfterClouds(camera);
        mostModels = std::max(mostModels, renderer.stats().models);
        fewestModels = std::min(fewestModels, renderer.stats().models);
    }
    CHECK(fsim::test::allocationCount() == allocations);
    CHECK(mostModels == 4);
    CHECK(fewestModels == 0);
    CHECK(GlCalls::genBuffers == 14);
    CHECK(GlCalls::bufferData == 14);
    CHECK(GlCalls::subData == GlCalls::pointDraws);
}

TEST_CASE("traffic renderer: 12 aircraft are at most 5 draws and 6,000 triangles") {
    const gfx::GlApi api = countingGl();
    TrafficRenderer renderer(api, gfx::GlFlavor::Es2);
    REQUIRE(renderer.init());
    renderer.setTypes(kAllKinds);
    const gfx::Camera camera = makeCamera();
    const Atmosphere atmosphere;
    TrafficDrawInputs in{};
    GlCalls::reset();
    renderer.render(camera, 640, kViewH, in, 4, atmosphere, {}, 0);
    renderer.renderAfterClouds(camera);
    CHECK(GlCalls::calls == 0);  // no traffic, no GL call
    CHECK(renderer.stats().drawCalls == 0);

    for (int kind = 0; kind < 5; ++kind) {
        for (bool gearDown : {false, true}) {
            for (int i = 0; i < 12; ++i) {  // the worst case: all of one kind
                TrafficDrawInput& d = in[static_cast<size_t>(i)];
                d = at(i + 1, 40, 0.3 + 0.1 * i, i - 6.0);
                d.typeIndex = kind;
                d.pose.gearDown = gearDown;
            }
            GlCalls::reset();
            renderer.render(camera, 640, kViewH, in, 4, atmosphere, {}, 0);
            CHECK(GlCalls::pointDraws == 0);  // no cloud in front: all sprites come after
            renderer.renderAfterClouds(camera);
            renderer.renderAfterClouds(camera);  // once a frame
            CHECK(GlCalls::triangleDraws == 4);
            CHECK(GlCalls::pointDraws == 1);
            CHECK(renderer.stats().drawCalls == 5);
            CHECK(renderer.stats().models == 4);
            CHECK(renderer.stats().dots == 8);
            CHECK(renderer.stats().triangles <= 6000);
        }
    }
    renderer.clearFrame();
    CHECK(renderer.stats().drawCalls == 0);
}

TEST_CASE("traffic draw list: model or dot by the size on screen") {
    auto isModel = [](float spanM, double distNm) {
        TrafficDrawMemory memory;
        const TrafficDrawList list = listOfOne(at(1, spanM, distNm), memory);
        REQUIRE(list.count == 1);
        CHECK(list.modelCount == (list.items[0].model ? 1 : 0));
        return list.items[0].model;
    };
    CHECK(isModel(kC172SpanM, 0.65));
    CHECK_FALSE(isModel(kC172SpanM, 0.75));
    CHECK(isModel(k737SpanM, 1.75));
    CHECK_FALSE(isModel(k737SpanM, 1.85));
}

TEST_CASE("traffic draw list: 1 px of hysteresis between model and dot") {
    TrafficDrawMemory memory;
    auto modelAt = [&](double distNm) {
        const TrafficDrawList list = listOfOne(at(1, kC172SpanM, distNm), memory);
        REQUIRE(list.count == 1);
        return list.items[0].model;
    };
    CHECK(modelAt(0.65));
    CHECK(modelAt(0.775));  // 3.5 px, and it was a model
    CHECK(modelAt(0.775));
    CHECK_FALSE(modelAt(1.0));    // under 3 px
    CHECK_FALSE(modelAt(0.775));  // 3.5 px coming back: still a dot
    CHECK(modelAt(0.65));
}

TEST_CASE("traffic draw list: the model limit keeps the nearest") {
    TrafficDrawInputs in{};
    const double distNm[6] = {0.5, 0.2, 0.6, 0.3, 0.45, 0.25};
    for (int i = 0; i < 6; ++i) in[static_cast<size_t>(i)] = at(i + 1, kC172SpanM, distNm[i]);
    for (int limit : {4, 2}) {
        TrafficDrawMemory memory;
        const TrafficDrawList list = listOf(in, makeCamera(), memory, limit);
        REQUIRE(list.count == 6);
        CHECK(list.modelCount == limit);
        const int order[6] = {1, 5, 3, 4, 0, 2};  // nearest first
        for (int i = 0; i < 6; ++i) {
            CHECK(list.items[static_cast<size_t>(i)].input == order[i]);
            CHECK(list.items[static_cast<size_t>(i)].model == (i < limit));
        }
    }
}

TEST_CASE("traffic draw list: behind, beside and past the visibility are left out") {
    TrafficDrawInputs in{};
    in[0] = at(1, kC172SpanM, 0.3, 180);  // behind
    in[1] = at(2, kC172SpanM, 0.2, 70);   // beside the screen, and the nearest ahead
    in[2] = at(3, kC172SpanM, 0.4);       // seen
    in[3] = at(4, kC172SpanM, 6.0);       // past 10 km
    TrafficDrawMemory memory;
    const TrafficDrawList list = listOf(in, makeCamera(), memory, 1, 10000);
    REQUIRE(list.count == 1);
    CHECK(list.items[0].input == 2);
    CHECK(list.items[0].model);  // the one beside took no model slot
    // Turned that way it is there.
    TrafficDrawMemory other;
    CHECK(listOf(in, makeCamera(kEyeAltFt, 70), other).count == 1);
}

TEST_CASE("traffic draw list: hidden by an overcast between") {
    const CloudDeck ovc = deckOf(CloudCover::Overcast, 6000, 7000);
    CHECK(hiddenByOvercast(ovc, 5000, 8000));        // eye below, aircraft above
    CHECK(hiddenByOvercast(ovc, 8000, 5000));        // eye above, aircraft below
    CHECK(hiddenByOvercast(ovc, 5000, 6500));        // the aircraft inside
    CHECK_FALSE(hiddenByOvercast(ovc, 5000, 5500));  // both under it
    CHECK_FALSE(hiddenByOvercast(ovc, 8000, 9000));  // both above
    CHECK_FALSE(hiddenByOvercast(ovc, 6100, 5500));  // eye just inside the base
    CHECK(hiddenByOvercast(ovc, 6100, 8000));
    CHECK(hiddenByOvercast(ovc, 6500, 5500));  // eye deep inside
    CHECK_FALSE(hiddenByOvercast(deckOf(CloudCover::Broken, 6000, 7000), 5000, 8000));

    TrafficDrawInputs in{};
    in[0] = at(1, kC172SpanM, 2.0, 0, 7500);
    TrafficDrawMemory memory;
    const gfx::Camera camera = makeCamera();
    CHECK(listOf(in, camera, memory).count == 1);
    CHECK(listOf(in, camera, memory, 4, 40000, ovc).count == 0);
}

TEST_CASE("traffic model limit: down on slow seconds, up again on fast ones") {
    TrafficModelLimiter limiter;
    CHECK(limiter.limit() == 4);
    auto run = [&](double frameMs, double durS) {
        for (double ms = 0; ms < durS * 1000.0; ms += frameMs) limiter.update(frameMs);
    };
    run(33.4, 3.1);
    CHECK(limiter.limit() == 3);
    run(33.4, 3.1);
    CHECK(limiter.limit() == 2);
    run(33.4, 9.0);
    CHECK(limiter.limit() == 1);
    run(16.7, 9.0);
    CHECK(limiter.limit() == 1);
    run(16.7, 1.2);
    CHECK(limiter.limit() == 2);
    run(16.7, 25.0);
    CHECK(limiter.limit() == 4);

    TrafficModelLimiter quickFrames;  // one quick frame each second changes nothing
    for (int second = 0; second < 4; ++second) {
        for (int i = 0; i < 30; ++i) quickFrames.update(33.4);
        quickFrames.update(16.7);
    }
    CHECK(quickFrames.limit() == 3);

    TrafficModelLimiter hitch;
    for (int i = 0; i < 200; ++i) hitch.update(16.7);
    CHECK_FALSE(hitch.update(3000));
    for (int i = 0; i < 200; ++i) hitch.update(16.7);
    CHECK(hitch.limit() == 4);

    TrafficModelLimiter holds;
    for (int i = 0; i < 1000; ++i) CHECK_FALSE(holds.update(24.0));
}

TEST_CASE("traffic lights: the position lights by viewing side") {
    auto seen = [](double deg) { return positionLightsSeen(degToRad(deg)); };
    CHECK(seen(0) == (kLightRed | kLightGreen));  // dead ahead
    CHECK(seen(4) == (kLightRed | kLightGreen));
    CHECK(seen(6) == kLightGreen);
    CHECK(seen(-6) == kLightRed);
    CHECK(seen(90) == kLightGreen);
    CHECK(seen(-90) == kLightRed);
    CHECK(seen(109.9) == kLightGreen);
    CHECK(seen(110.1) == kLightTail);
    CHECK(seen(-110.1) == kLightTail);
    CHECK(seen(180) == kLightTail);
    CHECK(seen(270) == kLightRed);

    // Through the sprites: 0.5 NM north of the eye, heading south (seen from ahead), east (from its
    // right), west (from its left) and north (from behind), at night between two strobe flashes.
    struct Seen {
        int red = 0, green = 0, white = 0;
    };
    const gfx::Camera camera = makeCamera();
    TrafficSpriteLook look;
    look.lightsOn = 1;
    look.nightFactor = 1;
    look.clockS = 0.882;  // id 1: half a second after the first flash
    REQUIRE_FALSE(strobeOn(1, look.clockS));
    auto lights = [&](double headingTrueDeg) {
        TrafficDrawInputs in{};
        in[0] = at(1, k737SpanM, 0.5, 0, kEyeAltFt, headingTrueDeg);
        TrafficDrawMemory memory;
        std::array<TrafficSprite, kMaxTrafficSprites> sprites{};
        const int n = buildTrafficSprites(in, listOf(in, camera, memory), camera, kViewH, look,
                                          sprites.data(), kMaxTrafficSprites);
        Seen s;
        for (int i = 0; i < n; ++i) {
            const float* c = sprites[static_cast<size_t>(i)].rgba;
            CHECK(c[3] == 0);  // additive
            if (c[0] > 2 * c[1])
                ++s.red;
            else if (c[1] > 2 * c[0])
                ++s.green;
            else
                ++s.white;
        }
        return s;
    };
    const Seen ahead = lights(180), fromRight = lights(90), fromLeft = lights(270),
               behind = lights(0);
    CHECK(ahead.red == 1);
    CHECK(ahead.green == 1);
    CHECK(ahead.white == 1);  // the landing light
    CHECK(fromRight.green == 1);
    CHECK(fromRight.red + fromRight.white == 0);
    CHECK(fromLeft.red == 1);
    CHECK(fromLeft.green + fromLeft.white == 0);
    CHECK(behind.white == 1);  // the tail light
    CHECK(behind.red + behind.green == 0);

    look.lightsOn = 0;  // by day: no lights, only the dot still under a 14 px model
    look.nightFactor = 0;
    TrafficDrawInputs in{};
    in[0] = at(1, k737SpanM, 0.5, 0, kEyeAltFt, 180);
    TrafficDrawMemory memory;
    std::array<TrafficSprite, kMaxTrafficSprites> sprites{};
    REQUIRE(buildTrafficSprites(in, listOf(in, camera, memory), camera, kViewH, look,
                                sprites.data(), kMaxTrafficSprites) == 1);
    CHECK(sprites[0].rgba[0] + sprites[0].rgba[1] + sprites[0].rgba[2] == 0);  // darkens
    CHECK(sprites[0].rgba[3] > 0);
    CHECK(trafficLightsOn(10) == 0);
    CHECK(trafficLightsOn(3) == 0);
    CHECK(trafficLightsOn(0) == doctest::Approx(0.5f));
    CHECK(trafficLightsOn(-3) == 1);
}

TEST_CASE("traffic lights: strobes and the landing light") {
    for (std::uint32_t id : {1u, 2u, 7u}) {
        int flashes = 0, onMs = 0;
        bool was = strobeOn(id, 99.9995);
        for (int ms = 0; ms < 1000; ++ms) {
            const bool on = strobeOn(id, 100.0 + ms * 1e-3);
            if (on && !was) ++flashes;
            if (on) ++onMs;
            was = on;
        }
        CHECK(flashes == 2);
        CHECK(onMs == doctest::Approx(160).epsilon(0.03));
    }
    int differ = 0;
    for (int ms = 0; ms < 1000; ms += 10)
        if (strobeOn(1, ms * 1e-3) != strobeOn(2, ms * 1e-3)) ++differ;
    CHECK(differ > 0);

    CHECK(landingLightStrength(5000, 0) == 1);
    CHECK(landingLightStrength(5000, degToRad(8)) == 1);
    CHECK(landingLightStrength(5000, degToRad(16.5)) == doctest::Approx(0.5f));
    CHECK(landingLightStrength(5000, degToRad(25)) == 0);
    CHECK(landingLightStrength(5000, degToRad(180)) == 0);
    CHECK(landingLightStrength(10000, 0) == 0);
    CHECK(landingLightStrength(12000, 0) == 0);
}

TEST_CASE("traffic sprites: moved along the line of sight, faded into the model") {
    const gfx::Camera camera = makeCamera();
    TrafficSpriteLook night;
    night.lightsOn = 1;
    night.clockS = 0.382;  // id 1: the strobe is on
    REQUIRE(strobeOn(1, night.clockS));
    TrafficDrawInputs in{};
    in[0] = at(1, k737SpanM, 0.5, 3, kEyeAltFt + 200, 180);
    TrafficDrawMemory memory;
    const TrafficDrawList list = listOf(in, camera, memory);
    std::array<TrafficSprite, kMaxTrafficSprites> sprites{};
    const int n =
        buildTrafficSprites(in, list, camera, kViewH, night, sprites.data(), kMaxTrafficSprites);
    REQUIRE(n >= 5);  // the dot still under the model, red, green, strobe, landing light

    const traffic::TrafficPose& pose = in[0].pose;
    const Mat3d bodyToEcef = nedToEcef(pose.latDeg, pose.lonDeg) *
                             bodyToNed(pose.rollRad, pose.pitchRad, pose.headingTrueRad);
    const Ecef centre = geodeticToEcef({pose.latDeg, pose.lonDeg, ftToM(pose.altMslFt)});
    const Ecef& eye = camera.eyeEcef();
    const Vec3d rel{centre.x - eye.x, centre.y - eye.y, centre.z - eye.z};
    const double centreDepthM = -camera.ecefDirToEye(rel).z;
    // Where the lights are on the aircraft, and so on the screen.
    const std::array<double, 3> places[5] = {
        {0, -0.5, 0}, {0, 0.5, 0}, {-0.5, 0, 0}, {0, 0, 0}, {0.3, 0, 0}};
    double lastDepthM = 1e12;
    for (int i = 0; i < n; ++i) {
        const TrafficSprite& s = sprites[static_cast<size_t>(i)];
        const Vec3d e = camera.ecefDirToEye({s.posM[0], s.posM[1], s.posM[2]});
        const double depthM = -e.z;
        CHECK(depthM < centreDepthM - 0.5 * k737SpanM);  // in front of the model
        CHECK(depthM <= lastDepthM);
        lastDepthM = depthM;
        double nearest = 1e12;
        for (const std::array<double, 3>& place : places) {
            const Vec3d off = bodyToEcef * Vec3d{place[0] * k737SpanM, place[1] * k737SpanM,
                                                 place[2] * k737SpanM};
            const Vec3d w = camera.ecefDirToEye({rel.x + off.x, rel.y + off.y, rel.z + off.z});
            nearest =
                std::min(nearest, std::hypot(e.x / depthM - w.x / -w.z, e.y / depthM - w.y / -w.z));
        }
        CHECK(nearest < 2e-5);  // under 0.01 px
    }
    CHECK(buildTrafficSprites(in, list, camera, kViewH, night, sprites.data(), 3) == 3);

    // By day the only sprite is the dot; on a model it fades out from 4 to 20 px of a 480-line
    // view. px480 gives the distance; viewH is the view it is drawn in.
    auto dot = [&](double px480, int viewH) {
        TrafficDrawInputs one{};
        const double distNm = mToNm(kC172SpanM * trafficFocalPx(camera, kViewH) / px480);
        one[0] = at(1, kC172SpanM, distNm);
        TrafficDrawMemory fresh;
        TrafficDrawList l;
        buildDrawList(one, camera, viewH, 40000, {}, kMaxTrafficModels, fresh, l);
        const int count =
            buildTrafficSprites(one, l, camera, viewH, {}, sprites.data(), kMaxTrafficSprites);
        return count == 1 ? sprites[0] : TrafficSprite{};
    };
    CHECK(dot(2.0, kViewH).rgba[3] == doctest::Approx(0.55).epsilon(0.02));
    CHECK(dot(4.1, kViewH).rgba[3] == doctest::Approx(0.55).epsilon(0.02));
    CHECK(dot(12, kViewH).rgba[3] == doctest::Approx(0.275).epsilon(0.02));
    CHECK(dot(20.5, kViewH).rgba[3] == 0);
    CHECK(dot(12, 960).rgba[3] == doctest::Approx(dot(12, kViewH).rgba[3]));
    CHECK(dot(12, 960).sizePx == doctest::Approx(2 * dot(12, kViewH).sizePx));
}

TEST_CASE("traffic map symbols: height text, arrow, the nearest 8 within 10 NM") {
    auto text = [](double diffFt) {
        char buf[6];
        trafficHeightText(diffFt, buf, sizeof buf);
        return std::string(buf);
    };
    CHECK(text(500) == "+05");
    CHECK(text(-1200) == "-12");
    CHECK(text(0) == "00");
    CHECK(text(49) == "00");
    CHECK(text(-49) == "00");
    CHECK(text(12000) == "+120");
    CHECK(trafficTrend(800) == 1);
    CHECK(trafficTrend(-800) == -1);
    CHECK(trafficTrend(300) == 0);
    CHECK(trafficTrend(-300) == 0);

    TrafficDrawInputs in{};
    for (int i = 0; i < 12; ++i)  // 0.9 .. 10.8 NM, the farthest in the first slot
        in[static_cast<size_t>(i)] = at(i + 1, kC172SpanM, (12 - i) * 0.9, 30.0 * i, 5500);
    in[11].pose.vsFpm = -700;
    const TrafficSymbols s = trafficSymbols(in, 40, -100, kEyeAltFt);
    REQUIRE(s.count == 8);
    for (int i = 0; i < 8; ++i)
        CHECK(s.items[static_cast<size_t>(i)].distNm ==
              doctest::Approx((i + 1) * 0.9).epsilon(0.01));
    CHECK(std::string(s.items[0].heightText) == "+05");
    CHECK(s.items[0].trend == -1);
    TrafficDrawInputs far{};
    far[0] = at(1, kC172SpanM, 10.5);
    far[1] = at(2, kC172SpanM, 9.5);
    CHECK(trafficSymbols(far, 40, -100, kEyeAltFt).count == 1);
}

TEST_CASE("traffic map symbols: drawn on the map page and the mini nav") {
    gfx::GlApi api = countingGl();
    api.Viewport = [](gfx::GLint, gfx::GLint, gfx::GLsizei, gfx::GLsizei) {};
    Renderer2D r(api, gfx::GlFlavor::Es2);  // not initialised: it records and counts only
    const SyntheticNavDb db;
    AircraftState ac;
    ac.latDeg = 40;
    ac.lonDeg = -100;
    ac.altMslFt = kEyeAltFt;
    const NavState nav;
    TrafficDrawInputs in{};
    in[0] = at(1, kC172SpanM, 1.0, 30, 6000);
    in[0].pose.vsFpm = 800;
    const TrafficSymbols symbols = trafficSymbols(in, ac.latDeg, ac.lonDeg, ac.altMslFt);
    REQUIRE(symbols.count == 1);
    auto vertices = [&](auto draw) {
        r.begin(640, 480);
        draw();
        r.end();
        return r.stats().vertices;
    };
    MapPage page;
    const int bare = vertices([&] { page.draw(r, ac, nav, nullptr, db, 0); });
    CHECK(vertices([&] { page.draw(r, ac, nav, nullptr, db, 0, &symbols); }) > bare);
    const MiniNav miniNav;
    const int inset = vertices([&] { miniNav.draw(r, ac, nav, nullptr, 5); });
    CHECK(vertices([&] { miniNav.draw(r, ac, nav, nullptr, 5, &symbols); }) > inset);
}

TEST_CASE("traffic map symbols: a height that would cover another symbol is left out") {
    gfx::GlApi api = countingGl();
    api.Viewport = [](gfx::GLint, gfx::GLint, gfx::GLsizei, gfx::GLsizei) {};
    Renderer2D r(api, gfx::GlFlavor::Es2);
    const SyntheticNavDb db;
    AircraftState ac;
    ac.latDeg = 40;
    ac.lonDeg = -100;
    ac.altMslFt = kEyeAltFt;
    const NavState nav;
    // Level and above, 2 NM out: a second one 0.6 NM north of the first is where the first's
    // height would go; far apart, both heights fit.
    const TrafficDrawInput first = at(1, kC172SpanM, 2.0, 60, 6000);
    TrafficDrawInput north = first;
    north.id = 2;
    destinationPoint(first.pose.latDeg, first.pose.lonDeg, 0, nmToM(0.6), north.pose.latDeg,
                     north.pose.lonDeg);
    auto symbolsOf = [&](const TrafficDrawInput& a, const TrafficDrawInput& b) {
        TrafficDrawInputs in{};
        in[0] = a;
        in[1] = b;
        return trafficSymbols(in, ac.latDeg, ac.lonDeg, ac.altMslFt);
    };
    const TrafficSymbols none = symbolsOf({}, {});
    const TrafficSymbols one = symbolsOf(first, {});
    const TrafficSymbols apart = symbolsOf(first, at(2, kC172SpanM, 2.2, 300, 6000));
    const TrafficSymbols stacked = symbolsOf(first, north);

    MapPage page;
    const MiniNav miniNav;
    for (bool onMap : {true, false}) {
        auto vertices = [&](const TrafficSymbols& symbols) {
            r.begin(640, 480);
            if (onMap)
                page.draw(r, ac, nav, nullptr, db, 0, &symbols);
            else
                miniNav.draw(r, ac, nav, nullptr, 5, &symbols);
            r.end();
            return r.stats().vertices;
        };
        const int bare = vertices(none), single = vertices(one) - bare;
        CHECK(vertices(apart) - bare == 2 * single);
        CHECK(vertices(stacked) - bare > single);  // both diamonds, one height
        CHECK(vertices(stacked) - bare < 2 * single);
    }
}

TEST_CASE("traffic sprites: before the clouds only where a cloud can cover them") {
    const gfx::Camera camera = makeCamera();  // at 5,000 ft
    const CloudDeck broken = deckOf(CloudCover::Broken, 5100, 6500);
    TrafficDrawInputs in{};
    in[0] = at(1, kC172SpanM, 2.0, 5, 5400);   // behind the cloud base
    in[1] = at(2, kC172SpanM, 2.2, -5, 4500);  // under it, the cloud behind
    TrafficDrawMemory memory;
    std::array<TrafficSprite, kMaxTrafficSprites> sprites{};
    auto before = [&](const CloudDeck& clouds) {
        const TrafficDrawList list = listOf(in, camera, memory, 4, 40000, clouds);
        int cloudSprites = -1;
        CHECK(buildTrafficSprites(in, list, camera, kViewH, {}, sprites.data(), kMaxTrafficSprites,
                                  &cloudSprites) == 2);
        return cloudSprites;
    };
    CHECK(before({}) == 0);
    CHECK(before(broken) == 1);
    CHECK(sprites[0].posM[0] != sprites[1].posM[0]);
    CHECK(before(deckOf(CloudCover::Broken, 6000, 7000)) == 0);  // above both
    CHECK(before(deckOf(CloudCover::Broken, 4900, 5200)) == 2);  // the eye inside: fades all

    const gfx::GlApi api = countingGl();
    TrafficRenderer renderer(api, gfx::GlFlavor::Es2);
    REQUIRE(renderer.init());
    renderer.setTypes(kAllKinds);
    const Atmosphere atmosphere;
    GlCalls::reset();
    renderer.render(camera, 640, kViewH, in, 4, atmosphere, broken, 0);
    CHECK(GlCalls::pointDraws == 1);
    renderer.renderAfterClouds(camera);
    CHECK(GlCalls::pointDraws == 2);
    CHECK(GlCalls::subData == 1);
}

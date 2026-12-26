// W9c: the city renderer's tile logic (world/CityBlocks.h): which tiles it builds, frees, rebuilds
// and draws, its budgets, and the GL state it leaves behind. On a fake GL that counts.
#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <numeric>
#include <set>
#include <string>
#include <vector>

#include "core/Units.h"
#include "world/CityBlocks.h"

using namespace fsim;
using namespace fsim::gfx;
using namespace fsim::world;
using fsim::terrain::TileId;

namespace {

constexpr double kMPerDeg = kEarthRadiusM * kRadPerDeg;
constexpr double kLatDeg = 45.5, kLonDeg = -122.6;
constexpr int kIndicesPerBox = 3 * kCityBoxTriangles;

// What reached GL.
struct Log {
    static inline GLuint nextId = 1;
    static inline std::set<GLuint> live;  // buffers
    static inline std::set<GLuint> attribs;
    static inline bool depthWrites = true, blend = false, cull = false;
    static inline std::vector<GLsizei> draws;  // index counts
    static inline float show = 0, night = 0;   // uView
    static void reset() {
        nextId = 1;
        live.clear();
        attribs.clear();
        depthWrites = true;
        blend = cull = false;
        draws.clear();
        show = night = 0;
    }
};
constexpr GLint kViewLocation = 8;

GlApi fakeGl() {
    Log::reset();
    GlApi gl;
    gl.Enable = [](GLenum cap) {
        if (cap == GL_BLEND) Log::blend = true;
        if (cap == GL_CULL_FACE) Log::cull = true;
    };
    gl.Disable = [](GLenum cap) {
        if (cap == GL_BLEND) Log::blend = false;
        if (cap == GL_CULL_FACE) Log::cull = false;
    };
    gl.DepthFunc = [](GLenum) {};
    gl.DepthMask = [](GLboolean on) { Log::depthWrites = on != 0; };
    gl.BlendFunc = [](GLenum, GLenum) {};
    gl.GenBuffers = [](GLsizei n, GLuint* b) {
        for (GLsizei i = 0; i < n; ++i) Log::live.insert(b[i] = Log::nextId++);
    };
    gl.DeleteBuffers = [](GLsizei n, const GLuint* b) {
        for (GLsizei i = 0; i < n; ++i) CHECK(Log::live.erase(b[i]) == 1);
    };
    gl.BindBuffer = [](GLenum, GLuint) {};
    gl.BufferData = [](GLenum, GLsizeiptr, const void*, GLenum) {};
    gl.CreateShader = [](GLenum) -> GLuint { return 1; };
    gl.ShaderSource = [](GLuint, GLsizei, const GLchar* const*, const GLint*) {};
    gl.CompileShader = [](GLuint) {};
    gl.GetShaderiv = [](GLuint, GLenum, GLint* p) { *p = 1; };
    gl.GetShaderInfoLog = [](GLuint, GLsizei, GLsizei*, GLchar*) {};
    gl.DeleteShader = [](GLuint) {};
    gl.CreateProgram = []() -> GLuint { return 3; };
    gl.AttachShader = [](GLuint, GLuint) {};
    gl.BindAttribLocation = [](GLuint, GLuint, const GLchar*) {};
    gl.LinkProgram = [](GLuint) {};
    gl.GetProgramiv = [](GLuint, GLenum, GLint* p) { *p = 1; };
    gl.GetProgramInfoLog = [](GLuint, GLsizei, GLsizei*, GLchar*) {};
    gl.UseProgram = [](GLuint) {};
    gl.DeleteProgram = [](GLuint) {};
    gl.GetUniformLocation = [](GLuint, const GLchar* name) -> GLint {
        return std::string(name) == "uView" ? kViewLocation : 0;
    };
    gl.Uniform1f = [](GLint, GLfloat) {};
    gl.Uniform3f = [](GLint where, GLfloat x, GLfloat y, GLfloat) {
        if (where == kViewLocation) Log::show = x, Log::night = y;
    };
    gl.UniformMatrix4fv = [](GLint, GLsizei, GLboolean, const GLfloat*) {};
    gl.EnableVertexAttribArray = [](GLuint i) { Log::attribs.insert(i); };
    gl.DisableVertexAttribArray = [](GLuint i) { Log::attribs.erase(i); };
    gl.VertexAttribPointer = [](GLuint, GLint, GLenum, GLboolean, GLsizei, const void*) {};
    gl.DrawElements = [](GLenum, GLsizei count, GLenum, const void*) {
        Log::draws.push_back(count);
    };
    return gl;
}

// Flat ground at a height and of a kind the test sets; remembers what was asked.
struct Ground : TerrainQuery {
    float heightM = 0;
    LandClass land = LandClass::Urban;
    std::function<bool(double, double)> ready = [](double, double) { return true; };
    mutable int heightCalls = 0, landCalls = 0;
    mutable std::vector<TileId> landTiles;  // one entry per run of questions about one tile

    float elevationM(double, double) const override {
        ++heightCalls;
        return heightM;
    }
    LandClass landClass(double latDeg, double lonDeg) const override {
        ++landCalls;
        const TileId id = terrain::tileAt(kCityTileLevel, latDeg, lonDeg);
        if (landTiles.empty() || landTiles.back() != id) landTiles.push_back(id);
        return land;
    }
    void addFlattenArea(const FlattenArea&) override {}
    void clearFlattenAreas() override {}
    void prefetch(double, double, float) override {}
    bool isDetailReady(double latDeg, double lonDeg) const override {
        return ready(latDeg, lonDeg);
    }
};

struct Pose {
    double latDeg = kLatDeg, lonDeg = kLonDeg, aglM = 300;
    double headingDeg = 0, pitchDeg = 0, bankDeg = 0;
};

struct Scene {
    GlApi gl = fakeGl();
    Ground ground;
    Atmosphere atmosphere;
    Camera camera;
    CityBlocks city{gl, GlFlavor::Es2};
    Pose pose;

    Scene() {
        REQUIRE(city.init());
        city.setTerrain(&ground);
        camera.setViewport(640, 480);
        atmosphere.setVisibilityM(200000);
        setTime("2026-06-21T20:00:00");  // noon in Portland
        look(Pose{});
    }
    void setTime(const char* utc) {
        REQUIRE(atmosphere.setUtcText(utc));
        atmosphere.setObserver(kLatDeg, kLonDeg, 600);
    }
    void look(const Pose& p) {
        pose = p;
        AircraftState s;
        s.latDeg = p.latDeg;
        s.lonDeg = p.lonDeg;
        s.altMslFt = static_cast<float>(mToFt(ground.heightM + p.aglM));
        s.altAglFt = static_cast<float>(mToFt(p.aglM));
        s.headingTrueRad = static_cast<float>(degToRad(p.headingDeg));
        s.pitchRad = static_cast<float>(degToRad(p.pitchDeg));
        s.rollRad = static_cast<float>(degToRad(p.bankDeg));
        camera.setPoseFromAircraft(s);
    }
    void frame() {
        Log::draws.clear();
        ground.heightCalls = ground.landCalls = 0;
        city.render(camera, atmosphere);
    }
    void frames(int n) {
        for (int i = 0; i < n; ++i) frame();
    }
    const CityStats& stats() const { return city.stats(); }
};

std::vector<TileId> tilesWithin(double latDeg, double lonDeg, double radiusM) {
    std::vector<TileId> out;
    terrain::tilesIntersectingCircle(kCityTileLevel, latDeg, lonDeg, radiusM, out);
    return out;
}
int inRange(const Pose& p) {
    return static_cast<int>(tilesWithin(p.latDeg, p.lonDeg, CityDetail{}.rangeM).size());
}
bool handedBack() {
    return Log::depthWrites && !Log::blend && !Log::cull && Log::attribs.empty();
}
bool drawsAreBoxPrefixes() {
    return std::all_of(Log::draws.begin(), Log::draws.end(),
                       [](GLsizei n) { return n > 0 && n % kIndicesPerBox == 0; });
}
long indicesDrawn() {
    return std::accumulate(Log::draws.begin(), Log::draws.end(), 0L);
}

}  // namespace

TEST_CASE("city renderer: one tile is built per frame, the nearest first, until all are") {
    Scene s;
    const int want = inRange(s.pose);
    REQUIRE(want > 40);
    REQUIRE(want < CityBlocks::kMaxTiles);

    for (int i = 0; i < want + 20; ++i) {
        const int before = s.stats().builds;
        s.frame();
        REQUIRE(s.stats().builds - before == (i < want ? 1 : 0));
    }
    CHECK(s.stats().tilesHeld == want);
    CHECK(Log::live.size() == static_cast<std::size_t>(2 * want));
    REQUIRE(s.ground.landTiles.size() == static_cast<std::size_t>(want));
    double lastM = 0;
    for (const TileId& id : s.ground.landTiles) {
        const double distM =
            terrain::distToTileM(id, s.camera.eyeGeo().latDeg, s.camera.eyeGeo().lonDeg);
        CHECK(distM >= lastM - 1);
        CHECK(distM <= 4001);
        lastM = distM;
    }

    // Everything is there: no land class is asked, and only a few heights.
    for (int i = 0; i < 20; ++i) {
        s.frame();
        CHECK(s.ground.landCalls == 0);
        CHECK(s.ground.heightCalls <= CityBlocks::kGroundChecksPerFrame + 1);
    }
}

TEST_CASE("city renderer: a tile waits for its terrain in full detail") {
    Scene s;
    const int want = inRange(s.pose);
    s.ground.ready = [](double, double) { return false; };
    s.frames(want + 10);
    CHECK(s.stats().builds == 0);
    CHECK(s.ground.landTiles.empty());
    CHECK(Log::live.empty());

    // Only the ground north of the camera is there: its tiles are built, the others wait.
    s.ground.ready = [](double latDeg, double) { return latDeg > kLatDeg; };
    s.frames(want + 10);
    const int north = s.stats().builds;
    CHECK(north > 0);
    CHECK(north < want);
    for (const TileId& id : s.ground.landTiles) CHECK(terrain::bounds(id).centerLatDeg() > kLatDeg);

    s.ground.ready = [](double, double) { return true; };
    s.frames(want + 10);
    CHECK(s.stats().builds == want);
    CHECK(s.stats().tilesHeld == want);
}

TEST_CASE("city renderer: tiles are freed beyond 1.3 times the range, with their buffers") {
    {
        Scene s;
        s.frames(inRange(s.pose) + 10);
        const std::vector<TileId> first = tilesWithin(kLatDeg, kLonDeg, 4000);

        Pose east = s.pose;
        east.lonDeg += 8000 / (kMPerDeg * std::cos(degToRad(kLatDeg)));
        s.look(east);
        std::set<TileId> held;
        for (const TileId& id : first)
            if (terrain::distToTileM(id, s.camera.eyeGeo().latDeg, s.camera.eyeGeo().lonDeg) <=
                1.3 * 4000)
                held.insert(id);
        CHECK(held.size() < first.size());  // some are freed ...
        CHECK(held.size() > 0);             // ... and some beyond the range are kept
        for (const TileId& id :
             tilesWithin(s.camera.eyeGeo().latDeg, s.camera.eyeGeo().lonDeg, 4000))
            held.insert(id);
        s.frames(inRange(east) + 10);
        CHECK(s.stats().tilesHeld == static_cast<int>(held.size()));
        CHECK(Log::live.size() == 2 * held.size());

        Pose away = s.pose;
        away.latDeg += 40000 / kMPerDeg;
        s.look(away);
        s.frame();
        CHECK(s.stats().tilesHeld == 1);  // the first of the new ones
        CHECK(Log::live.size() == 2);
    }
    CHECK(Log::live.empty());
}

TEST_CASE("city renderer: range 0 or no terrain frees everything and draws nothing") {
    Scene s;
    const int want = inRange(s.pose);
    s.frames(want + 5);
    REQUIRE_FALSE(Log::draws.empty());

    CityConfig off;
    off.detail.rangeM = 0;
    s.city.setConfig(off);
    CHECK(Log::live.empty());
    CHECK(s.stats().tilesHeld == 0);
    for (int i = 0; i < 10; ++i) {
        s.frame();
        CHECK(Log::draws.empty());
        CHECK(s.ground.heightCalls == 0);
        CHECK(s.ground.landCalls == 0);
    }

    s.city.setConfig(CityConfig{});
    s.frames(want + 5);
    CHECK(s.stats().tilesHeld == want);
    CHECK_FALSE(Log::draws.empty());

    s.city.setTerrain(nullptr);
    CHECK(Log::live.empty());
    s.frame();
    CHECK(Log::draws.empty());
    CHECK(s.stats().drawCalls == 0);
    CHECK(s.stats().triangles == 0);
}

TEST_CASE("city renderer: an endless city stays within 8,000 triangles and 24 draws") {
    Scene s;
    const double degLat = 1 / kMPerDeg;
    const Pose places[] = {{kLatDeg, kLonDeg},
                           {kLatDeg + 470 * degLat, kLonDeg - 0.0131},
                           {kLatDeg - 2100 * degLat, kLonDeg + 0.0247}};
    for (const Pose& place : places) {
        s.look(place);
        s.frames(inRange(place) + 40);
        const int builds = s.stats().builds;
        for (const double aglM : {20.0, 100.0, 300.0, 600.0, 900.0}) {
            for (double headingDeg = 0; headingDeg < 360; headingDeg += 45) {
                for (const double pitchDeg : {-60.0, -20.0, -5.0, 0.0, 15.0}) {
                    for (const double bankDeg : {-60.0, 0.0, 30.0}) {
                        Pose p = place;
                        p.aglM = aglM;
                        p.headingDeg = headingDeg;
                        p.pitchDeg = pitchDeg;
                        p.bankDeg = bankDeg;
                        s.look(p);
                        s.frame();
                        CAPTURE(aglM);
                        CAPTURE(headingDeg);
                        CAPTURE(pitchDeg);
                        CAPTURE(bankDeg);
                        CHECK(s.stats().triangles <= CityBlocks::kMaxTrianglesDrawn);
                        CHECK(s.stats().tilesDrawn <= CityBlocks::kMaxTilesDrawn);
                        CHECK(s.stats().drawCalls == s.stats().tilesDrawn);
                        CHECK(Log::draws.size() == static_cast<std::size_t>(s.stats().drawCalls));
                        CHECK(drawsAreBoxPrefixes());
                        CHECK(indicesDrawn() == 3L * s.stats().triangles);
                        CHECK(s.stats().triangles == kCityBoxTriangles * s.stats().boxes);
                        if (aglM <= 300 && pitchDeg == 0 && bankDeg == 0)
                            CHECK(s.stats().boxes > 0);
                    }
                }
            }
        }
        CHECK(s.stats().builds == builds);
    }
}

TEST_CASE("city renderer: at the budget, the tile that would go over draws what fits") {
    Scene s;
    CityConfig config;
    config.detail.fullDetailM = config.detail.rangeM;  // every box as far as the range
    s.city.setConfig(config);
    s.frames(inRange(s.pose) + 5);
    CHECK(s.stats().limited);
    CHECK(s.stats().limitedFrames > 0);
    CHECK(s.stats().triangles == CityBlocks::kMaxTrianglesDrawn);
    CHECK(s.stats().tilesDrawn < CityBlocks::kMaxTilesDrawn);
    CHECK(drawsAreBoxPrefixes());
}

TEST_CASE("city renderer: the fog's visibility hides the tiles beyond it") {
    Scene s;
    s.frames(inRange(s.pose) + 5);
    const int clear = s.stats().triangles;
    s.atmosphere.setVisibilityM(1000);
    s.frame();
    CHECK(s.stats().triangles > 0);
    CHECK(s.stats().triangles < clear);
}

TEST_CASE("city renderer: nothing above 3,000 ft, no tile built above 3,500 ft") {
    Scene s;
    Pose p = s.pose;
    const int want = inRange(p);
    const auto at = [&](double aglFt) {
        p.aglM = ftToM(aglFt);
        s.look(p);
    };
    at(3600);
    s.frames(20);
    CHECK(s.stats().builds == 0);
    CHECK(Log::live.empty());

    at(3100);
    s.frames(want + 5);
    CHECK(s.stats().builds == want);
    CHECK(Log::draws.empty());
    CHECK(s.stats().triangles == 0);

    at(2750);
    s.frame();
    CHECK_FALSE(Log::draws.empty());
    CHECK(Log::show == doctest::Approx(0.5).epsilon(0.02));
    at(1000);
    s.frame();
    CHECK(Log::show == 1.0f);
    at(3010);
    s.frame();
    CHECK(Log::draws.empty());

    // Away and high: nothing is built; on the way down the new tiles are.
    p.latDeg += 30000 / kMPerDeg;
    at(3600);
    for (int i = 0; i < 20; ++i) {
        s.frame();
        CHECK(s.ground.landCalls == 0);
    }
    CHECK(s.stats().builds == want);
    at(3000);
    s.frames(inRange(p) + 5);
    CHECK(s.stats().builds == want + inRange(p));
    CHECK(s.stats().tilesHeld == inRange(p));
}

TEST_CASE("city renderer: a tile is built again, once, when the ground under it moves") {
    Scene s;
    CityConfig config;
    config.rebuildEveryS = 0;
    s.city.setConfig(config);
    const int want = inRange(s.pose);
    s.frames(want + 5);
    REQUIRE(s.stats().builds == want);

    s.ground.heightM = 0.5f;
    s.frames(4 * want);
    CHECK(s.stats().rebuilds == 0);

    // Not while the terrain under the tiles is not there in full.
    s.ground.ready = [](double, double) { return false; };
    s.ground.heightM = 5.5f;
    s.frames(4 * want);
    CHECK(s.stats().rebuilds == 0);

    s.ground.ready = [](double, double) { return true; };
    for (int i = 0; i < 4 * want; ++i) {
        const int before = s.stats().rebuilds;
        s.frame();
        CHECK(s.stats().rebuilds - before <= 1);
        CHECK(s.ground.heightCalls >= 1);
    }
    CHECK(s.stats().rebuilds == want);
    CHECK(s.stats().builds == want);
    CHECK(s.stats().tilesHeld == want);
    CHECK(Log::live.size() == static_cast<std::size_t>(2 * want));
}

TEST_CASE("city renderer: open country is looked at once and holds no buffers") {
    Scene s;
    s.ground.land = LandClass::Water;
    const int want = inRange(s.pose);
    s.frames(want + 5);
    CHECK(s.ground.landTiles.size() == static_cast<std::size_t>(want));
    CHECK(s.stats().builds == 0);
    CHECK(s.stats().tilesHeld == 0);
    CHECK(Log::live.empty());
    CHECK(Log::draws.empty());
    for (int i = 0; i < 20; ++i) {
        s.frame();
        CHECK(s.ground.landCalls == 0);
        CHECK(s.ground.heightCalls == 1);  // under the camera
    }
}

TEST_CASE("city renderer: the GL state is handed back, and the windows are lit at night") {
    Scene s;
    s.frames(inRange(s.pose) + 5);
    CHECK_FALSE(Log::draws.empty());
    CHECK(handedBack());
    CHECK(Log::night == 0);

    s.setTime("2026-06-22T08:00:00");  // 1 a.m.
    s.frame();
    CHECK_FALSE(Log::draws.empty());
    CHECK(Log::night > 0.5f);
    CHECK(handedBack());

    s.city.clearFrame();
    CHECK(s.stats().drawCalls == 0);
    CHECK(s.stats().triangles == 0);
    CHECK(s.stats().tilesHeld > 0);
    CHECK(s.stats().summary().rfind("city: ", 0) == 0);
}

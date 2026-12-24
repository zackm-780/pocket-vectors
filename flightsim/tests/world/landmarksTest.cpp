// W9b: the landmark renderer's cell logic (world/Landmarks.h): which cells it builds, frees,
// rebuilds and draws, and the GL state it leaves behind. On a fake GL that counts.
#include <doctest/doctest.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "core/Units.h"
#include "world/Landmarks.h"

using namespace fsim;
using namespace fsim::gfx;
using namespace fsim::world;
namespace fs = std::filesystem;

namespace {

using CellId = std::pair<int, int>;  // row, column, as ObstacleDb counts them

CellId cellAt(double latDeg, double lonDeg) {
    return {static_cast<int>(std::floor((latDeg + 90) / ObstacleDb::kCellDeg)),
            static_cast<int>(std::floor((lonDeg + 180) / ObstacleDb::kCellDeg))};
}

// Metres from a place to the nearest point of a cell's box.
double cellM(const CellId& c, const GeoPos& from) {
    const double south = c.first * ObstacleDb::kCellDeg - 90;
    const double west = c.second * ObstacleDb::kCellDeg - 180;
    const double lat = std::clamp(from.latDeg, south, south + ObstacleDb::kCellDeg);
    const double lon = std::clamp(from.lonDeg, west, west + ObstacleDb::kCellDeg);
    const double mPerDeg = kEarthRadiusM * kRadPerDeg;
    return std::hypot((lat - from.latDeg) * mPerDeg,
                      (lon - from.lonDeg) * mPerDeg * std::cos(degToRad(from.latDeg)));
}

// What reached GL.
struct Log {
    static inline GLuint nextId = 1;
    static inline std::set<GLuint> live;  // buffers
    static inline bool depthWrites = true, blend = false, cull = false;
    static inline int elementDraws = 0, pointDraws = 0;
    static inline std::vector<CellId> drawn;  // by the "up" each cell is drawn with
    static void reset() {
        nextId = 1;
        live.clear();
        depthWrites = true;
        blend = cull = false;
        elementDraws = pointDraws = 0;
        drawn.clear();
    }
};
constexpr GLint kUpLocation = 7;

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
        return std::strcmp(name, "uUp") == 0 ? kUpLocation : 0;
    };
    gl.Uniform1f = [](GLint, GLfloat) {};
    gl.Uniform3f = [](GLint where, GLfloat x, GLfloat y, GLfloat z) {
        if (where == kUpLocation)
            Log::drawn.push_back(
                cellAt(radToDeg(std::asin(static_cast<double>(z))), radToDeg(std::atan2(y, x))));
    };
    gl.Uniform4f = [](GLint, GLfloat, GLfloat, GLfloat, GLfloat) {};
    gl.UniformMatrix4fv = [](GLint, GLsizei, GLboolean, const GLfloat*) {};
    gl.EnableVertexAttribArray = [](GLuint) {};
    gl.DisableVertexAttribArray = [](GLuint) {};
    gl.VertexAttribPointer = [](GLuint, GLint, GLenum, GLboolean, GLsizei, const void*) {};
    gl.DrawArrays = [](GLenum mode, GLint, GLsizei) {
        CHECK(mode == GL_POINTS);
        ++Log::pointDraws;
    };
    gl.DrawElements = [](GLenum, GLsizei, GLenum, const void*) { ++Log::elementDraws; };
    return gl;
}

// Flat ground at a height the test sets; remembers what was asked.
struct Ground : TerrainQuery {
    float heightM = 0;
    mutable std::vector<CellId> asked;
    float elevationM(double latDeg, double lonDeg) const override {
        asked.push_back(cellAt(latDeg, lonDeg));
        return heightM;
    }
    LandClass landClass(double, double) const override { return LandClass{}; }
    void addFlattenArea(const FlattenArea&) override {}
    void clearFlattenAreas() override {}
    void prefetch(double, double, float) override {}
    bool isDetailReady(double, double) const override { return true; }
};

struct TempDir {
    fs::path dir = fs::temp_directory_path() / ("fsim_landmarks_gl_" + std::to_string(::getpid()));
    TempDir() { fs::create_directories(dir); }
    ~TempDir() { fs::remove_all(dir); }
};

// Obstacles with red lights, unless told otherwise, on ground at sea level.
struct List {
    std::string rows = "lat_deg,lon_deg,agl_ft,amsl_ft,kind,lighting,quantity\n";
    void add(const char* kind, double latDeg, double lonDeg, const char* light = "red") {
        const double ft = std::strcmp(kind, "turbine") == 0 ? 400 : 1000;
        char row[200];
        std::snprintf(row, sizeof row, "%.8f,%.8f,%.0f,%.0f,%s,%s,1\n", latDeg, lonDeg, ft, ft,
                      kind, light);
        rows += row;
    }
    void load(ObstacleDb& db) const {
        const TempDir tmp;
        const std::string path = (tmp.dir / "obstacles.csv").string();
        std::ofstream(path, std::ios::binary) << rows;
        REQUIRE(db.load(path));
    }
};

// The renderer with a camera that looks north, level, from 600 m.
struct Scene {
    GlApi gl = fakeGl();
    Ground ground;
    ObstacleDb db;
    Atmosphere atmosphere;
    Camera camera;
    Landmarks landmarks{gl, GlFlavor::Es2};

    explicit Scene(const List& list) {
        list.load(db);
        REQUIRE(landmarks.init());
        landmarks.setObstacles(&db);
        landmarks.setTerrain(&ground);
        camera.setViewport(640, 480);
        atmosphere.setVisibilityM(200000);
        setTime("2026-06-21T20:00:00");  // noon in Portland
    }
    void setTime(const char* utc) {
        REQUIRE(atmosphere.setUtcText(utc));
        atmosphere.setObserver(45.5, -122.6, 600);
    }
    void look(double latDeg, double lonDeg) {
        AircraftState s;
        s.latDeg = latDeg;
        s.lonDeg = lonDeg;
        s.altMslFt = static_cast<float>(mToFt(600));
        camera.setPoseFromAircraft(s);
    }
    void frame() {
        Log::drawn.clear();
        Log::elementDraws = Log::pointDraws = 0;
        ground.asked.clear();
        landmarks.render(camera, 480, atmosphere, 0.1);
    }
    void frames(int n) {
        for (int i = 0; i < n; ++i) frame();
    }
    const LandmarkRenderStats& stats() const { return landmarks.stats(); }
};

}  // namespace

TEST_CASE("landmarks: one cell is built per frame, the nearest first, until all in range are") {
    List list;
    for (int row = -2; row <= 2; ++row)
        for (int col = -2; col <= 2; ++col)
            list.add("tower", 45.63 + 0.25 * row, -122.63 + 0.25 * col);
    Scene s(list);
    s.look(45.6, -122.65);
    int inRange = 0;
    for (int row = -2; row <= 2; ++row)
        for (int col = -2; col <= 2; ++col)
            if (cellM(cellAt(45.63 + 0.25 * row, -122.63 + 0.25 * col), s.camera.eyeGeo()) <= 25000)
                ++inRange;
    REQUIRE(inRange >= 6);
    REQUIRE(inRange < 25);

    double lastM = 0;
    for (int i = 0; i < 40; ++i) {
        const int before = s.stats().builds;
        s.frame();
        REQUIRE(s.stats().builds - before <= 1);
        if (s.stats().builds == before) continue;
        REQUIRE_FALSE(s.ground.asked.empty());  // the build asks first
        const double distM = cellM(s.ground.asked.front(), s.camera.eyeGeo());
        CHECK(distM >= lastM - 1);
        CHECK(distM <= 25000);
        lastM = distM;
    }
    CHECK(s.stats().builds == inRange);
    CHECK(s.stats().cellsLoaded == inRange);
}

TEST_CASE("landmarks: a cell is kept to 1.4 times the range, then freed with its buffers") {
    List list;
    list.add("tower", 45.52, -122.63);  // its cell starts at 45.5 N
    const double degPerKm = 1000 / (kEarthRadiusM * kRadPerDeg);
    {
        Scene s(list);
        const std::size_t own = Log::live.size();  // the lights' buffer
        const auto fromKm = [&](double km) {
            s.look(45.5 - km * degPerKm, -122.63);
            s.frames(3);
            return s.stats().cellsLoaded;
        };
        CHECK(fromKm(27) == 0);
        CHECK(fromKm(20) == 1);
        CHECK(Log::live.size() == own + 2);
        CHECK(fromKm(30) == 1);
        CHECK(fromKm(34) == 1);
        CHECK(fromKm(36) == 0);
        CHECK(Log::live.size() == own);
        CHECK(fromKm(30) == 0);
        CHECK(fromKm(20) == 1);
        CHECK(Log::live.size() == own + 2);
    }
    CHECK(Log::live.empty());
}

TEST_CASE("landmarks: no more than 6 cells and 12,000 triangles are drawn, the nearest") {
    for (const bool farms : {false, true}) {
        CAPTURE(farms);
        List list;
        std::vector<CellId> cells;
        for (int row = 1; row <= 3; ++row) {
            for (int col = -1; col <= 1; ++col) {
                const double south = 45.25 + 0.25 * row, lon = -122.625 + 0.2 * col;  // all in view
                cells.push_back(cellAt(south + 0.01, lon));
                list.add("tower", south + 0.02, lon);
                if (!farms || row != 1 || col > 0) continue;
                for (int i = 0; i < 400; ++i)  // in two of the nearest cells
                    list.add("turbine", south + 0.005 + 0.004 * (i / 20),
                             lon - 0.08 + 0.008 * (i % 20));
            }
        }
        Scene s(list);
        LandmarkRenderConfig config;
        config.rangeM = 90000;
        s.landmarks.setConfig(config);
        s.look(45.27, -122.625);
        s.frames(100);
        REQUIRE(s.stats().cellsLoaded == 9);
        std::sort(cells.begin(), cells.end(), [&](const CellId& a, const CellId& b) {
            return cellM(a, s.camera.eyeGeo()) < cellM(b, s.camera.eyeGeo());
        });
        cells.resize(Landmarks::kMaxCellsDrawn);

        CHECK(s.stats().cellsDrawn == Landmarks::kMaxCellsDrawn);
        CHECK(s.stats().triangles <= Landmarks::kMaxTrianglesDrawn);
        CHECK(Log::elementDraws == s.stats().meshesDrawn);
        CHECK(std::set<CellId>(Log::drawn.begin(), Log::drawn.end()) ==
              std::set<CellId>(cells.begin(), cells.end()));
        if (farms) {
            CHECK(s.stats().triangles > 7600);
            CHECK(s.stats().meshesDrawn == 7);  // one mesh of the second farm did not fit
        }
    }
}

TEST_CASE("landmarks: a cell is built again, once, when the ground under it moves") {
    List list;
    for (const double north : {-0.03, 0.03})
        for (const double east : {-0.04, 0.04}) list.add("tower", 45.5 + north, -122.5 + east);
    Scene s(list);
    LandmarkRenderConfig config;
    config.rebuildEveryS = 0;
    s.landmarks.setConfig(config);
    s.look(45.5, -122.5);
    s.frames(20);
    REQUIRE(s.stats().builds == 4);
    CHECK(s.stats().rebuilds == 0);

    s.ground.heightM = 50;
    for (int i = 0; i < 20; ++i) {
        const int before = s.stats().rebuilds;
        s.frame();
        CHECK(s.stats().rebuilds - before <= 1);
    }
    CHECK(s.stats().rebuilds == 4);
    s.frames(20);
    CHECK(s.stats().rebuilds == 4);
    CHECK(s.stats().builds == 4);
    CHECK(s.stats().cellsLoaded == 4);
}

TEST_CASE("landmarks: the LOW setting drops the turbines and what is beyond 10 km") {
    List list;
    list.add("tower", 45.52, -122.6);
    list.add("turbine", 45.53, -122.6);
    list.add("turbine", 45.48, -122.6);  // a cell with a turbine alone
    list.add("tower", 45.77, -122.6);    // its cell starts 17 km away
    Scene s(list);
    s.look(45.55, -122.6);
    s.frames(20);
    CHECK(s.stats().cellsLoaded == 3);
    CHECK(s.stats().lights == 0);  // by day
    s.setTime("2026-06-22T08:00:00");
    s.frame();
    CHECK(s.stats().lights == 6);  // tall masts have two, turbines one

    s.landmarks.setConfig({10000, kBasicLandmarks});
    s.frames(20);
    CHECK(s.stats().builds == 2);
    CHECK(s.stats().cellsLoaded == 1);
    CHECK(s.stats().lights == 2);
}

TEST_CASE("landmarks: lights are one point draw when there is one to see, the GL state is left") {
    const auto handedBack = [] { return Log::depthWrites && !Log::blend && !Log::cull; };
    for (const bool white : {false, true}) {
        CAPTURE(white);
        List list;
        list.add("tower", 45.55, -122.6, "red");
        list.add("tower", 45.56, -122.6, white ? "white" : "red");
        Scene s(list);
        s.look(45.5, -122.6);
        s.frames(3);  // noon
        CHECK(Log::elementDraws == 1);
        CHECK(Log::pointDraws == (white ? 1 : 0));
        CHECK((s.stats().lights > 0) == white);
        CHECK(handedBack());

        s.setTime("2026-06-22T08:00:00");  // 1 a.m.
        s.frame();
        CHECK(Log::pointDraws == 1);
        CHECK(s.stats().lights > 0);
        CHECK(s.stats().drawCalls == Log::elementDraws + Log::pointDraws);
        CHECK(handedBack());

        ObstacleDb none;
        s.landmarks.setObstacles(&none);
        s.frame();
        CHECK(Log::elementDraws + Log::pointDraws == 0);
        s.landmarks.setObstacles(nullptr);
        s.frame();
        CHECK(Log::elementDraws + Log::pointDraws == 0);
        CHECK(s.stats().drawCalls == 0);
    }
}
